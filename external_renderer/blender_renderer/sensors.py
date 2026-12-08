"""RGB-D Camera and Metal-RT GPU Lidar sensor execution for Blender 5.0 external renderer."""

from __future__ import annotations

import contextlib
import math
import os
import sys
import tempfile
import time
from dataclasses import dataclass
from typing import Optional

import bpy
import numpy as np
from mathutils import Matrix, Quaternion

from bridge import (
    BLENDER_AGX,
    BLENDER_CYCLES,
    BLENDER_DENOISE,
    SENSOR_KIND_GPU_LIDAR,
    SENSOR_KIND_RGBD_CAMERA,
    SENSOR_OUT_DEPTH,
    SENSOR_OUT_RGB,
    NativeBridge,
    Pose,
    SensorTrigger,
    SensorUpsert,
)

# Gazebo sensor frame (+X forward, +Y left, +Z up) -> Blender camera frame (-Z forward, +X right, +Y up)
_M_GZ_TO_BL_CAM = Matrix(
    (
        (0.0, 0.0, -1.0, 0.0),
        (-1.0, 0.0, 0.0, 0.0),
        (0.0, 1.0, 0.0, 0.0),
        (0.0, 0.0, 0.0, 1.0),
    )
)


def _pose_to_bl_camera_matrix(pose: Pose, yaw_offset_rad: float = 0.0) -> Matrix:
    q = Quaternion((pose.qw, pose.qx, pose.qy, pose.qz))
    if q.magnitude < 1e-6:
        q = Quaternion((1.0, 0.0, 0.0, 0.0))
    else:
        q.normalize()
    m = Matrix.Translation((pose.px, pose.py, pose.pz)) @ q.to_matrix().to_4x4()
    if abs(yaw_offset_rad) > 1e-6:
        m = m @ Matrix.Rotation(yaw_offset_rad, 4, "Z")
    return m @ _M_GZ_TO_BL_CAM


class _ColorTransform:
    """Fast linear float32 RGB -> display sRGB uint8 converter (uses Blender's bundled OCIO AgX)."""

    def __init__(self) -> None:
        self._ocio_agx = None
        self._ocio_std = None
        try:
            import PyOpenColorIO as ocio  # type: ignore

            cfg = ocio.GetCurrentConfig()
            for view, attr in (("AgX", "_ocio_agx"), ("Standard", "_ocio_std")):
                try:
                    t = ocio.DisplayViewTransform()
                    t.setSrc("Linear Rec.709")
                    t.setDisplay("sRGB")
                    t.setView(view)
                    proc = cfg.getProcessor(t).getDefaultCPUProcessor()
                    setattr(self, attr, proc)
                except Exception:
                    pass
        except Exception:
            pass

    def linear_to_srgb_u8(
        self, rgb_lin: np.ndarray, use_agx: bool, exposure: float = 0.0
    ) -> np.ndarray:
        """Convert contiguous (H, W, 3) float32 linear RGB into (H, W, 3) uint8 sRGB."""
        buf = np.ascontiguousarray(rgb_lin, dtype=np.float32)
        if abs(float(exposure)) > 1e-4:
            buf = buf * float(2.0 ** float(exposure))
        proc = self._ocio_agx if use_agx else self._ocio_std
        if proc is not None:
            proc.applyRGB(buf)
            return np.clip(buf * 255.0 + 0.5, 0.0, 255.0).astype(np.uint8)
        # Fallback: simple Reinhard + sRGB transfer
        c = np.maximum(buf, 0.0)
        if use_agx:
            c = c / (1.0 + c)
        srgb = np.where(c <= 0.0031308, c * 12.92, 1.055 * np.power(c, 1.0 / 2.4) - 0.055)
        return np.clip(srgb * 255.0 + 0.5, 0.0, 255.0).astype(np.uint8)


@dataclass
class _SensorRecord:
    cfg: SensorUpsert
    cam_obj: bpy.types.Object
    # Cached pinhole ray slopes for Euclidean far clipping
    kx_sq: Optional[np.ndarray] = None
    ky_sq: Optional[np.ndarray] = None
    # Extra local Gazebo Z yaw offset (used to center arbitrary [h_min, h_max] into [-pi, pi])
    yaw_offset_rad: float = 0.0


class BlenderSensorManager:
    """Manages RGB-D cameras and GPU Lidars inside a live Blender 5.0 session."""

    def __init__(
        self,
        collection: bpy.types.Collection,
        sensor_samples: int = 4,
        verbose: bool = False,
    ) -> None:
        self.collection = collection
        self.sensor_samples = max(1, int(sensor_samples))
        self.verbose = verbose
        self._sensors: dict[int, _SensorRecord] = {}
        self._exr_path = os.path.join(
            tempfile.gettempdir(), f"gz_blender_sensor_{os.getpid()}.exr"
        )
        self._comp_tree: Optional[bpy.types.NodeTree] = None
        self._color = _ColorTransform()
        self._cycles_ready = False

    def _ensure_cycles_device(self, scene: bpy.types.Scene) -> None:
        if self._cycles_ready:
            return
        try:
            prefs = bpy.context.preferences.addons["cycles"].preferences
            backend_candidates = (
                ("METAL",)
                if sys.platform == "darwin"
                else ("OPTIX", "CUDA", "HIP", "ONEAPI")
            )
            found_gpu = False
            for dt in backend_candidates:
                try:
                    prefs.compute_device_type = dt
                    prefs.get_devices()
                except Exception:
                    continue
                gpu_devs = [d for d in prefs.devices if d.type == dt]
                if gpu_devs:
                    for d in prefs.devices:
                        d.use = d.type == dt
                    found_gpu = True
                    break
            if not found_gpu:
                try:
                    prefs.compute_device_type = "NONE"
                except Exception:
                    pass
            scene.cycles.device = "GPU" if found_gpu else "CPU"
            scene.cycles.denoising_use_gpu = found_gpu
        except Exception:
            scene.cycles.device = "CPU"
        self._cycles_ready = True

    def _ensure_comp_tree(self, scene: bpy.types.Scene) -> bpy.types.NodeTree:
        if self._comp_tree is not None:
            return self._comp_tree
        scene.view_layers[0].use_pass_z = True
        ng = bpy.data.node_groups.new("GzSensorRgbdComp", "CompositorNodeTree")
        ng.interface.new_socket("Image", in_out="OUTPUT", socket_type="NodeSocketColor")
        rl = ng.nodes.new("CompositorNodeRLayers")
        rl.scene = scene
        sa = ng.nodes.new("CompositorNodeSetAlpha")
        try:
            sa.inputs["Type"].default_value = "Replace Alpha"
        except Exception:
            pass
        out = ng.nodes.new("NodeGroupOutput")
        ng.links.new(rl.outputs["Image"], sa.inputs["Image"])
        ng.links.new(rl.outputs["Depth"], sa.inputs["Alpha"])
        ng.links.new(sa.outputs["Image"], out.inputs["Image"])
        self._comp_tree = ng
        return ng

    def clear_all(self) -> None:
        for rec in self._sensors.values():
            cam_data = rec.cam_obj.data
            bpy.data.objects.remove(rec.cam_obj, do_unlink=True)
            if cam_data and cam_data.users == 0:
                bpy.data.cameras.remove(cam_data)
        self._sensors.clear()

    def remove_sensor(self, entity_id: int) -> bool:
        rec = self._sensors.pop(entity_id, None)
        if rec is None:
            return False
        cam_data = rec.cam_obj.data
        bpy.data.objects.remove(rec.cam_obj, do_unlink=True)
        if cam_data and cam_data.users == 0:
            bpy.data.cameras.remove(cam_data)
        return True

    def upsert_sensor(self, cfg: SensorUpsert) -> None:
        self.remove_sensor(cfg.entity_id)
        name = f"GzSensor_{cfg.entity_id}"
        cam_data = bpy.data.cameras.new(name)
        cam_obj = bpy.data.objects.new(name, cam_data)
        self.collection.objects.link(cam_obj)
        cam_obj.matrix_world = _pose_to_bl_camera_matrix(cfg.pose)

        kx_sq = None
        ky_sq = None
        yaw_offset = 0.0
        if cfg.kind == SENSOR_KIND_RGBD_CAMERA:
            w = max(1, cfg.width)
            h = max(1, cfg.height)
            hfov = max(0.05, min(3.0, cfg.hfov))
            depth_near = cfg.depth_near if cfg.depth_near > 0.0 else max(1e-3, cfg.near_clip)
            depth_far = cfg.depth_far if cfg.depth_far > 0.0 else max(depth_near + 0.1, cfg.far_clip)
            cam_data.type = "PERSP"
            cam_data.sensor_fit = "HORIZONTAL"
            cam_data.angle_x = hfov
            cam_data.clip_start = max(0.002, min(0.05, depth_near * 0.1))
            cam_data.clip_end = max(depth_far * 1.1, depth_near + 1.0)

            fx = w / (2.0 * math.tan(hfov * 0.5))
            u = np.arange(w, dtype=np.float32) + 0.5 - (w * 0.5)
            v = np.arange(h, dtype=np.float32) + 0.5 - (h * 0.5)
            kx_sq = (u / fx) ** 2  # (W,)
            ky_sq = (v / fx) ** 2  # (H,)
            print(
                f"[gz_blender] Registered RGB-D sensor entity={cfg.entity_id} "
                f"({w}x{h}, hfov={math.degrees(hfov):.1f} deg, depth=[{depth_near:.2f}, {depth_far:.1f}])",
                flush=True,
            )
        elif cfg.kind == SENSOR_KIND_GPU_LIDAR:
            w = max(1, cfg.width)
            h = max(1, cfg.height)
            h_span = cfg.h_angle_max - cfg.h_angle_min
            yaw_offset = 0.5 * (cfg.h_angle_min + cfg.h_angle_max)
            dh = h_span / (w - 1) if w > 1 else 0.002
            dv = (cfg.v_angle_max - cfg.v_angle_min) / (h - 1) if h > 1 else 0.002
            half_h = 0.5 * h_span + 0.5 * dh
            cam_data.type = "PANO"
            cam_data.panorama_type = "EQUIRECTANGULAR"
            cam_data.longitude_min = max(-math.pi, -half_h)
            cam_data.longitude_max = min(math.pi, half_h)
            cam_data.latitude_min = max(-math.pi * 0.5, cfg.v_angle_min - 0.5 * dv)
            cam_data.latitude_max = min(math.pi * 0.5, cfg.v_angle_max + 0.5 * dv)
            cam_data.clip_start = max(0.002, min(0.05, cfg.near_clip * 0.1))
            cam_data.clip_end = max(cfg.far_clip * 1.1, cfg.near_clip + 1.0)
            cam_obj.matrix_world = _pose_to_bl_camera_matrix(cfg.pose, yaw_offset)
            print(
                f"[gz_blender] Registered GPU Lidar sensor entity={cfg.entity_id} "
                f"({w}x{h}, h=[{cfg.h_angle_min:.2f},{cfg.h_angle_max:.2f}], "
                f"v=[{cfg.v_angle_min:.2f},{cfg.v_angle_max:.2f}], range=[{cfg.near_clip:.2f},{cfg.far_clip:.1f}])",
                flush=True,
            )

        self._sensors[cfg.entity_id] = _SensorRecord(
            cfg=cfg,
            cam_obj=cam_obj,
            kx_sq=kx_sq,
            ky_sq=ky_sq,
            yaw_offset_rad=yaw_offset,
        )

    def _read_exr_rgba(self, w: int, h: int) -> np.ndarray:
        img = bpy.data.images.load(self._exr_path, check_existing=False)
        try:
            iw, ih = int(img.size[0]), int(img.size[1])
            arr = np.empty(iw * ih * 4, dtype=np.float32)
            img.pixels.foreach_get(arr)
            return arr.reshape((ih, iw, 4))
        finally:
            bpy.data.images.remove(img)

    @contextlib.contextmanager
    def _preserve_scene_render_state(self, scene: bpy.types.Scene, keep_engine: bool = False):
        r = scene.render
        vl = scene.view_layers[0]
        c = scene.cycles
        e = scene.eevee
        saved_engine = r.engine
        saved = (
            scene.camera,
            r.resolution_x,
            r.resolution_y,
            r.resolution_percentage,
            r.use_file_extension,
            r.filepath,
            r.image_settings.file_format,
            r.image_settings.color_mode,
            r.image_settings.color_depth,
            r.image_settings.exr_codec,
            vl.use_pass_z,
            r.use_compositing,
            scene.compositing_node_group,
            c.samples,
            c.use_denoising,
            c.max_bounces,
            c.diffuse_bounces,
            c.glossy_bounces,
            e.taa_render_samples,
        )
        try:
            yield
        finally:
            if not keep_engine and r.engine != saved_engine:
                r.engine = saved_engine
            (
                scene.camera,
                r.resolution_x,
                r.resolution_y,
                r.resolution_percentage,
                r.use_file_extension,
                r.filepath,
                r.image_settings.file_format,
                r.image_settings.color_mode,
                r.image_settings.color_depth,
                r.image_settings.exr_codec,
                vl.use_pass_z,
                r.use_compositing,
                scene.compositing_node_group,
                c.samples,
                c.use_denoising,
                c.max_bounces,
                c.diffuse_bounces,
                c.glossy_bounces,
                e.taa_render_samples,
            ) = saved

    def execute_trigger(
        self,
        scene: bpy.types.Scene,
        bridge: NativeBridge,
        trig: SensorTrigger,
        quality_flags: int,
        suppress_stdout_cm,
        keep_engine: bool = False,
    ) -> bool:
        rec = self._sensors.get(trig.entity_id)
        if rec is None:
            return False

        cfg = rec.cfg
        new_mat = _pose_to_bl_camera_matrix(trig.pose, rec.yaw_offset_rad)
        if rec.cam_obj.matrix_world != new_mat:
            rec.cam_obj.matrix_world = new_mat
        w = max(1, cfg.width)
        h = max(1, cfg.height)
        # Blender clamps render resolution_x/y to >= 4 pixels
        rw = max(4, w)
        rh = max(4, h)

        t0 = time.perf_counter()
        state_cm = (
            contextlib.nullcontext()
            if keep_engine
            else self._preserve_scene_render_state(scene, keep_engine=False)
        )
        with state_cm:
            r = scene.render
            vl = scene.view_layers[0]
            if scene.camera != rec.cam_obj:
                scene.camera = rec.cam_obj
            if r.resolution_x != rw:
                r.resolution_x = rw
            if r.resolution_y != rh:
                r.resolution_y = rh
            if r.resolution_percentage != 100:
                r.resolution_percentage = 100
            if not r.use_persistent_data:
                r.use_persistent_data = True
            if r.use_file_extension:
                r.use_file_extension = False
            if r.filepath != self._exr_path:
                r.filepath = self._exr_path
            if r.image_settings.file_format != "OPEN_EXR":
                r.image_settings.file_format = "OPEN_EXR"
            if r.image_settings.color_mode != "RGBA":
                r.image_settings.color_mode = "RGBA"
            if r.image_settings.color_depth != "32":
                r.image_settings.color_depth = "32"
            if r.image_settings.exr_codec != "NONE":
                r.image_settings.exr_codec = "NONE"
            if not vl.use_pass_z:
                vl.use_pass_z = True
            if not r.use_compositing:
                r.use_compositing = True
            comp = self._ensure_comp_tree(scene)
            if scene.compositing_node_group != comp:
                scene.compositing_node_group = comp

            if cfg.kind == SENSOR_KIND_RGBD_CAMERA:
                want_rgb = bool(trig.output_mask & SENSOR_OUT_RGB)
                want_depth = bool(trig.output_mask & SENSOR_OUT_DEPTH)
                if not want_rgb and not want_depth:
                    return False

                use_cycles = bool(quality_flags & BLENDER_CYCLES)
                if use_cycles:
                    self._ensure_cycles_device(scene)
                    if r.engine != "CYCLES":
                        r.engine = "CYCLES"
                    target_samples = 1 if not want_rgb else self.sensor_samples
                    if scene.cycles.samples != target_samples:
                        scene.cycles.samples = target_samples
                    target_denoise = bool(
                        want_rgb and (quality_flags & BLENDER_DENOISE) and self.sensor_samples >= 2
                    )
                    if scene.cycles.use_denoising != target_denoise:
                        scene.cycles.use_denoising = target_denoise
                    if not want_rgb:
                        if scene.cycles.max_bounces != 0:
                            scene.cycles.max_bounces = 0
                            scene.cycles.diffuse_bounces = 0
                            scene.cycles.glossy_bounces = 0
                    else:
                        if scene.cycles.max_bounces < 4:
                            scene.cycles.max_bounces = 4
                            scene.cycles.diffuse_bounces = 2
                            scene.cycles.glossy_bounces = 2
                else:
                    if r.engine != "BLENDER_EEVEE":
                        r.engine = "BLENDER_EEVEE"
                    target_samples = 1 if not want_rgb else self.sensor_samples
                    if scene.eevee.taa_render_samples != target_samples:
                        scene.eevee.taa_render_samples = target_samples

                with suppress_stdout_cm:
                    bpy.ops.render.render(write_still=True)

                rgba = self._read_exr_rgba(w, h)
                # Flip vertically: Blender row 0 is bottom, Gazebo Image row 0 is top
                rgba_top = rgba[::-1, :, :]

                rgb_out = None
                if want_rgb:
                    rgb_out = self._color.linear_to_srgb_u8(
                        rgba_top[:, :, :3], use_agx=bool(quality_flags & BLENDER_AGX)
                    )

                depth_out = None
                if want_depth:
                    depth_near = cfg.depth_near if cfg.depth_near > 0.0 else max(1e-3, cfg.near_clip)
                    depth_far = (
                        cfg.depth_far if cfg.depth_far > 0.0 else max(depth_near + 0.1, cfg.far_clip)
                    )
                    z = rgba_top[:, :, 3].astype(np.float32, copy=True)
                    # Blender marks background/miss as ~1e10
                    far_mask = (z >= 1e9) | ~np.isfinite(z)
                    if rec.kx_sq is not None and rec.ky_sq is not None:
                        r2 = (z * z) * (1.0 + rec.kx_sq[None, :] + rec.ky_sq[:, None])
                        far_mask |= r2 > (depth_far * depth_far)
                    else:
                        far_mask |= z > depth_far
                    near_mask = (~far_mask) & (z < depth_near)
                    z[far_mask] = np.float32(np.inf)
                    z[near_mask] = np.float32(-np.inf)
                    depth_out = np.ascontiguousarray(z, dtype="<f4")

                render_ms = (time.perf_counter() - t0) * 1000.0
                return bridge.publish_sensor_data(
                    entity_id=trig.entity_id,
                    seq=trig.seq,
                    sim_time=trig.sim_time,
                    kind=SENSOR_KIND_RGBD_CAMERA,
                    width=w,
                    height=h,
                    render_ms=render_ms,
                    rgb=rgb_out,
                    depth=depth_out,
                )

            elif cfg.kind == SENSOR_KIND_GPU_LIDAR:
                # Cycles Metal PANO EQUIRECTANGULAR 1-spp pure ray-traced Euclidean range pass
                self._ensure_cycles_metal(scene)
                if r.engine != "CYCLES":
                    r.engine = "CYCLES"
                if scene.cycles.samples != 1:
                    scene.cycles.samples = 1
                if scene.cycles.use_denoising:
                    scene.cycles.use_denoising = False
                if scene.cycles.max_bounces != 0:
                    scene.cycles.max_bounces = 0
                    scene.cycles.diffuse_bounces = 0
                    scene.cycles.glossy_bounces = 0

                with suppress_stdout_cm:
                    bpy.ops.render.render(write_still=True)

                rgba = self._read_exr_rgba(rw, rh)
                if rgba.shape[0] != h:
                    if h == 1:
                        rgba = rgba[rgba.shape[0] // 2 : rgba.shape[0] // 2 + 1, :, :]
                    else:
                        row_idx = np.linspace(0, rgba.shape[0] - 1, h).round().astype(int)
                        rgba = rgba[row_idx, :, :]
                if rgba.shape[1] != w:
                    col_idx = np.linspace(0, rgba.shape[1] - 1, w).round().astype(int)
                    rgba = rgba[:, col_idx, :]
                # Row 0 = bottom = v_angle_min (already matches Gazebo Lidar j=0..vCount-1).
                # Flip horizontally so col 0 = h_angle_min (right) and col W-1 = h_angle_max (left).
                rng = rgba[:, ::-1, 3].astype(np.float32, copy=True)
                far_mask = (rng >= 1e9) | ~np.isfinite(rng) | (rng > cfg.far_clip)
                near_mask = (~far_mask) & (rng < cfg.near_clip)
                rng[far_mask] = np.float32(np.inf)
                rng[near_mask] = np.float32(-np.inf)
                ranges_out = np.ascontiguousarray(rng, dtype="<f4")

                render_ms = (time.perf_counter() - t0) * 1000.0
                return bridge.publish_sensor_data(
                    entity_id=trig.entity_id,
                    seq=trig.seq,
                    sim_time=trig.sim_time,
                    kind=SENSOR_KIND_GPU_LIDAR,
                    width=w,
                    height=h,
                    render_ms=render_ms,
                    depth=ranges_out,
                )

        return False

    def close(self) -> None:
        try:
            if os.path.exists(self._exr_path):
                os.unlink(self._exr_path)
        except OSError:
            pass
