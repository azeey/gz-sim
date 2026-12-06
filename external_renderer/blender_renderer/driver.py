"""Entry point executed inside Blender 5.0 (--background daemon or --show-blender UI modal)."""

from __future__ import annotations

import argparse
import signal
import sys
import time
from pathlib import Path

# Add sibling blender_renderer directory to sys.path
_THIS_DIR = Path(__file__).resolve().parent
if str(_THIS_DIR) not in sys.path:
    sys.path.insert(0, str(_THIS_DIR))

import bpy

from bridge import (
    BLENDER_CYCLES,
    BLENDER_DEFAULT,
    BLENDER_HIGH_QUALITY,
)
from renderer import BlenderRendererSession


def _parse_args() -> argparse.Namespace:
    argv = sys.argv
    if "--" in argv:
        argv = argv[argv.index("--") + 1 :]
    else:
        argv = []

    # Pull --camera-pose values before argparse: ExternalRendererGui round-trips
    # orientation through a quaternion and can emit negative scientific notation
    # (e.g. -1.2e-17), which Python's argparse mistakes for a CLI flag.
    # Also supports a single quoted string "x y z r p y" or "x,y,z,r,p,y".
    camera_pose: list[float] | None = None
    if "--camera-pose" in argv:
        idx = argv.index("--camera-pose")
        if idx + 1 < len(argv):
            nxt = argv[idx + 1]
            if " " in nxt or "," in nxt:
                parts = nxt.replace(",", " ").split()
                if len(parts) >= 6:
                    try:
                        camera_pose = [float(x) for x in parts[:6]]
                        argv = argv[:idx] + argv[idx + 2 :]
                    except ValueError:
                        pass
            elif idx + 6 < len(argv):
                try:
                    camera_pose = [float(x) for x in argv[idx + 1 : idx + 7]]
                    argv = argv[:idx] + argv[idx + 7 :]
                except ValueError:
                    pass

    p = argparse.ArgumentParser(description="Gazebo External Renderer (Blender 5.0)")
    p.add_argument("--protocol", choices=["v1", "v2"], default="v1")
    p.add_argument("--session", default="default")
    p.add_argument("--endpoint", default="tcp/127.0.0.1:17447")
    p.add_argument("--width", type=int, default=1280)
    p.add_argument("--height", type=int, default=720)
    p.add_argument("--engine", choices=["eevee", "cycles"], default="eevee")
    p.add_argument(
        "--quality",
        "--quality-preset",
        dest="quality",
        choices=["low", "medium", "high", "ultra", "balanced", "photoreal"],
        default=None,
    )
    p.add_argument("--camera-pose", nargs=6, type=float, default=None)
    p.add_argument("--camera-hfov", "--hfov", dest="camera_hfov", type=float, default=1.0472)
    p.add_argument("--target-fps", "--fps", dest="target_fps", type=float, default=None)
    p.add_argument("--env-map", "--ibl-hdr", dest="env_map", default=None)
    p.add_argument("--no-default-ibl", action="store_true")
    p.add_argument("--ibl-intensity", type=float, default=None)
    p.add_argument("--exposure-ev", type=float, default=None)
    p.add_argument("--gi", choices=["on", "off"], default=None)
    p.add_argument("--enable-default-viewport", "--default-viewport", dest="enable_default_viewport", action="store_true")
    p.add_argument("--show-blender", action="store_true")
    p.add_argument("--screenshot-path", "--screenshot", dest="screenshot_path", default=None)
    p.add_argument("--screenshot-after-frames", type=int, default=1)
    p.add_argument("--max-frames", type=int, default=0)
    p.add_argument("--client-timeout", type=float, default=30.0)
    p.add_argument("--save-blend", default=None)
    p.add_argument("--no-viewport", "--sensors-only", dest="no_viewport", action="store_true")
    p.add_argument("--sensor-samples", type=int, default=4)
    p.add_argument("--verbose", action="store_true")
    args = p.parse_args(argv)
    if camera_pose is not None:
        args.camera_pose = camera_pose
    return args


_ACTIVE_SESSION: BlenderRendererSession | None = None


class WM_OT_gz_trigger_rerender(bpy.types.Operator):
    """Immediately rerender the current Blender scene and push it to Gazebo."""

    bl_idname = "wm.gz_trigger_rerender"
    bl_label = "Rerender Gazebo Now"
    bl_description = "Push current Blender scene and render settings to Gazebo immediately"

    def execute(self, context):
        if _ACTIVE_SESSION is not None:
            _ACTIVE_SESSION.trigger_rerender_now()
        return {"FINISHED"}


class WM_OT_gz_toggle_auto_sync(bpy.types.Operator):
    """Toggle automatic Gazebo rerender when editing the scene or render settings in Blender."""

    bl_idname = "wm.gz_toggle_auto_sync"
    bl_label = "Toggle Auto-Sync to Gazebo"
    bl_description = "Automatically rerender Gazebo whenever objects, lights, materials, viewport shading, or render settings change in Blender"

    def execute(self, context):
        if _ACTIVE_SESSION is not None:
            _ACTIVE_SESSION.auto_sync_blender = not _ACTIVE_SESSION.auto_sync_blender
            state = "ON" if _ACTIVE_SESSION.auto_sync_blender else "OFF"
            print(f"[gz_blender] Auto-sync Blender edits to Gazebo: {state}", flush=True)
        return {"FINISHED"}


class WM_OT_gz_toggle_mirror_viewport(bpy.types.Operator):
    """Toggle mirroring Blender's active 3D Viewport shading (Wireframe/Solid/Material/Rendered) into Gazebo."""

    bl_idname = "wm.gz_toggle_mirror_viewport"
    bl_label = "Toggle Mirror Viewport Shading"
    bl_description = "Use Blender's active 3D Viewport shading mode (Wireframe, Solid, Material Preview, Rendered) in Gazebo"

    def execute(self, context):
        if _ACTIVE_SESSION is not None:
            _ACTIVE_SESSION.mirror_viewport_shading = not _ACTIVE_SESSION.mirror_viewport_shading
            state = "ON" if _ACTIVE_SESSION.mirror_viewport_shading else "OFF"
            print(f"[gz_blender] Mirror Blender viewport shading: {state}", flush=True)
            _ACTIVE_SESSION.trigger_rerender_now()
        return {"FINISHED"}


class WM_OT_gz_toggle_viewport_overlays(bpy.types.Operator):
    """Toggle whether Blender viewport overlays (selection outlines, wireframe overlay, grid) appear in Gazebo."""

    bl_idname = "wm.gz_toggle_viewport_overlays"
    bl_label = "Toggle Blender Overlays in Gazebo"
    bl_description = "Include Blender 3D Viewport overlays (selection outlines, wireframe-on-solid, face orientation, grid) in Gazebo"

    def execute(self, context):
        if _ACTIVE_SESSION is not None:
            _ACTIVE_SESSION.include_viewport_overlays = (
                not _ACTIVE_SESSION.include_viewport_overlays
            )
            state = "ON" if _ACTIVE_SESSION.include_viewport_overlays else "OFF"
            print(f"[gz_blender] Include Blender viewport overlays: {state}", flush=True)
            _ACTIVE_SESSION.trigger_rerender_now()
        return {"FINISHED"}


class WM_OT_gz_toggle_blender_camera(bpy.types.Operator):
    """Toggle whether Gazebo mirrors Blender's free 3D viewport perspective instead of Gazebo's camera."""

    bl_idname = "wm.gz_toggle_blender_camera"
    bl_label = "Toggle Follow Blender Free View"
    bl_description = "When ON, Gazebo mirrors your free-orbit Blender 3D view in Wireframe/Solid/Material modes"

    def execute(self, context):
        if _ACTIVE_SESSION is not None:
            _ACTIVE_SESSION.use_blender_viewport_camera = (
                not _ACTIVE_SESSION.use_blender_viewport_camera
            )
            state = "ON" if _ACTIVE_SESSION.use_blender_viewport_camera else "OFF"
            print(f"[gz_blender] Follow Blender free viewport camera: {state}", flush=True)
            _ACTIVE_SESSION.trigger_rerender_now()
        return {"FINISHED"}


class VIEW3D_PT_gz_external_renderer(bpy.types.Panel):
    """Sidebar panel in Blender's 3D Viewport (N -> Gazebo) for live Gazebo sync control."""

    bl_label = "Gazebo Sync"
    bl_idname = "VIEW3D_PT_gz_external_renderer"
    bl_space_type = "VIEW_3D"
    bl_region_type = "UI"
    bl_category = "Gazebo"

    def draw(self, context):
        layout = self.layout
        sess = _ACTIVE_SESSION
        if sess is None:
            layout.label(text="Session inactive")
            return
        scene = context.scene
        vp_mode = sess.active_viewport_shading_mode()
        eng = "Cycles GPU" if scene.render.engine == "CYCLES" else "EEVEE Metal"
        mode_str = f"Viewport ({vp_mode})" if vp_mode != "RENDERED" else f"Rendered ({eng})"
        col = layout.column(align=True)
        col.label(text=f"Session: {sess.session}")
        col.label(text=f"Mode: {mode_str}")
        col.label(text=f"Last render: {sess.last_render_ms:.0f} ms ({sess.last_sample_count} spp)")
        layout.separator()
        col2 = layout.column(align=True)
        col2.operator(
            "wm.gz_toggle_auto_sync",
            text=f"Auto-Sync on Edit: {'ON' if sess.auto_sync_blender else 'OFF'}",
            depress=sess.auto_sync_blender,
        )
        col2.operator(
            "wm.gz_toggle_mirror_viewport",
            text=f"Mirror Viewport Shading: {'ON' if sess.mirror_viewport_shading else 'OFF'}",
            depress=sess.mirror_viewport_shading,
        )
        if sess.mirror_viewport_shading:
            col2.operator(
                "wm.gz_toggle_viewport_overlays",
                text=f"Include Overlays: {'ON' if sess.include_viewport_overlays else 'OFF'}",
                depress=sess.include_viewport_overlays,
            )
            col2.operator(
                "wm.gz_toggle_blender_camera",
                text=f"Follow Free View: {'ON' if sess.use_blender_viewport_camera else 'OFF'}",
                depress=sess.use_blender_viewport_camera,
            )
        layout.separator()
        layout.operator("wm.gz_trigger_rerender", text="Rerender Gazebo Now", icon="RENDER_STILL")


class WM_OT_gz_external_renderer(bpy.types.Operator):
    """Modal timer operator used in --show-blender debug UI mode."""

    bl_idname = "wm.gz_external_renderer"
    bl_label = "Gazebo External Renderer Sync"

    _timer = None
    _mouse_down = False

    def modal(self, context, event):
        global _ACTIVE_SESSION
        if _ACTIVE_SESSION is None or _ACTIVE_SESSION.should_exit:
            self.cancel(context)
            try:
                bpy.ops.wm.quit_blender()
            except Exception:
                pass
            return {"FINISHED"}
        etype = event.type
        if etype in ("LEFTMOUSE", "MIDDLEMOUSE", "RIGHTMOUSE"):
            if event.value == "PRESS":
                self._mouse_down = True
                _ACTIVE_SESSION.note_blender_ui_interaction(True)
            elif event.value == "RELEASE":
                self._mouse_down = False
                _ACTIVE_SESSION.note_blender_ui_interaction(False)
        elif etype == "MOUSEMOVE" and self._mouse_down:
            _ACTIVE_SESSION.note_blender_ui_interaction(True)
        elif etype in ("ESC", "RET", "NUMPAD_ENTER") and event.value == "PRESS":
            self._mouse_down = False
            _ACTIVE_SESSION.note_blender_ui_interaction(False)
        elif etype == "TIMER":
            _ACTIVE_SESSION.step()
        return {"PASS_THROUGH"}

    def execute(self, context):
        wm = context.window_manager
        self._mouse_down = False
        self._timer = wm.event_timer_add(0.016, window=context.window)
        wm.modal_handler_add(self)
        return {"RUNNING_MODAL"}

    def cancel(self, context):
        global _ACTIVE_SESSION
        if self._timer is not None:
            context.window_manager.event_timer_remove(self._timer)
            self._timer = None
        if _ACTIVE_SESSION is not None:
            _ACTIVE_SESSION.close()
            _ACTIVE_SESSION = None


_UI_CLASSES = (
    WM_OT_gz_trigger_rerender,
    WM_OT_gz_toggle_auto_sync,
    WM_OT_gz_toggle_mirror_viewport,
    WM_OT_gz_toggle_viewport_overlays,
    WM_OT_gz_toggle_blender_camera,
    VIEW3D_PT_gz_external_renderer,
    WM_OT_gz_external_renderer,
)


def main() -> None:
    global _ACTIVE_SESSION
    args = _parse_args()

    cam_pose = tuple(args.camera_pose) if args.camera_pose else None

    if args.protocol == "v2":
        from renderer_v2 import BlenderV2Server

        server = BlenderV2Server(
            session=args.session,
            endpoint=args.endpoint,
            engine=args.engine,
            quality=args.quality,
            width=args.width,
            height=args.height,
            target_fps=args.target_fps,
            env_map=args.env_map,
            no_default_ibl=args.no_default_ibl,
            ibl_intensity=args.ibl_intensity,
            exposure_ev=args.exposure_ev,
            gi_override=args.gi,
            camera_pose=cam_pose,
            camera_hfov=args.camera_hfov,
            enable_default_viewport=args.enable_default_viewport,
            screenshot_path=args.screenshot_path,
            screenshot_after_frames=args.screenshot_after_frames,
            max_frames=args.max_frames,
            client_timeout_sec=args.client_timeout,
            sensor_samples=args.sensor_samples,
            save_blend_path=args.save_blend,
            show_blender=args.show_blender,
            verbose=args.verbose,
        )
        _ACTIVE_SESSION = server

        def _handle_sig_v2(_signum, _frame):
            server.should_exit = True

        signal.signal(signal.SIGINT, _handle_sig_v2)
        signal.signal(signal.SIGTERM, _handle_sig_v2)

        if bpy.app.background or not args.show_blender:
            try:
                server.run()
            finally:
                server.close()
                _ACTIVE_SESSION = None
        else:
            # Interactive --show-blender mode: register Gazebo Sync sidebar panel +
            # modal timer driving server.step() with live GPU 3D Viewport preview!
            for cls in _UI_CLASSES:
                bpy.utils.register_class(cls)

            def _start_modal_v2():
                if bpy.context.window:
                    bpy.ops.wm.gz_external_renderer("INVOKE_DEFAULT")
                    return None
                return 0.1

            bpy.app.timers.register(_start_modal_v2, first_interval=0.1)
        return

    # Wire Protocol v1 (legacy default — 100% backward compatible)
    v1_quality = args.quality if args.quality in ("balanced", "photoreal") else "balanced"
    flags = BLENDER_DEFAULT
    if args.engine == "cycles" or v1_quality == "photoreal":
        flags |= BLENDER_CYCLES
    if v1_quality == "photoreal":
        flags |= BLENDER_HIGH_QUALITY

    session = BlenderRendererSession(
        session=args.session,
        endpoint=args.endpoint,
        width=args.width,
        height=args.height,
        initial_flags=flags,
        camera_pose=cam_pose,
        camera_hfov=args.camera_hfov,
        screenshot_path=args.screenshot_path,
        screenshot_after_frames=args.screenshot_after_frames,
        save_blend_path=args.save_blend,
        verbose=args.verbose,
        show_blender=args.show_blender,
        no_viewport=args.no_viewport,
        sensor_samples=args.sensor_samples,
    )
    _ACTIVE_SESSION = session

    def _handle_sig(_signum, _frame):
        session.should_exit = True

    signal.signal(signal.SIGINT, _handle_sig)
    signal.signal(signal.SIGTERM, _handle_sig)

    if bpy.app.background or not args.show_blender:
        # Headless daemon main loop (low-latency poll, 0% GPU when settled)
        poll_sleep = 0.001 if args.no_viewport else 0.008
        try:
            while not session.should_exit:
                rendered = session.step()
                if not rendered and not session.should_exit:
                    time.sleep(poll_sleep)
        finally:
            session.close()
            _ACTIVE_SESSION = None
    else:
        # Debug UI mode: register Gazebo Sync sidebar panel + modal timer in Blender's WindowManager
        for cls in _UI_CLASSES:
            bpy.utils.register_class(cls)

        def _start_modal():
            if bpy.context.window:
                bpy.ops.wm.gz_external_renderer("INVOKE_DEFAULT")
                return None
            return 0.1

        bpy.app.timers.register(_start_modal, first_interval=0.1)


if __name__ == "__main__":
    main()
