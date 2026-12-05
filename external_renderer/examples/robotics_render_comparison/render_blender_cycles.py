#!/usr/bin/env python3
"""Headless Blender 5.0 Cycles renderer for the 4 multi-asset robotics SDF scenes.

Usage:
  /Applications/Blender.app/Contents/MacOS/Blender --background --python \
    examples/robotics_render_comparison/render_blender_cycles.py \
    -- [--scene <id>] [--samples 128]
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import bmesh
import bpy
from mathutils import Euler, Matrix, Quaternion, Vector

# Reuse battle-tested coplanar overlap sanitizer from external_renderer/blender_renderer
ROOT = Path(__file__).resolve().parent
EXT_DIR = ROOT.parent.parent
sys.path.insert(0, str(EXT_DIR / "blender_renderer"))
try:
    from scene_sync import _sanitize_coplanar_overlaps
except Exception as exc:
    print(f"[cycles] Warning: could not import _sanitize_coplanar_overlaps: {exc}", flush=True)
    _sanitize_coplanar_overlaps = None

SCENES_JSON = ROOT / "scenes" / "scenes.json"
OUT_DIR = ROOT / "renders" / "blender_cycles"
MODEL_ROOTS = [
    EXT_DIR / "warehouse_case_study" / "study" / "upgraded_models",
]


def parse_floats(text: str | None, default: list[float]) -> list[float]:
    if not text:
        return list(default)
    parts = [float(x) for x in text.strip().split()]
    return parts if len(parts) >= len(default) else list(default)


def pose_to_matrix(pose_text: str | None) -> Matrix:
    vals = parse_floats(pose_text, [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    x, y, z, r, p, yaw = vals[:6]
    rot = Euler((r, p, yaw), "XYZ").to_matrix().to_4x4()
    return Matrix.Translation((x, y, z)) @ rot


def resolve_uri(uri: str, base_dir: Path) -> Path | None:
    uri = uri.strip()
    if uri.startswith("model://"):
        rel = uri[len("model://"):]
        for root in MODEL_ROOTS:
            cand = root / rel
            if cand.exists():
                return cand
        return None
    if uri.startswith("file://"):
        p = Path(uri[len("file://"):])
        return p if p.exists() else None
    p = Path(uri)
    if p.is_absolute():
        return p if p.exists() else None
    cand = base_dir / p
    if cand.exists():
        return cand
    root_cand = ROOT / p
    return root_cand if root_cand.exists() else None


def find_model_sdf(model_dir: Path) -> Path | None:
    cfg = model_dir / "model.config"
    if cfg.exists():
        try:
            tree = ET.parse(cfg)
            for elem in tree.getroot().findall("sdf"):
                if elem.text:
                    cand = model_dir / elem.text.strip()
                    if cand.exists():
                        return cand
        except Exception:
            pass
    for name in ("model.sdf", f"{model_dir.name}.sdf"):
        cand = model_dir / name
        if cand.exists():
            return cand
    sdfs = sorted(model_dir.glob("*.sdf"))
    return sdfs[0] if sdfs else None


def clear_scene():
    if not DIAG["interactive"]:
        bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    for obj in list(bpy.data.objects):
        bpy.data.objects.remove(obj, do_unlink=True)
    for col in list(bpy.data.collections):
        if col != scene.collection:
            bpy.data.collections.remove(col)


def configure_cycles(scene, samples: int = 128, width: int = 1280, height: int = 720):
    scene.render.engine = "CYCLES"
    scene.render.resolution_x = width
    scene.render.resolution_y = height
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_mode = "RGB"
    scene.render.image_settings.color_depth = "8"

    # Enable Metal GPU on macOS
    try:
        prefs = bpy.context.preferences.addons["cycles"].preferences
        prefs.compute_device_type = "METAL"
        prefs.get_devices()
        gpu_found = False
        for d in prefs.devices:
            if d.type == "METAL":
                d.use = True
                gpu_found = True
            else:
                d.use = False
        scene.cycles.device = "GPU" if gpu_found else "CPU"
        print(f"[cycles] Device: {scene.cycles.device} (Metal GPU found={gpu_found})", flush=True)
    except Exception as exc:
        print(f"[cycles] Falling back to CPU: {exc}", flush=True)
        scene.cycles.device = "CPU"

    scene.cycles.samples = samples
    scene.cycles.use_adaptive_sampling = True
    scene.cycles.adaptive_threshold = 0.015
    scene.cycles.use_denoising = True
    scene.cycles.denoiser = "OPENIMAGEDENOISE"
    scene.cycles.max_bounces = 8
    scene.cycles.diffuse_bounces = 4
    scene.cycles.glossy_bounces = 4
    scene.cycles.transmission_bounces = 8
    scene.cycles.transparent_max_bounces = 8
    scene.cycles.sample_clamp_indirect = 10.0

    # Standard Blender 5.0 AgX color management
    vs = scene.view_settings
    vs.view_transform = "AgX"
    vs.look = "None"
    vs.exposure = 0.0
    vs.gamma = 1.0


def set_gazebo_camera(scene, pose_str: str, hfov_rad: float):
    cam_data = bpy.data.cameras.new("EvalCamera")
    cam_data.type = "PERSP"
    cam_data.lens_unit = "FOV"
    cam_data.sensor_fit = "HORIZONTAL"
    cam_data.angle = hfov_rad
    cam_data.clip_start = 0.05
    cam_data.clip_end = 200.0

    cam_obj = bpy.data.objects.new("EvalCamera", cam_data)
    scene.collection.objects.link(cam_obj)
    scene.camera = cam_obj

    vals = parse_floats(pose_str, [0, 0, 0, 0, 0, 0])
    pos = Vector(vals[:3])
    rot_gz = Euler((vals[3], vals[4], vals[5]), "XYZ").to_matrix()
    fwd = (rot_gz @ Vector((1.0, 0.0, 0.0))).normalized()
    left = (rot_gz @ Vector((0.0, 1.0, 0.0))).normalized()
    up = (rot_gz @ Vector((0.0, 0.0, 1.0))).normalized()

    cam_x = -left
    cam_y = up
    cam_z = -fwd

    rot4 = Matrix((
        (cam_x.x, cam_y.x, cam_z.x, 0.0),
        (cam_x.y, cam_y.y, cam_z.y, 0.0),
        (cam_x.z, cam_y.z, cam_z.z, 0.0),
        (0.0, 0.0, 0.0, 1.0),
    ))
    cam_obj.matrix_world = Matrix.Translation(pos) @ rot4


def setup_world_hdri(scene, hdr_path: str, strength: float, has_sky: bool):
    world = bpy.data.worlds.new("ComparisonWorld")
    scene.world = world
    world.use_nodes = True
    nt = world.node_tree
    nt.nodes.clear()

    out = nt.nodes.new("ShaderNodeOutputWorld")
    env = nt.nodes.new("ShaderNodeTexEnvironment")
    env.image = bpy.data.images.load(hdr_path, check_existing=True)

    bg_ibl = nt.nodes.new("ShaderNodeBackground")
    bg_ibl.inputs["Strength"].default_value = strength
    nt.links.new(env.outputs["Color"], bg_ibl.inputs["Color"])

    if has_sky:
        nt.links.new(bg_ibl.outputs["Background"], out.inputs["Surface"])
    else:
        # Keep enclosed hall IBL clean and dark backdrop outside walls
        bg_cam = nt.nodes.new("ShaderNodeBackground")
        bg_cam.inputs["Color"].default_value = (0.02, 0.02, 0.025, 1.0)
        bg_cam.inputs["Strength"].default_value = 1.0
        lp = nt.nodes.new("ShaderNodeLightPath")
        mix = nt.nodes.new("ShaderNodeMixShader")
        nt.links.new(lp.outputs["Is Camera Ray"], mix.inputs["Fac"])
        nt.links.new(bg_ibl.outputs["Background"], mix.inputs[1])
        nt.links.new(bg_cam.outputs["Background"], mix.inputs[2])
        nt.links.new(mix.outputs["Shader"], out.inputs["Surface"])


def build_sdf_material(mat_elem, base_dir: Path, name: str):
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    nt = mat.node_tree
    bsdf = nt.nodes.get("Principled BSDF")
    if bsdf is None or mat_elem is None:
        return mat

    diff_el = mat_elem.find("diffuse")
    if diff_el is not None and diff_el.text:
        d = parse_floats(diff_el.text, [0.8, 0.8, 0.8, 1.0])
        bsdf.inputs["Base Color"].default_value = (d[0], d[1], d[2], d[3] if len(d) > 3 else 1.0)

    metal_el = mat_elem.find("pbr/metal")
    if metal_el is not None:
        r_el = metal_el.find("roughness")
        if r_el is not None and r_el.text:
            bsdf.inputs["Roughness"].default_value = float(r_el.text)
        m_el = metal_el.find("metalness")
        if m_el is not None and m_el.text:
            bsdf.inputs["Metallic"].default_value = float(m_el.text)

        alb_el = metal_el.find("albedo_map")
        if alb_el is not None and alb_el.text:
            p = resolve_uri(alb_el.text, base_dir)
            if p:
                tex = nt.nodes.new("ShaderNodeTexImage")
                tex.image = bpy.data.images.load(str(p), check_existing=True)
                nt.links.new(tex.outputs["Color"], bsdf.inputs["Base Color"])

        rm_el = metal_el.find("roughness_map")
        if rm_el is not None and rm_el.text:
            p = resolve_uri(rm_el.text, base_dir)
            if p:
                tex = nt.nodes.new("ShaderNodeTexImage")
                img = bpy.data.images.load(str(p), check_existing=True)
                img.colorspace_settings.name = "Non-Color"
                tex.image = img
                nt.links.new(tex.outputs["Color"], bsdf.inputs["Roughness"])

        nm_el = metal_el.find("normal_map")
        if nm_el is not None and nm_el.text:
            p = resolve_uri(nm_el.text, base_dir)
            if p:
                tex = nt.nodes.new("ShaderNodeTexImage")
                img = bpy.data.images.load(str(p), check_existing=True)
                img.colorspace_settings.name = "Non-Color"
                tex.image = img
                nmap = nt.nodes.new("ShaderNodeNormalMap")
                nt.links.new(tex.outputs["Color"], nmap.inputs["Color"])
                nt.links.new(nmap.outputs["Normal"], bsdf.inputs["Normal"])

    return mat


class GltfCache:
    def __init__(self, scene):
        self.cache_coll = bpy.data.collections.new("_GltfTemplates")
        scene.collection.children.link(self.cache_coll)
        # Exclude templates from rendering via layer collection
        for lc in bpy.context.view_layer.layer_collection.children:
            if lc.collection == self.cache_coll:
                lc.exclude = True
        self.collections: dict[str, object] = {}

    def get_collection(self, path: Path):
        key = str(path.resolve())
        if key in self.collections:
            return self.collections[key]

        before = set(bpy.data.objects)
        bpy.ops.import_scene.gltf(filepath=str(path), loglevel=40)
        raw_added = [o for o in bpy.data.objects if o not in before]
        added = []
        for o in raw_added:
            # Skip hidden bone-shape helper meshes (e.g. Icosphere in glTF_not_exported)
            in_not_exported = any(c.name.startswith("glTF_not_exported") for c in o.users_collection)
            if in_not_exported or o.type == "ARMATURE":
                if in_not_exported:
                    bpy.data.objects.remove(o, do_unlink=True)
                    continue
            added.append(o)
        roots = [o for o in added if o.parent is None]

        tmpl = bpy.data.collections.new(f"_T_{len(self.collections)}_{path.stem[:20]}")
        self.cache_coll.children.link(tmpl)

        # Undo Blender's automatic Y-up -> Z-up Rx(+90) so template matches Gazebo raw mesh frame
        axis_fix = bpy.data.objects.new(name=f"_axis_{path.stem[:18]}", object_data=None)
        axis_fix.rotation_mode = "XYZ"
        axis_fix.rotation_euler = Euler((-math.pi * 0.5, 0.0, 0.0), "XYZ")
        tmpl.objects.link(axis_fix)

        for o in added:
            for c in list(o.users_collection):
                c.objects.unlink(o)
            tmpl.objects.link(o)
        for r in roots:
            r.parent = axis_fix
            r.matrix_parent_inverse = Matrix.Identity(4)

        bpy.context.view_layer.update()
        if _sanitize_coplanar_overlaps is not None:
            _sanitize_coplanar_overlaps(added, path.name)

        self.collections[key] = tmpl
        return tmpl


def spawn_primitive_visual(scene_coll, geom_el, mat_el, base_dir: Path, world_mat: Matrix, name: str):
    mesh = bpy.data.meshes.new(name)
    bm = bmesh.new()
    box_el = geom_el.find("box/size")
    sph_el = geom_el.find("sphere/radius")
    cyl_el = geom_el.find("cylinder")

    if box_el is not None and box_el.text:
        sx, sy, sz = parse_floats(box_el.text, [1.0, 1.0, 1.0])[:3]
        bmesh.ops.create_cube(bm, size=1.0)
        bmesh.ops.scale(bm, vec=(sx, sy, sz), verts=bm.verts)
        uv_layer = bm.loops.layers.uv.verify()
        for f in bm.faces:
            n = f.normal
            ax, ay, az = abs(n.x), abs(n.y), abs(n.z)
            for loop in f.loops:
                co = loop.vert.co
                if az >= ax and az >= ay:
                    u, v = co.x / sx + 0.5, co.y / sy + 0.5
                elif ax >= ay:
                    u, v = co.y / sy + 0.5, co.z / sz + 0.5
                else:
                    u, v = co.x / sx + 0.5, co.z / sz + 0.5
                loop[uv_layer].uv = (u, v)
        bm.to_mesh(mesh)
    elif sph_el is not None and sph_el.text:
        r = float(sph_el.text)
        bmesh.ops.create_uvsphere(bm, u_segments=32, v_segments=16, radius=r)
        bm.to_mesh(mesh)
        mesh.polygons.foreach_set("use_smooth", [True] * len(mesh.polygons))
    elif cyl_el is not None:
        r = float(cyl_el.findtext("radius", "0.5"))
        l = float(cyl_el.findtext("length", "1.0"))
        bmesh.ops.create_cone(bm, cap_ends=True, segments=32, radius1=r, radius2=r, depth=l)
        bm.to_mesh(mesh)
    else:
        bm.free()
        return

    bm.free()
    obj = bpy.data.objects.new(name, mesh)
    obj.matrix_world = world_mat
    mat = build_sdf_material(mat_el, base_dir, f"mat_{name}")
    obj.data.materials.append(mat)
    scene_coll.objects.link(obj)


def spawn_model_element(model_el, parent_mat: Matrix, base_dir: Path, scene_coll, gltf_cache: GltfCache, prefix: str):
    m_name = model_el.attrib.get("name", "model")
    if m_name == "eval_camera":
        return
    m_mat = parent_mat @ pose_to_matrix(model_el.findtext("pose"))

    for link_el in model_el.findall("link"):
        l_name = link_el.attrib.get("name", "link")
        l_mat = m_mat @ pose_to_matrix(link_el.findtext("pose"))

        for vis_el in link_el.findall("visual"):
            v_name = f"{prefix}_{m_name}_{l_name}_{vis_el.attrib.get('name', 'v')}"
            v_mat = l_mat @ pose_to_matrix(vis_el.findtext("pose"))
            geom_el = vis_el.find("geometry")
            if geom_el is None:
                continue

            mesh_el = geom_el.find("mesh")
            if mesh_el is not None:
                uri = mesh_el.findtext("uri", "").strip()
                scale = parse_floats(mesh_el.findtext("scale"), [1.0, 1.0, 1.0])[:3]
                mesh_path = resolve_uri(uri, base_dir)
                if mesh_path is None:
                    print(f"[cycles] WARNING: Missing mesh '{uri}' (base={base_dir})", flush=True)
                    continue
                ext = mesh_path.suffix.lower()
                s_mat = Matrix.Diagonal((scale[0], scale[1], scale[2], 1.0))
                if ext in (".glb", ".gltf"):
                    tmpl = gltf_cache.get_collection(mesh_path)
                    inst = bpy.data.objects.new(v_name, None)
                    inst.instance_type = "COLLECTION"
                    inst.instance_collection = tmpl
                    inst.matrix_world = v_mat @ s_mat
                    scene_coll.objects.link(inst)
                elif ext == ".stl":
                    before = set(bpy.data.objects)
                    bpy.ops.wm.stl_import(filepath=str(mesh_path))
                    added = [o for o in bpy.data.objects if o not in before]
                    mat_el = vis_el.find("material")
                    mat = build_sdf_material(mat_el, base_dir, f"mat_{v_name}") if mat_el is not None else None
                    for o in added:
                        for c in list(o.users_collection):
                            c.objects.unlink(o)
                        scene_coll.objects.link(o)
                        o.matrix_world = v_mat @ s_mat
                        if mat is not None and o.data is not None:
                            o.data.materials.clear()
                            o.data.materials.append(mat)
            else:
                spawn_primitive_visual(scene_coll, geom_el, vis_el.find("material"), base_dir, v_mat, v_name)


def spawn_light_element(light_el, scene_coll):
    ltype = light_el.attrib.get("type", "point").lower()
    name = light_el.attrib.get("name", "light")
    pose_mat = pose_to_matrix(light_el.findtext("pose"))
    diff = parse_floats(light_el.findtext("diffuse"), [1.0, 1.0, 1.0, 1.0])
    intensity = float(light_el.findtext("intensity", "1.0"))
    direction = parse_floats(light_el.findtext("direction"), [0.0, 0.0, -1.0])[:3]
    cast_shadows = light_el.findtext("cast_shadows", "true").strip().lower() in ("true", "1")

    if ltype == "directional":
        bl_type = "SUN"
    elif ltype == "spot":
        bl_type = "SPOT"
    else:
        bl_type = "POINT"

    ldata = bpy.data.lights.new(name=name, type=bl_type)
    ldata.color = (max(0.0, min(1.0, diff[0])), max(0.0, min(1.0, diff[1])), max(0.0, min(1.0, diff[2])))
    ldata.use_shadow = cast_shadows

    if bl_type == "SUN":
        ldata.energy = max(intensity, 0.05) * 3.0 * DIAG["sun_scale"]
        ldata.angle = math.radians(DIAG["sun_angle_deg"])
    elif bl_type == "POINT":
        ldata.energy = max(intensity, 0.05) * 60.0
        ldata.shadow_soft_size = 0.12
    else:
        ldata.energy = max(intensity, 0.05) * 30.0
        ldata.shadow_soft_size = 0.20
        inner = float(light_el.findtext("spot/inner_angle", "0.6"))
        outer = float(light_el.findtext("spot/outer_angle", "1.0"))
        outer = max(0.08, min(math.pi - 0.02, outer))
        inner = max(0.02, min(outer, inner))
        ldata.spot_size = outer
        if DIAG["spot_cone"] == "legacy":
            # Earlier translation: blend taken from the ratio of the angles, which leaves the
            # light at full strength well outside the SDF inner cone.
            ldata.spot_blend = max(0.08, min(1.0, 1.0 - inner / max(outer, 0.01)))
        else:
            # SDF fades a spot linearly in cos(angle) between the inner and outer cones
            # (<falloff> 1.0, as rendered by Ogre). Cycles fades with a smoothstep over
            # cos(angle) in [c_o, c_o + (1 - c_o) * spot_blend]; spanning the same interval
            # puts the fade, and its half-intensity angle, where SDF puts it.
            c_o = math.cos(outer / 2.0)
            c_i = math.cos(inner / 2.0)
            ldata.spot_blend = max(0.0, min(1.0, (c_i - c_o) / max(1.0 - c_o, 1e-6)))

    lobj = bpy.data.objects.new(name=name, object_data=ldata)
    scene_coll.objects.link(lobj)

    loc, rot_q, _ = pose_mat.decompose()
    lobj.location = loc
    local_dir = Vector(direction)
    if local_dir.length_squared < 1e-8:
        local_dir = Vector((0.0, 0.0, -1.0))
    world_dir = (rot_q @ local_dir).normalized()

    if bl_type in ("SUN", "SPOT"):
        lobj.rotation_mode = "QUATERNION"
        lobj.rotation_quaternion = Vector((0.0, 0.0, -1.0)).rotation_difference(world_dir)


def render_scene_entry(sc: dict, samples: int):
    t0 = time.monotonic()
    print(f"\n[cycles] === Rendering {sc['id']} ===", flush=True)
    clear_scene()
    scene = bpy.context.scene
    configure_cycles(scene, samples=samples, width=1280, height=720)

    scene_coll = bpy.data.collections.new("GazeboScene")
    scene.collection.children.link(scene_coll)
    gltf_cache = GltfCache(scene)

    sdf_path = Path(sc["sdf"])
    tree = ET.parse(sdf_path)
    world = tree.getroot().find("world")
    if world is None:
        raise RuntimeError(f"No <world> in {sdf_path}")

    DIAG["sun_angle_deg"] = float(sc.get("sun_angle_deg", 1.8))
    for light_el in world.findall("light"):
        spawn_light_element(light_el, scene_coll)

    for model_el in world.findall("model"):
        spawn_model_element(model_el, Matrix.Identity(4), sdf_path.parent, scene_coll, gltf_cache, "w")

    for inc_el in world.findall("include"):
        inc_uri = inc_el.findtext("uri", "").strip()
        inc_name = inc_el.findtext("name", "inc").strip()
        inc_mat = pose_to_matrix(inc_el.findtext("pose"))
        model_dir = resolve_uri(inc_uri, sdf_path.parent)
        if model_dir is None or not model_dir.is_dir():
            print(f"[cycles] WARNING: Missing include '{inc_uri}'", flush=True)
            continue
        msdf = find_model_sdf(model_dir)
        if msdf is None:
            print(f"[cycles] WARNING: No SDF in '{model_dir}'", flush=True)
            continue
        mtree = ET.parse(msdf)
        for sub_m in mtree.getroot().findall("model"):
            spawn_model_element(sub_m, inc_mat, model_dir, scene_coll, gltf_cache, inc_name)

    setup_world_hdri(
        scene, sc["hdr"], float(sc["blender_hdr_strength"]) * DIAG["world_scale"], bool(sc["has_sky"])
    )
    set_gazebo_camera(scene, DIAG["camera_pose"] or sc["camera_pose"], float(sc["hfov"]))

    if DIAG["save_blend"]:
        blend_path = Path(DIAG["save_blend"]).expanduser().resolve()
        blend_path.parent.mkdir(parents=True, exist_ok=True)
        bpy.ops.wm.save_as_mainfile(filepath=str(blend_path))
        print(f"[cycles] Saved .blend to {blend_path}", flush=True)

    if DIAG["interactive"]:
        # Switch the 3D viewport into camera view + rendered Cycles preview for interactive inspection.
        scene.cycles.preview_samples = 64
        scene.cycles.use_preview_denoising = True
        for window in bpy.context.window_manager.windows:
            for area in window.screen.areas:
                if area.type == "VIEW_3D":
                    space = area.spaces.active
                    space.shading.type = "RENDERED"
                    space.region_3d.view_perspective = "CAMERA"
        dt = time.monotonic() - t0
        print(f"[cycles] Loaded {sc['id']} for interactive Blender viewport in {dt:.1f}s", flush=True)
        return

    if DIAG["suffix"]:
        # Diagnostic variants never overwrite the reference renders.
        out_dir = ROOT / "diag"
        out_path = out_dir / f"cycles_{sc['id'][:2]}_{DIAG['suffix']}.png"
    else:
        out_dir = OUT_DIR
        out_path = OUT_DIR / f"{sc['id']}.png"
    out_dir.mkdir(parents=True, exist_ok=True)
    scene.render.filepath = str(out_path)
    bpy.ops.render.render(write_still=True)
    dt = time.monotonic() - t0
    print(f"[cycles] Saved {out_path} in {dt:.1f}s", flush=True)


# Diagnostic scale factors for isolating lighting components (1.0 = reference render).
DIAG = {"sun_scale": 1.0, "world_scale": 1.0, "suffix": "", "spot_cone": "sdf", "camera_pose": "",
        "sun_angle_deg": 1.8, "interactive": False, "save_blend": ""}


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", default=None, help="Optional scene id filter")
    ap.add_argument("--samples", type=int, default=128)
    ap.add_argument("--sun-scale", type=float, default=1.0, help="Diagnostic: scale directional lights")
    ap.add_argument("--world-scale", type=float, default=1.0, help="Diagnostic: scale the HDRI world")
    ap.add_argument("--out-suffix", default="", help="Diagnostic: write diag/cycles_<NN>_<suffix>.png")
    ap.add_argument("--spot-cone", default="sdf", choices=["sdf", "legacy"],
                    help="Spot cone fade: 'sdf' follows the SDF inner/outer cones, 'legacy' is the earlier translation")
    ap.add_argument("--camera-pose", default="", help='Diagnostic: override the camera pose "x y z roll pitch yaw"')
    ap.add_argument("--interactive", action="store_true", help="Build scene for Blender GUI without rendering a PNG")
    ap.add_argument("--save-blend", default="", help="Optionally save the built scene as a .blend file")
    args = ap.parse_args(argv)
    DIAG.update(sun_scale=args.sun_scale, world_scale=args.world_scale, suffix=args.out_suffix,
                spot_cone=args.spot_cone, camera_pose=args.camera_pose,
                interactive=args.interactive, save_blend=args.save_blend)
    if (args.sun_scale != 1.0 or args.world_scale != 1.0 or args.spot_cone != "sdf" or args.camera_pose) \
            and not args.out_suffix and not args.interactive:
        raise SystemExit("diagnostic options require --out-suffix so the reference is not overwritten")

    manifest = json.loads(SCENES_JSON.read_text(encoding="utf-8"))
    for item in manifest:
        for k in ("sdf", "hdr", "filament_hdr", "bevy_tonemap_lut"):
            if item.get(k) and not Path(item[k]).is_absolute():
                item[k] = str((ROOT / item[k]).resolve())
    for sc in manifest:
        if args.scene and sc["id"] != args.scene:
            continue
        render_scene_entry(sc, samples=args.samples)
        if args.interactive:
            break


if __name__ == "__main__":
    main()
