"""Runs inside Blender: load the live model files and render a photograph-like still. Called by genset.tools.render."""
import json
import math
import struct
import sys
from pathlib import Path

import bpy
import numpy as np
from mathutils import Matrix, Vector

args = json.loads(sys.argv[sys.argv.index("--") + 1])
DATA = Path(args["data"])
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
FINISH = args["finish"]


def material(name):
    if name in bpy.data.materials:
        return bpy.data.materials[name]
    rgb, metal, rough = FINISH.get(name, FINISH["steel"])
    lin = lambda c: c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4
    col = tuple(lin(((rgb >> s) & 255) / 255) for s in (16, 8, 0)) + (1,)
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    nt = m.node_tree
    b = nt.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = col
    b.inputs["Metallic"].default_value = metal
    b.inputs["Roughness"].default_value = max(rough, 0.18)
    if name == "glass":
        b.inputs["Transmission Weight"].default_value = 0.9
        b.inputs["Roughness"].default_value = 0.02
    noise = nt.nodes.new("ShaderNodeTexNoise")            # faint variation so large painted faces do not look like plastic
    noise.inputs["Scale"].default_value = 3.0
    ramp = nt.nodes.new("ShaderNodeMapRange")
    ramp.inputs["To Min"].default_value = max(rough, 0.18) * 0.85
    ramp.inputs["To Max"].default_value = min(1.0, max(rough, 0.18) * 1.2)
    nt.links.new(noise.outputs["Fac"], ramp.inputs["Value"])
    nt.links.new(ramp.outputs["Result"], b.inputs["Roughness"])
    if args.get("cut"):                                  # hide one side of a plane, paint the inside faces flat
        axis, at, keep_high = args["cut"]
        geo = nt.nodes.new("ShaderNodeNewGeometry")
        sep = nt.nodes.new("ShaderNodeSeparateXYZ")
        gt = nt.nodes.new("ShaderNodeMath"); gt.operation = "LESS_THAN" if keep_high else "GREATER_THAN"; gt.inputs[1].default_value = at / 1000
        tr = nt.nodes.new("ShaderNodeBsdfTransparent")
        cap = nt.nodes.new("ShaderNodeBsdfDiffuse"); cap.inputs["Color"].default_value = tuple(0.55 * c + 0.45 * k for c, k in zip(col, (0.58, 0.06, 0.004, 1)))
        a, c = nt.nodes.new("ShaderNodeMixShader"), nt.nodes.new("ShaderNodeMixShader")
        out = nt.nodes["Material Output"]
        nt.links.new(geo.outputs["Position"], sep.inputs[0]); nt.links.new(sep.outputs["XYZ".index(axis.upper())], gt.inputs[0])
        nt.links.new(geo.outputs["Backfacing"], a.inputs[0]); nt.links.new(b.outputs[0], a.inputs[1]); nt.links.new(cap.outputs[0], a.inputs[2])
        nt.links.new(gt.outputs[0], c.inputs[0]); nt.links.new(a.outputs[0], c.inputs[1]); nt.links.new(tr.outputs[0], c.inputs[2])
        nt.links.new(c.outputs[0], out.inputs[0])
    return m


lo, hi = np.full(3, 1e9), np.full(3, -1e9)
count = 0
for sub in args["subs"]:
    for f in sorted((DATA / sub).glob("*.part")):
        raw = f.read_bytes()
        n = struct.unpack("<I", raw[4:8])[0]
        h = json.loads(raw[8:8 + n])
        if h.get("cover") and not args["covers"]:
            continue
        o = 8 + n
        pos = np.frombuffer(raw, "<f4", h["nv"] * 3, o).reshape(-1, 3) / 1000; o += h["nv"] * 12
        nrm = np.frombuffer(raw, "i1", h["nv"] * 4, o).reshape(-1, 4)[:, :3] / 127.0; o += h["nv"] * 4
        idx = np.frombuffer(raw, "<u4", h["ni"], o).astype(np.int32); o += h["ni"] * 4
        inst = np.frombuffer(raw, "<f4", h["n"] * 16, o).reshape(-1, 4, 4)
        me = bpy.data.meshes.new(h["id"])
        nt = len(idx) // 3
        me.vertices.add(len(pos)); me.vertices.foreach_set("co", pos.ravel())
        me.loops.add(len(idx)); me.loops.foreach_set("vertex_index", idx)
        me.polygons.add(nt); me.polygons.foreach_set("loop_start", np.arange(0, nt * 3, 3, dtype=np.int32))
        me.update(calc_edges=True); me.validate()
        me.polygons.foreach_set("use_smooth", np.ones(len(me.polygons), bool))
        if len(me.vertices) == len(nrm):
            me.normals_split_custom_set_from_vertices(nrm.tolist())
        me.materials.append(material(h["finish"]))
        e = np.array(h.get("explode") or (0, 0, 0)) * args["explode"] / 1000
        c = np.array(np.meshgrid(*np.stack([pos.min(0), pos.max(0)]).T)).reshape(3, -1)
        for m in inst:
            t = m.T.astype(float).copy(); t[:3, 3] = t[:3, 3] / 1000 + e
            if args.get("cut"):                          # leave out copies that lie wholly on the hidden side
                axis, at, keep_high = args["cut"]
                w = (t[:3, :3] @ c + t[:3, 3:4])["xyz".index(axis)]
                if (w.max() < at / 1000) if keep_high else (w.min() > at / 1000):
                    continue
            ob = bpy.data.objects.new(h["id"], me)
            ob.matrix_world = Matrix(t.tolist())
            scene.collection.objects.link(ob)
            count += 1
        for m in inst[:: max(1, len(inst) // 24)]:
            p = m.T[:3, :3] @ c + (m.T[:3, 3] / 1000)[:, None]
            lo, hi = np.minimum(lo, p.min(1)), np.maximum(hi, p.max(1))
if args.get("box"):
    b = np.array(args["box"], float).reshape(3, 2) / 1000
    lo, hi = b[:, 0], b[:, 1]
print("objects", count, "bounds", lo.round(2), hi.round(2), flush=True)

if args["ground"]:
    me = bpy.data.meshes.new("ground")
    s, z = 6000, args["ground_z"]
    me.from_pydata([(-s, -s, z), (s, -s, z), (s, s, z), (-s, s, z)], [], [(0, 1, 2, 3)])
    g = bpy.data.materials.new("ground"); g.use_nodes = True
    nt = g.node_tree; b = nt.nodes["Principled BSDF"]
    b.inputs["Roughness"].default_value = 0.85
    no = nt.nodes.new("ShaderNodeTexNoise"); no.inputs["Scale"].default_value = 1.4; no.inputs["Detail"].default_value = 8
    rp = nt.nodes.new("ShaderNodeValToRGB"); k = args["ground_color"]
    rp.color_ramp.elements[0].color = (*[c * 0.82 for c in k], 1); rp.color_ramp.elements[1].color = (*k, 1)
    nt.links.new(no.outputs["Fac"], rp.inputs[0]); nt.links.new(rp.outputs[0], b.inputs["Base Color"])
    me.materials.append(g)
    scene.collection.objects.link(bpy.data.objects.new("ground", me))

w = bpy.data.worlds.new("w"); scene.world = w; w.use_nodes = True
bg = w.node_tree.nodes["Background"]
if args["light"] == "sky":
    sky = w.node_tree.nodes.new("ShaderNodeTexSky")
    kinds = [i.identifier for i in sky.bl_rna.properties["sky_type"].enum_items]
    sky.sky_type = next(k for k in ("MULTIPLE_SCATTERING", "NISHITA", "SINGLE_SCATTERING") if k in kinds)
    sky.sun_elevation, sky.sun_rotation = math.radians(args["sun"][1]), math.radians(args["sun"][0])
    sky.sun_size = math.radians(1.2)
    w.node_tree.links.new(sky.outputs[0], bg.inputs[0]); bg.inputs[1].default_value = args["sky"]
else:
    bg.inputs[0].default_value = (*args["studio"], 1); bg.inputs[1].default_value = 0.9
    size = float(np.linalg.norm(hi - lo))
    c = Vector(((lo + hi) / 2).tolist())
    for d, power, s in (((-0.6, -1.0, 1.1), 26, 0.9), ((1.0, -0.4, 0.7), 10, 0.7), ((0.2, 1.0, 0.9), 12, 0.8)):
        L = bpy.data.lights.new("key", "AREA"); L.shape = "DISK"; L.size = size * s; L.energy = power * size**2
        o = bpy.data.objects.new("key", L); o.location = c + Vector(d).normalized() * size * 1.4
        o.rotation_euler = (c - o.location).to_track_quat("-Z", "Y").to_euler(); scene.collection.objects.link(o)

cam = bpy.data.cameras.new("cam"); co = bpy.data.objects.new("cam", cam); scene.collection.objects.link(co); scene.camera = co
W, H = args["size"]
cam.sensor_width = 36; cam.angle = 2 * math.atan(math.tan(math.radians(args["fov"]) / 2) * max(1.0, W / H)) if W >= H else math.radians(args["fov"])
cam.clip_end = 20000
az, el = math.radians(args["az"]), math.radians(args["el"])
d = Vector((math.sin(az) * math.cos(el), -math.cos(az) * math.cos(el), math.sin(el)))
c = Vector(((lo + hi) / 2).tolist())
rot = (-d).to_track_quat("-Z", "Y") if abs(d.z) < 0.999 else Matrix.Identity(3).to_quaternion()
inv = rot.inverted(); tv = math.tan(math.radians(args["fov"]) / 2); need = 0.3
for i in range(8):
    v = inv @ (Vector([(hi if i >> k & 1 else lo)[k] for k in range(3)]) - c)
    need = max(need, abs(v.y) / tv + v.z, abs(v.x) / (tv * W / H) + v.z)
co.rotation_euler = rot.to_euler(); co.location = c + d * need * args["zoom"]

scene.render.engine = "CYCLES"
cy = scene.cycles
prefs = bpy.context.preferences.addons["cycles"].preferences
for kind in ("OPTIX", "CUDA"):
    try:
        prefs.compute_device_type = kind
        prefs.get_devices()
        got = [x for x in prefs.devices if x.type == kind]
        for x in prefs.devices:
            x.use = x.type == kind
        if got:
            cy.device = "GPU"
            print("rendering on", [x.name for x in got], flush=True)
            break
    except TypeError:
        continue
cy.samples = args["samples"]; cy.use_denoising = True; cy.use_adaptive_sampling = True; cy.adaptive_threshold = 0.015
cy.max_bounces = 8; cy.transparent_max_bounces = 512; cy.caustics_reflective = cy.caustics_refractive = False
scene.view_settings.view_transform = "AgX"
looks = [i.identifier for i in scene.view_settings.bl_rna.properties["look"].enum_items]
scene.view_settings.look = next((k for k in looks if "Medium High Contrast" in k), "None")
scene.view_settings.exposure = args["exposure"]
scene.render.resolution_x, scene.render.resolution_y = W, H
scene.render.filepath = args["out"]; scene.render.image_settings.file_format = "PNG"
bpy.ops.render.render(write_still=True)
