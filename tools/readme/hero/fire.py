"""Step 1 of the README video: a gas fire that burns out, baked to OpenVDB files (Blender 5.2, CPU, about 15 min).

    blender -b --factory-startup -P tools/readme/hero/fire.py -- WORK/fire 150 235 7

Arguments: output folder, resolution, number of frames, random seed. The fuel stops 45 frames before the end.
"""

import bpy, sys, os, random

out, res, n, seed = sys.argv[sys.argv.index("--") + 1 :]
out = os.path.abspath(out)
os.makedirs(out, exist_ok=True)
res, n, seed = int(res), int(n), int(seed)
random.seed(seed)
bpy.ops.wm.read_factory_settings(use_empty=True)
sc = bpy.context.scene
sc.frame_start, sc.frame_end = 1, n
sc.render.fps = 24
bpy.ops.mesh.primitive_cube_add(size=1, location=(0, 0, 1.0))
d = bpy.context.object
d.name = "Domain"
d.scale = (1.3, 1.0, 2.0)
bpy.ops.object.transform_apply(scale=True)
m = d.modifiers.new("F", "FLUID")
m.fluid_type = "DOMAIN"
s = m.domain_settings
s.domain_type = "GAS"
s.resolution_max = res
s.use_adaptive_domain = False
s.cache_directory = out
s.cache_type = "ALL"
s.cache_data_format = "OPENVDB"
s.cache_frame_start, s.cache_frame_end = 1, n
s.alpha = 0.6
s.beta = 2.6
s.vorticity = 0.18
s.burning_rate = 0.62
s.flame_smoke = 0.35
s.flame_vorticity = 0.7
s.flame_ignition = 1.4
s.flame_max_temp = 2.6
s.use_noise = False
s.cfl_condition = 3
for b in ("left", "right", "front", "back", "top"):
    setattr(s, f"use_collision_border_{b}", False)
t = bpy.data.textures.new("n", "CLOUDS")
t.noise_scale = 0.12
for x, y, r in ((0, 0, 0.17), (-0.2, 0.05, 0.11), (0.2, -0.04, 0.12), (0.08, 0.13, 0.08), (-0.1, -0.12, 0.08)):
    bpy.ops.mesh.primitive_uv_sphere_add(radius=r, location=(x, y, 0.05))
    o = bpy.context.object
    o.scale = (1, 1, 0.35)
    bpy.ops.object.transform_apply(scale=True)
    f = o.modifiers.new("F", "FLUID")
    f.fluid_type = "FLOW"
    g = f.flow_settings
    g.flow_type = "FIRE"
    g.flow_behavior = "INFLOW"
    g.fuel_amount = 1.25
    g.surface_distance = 1.2
    g.use_initial_velocity = True
    g.velocity_coord = (random.uniform(-0.2, 0.2), random.uniform(-0.2, 0.2), 0.5)
    g.use_texture = True
    g.noise_texture = t
    g.texture_size = 0.35
    for k in range(1, n + 1, 5):
        g.texture_offset = random.uniform(0, 3)
        g.keyframe_insert("texture_offset", frame=k)
    OFF = n - 45
    for fr, fu in ((1, 1.25), (OFF, 1.25), (OFF + 14, 0.0)):
        g.fuel_amount = fu
        g.keyframe_insert("fuel_amount", frame=fr)
    for fr, on in ((1, True), (OFF + 13, True), (OFF + 14, False)):
        g.use_inflow = on
        g.keyframe_insert("use_inflow", frame=fr)
bpy.context.view_layer.objects.active = d
for o in bpy.data.objects:
    o.select_set(o is d)
bpy.ops.wm.save_as_mainfile(filepath=out + "/sim.blend")
with bpy.context.temp_override(object=d, active_object=d):
    print(bpy.ops.fluid.bake_all())
