"""Step 2 of the README video: the CAD robot as 13 rigid links (base and 12 leg links), named as in the MJCF.

python tools/readme/step_to_glb.py cad/SOBANG-I_Full_Assembly.step WORK/sobang.glb   # needs cadquery-ocp
blender -b --factory-startup -P tools/readme/hero/links.py -- . WORK/sobang.glb WORK/links.blend
"""

import bpy, sys, os
from mathutils import Vector, Matrix

REPO, GLB, OUT = [os.path.abspath(p) for p in sys.argv[sys.argv.index("--") + 1 :][:3]]
sys.argv = ["x", "--", REPO, GLB, os.path.dirname(OUT)]
sys.path[:0] = [REPO + "/tools/readme", REPO + "/sim/firescenes"]  # render_robot.py reads argv
import bhl, render_robot as rr

bhl.clear()
M = rr.materials()
# measure the floor shift that load() applies
b = rr.load(M)
bpy.context.view_layer.update()
imu = next(o for o in b if o["part"].startswith("imu_link"))
z0 = 0.6168 - imu.matrix_world.translation.z
top = max((o.matrix_world @ Vector(c)).z for o in b for c in o.bound_box)
G = {}
for o in b:
    G.setdefault(next((n.split(" <")[0] for n in rr.names(o) if n.startswith("leg_")), "base"), []).append(o)
G["base"] += rr.camera(M, top)
bpy.context.view_layer.update()
al = [o for v in G.values() for o in v]
mw = {o: o.matrix_world.copy() for o in al}
for o in al:
    o.parent = None
    o.matrix_world = mw[o]
    if o.data.users > 1:
        o.data = o.data.copy()
bpy.context.view_layer.update()
for k, v in G.items():
    bpy.ops.object.select_all(action="DESELECT")
    for o in v:
        o.select_set(True)
    bpy.context.view_layer.objects.active = v[0]
    bpy.ops.object.convert(target="MESH")
    bpy.ops.object.join()
    j = bpy.context.object
    j.name = "L_" + k
    j.data.transform(Matrix.Translation((0, 0, z0)) @ j.matrix_world)
    j.matrix_world = Matrix()
    print("LINK", k, len(j.data.polygons))
for o in list(bpy.data.objects):
    if o.type == "EMPTY":
        bpy.data.objects.remove(o)
bpy.context.scene["top"] = top + z0
print("Z0", z0, "TOP", top + z0)
bpy.ops.wm.save_as_mainfile(filepath=OUT)
