"""Step 4 of the README video: the robot walks in and puts out the burning letters (Blender 5.2, OptiX GPU).

    blender -b --factory-startup -P tools/readme/hero/scene.py -- WORK FIRST LAST STEP SCALE_PERCENT SAMPLES

WORK holds fire/ (fire.py), links.blend (links.py) and walk.npz (walk.py). Frames go to WORK/frames, 24 per second.
README settings: frames 24 to 206, scale 60, 72 samples. One frame takes 10 to 20 s on an RTX 3090.
FONT (environment variable) is a font file with Hangul. Default: Noto Sans CJK Black on Arch Linux.
The water follows ballistic paths, but the fire going out is an illustration: each fire has a fixed end time.
"""

import bpy, sys, os, math, glob
import numpy as np
from mathutils import Vector, Matrix

a = sys.argv[sys.argv.index("--") + 1 :]
R = os.path.abspath(a[0])
f0, f1, st, pct, spp = map(int, a[1:6])
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "sim", "firescenes"))
import bhl

bpy.ops.wm.open_mainfile(filepath=R + "/links.blend")
for mm in bpy.data.materials:
    if mm.name == "pla_red":
        mm.node_tree.nodes["Principled BSDF"].inputs["Base Color"].default_value = (0.2, 0.006, 0.007, 1)
    if mm.name == "alu":
        mm.node_tree.nodes["Principled BSDF"].inputs["Roughness"].default_value = 0.42
sc = bpy.context.scene
W = bpy.data.worlds.new("w")
sc.world = W
W.use_nodes = True
W.node_tree.nodes["Background"].inputs[0].default_value = (0.004, 0.005, 0.008, 1)
# ---- wet concrete floor
bpy.ops.mesh.primitive_plane_add(size=40)
fl = bpy.context.object
fm = bhl.mat("wet", (0.02, 0.02, 0.022))
fl.data.materials.append(fm)
nt = fm.node_tree
P = nt.nodes["Principled BSDF"]
N = lambda t: nt.nodes.new("ShaderNode" + t)
tc = N("TexCoord")
n1 = N("TexNoise")
n1.inputs["Scale"].default_value = 1.3
n1.inputs["Detail"].default_value = 8
r1 = N("ValToRGB")
r1.color_ramp.elements[0].position = 0.44
r1.color_ramp.elements[0].color = (0.05,) * 3 + (1,)
r1.color_ramp.elements[1].position = 0.62
r1.color_ramp.elements[1].color = (0.42,) * 3 + (1,)
n2 = N("TexNoise")
n2.inputs["Scale"].default_value = 55
n2.inputs["Detail"].default_value = 6
b = N("Bump")
b.inputs["Strength"].default_value = 0.10
b.inputs["Distance"].default_value = 0.004
for n in (n1, n2):
    nt.links.new(tc.outputs["Object"], n.inputs["Vector"])
nt.links.new(n1.outputs[0], r1.inputs[0])
nt.links.new(r1.outputs[0], P.inputs["Roughness"])
nt.links.new(n2.outputs[0], b.inputs["Height"])
nt.links.new(b.outputs[0], P.inputs["Normal"])
bpy.ops.mesh.primitive_plane_add(size=30, location=(0, 3.4, 0), rotation=(math.pi / 2, 0, 0))
wl = bpy.context.object
wl.data.materials.append(bhl.mat("wall", (0.022, 0.02, 0.02), rough=0.8))
# ---- fire from the baked simulation
vd = sorted(glob.glob(R + "/fire/data/*.vdb"))


def firemat(k, smoke, col=0.05):
    m = bpy.data.materials.new("fire")
    m.use_nodes = True
    t = m.node_tree
    t.nodes.clear()
    o = t.nodes.new("ShaderNodeOutputMaterial")
    v = t.nodes.new("ShaderNodeVolumePrincipled")
    a = t.nodes.new("ShaderNodeAttribute")
    a.attribute_name = FG
    d = t.nodes.new("ShaderNodeAttribute")
    d.attribute_name = DG
    c = t.nodes.new("ShaderNodeValToRGB")
    e = c.color_ramp.elements
    e[0].position = 0
    e[0].color = (0.6, 0.03, 0.002, 1)
    e[1].position = 1
    e[1].color = (1, 0.62, 0.22, 1)
    x = e.new(0.35)
    x.color = (1, 0.13, 0.012, 1)
    x = e.new(0.7)
    x.color = (1, 0.32, 0.05, 1)
    pw = t.nodes.new("ShaderNodeMath")
    pw.operation = "POWER"
    pw.inputs[1].default_value = 2.3
    ml = t.nodes.new("ShaderNodeMath")
    ml.operation = "MULTIPLY"
    ml.inputs[1].default_value = k
    ds = t.nodes.new("ShaderNodeMath")
    ds.operation = "MULTIPLY"
    ds.inputs[1].default_value = smoke
    L = t.links.new
    L(a.outputs["Fac"], c.inputs[0])
    L(a.outputs["Fac"], pw.inputs[0])
    tc = t.nodes.new("ShaderNodeTexCoord")
    sp = t.nodes.new("ShaderNodeSeparateXYZ")
    mr = t.nodes.new("ShaderNodeMapRange")
    mr.inputs["From Max"].default_value = 0.95
    mr.inputs["To Min"].default_value = 0.16
    hm = t.nodes.new("ShaderNodeMath")
    hm.operation = "MULTIPLY"
    L(tc.outputs["Object"], sp.inputs[0])
    L(sp.outputs[2], mr.inputs[0])
    L(mr.outputs[0], hm.inputs[1])
    L(pw.outputs[0], hm.inputs[0])
    L(hm.outputs[0], ml.inputs[0])
    L(ml.outputs[0], v.inputs["Emission Strength"])
    L(c.outputs[0], v.inputs["Emission Color"])
    L(d.outputs["Fac"], ds.inputs[0])
    fd = t.nodes.new("ShaderNodeMapRange")
    fd.inputs["From Min"].default_value = 1.0
    fd.inputs["From Max"].default_value = 1.9
    fd.inputs["To Min"].default_value = 1
    fd.inputs["To Max"].default_value = 0
    fm_ = t.nodes.new("ShaderNodeMath")
    fm_.operation = "MULTIPLY"
    L(sp.outputs[2], fd.inputs[0])
    L(fd.outputs[0], fm_.inputs[1])
    L(ds.outputs[0], fm_.inputs[0])
    L(fm_.outputs[0], v.inputs["Density"])
    v.inputs["Density Attribute"].default_value = ""
    v.inputs["Color"].default_value = (col, col * 0.97, col * 0.94, 1)
    L(v.outputs[0], o.inputs["Volume"])
    return m


TMP = []
K = 20
tmp = bpy.data.volumes.new("t")
tmp.filepath = vd[-1]
tmp.grids.load()
G = [g.name for g in tmp.grids]
FG = next(g for g in G if g.startswith("flame"))
DG = next(g for g in G if g.startswith("density"))


def fire(x, y, s, fr, rot=0, k=K, smoke=0.5, light=60, sz=1.0, col=0.05):
    v = bpy.data.volumes.new("fire")
    v.filepath = vd[min(len(vd) - 1, fr)]
    o = bpy.data.objects.new("fire", v)
    sc.collection.objects.link(o)
    TMP.append(o)
    o.matrix_world = (
        Matrix.Translation((x, y, 0))
        @ Matrix.Rotation(math.radians(rot), 4, "Z")
        @ Matrix.Diagonal((s, s, s * sz, 1))
        @ Matrix.Translation((-0.675, -0.49, 0))
    )
    v.materials.append(firemat(k / s, smoke / s, col))
    if light:
        bpy.ops.object.light_add(type="POINT", location=(x, y, 0.38 * s * sz))
        l = bpy.context.object.data
        l.energy = 1.0 * light * s * s
        l.color = (1, 0.36, 0.09)
        l.shadow_soft_size = 0.22 * s
        LT = bpy.context.object
        LT.visible_glossy = False
        LT.visible_camera = False
        TMP.append(LT)


# ---- letters
def text(s, x, y, size, m, z=0, ext=0.05, align="CENTER"):
    bpy.ops.object.text_add(location=(x, y, z))
    o = bpy.context.object
    o.rotation_euler.x = math.pi / 2
    c = o.data
    c.body = s
    c.font = bpy.data.fonts.load(FONT)
    c.size = size
    c.extrude = ext
    c.bevel_depth = 0.008
    c.bevel_resolution = 3
    c.align_x = align
    c.materials.append(m)
    bpy.context.view_layer.update()
    hh = o.dimensions.y
    c.size *= size / hh
    bpy.context.view_layer.update()
    zz = min((o.matrix_world @ Vector(q)).z for q in o.bound_box)
    o.location.z += z - zz
    return o


FONT = os.environ.get("FONT", "/usr/share/fonts/noto-cjk/NotoSansCJK-Black.ttc")


def area(loc, e, size, col, tgt, gl=True):
    bpy.ops.object.light_add(type="AREA", location=loc)
    l = bpy.context.object
    l.data.energy, l.data.size, l.data.color = e, size, col
    l.rotation_euler = (Vector(tgt) - Vector(loc)).to_track_quat("-Z", "Y").to_euler()
    l.visible_glossy = gl


def cam(loc, tgt, lens):
    bpy.ops.object.camera_add(location=loc)
    c = bpy.context.object
    sc.camera = c
    c.rotation_euler = (Vector(tgt) - Vector(loc)).to_track_quat("-Z", "Y").to_euler()
    c.data.lens = lens


cool = (0.55, 0.7, 1)
dark = bhl.mat("letterd", (0.16, 0.15, 0.15), rough=0.36, metal=0.9)
text("소방", 0.42, 0.5, 0.78, dark)
area((-2.4, -1.5, 1.4), 55, 0.9, cool, (-0.95, -0.25, 0.5))
area((-0.2, -2.0, 0.7), 30, 0.8, (1, 0.5, 0.2), (-0.95, -0.25, 0.45))
WARM = bpy.context.object
area((0.7, -3, 1.7), 20, 1.6, (0.75, 0.85, 1), (0.42, 0.5, 0.45))
KEY = bpy.context.object
area((1.7, 1.9, 1.5), 1, 1.0, cool, (0.4, 0.6, 0.7))
BACK = bpy.context.object
BACK.visible_glossy = False
cam((0, -4.6, 0.34), (0, 0, 0.50), 64)
D = np.load(R + "/walk.npz")
T = D["T"]
L = [str(x) for x in D["L"]]
FPS = 24
s0 = int(2.95 * FPS)
b = T[s0, 0]
yaw = math.atan2(b[1, 0], b[0, 0])
A = Matrix.Rotation(math.radians(-6) - yaw, 4, "Z")
p = A @ Vector((b[0, 3], b[1, 3], 0))
A = Matrix.Translation((-0.93 - p.x, -0.22 - p.y, 0)) @ A
head = lambda f: A @ Matrix(T[min(max(f, 0), len(T) - 1), 0].tolist())
# fires: x, y, size, rotation, time when the water puts each one out
FI = [
    (-0.17, 0.03, 0.25, 30, 4.15),
    (-0.15, 0.98, 0.56, 0, 4.75),
    (0.2, 1.08, 0.68, 80, 5.05),
    (0.55, 0.98, 0.62, 160, 5.4),
    (0.9, 1.08, 0.74, 240, 5.75),
    (1.3, 0.98, 0.6, 320, 6.15),
    (1.12, 0.12, 0.24, 200, 6.45),
]
T0, T1 = 3.55, 6.75
key = [
    (3.55, (-0.17, 0.03, 0.02)),
    (4.15, (-0.15, 0.03, 0.05)),
    (4.5, (-0.1, 0.44, 0.35)),
    (5.05, (0.22, 0.44, 0.5)),
    (5.4, (0.55, 0.44, 0.42)),
    (5.75, (0.9, 0.44, 0.5)),
    (6.1, (1.25, 0.44, 0.3)),
    (6.45, (1.12, 0.12, 0.06)),
    (6.8, (1.1, 0.12, 0.02)),
]


def tgt(t):
    for (a, p), (b, q) in zip(key, key[1:]):
        if t <= b:
            u = max(0, (t - a) / (b - a))
            u = u * u * (3 - 2 * u)
            return Vector(p).lerp(Vector(q), u)
    return Vector(key[-1][1])


rg = np.random.default_rng(5)
PT = []
g = 9.81
for i in range(int((T1 - T0) * 2600)):
    t = T0 + i / 2600
    h = head(int(t * FPS))
    p = h @ Vector((0.10, 0, sc["top"] + 0.045))
    q = tgt(t)
    d = q - p
    fl = 0.20 + 0.17 * d.length
    v = Vector((d.x / fl, d.y / fl, d.z / fl + g * fl / 2))
    k = 1 + rg.normal(0, 0.016)
    v = v * k + Vector(rg.normal(0, 0.045, 3).tolist())
    PT.append((t, p, v, float(rg.uniform(0.0011, 0.0030)), fl, rg.normal(0, 1, 6)))
wm = bhl.mat("water", (0.85, 0.93, 1), rough=0.03, transmission=1.0)
w = wm.node_tree.nodes["Principled BSDF"]
w.inputs["IOR"].default_value = 1.33
w.inputs["Emission Color"].default_value = (0.6, 0.8, 1, 1)
w.inputs["Emission Strength"].default_value = 0.10
bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=2, radius=1)
o = bpy.context.object
bv = np.array([v.co[:] for v in o.data.vertices])
bf = np.array([x.vertices[:] for x in o.data.polygons])
bpy.data.objects.remove(o)


def water(t):
    C = []
    for a, p, v, r, fl, n in PT:
        u = t - a
        if u < 0 or u > fl + 0.5:
            continue
        if u < fl:
            c = p + v * u + Vector((0, 0, -g / 2 * u * u))
            vv = v + Vector((0, 0, -g * u))
            if c.z > 0.004:
                C.append((c, vv, r, min(5.0, 1 + vv.length * 0.011 / r * 0.6)))
        elif n[5] > -0.3:  # splash
            u -= fl
            c0 = p + v * fl + Vector((0, 0, -g / 2 * fl * fl))
            vs = Vector((n[0] * 0.5, -abs(n[1]) * 0.55 if c0.y > 0.3 else n[1] * 0.4, abs(n[2]) * 0.9 + 0.3))
            c = c0 + vs * u + Vector((0, 0, -g / 2 * u * u))
            if c.z > 0.003:
                C.append((c, vs + Vector((0, 0, -g * u)), r * 0.55, 1.6))
    if not C:
        return
    V = []
    F = []
    for k, (c, vv, r, st_) in enumerate(C):
        d = np.array(vv.normalized())
        V.append(np.array(c) + r * (bv + np.outer(bv @ d, d) * (st_ - 1)))
        F.append(bf + k * len(bv))
    m = bpy.data.meshes.new("w")
    m.from_pydata(np.concatenate(V).tolist(), [], np.concatenate(F).tolist())
    m.materials.append(wm)
    m.polygons.foreach_set("use_smooth", [True] * len(m.polygons))
    o = bpy.data.objects.new("w", m)
    sc.collection.objects.link(o)
    TMP.append(o)


em = bhl.mat("ember", (0, 0, 0), emission=(1, 0.2, 0.02), strength=7)
EB = [
    (
        rg.uniform(-0.4, 1.5),
        rg.uniform(-0.2, 0.9),
        rg.uniform(0, 3),
        rg.uniform(0.25, 0.6),
        rg.uniform(0, 6.3),
        float(rg.choice([0.0009, 0.0012, 0.0018])),
    )
    for _ in range(85)
]


def embers(t):
    V = []
    F = []
    k = 0
    for x, y, ph, sp, a, r in EB:
        u = (t + ph) % 3.0
        born = t - u
        if born > 4.4 + max(0, x) * 1.5:
            continue
        c = np.array([x + 0.09 * math.sin(a + 2.1 * u) + 0.05 * u, y + 0.06 * math.cos(a + 1.7 * u), 0.1 + sp * u])
        q = r * max(0, 1 - u / 3)
        V.append(c + q * bv * np.array([1, 1, 2.2]))
        F.append(bf + k * len(bv))
        k += 1
    if k:
        m = bpy.data.meshes.new("e")
        m.from_pydata(np.concatenate(V).tolist(), [], np.concatenate(F).tolist())
        m.materials.append(em)
        o = bpy.data.objects.new("e", m)
        sc.collection.objects.link(o)
        TMP.append(o)


sm = lambda a, b, t: (lambda u: u * u * (3 - 2 * u))(min(1, max(0, (t - a) / (b - a))))
r_ = sc.render
r_.engine = "CYCLES"
pf = bpy.context.preferences.addons["cycles"].preferences
pf.compute_device_type = "OPTIX"
pf.get_devices()
for d in pf.devices:
    d.use = d.type == "OPTIX"
cy = sc.cycles
cy.device = "GPU"
cy.samples = spp
cy.use_denoising = True
cy.denoiser = "OPTIX"
cy.volume_max_steps = 384
cy.sample_clamp_indirect = 3
cy.max_bounces = 8
cy.volume_bounces = 0
cy.adaptive_threshold = 0.03
r_.use_persistent_data = True
sc.view_settings.view_transform = "AgX"
sc.view_settings.look = "AgX - Medium High Contrast"
r_.resolution_x, r_.resolution_y, r_.resolution_percentage = 2000, 950, pct
r_.image_settings.file_format = "PNG"
os.makedirs(R + "/frames", exist_ok=True)
OFF = 190
for f in range(f0, f1, st):
    t = f / FPS
    for o in TMP:
        dt = o.data
        bpy.data.objects.remove(o)
        if dt.users == 0:
            {bpy.types.Mesh: bpy.data.meshes, bpy.types.Volume: bpy.data.volumes}.get(type(dt), bpy.data.lights).remove(
                dt
            )
    TMP.clear()
    for k, n in enumerate(L):
        bpy.data.objects["L_" + n].matrix_world = A @ Matrix(T[min(f, len(T) - 1), k].tolist())
    al = 0
    for i, (x, y, s, ro, de) in enumerate(FI):
        sf = int(OFF - 6 + (t - de) * FPS) - (i * 13 % 9 if t < de - 1 else 0)
        dead = sm(de, de + 0.55, t)
        al += (1 - dead) / len(FI)
        fl = 1 + 0.16 * math.sin(t * 21 + i * 2) + 0.1 * math.sin(t * 37 + i)
        if sf < len(vd):
            fire(
                x,
                y,
                s,
                max(30, sf) - 1,
                ro,
                smoke=0.5 + 7 * dead,
                light=0 if dead > 0.99 else 45 * (1 - dead) * fl,
                sz=1.1,
                col=0.05 + 0.75 * dead,
            )
    WARM.data.energy = 4 + 28 * al
    KEY.data.energy = 20 + 75 * (1 - al)
    BACK.data.energy = 1 + 150 * (1 - al)
    if t >= T0:
        water(t)
    embers(t)
    r_.filepath = f"{R}/frames/{f:04d}.png"
    bpy.ops.render.render(write_still=True)
    print("DONE", f, flush=True)
