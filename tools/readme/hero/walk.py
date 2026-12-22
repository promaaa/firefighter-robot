"""Step 3 of the README video: a trained policy walks, stops and turns in MuJoCo. Saves the pose of each link, 24 per second.

uv run --extra sim python tools/readme/hero/walk.py WORK/walk.npz s2r_dr050
"""

import sys, os

out, pol = sys.argv[1:3]
os.environ["SIM2SIM_POLICY"] = pol
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "sim", "sim2sim"))
import run as R, numpy as np, mujoco

m = R.load_model()
L = ["base"] + [m.body(i).name for i in range(m.nbody) if m.body(i).name.startswith("leg_")]
d = mujoco.MjData(m)
d.qpos[:] = 0
d.qpos[3] = 1
mujoco.mj_forward(m, d)


def P():
    X = np.zeros((len(L), 4, 4))
    X[:, 3, 3] = 1
    for k, n in enumerate(L):
        b = d.body(n)
        X[k, :3, :3] = b.xmat.reshape(3, 3)
        X[k, :3, 3] = b.xpos
    return X


X0 = np.linalg.inv(P())
d = mujoco.MjData(m)
d.qpos[:3] = R.DEFAULT_BASE_POSITION
d.qpos[7:19] = R.DEFAULT
mujoco.mj_forward(m, d)
pi = R.ort.InferenceSession(str(R.POLICY), providers=["CPUExecutionProvider"])
ri, qi = R._imu_frame_transform(m, d)
a = np.zeros(12, np.float32)
T = []
H = []
W = 3.0  # warm-up walk, cut later
for k in range(int((W + 9.5) / R.POLICY_DT)):
    t = k * R.POLICY_DT - W
    c = (0.34, 0, 0) if t < 2.75 else (0, 0, 0) if t < 3.7 else (0, 0, 0.32) if t < 5.3 else (0, 0, 0)
    o = R.observation(
        np.array(c, np.float32),
        R.quat_mul(d.sensor("imu_quat").data.copy(), qi),
        ri @ d.sensor("imu_gyro").data.copy(),
        d.qpos[7:19],
        d.qvel[6:18],
        a,
    )
    a = pi.run(None, {"obs": o})[0][0]
    d.ctrl[:] = np.clip(R.DEFAULT + R.ACTION_SCALE * a, R.JOINT_LIMITS[:, 0], R.JOINT_LIMITS[:, 1])
    for _ in range(round(R.POLICY_DT / R.PHYSICS_DT)):
        if d.time - W >= len(T) / 24:
            T.append(P() @ X0)
        mujoco.mj_step(m, d)
    x = d.body("base").xmat.reshape(3, 3)
    H.append((t, d.qpos[0], d.qpos[1], d.qpos[2], np.degrees(np.arctan2(x[1, 0], x[0, 0]))))
np.savez(out, T=np.array(T), L=np.array(L))
for h in H[::50]:
    print("t %.1f s  x %.2f  y %.2f  z %.2f  yaw %.0f deg" % h)
