#!/usr/bin/env python3
"""
walk_pybullet.py - make the custom quadruped trot in PyBullet.

Put this file in the unzipped Quadruped_Full_Test folder (next to
quadruped_full_test.urdf) and run:

    pip install pybullet numpy
    python walk_pybullet.py                  # GUI, live sliders
    python walk_pybullet.py --headless       # no window, prints a summary
    python walk_pybullet.py --sweep          # headless search for settings that walk
    python walk_pybullet.py --record walk.mp4

How it works (no learning involved)
  1. Reads leg geometry (link lengths, foot sphere) straight from the URDF.
  2. Writes quadruped_walk.urdf: same robot, but with widened joint limits and
     realistic effort/velocity (the original +/-10 deg, 1 Nm, 0.5 rad/s are bench
     test values and make walking impossible).
  3. A trot gait generates a foot path per leg (diagonal pairs move together).
  4. Planar inverse kinematics (thigh + knee) turns each foot position into the
     joint angles; the hip joint is held at 0.
  5. PyBullet position control drives the 12 joints.

Everything above the "PyBullet part" line is plain numpy and runs without PyBullet.
Joint angles are simulation angles relative to your CAD reference pose (q = 0),
not physical servo angles (see README: belt/gear mapping is not modelled).
"""
import argparse
import math
import os
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np

LEGS = ["FL", "FR", "RL", "RR"]
# Trot: diagonal pairs (FL+RR) and (FR+RL) are half a cycle apart.
TROT_PHASE = {"FL": 0.0, "RR": 0.0, "FR": 0.5, "RL": 0.5}

DEFAULTS = dict(
    freq=2.0,          # gait cycles per second
    step_length=0.05,  # m, foot travel front-to-back during stance
    step_height=0.025, # m, foot lift during swing
    duty=0.6,          # fraction of the cycle a foot is on the ground (>0.5 = always 2+ feet down)
    height=0.105,      # m, thigh pivot -> foot centre while standing
    x_shift=0.0,       # m, shift all feet fwd(+)/back(-) vs the thigh pivots (0 is best for COM balance)
    turn=0.0,          # -1..1, differential step length (+ = turn left)
)

# Joint limits written to quadruped_walk.urdf (rad). Check against your hardware!
LIMITS = dict(hip=0.6, thigh=1.2, knee=1.8)


# --------------------------------------------------------------------------- #
#  URDF parsing + kinematics (numpy only)
# --------------------------------------------------------------------------- #
def _vec(s, default="0 0 0"):
    return np.array((s or default).split(), dtype=float)


def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p),
                              math.sin(p), math.cos(y), math.sin(y))
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return Rz @ Ry @ Rx


class Leg:
    """Geometry of one leg, read from the URDF."""

    def __init__(self, root, name):
        self.name = name
        j = {n: root.find(f"./joint[@name='{name}_{n}_joint']")
             for n in ("hip", "thigh", "knee")}
        for n, el in j.items():
            if el is None:
                raise ValueError(f"URDF has no joint {name}_{n}_joint")
        self.hip_xyz = _vec(j["hip"].find("origin").get("xyz"))      # in trunk
        self.thigh_xyz = _vec(j["thigh"].find("origin").get("xyz"))  # in hip link
        self.knee_xyz = _vec(j["knee"].find("origin").get("xyz"))    # in thigh link
        for n in ("hip", "thigh", "knee"):
            rpy = _vec(j[n].find("origin").get("rpy"))
            if np.abs(rpy).max() > 1e-9:
                raise ValueError(f"{name}_{n}_joint has a rotated frame; IK assumes parallel axes")
        axes = [tuple(_vec(j[n].find("axis").get("xyz"))) for n in ("hip", "thigh", "knee")]
        if axes != [(1, 0, 0), (0, 1, 0), (0, 1, 0)]:
            raise ValueError(f"{name}: unexpected joint axes {axes}")
        # foot = the sphere collision in the calf link (in calf frame)
        calf = root.find(f"./link[@name='{name}_calf']")
        foot = None
        for col in calf.findall("collision"):
            sph = col.find("geometry/sphere")
            if sph is not None:
                foot = _vec(col.find("origin").get("xyz"))
                self.foot_radius = float(sph.get("radius"))
        if foot is None:
            raise ValueError(f"{name}_calf has no sphere (foot) collision")
        self.foot_xyz = foot
        # planar (x, z) vectors
        self.v1 = self.knee_xyz[[0, 2]]     # thigh pivot -> knee, thigh frame
        self.v2 = self.foot_xyz[[0, 2]]     # knee -> foot, calf frame
        self.l1 = float(np.hypot(*self.v1))
        self.l2 = float(np.hypot(*self.v2))
        self.a1 = math.atan2(self.v1[1], self.v1[0])
        self.a2 = math.atan2(self.v2[1], self.v2[0])

    # forward kinematics, foot (x, z) relative to thigh pivot, for thigh/knee angles
    def fk(self, q_thigh, q_knee):
        def R(t):
            c, s = math.cos(t), math.sin(t)
            return np.array([[c, s], [-s, c]])
        return R(q_thigh) @ self.v1 + R(q_thigh + q_knee) @ self.v2

    def ik(self, x, z):
        """Foot target (x forward, z up; z<0 is below the thigh pivot) -> (q_thigh, q_knee)."""
        d = math.hypot(x, z)
        lo, hi = abs(self.l1 - self.l2) + 1e-3, self.l1 + self.l2 - 1e-3
        if d < lo or d > hi:                       # clamp to reachable ring
            k = min(max(d, lo), hi) / d
            x, z, d = x * k, z * k, d * k
        cos_g = (d * d - self.l1 ** 2 - self.l2 ** 2) / (2 * self.l1 * self.l2)
        g = math.acos(max(-1.0, min(1.0, cos_g)))   # + branch = same knee bend as the CAD pose
        A = math.atan2(z, x) - math.atan2(self.l2 * math.sin(g), self.l1 + self.l2 * math.cos(g))
        q1 = self.a1 - A
        q2 = (self.a2 - self.a1) - g
        wrap = lambda a: (a + math.pi) % (2 * math.pi) - math.pi
        return wrap(q1), wrap(q2)

    def foot_at_zero(self):
        return self.fk(0.0, 0.0)


def load_legs(urdf_path):
    root = ET.parse(urdf_path).getroot()
    return {n: Leg(root, n) for n in LEGS}


# --------------------------------------------------------------------------- #
#  Gait generator
# --------------------------------------------------------------------------- #
def foot_target(phase, p, scale=1.0, side_gain=1.0):
    """Foot (x, z) relative to the thigh pivot for gait phase in [0,1)."""
    S = p["step_length"] * scale * side_gain
    H = p["step_height"] * scale
    duty = p["duty"]
    x0, z0 = p["x_shift"], -p["height"]
    phase %= 1.0
    if phase < duty:                      # stance: foot moves backward relative to the body
        s = phase / duty
        return x0 + S / 2 - S * s, z0
    u = (phase - duty) / (1 - duty)       # swing: cycloid (zero speed at lift-off / touch-down)
    x = x0 - S / 2 + S * (u - math.sin(2 * math.pi * u) / (2 * math.pi))
    z = z0 + H * (1 - math.cos(2 * math.pi * u)) / 2
    return x, z


def joint_targets(legs, t, p, scale=1.0):
    """dict joint_name -> target angle (rad) at time t (s)."""
    out = {}
    for name, leg in legs.items():
        gain = 1.0 - p["turn"] if name[1] == "L" else 1.0 + p["turn"]
        phase = t * p["freq"] + TROT_PHASE[name]
        x, z = foot_target(phase, p, scale, gain)
        q1, q2 = leg.ik(x, z)
        out[f"{name}_hip_joint"] = 0.0
        out[f"{name}_thigh_joint"] = q1
        out[f"{name}_knee_joint"] = q2
    return out


def stand_targets(legs, p):
    return joint_targets(legs, 0.0, p, scale=0.0)


# --------------------------------------------------------------------------- #
#  Patched URDF (wider limits, sane effort/velocity)
# --------------------------------------------------------------------------- #
def write_patched_urdf(src, dst, effort, velocity):
    tree = ET.parse(src)
    for j in tree.getroot().findall("joint"):
        kind = j.get("name").split("_")[1]            # hip / thigh / knee
        lim = j.find("limit")
        lim.set("lower", f"{-LIMITS[kind]:.6f}")
        lim.set("upper", f"{LIMITS[kind]:.6f}")
        lim.set("effort", f"{effort}")
        lim.set("velocity", f"{velocity}")
    tree.write(dst, encoding="utf-8", xml_declaration=True)
    return dst


# --------------------------------------------------------------------------- #
#  PyBullet part
# --------------------------------------------------------------------------- #
def run_sim(args, gui, label=""):
    import pybullet as p
    import pybullet_data

    src = os.path.abspath(args.urdf)
    legs = load_legs(src)
    dst = os.path.join(os.path.dirname(src), "quadruped_walk.urdf")
    try:
        write_patched_urdf(src, dst, args.force, args.max_vel)
    except OSError:
        import tempfile
        # fall back to a temp dir; meshes must then be absolute
        tmp = os.path.join(tempfile.mkdtemp(), "quadruped_walk.urdf")
        t = ET.parse(src)
        for m in t.getroot().iter("mesh"):
            m.set("filename", os.path.join(os.path.dirname(src), m.get("filename")))
        t.write(tmp)
        dst = write_patched_urdf(tmp, tmp, args.force, args.max_vel)

    gait = {k: getattr(args, k) for k in DEFAULTS}
    dt = 1.0 / args.hz

    cid = p.connect(p.GUI if gui else p.DIRECT)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, -9.81)
    p.setTimeStep(dt)
    p.setPhysicsEngineParameter(numSolverIterations=100, numSubSteps=0)
    plane = p.loadURDF("plane.urdf")
    p.changeDynamics(plane, -1, lateralFriction=1.0)
    # URDF_USE_INERTIA_FROM_FILE: otherwise PyBullet throws away your CAD inertias
    robot = p.loadURDF(dst, [0, 0, 0.3], useFixedBase=False,
                       flags=p.URDF_USE_INERTIA_FROM_FILE)
    p.changeDynamics(robot, -1, linearDamping=0, angularDamping=0)

    jidx, calf_idx = {}, {}
    for i in range(p.getNumJoints(robot)):
        info = p.getJointInfo(robot, i)
        jname = info[1].decode()
        jidx[jname] = i
        if jname.endswith("_knee_joint"):
            calf_idx[jname[:2]] = i
            p.changeDynamics(robot, i, lateralFriction=1.0, linearDamping=0, angularDamping=0)
        else:
            p.changeDynamics(robot, i, linearDamping=0, angularDamping=0)
    names = [f"{l}_{k}_joint" for l in LEGS for k in ("hip", "thigh", "knee")]
    missing = [n for n in names if n not in jidx]
    if missing:
        raise RuntimeError(f"joints not found in loaded robot: {missing}")

    # initial standing pose, then drop the body so the lowest foot just touches the ground
    q0 = stand_targets(legs, gait)
    for n, q in q0.items():
        p.resetJointState(robot, jidx[n], q)
    p.resetBasePositionAndOrientation(robot, [0, 0, 0.3], [0, 0, 0, 1])
    lowest = 1e9
    for l in LEGS:
        ls = p.getLinkState(robot, calf_idx[l], computeForwardKinematics=True)
        pos, orn = np.array(ls[4]), np.array(p.getMatrixFromQuaternion(ls[5])).reshape(3, 3)
        foot = pos + orn @ legs[l].foot_xyz
        lowest = min(lowest, foot[2] - legs[l].foot_radius)
    base_z = 0.3 - lowest + 0.002
    p.resetBasePositionAndOrientation(robot, [0, 0, base_z], [0, 0, 0, 1])

    # live sliders
    sliders = {}
    if gui and args.sliders:
        ranges = dict(freq=(0.5, 4.0), step_length=(-0.08, 0.10), step_height=(0.0, 0.05),
                      duty=(0.5, 0.9), height=(0.08, 0.14), x_shift=(-0.04, 0.04), turn=(-1, 1))
        for k, (lo, hi) in ranges.items():
            sliders[k] = p.addUserDebugParameter(k, lo, hi, gait[k])
    if gui and args.record:
        p.startStateLogging(p.STATE_LOGGING_VIDEO_MP4, args.record)

    n_total = int(args.duration * args.hz) if not gui or args.duration > 0 else 10 ** 9
    settle, ramp = args.settle, args.ramp
    start_xy = None
    max_tilt, fell, fell_t = 0.0, False, None
    t_wall = time.time()
    last_print = -1

    for step in range(n_total):
        t = step * dt
        if sliders:
            for k, sid in sliders.items():
                gait[k] = p.readUserDebugParameter(sid)
        # hold the stance pose for `settle` s, then ramp the gait in over `ramp` s
        if t < settle:
            tgt = stand_targets(legs, gait)
        else:
            scale = min(1.0, (t - settle) / max(ramp, 1e-6))
            tgt = joint_targets(legs, t - settle, gait, scale)
        for n in names:
            p.setJointMotorControl2(robot, jidx[n], p.POSITION_CONTROL, targetPosition=tgt[n],
                                    positionGain=args.kp, velocityGain=args.kd,
                                    force=args.force, maxVelocity=args.max_vel)
        p.stepSimulation()

        pos, orn = p.getBasePositionAndOrientation(robot)
        if start_xy is None and t >= settle:
            start_xy = np.array(pos[:2])
        roll, pitch, _ = p.getEulerFromQuaternion(orn)
        tilt = max(abs(roll), abs(pitch))
        max_tilt = max(max_tilt, tilt)
        if not fell and (pos[2] < 0.045 or tilt > 1.0):
            fell, fell_t = True, t
            if not gui:
                break
            print(f"  [t={t:5.2f}s] robot fell over (z={pos[2]:.3f}, tilt={math.degrees(tilt):.0f} deg)")
        if gui:
            if step % 4 == 0:
                p.resetDebugVisualizerCamera(0.7, 50, -20, pos)
            # keep real-time
            sleep = (t + dt) - (time.time() - t_wall)
            if sleep > 0:
                time.sleep(sleep)
            if int(t) != last_print and t >= settle:
                last_print = int(t)
                d = np.array(pos[:2]) - start_xy
                print(f"  t={t:5.1f}s  x={d[0]:+.2f} m  y={d[1]:+.2f} m  z={pos[2]:.3f}  "
                      f"tilt={math.degrees(tilt):4.1f} deg")

    pos, _ = p.getBasePositionAndOrientation(robot)
    start = start_xy if start_xy is not None else np.array(pos[:2])
    dxy = np.array(pos[:2]) - start
    res = dict(fell=fell, fell_t=fell_t, dx=float(dxy[0]), dy=float(dxy[1]),
               max_tilt_deg=math.degrees(max_tilt), z=float(pos[2]))
    p.disconnect(cid)
    return res


def fmt(res):
    status = f"FELL at {res['fell_t']:.1f}s" if res["fell"] else "upright"
    return (f"{status}, forward {res['dx']:+.2f} m, sideways {res['dy']:+.2f} m, "
            f"max tilt {res['max_tilt_deg']:.0f} deg")


def sweep(args):
    import copy
    import itertools
    rows = []
    grid = list(itertools.product([1.5, 2.0, 2.5], [0.03, 0.05], [0.1, 0.3]))
    print(f"Sweeping {len(grid)} settings ({args.duration:.0f} s each, headless)...")
    for freq, sl, kp in grid:
        a = copy.copy(args)
        a.freq, a.step_length, a.kp = freq, sl, kp
        r = run_sim(a, gui=False)
        rows.append((freq, sl, kp, r))
        print(f"  freq={freq:.1f} step_length={sl:.2f} kp={kp:.1f}: {fmt(r)}")
    ok = [x for x in rows if not x[3]["fell"] and x[3]["dx"] > 0.2]
    if not ok:
        print("\nNothing walked cleanly. See the tuning notes at the bottom of the README/chat.")
        return
    f, s, k, r = max(ok, key=lambda x: x[3]["dx"] - 0.005 * x[3]["max_tilt_deg"])
    print(f"\nBest: freq={f} step_length={s} kp={k}  ({fmt(r)})")
    print(f"Replay it with sliders:\n  python walk_pybullet.py --freq {f} --step-length {s} --kp {k}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    here = os.path.dirname(os.path.abspath(__file__))
    ap.add_argument("--urdf", default=None, help="path to quadruped_full_test.urdf (default: next to this script)")
    ap.add_argument("--headless", action="store_true", help="no GUI; print a summary")
    ap.add_argument("--sweep", action="store_true", help="headless search over a few settings")
    ap.add_argument("--record", default=None, help="GUI only: save an mp4 (needs ffmpeg)")
    ap.add_argument("--no-sliders", dest="sliders", action="store_false")
    ap.add_argument("--duration", type=float, default=None,
                    help="seconds (default: 12 headless, endless in the GUI)")
    ap.add_argument("--settle", type=float, default=1.0, help="s of standing before walking")
    ap.add_argument("--ramp", type=float, default=1.5, help="s to ramp the gait up")
    ap.add_argument("--hz", type=int, default=500, help="physics rate")
    ap.add_argument("--kp", type=float, default=0.2, help="PyBullet position gain (0-1, higher = stiffer)")
    ap.add_argument("--kd", type=float, default=1.0, help="PyBullet velocity gain")
    ap.add_argument("--force", type=float, default=3.0, help="max joint torque N*m (set to your servo!)")
    ap.add_argument("--max-vel", type=float, default=10.0, help="max joint speed rad/s")
    for k, v in DEFAULTS.items():
        ap.add_argument("--" + k.replace("_", "-"), type=float, default=v)
    args = ap.parse_args()

    if args.urdf is None:
        for cand in (os.path.join(here, "quadruped_full_test.urdf"),
                     os.path.join(here, "Quadruped_Full_Test", "quadruped_full_test.urdf")):
            if os.path.exists(cand):
                args.urdf = cand
                break
        else:
            sys.exit("Cannot find quadruped_full_test.urdf - pass --urdf PATH")
    try:
        import pybullet  # noqa: F401
    except ImportError:
        sys.exit("pybullet is not installed:  pip install pybullet  "
                 "(on Windows without a compiler: conda install -c conda-forge pybullet)")

    gui = not (args.headless or args.sweep)
    if args.duration is None:
        args.duration = 12.0 if not gui else 0.0
    if args.sweep:
        sweep(args)
    else:
        res = run_sim(args, gui)
        print("Result:", fmt(res))


if __name__ == "__main__":
    main()
