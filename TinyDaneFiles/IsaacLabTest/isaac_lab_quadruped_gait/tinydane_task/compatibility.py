"""Scoped contact activation workaround for the June 2026 Isaac Lab checkout.

No framework source is edited. The original callable is restored immediately
when construction finishes (including on exceptions).
"""

LEGS = ("FL", "FR", "RL", "RR")
EXPECTED = {"trunk"} | {f"{leg}_{part}" for leg in LEGS for part in ("hip", "thigh", "calf")}


def make_env(**kwargs):
    # Called by Gym AFTER the upstream launcher starts Isaac Sim.
    from pxr import Usd, UsdPhysics
    from isaaclab.envs import ManagerBasedRLEnv
    from isaaclab.sim.schemas import schemas
    from isaaclab.sim.utils.stage import get_current_stage

    original = schemas.activate_contact_sensors

    def activate(prim_path, threshold=0.0, stage=None):
        if not str(prim_path).endswith("/Robot"):
            return original(prim_path, threshold, stage)
        stage = get_current_stage() if stage is None else stage
        root = stage.GetPrimAtPath(prim_path)
        if not root.IsValid():
            raise RuntimeError(f"TinyDane robot not found: {prim_path}")
        bodies = [p for p in Usd.PrimRange(root)
                  if p.HasAPI(UsdPhysics.RigidBodyAPI)]
        names = {p.GetName() for p in bodies}
        if len(bodies) != 13 or names != EXPECTED:
            raise RuntimeError(f"TinyDane expected 13 rigid bodies, got {len(bodies)}: {sorted(names)}")
        # Call the installed function separately at each body; the old
        # traversal stops at that body, which is exactly what we want here.
        for body in bodies:
            original(body.GetPath().pathString, threshold, stage)
        missing = [p.GetName() for p in bodies
                   if "PhysxContactReportAPI" not in p.GetAppliedSchemas()]
        if missing:
            raise RuntimeError(f"Contact reports not activated for: {missing}")
        print(f"[TinyDane] Contact reporting enabled on all {len(bodies)} rigid bodies.", flush=True)
        return True

    schemas.activate_contact_sensors = activate
    try:
        env = ManagerBasedRLEnv(**kwargs)
    finally:
        schemas.activate_contact_sensors = original

    # Fail clearly instead of training with missing or misidentified sensors.
    try:
        expected = {"contact_forces": "trunk"}
        expected.update({f"contact_{leg.lower()}": f"{leg}_calf" for leg in LEGS})
        for name, body in expected.items():
            actual = tuple(env.scene.sensors[name].body_names)
            if actual != (body,):
                raise RuntimeError(f"TinyDane sensor {name}: expected {body}, got {actual}")
            print(f"[TinyDane] {name}: {actual[0]}", flush=True)
        print("[TinyDane] All five contact sensors verified; original framework callable restored.", flush=True)
    except BaseException:
        env.close()
        raise
    import os
    if os.environ.get("TINYDANE_DIAGNOSTICS") == "1":
        from .diagnostics import attach_diagnostics
        attach_diagnostics(env)
    return env
