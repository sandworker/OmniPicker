"""Run an isolated PhysX open/close direction check for the OmniPicker USD."""
from pathlib import Path
import json

from isaacsim import SimulationApp

APP = SimulationApp({"headless": True})

import numpy as np
import omni.timeline
import omni.usd
from pxr import UsdGeom
from isaacsim.core.experimental.prims import Articulation
from isaacsim.core.simulation_manager import SimulationManager


ROOT = Path(__file__).resolve().parent
USD = ROOT / "converted/omnipicker_isaac/omnipicker_isaac.usda"
TIP_PATHS = (
    "/omnipicker/Geometry/base_link/hand_narrow1_Link/hand_narrow2_Link/hand_narrow3_Link",
    "/omnipicker/Geometry/base_link/hand_wide1_Link/hand_wide2_Link/hand_wide3_Link",
)


def tip_distance(stage):
    edges = []
    cache = UsdGeom.XformCache()
    for side, path in zip(("narrow", "wide"), TIP_PATHS):
        mesh = UsdGeom.Mesh.Get(stage, path + f"/{side}3_Link")
        points = np.asarray(mesh.GetPointsAttr().Get())
        distal = points[points[:, 0] > points[:, 0].max() - .012]
        matrix = np.asarray(cache.GetLocalToWorldTransform(mesh.GetPrim()))
        lateral = distal @ matrix[:3, 1] + matrix[3, 1]
        edges.append(lateral.max() if side == "narrow" else lateral.min())
    return float(edges[1] - edges[0])


def move_to(robot, stage, target, joint_index, label):
    settled = 0
    for step in range(900):
        robot.set_dof_position_targets(target, dof_indices=joint_index)
        APP.update()
        positions = np.asarray(robot.get_dof_positions().numpy()).reshape(-1)
        velocities = np.asarray(robot.get_dof_velocities().numpy()).reshape(-1)
        if not np.isfinite(positions).all() or not np.isfinite(velocities).all():
            raise AssertionError(f"Non-finite articulation state during {label}")
        if abs(float(positions[joint_index]) - target) < 0.04 and np.max(np.abs(velocities)) < 0.05:
            settled += 1
            if settled >= 20:
                return float(positions[joint_index]), tip_distance(stage), step + 1
        else:
            settled = 0
    raise AssertionError(f"Did not settle at {label} target {target}: {positions}, v={velocities}, gap={tip_distance(stage)}")


def main():
    if not USD.is_file():
        raise FileNotFoundError(f"Build the standalone USD first: {USD}")
    omni.usd.get_context().open_stage(str(USD))
    for _ in range(30):
        APP.update()
    stage = omni.usd.get_context().get_stage()
    stage.SetEditTarget(stage.GetSessionLayer())
    SimulationManager.setup_simulation(dt=1 / 120, device="cpu")
    SimulationManager.enable_fabric(False)
    robot = Articulation("/omnipicker/Geometry/base_link")
    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    for _ in range(30):
        APP.update()
    names = list(robot.dof_names)
    if "finger_joint" not in names:
        raise AssertionError(f"Missing master joint; articulation DOFs: {names}")
    master_index = names.index("finger_joint")
    closed = move_to(robot, stage, 0.0, master_index, "closed")
    half = move_to(robot, stage, 0.5, master_index, "half")
    opened = move_to(robot, stage, 1.0, master_index, "open")
    reclosed = move_to(robot, stage, 0.0, master_index, "reclosed")
    print("OMNIPICKER_PHASES", closed, half, opened, reclosed, flush=True)
    if not (abs(closed[1]) < .002 and closed[1] + .001 < half[1] < opened[1] - .001):
        raise AssertionError(f"Open command did not increase fingertip gap: closed={closed}, open={opened}")
    if abs(reclosed[1] - closed[1]) > 0.002:
        raise AssertionError(f"Repeated close did not return to the same gap: {closed}, {reclosed}")
    result = {"dof_names": names, "closed": closed, "half": half, "open": opened, "reclosed": reclosed,
              "direction_check": "passed"}
    print("OMNIPICKER_MOTION_CHECK", json.dumps(result), flush=True)
    timeline.pause()


try:
    main()
except Exception:
    import traceback
    traceback.print_exc()
    APP.close(exit_code=1)
    raise
else:
    APP.close()
