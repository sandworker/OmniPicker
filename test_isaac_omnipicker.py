import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
from build_isaac_omnipicker import (
    COMMAND_JOINT_MAX,
    COMMAND_JOINT_MIN,
    build_isaac_urdf,
    position_to_joint_target,
)


GENERATED = ROOT / "isaacsim" / "omnipicker_isaac.urdf"


class OmniPickerIsaacTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        build_isaac_urdf()
        cls.robot = ET.parse(GENERATED).getroot()

    def test_position_percent_maps_closed_to_open(self):
        self.assertEqual(position_to_joint_target(0.0), COMMAND_JOINT_MIN)
        self.assertEqual(position_to_joint_target(1.0), COMMAND_JOINT_MAX)
        self.assertAlmostEqual(position_to_joint_target(0.5), 0.5)

    def test_position_percent_is_clamped(self):
        self.assertEqual(position_to_joint_target(-1.0), COMMAND_JOINT_MIN)
        self.assertEqual(position_to_joint_target(2.0), COMMAND_JOINT_MAX)

    def test_generated_model_has_one_public_driver_and_synchronized_followers(self):
        joints = {joint.get("name"): joint for joint in self.robot.findall("joint")}
        self.assertIn("finger_joint", joints)
        self.assertEqual(joints["finger_joint"].get("type"), "revolute")
        followers = {name: joint.find("mimic") for name, joint in joints.items()
                     if joint.find("mimic") is not None}
        self.assertEqual(set(followers), {"hand_narrow3_joint", "hand_wide1_joint", "hand_wide3_joint"})
        self.assertTrue(all(m.get("joint") == "finger_joint" for m in followers.values()))
        passive = {name for name, joint in joints.items() if joint.get("type") == "revolute"} - followers.keys() - {"finger_joint"}
        self.assertEqual(passive, {"hand_narrow2_joint", "hand_wide2_joint",
                                   "hand_narrow_loop_joint", "hand_wide_loop_joint"})

    def test_mesh_paths_resolve_to_local_asset_files(self):
        for mesh in self.robot.findall(".//mesh"):
            path = Path(mesh.get("filename").removeprefix("file://"))
            self.assertTrue(path.is_file(), path)


if __name__ == "__main__":
    unittest.main()
