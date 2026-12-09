"""Generate an Isaac-specific URDF with one percentage-controlled gripper DOF."""
from pathlib import Path
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parent
SOURCE = ROOT / "urdf" / "robot_urdf.xacro"
OUTPUT = ROOT / "isaacsim" / "omnipicker_isaac.urdf"
COMMAND_JOINT_MIN = 0.0
COMMAND_JOINT_MAX = 1.0
# Relative rotations in the URDF joint frames. The two remaining joints on
# each side are passive; the USD builder closes each linkage at its CAD pin.
FOLLOWER_MULTIPLIERS = {
    "hand_narrow3_joint": 0.7,
    "hand_wide1_joint": 1.0,
    "hand_wide3_joint": -0.7,
}


def position_to_joint_target(position: float) -> float:
    """Map the manual's 0..1 closed-to-open command to the master joint."""
    return COMMAND_JOINT_MIN + (COMMAND_JOINT_MAX - COMMAND_JOINT_MIN) * min(1.0, max(0.0, position))


def build_isaac_urdf(source: Path = SOURCE, output: Path = OUTPUT) -> Path:
    macro = ET.parse(source).getroot()
    robot = ET.Element("robot", {"name": "omnipicker"})
    mesh_root = (ROOT / "meshes").resolve()

    for child in macro:
        if child.tag.endswith("property"):
            continue
        clone = ET.fromstring(ET.tostring(child, encoding="unicode"))
        for mesh in clone.findall(".//mesh"):
            filename = mesh.get("filename", "")
            filename = filename.replace("${mesh_path}/", "")
            filename = filename.replace("package://robot_description/meshes/", "")
            mesh.set("filename", f"file://{mesh_root / Path(filename).name}")
        if clone.tag == "joint":
            name = clone.get("name")
            limit = clone.find("limit")
            if limit is not None and clone.get("type") == "revolute":
                clone.set("name", "finger_joint" if name == "hand_narrow1_joint" else name)
                if name == "hand_narrow1_joint":
                    clone.find("axis").set("xyz", "0 0 1")
                    limit.set("lower", str(COMMAND_JOINT_MIN))
                    limit.set("upper", str(COMMAND_JOINT_MAX))
                else:
                    limit.set("lower", "-3.14")
                    limit.set("upper", "3.14")
                limit.set("effort", "20")
                limit.set("velocity", "4")
                if name in FOLLOWER_MULTIPLIERS:
                    ET.SubElement(clone, "mimic", {
                        "joint": "finger_joint",
                        "multiplier": str(FOLLOWER_MULTIPLIERS[name]),
                        "offset": "0",
                    })
        robot.append(clone)

    output.parent.mkdir(parents=True, exist_ok=True)
    ET.ElementTree(robot).write(output, encoding="utf-8", xml_declaration=True)
    return output


if __name__ == "__main__":
    print(build_isaac_urdf())
