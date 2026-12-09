# OmniPicker

Robot description package for the **AGIBOT OmniPicker two-finger parallel gripper**: a full CAD → URDF/xacro → Isaac Sim (USD) pipeline, plus a single-DOF, percentage-based actuation scheme with automated validation scripts.

* **ROS package name**: `robot_description`
* **Repository / directory**: `OmniPicker` / `omni_picker`
* **License**: Apache-2.0
* **Upstream**: <https://github.com/sandworker/OmniPicker>

English | [简体中文](README.md)

---

## 1. What this package solves

The raw CAD export is just a pile of rigid bodies and pins. Importing it naively yields an 8-DOF gripper: awkward to command (eight motors must stay in sync) and hard to keep the two finger pads parallel during a grasp.

This package does two things:

1. **Mechanical description** — `urdf/` describes the complete assembly with xacro (base plus three phalanx links per finger plus the closed-loop linkage), viewable and interference-checkable in RViz.
2. **Actuation abstraction** — the gripper collapses to **a single public DOF, `finger_joint`, spanning 0.0–1.0 (0 = fully closed, 1 = fully open)**. Every other joint follows via `mimic` / PhysX mimic, and each closed loop is closed at its CAD pin by a spherical joint excluded from the articulation. Upstream consumers (grasp planners, RL environments, teleoperation) only send one percentage.

---

## 2. Layout

```
omni_picker/
├── package.xml                     # ROS 2 manifest (name=robot_description)
├── CMakeLists.txt                  # ament_cmake, installs launch/config/meshes/urdf/rviz
├── urdf/
│   ├── robot.xacro                 # entry point: includes robot_urdf.xacro
│   └── robot_urdf.xacro            # all links/joints (inertia, visual, collision)
├── meshes/                         # 9 STLs (base_link + 4 pieces per narrow/wide side)
├── launch/display.launch.py        # robot_state_publisher + joint_state_publisher_gui + rviz2
├── rviz/urdf.rviz                  # preset visualization (Fixed Frame: base_link)
├── config/                         # reserved (launch expects state_publisher.yaml)
├── build_isaac_omnipicker.py       # generates the Isaac-specific URDF (mimic + 0..1 limits)
├── test_isaac_omnipicker.py        # pure-Python unit tests (no Isaac Sim needed)
├── isaacsim/
│   ├── build_isaac_omnipicker.py   # in Isaac Sim: import URDF, author PhysX mimic, close loops, export USD
│   ├── test_omnipicker_motion.py   # in Isaac Sim: PhysX open/close direction + repeatability check
│   ├── omnipicker_isaac.urdf       # generated artifact
│   └── converted/omnipicker_isaac/omnipicker_isaac.usda
└── __pycache__/                    # runtime artifact (gitignored)
```

---

## 3. Mechanical structure

```
base_link
├── hand_narrow1_Link ── hand_narrow2_Link ── hand_narrow3_Link ─[fixed]─ hand_narrow4_Link (massless frame)
│                                                                              └ closed at its pin against hand_narrow_loop_Link
├── hand_narrow_loop_Link
├── hand_wide1_Link   ── hand_wide2_Link   ── hand_wide3_Link   ─[fixed]─ hand_wide4_Link (massless frame)
│                                                                              └ closed at its pin against hand_wide_loop_Link
└── hand_wide_loop_Link
```

| Item | Value |
| --- | --- |
| Links | 11 (including 2 massless, visual-less reference frames) |
| Revolute joints | 8 (4 per side: 1 active, 1 passive, 1 mimic, 1 loop) |
| Fixed joints | 2 (`hand_narrow4_joint`, `hand_wide4_joint`) |
| Total mass | ≈ 0.417 kg |
| Joint travel (ROS URDF) | ±3.14 rad (visualization only) |
| Actuated DOFs | 1 (`finger_joint`, 0–1) |

The two fingers are mirror images. Narrow link 1 is chosen as the master; wide link 1 mirrors it via `mimic multiplier = 1.0`, and link 3 on each side follows at ∓0.7, which keeps the gripping faces parallel.

`hand_*4_Link` are the CAD pin reference frames: massless, invisible, and used solely to place the loop-closing spherical joints after Isaac import. They must therefore be preserved (`merge_fixed_joints=False`).

---

## 4. Using it in ROS 2 (visualization)

```bash
# Drop this directory into your workspace src/ (any directory name; the package name comes from package.xml)
cd ~/ws/src && ln -s /path/to/omni_picker . && cd ..
colcon build --symlink-install
source install/setup.bash
ros2 launch robot_description display.launch.py
```

Drag the `joint_state_publisher_gui` sliders in RViz to pose the model; `robot_state_publisher` publishes it on `/robot_description`.

> Note: every revolute joint in the original URDF has `effort` / `velocity` set to 0, and there are no `ros2_control` or Gazebo tags. It is therefore suitable for **description and visualization only** — not for attaching a controller. For real hardware or controller-level simulation, use the Isaac asset from section 5.

---

## 5. Isaac Sim: from URDF to a drivable gripper

Two steps. The second must run inside Isaac Sim's Python environment, since `SimulationApp` boots Kit.

### 5.1 Generate the Isaac-specific URDF (any Python environment)

```bash
python3 build_isaac_omnipicker.py     # writes isaacsim/omnipicker_isaac.urdf
```

The script rewrites `urdf/robot_urdf.xacro` as follows:

| Rewrite | Detail |
| --- | --- |
| Mesh paths → absolute | `package://...` / `${mesh_path}` → `file:///.../meshes/*.STL` |
| `hand_narrow1_joint` → `finger_joint` | becomes the only public driver joint |
| Master axis and limits | axis `0 0 1`, limits **0–1**, `effort=20`, `velocity=4` |
| Injected `<mimic>` | `hand_narrow3_joint` ×0.7, `hand_wide1_joint` ×1.0, `hand_wide3_joint` ×−0.7 |

### 5.2 Import and author PhysX constraints (requires Isaac Sim)

```bash
# headless asset build
/path/to/isaac-sim/python.sh isaacsim/build_isaac_omnipicker.py
```

Pipeline:

1. `URDFImporter` with `merge_fixed_joints=False`, `fix_base=True`, position drive;
2. `DriveAPI` on `finger_joint`: stiffness ≈ 0.349, damping ≈ 0.175, maxForce = 20;
3. `PhysxArticulationAPI` on `base_link` (position iterations 64 / velocity iterations 16), `armature = 1e-3` on every revolute joint;
4. `PhysxMimicJointAPI:rotZ` on the three followers (gear = −multiplier, naturalFrequency 300, dampingRatio 1);
5. two `PhysicsSphericalJoint`s placed at the CAD pins using the `hand_*4_Link` frames, with `excludeFromArticulation = true`, to close each loop;
6. angular drives removed from every joint except the master, then export to `isaacsim/converted/omnipicker_isaac/omnipicker_isaac.usda` (default prim `/omnipicker`).

Key paths in the exported USD:

```
/omnipicker/Geometry/base_link          # root rigid body / articulation root
/omnipicker/Physics/finger_joint        # only driver joint (0 = closed, 1 = open)
/omnipicker/Physics/narrow_pin, wide_pin # loop-closing ball joints (outside the articulation)
```

### 5.3 Driving it in simulation

```python
import numpy as np
from isaacsim.core.experimental.prims import Articulation

robot = Articulation("/omnipicker/Geometry/base_link")
names = list(robot.dof_names)                       # contains only the single driver DOF
idx = names.index("finger_joint")

robot.set_dof_position_targets(np.array([1.0]), dof_indices=[idx])   # open
robot.set_dof_position_targets(np.array([0.0]), dof_indices=[idx])   # close
```

Commands are clamped to `[0, 1]` by `position_to_joint_target`, so no extra clamping is needed upstream.

---

## 6. Tests and validation

### 6.1 Structural unit tests (no Isaac Sim required)

```bash
python3 test_isaac_omnipicker.py -v
```

Covers: the 0 / 0.5 / 1 command mapping, out-of-range clamping, exactly one exposed driver plus three followers all mimicking it, the correct set of passive joints, and that every mesh path resolves to a real file.

### 6.2 PhysX motion check (requires Isaac Sim and a built USD)

```bash
/path/to/isaac-sim/python.sh isaacsim/test_omnipicker_motion.py
```

On CPU at dt = 1/120 it drives `finger_joint` through 0 → 0.5 → 1 → 0, waits for convergence at each stage, then measures the lateral gap between the two fingertip meshes and asserts that:

* the gap is ≈ 0 when closed;
* the gap grows monotonically with the command;
* a repeated close returns to the same gap (loop closures and mimics do not drift).

On success it prints `OMNIPICKER_MOTION_CHECK {...}` as JSON (joint angle, gap, and step count for all four phases).

---

## 7. Requirements and known limitations

* **ROS 2**: Humble/Iron or newer (`ament_cmake` + `robot_state_publisher` + `joint_state_publisher_gui` + `rviz2`).
* **Isaac Sim**: 5.x (the scripts rely on `from isaacsim import SimulationApp`, `isaacsim.core.experimental.prims.Articulation`, and `PhysxSchema.PhysxMimicJointAPI`), Python 3.10+.
* **Known limitations**
  * `config/` is currently empty while `launch/display.launch.py` references `config/state_publisher.yaml`; supply an (even empty) parameter file or drop that argument, otherwise the launch may fail.
  * Mesh paths inside `isaacsim/omnipicker_isaac.urdf` are **absolute** — regenerate the file after moving to another machine.
  * The loop linkages are approximated with ball joints at the CAD pins; `PhysicsSphericalJoint` stays outside the articulation, so the loop joints legitimately do not appear in `dof_names`.
  * `omnipicker_isaac.usda` embeds its mesh data and is roughly 38 MB; it is committed to the repository.
