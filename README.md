# Robot Arm Kinematics

Forward and inverse kinematics for a **2-link planar robot arm**, in pure Python with no dependencies. Given joint angles it finds where the gripper is; given a target point it finds the joint angles to reach it.

![Example arm pose](docs/example_pose.svg)

## What it does

- **Forward kinematics:** joint angles (θ1, θ2) → elbow and end-effector position
- **Inverse kinematics:** target (x, y) → joint angles, with both **elbow-up** and **elbow-down** solutions
- **Workspace checks:** raises a clear `UnreachableError` when a target is too far or inside the dead zone (`|l1 - l2|`)
- **Straight-line trajectory:** joint angles for moving the gripper along a line in Cartesian space
- **SVG export:** draws the arm pose with no plotting library
- **Command line tool** and **14 unit tests**

## The maths in short

For link lengths `l1`, `l2` and target `(x, y)`:

```
cos(θ2) = (x² + y² − l1² − l2²) / (2·l1·l2)
θ1      = atan2(y, x) − atan2(l2·sin θ2, l1 + l2·cos θ2)
```

The sign of θ2 selects elbow-up or elbow-down. The code clamps `cos(θ2)` into [-1, 1] so rounding errors at the edge of the workspace don't crash the solver.

## Conventions and gotchas

- **Angles** are in radians in the Python API; the command line tool and the SVG label print degrees. θ1 is measured counter-clockwise from the +x axis, and θ2 is measured relative to link 1, so θ2 = 0 is a straight arm.
- **"Elbow-up" is about the sign of θ2, not screen height.** `elbow_up=True` (the default) returns θ2 ≥ 0, which puts the elbow *clockwise* of the base-to-target line. For a target on the right, such as (1.2, 0.9), that is the *lower* elbow; `elbow_up=False` (CLI: `--elbow-down`) gives the higher one. For a target on the left, up and down match the names.
- **Angles are not wrapped or limited.** θ1 can fall outside [−180°, 180°]; `inverse(-1.2, -0.1)` returns θ1 ≈ −216.5°. Normalise it before sending it to a real joint.
- **A straight line can leave the workspace** even when both ends are reachable. With the default links, moving from (0.5, 0) to (−0.5, 0) passes through the dead zone, so `trajectory` raises `UnreachableError` and returns no partial path.

## Usage

```bash
python -m armkin.cli 1.2 0.9 --svg pose.svg
# theta1 = 7.33 deg, theta2 = 67.59 deg
```

```python
from armkin.kinematics import Arm

arm = Arm(l1=1.0, l2=0.8)
theta1, theta2 = arm.inverse(1.2, 0.9)
elbow, tip = arm.forward(theta1, theta2)   # tip is (1.2, 0.9)

path = arm.trajectory((1.0, 0.5), (0.5, 1.0), steps=20)
```

## Tests

```bash
pip install pytest
python -m pytest
```

Tests check that forward(inverse(target)) returns the target for both elbow configurations, the unreachable cases, the fully extended edge case, and that trajectory points stay on a straight line.

## Next steps

- 3-link arm and a numerical (Jacobian) solver
- Joint limits and collision checks
- ROS 2 node that publishes joint angles for a simulated arm
