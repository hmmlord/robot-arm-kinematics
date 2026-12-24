"""python -m armkin.cli X Y [--l1 1.0] [--l2 0.8] [--svg pose.svg]"""
import argparse
from math import degrees

from .kinematics import Arm, UnreachableError
from .svg import pose_svg


def main() -> None:
    p = argparse.ArgumentParser(description="Inverse kinematics for a 2-link planar arm")
    p.add_argument("x", type=float)
    p.add_argument("y", type=float)
    p.add_argument("--l1", type=float, default=1.0)
    p.add_argument("--l2", type=float, default=0.8)
    p.add_argument("--elbow-down", action="store_true")
    p.add_argument("--svg", help="write the arm pose to this SVG file")
    a = p.parse_args()

    arm = Arm(a.l1, a.l2)
    try:
        t1, t2 = arm.inverse(a.x, a.y, elbow_up=not a.elbow_down)
    except UnreachableError as err:
        raise SystemExit(f"Cannot reach target: {err}")
    print(f"theta1 = {degrees(t1):.2f} deg, theta2 = {degrees(t2):.2f} deg")
    if a.svg:
        with open(a.svg, "w", encoding="utf-8") as f:
            f.write(pose_svg(arm, t1, t2))
        print(f"Pose written to {a.svg}")


if __name__ == "__main__":
    main()
