"""Forward and inverse kinematics for a planar 2-link robot arm."""
from dataclasses import dataclass
from math import acos, atan2, cos, hypot, sin
from typing import List, Tuple

Point = Tuple[float, float]


class UnreachableError(ValueError):
    """Raised when the target point is outside the arm's workspace."""


@dataclass(frozen=True)
class Arm:
    l1: float  # length of link 1 (m)
    l2: float  # length of link 2 (m)

    @property
    def max_reach(self) -> float:
        return self.l1 + self.l2

    @property
    def min_reach(self) -> float:
        return abs(self.l1 - self.l2)

    def forward(self, theta1: float, theta2: float) -> Tuple[Point, Point]:
        """Joint angles (radians) -> (elbow position, end-effector position)."""
        ex = self.l1 * cos(theta1)
        ey = self.l1 * sin(theta1)
        x = ex + self.l2 * cos(theta1 + theta2)
        y = ey + self.l2 * sin(theta1 + theta2)
        return (ex, ey), (x, y)

    def inverse(self, x: float, y: float, elbow_up: bool = True) -> Tuple[float, float]:
        """End-effector target -> joint angles (radians).

        elbow_up chooses between the two mirror-image solutions.
        """
        d = hypot(x, y)
        if d > self.max_reach + 1e-9 or d < self.min_reach - 1e-9:
            raise UnreachableError(
                f"({x:.3f}, {y:.3f}) is {d:.3f} m away; reachable range is "
                f"{self.min_reach:.3f} to {self.max_reach:.3f} m"
            )
        cos_t2 = (x * x + y * y - self.l1 ** 2 - self.l2 ** 2) / (2 * self.l1 * self.l2)
        cos_t2 = max(-1.0, min(1.0, cos_t2))  # guard against rounding just outside [-1, 1]
        theta2 = acos(cos_t2)
        if not elbow_up:
            theta2 = -theta2
        theta1 = atan2(y, x) - atan2(self.l2 * sin(theta2), self.l1 + self.l2 * cos(theta2))
        return theta1, theta2

    def trajectory(self, start: Point, end: Point, steps: int = 20,
                   elbow_up: bool = True) -> List[Tuple[float, float]]:
        """Joint angles along a straight line in Cartesian space."""
        if steps < 1:
            raise ValueError("steps must be at least 1")
        path = []
        for i in range(steps + 1):
            t = i / steps
            x = start[0] + (end[0] - start[0]) * t
            y = start[1] + (end[1] - start[1]) * t
            path.append(self.inverse(x, y, elbow_up))
        return path
