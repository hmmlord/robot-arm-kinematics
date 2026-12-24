"""Draw the arm pose as an SVG file (no plotting library needed)."""
from math import degrees

from .kinematics import Arm


def pose_svg(arm: Arm, theta1: float, theta2: float, size: int = 400) -> str:
    scale = (size / 2 - 20) / arm.max_reach
    cx = cy = size / 2

    def to_px(p):
        return cx + p[0] * scale, cy - p[1] * scale

    elbow, tip = arm.forward(theta1, theta2)
    (bx, by), (ex, ey), (tx, ty) = to_px((0, 0)), to_px(elbow), to_px(tip)
    reach_r = arm.max_reach * scale
    return f"""<svg xmlns="http://www.w3.org/2000/svg" width="{size}" height="{size}" viewBox="0 0 {size} {size}">
  <rect width="100%" height="100%" fill="#f8f9fb"/>
  <circle cx="{cx}" cy="{cy}" r="{reach_r:.1f}" fill="none" stroke="#ced4da" stroke-dasharray="4 4"/>
  <line x1="{bx:.1f}" y1="{by:.1f}" x2="{ex:.1f}" y2="{ey:.1f}" stroke="#3b5bdb" stroke-width="8" stroke-linecap="round"/>
  <line x1="{ex:.1f}" y1="{ey:.1f}" x2="{tx:.1f}" y2="{ty:.1f}" stroke="#f08c00" stroke-width="6" stroke-linecap="round"/>
  <circle cx="{bx:.1f}" cy="{by:.1f}" r="8" fill="#212529"/>
  <circle cx="{ex:.1f}" cy="{ey:.1f}" r="6" fill="#212529"/>
  <circle cx="{tx:.1f}" cy="{ty:.1f}" r="5" fill="#e03131"/>
  <text x="10" y="20" font-family="sans-serif" font-size="13">theta1={degrees(theta1):.1f}°  theta2={degrees(theta2):.1f}°</text>
</svg>
"""
