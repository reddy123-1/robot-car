"""Decision logic for basic obstacle avoidance."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict


@dataclass
class NavigationDecision:
    action: str
    reason: str


class ObstacleAvoidanceNavigator:
    """Simple rule-based navigator."""

    def __init__(self, front_threshold_cm: float) -> None:
        self.front_threshold_cm = float(front_threshold_cm)

    def decide(self, distances_cm: Dict[str, float]) -> NavigationDecision:
        left = distances_cm["left"]
        center = distances_cm["center"]
        right = distances_cm["right"]

        if center >= self.front_threshold_cm:
            return NavigationDecision(
                action="forward",
                reason=f"Front clear ({center:.1f} cm >= {self.front_threshold_cm:.1f} cm)",
            )

        if left >= right:
            return NavigationDecision(
                action="turn_left",
                reason=f"Obstacle ahead ({center:.1f} cm). Left clearer ({left:.1f} cm >= {right:.1f} cm).",
            )

        return NavigationDecision(
            action="turn_right",
            reason=f"Obstacle ahead ({center:.1f} cm). Right clearer ({right:.1f} cm > {left:.1f} cm).",
        )
