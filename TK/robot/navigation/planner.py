"""Planner that runs A* and converts path into movement commands."""

from __future__ import annotations

from typing import List, Optional, Tuple

from navigation.astar import astar_search
from navigation.grid_map import GridMap

GridPos = Tuple[int, int]


class PathPlanner:
    """Handles route planning and path-to-actions conversion."""

    ORIENTATIONS = ("N", "E", "S", "W")

    def __init__(self, grid_map: GridMap) -> None:
        self.grid_map = grid_map

    def plan(self, start: GridPos, goal: GridPos) -> Optional[List[GridPos]]:
        return astar_search(self.grid_map.map_data, start, goal)

    def to_moves(self, path: List[GridPos], initial_heading: str) -> List[str]:
        """
        Convert path to actions:
        - turn_left / turn_right / forward
        """
        if len(path) < 2:
            return []

        heading = initial_heading
        moves: List[str] = []
        for current, nxt in zip(path, path[1:]):
            req_heading = self._heading_for_step(current, nxt)
            heading, turn_actions = self._turn_sequence(heading, req_heading)
            moves.extend(turn_actions)
            moves.append("forward")
        return moves

    def next_front_cell(self, current: GridPos, heading: str) -> GridPos:
        x, y = current
        if heading == "N":
            return x, y - 1
        if heading == "E":
            return x + 1, y
        if heading == "S":
            return x, y + 1
        return x - 1, y

    @staticmethod
    def _heading_for_step(a: GridPos, b: GridPos) -> str:
        dx, dy = b[0] - a[0], b[1] - a[1]
        if dx == 1 and dy == 0:
            return "E"
        if dx == -1 and dy == 0:
            return "W"
        if dx == 0 and dy == -1:
            return "N"
        if dx == 0 and dy == 1:
            return "S"
        raise ValueError(f"Invalid non-cardinal step: {a} -> {b}")

    def _turn_sequence(self, current_heading: str, target_heading: str) -> Tuple[str, List[str]]:
        ci = self.ORIENTATIONS.index(current_heading)
        ti = self.ORIENTATIONS.index(target_heading)
        diff = (ti - ci) % 4
        if diff == 0:
            return target_heading, []
        if diff == 1:
            return target_heading, ["turn_right"]
        if diff == 3:
            return target_heading, ["turn_left"]
        # 180-degree turn: two right turns.
        return target_heading, ["turn_right", "turn_right"]
