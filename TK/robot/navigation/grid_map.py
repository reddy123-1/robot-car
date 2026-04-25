"""Grid map abstraction with dynamic obstacle updates."""

from __future__ import annotations

from dataclasses import dataclass
from typing import List, Tuple

GridPos = Tuple[int, int]


@dataclass
class GridMap:
    map_data: List[List[int]]

    @property
    def rows(self) -> int:
        return len(self.map_data)

    @property
    def cols(self) -> int:
        return len(self.map_data[0]) if self.map_data else 0

    def in_bounds(self, pos: GridPos) -> bool:
        x, y = pos
        return 0 <= x < self.cols and 0 <= y < self.rows

    def is_free(self, pos: GridPos) -> bool:
        if not self.in_bounds(pos):
            return False
        x, y = pos
        return self.map_data[y][x] == 1

    def set_cell(self, pos: GridPos, value: int) -> bool:
        if not self.in_bounds(pos):
            return False
        x, y = pos
        self.map_data[y][x] = 1 if value else 0
        return True

    def mark_obstacle(self, pos: GridPos) -> bool:
        return self.set_cell(pos, 0)

    def world_to_grid(self, world_xy: Tuple[float, float], cell_size_m: float = 1.0) -> GridPos:
        x_m, y_m = world_xy
        return int(x_m / cell_size_m), int(y_m / cell_size_m)

    def grid_to_world(self, grid_xy: GridPos, cell_size_m: float = 1.0) -> Tuple[float, float]:
        gx, gy = grid_xy
        return gx * cell_size_m, gy * cell_size_m
