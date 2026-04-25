"""A* path planning on a 2D occupancy grid."""

from __future__ import annotations

import heapq
from typing import Dict, List, Optional, Tuple

GridPos = Tuple[int, int]


def manhattan(a: GridPos, b: GridPos) -> int:
    """Manhattan distance heuristic for 4-connected movement."""
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def reconstruct_path(came_from: Dict[GridPos, GridPos], current: GridPos) -> List[GridPos]:
    path = [current]
    while current in came_from:
        current = came_from[current]
        path.append(current)
    path.reverse()
    return path


def astar_search(grid: List[List[int]], start: GridPos, goal: GridPos) -> Optional[List[GridPos]]:
    """
    Run A* search on a binary map where:
    - 0 = obstacle
    - 1 = free
    Returns list of (x, y) from start to goal, or None if no path exists.
    """
    rows = len(grid)
    cols = len(grid[0]) if rows else 0
    if rows == 0 or cols == 0:
        return None

    sx, sy = start
    gx, gy = goal
    if not (0 <= sx < cols and 0 <= sy < rows):
        return None
    if not (0 <= gx < cols and 0 <= gy < rows):
        return None
    if grid[sy][sx] == 0 or grid[gy][gx] == 0:
        return None

    open_heap: List[Tuple[int, int, GridPos]] = []
    heapq.heappush(open_heap, (manhattan(start, goal), 0, start))

    came_from: Dict[GridPos, GridPos] = {}
    g_score: Dict[GridPos, int] = {start: 0}
    visited = set()

    neighbors = ((1, 0), (-1, 0), (0, 1), (0, -1))

    while open_heap:
        _, current_g, current = heapq.heappop(open_heap)
        if current in visited:
            continue
        visited.add(current)

        if current == goal:
            return reconstruct_path(came_from, current)

        cx, cy = current
        for dx, dy in neighbors:
            nx, ny = cx + dx, cy + dy
            if not (0 <= nx < cols and 0 <= ny < rows):
                continue
            if grid[ny][nx] == 0:
                continue

            neighbor = (nx, ny)
            tentative_g = current_g + 1
            if tentative_g < g_score.get(neighbor, 10**9):
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g
                f_score = tentative_g + manhattan(neighbor, goal)
                heapq.heappush(open_heap, (f_score, tentative_g, neighbor))

    return None
