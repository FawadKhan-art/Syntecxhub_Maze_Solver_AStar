"""
Syntecxhub - Project 1: Maze Solver using A* Search
Author: Fawad Khan

Models a maze as a grid graph (each open cell is a node, each move to an
open neighbouring cell is an edge with cost 1) and finds the shortest path
from Start to Goal using the A* search algorithm.

Maze file symbols:
    #  wall          .  open cell
    S  start         G  goal
"""

import argparse
import heapq
import math
import random
import sys
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Tuple

Position = Tuple[int, int]  # (row, col)


# --------------------------------------------------------------------------
# Heuristics
# --------------------------------------------------------------------------
def manhattan(a: Position, b: Position) -> float:
    """Sum of horizontal + vertical distance. Ideal for 4-direction movement."""
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def euclidean(a: Position, b: Position) -> float:
    """Straight-line distance. Admissible, but weaker than Manhattan on grids."""
    return math.hypot(a[0] - b[0], a[1] - b[1])


HEURISTICS: Dict[str, Callable[[Position, Position], float]] = {
    "manhattan": manhattan,
    "euclidean": euclidean,
}


# --------------------------------------------------------------------------
# Maze (graph model)
# --------------------------------------------------------------------------
class Maze:
    """A grid maze. Cells are nodes; moves up/down/left/right are edges."""

    MOVES = [(-1, 0), (1, 0), (0, -1), (0, 1)]

    def __init__(self, grid: List[List[str]], start: Position, goal: Position):
        self.grid = grid
        self.rows = len(grid)
        self.cols = len(grid[0]) if grid else 0
        self.start = start
        self.goal = goal

    # ---- construction -----------------------------------------------------
    @classmethod
    def from_text(cls, text: str) -> "Maze":
        lines = [ln.rstrip("\n") for ln in text.strip("\n").splitlines() if ln.strip()]
        if not lines:
            raise ValueError("Maze is empty.")
        width = len(lines[0])
        if any(len(ln) != width for ln in lines):
            raise ValueError("All maze rows must have the same length.")

        grid: List[List[str]] = []
        start = goal = None
        for r, line in enumerate(lines):
            row = []
            for c, ch in enumerate(line):
                if ch == "S":
                    if start is not None:
                        raise ValueError("Maze has more than one start 'S'.")
                    start = (r, c)
                    ch = "."
                elif ch == "G":
                    if goal is not None:
                        raise ValueError("Maze has more than one goal 'G'.")
                    goal = (r, c)
                    ch = "."
                elif ch not in "#.":
                    raise ValueError(f"Invalid character {ch!r} at row {r}, col {c}.")
                row.append(ch)
            grid.append(row)

        if start is None or goal is None:
            raise ValueError("Maze must contain both a start 'S' and a goal 'G'.")
        return cls(grid, start, goal)

    @classmethod
    def from_file(cls, path: str) -> "Maze":
        with open(path, "r", encoding="utf-8") as f:
            return cls.from_text(f.read())

    @classmethod
    def random(cls, rows: int, cols: int, wall_prob: float = 0.28,
               seed: Optional[int] = None) -> "Maze":
        """Random maze; start is top-left, goal is bottom-right."""
        rng = random.Random(seed)
        grid = [["#" if rng.random() < wall_prob else "." for _ in range(cols)]
                for _ in range(rows)]
        start, goal = (0, 0), (rows - 1, cols - 1)
        grid[start[0]][start[1]] = "."
        grid[goal[0]][goal[1]] = "."
        return cls(grid, start, goal)

    # ---- graph helpers ----------------------------------------------------
    def in_bounds(self, pos: Position) -> bool:
        return 0 <= pos[0] < self.rows and 0 <= pos[1] < self.cols

    def is_open(self, pos: Position) -> bool:
        return self.in_bounds(pos) and self.grid[pos[0]][pos[1]] != "#"

    def neighbors(self, pos: Position) -> List[Position]:
        result = []
        for dr, dc in self.MOVES:
            nxt = (pos[0] + dr, pos[1] + dc)
            if self.is_open(nxt):
                result.append(nxt)
        return result


# --------------------------------------------------------------------------
# A* search
# --------------------------------------------------------------------------
@dataclass
class SearchResult:
    found: bool
    path: List[Position] = field(default_factory=list)
    cost: float = math.inf
    explored: List[Position] = field(default_factory=list)  # in expansion order


def astar(maze: Maze, heuristic: str = "manhattan") -> SearchResult:
    """
    A* search:  f(n) = g(n) + h(n)
        g(n) = cost from start to n
        h(n) = heuristic estimate from n to goal

    Returns a SearchResult. If the goal cannot be reached, found=False.
    """
    if heuristic not in HEURISTICS:
        raise ValueError(f"Unknown heuristic {heuristic!r}. Choose from {list(HEURISTICS)}.")
    h = HEURISTICS[heuristic]

    start, goal = maze.start, maze.goal
    if not maze.is_open(start) or not maze.is_open(goal):
        return SearchResult(found=False)

    counter = 0  # tie-breaker so the heap never compares positions
    open_heap: List[Tuple[float, float, int, Position]] = [(h(start, goal), 0, counter, start)]
    g_score: Dict[Position, float] = {start: 0}
    came_from: Dict[Position, Position] = {}
    closed = set()
    explored: List[Position] = []

    while open_heap:
        _, g, _, current = heapq.heappop(open_heap)

        if current in closed:          # stale heap entry
            continue
        closed.add(current)
        explored.append(current)

        if current == goal:
            return SearchResult(True, _reconstruct(came_from, current), g, explored)

        for nxt in maze.neighbors(current):
            new_g = g + 1              # every step costs 1
            if new_g < g_score.get(nxt, math.inf):
                g_score[nxt] = new_g
                came_from[nxt] = current
                counter += 1
                heapq.heappush(open_heap, (new_g + h(nxt, goal), new_g, counter, nxt))

    return SearchResult(found=False, explored=explored)  # unreachable


def _reconstruct(came_from: Dict[Position, Position], current: Position) -> List[Position]:
    path = [current]
    while current in came_from:
        current = came_from[current]
        path.append(current)
    path.reverse()
    return path


# --------------------------------------------------------------------------
# Visualization
# --------------------------------------------------------------------------
def render_console(maze: Maze, result: Optional[SearchResult] = None,
                   show_explored: bool = True) -> str:
    """ASCII drawing:  S start, G goal, * path, o explored, # wall."""
    path = set(result.path) if result else set()
    explored = set(result.explored) if (result and show_explored) else set()
    lines = []
    for r in range(maze.rows):
        row = []
        for c in range(maze.cols):
            pos = (r, c)
            if pos == maze.start:
                row.append("S")
            elif pos == maze.goal:
                row.append("G")
            elif maze.grid[r][c] == "#":
                row.append("#")
            elif pos in path:
                row.append("*")
            elif pos in explored:
                row.append("o")
            else:
                row.append(".")
        lines.append("".join(row))
    return "\n".join(lines)


def plot_matplotlib(maze: Maze, result: SearchResult, title: str = "A* Maze Solver",
                    save_to: Optional[str] = None) -> None:
    """Graphical plot (needs matplotlib: pip install matplotlib)."""
    try:
        import matplotlib.pyplot as plt
        from matplotlib.colors import ListedColormap
    except ImportError:
        print("matplotlib is not installed. Run: pip install matplotlib")
        return

    # 0=open 1=wall 2=explored 3=path 4=start 5=goal
    data = [[1 if maze.grid[r][c] == "#" else 0 for c in range(maze.cols)]
            for r in range(maze.rows)]
    for r, c in result.explored:
        data[r][c] = 2
    for r, c in result.path:
        data[r][c] = 3
    data[maze.start[0]][maze.start[1]] = 4
    data[maze.goal[0]][maze.goal[1]] = 5

    cmap = ListedColormap(["white", "#2b2b2b", "#bcd8f5", "#f5b800", "#2ca02c", "#d62728"])
    fig, ax = plt.subplots(figsize=(max(4, maze.cols / 3), max(4, maze.rows / 3)))
    ax.imshow(data, cmap=cmap, vmin=0, vmax=5)
    ax.set_xticks([]); ax.set_yticks([])
    status = f"path length = {int(result.cost)}" if result.found else "NO PATH"
    ax.set_title(f"{title}\n{status} | explored = {len(result.explored)}")
    if save_to:
        fig.savefig(save_to, dpi=150, bbox_inches="tight")
        print(f"Saved plot to {save_to}")
    else:
        plt.show()
    plt.close(fig)


# --------------------------------------------------------------------------
# Command line interface
# --------------------------------------------------------------------------
def main(argv: Optional[List[str]] = None) -> int:
    p = argparse.ArgumentParser(description="Maze Solver using A* Search")
    src = p.add_mutually_exclusive_group()
    src.add_argument("-f", "--file", help="path to a maze text file")
    src.add_argument("-r", "--random", metavar="ROWSxCOLS", help="random maze, e.g. 15x30")
    p.add_argument("--wall-prob", type=float, default=0.28, help="wall density for random mazes")
    p.add_argument("--seed", type=int, help="random seed (reproducible mazes)")
    p.add_argument("-H", "--heuristic", choices=list(HEURISTICS), default="manhattan")
    p.add_argument("--hide-explored", action="store_true", help="do not mark explored cells")
    p.add_argument("--plot", action="store_true", help="show a matplotlib plot")
    p.add_argument("--save-plot", metavar="PNG", help="save the matplotlib plot to a file")
    args = p.parse_args(argv)

    try:
        if args.file:
            maze = Maze.from_file(args.file)
        elif args.random:
            rows, cols = (int(x) for x in args.random.lower().split("x"))
            maze = Maze.random(rows, cols, args.wall_prob, args.seed)
        else:
            maze = Maze.from_file("mazes/sample_maze.txt")
    except (OSError, ValueError) as e:
        print(f"Error: {e}")
        return 1

    result = astar(maze, args.heuristic)

    print(f"Maze size : {maze.rows} x {maze.cols}")
    print(f"Start     : {maze.start}   Goal: {maze.goal}")
    print(f"Heuristic : {args.heuristic}\n")
    print(render_console(maze, result, show_explored=not args.hide_explored))
    print("\nLegend: S=start  G=goal  *=path  o=explored  #=wall")

    if result.found:
        print(f"\nPath found! Length: {int(result.cost)} steps, "
              f"nodes explored: {len(result.explored)}")
        print("Path:", " -> ".join(map(str, result.path)))
    else:
        print(f"\nNo path exists between start and goal "
              f"(explored {len(result.explored)} nodes).")

    if args.plot or args.save_plot:
        plot_matplotlib(maze, result, save_to=args.save_plot)
    return 0 if result.found else 2


if __name__ == "__main__":
    sys.exit(main())
