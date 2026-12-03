# Syntecxhub_Maze_Solver_AStar

**Syntecxhub AI Internship – Project 1: Maze Solver using A\* Search**
Author: Fawad Khan

A Python implementation of the **A\* search algorithm** that finds the shortest path through a maze, reports when no path exists, and visualizes the search in the console or as a plot.

## Features
- Maze/grid model with start, goal and walls; every open cell is a graph node
- A\* search with a priority queue (`heapq`): `f(n) = g(n) + h(n)`
- Two heuristics: **Manhattan** (default) and **Euclidean**
- Returns the shortest path, its length and the explored nodes
- Handles **unreachable** goals and invalid mazes gracefully
- Console visualization (path `*`, explored `o`) and optional **matplotlib** plot
- Load mazes from text files or generate random ones
- Unit tests (`unittest`)

## How A\* works (short)
A\* keeps a priority queue of cells to visit, ordered by `f = g + h`:
- `g` = steps taken from the start so far
- `h` = heuristic estimate of the remaining distance to the goal

Both heuristics never overestimate on a 4-direction grid (they are *admissible*), so A\* is guaranteed to return a shortest path while exploring far fewer cells than BFS/Dijkstra.

## Project structure
```
Syntecxhub_Maze_Solver_AStar/
├── maze_solver.py          # Maze class, A* search, visualization, CLI
├── mazes/
│   ├── sample_maze.txt
│   └── unreachable_maze.txt
├── tests/
│   └── test_maze_solver.py
├── requirements.txt
├── .gitignore
└── README.md
```

## Installation
```bash
git clone https://github.com/<your-username>/Syntecxhub_Maze_Solver_AStar.git
cd Syntecxhub_Maze_Solver_AStar
pip install -r requirements.txt     # only needed for the graphical plot
```
Requires Python 3.8+.

## Usage
```bash
python maze_solver.py                                  # runs the sample maze
python maze_solver.py -f mazes/unreachable_maze.txt    # no-path case
python maze_solver.py -r 15x40 --seed 7                # random 15x40 maze
python maze_solver.py -H euclidean                     # choose heuristic
python maze_solver.py -r 20x40 --plot                  # matplotlib window
python maze_solver.py --save-plot result.png           # save plot to file
```
Options: `-f/--file`, `-r/--random ROWSxCOLS`, `--wall-prob`, `--seed`, `-H/--heuristic {manhattan,euclidean}`, `--hide-explored`, `--plot`, `--save-plot`.

### Maze file format
```
S.#.......
.##.#####.
....#...#.
```
`S` start · `G` goal · `#` wall · `.` open cell

### Example output
```
So#ooooooo
*##o#####o
*ooo#***#o
*####*#*#o
******#***
o######o#*
ooooooo#.G

Legend: S=start  G=goal  *=path  o=explored  #=wall
```
When the goal cannot be reached:
```
No path exists between start and goal (explored 14 nodes).
```

## Use as a library
```python
from maze_solver import Maze, astar

maze = Maze.from_file("mazes/sample_maze.txt")
result = astar(maze, heuristic="manhattan")
print(result.found, result.cost, result.path)
```

## Run the tests
```bash
python -m unittest discover -s tests
```

## Complexity
Time depends on the heuristic quality; worst case O(V log V) for V open cells. Space is O(V).

## License
MIT – free to use for learning.

---
*Built during the Syntecxhub AI Internship. #Syntecxhub*
