import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from maze_solver import Maze, astar, render_console  # noqa: E402


class TestAStar(unittest.TestCase):
    def test_straight_line(self):
        maze = Maze.from_text("S...G")
        r = astar(maze)
        self.assertTrue(r.found)
        self.assertEqual(r.cost, 4)
        self.assertEqual(r.path[0], maze.start)
        self.assertEqual(r.path[-1], maze.goal)

    def test_goes_around_wall(self):
        maze = Maze.from_text("S.#\n..#\n..G")
        r = astar(maze)
        self.assertTrue(r.found)
        self.assertEqual(r.cost, 4)

    def test_unreachable(self):
        r = astar(Maze.from_text("S#G"))
        self.assertFalse(r.found)
        self.assertEqual(r.path, [])

    def test_unreachable_file(self):
        maze = Maze.from_file(
            os.path.join(os.path.dirname(__file__), "..", "mazes", "unreachable_maze.txt"))
        self.assertFalse(astar(maze).found)

    def test_both_heuristics_same_optimal_length(self):
        maze = Maze.from_file(
            os.path.join(os.path.dirname(__file__), "..", "mazes", "sample_maze.txt"))
        a = astar(maze, "manhattan")
        b = astar(maze, "euclidean")
        self.assertTrue(a.found and b.found)
        self.assertEqual(a.cost, b.cost)

    def test_adjacent_goal(self):
        self.assertEqual(astar(Maze.from_text("SG")).cost, 1)

    def test_invalid_maze(self):
        with self.assertRaises(ValueError):
            Maze.from_text("S..")          # no goal
        with self.assertRaises(ValueError):
            Maze.from_text("S.\n.G.")      # ragged rows
        with self.assertRaises(ValueError):
            Maze.from_text("S?G")          # bad character

    def test_unknown_heuristic(self):
        with self.assertRaises(ValueError):
            astar(Maze.from_text("SG"), "bogus")

    def test_render_contains_path(self):
        maze = Maze.from_text("S..G")
        self.assertEqual(render_console(maze, astar(maze)), "S**G")


if __name__ == "__main__":
    unittest.main()
