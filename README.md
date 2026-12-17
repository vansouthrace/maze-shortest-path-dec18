# Fastest Python 3.13 Maze Shortest-Path Solver

![make.fun competition](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)
![make.fun rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/vansouthrace/maze-shortest-path-dec18/rank.svg)
![make.fun reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/vansouthrace/maze-shortest-path-dec18/reward.svg)

Entry for the make.fun competition
[Fastest Python 3.13 Maze Shortest-Path Solver](https://make.fun/c/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447).

## What it does

The input file holds one or more mazes separated by a blank line. Each
maze is a rectangular grid of `#` walls, `.` open cells, one `S` start
and one `E` exit. For every maze, in order, the program writes the
fewest 4-directional moves from `S` to `E`, or `-1` when the exit is
unreachable.

## Algorithm

Bidirectional breadth-first search from both `S` and `E`, always
expanding the smaller frontier one whole level at a time, which keeps
the explored area small in open grids and follows narrow corridors
cheaply. The first level expansion that touches the other search gives
the exact shortest distance, taking the minimum over every meeting
found in that level.

Speed details:

- The maze is parsed as raw bytes. A translation table turns walls and
  the newline row separators into wall markers, and a wall border is
  added around the grid, so neighbour checks need no bounds tests and
  no row splitting.
- One signed distance list serves both searches: positive entries are
  `distance + 1` from the start, negative entries are
  `-(distance + 1)` from the exit, zero means unvisited.
- Frontiers are plain lists; neighbour checks are unrolled inline with
  local variable binding throughout the hot loop.
- A frontier of size one walks its corridor cell by cell instead of
  paying per-level list overhead, which matters in serpentine mazes
  whose shortest path runs to many thousands of steps.
- A maze with no walls is answered directly with the Manhattan
  distance, and adjacent `S`/`E` cells return `1` immediately.
- In a maze with sparse walls (under a third of cells), a budgeted
  depth-first
  attempt first looks for a path using only moves that reduce the
  Manhattan distance. Any such path is provably optimal, so finding
  one settles the maze without a full search; giving up after the
  budget falls through to the bidirectional BFS, so the worst case
  stays bounded.

## How to run

Python 3.13, standard library only, no network:

```sh
MAKEFUN_INPUT_DIR=/input MAKEFUN_OUTPUT_DIR=/output python3 -P -s main.py
```

It reads the only `<id>.in` file in the input directory and writes the
answers to `<id>.out` in the output directory, one line per maze.

## License

MIT, see [LICENSE](LICENSE).
