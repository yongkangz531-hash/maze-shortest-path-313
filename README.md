[![make.fun](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/yongkangz531-hash/maze-shortest-path-313/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/yongkangz531-hash/maze-shortest-path-313/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

# Fastest Python 3.13 Maze Shortest-Path Solver

Entry for the make.fun bounty
[Fastest Python 3.13 Maze Shortest-Path Solver](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447).

`main.py` reads the single file in `/input` (several mazes separated by
blank lines) and writes one shortest-path length per maze to `/output`,
or -1 when the exit cannot be reached.

No single search wins on every maze shape, so the solver picks per maze
from the wall share, estimated from three slices of the maze because
counting every wall of a large maze costs more than the search it saves:

- A capped bidirectional breadth-first search runs first on open
  mazes: if either end is shut in a small region its frontier empties
  quickly and the answer is -1, instead of searching the whole
  reachable side. The newline ending each row stays in the grid as a
  wall, so steps can never wrap between rows, and padding rows absorb
  steps off the top and bottom edges. No distance array is needed:
  the two reached sets are disjoint before a level expands, which
  makes the first meeting step exactly the shortest length.
- A* with the Manhattan estimate for open ground. f is an integer and
  never falls, so the priority queue is Dial's buckets (a dict from f
  to a stack) instead of a heap; on sparse mazes it dives almost
  straight at the exit and touches only a narrow band of cells.
  Expansions are capped, and if f runs far past the Manhattan
  distance the maze is a long corridor and goes to the cell search.
- A bitset breadth-first search (the whole grid as one big integer,
  one level per four shifts) for wide frontiers where A* gave up,
  with a narrow-frontier check that hands serpentine corridors back
  to the cell search. One bit per cell is packed from the translated
  maze with three shift-or-mask stages.
- The plain bidirectional cell search for dense mazes (perfect and
  looped mazes, dense walls), where it visits the fewest cells.

Verified against the kit's three public examples (including the
practice test), against an independent deque BFS on 500 generated
mazes of varying size and wall share, and timed on generated large
mazes: sparse, random-wall, lattice, serpentine, perfect-maze,
wall-line no-path and rooms-with-doors shapes.
