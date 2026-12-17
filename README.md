# Fastest Python 3.13 Maze Shortest-Path Solver

[![make.fun](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/newmrd0003-create/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/leaderboard)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/newmrd0003-create/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

## About

`main.py` reads the mazes in `/input/<id>.in` (stdin for local testing)
and writes, for each maze, the fewest 4-directional moves from `S` to
`E` — or `-1` when `E` cannot be reached — one answer per line to
`/output/<id>.out`.

Two engines are chosen per maze from its size, wall density and the
Manhattan distance between `S` and `E`:

- **Packed-bitset BFS** for wide-frontier mazes (open grids, sparse
  random walls, pillar lattices, rooms): the whole grid is one Python
  integer, one bit per cell with the newline column as a zero guard bit
  so steps never wrap between rows. Each BFS level is four shifts plus
  a few AND/OR/XOR operations on that integer, all in C. The mask is
  built by translating the maze bytes to 0/1 bytes, reading them as a
  little-endian integer, and compressing the spaced bits into packed
  bits with a SWAR-style shift/mask ladder. A corridor-narrow frontier,
  or a search running far past the Manhattan bound, abandons the bitset
  early and redoes the maze with the cell engine.
- **Bidirectional cell BFS** for perfect and looped mazes, corridors,
  dense walls and no-path mazes: a padded bytearray grid where walls and
  newlines share one blocked value, neighbours at `p-1, p+1, p-W, p+W`
  with a single byte test and no bounds checks, expanding the smaller
  frontier each level. Cells carry only a side marker; the first touch
  of the other side gives the answer as `ds+de` or `ds+de-1` depending
  on whether the touched cell is in the other frontier. Long corridors
  finish as a plain one-way BFS from the S frontier after one C-level
  translate clears the E-side marks.

Verified locally against an independent breadth-first search on tens of
thousands of random small mazes plus large structured ones (open,
random-wall, perfect, looped, serpentine, pillar lattice, 1-by-1900 and
1200-by-1 corridors), and byte-exact on the kit's three public examples.
