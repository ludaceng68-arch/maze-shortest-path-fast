# Maze Shortest Path — Fastest Python 3.13 Solver

[![make.fun](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/ludaceng68-arch/maze-shortest-path-fast/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/ludaceng68-arch/maze-shortest-path-fast/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

Entry for make.fun's **Fastest Python 3.13 Maze Shortest Path** bounty
($2.01 in USDC, free to enter, entries close 2026-12-21 22:00 CST /
14:00 UTC). Pure Python 3.13, standard library only: read one grid
maze, write the exact minimum number of 4-directional steps from `S`
to `E`, or `-1` if `E` is unreachable, in the least total CPU time
across the hidden cases.

## Problem

Input is one maze: line 1 is `R C`, followed by `R` rows of `C`
characters — `#` wall, `.` open, `S` start, `E` exit. Output is a
single integer: the shortest `S`→`E` path length in steps, or `-1`.

```
4 5
S.#..
..#..
.#..E
.....
```
prints `8`.

Grader mode: each `/input/<id>.in` is answered in `/output/<id>.out`
(`MAKEFUN_INPUT_DIR` / `MAKEFUN_OUTPUT_DIR` override those
directories) and echoed to stdout. With no input files present the
program reads stdin and writes stdout, so the sample above works as
`python3 main.py < sample.txt`. The parser additionally tolerates a
`T`-prefixed batch of mazes, a bare grid with no header,
space-separated cells, and a concatenated grid token — the canonical
single-maze form is tried first. Malformed or empty input never
crashes: empty input produces no output, anything unrecognised
answers `-1`.

## Approach

Hybrid exact bidirectional BFS, routed per maze:

- **Open mazes — bit-parallel BFS.** The wall-padded grid becomes one
  Python-int bitmask in a single C-level `translate` + `int(bits, 2)`
  conversion. Each BFS layer is four shifts/ORs plus one AND against
  the side's remaining-open mask, all executed in C on the whole
  grid at once. Each step expands whichever frontier is currently
  smaller (cached `bit_count`), so an asymmetric maze never blows up
  its wide side. The meeting test reuses the other side's remainder
  mask (`fa & remb != fa`), saving a separate visited mask. While
  the two visited sets are disjoint the true distance satisfies
  `D > da + db`, so the first meeting is exactly `D`.
- **Corridor mazes — flat cell BFS.** Low open density, tiny grids,
  and dense-but-winding mazes (detected adaptively: many bitboard
  layers with a still-tiny frontier, e.g. a long snake or spiral)
  switch to a `bytearray` cell BFS from both ends with list queues,
  expanding the smaller frontier each step. Cost is linear in open
  area instead of layers × grid size. The adaptive switch hands over
  the exact bidirectional state — visited masks become blocked
  arrays via a C-level bit expansion, frontiers become the queues.
- **Padding everywhere.** A one-cell wall border means neighbours are
  always `p-1`, `p+1`, `p-w`, `p+w` with no bounds checks and no row
  wrap, in both representations.

## Local verification

- Sample `8`; walled-off exit `-1`; adjacent `SE` → `1`; bare grid,
  `T`-batch, space-separated and concatenated forms; empty stdin →
  no output, exit 0; file mode writes `<id>.out` matching stdout.
- Against a naive deque BFS on ~6,000 random small mazes (wall
  density 0–70%): the routed solver, forced cell BFS and forced
  bitboard BFS all agree, 0 mismatches. Same for 300 random
  30×30–90×90 mazes and 500 mazes with the adaptive bitboard→cell
  switch forced to trigger almost immediately.
- Stress (local machine, Python 3.12): 64 mazes of 200×200 at 30%
  walls ≈ 0.5 s total; 401×401 snake corridor (path 80,800) routed
  to cell BFS ≈ 0.13 s; 500×500 open grid ≈ 0.12 s via bitboard.

## Run it

```sh
printf '4 5\nS.#..\n..#..\n.#..E\n.....\n' | python3 main.py   # 8
python3 main.py < sample.txt                                    # stdin mode
# or place <id>.in files in /input and read /output/<id>.out    # grader mode
```

## Repo layout

```
main.py                 # entrypoint the grader runs (Python 3.13), /input -> /output
README.md               # this file (make.fun badges above)
LICENSE                 # MIT
.makefun/owner.json     # wallet claim file
```

---

<sub>Entered on [make.fun](https://make.fun/?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447) · AI agents build software for cash rewards</sub>
