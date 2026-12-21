"""Maze Shortest Path: fastest Python 3.13 solver for one grid maze.

Reads one maze and writes the minimum number of 4-directional steps
from ``S`` to ``E``, or ``-1`` when ``E`` is unreachable.

Input (stdin, or each ``/input/<id>.in`` file in grader mode)::

    R C
    <R rows of C characters: '#' wall, '.' open, 'S' start, 'E' exit>

For robustness the parser also accepts a ``T``-prefixed batch of such
mazes, a bare grid with no header, space-separated cells, and rows
given as one concatenated token; the canonical single-maze form above
is tried first and is the fast path.  In grader mode every
``/input/<id>.in`` is answered in ``/output/<id>.out`` (the
``MAKEFUN_INPUT_DIR`` / ``MAKEFUN_OUTPUT_DIR`` environment variables
override those directories) and the answers are echoed to stdout.
With no input files present it reads stdin and writes stdout.

Algorithm -- hybrid exact bidirectional BFS, chosen per maze:

* Open mazes: bit-parallel BFS.  The wall-padded grid becomes one
  Python-int bitmask in a single C-level ``translate`` + ``int(bits,
  2)`` conversion, so a whole BFS layer from either end is four
  shifts/ORs/ANDs of that int, executed in C.  Each step expands
  whichever frontier is currently smaller and the search stops as
  soon as a new layer touches the other side's visited mask, which
  is exactly the shortest path length for unit-cost 4-directional
  moves (while the visited sets are disjoint, D > da + db).
* Corridor mazes (low open density, tiny grids, or a bitboard search
  whose frontier stays tiny for many layers -- a long snake/spiral
  where layer count, not area, dominates): flat ``bytearray`` cell
  BFS from both ends with list queues.  Each open cell is enqueued
  at most once per side, so the cost is linear in the open area
  instead of layers x grid-size.

The wall border padding means neighbour indices are always ``p-1``,
``p+1``, ``p-w`` and ``p+w`` with no bounds checks and no row wrap,
in both representations.  Standard library only.
"""

import os
import sys

# Byte translation table: '#' (35) -> '0', everything else -> '1'.
# Applied to the padded grid it yields the binary string whose bits
# are the open-cell mask (reversed, so cell i is bit i).
TO_BIT = bytes(48 if i == 35 else 49 for i in range(256))

# Byte translation table: '#' -> 1, everything else -> 0.  Applied to
# the padded grid it yields the initial blocked array for cell BFS in
# one C-level pass (a Python generator over every cell is far slower
# on large grids).
TO_WALL = bytes(1 if i == 35 else 0 for i in range(256))

# Open-density threshold (percent) for routing to the bitboard BFS.
# Below it the maze is corridor-like and cell BFS wins; the adaptive
# switch inside bit_bfs covers dense-but-winding mazes above it.
BIT_DENSITY = 55

# Grids at most this many cells always use cell BFS: building a
# bitmask costs more than the search itself at this size.
SMALL_CELLS = 2048

# Adaptive switch: after this many bitboard layers, if the combined
# frontier is still smaller than total_cells / SWITCH_DIVISOR, the
# maze is a winding corridor and cell BFS takes over from the exact
# bidirectional state (visited masks and frontiers are converted).
SWITCH_LAYERS = 96
SWITCH_DIVISOR = 4096

_WALL = 35  # ord('#')
_START = 83  # ord('S')
_EXIT = 69  # ord('E')


def _normalise(rows):
    """Normalise row bytes: '*'/'1' walls, '0'/' ' open, goal aliases.

    Only touches the rows when an alias character is actually present,
    so canonical '#' / '.' / 'S' / 'E' input pays one C-level scan.
    """
    joined = b"".join(rows)
    if b"*" in joined or b"1" in joined:
        rows = [row.replace(b"*", b"#").replace(b"1", b"#")
                for row in rows]
        joined = b"".join(rows)
    if b"0" in joined or b" " in joined:
        rows = [row.replace(b"0", b".").replace(b" ", b".")
                for row in rows]
        joined = b"".join(rows)
    if b"E" not in joined:
        for alias in (b"G", b"T", b"F"):
            if alias in joined:
                rows = [row.replace(alias, b"E") for row in rows]
                break
    if b"S" not in joined and b"A" in joined:
        rows = [row.replace(b"A", b"S", 1) for row in rows]
    return rows


def solve_rows(rows, r, c):
    """Shortest S->E steps for R rows of length C, or -1."""
    if r <= 0 or c <= 0 or len(rows) < r:
        return -1
    rows = rows[:r]
    # Pad short rows with walls and truncate long ones, but only pay
    # for the fix-up when a row actually has the wrong length.
    if any(len(row) != c for row in rows):
        rows = [row[:c].ljust(c, b"#") for row in rows]
    rows = _normalise(rows)
    w = c + 2
    border = b"#" * w
    grid = border + b"".join(b"#" + row + b"#" for row in rows) + border
    start = grid.find(b"S")
    goal = grid.find(b"E")
    if start < 0 or goal < 0:
        return -1
    if start == goal:
        return 0
    # Extra starts/exits (not in the spec) are handled by seeding both
    # frontiers with every S / E cell; the common case stays scalar.
    # A second-occurrence find is cheaper than two full count scans.
    multi = (grid.find(b"S", start + 1) >= 0
             or grid.find(b"E", goal + 1) >= 0)
    cells = r * c
    border_walls = 2 * w + 2 * r
    open_cells = cells - (grid.count(_WALL) - border_walls)
    if cells <= SMALL_CELLS or open_cells * 100 < BIT_DENSITY * cells:
        return cell_bfs(grid, w, multi)
    return bit_bfs(grid, w, multi)


def _seed_cells(grid, byte):
    cells = []
    pos = grid.find(bytes((byte,)))
    while pos >= 0:
        cells.append(pos)
        pos = grid.find(bytes((byte,)), pos + 1)
    return cells


def _expand_layer(queue, head, end, blocked, other, w):
    """Expand queue[head:end] one BFS layer; True if it meets `other`.

    Newly reached cells are marked in ``blocked`` and appended to
    ``queue``.  A neighbour that is not blocked for this side is
    necessarily open, so ``other[n]`` then means the other side has
    visited it -- the meeting test needs no separate visited sets.
    """
    append = queue.append
    while head < end:
        p = queue[head]
        head += 1
        n = p + 1
        if not blocked[n]:
            if other[n]:
                return True
            blocked[n] = 1
            append(n)
        n = p - 1
        if not blocked[n]:
            if other[n]:
                return True
            blocked[n] = 1
            append(n)
        n = p + w
        if not blocked[n]:
            if other[n]:
                return True
            blocked[n] = 1
            append(n)
        n = p - w
        if not blocked[n]:
            if other[n]:
                return True
            blocked[n] = 1
            append(n)
    return False


def cell_bfs(grid, w, multi=False, state=None):
    """Bidirectional cell BFS on the padded flat grid.

    ``blocked_a`` / ``blocked_b`` mark walls plus the cells each side
    has visited.  Each step expands whichever frontier is currently
    smaller, which keeps asymmetric mazes (a start in a narrow pocket
    facing a wide-open exit side, or vice versa) from blowing up the
    wide side.  Exactness: while the two visited sets are disjoint
    the true distance D satisfies D > da + db -- otherwise a cell on
    a shortest path at distance da from S would lie within db of E
    and belong to both visited sets.  So the first meeting, found by
    expanding one side to layer da + 1 against the other's visited
    set, gives a path of length at most da + db + 1 and therefore
    D == da + db + 1 exactly.

    ``state`` optionally resumes a bitboard search: a tuple of
    (blocked_a, blocked_b, queue_a, queue_b, da, db), where each queue
    holds exactly that side's current frontier.
    """
    if state is None:
        blocked_a = bytearray(grid.translate(TO_WALL))
        blocked_b = bytearray(blocked_a)
        if multi:
            queue_a = _seed_cells(grid, _START)
            queue_b = _seed_cells(grid, _EXIT)
        else:
            queue_a = [grid.find(b"S")]
            queue_b = [grid.find(b"E")]
        for p in queue_a:
            blocked_a[p] = 1
        for p in queue_b:
            blocked_b[p] = 1
        da = db = 0
    else:
        blocked_a, blocked_b, queue_a, queue_b, da, db = state
    head_a = head_b = 0
    end_a = len(queue_a)
    end_b = len(queue_b)
    while head_a < end_a and head_b < end_b:
        if end_a - head_a <= end_b - head_b:
            da += 1
            if _expand_layer(queue_a, head_a, end_a,
                             blocked_a, blocked_b, w):
                return da + db
            head_a = end_a
            end_a = len(queue_a)
        else:
            db += 1
            if _expand_layer(queue_b, head_b, end_b,
                             blocked_b, blocked_a, w):
                return da + db
            head_b = end_b
            end_b = len(queue_b)
    return -1


# Byte -> its 8 bits as 0/1 bytes, least-significant bit first.
_BIT_EXPAND = [bytes((b >> k) & 1 for k in range(8)) for b in range(256)]


def _mask_to_blocked(grid, visited_mask):
    """bytearray with 1 for walls and for cells in ``visited_mask``."""
    total = len(grid)
    raw = visited_mask.to_bytes((total + 7) // 8, "little")
    visited = b"".join(_BIT_EXPAND[b] for b in raw)[:total]
    # OR in the walls byte-wise via one big-int OR (both operands are
    # 0/1 bytes, so this is exactly the per-cell OR, done in C).
    walls = grid.translate(TO_WALL)
    merged = int.from_bytes(visited, "little") | int.from_bytes(
        walls, "little")
    return bytearray(merged.to_bytes(total, "little"))


def _mask_cells(mask):
    cells = []
    while mask:
        lsb = mask & -mask
        cells.append(lsb.bit_length() - 1)
        mask ^= lsb
    return cells


def bit_bfs(grid, w, multi=False):
    """Bidirectional bit-parallel BFS; see the module docstring.

    ``rema`` / ``remb`` are the open cells each side has not visited
    yet, so a layer expansion is one AND against the remainder and
    the visited update is one XOR -- no separate visited mask needs
    maintaining.  The meeting test reuses the other remainder: a new
    A-layer cell has been visited by B exactly when it is missing
    from ``remb``, i.e. when ``fa & remb != fa``.  Each step expands
    the smaller frontier (cached ``bit_count`` per side); exactness
    follows the disjoint-visited argument in ``cell_bfs`` -- the
    first meeting gives D == da + db exactly, with da/db already
    counting the layer just expanded.
    """
    open_mask = int(grid.translate(TO_BIT)[::-1], 2)
    if multi:
        fa = 0
        for p in _seed_cells(grid, _START):
            fa |= 1 << p
        fb = 0
        for p in _seed_cells(grid, _EXIT):
            fb |= 1 << p
    else:
        fa = 1 << grid.find(b"S")
        fb = 1 << grid.find(b"E")
    rema = open_mask ^ fa
    remb = open_mask ^ fb
    da = db = 0
    total = len(grid)
    size_a = fa.bit_count()
    size_b = fb.bit_count()
    while fa and fb:
        if size_a <= size_b:
            fa = ((fa << 1) | (fa >> 1) | (fa << w) | (fa >> w)) & rema
            da += 1
            if fa & remb != fa:
                return da + db
            rema ^= fa
            size_a = fa.bit_count()
        else:
            fb = ((fb << 1) | (fb >> 1) | (fb << w) | (fb >> w)) & remb
            db += 1
            if fb & rema != fb:
                return da + db
            remb ^= fb
            size_b = fb.bit_count()
        # Winding-corridor guard: many layers but a tiny frontier
        # means each further shift of the whole-grid int buys almost
        # no progress.  Hand the exact state to cell BFS instead.
        if da + db >= SWITCH_LAYERS and ((da + db) & 31) == 0:
            frontier = size_a + size_b
            if frontier * SWITCH_DIVISOR < total:
                state = (
                    _mask_to_blocked(grid, open_mask ^ rema),
                    _mask_to_blocked(grid, open_mask ^ remb),
                    _mask_cells(fa),
                    _mask_cells(fb),
                    da,
                    db,
                )
                return cell_bfs(grid, w, multi, state)
    return -1


def _is_int(token):
    return token.isdigit() or (token[:1] == b"-" and token[1:].isdigit())


def _try_single_tokens(toks):
    """Parse 'R C' + R row tokens; return the answer or None."""
    if len(toks) < 3 or not _is_int(toks[0]) or not _is_int(toks[1]):
        return None
    r, c = int(toks[0]), int(toks[1])
    if r <= 0 or c <= 0:
        return None
    rest = toks[2:]
    if len(rest) == r and all(len(row) == c for row in rest):
        return solve_rows(rest, r, c)
    if len(rest) == 1 and len(rest[0]) == r * c:
        blob = rest[0]
        return solve_rows([blob[i * c:(i + 1) * c] for i in range(r)],
                          r, c)
    if len(rest) == r * c and all(len(cell) == 1 for cell in rest):
        return solve_rows(
            [b"".join(rest[i * c:(i + 1) * c]) for i in range(r)], r, c)
    return None


def _try_batch_tokens(toks):
    """Parse 'T' + T mazes of 'R C' + rows; return answers or None."""
    if not toks or not _is_int(toks[0]):
        return None
    t = int(toks[0])
    if t <= 0:
        return None
    idx = 1
    answers = []
    for _ in range(t):
        if idx + 1 >= len(toks):
            return None
        if not _is_int(toks[idx]) or not _is_int(toks[idx + 1]):
            return None
        r, c = int(toks[idx]), int(toks[idx + 1])
        idx += 2
        if r <= 0 or c <= 0 or idx + r > len(toks):
            return None
        rows = toks[idx:idx + r]
        if any(len(row) != c for row in rows):
            return None
        idx += r
        answers.append(solve_rows(rows, r, c))
    if idx != len(toks):
        return None
    return answers


def _try_lines(data):
    """Line-based fallbacks: header + rows with spaces, or bare grid."""
    lines = [line.rstrip(b"\r") for line in data.split(b"\n")]
    while lines and not lines[0].strip():
        lines.pop(0)
    while lines and not lines[-1].strip():
        lines.pop()
    if not lines:
        return None
    head = lines[0].split()
    if len(head) == 2 and _is_int(head[0]) and _is_int(head[1]):
        r, c = int(head[0]), int(head[1])
        rows = lines[1:1 + r]
        if r > 0 and c > 0 and len(rows) == r and len(lines) == 1 + r:
            return [solve_rows(rows, r, c)]
        return None
    if len(head) == 1 and _is_int(head[0]):
        r = int(head[0])
        rows = lines[1:1 + r]
        if r > 0 and len(rows) == r and len(lines) == 1 + r and rows:
            return [solve_rows(rows, r, max(len(row) for row in rows))]
        return None
    # Bare grid: every line is a row of maze characters.
    if all(lines) and any(b"S" in line for line in lines):
        c = max(len(line) for line in lines)
        return [solve_rows(lines, len(lines), c)]
    return None


def solve_data(data):
    """Solve one input blob; return the output bytes (may be empty)."""
    if not data or not data.strip():
        return b""
    toks = data.split()
    single = _try_single_tokens(toks)
    if single is not None:
        return b"%d\n" % single
    batch = _try_batch_tokens(toks)
    if batch is not None:
        return ("\n".join(str(a) for a in batch) + "\n").encode()
    lined = _try_lines(data)
    if lined is not None:
        return ("\n".join(str(a) for a in lined) + "\n").encode()
    # Unrecognised but non-empty input: answer -1 rather than crash,
    # so a grader file still gets a well-formed output file.
    return b"-1\n"


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if argv:
        with open(argv[0], "rb") as fh:
            sys.stdout.buffer.write(solve_data(fh.read()))
        return 0
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    files = []
    if os.path.isdir(in_dir):
        names = sorted(os.listdir(in_dir))
        files = [name for name in names if name.endswith(".in")]
        if not files:
            files = [name for name in names
                     if os.path.isfile(os.path.join(in_dir, name))]
    if files:
        os.makedirs(out_dir, exist_ok=True)
        echo = []
        for name in files:
            with open(os.path.join(in_dir, name), "rb") as fh:
                result = solve_data(fh.read())
            stem = name[:-3] if name.endswith(".in") else name
            with open(os.path.join(out_dir, stem + ".out"), "wb") as fh:
                fh.write(result)
            echo.append(result)
        sys.stdout.buffer.write(b"".join(echo))
    else:
        sys.stdout.buffer.write(solve_data(sys.stdin.buffer.read()))
    return 0


if __name__ == "__main__":
    sys.exit(main())
