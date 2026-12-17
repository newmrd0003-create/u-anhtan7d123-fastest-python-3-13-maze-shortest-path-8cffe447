"""Fastest Python 3.13 Maze Shortest-Path Solver.

One answer per maze: the fewest 4-directional moves from S to E, or -1.

Two engines, chosen per maze from its size, wall density and the
Manhattan distance between S and E (a lower bound on the answer):

* Packed-bitset BFS for wide-frontier mazes (open grids, sparse random
  walls, pillar lattices, rooms).  The whole grid is one Python integer,
  one bit per cell (the newline column stays as a zero guard bit, so a
  step left or right can never wrap to the next row).  Each BFS level is
  four shifts and a few AND/OR/XOR operations on that integer, all in C,
  so a level costs O(cells/word) regardless of frontier width.  The mask
  is built by translating the maze bytes to 0/1 bytes, reading them as a
  little-endian integer (one usable bit per byte), then compressing those
  spaced bits into packed bits with a SWAR-style shift/mask ladder.
  If the frontier stays corridor-narrow, or the search runs far past the
  Manhattan bound (a serpentine or perfect maze in disguise), the bitset
  run is abandoned early and the maze is redone with the cell engine;
  the wasted work is bounded by the abort checks.

* Bidirectional cell BFS for everything else (perfect and looped mazes,
  corridors, dense walls, no-path mazes).  The grid is a bytearray with a
  wall row padded above and below; the newline bytes and walls share one
  blocked value, so neighbours are just p-1, p+1, p-W, p+W with a single
  byte test and no bounds checks.  The smaller frontier is expanded each
  level, which stops almost at once when one side is shut in a small
  region.  Cells carry only a side marker (2 from S, 3 from E): the
  first time an expansion touches the other side's visited cells the
  answer is ds+de when the touched cell is in the other frontier and
  ds+de-1 otherwise.  If both frontiers stay tiny for hundreds of levels
  (a long corridor), the E-side marks are cleared with one C-level
  translate and the search finishes as a plain one-way BFS from the
  S frontier, which is cheaper per cell there.
"""

from os import listdir

# Maze byte -> cell state: '#' and '\n' and 'S' blocked (1), '.'/'E' open (0).
_BLOCKED = bytes(1 if i in (35, 10, 83) else 0 for i in range(256))
# Maze byte -> open bit: 1 unless '#' or '\n'.
_OPEN = bytes(0 if i in (35, 10) else 1 for i in range(256))
# Clear E-side marks (3 -> 0) when switching bidirectional to one-way.
_CLEAR_E = bytes(0 if i == 3 else i for i in range(256))


def _bitset(chunk, W, S, E, manhattan):
    """Level BFS over a packed bitmask.  Returns the answer, or None to
    abandon this engine for the cell engine."""
    n = len(chunk)
    x = int.from_bytes(chunk.translate(_OPEN), "little")
    shift = 7
    block = 16
    while block // 16 < n:
        valid = block // 8
        pat = (1 << valid) - 1
        reps = (8 * n) // block + 1
        mask = int.from_bytes(pat.to_bytes(block // 8, "little") * reps, "little")
        x = (x | (x >> shift)) & mask
        shift *= 2
        block *= 2
    unvisited = x
    frontier = 1 << S
    unvisited ^= frontier
    ebit = 1 << E
    limit = 2 * manhattan + 128
    narrow = max(8, n // 6000)
    d = 0
    while True:
        frontier = (
            (frontier << 1) | (frontier >> 1) | (frontier << W) | (frontier >> W)
        ) & unvisited
        if not frontier:
            return -1
        d += 1
        if d >= manhattan and frontier & ebit:
            return d
        unvisited ^= frontier
        if d > limit:
            return None
        if d == 24 or d == 48:
            # Corridor-narrow frontier: the cell engine is far cheaper.
            if frontier.bit_count() < 6:
                return None
        elif 128 <= d < manhattan // 2 and d % 32 == 0:
            # In the first half of the way to E the frontier of a wide
            # search is still growing; a narrow one means cells win.
            # Later the frontier may just be the shrinking tail of a
            # wide search, so never abort there.
            if frontier.bit_count() < narrow:
                return None


def _cell(chunk, W, S, E):
    """Bidirectional BFS over a padded bytearray grid."""
    g = bytearray(b"\x01" * W + chunk.translate(_BLOCKED) + b"\x01" * W)
    S += W
    E += W
    g[S] = 2
    g[E] = 3
    fs = [S]
    fe = [E]
    ds = 0
    de = 0
    while fs and fe:
        if len(fs) <= len(fe):
            ds += 1
            nf = []
            ap = nf.append
            cand = -1
            for p in fs:
                n = p - 1
                v = g[n]
                if v == 0:
                    g[n] = 2
                    ap(n)
                elif v == 3:
                    cand = n
                n = p + 1
                v = g[n]
                if v == 0:
                    g[n] = 2
                    ap(n)
                elif v == 3:
                    cand = n
                n = p - W
                v = g[n]
                if v == 0:
                    g[n] = 2
                    ap(n)
                elif v == 3:
                    cand = n
                n = p + W
                v = g[n]
                if v == 0:
                    g[n] = 2
                    ap(n)
                elif v == 3:
                    cand = n
            if cand >= 0:
                return ds + de if cand in set(fe) else ds + de - 1
            fs = nf
        else:
            de += 1
            nf = []
            ap = nf.append
            cand = -1
            for p in fe:
                n = p - 1
                v = g[n]
                if v == 0:
                    g[n] = 3
                    ap(n)
                elif v == 2:
                    cand = n
                n = p + 1
                v = g[n]
                if v == 0:
                    g[n] = 3
                    ap(n)
                elif v == 2:
                    cand = n
                n = p - W
                v = g[n]
                if v == 0:
                    g[n] = 3
                    ap(n)
                elif v == 2:
                    cand = n
                n = p + W
                v = g[n]
                if v == 0:
                    g[n] = 3
                    ap(n)
                elif v == 2:
                    cand = n
            if cand >= 0:
                return ds + de if cand in set(fs) else ds + de - 1
            fe = nf
        if ds + de > 400 and 0 < len(fs) < 4 and 0 < len(fe) < 4:
            # Long corridor: finish one-way from the S frontier.  E-side
            # marks become open again; S-side marks stay blocked.
            g = bytearray(g.translate(_CLEAR_E))
            g[E] = 0
            frontier = fs
            nf = []
            d = ds
            while frontier:
                d += 1
                ap = nf.append
                for p in frontier:
                    n = p - 1
                    if not g[n]:
                        g[n] = 1
                        ap(n)
                    n = p + 1
                    if not g[n]:
                        g[n] = 1
                        ap(n)
                    n = p - W
                    if not g[n]:
                        g[n] = 1
                        ap(n)
                    n = p + W
                    if not g[n]:
                        g[n] = 1
                        ap(n)
                if g[E]:
                    return d
                frontier, nf = nf, frontier
                nf.clear()
            return -1
    return -1


def solve(chunk):
    if not chunk.endswith(b"\n"):
        chunk += b"\n"
    W = chunk.find(b"\n") + 1
    S = chunk.find(83)
    E = chunk.find(69)
    n = len(chunk)
    if n > 6000:
        manhattan = abs(S // W - E // W) + abs(S % W - E % W)
        # Wide-frontier shapes have sparse walls; perfect mazes and
        # serpentines sit near half walls and go straight to cells.
        if manhattan >= 40 and chunk.count(35) * 5 <= n * 2:
            ans = _bitset(chunk, W, S, E, manhattan)
            if ans is not None:
                return ans
    return _cell(chunk, W, S, E)


def main():
    data = None
    out_path = None
    try:
        names = listdir("/input")
    except OSError:
        names = []
    for name in names:
        if name.endswith(".in"):
            with open("/input/" + name, "rb") as fh:
                data = fh.read()
            out_path = "/output/" + name[:-3] + ".out"
            break
    if data is None:
        from sys import stdin

        data = stdin.buffer.read()
    answers = [solve(chunk) for chunk in data.rstrip(b"\n").split(b"\n\n") if chunk]
    text = "\n".join(map(str, answers)) + "\n"
    if out_path is not None:
        with open(out_path, "w") as fh:
            fh.write(text)
    else:
        from sys import stdout

        stdout.write(text)


if __name__ == "__main__":
    main()
