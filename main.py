import os

# Byte values in the working grid: 0 wall / newline / padding,
# 1 open and unvisited, 2 reached from S, 3 reached from E.
_TABLE = bytes(
    0 if i in (35, 10) else 1 if i in (46, 83, 69) else i
    for i in range(256)
)


def solve_cell(maze, stride, start, exit_, cap=None):
    """Bidirectional breadth-first search, one whole level at a time.

    The newline at the end of every row stays in the grid as a wall, so
    a step left or right can never wrap to the neighbouring row, and a
    row of padding above and below absorbs steps off the top and
    bottom edges.  No distance array is needed: before a level is
    expanded the two reached sets are disjoint, which forces any
    S-E path to be longer than da + db, while stepping onto a cell
    the other side reached gives a path of da + db + 1, so that
    first meeting step is exactly the shortest length.  With a cap
    on visited cells it doubles as a pre-check: if either end is
    shut in a small region its frontier empties quickly and the
    answer is -1, sparing the other solvers a search of the whole
    reachable side; None means the cap was hit first.
    """
    grid = bytearray(stride)
    grid += maze.translate(_TABLE)
    grid += bytes(stride)
    start += stride
    exit_ += stride
    grid[start] = 2
    grid[exit_] = 3
    front_a = [start]
    front_b = [exit_]
    da = 0
    db = 0
    visited = 2
    while front_a and front_b:
        if len(front_a) <= len(front_b):
            da += 1
            nxt = []
            append = nxt.append
            for p in front_a:
                q = p - 1
                v = grid[q]
                if v == 1:
                    grid[q] = 2
                    append(q)
                elif v == 3:
                    return da + db
                q = p + 1
                v = grid[q]
                if v == 1:
                    grid[q] = 2
                    append(q)
                elif v == 3:
                    return da + db
                q = p - stride
                v = grid[q]
                if v == 1:
                    grid[q] = 2
                    append(q)
                elif v == 3:
                    return da + db
                q = p + stride
                v = grid[q]
                if v == 1:
                    grid[q] = 2
                    append(q)
                elif v == 3:
                    return da + db
            front_a = nxt
            visited += len(nxt)
            if cap is not None and visited > cap:
                return None
        else:
            db += 1
            nxt = []
            append = nxt.append
            for p in front_b:
                q = p - 1
                v = grid[q]
                if v == 1:
                    grid[q] = 3
                    append(q)
                elif v == 2:
                    return da + db
                q = p + 1
                v = grid[q]
                if v == 1:
                    grid[q] = 3
                    append(q)
                elif v == 2:
                    return da + db
                q = p - stride
                v = grid[q]
                if v == 1:
                    grid[q] = 3
                    append(q)
                elif v == 2:
                    return da + db
                q = p + stride
                v = grid[q]
                if v == 1:
                    grid[q] = 3
                    append(q)
                elif v == 2:
                    return da + db
            front_b = nxt
            visited += len(nxt)
            if cap is not None and visited > cap:
                return None
    return -1


def solve_bits(maze, stride, start, exit_):
    """Breadth-first search over the whole grid as one big integer.

    Bit i of the integer is cell i of the maze (newlines included, as
    walls, so left/right steps cannot wrap rows).  One level is four
    shifts and a mask, all in C, which beats stepping cell by cell
    whenever the frontier is wide.  It loses when the path is very
    long and the frontier stays narrow (a serpentine corridor), so
    that case is detected and handed back as None for solve_cell.

    Packing one bit per cell: the translated maze is one 0/1 byte per
    cell; three shift-or-mask stages gather each group of eight bytes
    into the low byte of its 8-byte block, and slicing every eighth
    byte then gives the packed bits.
    """
    cells = maze.translate(_TABLE)
    nbytes = (len(cells) + 7) // 8 * 8
    x = int.from_bytes(cells, "little")
    x = (x | (x >> 7)) & int.from_bytes(b"\x03\x00" * (nbytes // 2), "little")
    x = (x | (x >> 14)) & int.from_bytes(
        b"\x0f\x00\x00\x00" * (nbytes // 4), "little"
    )
    x = (x | (x >> 28)) & int.from_bytes(
        (b"\xff" + b"\x00" * 7) * (nbytes // 8), "little"
    )
    open_mask = int.from_bytes(x.to_bytes(nbytes, "little")[::8], "little")
    frontier = 1 << start
    target = 1 << exit_
    unseen = open_mask ^ frontier
    level = 0
    while True:
        level += 1
        frontier = (
            (frontier << 1)
            | (frontier >> 1)
            | (frontier << stride)
            | (frontier >> stride)
        ) & unseen
        if frontier & target:
            return level
        if not frontier:
            return -1
        unseen ^= frontier
        if level & 127 == 0 and (level >= 8192 or frontier.bit_count() <= 10):
            return None


def solve_astar(maze, stride, start, exit_, cap):
    """A* with the Manhattan distance to E as the estimate.

    f is always an integer and never falls as cells are taken, so
    the priority queue is Dial's buckets: a dict from f to a stack
    of cells, swept upward.  That is far cheaper per cell than a
    heap, and the stack order dives toward E on open ground, so
    only a narrow band of cells is touched.  Where that fails (no
    path, or a maze that forces wide detours) expansions are capped
    and None hands the maze back to the other solvers; if f itself
    runs far past the Manhattan distance the maze is a long
    corridor, and -2 sends it straight to the cell search.  A
    neighbour's estimate is the current cell's plus or minus one,
    decided by which side of E's row and column the current cell
    sits on, so no division is needed per neighbour.
    """
    grid = bytearray(stride)
    grid += maze.translate(_TABLE)
    grid += bytes(stride)
    start += stride
    exit_ += stride
    er, ec = divmod(exit_, stride)
    sr, sc = divmod(start, stride)
    h0 = abs(sr - er) + abs(sc - ec)
    dist = [-1] * len(grid)
    dist[start] = 0
    buckets = {h0: [start]}
    f = h0
    expansions = 0
    while buckets:
        stack = buckets.get(f)
        if not stack:
            f += 1
            continue
        p = stack.pop()
        if not stack:
            del buckets[f]
        r, c = divmod(p, stride)
        h = abs(r - er) + abs(c - ec)
        g = f - h
        if g != dist[p]:
            continue
        if p == exit_:
            return g
        expansions += 1
        if expansions > cap:
            return None
        if f > h0 * 3 + 200 and expansions > 2000:
            return -2
        ng = g + 1
        # Up and down: the estimate falls when stepping toward E's row.
        q = p - stride
        if grid[q] and (dist[q] < 0 or ng < dist[q]):
            dist[q] = ng
            nh = h - 1 if r > er else h + 1
            bucket = buckets.get(ng + nh)
            if bucket is None:
                buckets[ng + nh] = [q]
            else:
                bucket.append(q)
        q = p + stride
        if grid[q] and (dist[q] < 0 or ng < dist[q]):
            dist[q] = ng
            nh = h - 1 if r < er else h + 1
            bucket = buckets.get(ng + nh)
            if bucket is None:
                buckets[ng + nh] = [q]
            else:
                bucket.append(q)
        q = p - 1
        if grid[q] and (dist[q] < 0 or ng < dist[q]):
            dist[q] = ng
            nh = h - 1 if c > ec else h + 1
            bucket = buckets.get(ng + nh)
            if bucket is None:
                buckets[ng + nh] = [q]
            else:
                bucket.append(q)
        q = p + 1
        if grid[q] and (dist[q] < 0 or ng < dist[q]):
            dist[q] = ng
            nh = h - 1 if c < ec else h + 1
            bucket = buckets.get(ng + nh)
            if bucket is None:
                buckets[ng + nh] = [q]
            else:
                bucket.append(q)
    return -1


def solve(maze):
    width = maze.find(b"\n")
    if width < 0:
        width = len(maze)
    stride = width + 1
    start = maze.find(b"S")
    exit_ = maze.find(b"E")
    sr, sc = divmod(start, stride)
    er, ec = divmod(exit_, stride)
    manhattan = abs(sr - er) + abs(sc - ec)
    size = len(maze)
    if size < 12000:
        if maze.count(b"#") == 0:
            return manhattan
        return solve_cell(maze, stride, start, exit_)
    # Wall share decides the solver, and counting every wall of a
    # large maze costs more than the search it saves, so estimate it
    # from three slices.  Only the choice of solver rides on the
    # estimate, never the answer.
    mid = size // 2
    sampled = (
        maze[:4096].count(b"#")
        + maze[mid : mid + 4096].count(b"#")
        + maze[-4096:].count(b"#")
    )
    if sampled == 0 and maze.count(b"#") == 0:
        return manhattan
    density = sampled / 12288
    if density < 0.40:
        answer = solve_cell(maze, stride, start, exit_, cap=4000)
        if answer is not None:
            return answer
    if density < 0.35:
        cap = manhattan * 8 + 4000 if density < 0.05 else manhattan * 14 + 6000
        answer = solve_astar(maze, stride, start, exit_, cap)
        if answer is not None and answer != -2:
            return answer
        if answer == -2:
            return solve_cell(maze, stride, start, exit_)
    if density < 0.40:
        answer = solve_bits(maze, stride, start, exit_)
        if answer is not None:
            return answer
    return solve_cell(maze, stride, start, exit_)


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    name = os.listdir(in_dir)[0]
    with open(os.path.join(in_dir, name), "rb") as f:
        data = f.read()
    answers = [str(solve(maze)) for maze in data.split(b"\n\n")]
    out_name = name[:-3] + ".out" if name.endswith(".in") else name + ".out"
    with open(os.path.join(out_dir, out_name), "w") as f:
        f.write("\n".join(answers))
        f.write("\n")


if __name__ == "__main__":
    main()
