"""Fastest shortest-path solver for grid mazes.

Reads the single ``<id>.in`` file from ``MAKEFUN_INPUT_DIR`` (default
``/input``) and writes one answer per maze to ``<id>.out`` in
``MAKEFUN_OUTPUT_DIR`` (default ``/output``).  Each answer is the fewest
4-directional moves from ``S`` to ``E``, or ``-1`` when unreachable.

Algorithm: bidirectional breadth-first search, always expanding the
smaller frontier one whole level at a time.  The maze bytes are padded
with a wall border (the newline separators double as side walls), so
neighbour checks need no bounds tests.  One signed distance list serves
both searches: positive values are ``distance + 1`` from the start,
negative values are ``-(distance + 1)`` from the exit, zero is unvisited.
When a frontier of size one is chosen, the search walks the corridor
cell by cell instead of paying per-level list overhead.  A maze with no
walls is answered directly with the Manhattan distance, and a sparse-wall
maze first gets a budgeted attempt at a Manhattan-length monotone path,
which is optimal whenever one exists.
"""

import os

# Byte translation for the raw maze chunk: wall '#' and the newline row
# separators become 1, 'S' becomes 2, 'E' becomes 3, everything else
# (open '.') becomes 0.
_TABLE = bytes(
    1 if i in (35, 10) else 2 if i == 83 else 3 if i == 69 else 0
    for i in range(256)
)


def _walk_forward(grid, dist, width, cell, level):
    """Walk a size-one start-side frontier through a corridor.

    Returns ``(answer, cell, level, branches)``.  ``answer`` is set when
    the walk meets the exit-side search or hits a dead end; otherwise
    ``branches`` lists the unvisited neighbours of a branching cell.
    """
    while True:
        branches = 0
        nxt = -1
        best = -1
        nb = cell - 1
        if grid[nb] != 1:
            v = dist[nb]
            if v == 0:
                branches += 1
                nxt = nb
            elif v < 0:
                cand = level - v
                if best < 0 or cand < best:
                    best = cand
        nb = cell + 1
        if grid[nb] != 1:
            v = dist[nb]
            if v == 0:
                branches += 1
                nxt = nb
            elif v < 0:
                cand = level - v
                if best < 0 or cand < best:
                    best = cand
        nb = cell - width
        if grid[nb] != 1:
            v = dist[nb]
            if v == 0:
                branches += 1
                nxt = nb
            elif v < 0:
                cand = level - v
                if best < 0 or cand < best:
                    best = cand
        nb = cell + width
        if grid[nb] != 1:
            v = dist[nb]
            if v == 0:
                branches += 1
                nxt = nb
            elif v < 0:
                cand = level - v
                if best < 0 or cand < best:
                    best = cand
        if best >= 0:
            return best, cell, level, None
        if branches == 0:
            return -1, cell, level, None
        if branches > 1:
            lst = [
                nb
                for nb in (cell - 1, cell + 1, cell - width, cell + width)
                if grid[nb] != 1 and dist[nb] == 0
            ]
            return None, cell, level, lst
        level += 1
        dist[nxt] = level + 1
        cell = nxt


def _walk_backward(grid, dist, width, cell, level):
    """Walk a size-one exit-side frontier through a corridor."""
    while True:
        branches = 0
        nxt = -1
        best = -1
        nb = cell - 1
        if grid[nb] != 1:
            v = dist[nb]
            if v == 0:
                branches += 1
                nxt = nb
            elif v > 0:
                cand = level + v
                if best < 0 or cand < best:
                    best = cand
        nb = cell + 1
        if grid[nb] != 1:
            v = dist[nb]
            if v == 0:
                branches += 1
                nxt = nb
            elif v > 0:
                cand = level + v
                if best < 0 or cand < best:
                    best = cand
        nb = cell - width
        if grid[nb] != 1:
            v = dist[nb]
            if v == 0:
                branches += 1
                nxt = nb
            elif v > 0:
                cand = level + v
                if best < 0 or cand < best:
                    best = cand
        nb = cell + width
        if grid[nb] != 1:
            v = dist[nb]
            if v == 0:
                branches += 1
                nxt = nb
            elif v > 0:
                cand = level + v
                if best < 0 or cand < best:
                    best = cand
        if best >= 0:
            return best, cell, level, None
        if branches == 0:
            return -1, cell, level, None
        if branches > 1:
            lst = [
                nb
                for nb in (cell - 1, cell + 1, cell - width, cell + width)
                if grid[nb] != 1 and dist[nb] == 0
            ]
            return None, cell, level, lst
        level += 1
        dist[nxt] = -(level + 1)
        cell = nxt


def solve_maze(chunk):
    """Return the shortest S->E distance for one maze chunk, or -1."""
    nl = chunk.find(10)
    cols = nl if nl >= 0 else len(chunk)
    width = cols + 1
    border = b"\x01" * width
    grid = border + chunk.translate(_TABLE) + b"\x01" + border
    start = grid.find(2)
    exit_ = grid.find(3)
    s_row, s_col = divmod(start, width)
    e_row, e_col = divmod(exit_, width)
    manhattan = abs(s_row - e_row) + abs(s_col - e_col)
    if manhattan == 1:
        return 1
    walls = chunk.count(b"#")
    if walls == 0:
        return manhattan
    rows = (len(chunk) + 1) // width

    if walls * 3 < rows * cols:
        # Sparse walls: try to reach the exit using only moves that
        # reduce the Manhattan distance.  Any such path has length
        # exactly ``manhattan``, which no path can beat, so finding one
        # settles the maze without a full search.  The attempt is
        # budgeted; giving up simply falls through to the BFS below.
        step_r = ((e_row > s_row) - (e_row < s_row)) * width
        step_c = (e_col > s_col) - (e_col < s_col)
        visited = bytearray(len(grid))
        visited[start] = 1
        stack = [(start, abs(e_row - s_row), abs(e_col - s_col))]
        budget = 3000 + manhattan * 4
        while stack:
            cell, r_left, c_left = stack.pop()
            if cell == exit_:
                return manhattan
            budget -= 1
            if budget < 0:
                break
            if r_left >= c_left:
                if c_left:
                    nb = cell + step_c
                    if grid[nb] != 1 and not visited[nb]:
                        visited[nb] = 1
                        stack.append((nb, r_left, c_left - 1))
                if r_left:
                    nb = cell + step_r
                    if grid[nb] != 1 and not visited[nb]:
                        visited[nb] = 1
                        stack.append((nb, r_left - 1, c_left))
            else:
                if r_left:
                    nb = cell + step_r
                    if grid[nb] != 1 and not visited[nb]:
                        visited[nb] = 1
                        stack.append((nb, r_left - 1, c_left))
                if c_left:
                    nb = cell + step_c
                    if grid[nb] != 1 and not visited[nb]:
                        visited[nb] = 1
                        stack.append((nb, r_left, c_left - 1))

    dist = [0] * len(grid)
    dist[start] = 1
    dist[exit_] = -1
    front_a = [start]
    front_b = [exit_]
    level_a = 0
    level_b = 0

    while front_a and front_b:
        if len(front_a) <= len(front_b):
            if len(front_a) == 1:
                answer, _cell, level_a, branches = _walk_forward(
                    grid, dist, width, front_a[0], level_a
                )
                if answer is not None:
                    return answer
                level_a += 1
                mark = level_a + 1
                for nb in branches:
                    dist[nb] = mark
                front_a = branches
                continue
            level_a += 1
            mark = level_a + 1
            nxt = []
            append = nxt.append
            best = -1
            for cell in front_a:
                nb = cell - 1
                if grid[nb] != 1:
                    v = dist[nb]
                    if v == 0:
                        dist[nb] = mark
                        append(nb)
                    elif v < 0:
                        cand = level_a - v - 1
                        if best < 0 or cand < best:
                            best = cand
                nb = cell + 1
                if grid[nb] != 1:
                    v = dist[nb]
                    if v == 0:
                        dist[nb] = mark
                        append(nb)
                    elif v < 0:
                        cand = level_a - v - 1
                        if best < 0 or cand < best:
                            best = cand
                nb = cell - width
                if grid[nb] != 1:
                    v = dist[nb]
                    if v == 0:
                        dist[nb] = mark
                        append(nb)
                    elif v < 0:
                        cand = level_a - v - 1
                        if best < 0 or cand < best:
                            best = cand
                nb = cell + width
                if grid[nb] != 1:
                    v = dist[nb]
                    if v == 0:
                        dist[nb] = mark
                        append(nb)
                    elif v < 0:
                        cand = level_a - v - 1
                        if best < 0 or cand < best:
                            best = cand
            if best >= 0:
                return best
            front_a = nxt
        else:
            if len(front_b) == 1:
                answer, _cell, level_b, branches = _walk_backward(
                    grid, dist, width, front_b[0], level_b
                )
                if answer is not None:
                    return answer
                level_b += 1
                mark = -(level_b + 1)
                for nb in branches:
                    dist[nb] = mark
                front_b = branches
                continue
            level_b += 1
            mark = -(level_b + 1)
            nxt = []
            append = nxt.append
            best = -1
            for cell in front_b:
                nb = cell - 1
                if grid[nb] != 1:
                    v = dist[nb]
                    if v == 0:
                        dist[nb] = mark
                        append(nb)
                    elif v > 0:
                        cand = level_b + v - 1
                        if best < 0 or cand < best:
                            best = cand
                nb = cell + 1
                if grid[nb] != 1:
                    v = dist[nb]
                    if v == 0:
                        dist[nb] = mark
                        append(nb)
                    elif v > 0:
                        cand = level_b + v - 1
                        if best < 0 or cand < best:
                            best = cand
                nb = cell - width
                if grid[nb] != 1:
                    v = dist[nb]
                    if v == 0:
                        dist[nb] = mark
                        append(nb)
                    elif v > 0:
                        cand = level_b + v - 1
                        if best < 0 or cand < best:
                            best = cand
                nb = cell + width
                if grid[nb] != 1:
                    v = dist[nb]
                    if v == 0:
                        dist[nb] = mark
                        append(nb)
                    elif v > 0:
                        cand = level_b + v - 1
                        if best < 0 or cand < best:
                            best = cand
            if best >= 0:
                return best
            front_b = nxt
    return -1


def main():
    input_dir = os.environ.get("MAKEFUN_INPUT_DIR") or "/input"
    output_dir = os.environ.get("MAKEFUN_OUTPUT_DIR") or "/output"
    names = [n for n in os.listdir(input_dir) if n.endswith(".in")]
    if not names:
        names = os.listdir(input_dir)
    name = sorted(names)[0]
    with open(os.path.join(input_dir, name), "rb") as handle:
        data = handle.read()
    data = data.rstrip(b"\n")
    chunks = data.split(b"\n\n") if data else []
    answers = [str(solve_maze(chunk)) for chunk in chunks]
    os.makedirs(output_dir, exist_ok=True)
    out_name = name[:-3] + ".out" if name.endswith(".in") else name + ".out"
    with open(os.path.join(output_dir, out_name), "wb") as handle:
        handle.write(("\n".join(answers) + "\n").encode())


if __name__ == "__main__":
    main()
