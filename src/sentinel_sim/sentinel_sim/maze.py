import random

HORIZONTAL = 'horizontal'
VERTICAL = 'vertical'


def neighbours(cell, columns, rows):
    column, row = cell
    candidates = ((column + 1, row), (column - 1, row), (column, row + 1), (column, row - 1))
    return [(c, r) for c, r in candidates if 0 <= c < columns and 0 <= r < rows]


def adjacent_pairs(columns, rows):
    pairs = set()
    for column in range(columns):
        for row in range(rows):
            if column + 1 < columns:
                pairs.add(frozenset(((column, row), (column + 1, row))))
            if row + 1 < rows:
                pairs.add(frozenset(((column, row), (column, row + 1))))
    return pairs


def carve_passages(columns, rows, extra_openings, seed):
    assert columns >= 2 and rows >= 2 and extra_openings >= 0
    rng = random.Random(seed)
    start = (0, 0)
    visited = {start}
    trail = [start]
    passages = set()
    while trail:
        unvisited = [cell for cell in neighbours(trail[-1], columns, rows) if cell not in visited]
        if not unvisited:
            trail.pop()
            continue
        chosen = rng.choice(unvisited)
        passages.add(frozenset((trail[-1], chosen)))
        visited.add(chosen)
        trail.append(chosen)
    assert len(visited) == columns * rows
    closed = sorted(tuple(sorted(pair)) for pair in adjacent_pairs(columns, rows) - passages)
    for pair in rng.sample(closed, min(extra_openings, len(closed))):
        passages.add(frozenset(pair))
    return passages


def unit_walls(columns, rows, passages):
    walls = []
    for column in range(columns):
        walls.append((HORIZONTAL, 0, column))
        walls.append((HORIZONTAL, rows, column))
    for row in range(rows):
        walls.append((VERTICAL, 0, row))
        walls.append((VERTICAL, columns, row))
    for column in range(columns):
        for row in range(rows):
            if column + 1 < columns and frozenset(((column, row), (column + 1, row))) not in passages:
                walls.append((VERTICAL, column + 1, row))
            if row + 1 < rows and frozenset(((column, row), (column, row + 1))) not in passages:
                walls.append((HORIZONTAL, row + 1, column))
    return walls


def merged_runs(walls):
    lines = {}
    for orientation, line, position in walls:
        lines.setdefault((orientation, line), []).append(position)
    runs = []
    for (orientation, line), positions in sorted(lines.items()):
        positions.sort()
        run_start = previous = positions[0]
        for position in positions[1:]:
            if position != previous + 1:
                runs.append((orientation, line, run_start, previous + 1))
                run_start = position
            previous = position
        runs.append((orientation, line, run_start, previous + 1))
    return runs


def wall_segments(columns, rows, cell_size_m, extra_openings, seed):
    passages = carve_passages(columns, rows, extra_openings, seed)
    half = cell_size_m / 2.0
    segments = []
    for orientation, line, run_start, run_end in merged_runs(unit_walls(columns, rows, passages)):
        fixed = line * cell_size_m - half
        low = run_start * cell_size_m - half
        high = run_end * cell_size_m - half
        if orientation == HORIZONTAL:
            segments.append((low, fixed, high, fixed))
        else:
            segments.append((fixed, low, fixed, high))
    return segments
