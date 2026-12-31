#!/usr/bin/env python3
"""Reference values for the coupling of two tracks, from a field solver that shares nothing with the library.

The electric field around two rectangular conductors over a plane, or between two, is solved with finite volumes on a
graded grid and conjugate gradients, on two grids, and the results are extrapolated. The inductance comes from the
same solution without the dielectric. The cross-sections are drawn at random from the sizes of common boards, always
the same ones.

    python3 scripts/coupling_reference.py > crates/pcb-autorouter/src/em/reference.csv

It needs numpy and takes some minutes. The router never runs it: its tests read the file.
"""

import sys

import numpy as np

VACUUM_PERMITTIVITY = 8.8541878128e-12
VACUUM_PERMEABILITY = 4e-7 * np.pi
CASES = 200
SEED = 7


def graded(stops, fine, size, growth):
    """Coordinates through all stops, spaced by `size` at the fine ones and wider away from them."""
    stops = sorted({round(stop, 9) for stop in stops})
    fine = np.array(fine)
    line = [stops[0]]
    for low, high in zip(stops, stops[1:]):
        places = low + (high - low) * (1 - np.cos(np.linspace(0, np.pi, 400))) / 2
        middles = (places[1:] + places[:-1]) / 2
        spacing = size + growth * np.min(np.abs(middles[:, None] - fine[None, :]), axis=1)
        count = np.concatenate([[0], np.cumsum(np.diff(places) / spacing)])
        steps = max(2, int(np.ceil(count[-1])))
        line += list(np.interp(np.linspace(0, count[-1], steps + 1)[1:], count, places))
    return np.array(line)


def capacitance(tracks, top, slab, permittivity, size, growth):
    """The capacitance matrix over that of vacuum. Tracks are (left, right, bottom, top) in mm."""
    sides = [track[0] for track in tracks] + [track[1] for track in tracks]
    levels = [track[2] for track in tracks] + [track[3] for track in tracks]
    span = max(max(levels), top or 0)
    if top is None:
        far = 12 * (span + max(sides) - min(sides))
    else:
        far = 6 * span
    ceiling = top or max(levels) + far
    x = graded([min(sides) - far, *sides, max(sides) + far], sides, size, growth)
    y = graded([0, *levels, ceiling, *([slab] if slab else [])], levels, size, growth)
    across, up = np.meshgrid(x, y, indexing="ij")
    owner = np.zeros(across.shape, int)
    edge = 1e-7
    for index, (left, right, bottom, upper) in enumerate(tracks):
        inside = (across >= left - edge) & (across <= right + edge)
        owner[inside & (up >= bottom - edge) & (up <= upper + edge)] = index + 1
    fixed = owner > 0
    fixed[:, 0] = fixed[:, -1] = True
    fixed[0, :] = fixed[-1, :] = True

    dx, dy = np.diff(x), np.diff(y)
    middle = (y[1:] + y[:-1]) / 2
    material = np.where(middle < slab, permittivity, 1.0) if slab else np.full_like(middle, permittivity)
    cells = np.broadcast_to(material, (len(dx), len(dy)))
    along = np.zeros((len(x) - 1, len(y)))
    along[:, :-1] += cells * dy / 2 / dx[:, None]
    along[:, 1:] += cells * dy / 2 / dx[:, None]
    over = np.zeros((len(x), len(y) - 1))
    over[:-1, :] += cells * dx[:, None] / 2 / dy
    over[1:, :] += cells * dx[:, None] / 2 / dy
    total = np.zeros(across.shape)
    total[:-1] += along
    total[1:] += along
    total[:, :-1] += over
    total[:, 1:] += over

    def flow(potential):
        """The charge at each node."""
        result = np.zeros_like(potential)
        part = along * (potential[:-1] - potential[1:])
        result[:-1] += part
        result[1:] -= part
        part = over * (potential[:, :-1] - potential[:, 1:])
        result[:, :-1] += part
        result[:, 1:] -= part
        return result

    matrix = np.zeros((2, 2))
    for driven in (0, 1):
        start = np.where(owner == driven + 1, 1.0, 0.0)
        change = np.zeros_like(start)
        rest = -flow(start) * ~fixed
        scaled = rest / total
        direction = scaled.copy()
        size_now = size_first = (rest * scaled).sum()
        for _ in range(20000):
            image = flow(direction) * ~fixed
            step = size_now / (direction * image).sum()
            change += step * direction
            rest -= step * image
            scaled = rest / total
            size_next = (rest * scaled).sum()
            if size_next < 1e-18 * size_first:
                break
            direction = scaled + size_next / size_now * direction
            size_now = size_next
        charge = flow(start + change)
        for index in (0, 1):
            matrix[index, driven] = charge[owner == index + 1].sum()
    return matrix


def solve(tracks, top, slab, permittivity):
    """Capacitance in F/m and inductance in H/m."""
    copper = min(track[3] - track[2] for track in tracks)

    def refined(slab, permittivity):
        coarse = capacitance(tracks, top, slab, permittivity, copper / 2, 0.3)
        fine = capacitance(tracks, top, slab, permittivity, copper / 4, 0.15)
        return fine + (fine - coarse) / 1.52

    empty = refined(None, 1.0)
    filled = empty * permittivity if top else refined(slab, permittivity)
    inductance = VACUUM_PERMEABILITY * VACUUM_PERMITTIVITY * np.linalg.inv(VACUUM_PERMITTIVITY * empty)
    return VACUUM_PERMITTIVITY * filled, inductance


def main():
    draw = np.random.default_rng(SEED)

    def between(low, high):
        return float(np.exp(draw.uniform(np.log(low), np.log(high))))

    print("# Written by scripts/coupling_reference.py. Lengths in mm, heights in dielectric only, pF/m and nH/m.")
    print("# cover,top,permittivity,copper,width1,width2,height1,height2,offset,C11,C22,Cm,L11,L22,Lm")
    for index in range(CASES):
        kind = ["microstrip", "stripline", "broadside stripline", "broadside microstrip"][index % 4]
        copper = float(draw.choice([0.0175, 0.035, 0.07]))
        permittivity = between(2, 10)
        widths = [between(0.08, 1), between(0.08, 1)]
        least = max(0.06, 1.6 * copper)
        below, apart, above = between(least, 1.0), between(least, 0.8), between(least, 1.0)
        middle = sum(widths) / 2
        closed = kind.endswith("stripline")
        if kind.startswith("broadside"):
            heights = [below, below + apart]
            offset = float(draw.uniform(0, middle + 2 * (below + apart)))
            top = below + apart + (above if closed else 0)
        else:
            heights = [below, below]
            widest = 1.5 * (below + above) if closed else 4 * below
            offset = middle + between(max(0.08, copper), max(0.1, widest))
            top = below + (above if closed else 0)
        levels = sorted(set(heights))
        bottoms = [height + copper * levels.index(height) for height in heights]
        tracks = [
            (place - width / 2, place + width / 2, bottom, bottom + copper)
            for place, width, bottom in zip([0, offset], widths, bottoms)
        ]
        if closed:
            result = solve(tracks, top + copper * len(levels), None, permittivity)
        else:
            result = solve(tracks, None, max(bottoms), permittivity)
        farads, henries = result[0] * 1e12, result[1] * 1e9
        sizes = [top, permittivity, copper, *widths, *heights, offset]
        values = [farads[0, 0], farads[1, 1], -farads[0, 1], henries[0, 0], henries[1, 1], henries[0, 1]]
        numbers = ",".join(f"{value:.5g}" for value in [*sizes, *values])
        print(f"{'plane' if closed else 'air'},{numbers}")
        sys.stdout.flush()


if __name__ == "__main__":
    main()
