# Pin distances

- **AR-DIST-1** `PinDistance::between(from, to)` and `Terminal::distance_to` measure centre to
  centre in the plane, in nanometres. The signed offsets `dx_nm` and `dy_nm` point from the
  first pin to the second. For absolute offsets `x` and `y`, the straight distance is
  `hypot(x, y)`, the Manhattan distance is `x + y` and the shortest 45 degree path in open
  space is `abs(x - y) + sqrt(2) * min(x, y)`. These estimates ignore layers and obstacles.
- **AR-DIST-2** `board::pin_distance(board, from, to)` splits each name at its last dot and
  looks up an exact component designator and pad number, as in [AR-BRD-19](BOARD.md).
  Across all matches it chooses the nearest distinct pads, even on different nets.
  A malformed name, missing part, missing pad or a single pad at both ends gives an error.
  `board::closest_pads` takes two slices of pad indices. Missing indices are ignored.
  It gives `None` if no two distinct pads remain. Both calls return the two indices in query
  order. They compare squared centre distances exactly. Ties keep the first pair in input
  order, or component then pad order for names.
- **AR-DIST-3** `PadDistance::routed` uses the selected net's current tracks, arcs, vias and pads.
  A connected path reports planar centre-line length plus vertical barrel travel in `length_nm`.
  The vertical part is also given in `via_nm`. The board model uses the layer stack or estimates
  layer depths from board thickness. Branches off the path, package lengths and pours contribute
  no length. No shared net, missing copper and no measured path are separate results. A net above
  the board model's limit of 64 copper pads, or one where it had to limit the joints measured,
  has an explicit status. The geometric distances remain available in each case.
