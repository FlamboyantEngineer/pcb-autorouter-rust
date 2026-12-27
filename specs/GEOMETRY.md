# Geometry

## Clearance

- **AR-GEO-1** New copper keeps the clearance of AR-REQ-4 to all copper of other nets, measured on the
  shapes themselves, not on grid cells. Exactly the clearance is enough, beside a track, a pad, a via and any
  other copper. Without a clearance it still does not touch copper of other nets. Between tracks
  and vias, add the two widths before halving so odd diameters keep their half nanometres.
- **AR-GEO-2** New copper stays inside the outline and outside the cut-outs. Its distance to them is at
  least the larger of `edge_clearance_nm` and the net's clearance. Without both it still does not touch them.
- **AR-GEO-3** A new via keeps its clearance on every layer of the board.
- **AR-GEO-4** The wall of a new hole keeps `min_hole_to_hole_nm` to the wall of every other hole, also on
  its own net. A slot counts as the circle around it. `drills` keep only new holes away: a hole that tracks have
  to avoid also needs an obstacle.
- **AR-GEO-12** The wall of the hole of a new via keeps `min_hole_to_copper_nm` to copper of other nets.
- **AR-GEO-5** The whole land of a new via stays off every pad, also of its own net, unless the pad is in
  `via_in_pad_approved`.

## Shape

- **AR-GEO-6** Every new track is horizontal, vertical or at exactly 45 degrees.
- **AR-GEO-7** A track turns by at most 45 degrees at a corner.
- **AR-GEO-8** A new track does not leave a `corner_guards` point at a right angle to the track that is
  there (within 0.1 degree).

## Grid

- **AR-GEO-9** Corners and joints are on the track grid, via centres on the via grid. A via in a track is on
  both.
- **AR-GEO-10** Only the end in a pad may be off the grid. It lies in the `pad_contact` of a pad of the
  net, or of several that lie on each other, and one straight segment joins it to a point of the track grid no further than the diagonal of a
  grid cell.
- **AR-GEO-11** The search runs on the square grid of `grid_nm`. With a finer `track_grid_nm`, the way out of
  a pad can use the points between, when those of `grid_nm` give none.
