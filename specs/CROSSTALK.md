# Track spacing and parallel runs

## Keeping tracks apart

- **AR-XT-1** `Request::track_spacing_nm` and `BoardOptions::track_spacing_nm` map net names
  to minimum gaps between track edges in nanometres. A name is 1 to 1,024 bytes and can
  identify existing copper on a net outside the routing job. A gap is 0 to 20,000,000.
  The map defaults to empty. For example, `"track_spacing_nm": {"CLK": 800000}` asks
  for at least 0.8 mm to tracks of other nets on that layer.
- **AR-XT-2** For two tracks of different nets the larger requested gap applies, in
  addition to the usual clearance rules. The rule covers new tracks and obstacles
  marked as straight tracks. It applies at all angles, including at the ends of tracks.
  The two members of a differential pair keep their own [pair gap](PAIRS.md) to each
  other. The extra spacing applies between them and other nets. Pads, vias, holes,
  polygons and board edges keep their usual rules.
- **AR-XT-3** Searches, including negotiated routing, and subsequent changes to routes
  must respect this spacing. Existing copper can already violate it. The rule does
  not retroactively repair the board. If there is no room, connections can stay open.

## Measuring parallel runs

- **AR-XT-4** Call `request.crosstalk(&reply, gap_nm, min_parallel_nm)` after routing.
  For a board use the request from `Plan::new`. The report includes named straight
  tracks on the board after the moves in the reply, plus the new tracks. Where a
  net has a simpler route in `quality_routes`, its tracks replace that net's new tracks.
  If the same net occurs again, only the last replacement counts, as when applying the reply.
  The two members of a differential pair are exempt from each other.
- **AR-XT-5** Report one row per pair of segments of different nets on the same layer
  that run within five degrees of parallel in either direction. Project onto their
  common angle bisector after aligning the directions. Over the shared projection
  the signed transverse separation varies linearly. Count only the part where its
  magnitude less the two half widths is strictly below `gap_nm`. The counted length
  must be positive and at least `min_parallel_nm`. A nonpositive gap gives an empty
  report. A negative minimum counts as zero. The program's `--crosstalk` mode rejects
  either invalid threshold before routing.
- **AR-XT-6** Each row gives the layer, the two nets, and two zero-based sources.
  An `existing` index refers to `request.obstacles`, a `routed` index to `reply.tracks`,
  and `simplified` gives a route index in `reply.quality_routes` and a track index within
  it. Rows sort by layer name then sources in that order. `parallel_nm` gives the
  counted length and `gap_nm` the least transverse edge gap, floored at zero. Both
  can have fractional nanometres.

This measurement screens the layout for close runs. It does not combine successive
segments, measure coupling between layers or predict noise voltage. Choose gaps from
the board's electrical constraints. [EM-AWARE.md](EM-AWARE.md) estimates coupling from
what the signals are.
