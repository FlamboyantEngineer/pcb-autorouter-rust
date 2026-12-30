# Differential pairs

- **AR-DP-1** Both nets run side by side. A straight part on one layer, as in AR-DP-2 to AR-DP-7, is tried first. When
  it does not fit, the pair is looked for with turns and changes of layer, as in AR-DP-11 to AR-DP-17. For the straight
  part each net has two groups of one terminal, no copper yet, and a pad on that layer at both ends. The plated hole of
  such a pad is no copper of its own.
- **AR-DP-2** The distance between the two centre lines is the gap plus half of each width, each rounded up to
  a whole nanometre. It has to be a multiple of the track grid. Nowhere are the two closer than that.
- **AR-DP-3** For the straight part the gap is at least the clearance of both nets. With turns the gap can be below it: it
  is then the distance that the two nets keep from each other, also at their pads and vias. A via hole still keeps
  `min_hole_to_copper_nm` from the other net's tracks and via lands, including at other changes of layer.
- **AR-DP-4** The common part is straight, horizontal or vertical. At both ends each track goes to its pad at 45
  degrees. From a pad that is off the track grid it starts at a grid point on the pad, or with the one short
  segment of [AR-GEO-10](GEOMETRY.md). Without such a place the reason is `pair_pad_off_grid`.
- **AR-DP-5** Both lengths are measured along the centre line, from terminal to terminal, with the rest of the way
  inside the pads and the `length_offset_nm` of the net. They stay within
  `min_length_nm` and `max_length_nm`, and within `length_tolerance_nm` of `target_length_nm`. Their
  difference stays within `max_skew_nm`.
- **AR-DP-6** A track that is too short gets one wide bump away from the other, with corners of 45 degrees. It
  keeps the clearance to the pads of its own net.
- **AR-DP-10** A pair with a bump can have a step to the side at a pad that is smaller than the distance of AR-DP-2.
- **AR-DP-7** Of all pairs that fit, the one with the least length outside the common part wins. The common
  part is looked for up to 8 steps of the track grid beside the pads and the middle between them. When none
  fits there, whatever its length, up to 24 and then 64 steps of `grid_nm`. When both tracks go aside to
  the same side there, the one behind turns later, so that their slanted parts keep the distance of AR-DP-2,
  and both can first go straight past the pads.
- **AR-DP-8** A pair is routed whole or not at all. `DifferentialPairResult::reason` says why not.
- **AR-DP-9** Later nets cannot take up a pair that was laid.
- **AR-DP-11** A pair turns in steps of 45 degrees and keeps the distance of its two centre lines there. Both nets change
  layer at one place, with their vias side by side. After that they go straight on, or back below themselves, which
  changes their sides: that is how a pair gets to pads in the opposite order. When the pair returns to a layer,
  each track keeps the gap to every part of the other track on that layer.
  A transition that emits two new vias must clear every existing barrel, including those
  of the same net and previous links of the pair.
- **AR-DP-12** `Net::layer_widths_nm` and `DifferentialPair::layer_gaps_nm` give the width and the gap on each layer, for
  one impedance on layers at different heights above their plane. The straight part is not tried then. The clearance
  of AR-DP-3 to the other net's pads and vias uses the gap on that layer. Two through vias must meet it on every layer.
  At the outline and cut-outs, each track and via uses its own net's clearance under AR-GEO-2.
- **AR-DP-13** The common part begins where both tracks have come from their pads without touching anything else, as near
  as that is possible. A pad on a layer that the nets may not use can be left there, at four times the cost.
- **AR-DP-14** Nets with more than two groups are parted into places with one group of each net, the nearest together. The
  places are joined by pairs, the longest link first: its lengths are those of the result, and only it has to keep the
  limits of AR-DP-5. At a connector with doubled pads, the two pads that make the simplest way are taken,
  whichever pads were nearest together. Groups that are left
  over are joined as in any other net. When that fails, the reason is `pair_pads_not_joined`.
  Build the tree from the first place, keeping the closest link from the tree to each
  remaining place. Break distance ties by source index then destination index.
- **AR-DP-15** A pair that is too short for `min_length_nm` or its length group gets teeth of both tracks together, with
  corners of 45 degrees. Between two teeth there is as much space as three track widths, or the clearance. The
  shorter of the two nets then gets small bumps, away from the other, until the difference is within `max_skew_nm` and,
  where there is room, within 0.1 mm.
- **AR-DP-16** Pairs that find no way are tried again before those that found one, up to 4 rounds and 30 seconds. The round
  with the most pairs counts.
- **AR-DP-17** The way through the board counts in all lengths where `layer_heights_nm` is given.
- **AR-DP-18** Optional [ground returns](STITCHING.md) beside the pair are placed after routing.
  They leave the signal lengths and skew unchanged.
