# Differential pairs

- **AR-DP-1** Both nets run side by side on one layer, without vias. Each has two groups of one terminal, no
  copper yet, and a pad on that layer at both ends. The plated hole of such a pad is no copper of its own.
- **AR-DP-2** The distance between the two centre lines is the gap plus half of each width, each rounded up to
  a whole nanometre. It has to be a multiple of the track grid. Nowhere are the two closer than that.
- **AR-DP-3** The gap is at least the clearance of both nets.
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
