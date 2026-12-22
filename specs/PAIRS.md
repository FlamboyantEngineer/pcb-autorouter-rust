# Differential pairs

- **AR-DP-1** Both nets run side by side on one layer, without vias. Each has two groups of one terminal, no
  copper yet, and a pad on that layer at both ends.
- **AR-DP-2** The distance between the two centre lines is the gap plus half of each width, each rounded up to
  a whole nanometre. It has to be a multiple of the track grid. Nowhere are the two closer than that.
- **AR-DP-3** The gap is at least the clearance of both nets.
- **AR-DP-4** The common part is straight, horizontal or vertical. At both ends each track goes to its pad at 45
  degrees.
- **AR-DP-5** Both lengths are measured along the centre line, from terminal to terminal. They stay within
  `min_length_nm` and `max_length_nm`, and within `length_tolerance_nm` of `target_length_nm`. Their
  difference stays within `max_skew_nm`.
- **AR-DP-6** A track that is too short gets one wide bump away from the other, with corners of 45 degrees.
- **AR-DP-7** Of all pairs that fit, the one with the least length outside the common part wins.
- **AR-DP-8** A pair is routed whole or not at all. `DifferentialPairResult::reason` says why not.
- **AR-DP-9** Later nets cannot take up a pair that was laid.
