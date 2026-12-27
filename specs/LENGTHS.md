# Lengths

- **AR-LEN-1** `length_matches` has groups of nets with a least length, a greatest length and a greatest difference
  between the longest and the shortest. One of the three is enough. A net can be in several groups.
  Their order does not matter: when a net gets longer for one group, the others are looked at again.
- **AR-LEN-2** The length is measured along the centre line, from terminal to terminal. Where a track ends elsewhere
  in a pad, the rest of the way inside it counts too, and so does the `length_offset_nm` of
  the net, for the way inside the parts. The net has to be one path between two groups, without a branch. It can change layer: with
  `layer_heights_nm` the way through its vias counts too. With only `min_length_nm` 0, a group asks for nothing else than that.
- **AR-LEN-9** Nets of a group that end elsewhere in a pad get a track from there to the terminal, where it is clear.
  KiCad counts only the tracks, so its length is the same as ours then.
- **AR-LEN-3** After all nets are routed, nets that are too short get rows of teeth of one height: out, along, and back, with
  corners cut at 45 degrees. They are made on the longest tracks first, on either side, where they keep all clearances.
  Between two teeth there is as much space as three track widths, or the clearance. What is left goes into one small bump.
  A tooth also keeps the clearance to the pads and the existing copper of its own net, where it would add no
  length or make a branch.
- **AR-LEN-4** The longest net sets the length. Nothing gets longer than its group needs. Bumps never make
  a net longer than the shortest of the group plus the allowed difference, nor longer than the least
  `max_length_nm` of all its groups. When the steps of the straight tracks are too coarse for that, diagonal tracks come first.
- **AR-LEN-5** A group that misses a limit loses the tracks of all its nets, and so do the groups and the differential
  pairs that share a net with it. All other nets stay. These nets are in `Reply::unresolved` with the failure
  `length_match`.
- **AR-LEN-6** A pair in a group that is too short is laid again, longer, with the teeth of [AR-DP-15](PAIRS.md) in both
  of its nets. The single nets of the group get their own. The pair also has its own limits.
- **AR-LEN-7** The clean-up leaves nets with a length alone.
- **AR-LEN-8** `Reply::length_matches` has the lengths of every group, and `Reply::length_tuning` the nets that
  got bumps.
