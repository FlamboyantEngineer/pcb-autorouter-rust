# Ground return vias and fences

## Inputs

- **AR-ST-1** Set `ground_vias` on a request or board options to a `GroundViaRule`.
  The default leaves the copper alone. Give a ground `net`, two different copper
  layers in `reference_layers`, `diameter_nm`, `drill_nm` and `clearance_nm`.
  Give a `pair_max_distance_nm`, a nonempty map of `fences`, or both. Each fence
  names a signal and has `pitch_nm` and `gap_nm`. A name is 1 to 1,024 bytes.
  The ground cannot be a fence signal, pair member or length group member.
  Diameters, pitch and pair distance are positive and at most 20 mm. The hole
  must be smaller than the land. Gaps and clearances are from 0 to 20 mm.
- **AR-ST-2** The centre of each ground connection must be in the filled copper
  of that net on both reference layers. In a plain request supply the actual
  filled polygons as obstacles with `zone: true`, the ground net and layer.
  Exclude voids. These polygons give way to new copper. A caller working with
  a `Request` or `Plan` must refill and verify the result after applying it.
  On a board, use the layers' keys, such as `inner1_copper` and `inner2_copper`.
  The checked board call reads filled areas with their holes directly.

## Placement

- **AR-ST-3** After all signal routes, moves and shortcuts, try the pair returns
  first. For each new via of either member, look for a through ground connection
  within `pair_max_distance_nm` of its centre. A return can serve both members.
  Missing ground connections leave the signal routes and their metrics intact.
- **AR-ST-4** Follow every straight segment of the selected nets, including
  existing straight tracks, on both sides. Divide each segment of length
  `L` into `ceil(L / pitch_nm)` equal intervals and sample both endpoints
  and all divisions. Offset each sample along either normal by the track
  half width, the via radius and `gap_nm`. The edge gap must hold to every
  segment of every fenced net, including both arms at an inside bend.
  Arcs and copper without a straight centre line supply no samples.
- **AR-ST-5** Look for the nearest reusable ground barrel within the search
  radius before trying a new site. With fences, a reused drill needs a known
  circular `land_diameter_nm` of at most 20 mm. The board supplies the widest
  land of a through via. Previously placed stitches are available for reuse.
  A new site must be on the via grid and pass the copper, pad, edge, keep-out
  and drill checks. In a plain reply it must clear both the original and
  alternative routes.
- **AR-ST-6** A fence candidate must be on the requested side, at least the
  requested offset from the centre line. Search within the smaller of one
  third of the fence pitch and twice the larger via grid step. For either
  type of return, consider sites in increasing squared distance, then X, then Y.
  For large windows use a grid stride that keeps at most 32 steps each way
  from the closest grid point on each axis. Stop after 32,768 samples or
  500,000 new site checks, or at the caller's stop limit.
- **AR-ST-7** In checked board routing, use the copper that survived repairs
  and withdrawals. Try the new stitches together, refill, then verify that
  connected pads stay connected, both references still cover all reported
  connections and the new vias clear other fills. If any check fails, restore
  the state before stitching. Count only pre-existing returns as reused then.

## Results

- **AR-ST-8** `Reply::ground_vias` for a request and `Routed::ground_vias`
  for a checked board list `signal_net`, the sample or signal via at
  `signal_at`, a fence target in `fence_at` for a row, and the actual
  connection in `ground_at` on success. `placed` adds one via on the ground
  net to the copper. `reused` adds none. `missing_reference` means a layer
  lacks a filled region. `no_site` means the search found no usable location.
  `refill_rejected` means the board check withdrew the new connection.
  A final `stopped` means later targets were left unchecked.

Pitch is a target. Grid rounding, blocked sites and shared barrels can change
the actual spacing. Check the resulting centres, plane continuity and electrical
performance against the board's stackup and signal requirements.
