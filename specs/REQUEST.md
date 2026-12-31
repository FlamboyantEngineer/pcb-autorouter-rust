# Request

The API documentation describes every field. This file has the rules between them.

- **AR-REQ-1** A request outside a limit below is refused as a whole with `Error::Invalid`. `Request::validate` says the same without routing.
- **AR-REQ-2** `layers` has all copper layers, top first. `routing_layers` is the part of it that new
  tracks may use. A via goes through all of `layers`.
- **AR-REQ-3** The terminals of a group are already connected. A net with *n* groups needs *n* − 1
  connections. A net with one group needs none.
- **AR-REQ-4** An obstacle with a net keeps other nets away. One without a net keeps every net away. The
  distance is the larger of its own clearance and that of the net.
- **AR-REQ-10** An obstacle with `blocks` set to `tracks` or `vias` only keeps those away.
- **AR-REQ-5** An obstacle marked `zone` is a pour that is filled again later. It is no obstacle. Copper
  or a keep-out that must stay is not marked.
- **AR-REQ-6** A pad is an obstacle on each of its layers with a `pad_id`. `pad_contact` is the part of
  it where a track may end. An empty one means that the shape is not known: then a track can only end at
  the terminal itself, and only when that is on the grid.
- **AR-REQ-11** `layer_widths_nm` and `layer_gaps_nm` name layers of `layers`, with sizes as for the net and the pair.
  `fallback_layers` are for a net that finds no way on its `allowed_layers`. `layer_heights_nm` is empty or
  has one height for each layer.
- **AR-REQ-7** `reusable` drills join all layers and need no new via to change layer there.
  Optional `land_diameter_nm` gives the largest circular land across the stack for fence
  reuse. It must be at least the drill diameter and at most 4 m.
- **AR-REQ-13** Optional `track_spacing_nm` values are clearances, keyed by net name as
  in [AR-XT-1](CROSSTALK.md).
- **AR-REQ-14** Optional `ground_vias` follows [AR-ST-1](STITCHING.md).
- **AR-REQ-15** Optional `electrical` says what the signals are, see [EM-AWARE.md](EM-AWARE.md), which has its limits too.
  It is off without `options.mode` set to `on`.
- **AR-REQ-8** Shapes that do not fit a limit must be made larger by the caller, never smaller.
- **AR-REQ-11** `costs` names layers of the board only. What it leaves out has its [usual price](ROUTING.md#search).
- **AR-REQ-12** The items of `movement` need no `fingerprint`, and the scope no `version`. A `fingerprint` comes back as it was.
- **AR-REQ-9** A refusal has the field of the request that is wrong, under its name in JSON, and for a list the index of the
  entry. Its message names the obstacle, hole, pad, net, length group or item to move, and the value.

| What | Limit |
| --- | --- |
| Coordinates | ±2 m |
| `grid_nm` | 10 µm to 5 mm |
| `track_grid_nm` | divides `grid_nm` |
| Track width, via size and pair gap | above 0, up to 20 mm |
| Clearances and the distances of holes to holes and copper | 0 to 20 mm |
| Edge clearance | 0 to 2 m |
| Layers | 32 |
| Points of a polygon | 3 to 65,536, with an area |
| Groups of a net, terminals of a group | 1,024 and 4,096 |
| Supply pin and capacitor pairs of a net | 256 |
| Differential pairs | 256 |
| Length groups and `length_offset_nm` | 4,096 and 2 m |
| `refill_risks` | 64, with 64 nets each |
| Cost of a via, of a turn, and of a step on a layer | 1,000,000, 100,000 and 16,000 |
| `max_ripups` | 64 |
| Items that may move, and their travel | 512 and 5 mm |
| Ids | 128 bytes |
