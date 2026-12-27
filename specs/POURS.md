# Pours

The module `board` makes ground planes and other pours, and fills them. [BOARD.md](BOARD.md#nets) says how nets use
them.

## Making them

- **AR-PR-1** `add_pours` adds pours without a fill. A pour covers its area, or the whole board, up to the edge clearance.
  It stays out of the pours that its layer has with the same or a higher priority, but not out of the holes that are
  drawn in them. When that
  cuts it in pieces, each piece is a zone.
- **AR-PR-2** Several nets can share a pour. Each gets the points that are nearer to the centre of its pads than to the
  centres of the others, with half the largest clearance on each side of the border. When two centres are the
  same, the second net takes the pad nearest to it as its centre.
- **AR-PR-3** `suggest_pours` takes the kinds of the nets as in AR-BRD-9. It proposes, with four or more copper layers, the ground on the second layer from the top and the
  supplies on the second from the bottom. With fewer layers it proposes the ground on both outer layers. It
  leaves out layers that have a pour, inner layers with tracks, and nets with fewer than two pads.
- **AR-PR-4** When one pour of a call cannot be made, the board stays as it was.

## Filling them

- **AR-PR-11** Pours are made and filled on all boards of a panel, each up to its own edge, and nowhere between them. A
  board without an outline has no edge to keep from: a pour fills its own area, and one for the whole board is the box of the copper.
- **AR-PR-5** `fill_pours` fills all pours of the board anew, those with the highest priority first and those with the same
  in the order of the board. Fixed areas and zones of parts stay (AR-BRD-4).
- **AR-PR-6** A fill keeps the larger clearance of the two nets to all other copper and to all holes, and the edge
  clearance to the board edge. Holes keep at least `hole_to_copper` (AR-BRD-39). It keeps out of keep-outs for pours. It is at most 4 µm further away than that.
- **AR-PR-7** A pad of the net gets a gap and up to four bridges along its sides. A bridge is made where it
  reaches the pour. Vias and tracks are covered, and so is a pad when the outline of the pour is not
  larger than three times the pad, which is how a teardrop looks.
- **AR-PR-8** Copper narrower than `min_width` is left out. Bridges are not affected.
- **AR-PR-9** A part of a fill that nothing of its net touches is left out, unless `keep_islands` is set. One that is joined
  to its net through another pour of the net on that layer stays. When nothing of
  the net touches any part, all of them stay: this is a plane before its vias are there.
- **AR-PR-10** The board model has no clearance, bridges or other settings of a single zone. `zone_pours` can give them by the
  number of the zone; pours without an entry get those of `pours`. A design tool may fill its zones again with
  settings that it has beyond these when it opens the board.
- **AR-PR-12** An entry of `zone_pours` replaces only the values that it has. Its clearance counts where it is larger than those of the
  nets, also between two pours. After a change of the board, `Autoroute` finds the pours by layer, net and place.
