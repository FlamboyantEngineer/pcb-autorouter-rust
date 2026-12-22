# Routing

## Order

- **AR-RT-1** Nets are routed in three passes: power, fast, other. Within a pass, nets with
  supply pin and capacitor pairs come first. Differential pairs go at the start of the fast pass.
- **AR-RT-2** Within a pass the order is `netclass_order`, then pads of packages with an edge to leave
  by, then pads inside a ball grid. When every net of the pass has two groups, the nets with the fewest
  ways out of their pads come next, then those that cross the most others.

## Ways out of a pad

- **AR-RT-3** From a long pad a track leaves along `breakout_axis` when that is clear. With
  `Fanout::Peripheral` it leaves outward from the package.
- **AR-RT-4** With `Fanout::BgaInterior` a short track goes to a via in one of the four gaps around the ball.
- **AR-RT-5** Any other clear way out costs more, so it is taken only when the ones above are blocked or lead
  to a longer route. `Reply::pad_breakouts` says which was taken.

## Search

- **AR-RT-6** A connection is the cheapest path between two groups. A straight step costs 1000, a diagonal one
  1414, a turn of 45 degrees 500 and a via 6000. A step in a `refill_risks` box costs its penalty more, at
  most 16,000 for all boxes together.
- **AR-RT-7** The search looks at a window around the two groups and widens it from 8 to 24 to 64 grid steps
  when it finds nothing.
- **AR-RT-8** A window has at most 180,000 grid points. A connection that is too long for it, or that has
  nothing in the last window, is planned on a coarse grid first and then refined piece by piece.
- **AR-RT-9** A new branch of a net can join at the pads and other terminals of the groups that are already
  connected.
- **AR-RT-10** A power net with more than two groups joins its nearest islands first, and goes on when one of
  them cannot be reached.

## All nets at once

- **AR-RT-17** With `negotiate`, all nets that are not power, not in a pair and have no capacitor pairs are laid
  together before the first of them is tried alone. A net may cross another at a price. Each round, nets that cross are
  laid again. The price of a crossing goes up by 35% per round, and places where nets crossed cost more from then on,
  so a net with another way takes it and leaves the place to one that has none.
- **AR-RT-18** It ends when no nets cross, after 40 rounds, or after 10 rounds without a better result. Then nets
  are left out, the one with the most crossings first, until none cross. What remains is checked with exact distances
  and laid. The nets left out are routed one by one like any other, and can take up what was laid.
- **AR-RT-19** `Metrics::negotiation` counts nets, rounds and crossings. A single net and a job with a GPU skip all this.

## Supply pins and capacitors

- **AR-RT-11** A pair is joined by a track on its own layer when the two pads are at most 12 mm apart. Then
  one via, off the pads, feeds both from the rail. A plane of the rail is tried before its other pads.
- **AR-RT-12** Other branches of the rail do not join that track or those pads.

## Making room

- **AR-RT-13** When a net has no path, the router takes up copper that this job laid and that was in the way,
  routes the net, and lays the other again. It tries one net or branch, then two together. If one of
  them cannot be connected again, everything goes back to what it was. `max_ripups` counts attempts.
- **AR-RT-14** Existing copper stays, unless `movement` lists it. Then straight tracks can shift between
  their fixed ends, and a through via with its tracks. Both stay in the region and within the travel, and keep
  all their connections. The tracks that a shifted one meets keep their direction and get longer or shorter. A joint of three tracks, a joint with other copper, and a net that is being
  routed do not move. A shift that would turn a track around, or make a corner at a moved via sharper than 45
  degrees and than it was, is not made. Copper goes back when the net that needed the room has no tracks in the end.

## Clean-up

- **AR-RT-15** With `optimize`, the router looks for the same connections with fewer vias, corners or tracks,
  or less length. A route is offered only when none of these gets worse. Only nets of the pass other
  that are complete, have no pairs and are not in `protected_nets` are changed, and only when every net of the
  job was routed and nothing moved.
- **AR-RT-16** The result is in `Reply::quality_routes`, beside the first version.

## Limits

| What | Limit | When it is reached |
| --- | --- | --- |
| Signal net | 90 s, 512 windows, 20 million grid points | the net stays open, `search_budget` |
| Power net | 60 s, 320 windows, 4 million grid points | the net stays open |
| Coarse plan of a connection | 4 s | the net stays open |
| Clean-up | `optimization_budget_ms`, 250 ms by default | the rest keeps its first version |
| Attempts to move copper | 16 per job | the net stays open |
| Items moved at once | 16 | another move is tried |
| Way of a differential pair to the side | 64 grid steps | the pair stays open |
