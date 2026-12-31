# Routing

## Order

- **AR-RT-1** Nets are routed in three passes: power, fast, other. Within a pass, nets with
  supply pin and capacitor pairs come first. Differential pairs go at the start of the fast pass, whatever
  their pass. With `negotiate`, the
  nets of AR-RT-17 that are supplies come after those with capacitors and the pairs, then the other fast nets, then the rest.
- **AR-RT-2** Within a pass the order is `netclass_order`, then pads of packages with an edge to leave
  by, then pads inside a ball grid. When every net of the pass has two groups, the nets with the fewest
  ways out of their pads come next, then those that cross the most others. With [`electrical`](EM-AWARE.md) the nets that
  matter more come right after `netclass_order`.

## Ways out of a pad

- **AR-RT-3** From a long pad a track leaves along `breakout_axis` when that is clear. With
  `Fanout::Peripheral` it leaves outward from the package.
- **AR-RT-4** With `Fanout::BgaInterior` a short track goes to a via in one of the four gaps around the ball.
- **AR-RT-5** Any other clear way out costs more, so it is taken only when the ones above are blocked or lead
  to a longer route. `Reply::pad_breakouts` says which was taken.
- **AR-RT-22** When a pad gives no way to the grid and `track_grid_nm` is finer, a track goes straight on from the middle of
  the pad for up to 3 mm, to where it can turn to the grid. So pads in a narrow row need not be on the grid.

## Search

- **AR-RT-6** A connection is the cheapest path between two groups. A straight step costs 1000, a diagonal one
  1414, a turn of 45 degrees 500 and a via 6000. `costs` can give a turn and a via other prices, and make each step on a layer
  dearer. Where a via is dearer, the search looks further to the side for a way without one: up to 400 grid steps when all nets are
  laid at once, and at the widest window first for a net on its own. The clean-up does not move a track to a dearer layer. A GPU only has the prices above. A step in a `refill_risks` box costs its penalty more, at
  most 16,000 for all boxes together. With [`electrical`](EM-AWARE.md) a step beside a net that it would disturb costs more too.
- **AR-RT-7** The search looks at a window around the two groups and widens it from 8 to 24 to 64 grid steps
  when it finds nothing. A net that is laid again for its [coupling](EM-AWARE.md#routing) gets more room from the start.
- **AR-RT-8** A window has at most 180,000 grid points, or 720,000 for a net that is laid again for its coupling. A connection that is too long for it, or that has
  nothing in the last window, is planned on a coarse grid first and then refined piece by piece. One whose
  last window was the whole board is not: there is nothing left to find.
- **AR-RT-9** A new branch of a net can join at the pads and other terminals of the groups that are already
  connected.
- **AR-RT-10** A power net with more than two groups joins its nearest islands first, and goes on when one of
  them cannot be reached.

## All nets at once

- **AR-RT-17** With `negotiate`, all nets that are not in a pair and have no capacitor pairs are laid together, supplies too,
  before the first of them is tried alone. A net may cross another at a price. Each round, nets that cross are
  laid again. The price of a crossing goes up by 35% per round, and places where nets crossed cost more from then on,
  so a net with another way takes it and leaves the place to one that has none. Of a net with eight links or more only
  the links that cross are laid again. A crossing includes touching copper at zero clearance and all violations of
  copper or hole spacing, even beyond 2 mm. Only places occupied by other nets add to crossing history. Placing a via,
  avoiding a branch of the same net or visiting a previous crossing alone does not add to it.
- **AR-RT-18** It ends when no nets cross, after 40 rounds, or after 10 rounds without a better result. Then links between
  two groups are left out, the one with the most crossings first, until none cross. The other links of the net stay. What
  remains is checked with exact distances and laid. The links left out are routed one by one, and can take up what was laid.
- **AR-RT-19** `Metrics::negotiation` counts nets, rounds and crossings. A single net and a job with a GPU skip all this. Only the
  parts of the board that a window of these nets can reach are looked at, so a few nets on a large board take little time.
- **AR-RT-23** When links are open at the end, all these nets are laid once more in the same way, on from the copper they have
  and with crossings dear from the start, until 20 rounds bring nothing better. That stays only when fewer links are
  open afterwards, so another net than before can be open. A single net has this too. A complete net in `protected_nets`,
  pairs and nets with capacitors do not move. `max_ripups` 0 turns it off. `Metrics::rescue` has the counts.

## A second round

- **AR-RT-20** Every net that `negotiate` did not lay is tried once with little effort. Then the nets that are open get a
  second round: coarse plans for short nets and for power nets, with a way from a pad to the coarse grid on the fine
  one, and as many pieces as a plan has. So a hard net does not take the room of one that is easy, and a net
  that the first round completes stays complete, until the last look of AR-RT-23. What a net got in the first round is only replaced by more.
- **AR-RT-21** A path with two holes that are too close to each other is searched again with the places around
  one of them closed.

## Supply pins and capacitors

- **AR-RT-11** A pair is joined by a track on its own layer when the two pads are at most 12 mm apart. Then
  one via, off the pads, feeds both from the rail. A plane of the rail is tried before its other pads. When the
  rail is too far for one short way, the second round takes the joined pads to it like any other branch.
- **AR-RT-12** Other branches of the rail do not join that track or those pads.

## Making room

- **AR-RT-13** When a net has no path, the router takes up copper that this job laid and that was in the way, of any pass,
  routes the net, and lays the other again. It tries one net or branch, then two together. If one of
  them cannot be connected again, everything goes back to what it was. `max_ripups` counts attempts. A power
  net with more than two groups does so in the second round. A net with supply pin and capacitor pairs never does.
- **AR-RT-14** Existing copper stays, unless `movement` lists it. Then straight tracks can shift between
  their fixed ends, and a through via with its tracks. Both stay in the region and within the travel, and keep
  all their connections. The tracks that a shifted one meets keep their direction and get longer or shorter. A joint of three tracks, a joint with other copper, and a net that is being
  routed do not move. A shift that would turn a track around, or make a corner at a moved via sharper than 45
  degrees and than it was, is not made. The copper of each net
  goes back when nothing needs the room in the end.

## Clean-up

- **AR-RT-15** With `optimize`, the router looks for the same connections with fewer vias, corners or tracks,
  or less length. A route is offered only when none of these gets worse. Only nets of the pass other
  that are complete, have no pairs and are not in `protected_nets` are changed, and only when every net of the
  job was routed and nothing moved. Nets with [length rules](LENGTHS.md) keep their routes.
- **AR-RT-24** For track shortcuts, the router tries to remove the most bends first, counting the turns
  where the shortcut joins the rest of the route. Ties favour more length saved, then more tracks removed.
  It tries a whole run of one width on one layer and spans of up to eight tracks within it. Vias, branches
  and tracks touching existing connections bound the run. Besides straight lines and single corners,
  it tries sliding the middle leg of a two-bend path across the track grid and reducing the height of a
  detour. Only shortcuts that keep the connections, angles and clearances of the route are offered.
- **AR-RT-16** The result is in `Reply::quality_routes`, beside the first version.

## Limits

The router counts work, not seconds, so that a slow or busy machine gives the same result. The counts are for each try of a
net. All its tries together may use 60 million grid points before the second round gives it no more. A cancelled job stops
before its next window, in the second round too, and a pair before the next place it tries.

| What | Limit | When it is reached |
| --- | --- | --- |
| Signal net | 512 windows, 20 million grid points | the net stays open, `search_budget` |
| Power net | 320 windows, 4 million grid points; in the second round 2 windows and 20,000 points more for each group | the net stays open, `search_budget` |
| Coarse plans of a connection | 4 million grid points; 48 windows in the first round, 16 more than the plan has pieces in the second | the net stays open |
| Coarse plans of a signal net in the first round | 4 | the second round goes on |
| Coarse plans without a result in the second round | 16 for a net, 4 for one of its groups | the net stays open |
| Searches for the pairs of a net | 8 for each pair and each way to the rail, and 96 more for all; 30,000 grid points each | the second round goes on |
| Laying all nets at once, each time | 600 million search states, windows of 6 million grid points | the best result so far counts |
| Grids of the board for that, one for each combination of track and via sizes | 80 million grid points in all | nets of the other sizes only get the space right around them, up to 40 million grid points for the windows of all nets; those without room are routed one by one |
| Clean-up | 64 candidate checks and 8 changes per net, 20,000 checks for the job, `optimization_budget_ms` when set | the rest keeps its first version |
| [Coupling between tracks](EM-AWARE.md#routing) | 64 neighbours per window, 1,024 tables, up to 256 nets laid again, 5,000,000 comparisons per look | the rest has no price, or the report is `truncated` |
| Attempts to move copper | 16 per job | the net stays open |
| Items moved at once | 16 | another move is tried |
| Straight part of a differential pair to the side | 64 grid steps | it is looked for with turns |
| Places of a differential pair with turns | 250,000 for a link, less for a short one | the pair stays open |
