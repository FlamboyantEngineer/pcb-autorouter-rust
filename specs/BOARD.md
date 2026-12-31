# Boards

The module `board` (feature `board`, on by default) makes a request from a board of
[`ecad-model`](https://github.com/FlamboyantEngineer/pcb-viewer-rust) and puts the reply back.

## Board

- **AR-BRD-1** A job is for one outline. Its cut-outs are kept out, also one that crosses the edge.
  Arcs become lines that are at most 0.5 µm off, and clearances make up for it.
- **AR-BRD-49** With several outlines, such as those of a panel or of a board in a cut-out of its frame, `outline` says which one
  to route in. Without it that is an error, as is a board without an outline. Pads and copper on the other boards are in the way but do not
  count as open. After a change of the board, `Autoroute` takes the outline that is nearest to the place of the first one.
- **AR-BRD-2** Pads, tracks, vias, holes, copper drawings and copper texts are obstacles with their own shape
  on each layer. A text counts as a box, where it is drawn: one with a frame at its place in the frame. A drawing that erases copper is not used. A pad's hole that is not all
  inside its land is in the way by itself, on every layer: with the net of the pad when it is plated, else for all nets.
- **AR-BRD-3** New tracks go on all copper layers without a plane. A plane is a layer that the board lists as
  negative, or an inner layer with a pour of a net and no tracks. `routing_layers` replaces this choice.
- **AR-BRD-4** A pour is no obstacle: it is filled again after routing. A zone whose one fill is its outline with the
  same holes, and a zone of a component, is a fixed area and stays in the way.
- **AR-BRD-5** A keep-out for tracks keeps tracks away, and one for vias keeps vias away. A via can stand in one that is only
  for tracks, and a track can cross one that is only for vias. Other keep-outs do not count.
- **AR-BRD-39** New copper keeps `hole_to_copper`, 0.25 mm by default, to the wall of every hole of another net or of none. A
  plated hole counts with the width of its ring, so it only matters where the ring is narrow. The rules of an
  `ecad_edit::Snapshot` do not have this distance.
- **AR-BRD-40** A pad of several shapes is an obstacle for each of them, and a track can end on each.
- **AR-BRD-41** Track corners are on a grid ten times finer than `grid`, when that divides it, or on `track_grid`. Only the ways out of pads use
  the points between ([AR-RT-22](ROUTING.md#ways-out-of-a-pad)).
- **AR-BRD-30** The direction in which an outline or a hole is drawn has no meaning.
- **AR-BRD-31** One odd item does not refuse the board. A hole of size 0 is no hole. Copper more than 2 m from the
  origin is cut off there. A net number that the board does not have counts as no net. A capacitor pair that is
  named twice counts once, and a pad without copper cannot be in `vias_in_pads`. The outline, the grid and the
  distances in the options have to be inside the [limits](REQUEST.md) of a request.

## Nets

- **AR-BRD-48** An arc of a track or a drawing is one obstacle on its layer: a ring that is nowhere inside the true copper
  and not more than 1.5 µm outside it, for tracks up to 0.25 mm. An arc whose radius is not larger than half its width, or whose
  ends meet, is a row of lines.
- **AR-BRD-6** Copper of a net is connected when it touches on a layer, or through a plated hole. A net is in
  the job when its pads are in more than one connected part. New tracks can start at a pad, and at vias and
  track ends on the grid.
- **AR-BRD-7** A pour with a fill connects what the fill touches. A pour without a fill counts only on a plane,
  where it connects the plated holes and vias inside it. Where a pour of another net wins, it connects nothing: that is
  the one with the higher priority, and with the same priority the smaller one.
- **AR-BRD-8** Pads outside a pour of their net can reach it with a via. Up to 256 places for one are offered,
  near the pads and clear of everything. After 500,000 places of one net that do not fit the search ends with what it
  has.
- **AR-BRD-9** Every net has one kind, the first of these that fits. Ground: what
  `ecad_model::nets::is_ground` takes for one, such as `GND`, `AGND`, `GND1`, `GND_ISO`, `VSSA`, `EARTH` or `0V`. Supply: any other net that `ecad-model` takes for a rail. Pair: half of a differential pair. Fast: a name with the word `CLK`, `SCK`,
  `SCLK` or `MCLK`, also with a number behind it, or a class with `fast`, `high speed` or `clock` in its name. Signal: the rest. Ground and
  supplies are in the power pass, clocks and fast classes in the fast pass. `kinds` replaces the kind of a net wherever
  this module looks at it, and `passes` the pass.
- **AR-BRD-10** With `capacitors_first`, a supply pin of a part is paired with a capacitor `C…` on the same side
  that has its other pad on ground, at most 4 mm away. No pair is made when a second one is nearly as
  close, or when two pins want the same one. The model has no pin types, so every pad on
  a supply net counts as a supply pin when its part is a `U…` or `IC…`, or has four pads or more and none of the letters of
  connectors, passive parts, transistors and the like. A `$` can be between the letters and the number.
- **AR-BRD-11** Differential pairs come from the board, or from the net names when it lists none. By default they
  stay open. With a gap they are routed as pairs: with that of `Pairs::Coupled` when it has one, else with that of the
  first class of the pair in `class_gaps`, else with the width and the gap of `NetRule::pair` in the rules of its nets. A pair
  without a gap, or whose two nets have different sizes, stays open with that reason. The length and skew rules of the board
  apply to those that are routed as pairs.
- **AR-BRD-12** The length, matched-length and skew rules of the board become [length groups](LENGTHS.md), with the length
  inside the parts. Routed members of a matched rule set the limits for the others, including nets with
  power names. If those lengths already differ by more than the rule allows or leave no length in the
  request range of 0 to 4 m, the remaining members stay open. All open members have to be in the same
  call. A net with a rule stays open when it joins more than two pads
  or has copper already, and so does the rest of its group. It is laid on one layer that both pads reach, and
  changes layer only when that has no way. A group can have several pairs and single nets. A match between
  halves of different pairs still applies when one of them is already routed. When the
  group misses its limits, they stay open too. A rule with `within_pairs` compares the two nets of each pair and nothing else.
  A net stays open if its rule limits the delay, contradicts itself, has a negative minimum, target, maximum or tolerance,
  or asks for matching without a tolerance or maximum. These checks also apply to coupled pairs, including skew in units of time.
  Of several rules of one kind only one applies to a
  net: the one with the lowest priority number, and among those without a number the last one.
  `ignore_length_rules` turns this off, except for pairs. A rule that the reader could not match with nets is not seen.
  Lengths stay up to 0.1 mm, or a quarter of the range, inside the limits, up to the request maximum of 4 m, since design tools measure the way inside a pad in
  other ways.
- **AR-BRD-17** A net in `impedance` has the given width on each of the given layers and uses no other, in the fast pass. A
  pair has the given gap there too. A net of two pads is one track without a branch. Each layer has to be beside
  a ground plane as in AR-BRD-16. Otherwise the net stays open, with the other half of its pair. The library does not
  calculate the width: `ecad_model::impedance` does.
- **AR-BRD-18** A net without a name, or with the name of another, stays open. `Plan::skipped` has all nets that stay
  open, with the reason.
- **AR-BRD-15** `nets` chooses what one call routes: by id, name, class, kind, part, or a combination of these. In names,
  classes and parts `*` stands for any text and `?` for one character, and upper and lower case differ. A name
  also fits by its part after the last `/`. The copper of all other nets stays as it is. The library has no
  sequence of its own: the caller makes one call after the other, each on the board that the last one left.
- **AR-BRD-36** `NetSelect::unmatched` names each name, class and part of a choice that no net has, also in what the choice
  leaves out.
- **AR-BRD-42** The names in `net_rules`, `class_rules`, `class_order` and `impedance` fit as in AR-BRD-15. For sizes and
  impedances the whole name of a net counts first, then its part after the last `/`, then the pattern with the most
  letters. A net in several classes has the sizes of the first that has some. `BoardOptions::unmatched` names what no
  net has in any of these options, and `Plan::unmatched` and `Routed::unmatched` repeat it.
- **AR-BRD-43** A net whose sizes no copper can have stays open with that as the reason, and the others are routed: a width or
  a via of 0 or more than 20 mm, a clearance below 0 or above 20 mm, or a hole that is not smaller than its via. With
  one copper layer the sizes of vias do not count. Copper of a net with such a clearance keeps the nearest that is possible.
- **AR-BRD-44** The reason of an open net is data, `OpenReason`, with the pad, net, rule or layer that it is about, and can be
  written as JSON and read. Its text is a sentence made from that. When the router found no way, it has what was in
  the way, with the place and with ids as in `Plan`, also of holes, and the groups of the request that are joined. When a pair or length group failed, it has the reason of that. A refusal
  of the board itself is a `BoardError`.
- **AR-BRD-45** The gap of a pair need not fit any grid. `track_grid` sets the grid for track corners of the other nets.
- **AR-BRD-37** A `NetSelect` and a `NetKind` can be read from JSON and written, with the names of the kinds in lower case.
- **AR-BRD-38** `BoardOptions::set_width` gives all nets one track width, also those with sizes of their class or their own.
- **AR-BRD-16** With `fast_beside_ground`, the nets of the fast pass stay on the track layers beside one ground plane, when
  the board has such a plane. A ground plane is a plane layer where all pours have the same ground net. With several,
  the one counts beside which the most islands of the net can be reached.

- **AR-BRD-19** With `connection`, a call routes between two distinct pads of one board net and leaves the rest of the net as it is. `nets`
  does not count then. `BoardOptions::connect` finds the two pads by names such as `U1.3`: of several with one name the
  nearest two on one net. `connect_pads` takes candidate pad indices for each end, ignoring missing pads and nets.
  Both leave the options unchanged when no pair qualifies. Pads that are connected already give an empty job.
  Compare squared distances exactly, keeping the first pair on a tie. The separate
  [pin measurement](DISTANCES.md) can also compare pads on different nets.
- **AR-BRD-55** `track_spacing_nm` sets [extra spacing](CROSSTALK.md) by exact net name.
  `ground_vias` selects [return vias and fences](STITCHING.md), including along existing
  tracks. Each named ground or fence net must identify one board net.
- **AR-BRD-56** `electrical` makes tracks [keep away](EM-AWARE.md) from those they disturb, by exact net name. A plan fills in
  what the block leaves out: thickness of copper, heights and permittivity from the stack-up of the board, the fills of
  its supplies and grounds as planes (including fixed fills), and the names of the supplies. A dielectric of several sheets counts as one with their height together. A pour without a fill and a negative layer have unknown
  copper. A board without a stack-up gets an ordinary one, marked `assumed`. `Routed::electrical` and
  `Autoroute::electrical` report on the board with its new copper and its fills after the last refill, and the work of the first job. `electrical_report` says the same of a
  board as it is, also with the mode off. Both board reports exempt the two members of a declared or
  inferred pair from one another, including after routing, unless `Pairs::Single` was chosen.
- **AR-BRD-20** `movable` lets straight tracks and plain through vias of the nets it chooses [shift](ROUTING.md#making-room), in a
  region and up to a distance. Copper of the routed nets and of parts stays. When more than 512 fit, those nearest to
  the pads to connect are taken.
- **AR-BRD-21** `capacitors` names pairs of a supply pin and a capacitor. They come before those of AR-BRD-10. A pair whose pads
  are not both open on one net is ignored.
- **AR-BRD-22** Copper on the board keeps the clearance of its own net from new copper, when that is the larger one.
- **AR-BRD-50** `costs` go to the [request](ROUTING.md#search), with layers by their `Layer::key`.
- **AR-BRD-23** `negotiate` is on: nets are [laid at once](ROUTING.md#all-nets-at-once) first. In a plain request it is off.
- **AR-BRD-32** A net stays open when one of its pads should have copper but has a size of 0 or is more than 2 m from the
  origin. So does `connection` when one of its pads has no copper.
- **AR-BRD-33** A net whose pads are all connected is in the job when it has a plane that they do not reach, filled or not:
  it gets a via. When there is no place for one, it stays open.

## Packages

- **AR-BRD-46** A footprint name with a word that ends in `bga` is a ball grid array, if its pads are on a regular grid from 0.15 to
  2.54 mm. Words that end in `qfn` or `dfn`, and `son`, are packages without leads. With another name a part is a grid
  array when its pads have one size and fill at least half of such a grid, with some that others surround. `packages`
  says it for a part where that is wrong. Their pads leave as in
  [AR-RT-3 and AR-RT-4](ROUTING.md#ways-out-of-a-pad).

## As JSON

- **AR-BRD-47** `BoardOptions` is read from an object with only the fields that differ from the default, so `{}` is the
  default. A field with an unknown name is an error. Nets, pads and parts are their numbers in the lists of the board, and
  a choice of nets is written as in AR-BRD-37. `Plan` and `Routed` are written and read too.

## Result

- **AR-BRD-13** `Plan::apply` shifts what made room and adds the tracks and vias, with the simpler version of a net where the clean-up found
  one. A second plan for the same board then has only the nets that the reply calls unresolved.
- **AR-BRD-14** New vias have the solder mask and the closed holes that `via_mask` and `via_protection` say. By default the mask
  covers them and the holes stay open.
- **AR-BRD-34** `Plan::bonds` names the nets that are routed together or not at all.

## Tracks already on the board

With the feature `edit`, `board::optimize_tracks` proposes changes to an `ecad_edit::Snapshot`.

- **AR-BRD-52** `BoardOptions::nets` chooses the signals to simplify. Only complete ordinary signals are eligible.
  Differential pairs, the ground named in `ground_vias`, nets with length rules and tracks without
  an editable ID keep their copper.
  An enabled length rule with an ambiguous or unresolved scope, including an out-of-range net ID, prevents
  optimization. On a panel, even redundant track ends inside pads must stay on the other boards.
- **AR-BRD-53** A shortcut must preserve the connections and clearances of the route. It may replace straight
  track segments by ID. Vias keep their position, size, layers and ID. A simpler route has fewer bends,
  fewer tracks or less length without increasing any of the three. The pass can preserve original
  coordinates at 1 nm resolution unless the caller specifies `track_grid`.
- **AR-BRD-54** The snapshot stays unchanged. `TrackOptimization::changes` holds the edits for the caller to
  preview or apply. For each improved net, `improved` has its `QualityMetrics` before and after. For each
  other selected net, `skipped` gives the reason. Cancellation returns `Error::Cancelled` without partial edits.

## Boards that change meanwhile

With the feature `edit`. How changes are merged is specified by `ecad-edit` in pcb-viewer-rust.

- **AR-BRD-25** `BoardOptions` made from `ecad_model::rules::Rules`, such as those of an `ecad_edit::Snapshot`, has their
  sizes and distances, and else the defaults. That needs no feature. `Autoroute::route` gives the new copper as changes.
  `routed` is the board with that copper.
- **AR-BRD-24** `Autoroute` moves nothing on the board, whatever `movable` says.
- **AR-BRD-27** `Autoroute` keeps pours whole as in [CHECKED.md](CHECKED.md). `open` has the reason for each net that is
  not complete, `mended` the nets that joined a cut pour again, and `cancel` stops it.
- **AR-BRD-26** `Autoroute::again` routes only the nets named by the conflicts, on the board as it is by then with
  everything that fits. Of a net that was not chosen, such as the one of a pour that was cut, it only joins pads again
  that the copper of the chosen nets parted. When the router fails it gives no changes for the nets, and `errors` has the reason.
  A new call of `route` clears the errors of previous runs.
- **AR-BRD-28** `Autoroute::bonded` has the pairs and the nets of matched lengths, for `ecad_edit::Options::bonded`, so that all nets
  of one are laid or none.
- **AR-BRD-51** `Autoroute::progress` gets what `route_board` reports, and `cancel` can finish the work. `time_limit_ms` counts
  for each call of `route` and of `again`.
- **AR-BRD-29** `again` finds the pads, nets, parts, pours and the outline that the options name by index by their name or place, since the lists of
  the board can have another order by then. A part that had a source ID is found by that ID, including for its pads.
  Without an ID the designator and place decide. A pad or pour with a nonempty source ID must keep it,
  even if another pad takes its number and place or another pour has the same centre. A missing pour's
  settings are dropped. Lands sharing a pad number are distinguished by their
  position within the footprint, including after a move, rotation or flip. When a pad of `connection`
  is gone or no longer belongs to the chosen net, that is an error. A surviving land cannot
  replace a missing one with the same number. A retry drops a via permission or explicit capacitor pair
  that referred to the missing land. A pad whose number was unique on its part may move within it.
- **AR-BRD-35** `Autoroute::settle` takes what became of the changes. A chosen net is in `open` too when its new copper is
  in a conflict that is left, or when all changes were taken back, with that as the reason. A net that somebody else completed
  meanwhile is not. After `ecad_edit::preview` it says the same of what a run would do.
