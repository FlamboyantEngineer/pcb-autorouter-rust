# Boards

The module `board` (feature `board`, on by default) makes a request from a board of
[`ecad-model`](https://github.com/FlamboyantEngineer/pcb-viewer-rust) and puts the reply back.

## Board

- **AR-BRD-1** The board needs exactly one outline that is not inside another. Its cut-outs are kept out.
  Arcs become lines that are at most 0.5 µm off, and clearances make up for it.
- **AR-BRD-2** Pads, tracks, vias, holes, copper drawings and copper texts are obstacles with their own shape
  on each layer. A text counts as a box. A drawing that erases copper is not used.
- **AR-BRD-3** New tracks go on all copper layers without a plane. A plane is a layer that the board lists as
  negative, or an inner layer with a pour of a net and no tracks. `routing_layers` replaces this choice.
- **AR-BRD-4** A pour is no obstacle: it is filled again after routing. A zone whose one fill is its outline,
  and a zone of a component, is a fixed area and stays in the way.
- **AR-BRD-5** A keep-out for tracks or for vias keeps both away. Other keep-outs do not count.

## Nets

- **AR-BRD-6** Copper of a net is connected when it touches on a layer, or through a plated hole. A net is in
  the job when its pads are in more than one connected part. New tracks can start at a pad, and at vias and
  track ends on the grid.
- **AR-BRD-7** A pour with a fill connects what the fill touches. A pour without a fill counts only on a plane,
  where it connects the plated holes and vias inside it. Smaller pours inside it are left out.
- **AR-BRD-8** Pads outside a pour of their net can reach it with a via. Up to 256 places for one are offered,
  near the pads and clear of everything.
- **AR-BRD-9** Every net has one kind, the first of these that fits. Ground: named `GND`, `AGND`, `DGND`, `PGND`, `VSS` or
  `0V`. Supply: any other net that `ecad-model` takes for a rail. Pair: half of a differential pair. Fast: a clock name (`CLK`, `SCK`,
  `SCLK`, `MCLK`) or a class with `fast`, `high speed` or `clock` in its name. Signal: the rest. Ground and
  supplies are in the power pass, clocks and fast classes in the fast pass. `passes` replaces the pass.
- **AR-BRD-10** With `capacitors_first`, a supply pin of a part `U…` is paired with a capacitor `C…` on the same side
  that has its other pad on ground, at most 4 mm away. No pair is made when a second one is nearly as
  close, or when two pins want the same one. The model has no pin types, so every pad of the part on
  a supply net counts as a supply pin.
- **AR-BRD-11** Differential pairs come from the board, or from the net names when it lists none. By default they
  stay open. With a gap they are routed as pairs, and length and skew rules of the board apply to them.
- **AR-BRD-12** The length, matched-length and skew rules of the board become [length groups](LENGTHS.md), with the length
  inside the parts. Nets of a matched rule that are routed already set the limits for the others; those that
  are open have to be in the same call. A net with a rule stays open when it joins more than two pads,
  has copper already, or has no track layer that both pads reach, and so does the rest of its group. So does a net whose
  rule limits the delay. `ignore_length_rules` turns this off, except for pairs. A rule that the reader could not match with nets is not seen.
- **AR-BRD-17** A net in `impedance` is one track of that width on that layer, in the fast pass. The layer has to be beside
  a ground plane as in AR-BRD-16. Otherwise the net stays open, with the other half of its pair. The library does not
  calculate the width.
- **AR-BRD-18** A net without a name, or with the name of another, stays open. `Plan::skipped` has all nets that stay
  open, with the reason.
- **AR-BRD-15** `nets` chooses what one call routes: by id, name, class, kind, part, or a combination of these. In names,
  classes and parts `*` stands for any text and `?` for one character, and upper and lower case differ. A name
  also fits by its part after the last `/`. The copper of all other nets stays as it is. The library has no
  sequence of its own: the caller makes one call after the other, each on the board that the last one left.
- **AR-BRD-16** With `fast_beside_ground`, the nets of the fast pass stay on the track layers beside one ground plane, when
  the board has such a plane. A ground plane is a plane layer where all pours have the same ground net. With several,
  the one counts beside which the most islands of the net can be reached.

- **AR-BRD-19** With `connection`, a call routes between two pads of one net and leaves the rest of the net as it is. `nets`
  does not count then. Pads that are connected already give an empty job.
- **AR-BRD-20** `movable` lets straight tracks and plain through vias of the nets it chooses [shift](ROUTING.md#no-room), in a
  region and up to a distance. Copper of the routed nets and of parts stays. When more than 512 fit, those nearest to
  the pads to connect are taken.
- **AR-BRD-21** `capacitors` names pairs of a supply pin and a capacitor. They come before those of AR-BRD-10. A pair whose pads
  are not both open on one net is ignored.
- **AR-BRD-22** Copper on the board keeps the clearance of its own net from new copper, when that is the larger one.
- **AR-BRD-23** `negotiate` is on: nets are [laid at once](ROUTING.md#all-nets-at-once) first. In a plain request it is off.

## Packages

- A footprint name with a word that ends in `bga` is a ball grid array, if its pads are on a regular grid from 0.15 to
  2.54 mm. Words that end in `qfn` or `dfn`, and `son`, are packages without leads. Their pads leave as in
  [AR-RT-3 and AR-RT-4](ROUTING.md#ways-out-of-a-pad).

## Result

- **AR-BRD-13** `Plan::apply` shifts what made room and adds the tracks and vias, with the simpler version of a net where the clean-up found
  one. A second plan for the same board then has only the nets that the reply calls unresolved.
- **AR-BRD-14** New vias are covered by solder mask.

## Boards that change meanwhile

With the feature `edit`. How changes are merged is specified by `ecad-edit` in pcb-viewer-rust.

- **AR-BRD-25** `BoardOptions` made from the rules of an `ecad_edit::Snapshot` has their sizes and distances, and else
  the defaults. `Autoroute::route` gives the new copper as changes.
- **AR-BRD-24** `Autoroute` moves nothing on the board, whatever `movable` says.
- **AR-BRD-27** `Autoroute` keeps pours whole as in [CHECKED.md](CHECKED.md). `open` has the reason for each net that is
  not complete, `mended` the nets that joined a cut pour again, and `cancel` stops it.
- **AR-BRD-26** `Autoroute::again` routes only the nets named by the conflicts, on the board as it is by then with
  everything that fits. When the router fails it gives no changes, and `errors` has the reason.
- **AR-BRD-28** `Autoroute::bonded` has the pairs and the nets of matched lengths, for `ecad_edit::Options::bonded`, so that all nets
  of one are laid or none.
- **AR-BRD-29** `again` finds the pads and nets that the options name by index by their part, number and name, since the lists of
  the board can have another order by then. When a pad of `connection` is gone, that is an error.
