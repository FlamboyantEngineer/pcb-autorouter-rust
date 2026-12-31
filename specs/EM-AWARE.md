# Coupling between tracks

A job can know what the signals are: which nets switch fast, which ones are sensitive, and to what. With
`Request::electrical` tracks then keep away from those that they would disturb, or that would disturb them, where that
costs little, and the reply says what coupling is left. It is off unless you ask for it.

Everything here is an estimate from closed formulas, to compare routes by. It is no field solution, no measurement and
no proof that a board keeps a limit for emission or immunity.

## Input

- **AR-EM-1** `Electrical::nets` has a `NetElectrical` of `ecad_model::electrical` for each net name, resolved by the
  caller. Fields, units, ranges and precedence are those of that model; this library adds no field and resolves nothing.
  Nets of copper that is on the board already count too. The router reads: voltage and current swing, edge time and its
  basis, source and load impedance, input capacitance, allowable noise, both spectra, aggressiveness, susceptibility and routing priority. Repetition
  frequency only says that a net is a source. Target impedances are not read: widths come from
  [`impedance`](BOARD.md).
- **AR-EM-2** Bands can lie over each other, be single tones and have any order. The spectral weight of a pair is the
  greatest product of the two levels where a band of the source meets one of the victim. It is a maximum and no sum, so
  bands that lie over each other count once. It is kept from 0.1 to 4, and is 1 when one of the spectra is not known. No harmonics are made
  up, and nothing is sampled. Of more than 64 bands those nearest to each other are joined, with the higher level. The edge
  time never comes from a frequency.
- **AR-EM-3** A pair of nets has two directions, each with its own estimate: what the source does and what the victim
  stands. A direction counts when something is known of its source as a source or of its victim as a victim. The values
  are taken once, before the first search.
- **AR-EM-4** Without the block, with `mode` off, or with nothing to go by, the reply is the one of a job without it, byte
  for byte apart from the report. `ElectricalReport::fallback` says why: `no_data`, `no_known_net` or `no_weight`. A missing
  value is no error. An impossible one refuses the request with the part `electrical` and names the net and the field. No
  estimate makes a connection illegal or leaves it open.

`ElectricalOptions` has the choices. What it leaves out comes from the preset.

| | `light` | `balanced` | `thorough` | Range |
| --- | --- | --- | --- | --- |
| `strength`, price in steps where 10 mm use up the noise budget | 1 | 2 | 4 | 0 to 10 |
| `reach_nm`, space between tracks up to which they count | 1 mm | 1.5 mm | 2.5 mm | 1 nm to 5 mm |
| `reroutes`, nets laid again at the end | 8 | 24 | 64 | 0 to 256 |
| Of them without success in a row | 8 | 12 | 16 | |
| `worst`, pairs in the report | 16 | 16 | 64 | 0 to 256 |
| `unknown_weight`, for pairs with a nominal value | 0.5 | 0.5 | 0.5 | 0 to 1 |

`ElectricalStack` is the board across: the thickness of each layer of copper (1 nm to 1 mm), each dielectric (up to
20 mm, permittivity 1 to 50) and the fills of supplies and grounds (at most 4,096). At most 65,536 nets can have values, with
256 bands each. [Boards](BOARD.md) fill it in. Without it copper of 35 µm and 1.5 mm of dielectric in all are assumed, and nothing is given in volts.

## Geometry

- **AR-EM-5** `em::CrossSection::coupling` gives the capacitance and inductance of two tracks for each metre, own and
  mutual, in F/m and H/m: on one layer over a plane or between two, one over the other, shifted, and with different widths. It says how
  far the figures hold:

  | `Validity` | When |
  | --- | --- |
  | `valid` | width over clearance to the plane 0.05 to 20, copper up to 0.65 of that clearance and of the space between the layers, permittivity up to 12, gap at least the thickness of the copper |
  | `approximate` | outside of that |
  | `unsupported` | no plane beside the tracks where the formulas need one. A plane at the other side of the board stands in |

- **AR-EM-6** Two tracks run beside each other over the length that their projections on the common direction share. A
  slant changes the space along the way and is taken in pieces. Tracks with an angle of 5 degrees or more do not count
  as a run. The runs of two nets add up over bends and layers. Where two tracks of one net lie over each other, the length counts once.
  Direction of drawing has no meaning. Places where one net crosses the other are counted in `crossings` and are not part of
  the estimate.
- **AR-EM-7** A plane between two layers shields a piece of a run when its real copper covers both tracks there, with a
  margin. Pieces are at most 2 mm long, or 1/256 of the run. Splits, voids and edges therefore do not shield. A
  plane whose copper is not known, such as a pour without a fill, shields nothing and is marked `unknown`. A layer is a
  reference when its fills cover half of the board or more. When more than a tenth of a run has no copper of its reference above or below, the
  figures are `unsupported`. Tracks more than two layers apart are not compared.

## Voltage and risk

- **AR-EM-8** `em::noise::induced` has the voltage of one step, with *t* the time along the run and *T* the whole ramp.
  An edge time from 10 to 90 % is divided by 0.8, one from 20 to 80 % by 0.6, and one without a basis is taken as the whole ramp, which makes the estimate too high.

  | `Regime` | When | Formula |
  | --- | --- | --- |
  | `short` | *t* ≤ *T*/4 | `i = Cm dV/dt` through the ends of the victim in parallel with its capacitance, `v = M dI/dt` divided over them in series |
  | `matched` | longer, both ends of the victim 0.7 to 1.4 times its impedance | near `ΔV/4 (kC + kL) min(1, 2t/T)`, far `ΔV/2 (kC − kL) t/T` |
  | `long` | longer, other ends or unknown ones | the first one over the length of a ramp, only to compare |

  `kC` and `kL` are mutual over own capacitance and inductance, both positive. The far end is negative where the
  inductive part is greater, and 0 between two planes with one material. It is cut off at ΔV/2. Past ΔV/4, or with `kC + kL` over 0.5, the estimate is marked
  as past weak coupling. Without a current swing the current is what the impedance of the track takes. Volts come from the time domain alone; spectra only weigh.
- **AR-EM-9** The risk is the greater of the two voltages over the allowable noise. `quantitative` is true, and
  the volts are in the report, only when swing, edge time, an end of the victim and the noise are given, the heights are those of the
  board, a plane is there, and the regime is not `long` or past weak coupling. Otherwise the same formula runs with an ordinary 3.3 V step, 5 ns, 50 Ω and
  0.4 V for what is missing: a number without a unit, good to compare, with the names of the stand-ins in `assumed`. A pair of which nothing is known
  has no estimate and is counted in `unknown_pairs`. A supply that nobody described is no unknown neighbour.

  For the choice of routes each risk has a weight: aggressiveness × susceptibility × spectral weight, times
  `unknown_weight` when a value is a stand-in, at most 100.

## Routing

- **AR-EM-10** Coupling is worked out ahead for two layers and two widths, at 24 distances that are closer together where the tracks are
  close, and read between them. A job has at most 1,024 such tables and 8 different widths; others take the nearest width. A table is made when it is
  first needed and kept for the job. Nothing is stored for each pair of nets.
- **AR-EM-11** A step beside another net costs more: `strength` times the weighted risk that 10 mm at that distance would have, in steps, at
  most 4 for one net and 8 for all. So the price grows with the length of a run and with how close it is. It is never negative, and the estimate of the distance that is left stays a lower bound. A
  window prices the 64 nearest nets and counts the others. Behind a plane there is no price.
- **AR-EM-12** Values also give a net a place in its pass, from −8 to 8, after `netclass_order`: from the routing
  priority, a small noise budget at a high impedance, or a steep step. Passes, pairs, capacitors and lengths keep their order.
  While nets are [laid at once](ROUTING.md#all-nets-at-once) it makes a crossing up to twice as dear for a net that
  matters, and of two equal links the one that matters less is left out. The two nets of a differential pair are no risk to each other. Pairs, nets with
  capacitors, nets with length rules and protected nets are not laid again for coupling. The way of a pair is searched without
  prices, and its copper counts for all others.
- **AR-EM-13** Links come first. Prices for coupling between nets laid at once fall by half every other round after
  the sixth, and the second round of a job has none. When nets laid at once are still open, all are laid once more with a
  quarter of the prices, then once in the order and with the prices of a job without this mode. Either stays only when fewer
  links are open. At the end nets are laid again, the one with the greatest risk first, one try each. A new route stays only when it is legal
  and complete, has at most 90 % of the risk of the old one, and is not longer than the saved risk is worth at
  the price above. The [clean-up](ROUTING.md#clean-up) drops routes that raise the risk. All of it ends at fixed counts.
- **AR-EM-14** The search runs on the CPU. With `Backend::Gpu` the job says so in `Metrics::selection_reason` before
  the first search; without anything to go by it still runs on the GPU. The reply is the same each time and with any number of threads.
  Time limit, finish and cancel work as in any job, also between two tries at the end. It builds for WebAssembly.

## Report

- **AR-EM-15** `Reply::electrical` is there when the mode is on. It has: how many nets are known, pairs of nets with their
  number of estimates in volts and above the budget, pairs without an estimate, shielded pairs, the total and the worst
  risk, the total before nets were laid again, the pairs with the greatest risk, and the work. A pair has both nets, layers, length, least gap,
  mean coefficients, volts or none, regime, validity, shielding and what was assumed. One look at a board compares at
  most 5,000,000 pairs of tracks; after that `truncated` is true.

  `Request::electrical_report(&reply)` says the same of any reply, also with the mode off, to compare two of them.
  `board::electrical_report(&board, &options)` does it for a [board as it is](BOARD.md), and the
  [program](PROGRAM.md) for other languages.

## How good the figures are

- **AR-EM-16** `scripts/coupling_reference.py` solves the field around 200 cross-sections, drawn at random from the sizes of common boards: half open,
  half between planes; on one layer, one over the other and shifted; equal and unequal widths. It shares nothing with the library.
  The tests hold the formulas to these errors:

  | | Least | Greatest |
  | --- | --- | --- |
  | Own capacitance | −17 % | +10 % |
  | Own inductance | −9 % | +21 % |
  | Mutual capacitance | −22 % | +14 % |
  | Mutual inductance | −6 % | +12 % |
  | `kC + kL` | −12 % | +12 % |

  The own values are those of each track alone, so they are off most where two tracks are very close. Against Cohn's exact
  solution for thin striplines the coupling is within 6 % and the impedance within 3 %. This is the error of the cross-section alone. The voltage has that of the given values and of the model of
  the ends on top, and was not measured on a board.

Not modelled: arcs, pads, vias and other copper that is no straight track; copper of a third net between two tracks; solder mask, losses and
dispersion; resonances of planes, common impedance and current that goes around a split; reflections. While routing, pours are those from before the job, and a track that [makes room](ROUTING.md#making-room) is priced at its old place. The report has the final places.

### Sources

The equations were written from these, without code of others.

- E. Hammerstad and Ø. Jensen, "Accurate Models for Microstrip Computer-Aided Design", 1980: thickness of the copper.
- P. Silvester, "TEM wave properties of microstrip transmission lines", 1968: images in a slab.
- S. B. Cohn, "Shielded Coupled-Strip Transmission Line", 1955: conformal map between two planes, and the exact values in the tests.
- C. R. Paul, "Introduction to Electromagnetic Compatibility": short lines with inductive and capacitive parts.
- S. C. Thierauf, "High-Speed Circuit Board Signal Integrity", section 8.5: near and far end of matched lines.

## Tests

- **AR-EM-17** `tests/electrical_off.rs` holds the replies for 28 boards to digests taken before this mode existed.
  `tests/electrical.rs` has the behaviour with it: short and long runs, a feedback net and an ordinary one, planes, no other way,
  pairs and lengths, fixed copper, missing values and bands. `tests/electrical_board.rs` has boards.
- **AR-EM-18** `cargo run --release --example electrical_benchmark` measures made-up boards of four layers with one
  plane pair. These are single runs on a shared machine with four cores, `balanced` where nothing else is said. Risk is the total with weights. No net
  stayed open in any of them.

  | Nets | Time, off → on | States, million | Vias | Length, mm | Risk |
  | --- | --- | --- | --- | --- | --- |
  | 40 | 38 → 46 ms | 0.15 → 0.13 | 4 → 4 | 260 → 261 | 0.25 → 0.01 |
  | 80 | 110 → 117 ms | 0.73 → 0.64 | 30 → 52 | 741 → 750 | 4.5 → 0.15 |
  | 160 | 0.63 → 1.30 s | 6.7 → 8.5 | 148 → 180 | 2317 → 2333 | 8.5 → 0.9 |
  | 240 | 1.43 → 3.34 s | 17.0 → 20.6 | 274 → 352 | 3995 → 4028 | 17.0 → 2.3 |
  | 320 | 5.24 → 24.9 s | 47.0 → 64.6 | 510 → 542 | 6814 → 6838 | 43.5 → 24.5 |
  | 320, `light` | 5.53 → 10.2 s | 47.0 → 62.4 | 510 → 578 | 6814 → 6898 | 41.5 → 9.7 |
  | 320, `thorough` | 5.25 → 16.8 s | 47.0 → 82.3 | 510 → 690 | 6814 → 6987 | 44.7 → 7.5 |
  | 160, all critical | 0.63 → 1.82 s | 6.7 → 10.2 | 148 → 244 | 2317 → 2389 | 19.1 → 5.4 |
  | 320, all critical | 5.25 → 14.2 s | 47.0 → 77.9 | 510 → 802 | 6814 → 7146 | 107 → 51 |

  The budget is three times the time of a job without the mode, and five times where a full board needs the extra starts of AR-EM-13,
  as the fifth row did. Its states leave out those starts. Because of these costs and the additional vias the mode is opt-in. The most memory a process took went from 60 to 59 MB with
  160 critical nets and from 179 to 190 MB with 320.
- **AR-EM-19** The shared example `crates/ecad-project/tests/data/electrical/requests.json` of pcb-viewer-rust goes through
  the request and back without a change and routes.
