# Checked routing

`route_board` is one call for: make the job, route, add the copper, fill the pours, and look at the result.

- **AR-CHK-1** The pours are filled before the job, and again with the new copper. Pads that were connected before the
  job are connected after it, on every net.
- **AR-CHK-2** Copper is blamed for a cut when it lies in the old fill of the net that was cut, between two of its parts or
  within 1.25 mm of a pad that fell off. When there is none such, all new copper in that fill is.
- **AR-CHK-3** First, the blamed nets are routed again, up to three times. Steps near the cuts cost more each time, in a wider
  area. The result counts only when less is lost, or as much and fewer connections are open.
- **AR-CHK-4** Then the nets that were cut are routed, so that tracks and vias join what the pour no longer does.
  `Routed::mended` has these nets. A net that was
  not chosen is joined only between pads that were connected before: its open connections stay open.
- **AR-CHK-5** Then blamed nets are taken out, the one with the most blame first, until nothing is lost. Those that prove
  harmless come back. `Routed::withheld` has the rest. After 32 fills everything that is still in doubt stays out.
- **AR-CHK-11** Of a net that was taken out and belongs with no other, the connections between its pads that do no harm come
  back: a supply does not go for one track. Finding them takes at most 32 more fills for all such nets. The net is in
  `Routed::withheld`, and `Routed::open` says that only some of its tracks would cut a pour.
- **AR-CHK-6** Nets of a pair or a length group are routed again and taken out together.
- **AR-CHK-10** Only the first job shifts copper that may move. The pours are filled around it. When all new copper is taken
  back, the shifted copper goes back too, and `Routed::reply` has no moves.
- **AR-CHK-7** `Routed::open` has every chosen net that still has open connections, with the reason. Those that no job can
  take, such as nets that share a name, are among them.
- **AR-CHK-8** `route_board_with` takes the function that fills the pours. A design tool can fill them itself that way.
- **AR-CHK-12** It reports each fill, each other way for nets that cut a pour, and each repair, and the progress of the
  jobs for them. `time_limit_ms` is for all jobs together: when it is over, or after `CancelToken::finish`, no job starts.
  Copper that cuts a pour is then taken out. The fills for that are not limited by it.
- **AR-CHK-9** After an error the board is as it was.
- **AR-CHK-13** Explicit [ground stitching](STITCHING.md) runs once on the retained copper,
  even if the ground net was outside the net selection. Refill and check before accepting
  any new stitches. `Routed::ground_vias` reports this final pass separately from the initial reply.

## Desktop checks

KiCad 11.0.0-rc1 on Windows 11 24H2 opened board copies in its API server. Each check
started with a zone refill and DRC, removed editable signal copper, ran `Autoroute` with
the board's own sizes, applied the edits, then refilled and ran DRC again.

On generated two- and four-layer boards, three pre-existing open connections remained
outside the signal job. On six layers the open count fell from five to two. Both were
on a pair excluded from the job. All three jobs connected every selected signal. None
added a clearance, short, hole, edge or width violation.

On a generated six-layer board the router and KiCad each filled one ground polygon with
four spokes per ground pad. With 0.2 mm clearance, a line sampled from a different pad
at 0.001 mm intervals first reached copper at 0.204 mm in the router fill and 0.201 mm in
KiCad's. On a larger board KiCad reported additional `starved_thermal` errors after refill.
Check the result with the design tool, including project rules the reader cannot supply.

Two Altium board copies were routed and read back through `BoardFile`. Designer 26.3.0.6
was installed. Repour, resave and DRC inside Designer remain unverified.
