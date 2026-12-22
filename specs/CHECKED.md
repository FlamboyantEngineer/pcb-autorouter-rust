# Checked routing

`route_board` is one call for: make the job, route, add the copper, fill the pours, and look at the result.

- **AR-CHK-1** The pours are filled before the job, and again with the new copper. Pads that were connected before the
  job are connected after it, on every net.
- **AR-CHK-2** Copper is blamed for a cut when it lies in the old fill of the net that was cut, between two of its parts or
  within 1.25 mm of a pad that fell off. When there is none such, all new copper in that fill is.
- **AR-CHK-3** First, the blamed nets are routed again, up to three times. Steps near the cuts cost more each time, in a wider
  area. The result counts only when less is lost, or as much and fewer connections are open.
- **AR-CHK-4** Then the nets that were cut are routed, so that tracks and vias join what the pour no longer does.
  This is the only case in which a net gets copper that the caller did not choose. `Routed::mended` has them.
- **AR-CHK-5** Then blamed nets are taken out, the one with the most blame first, until nothing is lost. Those that prove
  harmless come back. `Routed::withheld` has the rest. After 32 fills everything that is still in doubt stays out.
- **AR-CHK-6** Nets of a pair or a length group are routed again and taken out together.
- **AR-CHK-10** Only the first job shifts copper that may move. The pours are filled around it. When all new copper is taken
  back, the shifted copper goes back too, and `Routed::reply` has no moves.
- **AR-CHK-7** `Routed::open` has every chosen net that still has open connections, with the reason. Those that no job can
  take, such as nets that share a name, are among them.
- **AR-CHK-8** `route_board_with` takes the function that fills the pours. A design tool can fill them itself that way.
- **AR-CHK-9** After an error the board is as it was.
