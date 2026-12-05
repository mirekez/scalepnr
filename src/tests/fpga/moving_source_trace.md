# moving_source_trace

Trace backward along a direction-ranked chain of physical jumps.
The sink has a mapped input LOCAL with a compact ingress.
The upstream chain has a driver placement at its first Tile.
Off-angle branches also have candidate outputs.

## Supported paths

Run the same chain with direct transit, one JOINT or one LOCAL.
Try angle-ranked direct Takeoffs before entering each bridged predecessor.
Count one expansion per accepted Tile hop.
Check that side Takeoffs precede bridge descent and that direct transit follows its angle-ranked chain.
The returned fragments must run from driver to sink.
Keep both typed arcs of every LOCAL bridge.
Stop after the selected cancellation point in each supported path.
Check that completion and cancellation preserve live occupancy.

## Occupancy controls

Use a single LOCAL bridge to check LOCAL occupation and pin leases.
Check a packed input reservation on that bridge as a separate case.
Use a single JOINT bridge for the occupied JOINT control.
Each occupied bridge must stop expansion at the affected Crossbar.
Free sink ingress must still be reported in these controls.

## History

Updated the probe order to cover recursive direct-first search.
The companion typed ingress checks still exercise the sink endpoint.
