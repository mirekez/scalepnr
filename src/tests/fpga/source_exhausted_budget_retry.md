# source_exhausted_budget_retry

Check how Moving Trunks handles an exhausted backward trace.
Use held endpoints for the blocked control and `moveUnfinishedTrunk()` for the open retry.
Use abstract Crossbars and physical jump mappings.

## Occupied sink ingress

Place a fixed sink on a Tile with one usable input path in the topology.
Route another net through the DST on that path so the sink cannot use it.
Give the requesting driver a free path to a separate, packable Tile.
The backward trace at the original sink must fail before it can expand a hop.
Moving Trunks leaves the sink and driver in place and the trunk unrouted.
The failure reason identifies the lack of free ingress.
An ownership audit checks that the occupied DST still belongs to its net.
Release the endpoint constraint and call Destination Moving to place and route the
sink at the alternate Tile, demonstrating that the route is physically reachable.

## Disconnected trunk

Keep the source's CE tree routed and make its Q output exit lead away from
the component containing the sink. Exhaust the backward trace with the
source's alternate packing positions unavailable.
Keep the CE binding, leases and placement. Only disconnected SRC_3300 becomes a deadend.
Invalidate its proof when adding an arc to the test fabric.
Add one physical continuation from the free Q exit to the existing sink.
A new call then completes the trunk without moving either endpoint.

## History

The original case checked a retry after a physical connectivity change.
The blocked control uses the routing constraint on both endpoints.
A fixed outline alone allows Moving to try another sink site.
