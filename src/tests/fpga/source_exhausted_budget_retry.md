# source_exhausted_budget_retry

Check how Moving Trunks handles an exhausted backward trace.
Run both cases through the regular `moveUnfinishedTrunk()` entry point.
Use abstract Crossbars and physical jump mappings.

## Occupied sink ingress

Place a fixed sink on a Tile with one usable input path in the topology.
Route another net through the DST on that path so the sink cannot use it.
Give the requesting driver a free path to a separate, packable Tile.
The backward trace at the original sink must fail before it can expand a hop.
Moving Trunks leaves the sink and driver in place and the trunk unrouted.
The failure reason identifies the lack of free ingress.
An ownership audit checks that the occupied DST still belongs to its net.
Clear the fixed placement and call Destination Moving to place and route the
sink at the alternate Tile, demonstrating that the route is physically reachable.

## Disconnected trunk

Keep the source's CE tree routed and make its Q output exit lead away from
the component containing the sink. Exhaust the backward trace with the
source's alternate packing positions unavailable.
The failure preserves the CE binding, leases, and both placements.
Add one physical continuation from the free Q exit to the existing sink.
A new call then completes the trunk without moving either endpoint.

## History

The original case checked a retry after a physical connectivity change.
The blocked-ingress control fixes the sink now that Moving Trunks can relocate
a movable sink with blocked Grounding.
