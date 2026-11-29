# docking

Exercise bounded combinatorial Grounding and Takeoff.

## Fixture

The aggregate covers boundaries, cycles, ownership and endpoints.
In-window corridors check hop budget and late selection after numeric decoys.

## Checks

Full Docking reads directional masks independently of physical occupancy.
Inbound detours and source LOCALs follow the fixed Grounding window.
Unrelated occupied resources must remain unchanged.
A rejected Takeoff placement lets recursion continue to the next legal candidate.
A free departure outside the sink window keeps the backward cycle check active.
The late Takeoff fixture supplies the complete reverse index for its occupied jump.

## Directional contract

Forward routing reads SRC deadends, and reverse routing reads DST deadends.
Only TraceRouteForward and TraceRouteBackward write the respective masks.

## Failure evidence

Cycle rejection must occur without retaining a duplicate negative cache.
Changed unrelated masks indicate an incorrect lease restoration.

Reverse search preserves occupied transit when it cannot prove Takeoff.
Updated the cycle fixture when saturated anchors began skipping reverse Grounding.
