# moving_fixed_unbound

Purpose is to route a fixed sink in place when it has no existing fragments.
Its driver has one eligible Takeoff into the routing mesh.
The requester has a free approach into the sink CB.
A separate connection already uses the terminal DST for transit.
It reaches that DST from a different Tile and SRC.

The positive case has no free Grounding entry for the requester.
The victim can take its own bypass through a spare SRC.
The bypass reaches a different DST in the next Tile.
Both routes can then continue to their original sinks.

Moving must complete the requesting route after the cut.
Repair the victim from its retained DST through SRC20 and DST18.
The original Takeoff and Grounding remain leased.
The victim owns the bypass and the requester owns the contested DST.
The pending work list stays empty.

The free-Grounding control completes without cutting the victim.
The disabled-preemption control rejects the occupied path.
The protected-owner control also rejects the occupied path.
Both blocked controls preserve the original victim fragments.
Every control keeps the fixed sink and its position.

An ownership audit covers each Tile after the call.
The audit exposes missing leases, orphan leases, and conflicting owners.
A successful result must include a complete sink route.

History. Updated the blocking Repair check for the bypass from the retained DST.
