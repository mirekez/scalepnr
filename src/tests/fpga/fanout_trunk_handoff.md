# fanout_trunk_handoff

Check missing-trunk recovery and preemption of a routed trunk.

## Setup

Build a small numeric Crossbar mesh with a branched signal.
Route the nearer sink as the initial trunk.
Use a JOINT on that trunk as the competing connection's Grounding.
Give the incumbent a free two-JUMP bypass around the shared JOINT.
The requester and incumbent use registered route owners.

## Execution

Submit a suffix with no routed trunk to the Fanout batch.
Run the full router on a fresh mesh with the competing connection.
The separate Takeoff case replaces the contested JOINT with an occupied SRC.

## Acceptance

The missing trunk and its requested sink complete in the original batch.
The batch restores its Fanout state and creates no new queued work.
When Grounding needs the occupied JOINT, the incumbent moves onto the bypass.
The requester and both branches complete.
All endpoints stay at their fixed placements.
The request retains ownership of the resource it acquired.
Audit the registered wires and their leases.

## History

The original failure lost track of a trunk during the transition into Fanouts.
The direct batch check now requires recovery within the active call.
