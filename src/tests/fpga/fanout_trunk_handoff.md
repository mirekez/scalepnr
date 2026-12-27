# fanout_trunk_handoff

Check missing-trunk recovery and preemption of a routed trunk.

## Setup

Build a numeric Crossbar mesh with a branched signal.
Route the nearer sink as the initial trunk.
Use a JOINT on that trunk as the competing connection's Landing.
Give the incumbent a free two-JUMP bypass around the shared JOINT.
An independent output can reach DST_202 without using JOINT_33.
This keeps packing from reserving JOINT_33 for the requester.
The requester can reach only DST_201 and still needs JOINT_33.
Submit a suffix with no routed trunk to the Fanout batch.
Run the full router on a fresh mesh with the competing connection.
The separate Takeoff case replaces the contested JOINT with an occupied SRC.

## Acceptance

The missing trunk and its requested sink complete in the original batch.
The batch restores its Fanout state and creates no new queued work.
When Landing needs the occupied JOINT, the incumbent moves onto the bypass.
Both branches and the requester complete at their fixed placements.
The request retains ownership of the resource it acquired.
Audit the registered wires and their leases.

## History

The original failure lost a trunk during the transition into Fanouts.
Both paths to DST_20 now use a JOINT so the straight path wins first.
