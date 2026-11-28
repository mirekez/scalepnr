# moving_branch_takeoff_preemption

Verify that Destination Moving tries free alternatives before cutting transit.
Require any cut transit binding to be repaired before Moving returns.

The test invokes production Destination Moving on abstract numeric CB nodes.

Fixture topology

The retained source trunk supplies an owned branch DST.
A foreign route occupies a candidate SRC, JOINT, or landing DST.
In the cut cases, only the victim's incoming DST reaches its bypass.
The bypass joins the nearest surviving DST in a route with both pin markers.
A parallel free JOINT can reach the same SRC in one mode.
The alternate JOINT is part of the angle-guided Takeoff choices.

Checks

The new branch preserves its original trunk.
Free paths leave the foreign route unchanged.
Protected endpoint owners and disabled preemption prevent cuts.
The completed route records the selected JOINT identities.
After a cut, the victim is complete through its bypass at return.
The victim keeps its original Takeoff and leaves no queued repair.
The new branch owns the preempted node.
The ownership audit and final cleanup find every live lease accounted for.

History

Updated for blocking Repair and added a victim-only bypass.
