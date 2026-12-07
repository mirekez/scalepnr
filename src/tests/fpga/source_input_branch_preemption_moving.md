# Moving Trunks preempts the transit blocking a CE branch

## Purpose

A relocated driver needs a CE input from an existing signal tree.
The tree has a retained sibling whose completed route must survive the move.
The requesting CE branch can use an occupied Takeoff once its owner has a complete alternative.

## Fabric

The retained tree reaches the shared Tile at (5,1).
The transit binding occupies the outgoing SRC3537 toward (3,0).
The movable cell can use the continuation of this hop to reach its mapped CE LOCAL.
The transit owner can leave the same live arrival through SRC1504.
That bypass lands at DST1505 in (5,2), with a free Grounding to LOCAL87.

## Execution

Run `moveUnfinishedTrunk()` for the displaced driver's output.
The Moving stage also connects the driver's CE input at the accepted placement.

## Checks

Verify the moved driver's output and CE bindings and the retained CE sibling.
Require the transit owner to have the exact bypass when Moving returns.
Confirm that no task for this owner remains queued and audit each Tile lease.

## History

The current test checks installed replacement rather than a shrinking cut-history record.
