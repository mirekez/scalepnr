# fanout_spread

## Purpose
Route thirteen sinks from one output with a connected trunk.
A new branch must reuse a reachable arrival without copying its path.
Later sinks can depart from a branch created earlier in the same pass.

## Fixture

Use the numeric 15 by 10 arena.
The driver starts at (2,2) and the first load is at (5,2).
Three eastbound JUMPs form the initial trunk.
Place the additional sinks in successive rows to its right.
Rebuild the branch index on alternate requests.

## Checks

Collect the arrivals already reachable from the driver.
Each new binding starts with a fork at one of those arrivals.
The first private step must leave that DST.
Reject any new JUMP to an arrival already in the tree.
Require the first departure at (5,2).
The next two use the sibling arrivals at (7,3) and (8,3).
Check that the original Takeoff stays the only exit from the driver.
Compare the chosen paths and work with exit classification enabled and disabled.

## History

The original assertion looked for a copy of the first JUMP in each sink.
The fork representation lets the test verify uniqueness throughout the tree.
