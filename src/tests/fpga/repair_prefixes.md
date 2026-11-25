# repair_prefixes

## Purpose

Check ownership of shared route prefixes when branches are removed or replaced.

## Fixture

Small grids hold numeric routes for several independent source trees.
Each tree can have a private trunk, shared branches, or an unplaced endpoint.
The tests inject a cross-source shared prefix and two conflicting private owners.

## Checks

- A surviving branch keeps the leases it shares with the old owner.
- A valid incomplete trunk can supply a completed sibling.
- Metadata on a same-source shared prefix can recover its independent owner.
- A cross-source conflict calls `failRouting` without changing either tree.
- The protected tree and unrelated control retain their bindings and leases.

## Failure signal

An incorrect release clears the shared SRC or DST still used by a sibling.
An incorrect cross-source recovery hides a conflict by discarding a tree.
The tests check both binding storage and the original numeric lease masks.

## History

The audit used to clear conflicting source trees and attempt to reroute them.
It now reports the ownership conflict without cutting existing routes.
