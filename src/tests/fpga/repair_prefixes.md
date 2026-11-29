# repair_prefixes

## Purpose

Check ownership of shared route prefixes when branches are removed or replaced.

## Fixture

Small grids hold numeric routes for several independent source trees.
One owner has a Gap that shifts a shared island relative to a complete Fanout.
The tests inject a cross-source shared prefix and two conflicting private owners.

## Checks

- A surviving branch keeps the leases it shares with the old owner.
- A retained island transfers its SRC and fork DST even at a different offset.
- A valid incomplete trunk can supply a completed sibling.
- Metadata on a same-source shared prefix can recover its independent owner.
- A cross-source conflict calls `failRouting` without changing either tree.

## Failure signal

An incorrect release clears the shared SRC or DST still used by a sibling.
An incorrect cross-source recovery hides a conflict by discarding a tree.
The tests check both binding storage and the original numeric lease masks.

## History

The ownership audit reports conflicting source trees and keeps their routes.
The island regression covers a lease lost when transfer stopped at the common prefix.
