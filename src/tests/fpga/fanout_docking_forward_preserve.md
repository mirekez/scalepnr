# fanout_docking_forward_preserve

## Purpose

Check that a blocked branch still allows a free source-local Fanout alternative.
The first branch uses the long Docking corridor.

## Fixture

- Install a completed requester trunk and a 13-jump branch approach.
- Register a foreign transit owner of the first jump.
- Register a different foreign owner of an intermediate hop.
- Give both owners independent repair bypasses.
- Offer a free two-jump route from the driver LOCAL to the same sink.

## Checks

- Complete the requesting route using the available alternative.
- Keep the original trunk and both foreign routes complete.
- Keep the fixed endpoints in place.
- Audit the resulting lease masks and route bindings.

## Failure evidence

A failure can indicate that a blocked branch hid the later free departure.
A missing incumbent lease would indicate a change to an independent route.

## History

Kept the free alternative after removing intermediate transit eviction.
