# fanout_numeric_grounding_protected

## Purpose

Check that numeric Grounding preserves an occupied Takeoff SRC.
The requested branch and the existing Takeoff lead to the same sink CB.

## Fixture

- Start with a complete requester trunk and an 18-jump branch approach.
- Keep the remote LOCAL bridge and a same-CB SRC-to-DST jump.
- Use SRC17 at (25,13) for the existing driver's Takeoff.
- Give the requested branch an arc to the same SRC17.
- Connect the landing at (25,12)/DST20 to the requesting sink through JOINT55.

## Checks

- The occupied Takeoff SRC stops the branch before Grounding.
- The branch stays absent and the existing owner retains its departure.
- Both existing routes stay complete.
- The resulting masks and route registrations pass the ownership audit.

## Failure evidence

A completed branch would indicate that ordinary transit took an occupied SRC.
The owner must retain its mapped output and its first jump.

## History

Kept the occupied-SRC variant as the control for the free Grounding approach.
