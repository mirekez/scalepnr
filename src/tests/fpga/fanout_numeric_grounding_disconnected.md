# fanout_numeric_grounding_disconnected

## Purpose

Check that a disconnected approach leaves the final Grounding resources with their owner.
The sink has an entry from a registered foreign transit DST.

## Fixture

- Use the same 18-jump topology as the positive numeric Grounding case.
- Remove the outgoing arc from (58,12)/LOCAL183 to SRC3379.
- Keep the sink's DST20 to JOINT55 to LOCAL path.
- Leave the final departure SRC free on the requesting side.
- Register the foreign transit binding and its available repair bypass.

## Checks

- Fail the new connection at the disconnected approach.
- Preserve the requester trunk and victim route.
- Keep the new sink without a route and preserve the contested DST owner.
- Audit the resulting masks and route registrations.

## Failure evidence

A changed owner would indicate a cut before the Grounding approach was proven.
The positive case restores the missing LOCAL arc and routes through the same sink entry.

## History

Kept the disconnected LOCAL control while separating the final departure SRCs.
