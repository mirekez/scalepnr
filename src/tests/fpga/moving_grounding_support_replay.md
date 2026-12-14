# moving_grounding_support_replay

Moving candidate replay and grounding support.

- Exercise destination Moving with retained and sibling anchors.
- Use both available and occupied packing positions.
- Install real owners for blocked terminal support resources.
- Drive Reset from an independent output so sibling Grounding cannot supply it.
- Preserve the unresolved input binding after a nested support failure.
- Keep the attempt's failure at the current input with no deferred work.
- Replay every failed candidate for diagnostics.
- Check positions already tried, missing resources, and unavailable Grounding.
- Require reports to include candidate coordinates and packing decisions.
- Blocked resources must identify their actual net and binding.
- Generate valid PNGs for the recorded candidate positions.
- Each anchor has a separate forward trace invocation.
- Sum expanded and visited counters across those invocations.
- Four live probes reach two distinct candidates. The replay reports each candidate once.
- The second candidate contributes two of the three PNG frames.
- Replay uses its recorded-state limit even if drawing a PNG outlasts the live attempt.
- Compare live ownership after replay and find the first successful Grounding SCAN.
- Audit the real resource owners throughout the fixture.

History

- Revised the existing regression for recursive routing and immediate deadends.
- Updated the replay to inspect leases after the failed suffix is released.
- Separated the Reset driver to preserve the failure after sibling Grounding reuse.
- Reported repeated live probes separately from the distinct replay candidates.

- Uses production entry points and explicit ownership assertions.

Fixture connectivity and node names are vendor-agnostic.
Audit the unchanged physical owners before leaving the fixture.
