# moving_landing_support_replay

Check that a failed Reset can be replayed without changing live ownership.

- Exercise destination Moving with retained and sibling anchors.
- Use both available and occupied packing positions.
- Install real owners for blocked terminal support resources.
- Drive Reset from an independent output so sibling Landing cannot supply it.
- Preserve the unresolved input binding after a nested support failure.
- Keep the attempt's failure at the current input with no deferred work.
- Replay every failed candidate for diagnostics.
- Check positions already tried, missing resources, and unavailable Landing.
- Require reports to include candidate coordinates and packing decisions.
- Blocked resources must identify their actual net and binding.
- Generate valid PNGs for the recorded candidate positions.
- Each anchor has a separate forward trace invocation.
- Sum expanded and visited counters across those invocations.
- Four forward states produce three live probes. The one-hop search skips the unpackable root.
- The second candidate contributes two of the three PNG frames.
- Replay uses its recorded-state limit even if drawing a PNG outlasts the live attempt.
- Compare live ownership after replay and find the first successful Landing SCAN.
- Audit the real resource owners throughout the fixture.

History

- Revised the existing regression for recursive routing and immediate deadends.
- Updated the replay to inspect leases after the failed suffix is released.
- Separated the Reset driver to preserve the failure after sibling Landing reuse.
- Separated repeated live probes from the two distinct replay candidates.
- Count live probes separately from expanded states after the one-hop filter.
