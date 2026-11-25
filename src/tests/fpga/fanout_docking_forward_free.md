# fanout_docking_forward_free

## Purpose

Check a free Fanout path whose length exceeds one Docking direction's hop allowance.
The complete path lies inside the sink's Grounding window.

## Fixture

- Start with a completed trunk and a source-connected branch DST.
- Install a 13-jump path inside the sink window.
- Keep the first jump and all intermediate transit resources free.
- Provide an available but unproductive branch departure.
- Map the new sink to the terminal LOCAL.

## Checks

- Route the connection through production Fanouts.
- Reach the mapped input and keep the original trunk complete.
- Keep the fixed endpoints in place.
- Audit every routed lease and Tile registration.

## Failure evidence

A failure here points to connectivity, search scope, or hop counting.
The busy controls use this corridor with additional registered foreign owners.

## History

Kept the free control when the arbitrary transit-cut positive was removed.
