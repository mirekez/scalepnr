# fanout_gap_grounding

Verify Fanout repair can finish Grounding at a contested landing DST.
Free, protected, disconnected and two-JOINT alternatives exercise that decision.

## Fixture

- Seed a numeric route with a detached sink LOCAL.
- Use whole-CB cuts to create two upstream transit GAPs.
- Load a source alternative that reaches the last hop to Grounding.
- Register the two bindings that share the contested transit.
- Give both bindings a bypass into their retained suffix.
- Offer a free terminal lane in a separate control.

## Checks

- Show the original free-path search cannot reach the sink.
- Keep leases intact when preemption is disabled.
- Protect the final DST's owner when it is marked protected.
- Reject a last mile with a missing arc or a reserved JOINT.
- Prefer the free terminal lane when available.
- Otherwise connect the requester through the eligible owner.
- Repair both displaced bindings before returning.
- Verify the selected sink LOCAL and every physical arc.
- Audit the final route owners and leases.

## History

The fixture imports its terminal gap independently of the transit cuts.
Run `ctest --test-dir build-release -R '^fpga.fanout_gap_grounding$'`.
