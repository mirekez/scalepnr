# typed_shared_gap_reuse

Check that GAP Repair shares a departure only when its source-connected
route proves the exact typed connection from the reached DST.

## Fixture

- Seed a small fabric with an incomplete binding and a routed donor.
- Give both bindings the same physical driver.
- Exercise direct and JOINT paths with typed and Crossbar fragments.
- Give the final control a donor that departs from a different DST.
- Give a separate shared SRC two leased landings with different reachability.

## Acceptance

- Complete each valid GAP through the donor's proven shared departure.
- Match the exact typed path and check registered owners on live nodes.
- Use the landing that reaches the GAP end in both donor registration orders.
- Reject a donor when the reached DST cannot enter its registered path.
- Normalize the requester’s sink boundary and preserve the donor’s full binding and leases.
- Verify the trace names the reached DST and the donor's occupied SRC.
- Audit leases after the probe and again after removing both bindings.

The single bounded search expands two GAP states and visits one free JUMP.
The busy SRC is masked before traversal because no shared proof starts at this DST.

## History

Added for typed same-source reuse and wrong-arrival rejection.
The wrong-arrival check also verifies early filtering in the shared search.
The counters now check the search with one label allowance for the selected GAP pair.
