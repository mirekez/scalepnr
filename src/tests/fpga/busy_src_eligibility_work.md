# busy_src_eligibility_work

Busy SRC ownership query work.

- Use eight, sixteen, and thirty-two distinct incoming DSTs.
- Populate each hub with thirty-two, sixty-four, or 128 busy SRCs.
- Every busy resource belongs to an installed physical route.
- Also register unrelated foreign transit bindings in that Tile.
- Check a free exit, closed exits, shared routing, and net aliases.
- The free exit can finish at the first incoming DST.
- A shared SRC is reusable only from its actual incoming arc.
- The matching shared arrival is deliberately last.
- Read the nearby full-search order to count checks before success.
- The check covers all alternatives before the reusable shared route.
- Count owner visits independently of wall-clock time.
- Increasing arrivals and exits must not multiply whole-owner scans.
- Keep all foreign routes and sibling fragments unchanged.
- Check the exact successful physical hop count.
- Immediate cancellation must leave ownership unchanged.
- Audit all occupied resources and route registrations.
- Derive both positions from the loaded SRC connectivity order.
History:

- Revised the existing regression for recursive routing and immediate deadends.

Coverage:

- Uses production entry points and explicit ownership assertions.

Fixture connectivity and node names are vendor-agnostic.
