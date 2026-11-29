# fanout_retained_src_rejoin

Exercise Fanout repair across a retained transit gap.

Fixture

- Rejoin the disconnected tail at its retained SRC through a different incoming DST.
- Install numeric route fragments with registered ownership.
- Keep the original Takeoff and the routed sink-side fragment.
- Cut the departure Tile and the Tile at its landing.
- Use a foreign transit to occupy the removed route segment.
- Preserve the original input LOCAL and bindings.

Checks

- Verify a single gap lies between the retained fragments.
- Run the reachability audit without exhausting its allowance.
- Run the production gap repair.
- Require exact GAP repair to refuse the replacement SRC approach.
- Compare both interrupted bindings before and after the attempt.
- Keep the foreign Grounding unchanged.
- Compare the foreign binding before and after each attempt.
- Audit every live node lease and registration.
- Keep connectivity independent of annotation strings.
- Use the corresponding open or protected topology control.

History

- Updated the captured cut to explicitly remove both CB visits.
- The positive reachability witness leaves the original GAP landing untouched.
