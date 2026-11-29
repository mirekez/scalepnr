# fanout_shared_terminal_private

Exercise Fanout repair across a retained transit gap.

Fixture

- Use one destination binding without a terminal-sharing replica.
- Install numeric route fragments with registered ownership.
- Keep the original Takeoff and the routed sink-side fragment.
- Cut the departure Tile and the Tile at its landing.
- Use a foreign transit to occupy the removed route segment.
- Preserve the original input LOCAL and bindings.

Checks

- Verify a single gap lies between the retained fragments.
- Run the reachability audit without exhausting its allowance.
- Run the production gap repair.
- Require the exact GAP to stay interrupted despite physical reachability.
- Compare the one interrupted binding before and after Repair.
- Keep the foreign Grounding unchanged.
- Compare the foreign binding before and after each attempt.
- Audit every live node lease and registration.
- Keep connectivity independent of annotation strings.
- Use the corresponding open or protected topology control.
- The separate Takeoff witness remains reachable in the physical audit.

History

- Updated the captured cut to explicitly remove both CB visits.
