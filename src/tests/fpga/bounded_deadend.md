# bounded_deadend

Purpose: Directional mask filtering in bounded Grounding.

Fixture:
Grounding uses the sink-originated path through real numeric connectivity.
A source LOCAL at five Tiles has a reachable Grounding path.
The four-JUMP corridor is too long for a two-JUMP search allowance.
Its marked SRC is useful to reverse Grounding, which already has the suffix.

Focused checks:
Reverse search ignores SRC marks and uses DST marks.
Physical occupancy remains independent of persistent search deadends.
A failed attempt must release only its own newly acquired leases.
Unrelated occupied resources must remain unchanged.
Repeated attempts must not inherit a rejected placement decision.

Directional contract:
Forward routing reads SRC deadends.
Reverse routing reads DST deadends.
Only TraceRouteForward and TraceRouteBackward write the respective masks.
A jump may finish at its eligible endpoint without another outgoing jump.
Completed-path ownership checks do not recheck search deadends.

Failure evidence:
Lost valid completion indicates a wrong direction or endpoint filter.
Changed unrelated masks indicate an incorrect lease restoration.

History: the shared hop cap now applies to the reverse search.
History: the four-JUMP control verifies the SRC mark is left in place.
