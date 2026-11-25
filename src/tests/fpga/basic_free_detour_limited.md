# basic_free_detour_limited

Verify that a one-label routing budget stops a reachable free detour.
Keep the captured fixed source and sink and the resolved jump geometry.
Load the numeric frontier and the physical SRC priority data.
Use registered foreign routes to occupy the unavailable outlets.

## Required checks

Confirm free reachability independently before running the low-level search.
The reachability check must leave the requester without any live routing.
Immediate cancellation must preserve bindings and route storage.
The live attempt gets exactly one label and the ordinary hop limit.
Keep the real sink input arc so the limit is what stops completion.
Reject any proposed transit cuts through the fixture's callback.
Verify that the search sends no request to apply a cut.
Require failure with no binding and no partial path in the sink's storage.
Audit leases and registrations against the original owners.

## Scope

The test measures label enforcement using a reachable numeric graph.
The disconnected companion removes the final input arc.
The fixture contains abstract names and registered ownership records.
The limited request keeps the same physical endpoints as the independent check.
The cut callback exercises the route entry point with ownership policy enabled.

## History

Retained the one-label control for a physically reachable detour.
