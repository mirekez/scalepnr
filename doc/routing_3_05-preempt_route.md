## 3.5. Route Preemption (test family 5)

Route Preemption allows a Takeoff or Landing to use an occupied routing
resource when the router can keep its existing users connected.

The connection requesting the resource is the **requester**. A route
binding that must change to release the resource is a **victim**.
Several victims can share part of a physical route, even when their
logical net names differ.

The router identifies the affected bindings, determines which parts of
their routes must remain connected and searches for replacements. During
the ordinary replacement search, the original routes remain installed.

A successful search for one victim does not authorize the cut. The router
must account for every affected binding, preserve the surviving branches
and establish that the requester can acquire its own leases.

### 3.5.1. Occupied Takeoff and Landing candidates

**Problem.** A suitable physical JUMP or local Crossbar path can contain
occupied nodes. Rejecting every such path can exclude the only approach
that connects the requester to its destination.

**Solution.** Examine the occupied nodes of the particular path selected
by the caller. Identify each node by its routing Tile, node type and
node number.

For a Takeoff, consider the departure through the driver's Crossbar and
the arrival of the selected physical JUMP. An available SRC does not
establish that its destination DST is available.

When the JUMP returns to the retained branch DST of the requesting tree,
the arrival belongs to that tree. It is not a foreign transit resource
to acquire by preemption.

A physical JUMP can involve occupied resources on both Tiles. Resolve
the affected resources together rather than accepting the departure
independently of its arrival.

**Locations.** `RoutePreemption.cpp`: `RouteDesign::preemptTakeoff()`,
`landingPreemptionPath()` and `RouteDesign::preemptLandingTerminal()`.

#### 3.5.1.1. Identifying the exact conflict

For a [Landing](routing_3_03-landing_route.md), start with the reached
arrival and the requested input. A free DST elsewhere on the same Tile
is not an alternative unless the requester can reach it.

Recheck the pin, the terminal path and the occupied nodes against the
current state. A typed request must describe the actual contiguous
Crossbar arcs. It cannot substitute a different path merely because the
endpoints agree. A compact request must use an entry for the reached DST.

An occupied DST normally belongs to the conflict. To exclude it from
the cuts, the requester must start with a non-owning Crossbar fork at
that exact arrival, with no JUMP and no separate incoming cut. Every
owner of the busy DST must match the requester's route source. This
allows the requester to leave the retained arrival; it does not make
the following JOINTs available.

For example, on `DST -> JOINT -> LOCAL`, a busy JOINT after a retained
arrival can require a cut at the JOINT alone. If the incoming JUMP itself
must be displaced, the proposed SRC must have a physical edge to the
busy DST. The SRC must have at least one owner, and every SRC owner
must also own the arrival. The reverse need not hold. A reserved
transit node or a leased destination pin is not made free by finding
a different owner at the arrival.

When Moving searches for a blocked held Landing,
`occupiedHeldLandingJoints()` follows predecessor chains to the first
busy, nonreserved JOINT on each chain. These are possible conflicts,
not permission to remove their owners.

**Locations.** `RoutePreemption.cpp:6894–6915, 6919–7006`
(`validLandingEdges()`, arrival, fork and incoming-JUMP checks),
`RoutePreemption.cpp:7171–7204` (release checks and exact terminal
selection); `RouteMoving.cpp:2016–2054` (`occupiedHeldLandingJoints()`).

#### 3.5.1.2. Proving and applying a replacement

`preemptLandingTerminal()` rejects a contested node with no owner.
It applies the ownership and eligibility checks in §§3.5.2–3, including
the restrictions of the current Moving stage. A cut in the victim's
final Crossbar can require replacing its terminal suffix through the
input pin rather than preserving that suffix as transit.

The cut preview (§3.5.4) must account for every requested node. A
preview-only call returns the proposed releases and, if requested,
the planned cuts.

For an actual replacement, `preemptLandingTerminal()` passes the
requester path to `replacePreemptionVictims()` so that the detours
leave its resources available (§§3.5.5–8). If that proof fails and
the caller permits endpoint movement, the router can try the fallback
in §3.5.9. The requester can use the contested resources only after
the final release checks pass. See §3.5.10 for lease transfer.

**Locations.** `RoutePreemption.cpp:7007–7074` (victim resolution and
eligibility), `RoutePreemption.cpp:7076–7095` (release preview),
`RoutePreemption.cpp:7097–7159, 7171–7204` (replacement, endpoint
fallback and release checks).

### 3.5.2. Identifying the owners of occupied nodes

**Problem.** A busy bit identifies an occupied resource but does not
identify all route bindings that depend on it. A diagnostic net name
can describe only one of several users of the same physical route.

**Solution.** Find the candidate bindings registered on the affected
Tiles and check their stored route fragments against the requested
nodes.

The router distinguishes the physical dependencies represented by
different fragment types:

- A compact Crossbar fragment can describe a LOCAL or DST at its
  origin, internal JOINTs, an outgoing SRC and an arrival DST.
- An explicit route edge describes a directed connection between
  typed nodes. Its destination ownership determines whether the
  fragment carries the destination lease.
- A Tile pin identifies a LOCAL associated with an endpoint.
- A fork identifies an attachment to an existing physical branch
  rather than an independent copy of its upstream path.

The route binding and its physical source determine how the connection
participates in the route tree. A logical alias can depend on resources
held by another binding.

Use the registered fragment ranges where available. A binding without
an exact range can require inspection of its stored route instead.

Collect the affected bindings without treating repeated occurrences of
the same binding as separate victims. Conversely, do not merge distinct
branches merely because they belong to the same signal.

**Locations.** `RoutePreemption.cpp`: `indexedCutVictims()`,
`findNetRouteCutVictims()`, `routeUsesNode()` and `routeNodeCut()`.

### 3.5.3. Selecting routes eligible for preemption

**Problem.** An occupied node can belong to the requesting route tree,
to a protected connection or to a part of a route that cannot be
replaced as ordinary transit.

**Solution.** Check the owner's eligibility separately from the physical
node lookup.

The router protects the net of each active routing request and bindings
with the same physical source as an active request. It also checks the
source keys protected by the surrounding transaction.

The physical source comparison is necessary when different logical nets
refer to the same driver and output port. Changing the name of a net
does not make its route tree an independent victim.

For a transit cut, check that the net permits preemption, the binding
exists and its stored route contains the requested resource.

Locate the beginning of the affected Tile visit. The preceding route
must already contain a physical JUMP between different Tiles. Both
compact Crossbar JUMPs and explicit SRC-to-DST edges count.

This condition protects the first physical JUMP from an ordinary
transit cut. A sequence of local edges before that JUMP does not
constitute an earlier departure.

A distributed source requires a separate check for an alternative
connection to the input. A conflict at a driver's output or a sink's
input can instead require Moving permission.

Finding an eligible owner only permits the router to investigate a
replacement. It does not establish that the resource can be released.

**Locations.** `RoutePreemption.cpp`: `preemptionOwnerIsProtected()`,
`canPreemptNetRouteFromNodes()`, `firstCutTileFragment()`,
`proveConstCanUseOtherWay()` and `preemptedEndpoint()`.

### 3.5.4. Previewing the route cut

**Problem.** The fragment holding a contested lease does not always
identify the correct physical boundary of the cut. Removing a route
suffix can also affect resources still needed by other bindings.

**Solution.** Locate the first fragment using a requested node and
determine the affected Tile visit before changing any route.

For a compact JUMP, the destination DST can be represented at the end
of the JUMP while the following fragment holds its lease. If the
requester takes that DST, retaining the incoming JUMP would leave the
victim connected to a resource it can no longer use.

Check the physical endpoint of the preceding fragment as well as the
fragment carrying the lease. Move the retained boundary backwards while
its endpoint is itself one of the requested nodes.

For a typed JUMP into a contested DST, the preceding Crossbar edge
selects the outgoing SRC. Include that edge in the cut so the replacement
can choose another SRC, as it can for a compact JUMP. Keep a shared
fork as the branch origin.

The router distinguishes two replacement boundaries:

- A suffix replacement keeps the route before the cut and reconnects
  it to the original sink.
- A transit replacement keeps both the prefix and a downstream segment.
  Only the intervening part of the route needs a detour.

For a transit cut, examine all affected visits. A conflict on the
departure side of a JUMP and a conflict on its arrival side can select
different visits. The end of the cut must account for the last
affected visit.

A retained downstream segment must start at a DST matching the
physical arrival immediately before it. Matching the Tile alone is
insufficient.

Preview the resources contributed by the affected fragments. Exclude
retained anchors and remove candidates still required by surviving
route users. Inspect shared fragments and physical endpoints as well
as the fragments that directly hold the leases.

For example, two branches can share an upstream JOINT. Replacing the
suffix of one branch does not release that JOINT while the other
branch still depends on it.

The preview returns the resources that can actually become available.
It does not truncate the live routes or clear their leases.

**Locations.** `RoutePreemption.cpp`: `routeNodeCut()`,
`firstCutTileFragment()`, `retainedPrefixSize()`, `transitCutEnd()`,
`previewNetRouteCut()` and `previewNetRouteCuts()`.

### 3.5.5. Retaining the prefix and downstream branches

**Problem.** A detour that reconnects the victim's sink can still
disconnect another branch attached to the replaced part of its route.

**Solution.** Determine the two endpoints of the replacement from the
physical route that must survive.

The last retained fragment supplies the replacement origin:

- An explicit route edge or fork supplies its typed destination.
- A compact Crossbar fragment supplies its arrival DST.
- A retained Tile pin supplies its LOCAL.

An unrelated completed sibling cannot supply an alternative origin
merely because it belongs to the same physical source tree.

For a complete route without a dependent downstream branch, the
replacement can extend to the original sink LOCAL.

If a single displaced connection cannot reach its original input from
the cut, its private prefix may have passed closer to that input before
turning away. Try the closest earlier DST once with the remaining work.
On equal distances keep the longest prefix. Stay at or beyond the last
surviving fork and keep the original route leased during the proof.
Regression 5.1 covers both a blocked exit and a winding detour with
a free exit leading to a deadend.

When a surviving branch depends on the downstream route, locate its
first attachment after the cut. Ignore bindings that are themselves
being replaced when identifying surviving children.

If a child attaches to an internal edge of a Crossbar, retain the
entry to that Crossbar as well. Find the corresponding arrival DST
and use it as the replacement destination.

The required DST must be usable under the proposed reservations.
The retained suffix must not contain another requested cut node.

The replacement must return to that exact DST. Another arrival on
the same Tile can lead to different local connections and cannot
stand in for the retained attachment.

A shared alias of the same terminal pin can follow the replacement
rather than forcing the old terminal path to remain in place.

Before accepting the plan, check the surviving branch points of all
affected bindings. Reject a replacement that would remove an attachment
still required by a surviving child.

Regression 3.17 checks that a replacement preserves sibling branches
without duplicating claims and rejects an unreachable retained path.

**Locations.** `RoutePreemption.cpp`: `replacementStart()`,
`retainedPrefixSize()`, `firstDownstreamFork()`,
`preservesBranchPoints()`, `proveTransitReturn()` and
`replacePreemptionVictims()`. Regression:
`src/tests/routing/3.17_replacement_preserves_siblings.cpp:267–309`.

### 3.5.6. Projecting released and reserved resources

**Problem.** Searching with the original occupancy masks can hide a
valid detour through resources that will be released. Searching with
all victim resources free can authorize a detour through the requester
or a surviving branch.

**Solution.** Construct a projected Crossbar state for the replacement
search. Keep separate masks for released and reserved nodes on each
routing Tile.

The released masks describe leases that the cut preview established
can disappear. For a suffix replacement, every requested cut node must
be included in the previewed release set.

The reserved masks describe resources that the replacement must leave
available to other users of the proposed routing arrangement. Include:

- The contested nodes requested by the caller.
- The other nodes of the prepared requester route.
- The retained prefixes and required downstream segments.
- The replacement paths already proved for earlier victims.

A contested node can appear in both the released and reserved masks.
The old owner releases it, but the requester needs it. The replacement
must not acquire it again.

For example, suppose the requester needs a JOINT and the victim's old
path uses that JOINT and a second JOINT. If neither is needed by a
surviving branch, the cut can release both. The requester reserves the
first JOINT, so the detour can use only the second of these two nodes.

Apply these changes to the search projection rather than removing
the original victim routes from the device.

During Forward tracing, account for temporary leases acquired by the
current search path separately from the fixed projection. Backtracking
can then discard a trial path without losing the requester reservations
or leases belonging to an earlier proof.

The `ForwardRouteProjection` also carries the retained Tile visits
needed to check the complete replacement. A path that is legal in
isolation can be invalid when joined to its retained prefix and tail.

**Locations.** `RoutePreemption.cpp`: `previewNetRouteCuts()`,
`addRouteNodes()`, `proveTransitReturn()` and
`replacePreemptionVictims()`.
`FastSearchReplacement.cpp`: `visitAllReplacementPaths()` and
`visitAllFastReplacementPaths()`.

### 3.5.7. Proving a replacement path

**Problem.** Reaching the destination Tile does not establish that a
detour can reconnect the victim. The search must reach the required
physical node and respect the constraints of the retained route.

**Solution.** Start the Forward replacement search at the endpoint
of the retained prefix. Supply the fixed destination, projected leases,
retained Tile visits and the caller's search allowance.

The completion condition depends on the part being replaced:

- A transit replacement must reach the specified arrival DST of the
  retained downstream segment.
- A terminal replacement must complete a legal Landing at the victim's
  input LOCAL.

When the origin and destination permit a local connection, the
replacement can finish inside a Crossbar without another physical
JUMP. A JOINT at the origin must also respect the reservations of
packed inputs on the terminal Tile.

For a single complete victim with a cut on its sink Tile, the router
can check whether the projected Crossbar still admits an approach to
the input before starting the full detour search.

That check can reject an impossible Landing. It does not prove that
a path from the retained origin reaches an acceptable arrival.

The Forward search can exclude unsuitable arrivals and departures.
Where the device supplies the required topology, it can also check
whether the remaining physical JUMPs and the final Landing fit within
the available search depth.

Start the reverse connectivity check when the Forward trace first finds
a candidate JUMP with an available arrival under the proposed leases.
If every exit is blocked at the retained start, stop there. The root
has already charged the Forward state for that Tile.
A completed reverse connectivity check can rule out an unreachable
destination. An interrupted check cannot establish disconnection.
The Forward search must then decide whether it can reach the target
within its remaining allowance.

Count the visits of the retained prefix and tail together with those
of the proposed detour. When rejoining an existing tail, validate the
assembled route before accepting the replacement.

A placement change can leave only the connected prefix of a victim.
In that case, resolve candidate input Tiles and LOCAL nodes from the
new placement instead of requiring the detached old input pin.

A distributed source follows a separate alternative-path proof. Its
replacement must also avoid resources already reserved for the
requester and earlier victims.

Each search has a deadline and a state allowance limited by the
remaining replacement work. Nested proofs can share the same allowance.
A local cap reserves part of the parent's remaining work without
refunding states already consumed.

Stop on exhaustion, cancellation or insufficient stack space. A
failed search restores the supplied prefix and does not install a
partial detour.

The traversal itself is described in
[Forward trace](routing_3_02-forward_trace.md) and
[Fast search](routing_3_11-fast_search.md).

**Locations.** `RoutePreemption.cpp`: `replacementMayEnterSink()`,
`proveTransitReturn()`, `replacePreemptionVictims()` and
`proveConstCanUseOtherWay()`.
`FastSearchReplacement.cpp`: `visitAllFastReplacementPaths()` and
`visitAllReplacementPaths()`.
`RouteReplacementBudget.h`: `RouteReplacementBudget`.

### 3.5.8. Sharing replacements between affected branches

**Problem.** Several victims can lose the same physical segment.
Reserving the first proved detour unconditionally can prevent another
branch from following it. Allowing arbitrary reuse can join unrelated
routes or create conflicting leases.

**Solution.** Compare the physical sources and retained prefixes before
offering a previously proved detour to another victim.

The routes must have the same physical source, replacement origin and
retained prefix length. Their retained fragments must describe the
same physical path in the same order.

When both replacements extend to the same terminal and neither
retains a downstream tail, the later binding can reuse the proved
detour and supply its own terminal pin.

For different destinations, the router can offer the common part of
an earlier detour to the next search. Exclude the earlier retained
tail and trim the offered path to a physical arrival DST.

A matching busy-node mask is insufficient. The new search must
follow the same directed fragments at corresponding positions before
it can share the claims of the earlier path.

After the paths diverge, each branch must establish its own legal
continuation. A replacement with a retained tail must still return
to its own required arrival.

Before publication, compare the proved routes again. If their common
physical path extends beyond the original replacement boundary, store
that path on the earlier binding and attach the later branch with
a fork.

The first edge after the fork does not acquire the shared origin a
second time. This preserves the physical sharing without storing an
independent leased copy of the detour on every binding.

**Locations.** `RoutePreemption.cpp`: `samePhysicalFragment()`,
`replacePreemptionVictims()`, `compactReplacementBranches()` and
`publishVictimRoutes()`.
`FastSearchReplacement.cpp`: `visitAllReplacementPaths()`.

### 3.5.9. Moving displaced endpoints

**Problem.** An occupied resource can belong to the driver's Takeoff
or the sink's Landing rather than a replaceable transit segment.
A detour from the retained route may then be insufficient.

**Solution.** When ordinary replacement fails, check whether Moving
can reconnect every displaced endpoint.

The router must permit route cuts. The owner must be an eligible,
complete route with a known driver and sink. Distributed sources and
protected route trees do not enter this endpoint movement path.

Identify the affected endpoint from the actual node use and its
routing Tile. A DST alone does not identify a driver departure, and
an SRC alone does not identify a sink arrival.

Resolve the cell that owns the source placement or the target of the
sink placement. Exclude cells already being moved, cells whose moves
are finished and the endpoint cells of enclosing routing requests.
The enclosing Moving operation must also permit a child move.

During Moving destinations, reconnecting a displaced endpoint can
still use ordinary replacement routes and moves of incident cells.
If another cut requires a second endpoint displacement, reject that
cut and continue the search. A later independent attempt can displace
an endpoint once the enclosing attempt returns. This bounds the work
spent on unrelated routes but can miss solutions requiring nested
displacements. Moving Trunks can use nested displacements to establish
the original trees. Regression 8.185 checks both stages.

A placement probe first tries the detour. If that fails, each victim
must qualify for Moving and removing the affected branches must free
the contested Takeoff. `unrouteNetBranch()` transfers the prefix through
the last surviving fork to its child. When that prefix includes a cut,
`canTryPreemptingTakeoff()` rejects the candidate before it consumes
a placement attempt. A branch displaced by the same request does not
count as a surviving child. [Regression 5.19](../src/tests/routing/5.19_preemption_preserves_shared_trunk_tail.md)
checks this distinction between shared and private Takeoffs.

When tracing backwards to a retained branch through a free incoming
SRC, several suffixes can reach the same occupied Landing. Try the
ordinary replacement for every distinct suffix. The short and deeper
reverse searches share one endpoint relocation attempt for that pin,
DST and JOINT path. A preview does not consume it. This heuristic can
miss a relocation that needs a different requester prefix. Other
Landing entries and new placement attempts get their own opportunity.
When the final JUMP itself is occupied, keep the same limit separately
for each incoming SRC paired with that DST. All free predecessors of
that SRC share the attempt, including retries with a larger overshoot.

The forward search uses the same rule for an occupied Takeoff with
one displaced driver. Check the ordinary replacement for each complete
requester path. If it fails, try moving that driver once for the same
owner binding, SRC, destination DST and intervening JOINTs. A preview
does not use the attempt. In sink placement, fixed retraces of different
candidate sites share the attempt for that search. Another JUMP or
another owner gets a separate attempt. This can skip a relocation that
would work with a different suffix. Regression 8.185 checks two sink
sites reached through the same occupied Takeoff.

For the actual attempt, retain the displaced connection tasks and
start a rollback scope. Remove the affected branches inside that
scope and verify that no requested node remains occupied.

Reserve the whole requester route for the nested searches. Add only
the previously free occupancy bits so that releasing these temporary
reservations does not clear an unrelated lease.

Suspend the parent's replacement allowance while the independent
child searches run. Resume it afterwards without refunding work
already spent by the parent.

For each displaced sink, `rerouteMovedOutputs()` first tries a route
between the placed endpoints. A failed detour from the retained prefix
can still leave another path from the driver. Move the sink only if
placed routing fails. For a displaced driver, use `routeWithDriverMoving()`.
Resolve the resulting task sources and verify every displaced connection.

If any task fails or the routing stage is cancelled, restore the
attempt, including earlier successful child moves. Discard cached
Fanout branch indexes that no longer describe the restored routes.

**Locations.** `RoutePreemption.cpp`: `preemptedEndpoint()`,
`canTryPreemptingTakeoff()` and `movePreemptedEndpoints()`.
`MovingRollback.h`: `MovingRollback`.
`RouteReplacementBudget.h`: `RouteReplacementBudget::exchangeWork()`.

### 3.5.10. Publishing replacements and transferring ownership

**Problem.** A proved detour does not guarantee that the prepared
requester can acquire all its leases. Changing the victims first
could leave the router with a failed requester and unnecessarily
modified routes.

**Solution.** Separate the requester lease check from publication of
the victim replacements.

Save the Crossbar leases and pin state of the affected Tiles.
Temporarily clear the requested cut nodes. For a LOCAL, clear the
corresponding pin lease as well.

Record the resulting available state and attempt to commit the
prepared requester route against it. If a fragment cannot acquire
its leases, restore the original state and reject the candidate
without changing the victims.

On success, retain only the leases added by the requester relative
to the available state. Restore the original Crossbar and pin states
before calling the victim operation.

Without a victim callback, this procedure is a lease preflight.
A successful preflight does not install the requester or remove a
victim.

The victim operation must leave the original connections intact on
rejection. For ordinary replacement, finish the proofs and validate
the surviving branch points before publishing the routes. A Moving
attempt instead uses its rollback scope to undo a failed change.

When publishing proved routes, compact shared detours, redirect
terminal pin aliases and preserve source prefixes still required
by surviving branches.

Install the replacement fragments and account for the leases they
acquire. Release obsolete resources without releasing nodes still
required by the resulting route tree.

Once the victim operation succeeds, add the saved requester leases
to the resulting live state. No further route search or fallible
lease acquisition is needed after this transfer.

Restoring the entire state produced by the requester probe would
be incorrect. On a shared Tile it could restore leases belonging
to an obsolete victim tail or overwrite changes made by a successful
replacement.

If the candidate is rejected, the requester can investigate another
path subject to the remaining routing allowance.

**Locations.** `RoutePreemption.cpp`:
`commitPreparedRouteWithPreemption()`, `replacePreemptionVictims()`,
`preservesBranchPoints()`, `compactReplacementBranches()` and
`publishVictimRoutes()`.
`RoutePreemption.h`: `commitPreparedRouteWithPreemption()`.
