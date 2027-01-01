## 3.8. Moving drivers (test family 8)

Moving Trunks tries to complete a connection, not necessarily to move
its driver. The router can keep the driver in its current position,
change its position on the same Tile or pack it on another Tile.

To find a new placement, the router traces backward from the destination
to a possible Takeoff. Reaching the Takeoff identifies a candidate.
The router accepts it only after it packs the cluster, leases a route
from the actual output and reconnects the affected inputs and outputs.
If a candidate fails, the backward search can resume where it stopped.

### 3.8.1. Driver movement and routing requests

**Problem**

An unfinished connection identifies a source port and a destination port.
It does not say which physical element can move, whether it should move or
which other connections depend on its placement.

**Solution**

Moving Trunks processes unfinished Trunks. A driver search can also arise
when a destination cannot be connected by moving the sink, or when a
previous move leaves an input that cannot be routed from its placed
source. In the last case the input is the triggering connection of a new
driver search. Its destination belongs to the enclosing move.

`routeWithDriverMoving()` resolves the current source of the request,
opens a Repair request and saves the original state. It records the
driver's Tile and position and, for a placed destination, the sink's Tile
and position. These are the reference positions for subsequent probes
and retries.

The physical output and the owner of its placement can be different
instances. For example, a passthrough can supply the mapped output while
another member owns the cluster. The router uses the output instance and
port for routing and the placement owner for movement and recursion
checks. Likewise, the destination pin and the cell that would have to
move are resolved separately.

`driverMoving()` returns immediately for an already complete task. For
an unfinished task it uses Moving Trunks policy even when called from
Moving Destinations, restoring the caller's stage flags on return.

The router distinguishes several restrictions on movement:

- A fixed member that has neither completed nor reopened placement and
  routing can prevent relocation of the cluster.
- An I/O buffer supplies a mapped Takeoff but has no movable driver
  packing cluster.
- A driver already active in an enclosing input search can still supply
  a feedback route. Its caller retains the placement and responsibility
  for its inputs.
- A fixed-endpoint request, or a request without further placement depth,
  can try routing at held endpoints without starting another relocation.

A top-level request with movement available can also try the sink.
For example, a movable sink can be tried first for a fixed driver or a
Fanout. A nested input request cannot move its destination out from under
the enclosing move. See [Moving sinks](routing_3_07-moving_sinks.md).

**Locations**

- `src/pnr/route/RouteMoving.cpp:12208-12257` — request and placement
  owners, checkpoint and movement permissions.
- `src/pnr/route/RouteMoving.cpp:12316-12396` — driver and sink dispatch.
- `src/pnr/route/RouteMoving.cpp:12978-13110` — stage and active driver.
- `src/pnr/route/RouteMoving.cpp:13141-13190` — cluster restrictions.

### 3.8.2. Reconnection at the existing driver placement

**Problem**

Moving a driver with a working output tree can disturb many connections
to repair just one. Conversely, reaching the driver's current Crossbar
does not prove that the occupied element position maps to a usable
Takeoff.

**Solution**

For a nested input the router looks up the retained binding. A nonempty
route or a complete exit from the source tree can justify a separate
current-site probe. The owner must not already be active in input
recursion, and its Tile and position must still match those recorded on
entry. This probe does not authorize relocation.

An incomplete route can already contain a usable prefix. The router
walks the retained route in reverse order and indexes its anchors by
Crossbar and DST. For repeated occurrences of the same anchor it keeps
the latest offset. A backward search from the mapped destination can
then finish at an anchor instead of returning to the driver.

On success the router commits the suffix, joins it at the selected
offset and updates the route's Tile registrations. A prefix with no
usable join is different from a request with no prefix. The caller can
use the returned binding reference when deciding whether to release the
unsuccessful prefix.

For a connection from the driver itself, the router uses the LOCALs
mapped by its actual output port on each attached Crossbar. It can try:

- A path from a mapped LOCAL to the destination on the same Crossbar,
  without a JUMP.
- A mapped Takeoff whose first JUMP arrives at a usable Landing.
- A backward trace from the Landing to the exact DST reached by the
  first JUMP of a mapped Takeoff.

When the first JUMPs can reach the Landing area, the placed probe
reserves work for later Takeoffs. A distant top-level trunk with one
mapped output and one target Crossbar can have many first JUMPs that
all stop short of that area. In this case only branches that reach
Landing spend its remaining work. The first suffix search allows the
width of the approach square in steps so it can leave a congested
arrival and return to the input. The per-approach limit and total
connection allowance still apply, including any unrestricted retry.

For a held input the short arrival search can find a route that a general
reverse walk would miss among other nearby joins. The router can deepen
the suffix inside the original corridor or try a wider corridor. A
JUMP beyond the ordinary bound can occur after the first arrival, so a
short first JUMP does not rule out a wider search.

The placed Takeoff probe depth is 8. The short wider reverse probe uses
6 hops. The remote held suffix has a separate limit of 20 hops. These
are limits of particular probes, not a common limit on every connection.
The narrow and wider placed probes divide the initial placement work;
unused narrow work can supplement the wider check.

Where preemption is enabled, a held proof can reserve work for occupied
Takeoffs. A failed replacement can rule out one Takeoff or Landing
without ruling out the placement. Only a relocation-enabled search may
continue to another driver position.

**Locations**

- `src/pnr/route/RouteMoving.cpp:11267-11426` — retained prefix anchors.
- `src/pnr/route/RouteMoving.cpp:12233-12239` — current-site eligibility.
- `src/pnr/route/RouteMoving.cpp:12387-12396` — original position check.
- `src/pnr/route/RouteMoving.cpp:14296-14367` — zero-JUMP connection.
- `src/pnr/route/RouteMoving.cpp:14613-14821` — placed arrival passes.
- `src/pnr/route/RouteMoving.cpp:1778` — placed Takeoff probe depth.

### 3.8.3. Backward search for a new driver placement

**Problem**

Trying every empty element position would spend placement work on
drivers that cannot reach the destination. Searching only for a route to
the old driver would miss other legal positions.

**Solution**

The destination stays fixed during a backward driver trace. Its mapped
input pins determine the possible Landings. Starting at a Landing, the
reverse walk follows incoming routing resources toward a Takeoff. At a
reached Crossbar the placement probe considers resource Tiles attached
to that Crossbar. The resource Tile that holds the element need not be
the routing Tile on which the search arrived.

The search uses the positions of the sink and the driver's input
sources to favor sites from which the inputs can be reconnected. A
feedback source can take priority. In the pass that allows child
moves, if the movable sink also drives an input of this driver,
aim toward that sink to keep both connections close. Otherwise the average position of
the sources supplies a heading, not a required placement. A preferred
rectangle can guide the short search, with a retry for more distant
sites.

When Moving Trunks holds a moved cell while reconnecting its input,
keep any feedback preference. Within the direction switch distance,
try driver placements between the original Tile and the held sink,
allowing the usual overshoot on each axis. On longer connections
leave the first usable Takeoff available even outside that rectangle.
This avoids moving an entire chain of input
drivers past the sink for a short Takeoff. If that scan skips remote
sites and fails, the existing second pass can use those sites with
the remaining work. Regression 8.78 checks both choices.

The existing packing gets priority when the reverse walk reaches its
Crossbar. Other positions on the same Tile remain useful: changing
lanes can expose a different output LOCAL. The probe skips a frontier
with no packable source without charging it as a failed Takeoff probe.

When the short free scan runs out of states, the deeper placement
scan starts at the ordinary STEP toward the driver's heading. A free
first JUMP at the existing driver can lead to a group of Tiles with
no path to this sink. Repeating the shallow depths can exhaust the
scan before it reaches another lane on the driver's Tile.

If the driver has no usable Takeoff and the short scan reached a
packable site, check nearby depths starting one step beyond the
placed Takeoff probe depth before the ordinary STEP. Held inputs
keep their shallow placement search.
[Regression 8.119](../src/tests/routing/8.119_moving_reopens_admitted_driver_lane.md)
checks the alternate lane and the placement freeze.

The search distinguishes free routes from alternatives requiring a
cut. It can try a short placement search before exploring an occupied
entry deeply. It also checks local driver positions, so failure to
find a JUMP is not conclusive on a shared Crossbar.

When a complete candidate path is found, the reached-position callback
tries that packing and its incident routes before the reverse walk
returns success. The callback can reject a route at the current site,
retire a failed position or remember an occupied Landing cut. The walk
can then continue with another path or slot while work remains. A
rejection does not require restarting every preceding search.

See [Backward trace](routing_3_01-backward_trace.md) for the reverse
walk itself.

**Locations**

- `src/pnr/route/RouteMoving.cpp:13438-13566` — reached-position callback.
- `src/pnr/route/RouteMoving.cpp:13767-13858` — heading and current site.
- `src/pnr/route/RouteMoving.cpp:13858-14076` — attached resources and
  available positions.
- `src/pnr/route/RouteMoving.cpp:14084-14104` — placement preferences.
- `src/pnr/route/RouteMoving.cpp:14410-14570` — reverse scan and callbacks.

### 3.8.4. Driver cluster packing and placement validation

**Problem**

An empty slot for the driver does not guarantee that the other members
fit. Even a valid packing can expose the wrong output or leave too few
independent input paths after the Trunk is leased.

**Solution**

The router builds the live movement cluster from the placement owner
and includes the instance supplying the physical output. It repeats
this lookup on a new attempt because a nested input operation may have
introduced a passthrough. Members with dedicated local dependencies
must be packed in dependency order. For example, the dedicated inputs
of a mux must be present before the mux can be admitted.

For each compatible resource the placement preview records the
instance and element position of every member. The driver's position
and the physical output instance's position can be different. The
router checks that the proposed output maps to the Takeoff being
tested and that the input endpoints needed for reconnection are valid.

The preview and the route have different lifetimes. Several reverse
paths can consult the same cached packing. Before using it again the
router checks that the position has not been retired and tests Const
inputs against the suffix leased by the current trace.

`placementInputsCanGround()` checks whether the required input
Landings can coexist. Checking each input separately would allow two
inputs to depend on the same exclusive resource. The test must account
for the proposed Trunk and any resources that a permitted cut would
actually release. The router repeats the check with the exact route
before taking ownership at the packed placement.

Failures are remembered at different levels. A refused occupied
Takeoff can be skipped before repeating the simultaneous input test.
A failure to reconnect an existing output tree before any child move
is instead associated with the resource Tile and the full sequence of
instance and position pairs. Two packings that occupy the same slots
but exchange their members are not interchangeable.

**Locations**

- `src/pnr/route/RouteMoving.cpp:13141-13166` — live cluster and input
  eligibility.
- `src/pnr/route/RouteMoving.cpp:13828-14076` — packing preview and cache.
- `src/pnr/route/RouteMoving.cpp:14189-14292` — suffix and input checks.
- `src/pnr/route/RouteMoving.cpp:15580-15598` — exact Trunk exclusion.
- `src/pnr/route/FinishDriverPlacement.h` — complete packing comparison.

### 3.8.5. Landing, Takeoff and occupied-route validation

**Problem**

A backward trace can reach the right pair of Crossbars through a path
that the output cannot drive or the destination cannot accept. An
occupied endpoint introduces another requirement: its current users
must have legal replacements.

**Solution**

The router matches both ends of the physical route. At the source it
checks the output LOCAL and the Takeoff. At the destination it checks
the arrival DST, the permitted local path and the mapped input pin.

A same-Crossbar connection needs no JUMP. A direct inter-Crossbar
connection has one JUMP followed by a compact or typed Landing. For a
typed Landing each route edge must continue from the previous node on
the destination Crossbar. Intermediate JOINTs must not conflict with
packed input reservations. The final LOCAL must be the one recorded
by the destination pin. Longer routes also require the intervening
transit connections.

The STEP limit applies to the combined route. When the search changes
direction, the part already traced counts against the remaining depth.
For example, a backward search that meets the driver's first arrival
must leave room for the JUMP from the Takeoff to that DST. Widening
the search corridor changes where the trace can go, not the endpoints
it must connect.

When preemption is allowed, a busy Landing and a busy Takeoff are
checked separately. The router previews the Takeoff and Landing cuts
and tests input feasibility with the proposed releases. An occupied
transit anchor must be covered by a cut unless the exact Landing has
already established that it releases the same DST. A temporary trace
lease is not evidence of an existing route owner.

When a new driver placement in Moving Trunks would displace multiple
route bindings, require compatible input Landings without cutting
another transit route. Count the bindings after combining the Takeoff
and Landing cuts. Both ends of one JUMP can belong to the same binding.
The input check can still use nodes the trunk will release. This
heuristic can skip a viable placement when displacing several owners
would eventually free an input. It leaves the next placement to the
same recursive search. Regression 8.208 exercises this choice.

An occupied incoming JUMP can require a paired replacement. The
departure and arrival must be considered together rather than treating
the occupied DST as an independent free entry. The occupied-entry scan
limits the paired attempt so that alternatives retain search work.

The router validates the Takeoff against the live placement. Retiring
the old source route or cutting the Landing may already have freed it.
Otherwise the router must prove that the displaced routes can be
replaced before accepting the new Trunk.

On refusal the router can remember the path at the selected position,
the departure JUMP or the Landing cut. Landing cuts are compared by
Tile, node type and node number, independently of JOINT order. A
refusal involving several resources only rules out that exact set.
It does not identify which resource blocked the replacement. If the
only contested Landing resource was JOINT 60, skip a detour through
JOINT 60 and JOINT 61. A path through JOINT 61 alone remains eligible,
even if both paths start at the same DST.

Checking the selected driver position can itself produce the first
Landing refusal. After that check, the fixed trace tries a free Takeoff
with one replaceable Landing owner before considering additional owners.

See [Landing](routing_3_03-landing_route.md),
[Takeoff](routing_3_04-takeoff_route.md) and
[Preemption](routing_3_05-preempt_route.md) for the endpoint and
replacement algorithms.

**Locations**

- `src/pnr/route/RouteMoving.cpp:13115-13138` — route and cut identity.
- `src/pnr/route/RouteMoving.cpp:14206-14249` — occupied transit anchors.
- `src/pnr/route/RouteMoving.cpp:15210-15236` — occupied-entry limits.
- `src/pnr/route/RouteMoving.cpp:15541-15665` — previews and replacement.
- `src/pnr/route/RouteMoving.cpp:15971-16040` — direct Landing validation.
- `src/pnr/route/RouteMoving.cpp:16042-16083` — refused arrivals and
  departures during retrace.

### 3.8.6. Driver relocation and trunk installation

**Problem**

The placement preview describes a possible route under the occupancy
that existed during discovery. Detaching the old cluster and packing
the new one changes that occupancy. Copying the discovered fragments
directly into the net could install a route from an unmapped output or
claim a resource that another connection still owns.

**Solution**

The reached-position callback passes the selected packing, the route
and the Landing to the installation attempt. A checkpoint protects
the original state while the router tries the candidate.

If every member remains on its original Tile and position, the router
can replace the requested branch in place. It preserves an occupied
Takeoff when the displaced Fanout probe requires it, discards only
the replaced branch and leases the new route. A live empty binding
already has an identity and a storage slot. It need not be allocated
again merely because its route is being completed.

For a changed placement the router must also:

1. Identify the incident bindings, output trees and unfinished inputs
   of all cluster members. Save the affected nets and local Const roots.
2. Detach the cluster and install each selected member at its assigned
   position. Reject the candidate if the preview can no longer be
   realized.
3. Plan how existing output branches will reach the new driver before
   allowing a child move to change another endpoint.
4. Check the proposed Trunk against the physical output and input
   mappings produced by packing.

A free direct JUMP can be leased without another search if the packed
Takeoff, arrival and complete Landing still match. Otherwise the
router can retrace between the now fixed endpoints. This retrace can
select another Trunk; finding the placement did not reserve the
discovery path. For an occupied alternative the router tries the lease
while the retrace still identifies the exact Takeoff and Landing.

Restoring another output can occupy the discovery path's Takeoff.
For a previously free path, check whether a completed route from
the same physical output now owns its leading JUMPs. Match each
JUMP against the connected prefix, including the JOINTs and arrival.
Start the new branch with a FORK at the last shared DST and lease
only the suffix. The restored route keeps ownership of that DST.
Regression 8.182 checks both a direct Landing and a further JUMP.

`lease_trunk()` checks that the route leaves room for the driver's
inputs. A free route goes through `commitPreparedRoute()`. A route
requiring cuts goes through `commitPreparedRouteWithPreemption()`
with the replacement check. Failure to obtain the leases prevents
installation even if the trace succeeded.

The installed fragments, binding and Tile registrations must refer to
the same physical route. The router returns the affected inputs and
outputs to the reconnection code. At this point the triggering Trunk
can be present while the placement is still provisional.

**Locations**

- `src/pnr/route/RouteMoving.cpp:13438-13518` — candidate handoff.
- `src/pnr/route/RouteMoving.cpp:15561-15665` — Trunk lease.
- `src/pnr/route/RouteMoving.cpp:15668-15778` — unchanged placement.
- `src/pnr/route/RouteMoving.cpp:15781-15957` — incident state and packing.
- `src/pnr/route/RouteMoving.cpp:15971-16083` — direct and retraced routes.

### 3.8.7. Preserving and rebuilding output trees

**Problem**

A driver can feed several destinations through one Trunk and shared
forks. Replacing the route to one destination must not disconnect the
others. If the original Trunk cannot be reused, the first rebuilt
output determines where subsequent Fanouts can branch.

**Solution**

The router identifies existing output bindings by physical source and
distinguishes them from unfinished output requests. It plans the
reconnection of existing trees at the selected packing before starting
child moves. A single new Trunk can reconnect several downstream branches.

`MovedSourceTrunks::planReconnections()` sets the work limit for each
output from the distance to its first retained fork. A move far from
the existing tree can otherwise spend most of its time trying to
reconnect the same output at successive placements. Section 2.4.4 of
`routing.md` describes how the branches share this limit.

Forward search from the new output must count the entrance at the
exact fork DST, even if it already crossed that Tile in transit. At
the join, combine prefix visits with the maximum retained visits per
Tile on any one branch. Reject an excessive prefix inside the search
so another path can reach the same fork under the remaining allowance.
Regression 8.182 checks a fourth entrance and a legal three-visit path.

When installing a replacement Trunk, the output binding identifies
the driver of the first LOCAL, as it does for a prepared Takeoff.
Setting a busy bit there would block a local Fanout from that same
driver. Keep the leases on relay LOCALs, JOINTs, JUMPs and input pins.
Regressions 4.5 and 8.205 check ownership and same-Crossbar reuse.

Outputs that still need routing are collected without duplicating the
triggering request or work already recorded as cut. The router uses the
live tree when processing each output. A surviving complete exit makes
the next connection a Fanout. Without such an exit the first successful
connection must establish a Trunk. A task's original Fanout flag is
therefore not sufficient to decide how to route it.

When all displaced outputs share a driver and no complete exit survives,
the router orders them by increasing distance to their placed sinks.
Equal distances preserve the original order. The threshold for a large
group is `large_fanout`, calculated as `moving_trace_budget` divided by
`full_search_states_per_hop`. Two refinements apply:

- Below the threshold, the caller can give priority to sinks that
  themselves drive large trees. The router preserves distance order
  within both groups.
- At or above the threshold, the router checks that every endpoint is
  placed and no sink lies within the direction-switch window. Only then
  does it move the sink nearest the mean sink coordinates to the front.
  The router uses integer coordinates and breaks ties by the existing
  distance order. The other sinks keep their order.

For example, a short Trunk to the nearest sink can end too far from
the other loads for a branch to reach them within its overshoot bound.
Starting near the center of the loads gives later Fanouts a branch
point closer to their destinations.

For each output, `rerouteMovedOutputs()` resolves the physical source
again, skips complete connections and tries to reuse the displaced
route. A sink held by an enclosing move gets a protected-endpoint
probe. The router cannot move that sink to rescue the driver placement.

For a movable sink, the router first tries to reconnect the placed
endpoints. With preemption enabled, a displaced Trunk gets an occupied
Takeoff search before the router moves its sink. Once a sibling has
established an exit, the next Fanout can branch from that tree.

A held output can be tested early while the moved driver's input
Landings are reserved. The caller still checks all displaced outputs
after input reconnection. An early route can have changed during a
nested move.

See [Trunks and Fanouts](routing_3_06-trunks_fanouts.md) for shared
branch ownership and Fanout routing.

**Locations**

- `src/pnr/route/RouteMoving.cpp:15798-15859` — incident output bindings.
- `src/pnr/route/RouteMoving.cpp:15948-15957` — existing tree planning.
- `src/pnr/route/RouteMoving.cpp:12273-12286` — displaced output set.
- `src/pnr/route/RouteMoving.cpp:11629` — large group threshold.
- `src/pnr/route/TraceRouteCommon.h:75-79` — search work constants.
- `src/pnr/route/RouteMoving.cpp:11840-11898` — output ordering.
- `src/pnr/route/RouteMoving.cpp:11899-11960` — live tree and sink policy.
- `src/pnr/route/RouteMoving.cpp:11686-11697` — early held-output check.

### 3.8.8. Reconnecting driver inputs and feedback

**Problem**

An input that has never been routed may not yet have a binding. A
feedback source can already be active in the move that requested this
connection. Routing only the old bindings, or recursively moving every
source that fails, would leave inputs unfinished or revisit an active
placement.

**Solution**

The router collects inputs of every moved cluster member. It examines
incident bindings and reconstructs admitted input requests from the
members' ports. It also checks the pending Trunk, Fanout, destination
and deferred queues. It canonicalizes the source before comparing
connections and excludes the trigger, completed routes and cuts.

The stage determines which queued work belongs to this move. In Moving
Trunks, outgoing Fanouts scheduled for later are not automatically
pulled into the driver search. In Moving Destinations, an unbound
outgoing Fanout already scheduled for that stage can remain with its
queue. An incoming connection to a moved sink still requires attention.

For an unchanged placement, the router distinguishes an untouched
Fanout request from an input that this attempt must complete. An
enclosing move may also own an input. Protected trees deferred to
Clock routing keep their leases rather than being dismantled by the
driver move.

Before reconnecting inputs, the router checks their endpoints, protects
the input routes and handles Const tasks. It must not finish one input
by evicting another required input. Unrelated transit owners remain
subject to the ordinary cut policy.

For a new placement, `moveInputSources()` puts inputs from drivers
already active in the recursion first. Those drivers cannot move to
rescue the candidate. The other inputs follow, with the original order
preserved within each group. The router establishes this order before
allocating Landings because the reservations refer to individual input
tasks. If the Landings cannot coexist, the placement fails before any
upstream driver moves.

When input Landings require transit replacement, try a free direct
DST for each pin before choosing a path through JOINTs. A lower
numbered DST on that longer path may be the only free arrival for
another pin. If several direct arrivals are free, prefer one that
no other signal input can use directly. This breaks ties when inputs
have the same number of choices. Keep alternatives available if the
preferred path blocks a sibling or a transit replacement. For example,
a free DST chosen by one input can be the only bypass for a route
that must give up another input's DST. If the replacement fails,
the input search can change the selected Landings under the same
placement budget. Once a free Landing fits all the sibling inputs,
try its other free paths without requesting an extra cut for that
input. Regression 8.206 checks the bypass and verifies that only the
necessary transit owner changes its route. Regression 8.89 checks
that a sibling retains its Landing during reconnection.

The router hands off each reservation as it processes the input. A
nested move can introduce a new physical source, so the router resolves
the source again and protects the actual output before checking whether
the connection is complete.

For each unfinished input the router first tries reuse and reconnection
at the placed endpoints. A retained prefix or a source tree with a
complete exit can justify a current-site Landing probe even while
neighbors are held. With preemption enabled, a nearby Trunk without a
retained prefix can also use a bounded displaced-output probe. This
probe does not apply to a Fanout or to a protected source.

When the driver has just connected to a sink that also drives one of
its inputs, relocating that sink could break the new Trunk. For this
return connection, allow the free search as many as 32,768 states
and an overshoot of 32 Tiles at the default settings. Takeoff can
use the remaining search allowance. The occupied search keeps its
ordinary limits.

For feedback, the active driver remains in its slot. The recursive
request can route to that output but cannot take over the driver's
input work. When a placement trial returns to that driver, use the
held-site limits of 16,384 states for free paths and 8,000 for
occupied paths. These limits also apply when the enclosing move holds
both endpoints in place. The enclosing placement can then try another site
if the return connection fails. A separate fixed retrace keeps its
own allowance.

For another source, failed placed reconnection can request
a child move. If allowed, the router calls `routeWithDriverMoving()` on
that input and preserves the deepest failing connection for diagnostics.

After successful Repair or a nested source move the input scan returns
to the beginning. An earlier input may no longer be complete, and its
completed queue entry may already have been retired.

**Locations**

- `src/pnr/route/RouteMoving.cpp:12107-12146` — scheduled connections.
- `src/pnr/route/RouteMoving.cpp:15742-15769` — unchanged-site inputs.
- `src/pnr/route/RouteMoving.cpp:15798-15913` — protected trees and
  reconstruction of unfinished inputs.
- `src/pnr/route/RouteMoving.cpp:11654-11710` — protection and allocation.
- `src/pnr/route/RouteMoving.cpp:11741-11830` — placed and nested Repair.
- `src/pnr/route/RouteMoving.cpp:13088-13110` — feedback ownership.

### 3.8.9. Nested moves and reconnection passes

**Problem**

A candidate can fail because a neighbor must move, or because the
candidate itself is impossible. Recursively moving neighbors for every
candidate would make the first search expensive. Rejecting every such
candidate permanently would miss solutions.

**Solution**

The first pass holds neighboring placements. Input and output routing
can still use the existing placements. Preemption follows the same
movement policy: if a replacement needs another endpoint to move, it
can report that need to the enclosing checkpoint.

A failed placed reconnection records whether a child move could be
needed. A packing failure alone is not such a request. When a restart
is warranted the router restores the original state, enables child
moves and starts a new placement pass. The second pass can move an
upstream driver for an input or a downstream sink for an output.

The router protects the opposite endpoint when switching direction.
For example, while trying the sink of a top-level driver request it
marks the source active. An input of the moved sink can then return to
that source without moving it again. The router also checks whether an
enclosing move depends on a member's placement before permitting a
driver relocation.

A change of endpoint need not be the last resort. For a feedback pair,
a complete return connection or an available local return path can
favor keeping the driver fixed and trying the sink. For other Trunks
the router compares the already connected inputs and the positions of
the remaining sources. A sink isolated from its input sources presents
a different choice from a driver with a distant input.

If the sink has another ordinary signal input, a held placement can
prove that the trigger and the other inputs work together. When the
first such site is within the direction switch distance of the driver,
try the sink first with child moves enabled. Regression 8.202 checks
both partial and full passes. A single signal input proves only the
trigger route, so a partial pass leaves the original order in place.

For a sink with exactly one other signal input, try the driver first
on the child pass if any held site connected the trigger but none
connected that other input. The sink search remains available if the
driver cannot move. With more inputs, failure to reconnect all of
them still allows several successful connections, so keep the usual
endpoint order. Regression 8.202 also checks the two-input case.

For other sites, if every held sink trial connected the trigger, the
second pass can start with the sink when an owner blocked the driver
or a sink site connected every input. Regression 8.201 covers the former.
When both conditions hold, check the original input routes. If the
driver had no connected ordinary inputs and the sink had all its other
ordinary inputs connected, with at least one such input, compare distances.
Try the driver first only if its longest input distance measured from
the sink is shorter than both its current longest input and the original
driver-to-sink distance. This preserves the sink's routes while the driver
tries to displace the blocking owner. The sink remains available on failure.
Regression 8.209 exercises this order.

The second pass can reuse failures that do not depend on permission
to move neighbors. For example, if an existing output tree cannot
reach a particular complete packing before child moves are possible,
the child pass excludes that packing when building its candidate list.
This saves the placement trial even when the held pass had trials left
or other candidates failed later. A different Tile, slot or assignment of
cluster members remains eligible. A failed connection that needed a
child move must be reconsidered. Regressions 8.182 and 8.205 exercise
both the ordinary restart and the exhausted pass.

When reconnecting an input of a held Trunk sink, the driver may have
another output to restore. Remember the first Tile and slot where all
driver inputs connected before that output failed. With child moves
enabled, prefer this site so the search can move the other sink before
trying to relocate upstream drivers. The ordinary retry still considers
the other sites. Packing, input Landings and routes are checked again.
Regression 8.205 exercises this order with a displaced sibling.

With the sink held, a driver can also reach an occupied Landing, replace
its owner and keep its output tree, then fail on a driver input. Remember
the first such slot unless another slot connected all driver inputs.
The child pass leaves its last placement trial for the remembered slot.
An earlier visit to that slot removes the preference. This keeps free
Landings from using every trial before the occupied Landing is reached.
The new attempt must prove the replacement and reconnect the inputs.
Regression 8.2 checks both the last trial and an earlier visit.

During reconnection the router finishes inputs, protects them while
rebuilding outputs and revisits unfinished work from nested attempts.
If another operation has already completed the triggering connection,
the outstanding incident connections still have to be finished.

**Locations**

- `src/pnr/route/RouteMoving.cpp:12243-12314` — held pass and reconnection.
- `src/pnr/route/RouteMoving.cpp:12343-12376` — source protection and
  unfinished work on a sink attempt.
- `src/pnr/route/RouteMoving.cpp:12401-12515` — feedback and input costs.
- `src/pnr/route/RouteMoving.cpp:13182-13189` — enclosing placement.
- `src/pnr/route/MovingRollback.h:148-174` — child requests and restart.
- `src/pnr/route/FinishDriverPlacement.h` — reusable output failures.

### 3.8.10. Search limits, rollback and routing completion

**Problem**

The router must bound both route discovery and the cost of trying
placements. It must also distinguish a failed local alternative from
a failed request and avoid leaving an unsuccessful trial visible to
the next candidate.

**Solution**

Placement trials, route expansion and elapsed time have different
limits.

- `MovingRollback::beginPlacement()` charges a reached placement before
  the router tries it. Restoring the placement does not refund that
  trial. A fixed-site routing operation or the selected driver's own
  retrace is not another relocation trial.
- Each nested move has its own placement counter. It saves changes in
  the enclosing checkpoint as well, but does not consume the parent's
  remaining placement trials. A restart with child moves resets the
  placement count. Only the outer move renews the connection deadline.
- `TrunkScanWork` provides separate free and occupied allowances, each
  initially `16 * moving_trace_budget`. The search deducts actual work
  used. When a completed enclosing route holds the driver in place,
  the free scan gets half of `moving_trace_budget` and the occupied
  scan gets twice `initial_moving_placement_states`. The Landings at
  that sink share these limits even when the enclosing call chooses
  the next sink position.
- When the second pass can also move the sink, a driver slot that
  needs an occupied Takeoff or Landing can spend at most
  `moving_trace_budget` states on occupied retracing. Later slots
  share the remaining states. A free Landing alone does not guarantee
  that the driver can use its chosen Takeoff.
- An occupied Landing for a new placement needs work for the occupied
  retrace. Fixed drivers, already selected placements and independent
  probes can use their own allowances. With no retrace work, a direct
  free JUMP may still be checked against the packed placement.

For an occupied Landing, the short placement probe has a work limit
of 32 and a depth limit of three. The third level lets the search
follow two JUMPs through an occupied Landing JOINT. When the placement
is not fixed but fixed Takeoffs are available, the router skips this
probe.

When the Landing is occupied, the short scan and the first full-depth
scan prefer new driver positions with a free Takeoff and free input
Landings. A direct Takeoff into the selected Landing DST stays eligible
because one transit route can own both ends of that JUMP. Check other
sink entries before spending placement trials on sites that need a
separate Takeoff or input replacement. Otherwise several
nearby positions can exhaust the trials before a longer route with a
free Takeoff reaches a usable site.

If a replacement fails while the driver search can continue with child
moves enabled, keep trying free inputs first at each entry. Within the
same depth, retry skipped positions that need another replacement before
moving to a different entry. Regression 8.208 reaches a nearby slot this
way after the previous slot's replacement failed.

For a fixed placement, a failed Landing replacement rules out that cut.
Try other Landings that need one owner to move first. When an enclosing
move holds the sink and the placement fits the short search depth, check
short combined replacements before deepening the single-owner search.
Regression 8.56 checks that a single-owner
route wins for a longer placement. In 8.100 the shorter combined route
also leaves a path for the feedback connection.

When the initial route needs both an occupied Takeoff and a separate
occupied Landing, a fixed driver can sometimes avoid displacing
another route at its Takeoff by taking a longer path to the sink's
occupied incoming JUMP. After a cut fails, when trying a free Takeoff,
allow the same 32 Tiles of overshoot as for a free feedback return.
This changes the bounds of the existing search. Its STEP depths,
placement trials and state budget stay the same.

Skipping an occupied Takeoff, an input replacement or a more distant
position keeps the final scan eligible even if the earlier scan exhausted
its paths. The final scan can use the remaining work to prove the combined
replacements. Fixed driver checks and retracing an already selected
position still check both ends directly.
[Regression 8.126](../src/tests/routing/8.126_moving_tries_free_driver_input_before_transit_replacement.md)
checks each preference and the cases where both replacements are necessary.

The first deeper pass normally uses `full_search_states_per_hop`.
For a held Trunk input with neither a fixed placement nor fixed
Takeoffs, it uses `fixed_trace_budget` instead. A further pass can
use `moving_trace_budget`. The deeper passes remove the short probe's
depth limit, but the available scan work still limits the search.

The router checks cancellation before and during route searches and
again after reconnecting incident routes. A stack-room check precedes
the reached-position trial. Running out of work on one scan is not the
same as cancelling the routing stage.

The checkpoint records changes to placements, Tile occupancy and pins,
net routes, route storage, source retargeting and the active cut list.
A nested change must be recoverable both by the child and by the
enclosing move. Source retargeting matters because generated
passthroughs remain connected in the netlist after rollback.

A slot released by the parent may be free only until the parent
rejects a placement. Before adding a new passthrough, `firstFreeNeighbor()`
skips any matching Tile, element type and position saved by an active
Moving checkpoint. MUXF7 and MUXF8 can share a position number.
Existing endpoints move with their packed chain and can return to
their own slots. A new endpoint in a previously free slot keeps its
placement, so a later request can still use its logical connection.
[Regression 8.199](../src/tests/routing/8.199_moving_tries_original_lut_output.md)
checks both cases with two LUTs linked to the same MUXF7.

When a candidate fails, the router restores the saved state before
trying another placement. Restoring route storage can invalidate a
previous pointer into a route vector. The next attempt must look up
the live binding again.

If the held pass tries the sink from a generated output and reaches
no placement with a routed trigger, Moving Trunks tries the original
LUT output before recursively moving the driver's input sources.
If that output fails too, the generated output still gets its child
pass. When the held pass did reach a sink, the original output remains
the last alternative after the child pass.

The original driver must be a placed LUT with a mapped output.
The router checks every indexed net sharing the current physical source.
It refuses to switch if another nonempty branch or a
complete route depends on that source. A sole incomplete prefix of the
request can be released. The router then retargets the bindings,
clears the prepared endpoints and search state and retries as a Trunk.

The router checks the triggering connection again after reconnecting
the incident routes. For example, a nested sink move may have changed
a branch that was complete when the driver was packed. The router
cannot accept the move on the strength of that earlier result.

Even after the Trunk is installed, `repair.finish(true)` must succeed.
If Repair fails, the router restores the original checkpoint, clears
`source_moved` and returns failure. Only after Repair succeeds does
it add the displaced outputs to the caller's list of moved tasks,
without duplicating entries.

When reconnection fails, the router reports the unfinished input or
output and its reason where available. Unless the depth limit stopped
the search, a specific incident failure takes precedence over the
placement search's stopping reason. If the two reasons differ, the
rejection record keeps the placement reason as `search_stop`. This
distinguishes failure to reach a driver position from failure to
restore a connection at an otherwise legal position.

**Locations**

- `src/pnr/route/MovingRollback.h:35-57` — saved state and nesting.
- `src/pnr/route/MovingRollback.h:124-191` — trials and restart.
- `src/pnr/route/TrunkScanWork.h` — independent scan allowances.
- `src/pnr/route/RouteMoving.cpp:13462-13548` — trial and rejection.
- `src/pnr/route/RouteMoving.cpp:14380-14449` — held search limits.
- `src/pnr/route/RouteMoving.cpp:14569-14570` — work debit.
- `src/pnr/route/RouteMoving.cpp:15210-15221` — occupied scan limits.
- `src/pnr/route/RouteMoving.cpp:12154-12203` — original LUT output.
- `src/pnr/route/RouteMoving.cpp:12277-12309` — failure and restoration.
- `src/pnr/route/RouteMoving.cpp:12623-12636` — rejection reasons.
- `src/pnr/route/RouteMoving.cpp:12639-12649` — final Repair and reporting.
