# moving_forward_memory

Bound stack and temporary memory during deep recursive placement tracing.

## Fixture

A cyclic grid provides many distinct numeric DST arrivals.
A legal transit may revisit a Tile through a different free DST.
The first attempt starts at one driver LOCAL.
The placement callback counts probes and rejects each candidate.
The child restricts its address-space growth to 48 MiB.
The broad trace receives a ceiling of 16,384 expansions.
The fixture starts with empty routing leases.

## Checks

Require at least ten thousand placement probes before cancellation.
Require the expansion ceiling to stop the trace inside its search-root timer.
Require failed-state storage to stay within the number of Tile arrivals.
Keep probes within actual expansions and expansions within the ceiling.
Check that the source and sink leases retain their original masks.
Repeat on fresh mutable Tile state with an allowance of 128 expansions.
Require the smaller trace to exhaust its expansion allowance.
Audit SRC, DST, JOINT, and LOCAL leases after both searches.

## History

Added a child address-space limit to expose retained-path storage growth.
The broad stress case now reaches the state ceiling before a fatal elapsed-time limit.
The 128-expansion case still checks state-limit cancellation directly.
