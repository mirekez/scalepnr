#pragma once

#include "NodeMask.h"

namespace pnr
{

// Lease one typed node while its outgoing edges are being searched.
// Used by forward and reverse endpoint searches and local transit.
struct EndpointNodeLease
{
    NodeMask &occupied;
    int node;
    bool was_busy;
    bool active = true;

    // Reserve the node until this frame returns, preserving prior occupancy.
    // Called by fastSearchToTakeoffAnchor(), reverseFastSearchToAnchor(), routeBackwardToTakeoff(),
    // withEndpointPathLeases(), withTransitLeases() and localBackwardSearch().
    EndpointNodeLease(NodeMask &occupied, int node)
        : occupied(occupied), node(node), was_busy(occupied.testBit(node))
    {
        occupied.setBit(node);
    }

    EndpointNodeLease(const EndpointNodeLease &) = delete;
    EndpointNodeLease &operator=(const EndpointNodeLease &) = delete;

    // Expose the original occupancy while the caller validates a real route.
    // Called by the destructor and by fastSearchToTakeoffAnchor() at a reached endpoint.
    void release()
    {
        if (active && !was_busy)
            occupied.clearBit(node);
        active = false;
    }

    // Verify that a rejected fold left this lease in its original state.
    // Called by fastSearchToTakeoffAnchor() before resuming one or several node leases.
    bool available() const
    {
        return occupied.testBit(node) == was_busy;
    }

    // Restore the lease after all bits in the group have been checked.
    // Called by fastSearchToTakeoffAnchor() when its active path can continue.
    void restore()
    {
        occupied.setBit(node);
        active = true;
    }

    // Release only the lease added by this branch.
    // Called on scope exit in the forward, reverse and local searches.
    ~EndpointNodeLease()
    {
        release();
    }
};

} // namespace pnr
