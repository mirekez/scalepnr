#include "FastSearch.h"
#include "Tile.h"
#include "Crossbar.h"
#include "JumpEncoding.h"

#include <algorithm>
#include <array>
#include <cstdio>
#include <format>
#include <span>
#include <stdexcept>
#include <string_view>
#include <vector>

namespace {

constexpr int endpoint = 161;
constexpr fpga::Coord source{54, 68};
constexpr fpga::Coord sink{54, 59};
// Numeric LOCAL exits and source occupancy from the failed Basic attempt.
constexpr std::array local_exits{
    18, 22, 66, 98, 162, 194, 243, 248, 259, 260, 546, 738,
    818, 978, 1028, 1029, 3077, 3078, 3378, 3538, 3618, 3810, 3843, 3845};
constexpr std::array occupied_sources{
    160, 161, 192, 240, 241, 242, 248, 249,
    256, 257, 258, 262, 547, 3808, 3809, 3846};
// Controlled prior query: distinct DST exits deliberately disjoint from LOCAL.
// The real trace did not capture the earlier cache writer or its exit list.
constexpr std::array arrival_exits{fpga::jumpIndexForDelta(1, 0, 0),
                                   fpga::jumpIndexForDelta(-1, 0, 0)};

void require(bool condition, const char* message)
{
    if (!condition) throw std::runtime_error(message);
}

template <size_t N>
NodeMask mask(const std::array<int, N>& nodes)
{
    NodeMask result{};
    for (int node : nodes) result.setBit(node);
    return result;
}

NodeMask mask(const std::vector<uint16_t>& nodes)
{
    NodeMask result{};
    for (int node : nodes) result.setBit(node);
    return result;
}

struct Fixture {
    fpga::CBType cb;
    fpga::Tile tile{};

    // Give the two entry roles separate connectivity on the same Tile.
    // Called by snapshot(), collision() and directions().
    // Each SRC needs its own resolved JUMP and endpoint ID.
    Fixture()
    {
        cb.name = "abstract_matrix";
        cb.type_id = 0;
        cb.rememberNodeName(fpga::CB_NODE_LOCAL, endpoint, "drive_161");
        cb.rememberNodeName(fpga::CB_NODE_DST, endpoint, "arrival_161");
        cb.local_src[endpoint].nodes = mask(local_exits);
        cb.dst_src[endpoint].nodes = mask(arrival_exits);
        for (int src : local_exits) addExit(src);
        for (int src : arrival_exits) addExit(src);
        cb.rebuildOutgoingSrcs();
        tile.cb_type = tile.cb.type = &cb;
    }

    // Give one fixture SRC an anchor at its encoded displacement.
    // Used by the LOCAL and DST setup in Fixture.
    void addExit(int src)
    {
        cb.rememberNodeName(fpga::CB_NODE_SRC, src, std::format("exit_{}", src));
        cb.rememberNodeName(fpga::CB_NODE_DST, src, std::format("anchor_{}", src));
        cb.dst_by_src[src].push_back({fpga::jumpDeltaFromIndex(src),
                                      cb.type_id, uint16_t(src), {}, false});
    }

    // Record each attempted departure from a typed entry until the live search finishes.
    // Called by snapshot(), collision() and directions().
    std::vector<uint16_t> trace(fpga::CBNodeNameType role, fpga::Coord angle = sink - source)
    {
        std::vector<uint16_t> seen;
        pnr::visitAllForwardJoinNodes({&tile, role, endpoint}, angle, [&](fpga::CBNodeNameType kind, int node) {
            require(kind == fpga::CB_NODE_SRC, "unexpected internal node in direct topology");
            require(!cb.dst_by_src.get(node).empty(), "departure has no JUMP");
            seen.push_back(node);
            return false;
        }, [] { return false; });
        return seen;
    }
};

// Check that applying the recorded leases removes exactly one reachable SRC.
// Called by main() in snapshot mode.
void snapshot()
{
    Fixture fixture;
    const auto all = fixture.trace(fpga::CB_NODE_LOCAL);
    require(all.size() == local_exits.size() && mask(all) == mask(local_exits),
            "LOCAL search lost or duplicated reachable exits");
    fixture.tile.cb.src_busy.nodes = mask(occupied_sources);
    require(fixture.tile.cb.src_deadend.nodes == NodeMask{}, "snapshot has a deadend");
    const auto available = fixture.trace(fpga::CB_NODE_LOCAL);
    require(available.size() == 23 && mask(available) == (mask(local_exits) & ~mask(std::array{248})),
            "live LOCAL search must skip only the occupied exit 248");
    fixture.tile.cb.src_busy.nodes = {};
    const auto arrivals = fixture.trace(fpga::CB_NODE_DST);
    require(arrivals.size() == arrival_exits.size() && mask(arrivals) == mask(arrival_exits),
            "DST search does not have the intended separate topology");
    require((mask(local_exits) & mask(arrival_exits)) == NodeMask{},
            "LOCAL and DST exits must be disjoint");
}

// Check that switching roles on the same node ID preserves each departure sequence.
// Called by main() in dst_first and local_first modes.
void collision(bool dst_first)
{
    Fixture control_local, control_dst, shared;
    const auto expected_local = control_local.trace(fpga::CB_NODE_LOCAL);
    const auto expected_dst = control_dst.trace(fpga::CB_NODE_DST);
    const auto first_role = dst_first ? fpga::CB_NODE_DST : fpga::CB_NODE_LOCAL;
    const auto second_role = dst_first ? fpga::CB_NODE_LOCAL : fpga::CB_NODE_DST;
    const auto& expected_first = dst_first ? expected_dst : expected_local;
    const auto& expected_second = dst_first ? expected_local : expected_dst;
    require(shared.trace(first_role) == expected_first, "first search differs from its control");
    require(shared.trace(second_role) == expected_second, "search reused another role's exits");
    require(shared.trace(first_role) == expected_first, "second search changed the first role's order");
}

// Compare actual callbacks against the fixture IDs sorted by offset rank and lane.
// Called by main() in directions mode.
// The callback order depends on both the heading and the entry role for each search.
void directions()
{
    Fixture fixture;
    require(fixture.trace(fpga::CB_NODE_DST, {7, 0}) != fixture.trace(fpga::CB_NODE_DST, {-7, 0}),
            "direction sweep needs a topology with direction-dependent ordering");
    for (int sweep = 0; sweep < 2; ++sweep) {
        for (int x = -7; x <= 7; ++x) for (int y = -7; y <= 7; ++y) {
            const fpga::Coord delta{sweep ? -x : x, sweep ? -y : y};
            const auto& ranks = fpga::CBType::orderedJumpIds(delta).src_ranks;
            for (auto role : {fpga::CB_NODE_DST, fpga::CB_NODE_LOCAL}) {
                const std::span<const int> exits = role == fpga::CB_NODE_LOCAL
                    ? std::span<const int>(local_exits) : std::span<const int>(arrival_exits);
                std::vector<uint16_t> expected(exits.begin(), exits.end());
                std::ranges::sort(expected, {}, [&](int src) {
                    return std::pair{ranks[src / 16], src % 16};
                });
                require(fixture.trace(role, delta) == expected, "search mixed entry roles or directions");
            }
        }
    }
}

} // namespace

int main(int argc, char** argv)
{
    try {
        require(argc == 2, "expected snapshot, dst_first, local_first or directions");
        const std::string_view mode = argv[1];
        if (mode == "snapshot") snapshot();
        else if (mode == "dst_first") collision(true);
        else if (mode == "local_first") collision(false);
        else if (mode == "directions") directions();
        else throw std::runtime_error("unknown test case");
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "source order regression: %s\n", error.what());
        return 1;
    }
}
