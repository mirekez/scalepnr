#include "Mesh.h"

#include <algorithm>
#include <array>

namespace routing_engines
{
void case11();
void case12();
void case12Detour();
void case12RootTimeout();
void case13();
void case14();
void case21();
void case22();
void case22TileVisits();
void case22AttemptBudget();
void case23();
void case24();
void case31();
void case32();
void case33();
void case34();
void case41();
void case42();
void case43();
void case44();
void case45();
void case46();
void case47();
void case51();
void case52();
void case53();
void case54();
void case55();
void case57();
void case58();
void case61();
void case61DisconnectedNearby();
void case62();
void case62LastPhysicalHop();
void case53RetainedIsland();
void case54RetainedTerminal();
void case62SharedRetainedAllowance();
void case62DirectRetainedJoin();
void case62OpenLanding();
void case70();
void case71();
void case72();
void case73();
void case74();
void case75();
void case76();
void case77();
void case78();
void case79();
void case710();
void case711();
void case712();
void case713();
void case714();
void case715();
void case716();
void case717();
void case718();
void case719();
void case720();
void case721();
void case722();
void case723();
void case724();
void case725();
void case726();
void case727();
void case728();
void case729();
void case730();
void case731();
void case732();
void case733();
void case734();
void case735();
void case736();
void case737();
void case738();
void case739();
void case740();
void case741();
void case742();
void case81();
void case82();
void case83();
void case84();
void case85();
void case86();
void case87();
void case88();
void case89();
void case810();
void case811();
void case812();
void case813();
void case91();
void case92();
void case101();
void case111();

} // namespace routing_engines

// Dispatch the named fixture for the routing engines.
// Called by the grounding_preemption executable's routing_engine mode.
void runRoutingEngineRegression(std::string_view name)
{
    using namespace routing_engines;
    struct Test
    {
        std::string_view name;
        void (*run)();
    };

    static constexpr std::array cases{
        Test{"1.1_start_from_local_also_preemption", case11},
        Test{"1.2_trace_backward", case12},
        Test{"1.2_trace_backward_detour", case12Detour},
        Test{"1.2_trace_backward_root_timeout", case12RootTimeout},
        Test{"1.3_trace_backward_moving_source", case13},
        Test{"1.4_trace_docking_5x5", case14},
        Test{"2.1_finish_to_local_also_preemption", case21},
        Test{"2.2_trace_forward", case22},
        Test{"2.2_trace_forward_tile_visits", case22TileVisits},
        Test{"2.2_trace_forward_attempt_budget", case22AttemptBudget},
        Test{"2.3_trace_forward_moving_destination", case23},
        Test{"2.4_trace_forward_docking_5x5", case24},
        Test{"3.1_start_grounding_within_five", case31},
        Test{"3.2_grounding_via_local_relay", case32},
        Test{"3.3_endpoint_preemption_proof", case33},
        Test{"3.4_io_grounding", case34},
        Test{"4.1_fixed_driver_takeoff", case41},
        Test{"4.2_docking_driver_preemption", case42},
        Test{"4.3_docking_driver_io", case43},
        Test{"4.4_secondary_register_takeoff", case44},
        Test{"4.5_prepared_takeoff_local_ownership", case45},
        Test{"4.6_fixed_takeoff_skips_disconnected_anchors", case46},
        Test{"4.7_backward_index_resolves_each_physical_source", case47},
        Test{"5.1_repair_after_cut", case51},
        Test{"5.2_join_retained_fragment", case52},
        Test{"5.3_failed_repair_preserves_other_bus_drivers", case53},
        Test{"5.4_repair_deadline_identifies_cut_connection", case54},
        Test{"5.5_gap_indexes_active_tile_claims", case55},
        Test{"5.7_repair_restarts_after_success", case57},
        Test{"5.8_repair_defers_external_moving_restart", case58},
        Test{"6.1_close_nearby_gap", case61},
        Test{"6.1_repair_skips_disconnected_nearby_arrivals", case61DisconnectedNearby},
        Test{"6.2_finish_retained_gap", case62},
        Test{"6.2_repair_last_physical_hop", case62LastPhysicalHop},
        Test{"5.3_repair_retained_island", case53RetainedIsland},
        Test{"5.4_repair_retained_terminal", case54RetainedTerminal},
        Test{"6.2_repair_shared_state_allowance", case62SharedRetainedAllowance},
        Test{"6.2_repair_direct_retained_join", case62DirectRetainedJoin},
        Test{"6.2_repair_open_landing", case62OpenLanding},
        Test{"7.0_moving_destination_find_branch", case70},
        Test{"7.1_moving_destination_find_place", case71},
        Test{"7.2_moving_destination_preempt_place", case72},
        Test{"7.3_moving_destination_fix_other_inputs", case73},
        Test{"7.4_moving_destination_to_io", case74},
        Test{"7.5_moving_preserves_deferred_fanout", case75},
        Test{"7.6_unattempted_fanout_at_placed_sink", case76},
        Test{"7.7_nested_trunk_displaced_fanout", case77},
        Test{"7.8_restore_takeoff_after_failed_repair", case78},
        Test{"7.9_pending_generic_before_sibling", case79},
        Test{"7.10_watchdog_after_moving_requeue", case710},
        Test{"7.11_moving_prefers_nearby_branch", case711},
        Test{"7.12_moving_reports_rejected_destination", case712},
        Test{"7.13_moving_preserves_deadline_cancellation", case713},
        Test{"7.14_moving_checks_later_grounding_before_detour", case714},
        Test{"7.15_moving_branches_from_inter_tile_jump", case715},
        Test{"7.16_start_fanouts_from_retained_trunks", case716},
        Test{"7.17_moving_checks_single_anchor_exits", case717},
        Test{"7.18_moving_rechecks_takeoff_after_packing", case718},
        Test{"7.19_moving_bounds_output_probe_before_relocation", case719},
        Test{"7.20_moving_validates_retained_prefix_once", case720},
        Test{"7.21_moving_keeps_driver_probe_after_retained_limit", case721},
        Test{"7.22_moving_retries_from_original_branch", case722},
        Test{"7.23_moving_checks_input_through_physical_net", case723},
        Test{"7.24_moving_retries_after_displaced_output", case724},
        Test{"7.25_moving_claims_typed_grounding_arrival", case725},
        Test{"7.26_moving_recovers_placed_fanout", case726},
        Test{"7.27_moving_recovers_displaced_output_in_place", case727},
        Test{"7.28_moving_preserves_candidate_const_grounding", case728},
        Test{"7.29_moving_recovers_placed_generic", case729},
        Test{"7.30_moving_grounds_occupied_takeoff_before_detour", case730},
        Test{"7.31_moving_recovers_blocked_adapter_takeoff", case731},
        Test{"7.32_moving_scheduler_recovers_placed_fanout", case732},
        Test{"7.33_moving_traces_driver_to_held_sink", case733},
        Test{"7.34_moving_checks_short_held_sink_detours", case734},
        Test{"7.35_moving_rechecks_occupied_endpoints_backward", case735},
        Test{"7.36_moving_relocates_driver_after_sink_exhaustion", case736},
        Test{"7.37_moving_follows_occupied_takeoff_to_later_sink", case737},
        Test{"7.38_moving_checks_occupied_takeoffs_before_deep_trace", case738},
        Test{"7.39_moving_rejoins_retained_branch_through_typed_grounding", case739},
        Test{"7.40_moving_rejoins_retained_generic_trunk", case740},
        Test{"7.41_moving_skips_disconnected_retained_grounding", case741},
        Test{"7.42_moving_preserves_requester_grounding_joint", case742},
        Test{"8.1_moving_source_find_place_preemption", case81},
        Test{"8.2_moving_source_fix_inputs", case82},
        Test{"8.3_moving_trunks_move_grounding_preemption", case83},
        Test{"8.4_moving_trunks_keep_unbound_output", case84},
        Test{"8.5_moving_trunks_respect_grounding_reservations", case85},
        Test{"8.6_moving_trunks_find_typed_only_grounding", case86},
        Test{"8.7_moving_trunks_bounds_fixed_forward_probe", case87},
        Test{"8.8_nested_trunk_allows_parent_retry", case88},
        Test{"8.9_moving_trunks_preserve_candidate_const_grounding", case89},
        Test{"8.10_recursive_input_reuses_active_driver", case810},
        Test{"8.11_moving_uses_takeoff_freed_by_driver_move", case811},
        Test{"8.12_moving_cuts_transit_of_detached_input", case812},
        Test{"8.13_moving_uses_ingress_freed_by_grounding", case813},
        Test{"9.1_const_repair_during_preemption", case91},
        Test{"9.2_transit_preserves_pending_const", case92},
        Test{"10.1_const_competing_local_paths", case101},
        Test{"11.1_clock_repair_batches_released_branches", case111},
    };
    const auto entry = std::ranges::find(cases, name, &Test::name);
    require(entry != cases.end(), "unknown routing engine regression");
    entry->run();
}
// Dispatch exactly one numbered routing regression by matching its CTest name.
// Called by the grounding_preemption executable's routing_engine mode.
