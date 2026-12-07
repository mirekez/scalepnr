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
void case21();
void case22();
void case22TileVisits();
void case22AttemptBudget();
void case22Depth();
void case23();
void case24();
void case32();
void case33();
void case34();
void case35();
void case36();
void case37();
void case38();
void case39();
void case310();
void case311();
void case312();
void case41();
void case42();
void case43();
void case44();
void case45();
void case46();
void case47();
void case51();
void case70();
void case71();
void case72();
void case73();
void case74();
void case75();
void case76();
void case77();
void case711();
void case712();
void case713();
void case714();
void case715();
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
void case743();
void case744();
void case745();
void case746();
void case747();
void case748();
void case749();
void case81();
void case82();
void case83();
void case84();
void case85();
void case86();
void case88();
void case89();
void case810();
void case811();
void case812();
void case813();
void case814();
void case815();
void case816();
void case817();
void case818();
void case819();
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
        Test{"2.1_finish_to_local_also_preemption", case21},
        Test{"2.2_trace_forward", case22},
        Test{"2.2_trace_forward_tile_visits", case22TileVisits},
        Test{"2.2_trace_forward_attempt_budget", case22AttemptBudget},
        Test{"2.2_trace_forward_depth", case22Depth},
        Test{"2.3_trace_forward_moving_destination", case23},
        Test{"2.4_forward_skips_bridges_to_overshooting_landing", case24},
        Test{"3.2_grounding_via_local_relay", case32},
        Test{"3.3_endpoint_preemption_proof", case33},
        Test{"3.4_io_grounding", case34},
        Test{"3.5_grounding_checks_released_joint_lease", case35},
        Test{"3.6_grounding_rechecks_exact_arrival", case36},
        Test{"3.7_reverse_search_compact_grounding", case37},
        Test{"3.8_reverse_search_short_grounding", case38},
        Test{"3.9_forward_resumes_after_grounding_failure", case39},
        Test{"3.10_reverse_grounding_filters_short_arrivals", case310},
        Test{"3.11_grounding_preserves_later_approach", case311},
        Test{"3.12_reverse_grounding_checks_both_short_windows", case312},
        Test{"4.1_fixed_driver_takeoff", case41},
        Test{"4.2_driver_takeoff_preemption", case42},
        Test{"4.3_io_takeoff", case43},
        Test{"4.4_secondary_register_takeoff", case44},
        Test{"4.5_prepared_takeoff_local_ownership", case45},
        Test{"4.6_fixed_takeoff_skips_disconnected_anchors", case46},
        Test{"4.7_backward_index_resolves_each_physical_source", case47},
        Test{"5.1_prove_preemption_replacements", case51},
        Test{"7.0_moving_destination_find_branch", case70},
        Test{"7.1_moving_destination_find_place", case71},
        Test{"7.2_moving_destination_preempt_place", case72},
        Test{"7.3_moving_destination_fix_other_inputs", case73},
        Test{"7.4_moving_destination_to_io", case74},
        Test{"7.5_moving_preserves_deferred_fanout", case75},
        Test{"7.6_unattempted_fanout_at_placed_sink", case76},
        Test{"7.7_nested_trunk_displaced_fanout", case77},
        Test{"7.11_moving_prefers_nearby_branch", case711},
        Test{"7.12_moving_reports_rejected_destination", case712},
        Test{"7.13_moving_preserves_deadline_cancellation", case713},
        Test{"7.14_moving_checks_later_grounding_before_detour", case714},
        Test{"7.15_moving_branches_from_inter_tile_jump", case715},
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
        Test{"7.43_moving_joins_paired_grounding_from_retained_relay", case743},
        Test{"7.44_moving_checks_placed_fanout_source", case744},
        Test{"7.45_moving_backtracks_from_failed_grounding", case745},
        Test{"7.46_moving_tries_later_retained_takeoff", case746},
        Test{"7.47_moving_held_fanout_tries_later_driver_takeoff", case747},
        Test{"7.48_moving_rejects_overshooting_placement_path", case748},
        Test{"7.49_moving_prunes_paths_without_a_possible_sink", case749},
        Test{"8.1_moving_source_find_place_preemption", case81},
        Test{"8.2_moving_source_fix_inputs", case82},
        Test{"8.3_moving_trunks_move_grounding_preemption", case83},
        Test{"8.4_moving_trunks_keep_unbound_output", case84},
        Test{"8.5_moving_trunks_respect_grounding_reservations", case85},
        Test{"8.6_moving_trunks_find_typed_only_grounding", case86},
        Test{"8.8_nested_trunk_allows_parent_retry", case88},
        Test{"8.9_moving_trunks_preserve_candidate_const_grounding", case89},
        Test{"8.10_recursive_input_reuses_active_driver", case810},
        Test{"8.11_moving_uses_takeoff_freed_by_driver_move", case811},
        Test{"8.12_moving_cuts_transit_of_detached_input", case812},
        Test{"8.13_moving_uses_ingress_freed_by_grounding", case813},
        Test{"8.14_moving_trunks_check_short_grounding_after_long_takeoff", case814},
        Test{"8.15_moving_trunks_check_typed_takeoff_return", case815},
        Test{"8.16_moving_trunks_try_takeoff_after_expensive_landing", case816},
        Test{"8.17_moving_trunks_prove_fixed_input_takeoff", case817},
        Test{"8.18_moving_trunks_retry_rejected_preemption", case818},
        Test{"8.19_moving_trunks_move_sink_after_rejected_grounding", case819},
        Test{"9.1_const_preemption_replacement", case91},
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
