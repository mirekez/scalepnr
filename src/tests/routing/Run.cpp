#include "Mesh.h"
#include "on_return.h"
#include "MovingLimits.h"

#include <algorithm>
#include <array>

namespace routing_engines
{
void case11();
void case12();
void case12BlockedAnchorWork();
void case12BridgeDepth();
void case12UnusableIngress();
void case12Detour();
void case12AnchorPlacementTimer();
void case12RootTimeout();
void case13();
void case14();
void case15();
void case16();
void case21();
void case22();
void case22TileVisits();
void case22AttemptBudget();
void case22Depth();
void case23();
void case23AnchorPlacementTimer();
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
void case313();
void case314();
void case315();
void case316();
void case317();
void case318();
void case319();
void case320();
void case321();
void case322();
void case323();
void case324();
void case41();
void case42();
void case43();
void case44();
void case45();
void case46();
void case47();
void case48();
void case49();
void case410();
void case411();
void case412();
void case413();
void case414();
void case415();
void case51();
void case52();
void case53();
void case54();
void case55();
void case56();
void case57();
void case58();
void case59();
void case510();
void case511();
void case512();
void case513();
void case514();
void case515();
void case516();
void case517();
void case518();
void case519();
void case520();
void case521();
void case522();
void case523();
void case524();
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
void case750();
void case751();
void case752();
void case753();
void case754();
void case755();
void case756();
void case757();
void case758();
void case759();
void case760();
void case761();
void case762();
void case763();
void case764();
void case765();
void case766();
void case767();
void case768();
void case769();
void case770();
void case771();
void case772();
void case773();
void case774();
void case775();
void case776();
void case777();
void case778();
void case779();
void case780();
void case781();
void case782();
void case783();
void case784();
void case785();
void case786();
void case787();
void case788();
void case789();
void case790();
void case791();
void case792();
void case793();
void case794();
void case795();
void case796();
void case797();
void case798();
void case799();
void case7100();
void case7101();
void case7102();
void case7103();
void case7104();
void case7105();
void case7106();
void case7107();
void case7108();
void case7109();
void case7110();
void case7111();
void case7110OccupiedTakeoff();
void case7112();
void case7113();
void case7114();
void case7115();
void case7116();
void case7117();
void case7118();
void case7119();
void case7120();
void case7121();
void case7122();
void case7123();
void case7124();
void case7125();
void case7126();
void case7127();
void case7128();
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
void case820();
void case821();
void case822();
void case823();
void case824();
void case825();
void case826();
void case827();
void case828();
void case829();
void case830();
void case831();
void case832();
void case833();
void case834();
void case835();
void case836();
void case837();
void case838();
void case839();
void case840();
void case841();
void case842();
void case843();
void case844();
void case845();
void case846();
void case847();
void case848();
void case849();
void case850();
void case851();
void case852();
void case853();
void case854();
void case855();
void case856();
void case857();
void case858();
void case859();
void case860();
void case861();
void case862();
void case863();
void case864();
void case865();
void case866();
void case867();
void case868();
void case869();
void case870();
void case871();
void case872();
void case873();
void case874();
void case875();
void case876();
void case877();
void case878();
void case879();
void case880();
void case881();
void case882();
void case883();
void case884();
void case885();
void case886();
void case887();
void case888();
void case889();
void case890();
void case891();
void case892();
void case893();
void case894();
void case895();
void case896();
void case897();
void case898();
void case899();
void case8101();
void case8102();
void case8103();
void case8104();
void case8105();
void case8106();
void case8107();
void case8108();
void case8109();
void case8110();
void case8111();
void case8112();
void case8113();
void case8114();
void case8115();
void case8116();
void case8117();
void case8118();
void case8119();
void case8120();
void case8121();
void case8122();
void case8123();
void case8124();
void case8125();
void case8126();
void case8127();
void case8128();
void case8129();
void case8130();
void case8131();
void case8132();
void case8133();
void case8134();
void case8135();
void case8136();
void case8137();
void case8138();
void case8139();
void case8140();
void case8141();
void case8142();
void case8143();
void case8144();
void case8145();
void case8146();
void case8147();
void case8148();
void case8149();
void case8150();
void case8151();
void case8152();
void case8153();
void case8154();
void case8155();
void case8156();
void case8157();
void case8158();
void case8159();
void case8160();
void case8161();
void case8162();
void case8163();
void case8164();
void case8165();
void case8166();
void case8167();
void case8168();
void case8169();
void case8170();
void case8171();
void case8172();
void case8173();
void case8174();
void case8175();
void case8176();
void case8177();
void case8178();
void case8179();
void case8180();
void case8181();
void case8182();
void case8183();
void case8184();
void case8185();
void case8186();
void case8187();
void case8188();
void case8189();
void case8190();
void case8191();
void case8192();
void case8193();
void case8194();
void case8195();
void case8196();
void case8197();
void case8198();
void case8199();
void case8200();
void case8201();
void case8202();
void case8203();
void case8204();
void case8205();
void case8206();
void case8207();
void case8208();
void case8209();
void case8210();
void case8100();
void case91();
void case92();
void case101();
void case111();
void case121();

} // namespace routing_engines

// Dispatch the named fixture for the routing engines.
// Called by the landing_preemption executable's routing_engine mode.
// Run a named regression with production limits and any explicitly requested capture geometry.
// Called by the landing_preemption executable's routing_engine mode.
void runRoutingEngineRegression(std::string_view name)
{
    using namespace routing_engines;
    // Use the captured overshoot when a wider route would bypass the move under test.
    enum class Bounds { production, five_and_seven, twelve };
    struct Test
    {
        std::string_view name;
        void (*run)();
        Bounds bounds = Bounds::production;
    };

    static constexpr std::array cases{
        Test{"1.1_start_from_local_also_preemption", case11},
        Test{"1.2_trace_backward", case12},
        Test{"1.2_trace_backward_blocked_anchor_work", case12BlockedAnchorWork},
        Test{"1.2_trace_backward_bridge_depth", case12BridgeDepth},
        Test{"1.2_trace_backward_skips_unusable_ingress", case12UnusableIngress},
        Test{"1.2_trace_backward_detour", case12Detour},
        Test{"1.2_trace_backward_anchor_placement_timer", case12AnchorPlacementTimer},
        Test{"1.2_trace_backward_root_timeout", case12RootTimeout},
        Test{"1.3_trace_backward_moving_source", case13},
        Test{"1.4_backward_joint_stack_limit", case14},
        Test{"1.5_backward_trace_preserves_stack", case15},
        Test{"1.6_backward_restores_path_before_retry", case16},
        Test{"2.1_finish_to_local_also_preemption", case21},
        Test{"2.2_trace_forward", case22},
        Test{"2.2_trace_forward_tile_visits", case22TileVisits},
        Test{"2.2_trace_forward_attempt_budget", case22AttemptBudget},
        Test{"2.2_trace_forward_depth", case22Depth},
        Test{"2.3_trace_forward_moving_destination", case23},
        Test{"2.3_trace_forward_anchor_placement_timer", case23AnchorPlacementTimer},
        Test{"2.4_forward_skips_bridges_to_overshooting_anchor", case24},
        Test{"3.2_landing_via_local_relay", case32},
        Test{"3.3_endpoint_preemption_proof", case33},
        Test{"3.4_io_landing", case34},
        Test{"3.5_landing_checks_released_joint_lease", case35},
        Test{"3.6_landing_rechecks_exact_arrival", case36},
        Test{"3.7_reverse_search_compact_landing", case37},
        Test{"3.8_reverse_search_short_landing", case38},
        Test{"3.9_forward_resumes_after_landing_failure", case39},
        Test{"3.10_reverse_landing_filters_short_arrivals", case310},
        Test{"3.11_landing_preserves_later_approach", case311},
        Test{"3.12_reverse_landing_checks_both_short_windows", case312},
        Test{"3.13_reverse_landing_through_local_transit", case313},
        Test{"3.14_replacement_skips_equivalent_joint_chains", case314},
        Test{"3.15_replacement_rejects_unreachable_local_arrival", case315, Bounds::five_and_seven},
        Test{"3.16_replacement_skips_refused_tile_reentry", case316},
        Test{"3.17_replacement_preserves_siblings", case317},
        Test{"3.18_replacement_keeps_last_arrival", case318, Bounds::five_and_seven},
        Test{"3.19_replacement_skips_geometrically_unreachable_origins", case319},
        Test{"3.20_reverse_landing_keeps_sink_window", case320, Bounds::five_and_seven},
        Test{"3.21_forward_checks_direct_landing_after_reverse_probe", case321},
        Test{"3.22_reverse_landing_checks_each_last_arrival_once", case322},
        Test{"3.23_landing_skips_equivalent_departure_bridges", case323},
        Test{"3.24_local_search_shares_step_depth", case324},
        Test{"4.1_fixed_driver_takeoff", case41},
        Test{"4.2_driver_takeoff_preemption", case42},
        Test{"4.3_io_takeoff", case43},
        Test{"4.4_secondary_register_takeoff", case44},
        Test{"4.5_prepared_takeoff_local_ownership", case45},
        Test{"4.6_fixed_takeoff_skips_disconnected_anchors", case46, Bounds::five_and_seven},
        Test{"4.7_backward_index_resolves_each_physical_source", case47},
        Test{"4.8_fixed_takeoff_follows_long_direct_jump", case48},
        Test{"4.9_fixed_takeoff_keeps_backward_hop_limit", case49},
        Test{"4.10_same_crossbar_takeoff_uses_distance_guide", case410},
        Test{"4.11_adjacent_takeoff_uses_distance_guide", case411},
        Test{"4.12_exact_takeoff_skips_unrelated_final_arrivals", case412},
        Test{"4.13_takeoff_stops_distance_guide_at_driver", case413},
        Test{"4.14_occupied_takeoff_skips_disconnected_first_arrivals", case414},
        Test{"4.15_takeoff_checks_final_jump_connectivity", case415},
        Test{"5.1_prove_preemption_replacements", case51},
        Test{"5.2_preemption_bounds_replacement_path_depth", case52},
        Test{"5.3_preemption_preserves_typed_first_jump", case53},
        Test{"5.4_preemption_retries_wider_retained_suffix", case54, Bounds::five_and_seven},
        Test{"5.5_fanout_checks_free_return_before_landing_cut", case55},
        Test{"5.6_fanout_limits_replacement_work", case56, Bounds::five_and_seven},
        Test{"5.7_fanout_returns_without_direct_landing", case57},
        Test{"5.8_fanout_bounds_replacement_guide_by_origin", case58},
        Test{"5.9_replacement_skips_blocked_bridged_exit", case59},
        Test{"5.10_basic_leaves_replacement_work_for_moving", case510, Bounds::five_and_seven},
        Test{"5.11_held_fanout_limits_replacement_work", case511, Bounds::five_and_seven},
        Test{"5.12_placed_moving_reconnection_limits_replacement_work", case512, Bounds::five_and_seven},
        Test{"5.13_fanout_shares_compact_landing_prefix", case513},
        Test{"5.14_replacement_shares_detour_from_cut", case514},
        Test{"5.15_fanout_shares_landing_work_between_branches", case515},
        Test{"5.16_fanout_bounds_work_at_disconnected_sink", case516, Bounds::five_and_seven},
        Test{"5.17_replacement_returns_from_last_arrival", case517},
        Test{"5.18_replacement_checks_remaining_jump_distance", case518},
        Test{"5.19_preemption_preserves_shared_trunk_tail", case519},
        Test{"5.20_preemption_rejoins_single_transit_tail", case520},
        Test{"5.21_preemption_keeps_tail_through_longer_return", case521},
        Test{"5.22_preemption_counts_retained_tail_visits", case522},
        Test{"5.23_replacement_rejects_isolated_sink_component", case523},
        Test{"5.24_replacement_rejects_isolated_retained_dst", case524},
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
        Test{"7.14_moving_checks_later_landing_before_detour", case714},
        Test{"7.15_moving_branches_from_inter_tile_jump", case715},
        Test{"7.17_moving_checks_single_anchor_exits", case717},
        Test{"7.18_moving_rechecks_takeoff_after_packing", case718},
        Test{"7.19_moving_bounds_output_probe_before_relocation", case719},
        Test{"7.20_moving_validates_retained_prefix_once", case720},
        Test{"7.21_moving_keeps_driver_probe_after_retained_limit", case721},
        Test{"7.22_moving_retries_from_original_branch", case722},
        Test{"7.23_moving_checks_input_through_physical_net", case723},
        Test{"7.24_moving_retries_after_displaced_output", case724},
        Test{"7.25_moving_claims_typed_landing_arrival", case725},
        Test{"7.26_moving_recovers_placed_fanout", case726},
        Test{"7.27_moving_recovers_displaced_output_in_place", case727},
        Test{"7.28_moving_preserves_candidate_const_landing", case728},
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
        Test{"7.39_moving_rejoins_retained_branch_through_typed_landing", case739},
        Test{"7.40_moving_rejoins_retained_generic_trunk", case740, Bounds::five_and_seven},
        Test{"7.41_moving_skips_disconnected_retained_landing", case741, Bounds::five_and_seven},
        Test{"7.42_moving_preserves_requester_landing_joint", case742},
        Test{"7.43_moving_joins_paired_landing_from_retained_relay", case743, Bounds::five_and_seven},
        Test{"7.44_moving_checks_placed_fanout_source", case744},
        Test{"7.45_moving_backtracks_from_failed_landing", case745},
        Test{"7.46_moving_tries_later_retained_takeoff", case746},
        Test{"7.47_moving_held_fanout_tries_later_driver_takeoff", case747},
        Test{"7.48_moving_rejects_overshooting_placement_path", case748, Bounds::five_and_seven},
        Test{"7.49_moving_prunes_paths_without_a_possible_sink", case749, Bounds::five_and_seven},
        Test{"7.50_moving_placement_tries_later_takeoff", case750},
        Test{"7.51_moving_remote_fanout_leaves_work_for_relocation", case751},
        Test{"7.52_moving_reuses_sibling_landing", case752},
        Test{"7.53_moving_checks_later_occupied_takeoff", case753},
        Test{"7.54_moving_keeps_bounds_when_retrying_old_heading", case754, Bounds::five_and_seven},
        Test{"7.55_moving_leases_typed_driver_takeoff", case755},
        Test{"7.56_moving_keeps_bounds_after_occupied_takeoff", case756, Bounds::five_and_seven},
        Test{"7.57_moving_checks_later_retained_placement_branch", case757},
        Test{"7.58_moving_shares_work_during_fixed_sink_retrace", case758},
        Test{"7.59_moving_prunes_anchors_outside_packing_extent", case759, Bounds::five_and_seven},
        Test{"7.60_moving_checks_short_placements_first", case760},
        Test{"7.61_moving_bounds_placed_retained_departures", case761},
        Test{"7.62_moving_grounds_held_sink_after_long_jump", case762, Bounds::five_and_seven},
        Test{"7.63_moving_rejects_foreign_prefix_arrival", case763},
        Test{"7.64_moving_shares_landing_between_branches", case764},
        Test{"7.65_moving_bounds_late_remote_retained_branch", case765},
        Test{"7.66_moving_grounds_from_shared_arrival", case766},
        Test{"7.67_moving_bounds_landing_before_remote_sink_move", case767},
        Test{"7.68_moving_nested_trunk_uses_occupied_landing", case768},
        Test{"7.69_moving_preserves_forward_work_for_driver_takeoff", case769},
        Test{"7.70_moving_keeps_occupied_takeoff_after_landing_limit", case770},
        Test{"7.71_moving_reserves_work_after_remote_retained_landing", case771},
        Test{"7.72_moving_starts_placement_near_old_sink", case772},
        Test{"7.73_moving_tries_driver_before_single_remote_reverse", case773},
        Test{"7.74_moving_traces_free_driver_before_landing_cut", case774},
        Test{"7.75_moving_input_probes_driver_at_held_sink", case775, Bounds::five_and_seven},
        Test{"7.76_moving_grounds_retained_branch_through_wider_detour", case776, Bounds::five_and_seven},
        Test{"7.77_moving_tries_nearby_return_before_same_crossbar", case777},
        Test{"7.78_moving_probes_wider_displaced_output", case778, Bounds::five_and_seven},
        Test{"7.79_moving_reconnects_nearby_input_with_short_landing", case779},
        Test{"7.80_moving_checks_wider_remote_retained_landing", case780, Bounds::five_and_seven},
        Test{"7.81_moving_checks_wider_fixed_input_before_preemption", case781, Bounds::five_and_seven},
        Test{"7.82_retained_landing_checks_later_predecessor", case782},
        Test{"7.83_retained_landing_checks_shallow_path_first", case783},
        Test{"7.84_retained_landing_skips_unrelated_final_arrivals", case784},
        Test{"7.85_moving_checks_wider_free_takeoff_arrivals", case785, Bounds::five_and_seven},
        Test{"7.86_moving_tries_driver_before_deep_crossbar_return", case786},
        Test{"7.87_moving_shares_placed_fanout_landing", case787, Bounds::five_and_seven},
        Test{"7.88_moving_checks_victim_landing_before_reverse_trace", case788},
        Test{"7.89_moving_bounds_remote_occupied_takeoffs", case789},
        Test{"7.90_retained_landing_stops_without_replacement_work", case790},
        Test{"7.91_moving_checks_nearby_driver_wider_takeoff_before_retained_scan", case791, Bounds::five_and_seven},
        Test{"7.92_moving_skips_occupied_takeoff_without_replacement_work", case792},
        Test{"7.93_moving_reconnects_nested_output_in_wider_corridor", case793, Bounds::five_and_seven},
        Test{"7.94_moving_skips_register_positions_without_landing", case794},
        Test{"7.95_moving_joins_retained_paired_landing_past_two_jumps", case795},
        Test{"7.96_moving_checks_mapped_arrivals_before_deep_partial_fanout", case796},
        Test{"7.97_moving_checks_wider_placed_takeoff_before_destination_move", case797, Bounds::five_and_seven},
        Test{"7.98_moving_checks_remote_driver_before_retained_scan", case798, Bounds::five_and_seven},
        Test{"7.99_moving_checks_shallow_moved_output_arrivals", case799, Bounds::five_and_seven},
        Test{"7.100_moving_checks_remote_fanout_takeoff_before_retained_trace", case7100},
        Test{"7.101_moving_bounds_pure_jump_landing", case7101, Bounds::five_and_seven},
        Test{"7.102_moving_checks_joint_input_landing", case7102},
        Test{"7.103_moving_replaces_held_local_landing", case7103},
        Test{"7.104_moving_replaces_held_remote_landing_joint", case7104},
        Test{"7.105_moving_traces_held_route_from_driver", case7105},
        Test{"7.106_moving_reconnects_held_remote_fanout_from_driver", case7106},
        Test{"7.107_moving_replaces_one_transit_jump_in_held_trunk", case7107},
        Test{"7.108_moving_refreshes_input_local_reservations", case7108},
        Test{"7.109_moving_replaces_typed_landing_jump", case7109},
        Test{"7.110_moving_preserves_checked_output_source", case7110},
        Test{"7.111_moving_input_preserves_held_takeoff", case7111},
        Test{"7.110_moving_checks_occupied_takeoff_continuation", case7110OccupiedTakeoff},
        Test{"7.112_moving_sink_restarts_placement_search", case7112},
        Test{"7.113_moving_returns_between_held_endpoints", case7113},
        Test{"7.114_moving_prefers_nearby_feedback", case7114},
        Test{"7.115_moving_returns_across_unplaceable_columns", case7115},
        Test{"7.116_moving_retries_sink_after_driver_input_failure", case7116},
        Test{"7.117_moving_bounds_direct_takeoff_replacements", case7117},
        Test{"7.118_fanout_keeps_resolved_source_tree", case7118},
        Test{"7.119_moving_keeps_work_for_deep_first_landing", case7119},
        Test{"7.120_moving_resolves_retained_branch_after_preemption", case7120},
        Test{"7.121_moving_saves_only_affected_branches", case7121},
        Test{"7.122_moving_preserves_protected_tree_in_place", case7122},
        Test{"7.123_moving_prefers_distant_input_group", case7123},
        Test{"7.124_moving_approaches_pending_output", case7124},
        Test{"7.125_moving_skips_disconnected_trigger_jump", case7125},
        Test{"7.126_moving_counts_connected_loads_before_following_a_driver", case7126},
        Test{"7.127_moving_reconnects_a_fanout_with_three_routed_inputs", case7127},
        Test{"7.128_moving_forward_active_route_overlap", case7128},
        Test{"8.1_moving_source_find_place_preemption", case81},
        Test{"8.2_moving_source_fix_inputs", case82},
        Test{"8.3_moving_trunks_move_landing_preemption", case83},
        Test{"8.4_moving_trunks_keep_unbound_output", case84},
        Test{"8.5_moving_trunks_respect_landing_reservations", case85},
        Test{"8.6_moving_trunks_find_typed_only_landing", case86},
        Test{"8.8_nested_trunk_allows_parent_retry", case88},
        Test{"8.9_moving_trunks_preserve_candidate_const_landing", case89},
        Test{"8.10_recursive_input_reuses_active_driver", case810},
        Test{"8.11_moving_uses_takeoff_freed_by_driver_move", case811},
        Test{"8.12_moving_cuts_transit_of_detached_input", case812},
        Test{"8.13_moving_uses_ingress_freed_by_landing", case813},
        Test{"8.14_moving_trunks_check_short_landing_after_long_takeoff", case814},
        Test{"8.15_moving_trunks_check_typed_takeoff_return", case815},
        Test{"8.16_moving_trunks_try_takeoff_after_expensive_anchor", case816},
        Test{"8.17_moving_trunks_prove_fixed_input_takeoff", case817},
        Test{"8.18_moving_trunks_retry_rejected_preemption", case818},
        Test{"8.19_moving_trunks_move_sink_after_rejected_landing", case819},
        Test{"8.20_moving_trunks_try_new_landing_after_rejected_driver_move", case820},
        Test{"8.21_moving_held_trunk_bounds_repeated_takeoffs", case821},
        Test{"8.22_moving_tries_placed_source_with_completed_tree", case822},
        Test{"8.23_moving_scans_landing_entries_before_deepening", case823, Bounds::five_and_seven},
        Test{"8.24_moving_grounds_occupied_takeoff_before_typed_chains", case824},
        Test{"8.25_moving_keeps_takeoff_bounds_through_landing", case825, Bounds::five_and_seven},
        Test{"8.26_moving_keeps_backward_bounds_when_retrying_old_heading", case826, Bounds::five_and_seven},
        Test{"8.27_moving_rejects_out_of_bounds_driver_placement", case827, Bounds::five_and_seven},
        Test{"8.28_moving_relocated_driver_tries_other_landing", case828},
        Test{"8.29_moving_retries_held_input_after_refused_preemption", case829},
        Test{"8.30_moving_places_driver_on_sink_crossbar", case830},
        Test{"8.31_moving_tries_next_driver_position_after_retrace_failure", case831},
        Test{"8.32_moving_remote_trunk_leaves_work_for_driver_move", case832},
        Test{"8.33_moving_finishes_nested_inputs_after_parent_retry", case833},
        Test{"8.34_moving_bounds_remote_nested_input_probe", case834, Bounds::five_and_seven},
        Test{"8.35_moving_trunks_share_scan_work_with_landing", case835},
        Test{"8.36_moving_trunks_reserve_landing_for_later_takeoffs", case836},
        Test{"8.37_moving_trunks_check_short_reverse_placement", case837},
        Test{"8.38_moving_keeps_other_bit_tile_registrations", case838},
        Test{"8.39_moving_held_route_retries_seven_tile_overshoot", case839, Bounds::five_and_seven},
        Test{"8.40_moving_trunks_bounds_local_landing", case840, Bounds::five_and_seven},
        Test{"8.41_moving_keeps_enclosing_trunk_sink", case841},
        Test{"8.42_moving_grounds_from_placed_driver_without_jump", case842},
        Test{"8.43_moving_shares_wide_work_across_landing_entries", case843, Bounds::five_and_seven},
        Test{"8.44_moving_limits_nearby_takeoff_attempts", case844, Bounds::five_and_seven},
        Test{"8.45_moving_grounds_in_another_sink_lane", case845},
        Test{"8.46_moving_checks_short_wide_takeoff_first", case846, Bounds::five_and_seven},
        Test{"8.47_moving_reuses_narrow_work_for_wider_takeoff", case847},
        Test{"8.48_moving_trunks_limit_placed_replacement_work", case848, Bounds::five_and_seven},
        Test{"8.49_moving_reconnects_displaced_basic_trunk", case849},
        Test{"8.50_moving_retries_occupied_endpoint_after_expensive_proof", case850, Bounds::five_and_seven},
        Test{"8.51_moving_checks_direct_takeoff_for_nearby_input", case851},
        Test{"8.52_moving_revalidates_direct_driver_placement_route", case852},
        Test{"8.53_moving_checks_three_jump_return_for_held_fanout", case853},
        Test{"8.54_moving_checks_direct_occupied_landing_takeoff", case854},
        Test{"8.55_moving_keeps_narrow_work_for_repacked_sink", case855},
        Test{"8.56_moving_checks_short_occupied_landing_placements", case856},
        Test{"8.57_moving_retries_takeoff_after_sink_repack_fails", case857},
        Test{"8.58_moving_checks_three_jump_return_for_held_trunk", case858, Bounds::five_and_seven},
        Test{"8.59_held_fanout_checks_later_landing_ingress", case859},
        Test{"8.60_moving_trunks_checks_short_backward_takeoff", case860, Bounds::five_and_seven},
        Test{"8.61_moving_input_checks_free_wider_takeoff", case861},
        Test{"8.62_placed_trunk_checks_occupied_landing", case862},
        Test{"8.63_moving_input_checks_free_takeoff_after_forward_failure", case863},
        Test{"8.64_moving_tries_free_sink_lane_before_occupied_landing", case864},
        Test{"8.65_moving_trunks_reconnects_held_input_in_wider_corridor", case865, Bounds::five_and_seven},
        Test{"8.66_moving_recognizes_rejected_typed_takeoff", case866},
        Test{"8.67_moving_input_checks_long_direct_takeoff", case867},
        Test{"8.68_moving_bounds_fixed_driver_route_refinement", case868},
        Test{"8.69_moving_bounds_wider_trunk_retry", case869, Bounds::five_and_seven},
        Test{"8.70_moving_checks_wider_occupied_landing_at_placed_driver", case870, Bounds::five_and_seven},
        Test{"8.71_moving_joins_short_placed_takeoff_arrivals", case871, Bounds::five_and_seven},
        Test{"8.72_moving_retries_suffix_outside_driver_corridor", case872, Bounds::five_and_seven},
        Test{"8.73_moving_checks_wider_first_arrival_for_placed_trunk", case873},
        Test{"8.74_moving_checks_placed_driver_before_deep_retained_trace", case874},
        Test{"8.75_moving_checks_wider_suffix_after_ordinary_takeoff", case875},
        Test{"8.76_moving_retraces_relocated_driver_before_preemption", case876, Bounds::five_and_seven},
        Test{"8.77_moving_relocates_driver_in_seven_tile_corridor", case877},
        Test{"8.78_moving_checks_shallow_driver_placements_at_each_depth", case878, Bounds::five_and_seven},
        Test{"8.79_moving_reuses_declined_takeoff_previews", case879},
        Test{"8.80_moving_reconnects_held_fanout_through_paired_landing", case880},
        Test{"8.81_moving_checks_paired_landing_for_held_input_trunk", case881},
        Test{"8.82_moving_checks_wider_remote_trunk_after_forward_trace", case882, Bounds::five_and_seven},
        Test{"8.83_moving_checks_wider_paired_landing_for_held_input", case883},
        Test{"8.84_moving_reconnects_held_fanout_through_transit_joint", case884},
        Test{"8.85_recursive_moving_performance", case885},
        Test{"8.86_moving_retraces_captured_displaced_fanout", case886},
        Test{"8.87_moving_replays_fixed_driver_retrace", case887},
        Test{"8.88_moving_replays_recursive_relocation", case888, Bounds::five_and_seven},
        Test{"8.89_moving_replays_blocked_sibling_landing", case889, Bounds::five_and_seven},
        Test{"8.90_moving_proves_captured_shared_takeoff_replacements", case890},
        Test{"8.91_moving_retraces_short_occupied_landing", case891},
        Test{"8.92_very_high_fanout_driver_moving_reroute_must_be_successful", case892},
        Test{"8.93_moving_retraces_two_occupied_endpoints", case893},
        Test{"8.94_moving_skips_exhausted_occupied_placements", case894, Bounds::twelve},
        Test{"8.95_moving_joins_remote_wider_first_arrival", case895, Bounds::five_and_seven},
        Test{"8.96_moving_finishes_stencil_held_input", case896},
        Test{"8.97_moving_replays_fixed_driver_budget", case897},
        Test{"8.98_moving_replays_shared_fanout_preemption", case898},
        Test{"8.99_moving_preserves_checked_feedback_source", case899},
        Test{"8.101_moving_limits_input_landing_replacements", case8101, Bounds::five_and_seven},
        Test{"8.102_moving_retries_driver_with_retained_input", case8102},
        Test{"8.103_moving_prefers_nearby_free_input_landings", case8103},
        Test{"8.104_moving_prioritizes_nearby_fanout_inputs", case8104},
        Test{"8.105_moving_reconnects_displaced_fanout_at_fixed_endpoints", case8105},
        Test{"8.106_moving_preserves_enclosing_driver_inputs", case8106},
        Test{"8.107_moving_reconnects_feedback_in_enclosing_move", case8107},
        Test{"8.108_moving_preserves_high_fanout_sink_at_occupied_landing", case8108},
        Test{"8.109_moving_checks_held_driver_inputs_first", case8109},
        Test{"8.110_moving_preserves_single_routed_output_at_occupied_landing", case8110},
        Test{"8.111_moving_checks_constrained_input_landings_first", case8111},
        Test{"8.112_moving_preserves_fanout_input_order", case8112},
        Test{"8.113_moving_reconnects_held_outputs_before_displacing_drivers", case8113},
        Test{"8.114_moving_preserves_packed_input_driver", case8114},
        Test{"8.115_moving_preserves_high_fanout_input_driver", case8115},
        Test{"8.116_moving_retains_driver_of_held_input", case8116},
        Test{"8.117_moving_tries_another_landing_after_takeoff_refusal", case8117},
        Test{"8.118_moving_checks_dedicated_input_source", case8118},
        Test{"8.119_moving_reopens_admitted_driver_lane", case8119},
        Test{"8.120_moving_preserves_completed_output_to_held_sink", case8120},
        Test{"8.121_moving_tries_another_position_before_displacing_large_tree", case8121},
        Test{"8.122_moving_centers_sink_search_toward_held_driver", case8122},
        Test{"8.123_moving_prefers_driver_near_held_input", case8123},
        Test{"8.124_moving_keeps_feedback_driver_tree", case8124},
        Test{"8.125_moving_stops_exhausted_landing_scan", case8125},
        Test{"8.126_moving_tries_free_driver_input_before_transit_replacement", case8126},
        Test{"8.127_moving_bounds_free_scan_at_held_sink", case8127},
        Test{"8.128_moving_stops_after_both_retraces_exhaust", case8128},
        Test{"8.129_moving_reopens_released_sink_landing", case8129},
        Test{"8.130_moving_keeps_nested_takeoff_work", case8130},
        Test{"8.131_moving_rechecks_driver_input_blockers", case8131},
        Test{"8.132_moving_revalidates_free_driver_path", case8132},
        Test{"8.133_moving_finishes_last_driver_placement", case8133},
        Test{"8.134_moving_finishes_displaced_fanout_at_held_sink", case8134},
        Test{"8.135_moving_retries_distant_trunk_input", case8135},
        Test{"8.136_moving_accepts_reconnected_feedback_sink", case8136},
        Test{"8.137_moving_preserves_inputs_of_local_trunk_driver", case8137},
        Test{"8.138_moving_preserves_single_input_for_nearby_trunk", case8138},
        Test{"8.139_moving_routes_remote_held_input", case8139},
        Test{"8.140_moving_traces_from_driver_after_landing_refusal", case8140},
        Test{"8.141_moving_preserves_eight_branches_before_retrying_sink", case8141, Bounds::twelve},
        Test{"8.142_moving_keeps_reached_driver_for_distant_input", case8142},
        Test{"8.143_moving_preserves_driver_inputs_behind_adapter", case8143},
        Test{"8.144_moving_rebuilds_seventy_outputs_from_central_sink", case8144},
        Test{"8.145_moving_preserves_input_landing_on_retrace", case8145},
        Test{"8.146_moving_reconnects_shared_input_after_changing_driver_site", case8146},
        Test{"8.147_moving_changes_site_before_displacing_high_fanout_sink", case8147},
        Test{"8.148_moving_finishes_only_site_before_displacing_downstream_tree", case8148},
        Test{"8.149_moving_preserves_site_after_reconnecting_a_sibling", case8149},
        Test{"8.150_moving_tests_high_fanout_sink_before_moving_siblings", case8150},
        Test{"8.151_moving_prioritizes_large_tree_with_remote_input", case8151},
        Test{"8.152_moving_preserves_nearby_output_on_distant_input", case8152},
        Test{"8.153_moving_reconnects_distant_input_after_routing_siblings", case8153},
        Test{"8.154_moving_bounds_input_checks_at_each_sink_position", case8154},
        Test{"8.155_moving_tries_free_backward_for_distant_input", case8155},
        Test{"8.156_moving_keeps_first_branching_sink_in_place", case8156},
        Test{"8.157_moving_retries_nearby_first_trunk_input", case8157},
        Test{"8.158_moving_bounds_held_fanout_input_scan", case8158},
        Test{"8.100_moving_replays_rejected_input_preemptions", case8100},
        Test{"8.159_moving_driver_restarts_placement_search", case8159},
        Test{"8.160_moving_preserves_input_driver_feedback", case8160},
        Test{"8.161_moving_preserves_larger_nearby_input_group", case8161},
        Test{"8.162_moving_restarts_forward_trunk_placement", case8162, Bounds::five_and_seven},
        Test{"8.163_moving_extends_shared_branch_with_child_moves", case8163},
        Test{"8.164_moving_traces_forward_after_landing_refusal", case8164, Bounds::five_and_seven},
        Test{"8.165_moving_keeps_driver_near_its_inputs", case8165, Bounds::five_and_seven},
        Test{"8.166_moving_traces_to_sink_with_fewer_inputs", case8166},
        Test{"8.167_moving_restarts_forward_feedback_placement", case8167, Bounds::five_and_seven},
        Test{"8.168_moving_reconnects_blocked_feedback_input", case8168},
        Test{"8.169_moving_relocates_single_input_sink_on_shared_tile", case8169},
        Test{"8.170_moving_preserves_distant_input_of_nearby_driver", case8170},
        Test{"8.171_moving_bounds_driver_sites_by_its_input_sources", case8171},
        Test{"8.172_moving_checks_packed_driver_landing_before_relocation", case8172},
        Test{"8.173_moving_bounds_fanout_retries_while_holding_neighbors", case8173},
        Test{"8.174_moving_preserves_branches_when_closing_feedback", case8174},
        Test{"8.175_moving_preserves_connected_input_of_displaced_sink", case8175},
        Test{"8.176_moving_ranks_branches_for_unrouted_feedback", case8176},
        Test{"8.177_moving_preserves_trees_feeding_a_distant_driver", case8177},
        Test{"8.178_moving_detects_unrouted_feedback_on_a_packed_driver", case8178},
        Test{"8.179_moving_preserves_driver_with_multiple_routed_inputs", case8179},
        Test{"8.180_moving_restarts_near_the_original_output_loads", case8180},
        Test{"8.181_moving_reconnects_driver_inputs_after_sink_retry", case8181},
        Test{"8.182_moving_preserves_the_first_fork", case8182},
        Test{"8.183_moving_tries_sink_after_last_driver_trial", case8183, Bounds::five_and_seven},
        Test{"8.184_moving_preempts_deep_landing", case8184},
        Test{"8.185_moving_relocates_preempted_endpoint", case8185},
        Test{"8.186_moving_keeps_driver_after_replacing_three_branches", case8186, Bounds::twelve},
        Test{"8.187_moving_continues_driver_search_after_trunk_retrace", case8187},
        Test{"8.188_moving_reroutes_private_leaf_after_fork_split", case8188},
        Test{"8.189_moving_reserves_retrace_states_for_other_driver_slots", case8189},
        Test{"8.190_moving_keeps_remote_driver_with_routed_input", case8190},
        Test{"8.191_moving_reuses_failed_sink_output_proof", case8191},
        Test{"8.192_moving_prefers_sites_with_connected_inputs", case8192},
        Test{"8.193_moving_checks_marked_joint_at_occupied_landing", case8193},
        Test{"8.194_moving_reconnects_aliases_of_one_input", case8194},
        Test{"8.195_moving_checks_takeoff_path_before_relocating_owner", case8195},
        Test{"8.196_moving_uses_bound_input_through_source_chain", case8196},
        Test{"8.197_moving_merges_empty_bindings_after_source_retarget", case8197},
        Test{"8.198_moving_reconnects_leaf_at_blocked_fork", case8198},
        Test{"8.199_moving_tries_original_lut_output", case8199},
        Test{"8.200_moving_replaces_landing_with_eight_siblings", case8200, Bounds::twelve},
        Test{"8.201_moving_prefers_connected_sink_after_blocked_driver", case8201},
        Test{"8.202_moving_prefers_sink_with_all_inputs", case8202},
        Test{"8.203_moving_releases_rejected_crossing", case8203},
        Test{"8.204_moving_shares_retrace_work_after_occupied_takeoff", case8204},
        Test{"8.205_moving_skips_exhausted_driver_packings", case8205},
        Test{"8.206_moving_preserves_free_direct_input_landings", case8206},
        Test{"8.207_moving_splits_fork_at_landing_relay", case8207},
        Test{"8.208_moving_replays_deep_feedback", case8208},
        Test{"8.209_moving_reconnects_deep_trunk", case8209},
        Test{"8.210_moving_reuses_a_released_sibling_jump", case8210},
        Test{"9.1_const_preemption_replacement", case91},
        Test{"9.2_transit_preserves_pending_const", case92},
        Test{"10.1_const_competing_local_paths", case101},
        Test{"11.1_clock_repair_batches_released_branches", case111},
        Test{"12.1_incremental_placement_draws_deep_inputs", case121},
    };
    const auto entry = std::ranges::find(cases, name, &Test::name);
    require(entry != cases.end(), "unknown routing engine regression");
    const int ordinary = pnr::route_overshoot_tiles;
    const int held = pnr::held_route_overshoot_tiles;
    // Restore the calling thread's search settings even if the test throws.
    // Called at scope exit by runRoutingEngineRegression().
    const on_return restore([&]
    {
        pnr::route_overshoot_tiles = ordinary;
        pnr::held_route_overshoot_tiles = held;
    });
    if (entry->bounds == Bounds::five_and_seven)
    {
        pnr::route_overshoot_tiles = 5;
        pnr::held_route_overshoot_tiles = 7;
    }
    if (entry->bounds == Bounds::twelve)
    {
        pnr::route_overshoot_tiles = 12;
        pnr::held_route_overshoot_tiles = 12;
    }
    if (name.starts_with("8."))
        runMovingRegression(entry->run);
    else
        entry->run();
}
