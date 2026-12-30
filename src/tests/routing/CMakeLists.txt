set(routing_engine_cases
    1.1_start_from_local_also_preemption
    1.2_trace_backward
    1.2_trace_backward_blocked_anchor_work
    1.2_trace_backward_bridge_depth
    1.2_trace_backward_skips_unusable_ingress
    1.2_trace_backward_detour
    1.2_trace_backward_anchor_placement_timer
    1.2_trace_backward_root_timeout
    1.3_trace_backward_moving_source
    1.4_backward_joint_stack_limit
    1.5_backward_trace_preserves_stack
    1.6_backward_restores_path_before_retry
    2.1_finish_to_local_also_preemption
    2.2_trace_forward
    2.2_trace_forward_tile_visits
    2.2_trace_forward_attempt_budget
    2.2_trace_forward_depth
    2.3_trace_forward_moving_destination
    2.3_trace_forward_anchor_placement_timer
    2.4_forward_skips_bridges_to_overshooting_anchor
    3.2_landing_via_local_relay
    3.3_endpoint_preemption_proof
    3.4_io_landing
    3.5_landing_checks_released_joint_lease
    3.6_landing_rechecks_exact_arrival
    3.7_reverse_search_compact_landing
    3.8_reverse_search_short_landing
    3.9_forward_resumes_after_landing_failure
    3.10_reverse_landing_filters_short_arrivals
    3.11_landing_preserves_later_approach
    3.12_reverse_landing_checks_both_short_windows
    3.13_reverse_landing_through_local_transit
    3.14_replacement_skips_equivalent_joint_chains
    3.15_replacement_rejects_unreachable_local_arrival
    3.16_replacement_skips_refused_tile_reentry
    3.17_replacement_preserves_siblings
    3.18_replacement_keeps_last_arrival
    3.19_replacement_skips_geometrically_unreachable_origins
    3.20_reverse_landing_keeps_sink_window
    3.21_forward_checks_direct_landing_after_reverse_probe
    3.22_reverse_landing_checks_each_last_arrival_once
    3.23_landing_skips_equivalent_departure_bridges
    3.24_local_search_shares_step_depth
    4.1_fixed_driver_takeoff
    4.2_driver_takeoff_preemption
    4.3_io_takeoff
    4.4_secondary_register_takeoff
    4.5_prepared_takeoff_local_ownership
    4.6_fixed_takeoff_skips_disconnected_anchors
    4.7_backward_index_resolves_each_physical_source
    4.8_fixed_takeoff_follows_long_direct_jump
    4.9_fixed_takeoff_keeps_backward_hop_limit
    4.10_same_crossbar_takeoff_uses_distance_guide
    4.11_adjacent_takeoff_uses_distance_guide
    4.12_exact_takeoff_skips_unrelated_final_arrivals
    4.13_takeoff_stops_distance_guide_at_driver
    4.14_occupied_takeoff_skips_disconnected_first_arrivals
    4.15_takeoff_checks_final_jump_connectivity
    5.1_prove_preemption_replacements
    5.2_preemption_bounds_replacement_path_depth
    5.3_preemption_preserves_typed_first_jump
    5.4_preemption_retries_wider_retained_suffix
    5.5_fanout_checks_free_return_before_landing_cut
    5.6_fanout_limits_replacement_work
    5.7_fanout_returns_without_direct_landing
    5.8_fanout_bounds_replacement_guide_by_origin
    5.9_replacement_skips_blocked_bridged_exit
    5.10_basic_leaves_replacement_work_for_moving
    5.11_held_fanout_limits_replacement_work
    5.12_placed_moving_reconnection_limits_replacement_work
    5.13_fanout_shares_compact_landing_prefix
    5.14_replacement_shares_detour_from_cut
    5.15_fanout_shares_landing_work_between_branches
    5.16_fanout_bounds_work_at_disconnected_sink
    5.17_replacement_returns_from_last_arrival
    5.18_replacement_checks_remaining_jump_distance
    5.19_preemption_preserves_shared_trunk_tail
    5.20_preemption_rejoins_single_transit_tail
    5.21_preemption_keeps_tail_through_longer_return
    5.22_preemption_counts_retained_tail_visits
    5.23_replacement_rejects_isolated_sink_component
    5.24_replacement_rejects_isolated_retained_dst
    7.0_moving_destination_find_branch
    7.1_moving_destination_find_place
    7.2_moving_destination_preempt_place
    7.3_moving_destination_fix_other_inputs
    7.4_moving_destination_to_io
    7.5_moving_preserves_deferred_fanout
    7.6_unattempted_fanout_at_placed_sink
    7.7_nested_trunk_displaced_fanout
    7.11_moving_prefers_nearby_branch
    7.12_moving_reports_rejected_destination
    7.13_moving_preserves_deadline_cancellation
    7.14_moving_checks_later_landing_before_detour
    7.15_moving_branches_from_inter_tile_jump
    7.17_moving_checks_single_anchor_exits
    7.18_moving_rechecks_takeoff_after_packing
    7.19_moving_bounds_output_probe_before_relocation
    7.20_moving_validates_retained_prefix_once
    7.21_moving_keeps_driver_probe_after_retained_limit
    7.22_moving_retries_from_original_branch
    7.23_moving_checks_input_through_physical_net
    7.24_moving_retries_after_displaced_output
    7.25_moving_claims_typed_landing_arrival
    7.26_moving_recovers_placed_fanout
    7.27_moving_recovers_displaced_output_in_place
    7.28_moving_preserves_candidate_const_landing
    7.29_moving_recovers_placed_generic
    7.30_moving_grounds_occupied_takeoff_before_detour
    7.31_moving_recovers_blocked_adapter_takeoff
    7.32_moving_scheduler_recovers_placed_fanout
    7.33_moving_traces_driver_to_held_sink
    7.34_moving_checks_short_held_sink_detours
    7.35_moving_rechecks_occupied_endpoints_backward
    7.36_moving_relocates_driver_after_sink_exhaustion
    7.37_moving_follows_occupied_takeoff_to_later_sink
    7.38_moving_checks_occupied_takeoffs_before_deep_trace
    7.39_moving_rejoins_retained_branch_through_typed_landing
    7.40_moving_rejoins_retained_generic_trunk
    7.41_moving_skips_disconnected_retained_landing
    7.42_moving_preserves_requester_landing_joint
    7.43_moving_joins_paired_landing_from_retained_relay
    7.44_moving_checks_placed_fanout_source
    7.45_moving_backtracks_from_failed_landing
    7.46_moving_tries_later_retained_takeoff
    7.47_moving_held_fanout_tries_later_driver_takeoff
    7.48_moving_rejects_overshooting_placement_path
    7.49_moving_prunes_paths_without_a_possible_sink
    7.50_moving_placement_tries_later_takeoff
    7.51_moving_remote_fanout_leaves_work_for_relocation
    7.52_moving_reuses_sibling_landing
    7.53_moving_checks_later_occupied_takeoff
    7.54_moving_keeps_bounds_when_retrying_old_heading
    7.55_moving_leases_typed_driver_takeoff
    7.56_moving_keeps_bounds_after_occupied_takeoff
    7.57_moving_checks_later_retained_placement_branch
    7.58_moving_shares_work_during_fixed_sink_retrace
    7.59_moving_prunes_anchors_outside_packing_extent
    7.60_moving_checks_short_placements_first
    7.61_moving_bounds_placed_retained_departures
    7.62_moving_grounds_held_sink_after_long_jump
    7.63_moving_rejects_foreign_prefix_arrival
    7.64_moving_shares_landing_between_branches
    7.65_moving_bounds_late_remote_retained_branch
    7.66_moving_grounds_from_shared_arrival
    7.67_moving_bounds_landing_before_remote_sink_move
    7.68_moving_nested_trunk_uses_occupied_landing
    7.69_moving_preserves_forward_work_for_driver_takeoff
    7.70_moving_keeps_occupied_takeoff_after_landing_limit
    7.71_moving_reserves_work_after_remote_retained_landing
    7.72_moving_starts_placement_near_old_sink
    7.73_moving_tries_driver_before_single_remote_reverse
    7.74_moving_traces_free_driver_before_landing_cut
    7.75_moving_input_probes_driver_at_held_sink
    7.76_moving_grounds_retained_branch_through_wider_detour
    7.77_moving_tries_nearby_return_before_same_crossbar
    7.78_moving_probes_wider_displaced_output
    7.79_moving_reconnects_nearby_input_with_short_landing
    7.80_moving_checks_wider_remote_retained_landing
    7.81_moving_checks_wider_fixed_input_before_preemption
    7.82_retained_landing_checks_later_predecessor
    7.83_retained_landing_checks_shallow_path_first
    7.84_retained_landing_skips_unrelated_final_arrivals
    7.85_moving_checks_wider_free_takeoff_arrivals
    7.86_moving_tries_driver_before_deep_crossbar_return
    7.87_moving_shares_placed_fanout_landing
    7.88_moving_checks_victim_landing_before_reverse_trace
    7.89_moving_bounds_remote_occupied_takeoffs
    7.90_retained_landing_stops_without_replacement_work
    7.91_moving_checks_nearby_driver_wider_takeoff_before_retained_scan
    7.92_moving_skips_occupied_takeoff_without_replacement_work
    7.93_moving_reconnects_nested_output_in_wider_corridor
    7.94_moving_skips_register_positions_without_landing
    7.95_moving_joins_retained_paired_landing_past_two_jumps
    7.96_moving_checks_mapped_arrivals_before_deep_partial_fanout
    7.97_moving_checks_wider_placed_takeoff_before_destination_move
    7.98_moving_checks_remote_driver_before_retained_scan
    7.99_moving_checks_shallow_moved_output_arrivals
    7.100_moving_checks_remote_fanout_takeoff_before_retained_trace
    7.101_moving_bounds_pure_jump_landing
    7.102_moving_checks_joint_input_landing
    7.103_moving_replaces_held_local_landing
    7.104_moving_replaces_held_remote_landing_joint
    7.105_moving_traces_held_route_from_driver
    7.106_moving_reconnects_held_remote_fanout_from_driver
    7.107_moving_replaces_one_transit_jump_in_held_trunk
    7.108_moving_refreshes_input_local_reservations
    7.109_moving_replaces_typed_landing_jump
    7.110_moving_preserves_checked_output_source
    7.111_moving_input_preserves_held_takeoff
    7.110_moving_checks_occupied_takeoff_continuation
    7.112_moving_sink_restarts_placement_search
    7.113_moving_returns_between_held_endpoints
    7.114_moving_prefers_nearby_feedback
    7.115_moving_returns_across_unplaceable_columns
    7.116_moving_retries_sink_after_driver_input_failure
    7.117_moving_bounds_direct_takeoff_replacements
    7.118_fanout_keeps_resolved_source_tree
    7.119_moving_keeps_work_for_deep_first_landing
    7.120_moving_resolves_retained_branch_after_preemption
    7.121_moving_saves_only_affected_branches
    7.122_moving_preserves_protected_tree_in_place
    7.123_moving_prefers_distant_input_group
    7.124_moving_approaches_pending_output
    7.125_moving_skips_disconnected_trigger_jump
    7.126_moving_counts_connected_loads_before_following_a_driver
    7.127_moving_reconnects_a_fanout_with_three_routed_inputs
    7.128_moving_forward_active_route_overlap
    8.1_moving_source_find_place_preemption
    8.2_moving_source_fix_inputs
    8.3_moving_trunks_move_landing_preemption
    8.4_moving_trunks_keep_unbound_output
    8.5_moving_trunks_respect_landing_reservations
    8.6_moving_trunks_find_typed_only_landing
    8.8_nested_trunk_allows_parent_retry
    8.9_moving_trunks_preserve_candidate_const_landing
    8.10_recursive_input_reuses_active_driver
    8.11_moving_uses_takeoff_freed_by_driver_move
    8.12_moving_cuts_transit_of_detached_input
    8.13_moving_uses_ingress_freed_by_landing
    8.14_moving_trunks_check_short_landing_after_long_takeoff
    8.15_moving_trunks_check_typed_takeoff_return
    8.16_moving_trunks_try_takeoff_after_expensive_anchor
    8.17_moving_trunks_prove_fixed_input_takeoff
    8.18_moving_trunks_retry_rejected_preemption
    8.19_moving_trunks_move_sink_after_rejected_landing
    8.20_moving_trunks_try_new_landing_after_rejected_driver_move
    8.21_moving_held_trunk_bounds_repeated_takeoffs
    8.22_moving_tries_placed_source_with_completed_tree
    8.23_moving_scans_landing_entries_before_deepening
    8.24_moving_grounds_occupied_takeoff_before_typed_chains
    8.25_moving_keeps_takeoff_bounds_through_landing
    8.26_moving_keeps_backward_bounds_when_retrying_old_heading
    8.27_moving_rejects_out_of_bounds_driver_placement
    8.28_moving_relocated_driver_tries_other_landing
    8.29_moving_retries_held_input_after_refused_preemption
    8.30_moving_places_driver_on_sink_crossbar
    8.31_moving_tries_next_driver_position_after_retrace_failure
    8.32_moving_remote_trunk_leaves_work_for_driver_move
    8.33_moving_finishes_nested_inputs_after_parent_retry
    8.34_moving_bounds_remote_nested_input_probe
    8.35_moving_trunks_share_scan_work_with_landing
    8.36_moving_trunks_reserve_landing_for_later_takeoffs
    8.37_moving_trunks_check_short_reverse_placement
    8.38_moving_keeps_other_bit_tile_registrations
    8.39_moving_held_route_retries_seven_tile_overshoot
    8.40_moving_trunks_bounds_local_landing
    8.41_moving_keeps_enclosing_trunk_sink
    8.42_moving_grounds_from_placed_driver_without_jump
    8.43_moving_shares_wide_work_across_landing_entries
    8.44_moving_limits_nearby_takeoff_attempts
    8.45_moving_grounds_in_another_sink_lane
    8.46_moving_checks_short_wide_takeoff_first
    8.47_moving_reuses_narrow_work_for_wider_takeoff
    8.48_moving_trunks_limit_placed_replacement_work
    8.49_moving_reconnects_displaced_basic_trunk
    8.50_moving_retries_occupied_endpoint_after_expensive_proof
    8.51_moving_checks_direct_takeoff_for_nearby_input
    8.52_moving_revalidates_direct_driver_placement_route
    8.53_moving_checks_three_jump_return_for_held_fanout
    8.54_moving_checks_direct_occupied_landing_takeoff
    8.55_moving_keeps_narrow_work_for_repacked_sink
    8.56_moving_checks_short_occupied_landing_placements
    8.57_moving_retries_takeoff_after_sink_repack_fails
    8.58_moving_checks_three_jump_return_for_held_trunk
    8.59_held_fanout_checks_later_landing_ingress
    8.60_moving_trunks_checks_short_backward_takeoff
    8.61_moving_input_checks_free_wider_takeoff
    8.62_placed_trunk_checks_occupied_landing
    8.63_moving_input_checks_free_takeoff_after_forward_failure
    8.64_moving_tries_free_sink_lane_before_occupied_landing
    8.65_moving_trunks_reconnects_held_input_in_wider_corridor
    8.66_moving_recognizes_rejected_typed_takeoff
    8.67_moving_input_checks_long_direct_takeoff
    8.68_moving_bounds_fixed_driver_route_refinement
    8.69_moving_bounds_wider_trunk_retry
    8.70_moving_checks_wider_occupied_landing_at_placed_driver
    8.71_moving_joins_short_placed_takeoff_arrivals
    8.72_moving_retries_suffix_outside_driver_corridor
    8.73_moving_checks_wider_first_arrival_for_placed_trunk
    8.74_moving_checks_placed_driver_before_deep_retained_trace
    8.75_moving_checks_wider_suffix_after_ordinary_takeoff
    8.76_moving_retraces_relocated_driver_before_preemption
    8.77_moving_relocates_driver_in_seven_tile_corridor
    8.78_moving_checks_shallow_driver_placements_at_each_depth
    8.79_moving_reuses_declined_takeoff_previews
    8.80_moving_reconnects_held_fanout_through_paired_landing
    8.81_moving_checks_paired_landing_for_held_input_trunk
    8.82_moving_checks_wider_remote_trunk_after_forward_trace
    8.83_moving_checks_wider_paired_landing_for_held_input
    8.84_moving_reconnects_held_fanout_through_transit_joint
    8.85_recursive_moving_performance
    8.86_moving_retraces_captured_displaced_fanout
    8.87_moving_replays_fixed_driver_retrace
    8.88_moving_replays_recursive_relocation
    8.89_moving_replays_blocked_sibling_landing
    8.90_moving_proves_captured_shared_takeoff_replacements
    8.91_moving_retraces_short_occupied_landing
    8.92_very_high_fanout_driver_moving_reroute_must_be_successful
    8.93_moving_retraces_two_occupied_endpoints
    8.94_moving_skips_exhausted_occupied_placements
    8.95_moving_joins_remote_wider_first_arrival
    8.96_moving_finishes_stencil_held_input
    8.97_moving_replays_fixed_driver_budget
    8.98_moving_replays_shared_fanout_preemption
    8.99_moving_preserves_checked_feedback_source
    8.101_moving_limits_input_landing_replacements
    8.102_moving_retries_driver_with_retained_input
    8.103_moving_prefers_nearby_free_input_landings
    8.104_moving_prioritizes_nearby_fanout_inputs
    8.105_moving_reconnects_displaced_fanout_at_fixed_endpoints
    8.106_moving_preserves_enclosing_driver_inputs
    8.107_moving_reconnects_feedback_in_enclosing_move
    8.108_moving_preserves_high_fanout_sink_at_occupied_landing
    8.109_moving_checks_held_driver_inputs_first
    8.110_moving_preserves_single_routed_output_at_occupied_landing
    8.111_moving_checks_constrained_input_landings_first
    8.112_moving_preserves_fanout_input_order
    8.113_moving_reconnects_held_outputs_before_displacing_drivers
    8.114_moving_preserves_packed_input_driver
    8.115_moving_preserves_high_fanout_input_driver
    8.116_moving_retains_driver_of_held_input
    8.117_moving_tries_another_landing_after_takeoff_refusal
    8.118_moving_checks_dedicated_input_source
    8.119_moving_reopens_admitted_driver_lane
    8.120_moving_preserves_completed_output_to_held_sink
    8.121_moving_tries_another_position_before_displacing_large_tree
    8.122_moving_centers_sink_search_toward_held_driver
    8.123_moving_prefers_driver_near_held_input
    8.124_moving_keeps_feedback_driver_tree
    8.125_moving_stops_exhausted_landing_scan
    8.126_moving_tries_free_driver_input_before_transit_replacement
    8.127_moving_bounds_free_scan_at_held_sink
    8.128_moving_stops_after_both_retraces_exhaust
    8.129_moving_reopens_released_sink_landing
    8.130_moving_keeps_nested_takeoff_work
    8.131_moving_rechecks_driver_input_blockers
    8.132_moving_revalidates_free_driver_path
    8.133_moving_finishes_last_driver_placement
    8.134_moving_finishes_displaced_fanout_at_held_sink
    8.135_moving_retries_distant_trunk_input
    8.136_moving_accepts_reconnected_feedback_sink
    8.137_moving_preserves_inputs_of_local_trunk_driver
    8.138_moving_preserves_single_input_for_nearby_trunk
    8.139_moving_routes_remote_held_input
    8.140_moving_traces_from_driver_after_landing_refusal
    8.141_moving_preserves_eight_branches_before_retrying_sink
    8.142_moving_keeps_reached_driver_for_distant_input
    8.143_moving_preserves_driver_inputs_behind_adapter
    8.144_moving_rebuilds_seventy_outputs_from_central_sink
    8.145_moving_preserves_input_landing_on_retrace
    8.146_moving_reconnects_shared_input_after_changing_driver_site
    8.147_moving_changes_site_before_displacing_high_fanout_sink
    8.148_moving_finishes_only_site_before_displacing_downstream_tree
    8.149_moving_preserves_site_after_reconnecting_a_sibling
    8.150_moving_tests_high_fanout_sink_before_moving_siblings
    8.151_moving_prioritizes_large_tree_with_remote_input
    8.152_moving_preserves_nearby_output_on_distant_input
    8.153_moving_reconnects_distant_input_after_routing_siblings
    8.154_moving_bounds_input_checks_at_each_sink_position
    8.155_moving_tries_free_backward_for_distant_input
    8.156_moving_keeps_first_branching_sink_in_place
    8.157_moving_retries_nearby_first_trunk_input
    8.158_moving_bounds_held_fanout_input_scan
    8.100_moving_replays_rejected_input_preemptions
    8.159_moving_driver_restarts_placement_search
    8.160_moving_preserves_input_driver_feedback
    8.161_moving_preserves_larger_nearby_input_group
    8.162_moving_restarts_forward_trunk_placement
    8.163_moving_extends_shared_branch_with_child_moves
    8.164_moving_traces_forward_after_landing_refusal
    8.165_moving_keeps_driver_near_its_inputs
    8.166_moving_traces_to_sink_with_fewer_inputs
    8.167_moving_restarts_forward_feedback_placement
    8.168_moving_reconnects_blocked_feedback_input
    8.169_moving_relocates_single_input_sink_on_shared_tile
    8.170_moving_preserves_distant_input_of_nearby_driver
    8.171_moving_bounds_driver_sites_by_its_input_sources
    8.172_moving_checks_packed_driver_landing_before_relocation
    8.173_moving_bounds_fanout_retries_while_holding_neighbors
    8.174_moving_preserves_branches_when_closing_feedback
    8.175_moving_preserves_connected_input_of_displaced_sink
    8.176_moving_ranks_branches_for_unrouted_feedback
    8.177_moving_preserves_trees_feeding_a_distant_driver
    8.178_moving_detects_unrouted_feedback_on_a_packed_driver
    8.179_moving_preserves_driver_with_multiple_routed_inputs
    8.180_moving_restarts_near_the_original_output_loads
    8.181_moving_reconnects_driver_inputs_after_sink_retry
    8.182_moving_preserves_the_first_fork
    8.183_moving_tries_sink_after_last_driver_trial
    8.184_moving_preempts_deep_landing
    8.185_moving_relocates_preempted_endpoint
    8.186_moving_keeps_driver_after_replacing_three_branches
    8.187_moving_continues_driver_search_after_trunk_retrace
    8.188_moving_reroutes_private_leaf_after_fork_split
    8.189_moving_reserves_retrace_states_for_other_driver_slots
    8.190_moving_keeps_remote_driver_with_routed_input
    8.191_moving_reuses_failed_sink_output_proof
    8.192_moving_prefers_sites_with_connected_inputs
    8.193_moving_checks_marked_joint_at_occupied_landing
    8.194_moving_reconnects_aliases_of_one_input
    8.195_moving_checks_takeoff_path_before_relocating_owner
    8.196_moving_uses_bound_input_through_source_chain
    8.197_moving_merges_empty_bindings_after_source_retarget
    8.198_moving_reconnects_leaf_at_blocked_fork
    8.199_moving_tries_original_lut_output
    8.200_moving_replaces_landing_with_eight_siblings
    8.201_moving_prefers_connected_sink_after_blocked_driver
    8.202_moving_prefers_sink_with_all_inputs
    8.203_moving_releases_rejected_crossing
    8.204_moving_shares_retrace_work_after_occupied_takeoff
    8.205_moving_skips_exhausted_driver_packings
    8.206_moving_preserves_free_direct_input_landings
    8.207_moving_splits_fork_at_landing_relay
    8.208_moving_replays_deep_feedback
    8.209_moving_reconnects_deep_trunk
    8.210_moving_reuses_a_released_sibling_jump
    9.1_const_preemption_replacement
    9.2_transit_preserves_pending_const
    10.1_const_competing_local_paths
    11.1_clock_repair_batches_released_branches
    12.1_incremental_placement_draws_deep_inputs
)
target_sources(landing_preemption PRIVATE Mesh.cpp Run.cpp)
foreach(case IN LISTS routing_engine_cases)
    target_sources(landing_preemption PRIVATE ${case}.cpp)
    add_test(NAME ${case} COMMAND landing_preemption routing_engine ${case})
    set_tests_properties(${case} PROPERTIES
        LABELS "routing_engines;regression"
        TIMEOUT 30
        ENVIRONMENT "SCALEPNR_FAILURE_ARTIFACT_DIR=${CMAKE_CURRENT_BINARY_DIR}/${case}"
    )
endforeach()
# Allow the real 20-second connection deadlines and failure images to finish.
# The first case waits out one connection and several searches, the second waits out two connections.
set_tests_properties(2.2_trace_forward_attempt_budget PROPERTIES TIMEOUT 45)
set_tests_properties(7.13_moving_preserves_deadline_cancellation PROPERTIES TIMEOUT 60)
# Restore the full second-chunk checkpoint before starting the Fanouts task.
set_tests_properties(7.127_moving_reconnects_a_fanout_with_three_routed_inputs PROPERTIES TIMEOUT 90)
set_tests_properties(8.88_moving_replays_recursive_relocation PROPERTIES TIMEOUT 90)
set_tests_properties(8.89_moving_replays_blocked_sibling_landing PROPERTIES TIMEOUT 90)
set_tests_properties(8.90_moving_proves_captured_shared_takeoff_replacements PROPERTIES TIMEOUT 90)
set_tests_properties(8.91_moving_retraces_short_occupied_landing PROPERTIES TIMEOUT 90)
set_tests_properties(8.92_very_high_fanout_driver_moving_reroute_must_be_successful PROPERTIES TIMEOUT 90)
set_tests_properties(8.93_moving_retraces_two_occupied_endpoints PROPERTIES TIMEOUT 90)
set_tests_properties(8.186_moving_keeps_driver_after_replacing_three_branches PROPERTIES TIMEOUT 90)
set_tests_properties(8.187_moving_continues_driver_search_after_trunk_retrace PROPERTIES TIMEOUT 90)
set_tests_properties(8.188_moving_reroutes_private_leaf_after_fork_split PROPERTIES TIMEOUT 90)
set_tests_properties(8.189_moving_reserves_retrace_states_for_other_driver_slots PROPERTIES TIMEOUT 90)
set_tests_properties(8.204_moving_shares_retrace_work_after_occupied_takeoff PROPERTIES TIMEOUT 180)
# Match the Example 1 connection limit and allow time to load the full device before the stage starts.
foreach(case IN ITEMS 8.208_moving_replays_deep_feedback 8.209_moving_reconnects_deep_trunk)
    set_tests_properties(${case} PROPERTIES TIMEOUT 4950
        ENVIRONMENT "SCALEPNR_FAILURE_ARTIFACT_DIR=${CMAKE_CURRENT_BINARY_DIR}/${case};SCALEPNR_ROUTE_CONNECTION_TIMEOUT=40")
endforeach()
set_tests_properties(8.192_moving_prefers_sites_with_connected_inputs PROPERTIES TIMEOUT 150)
set_tests_properties(8.194_moving_reconnects_aliases_of_one_input PROPERTIES TIMEOUT 90)
set_tests_properties(8.195_moving_checks_takeoff_path_before_relocating_owner PROPERTIES TIMEOUT 180)
set_tests_properties(8.94_moving_skips_exhausted_occupied_placements PROPERTIES TIMEOUT 90)
set_tests_properties(8.181_moving_reconnects_driver_inputs_after_sink_retry PROPERTIES TIMEOUT 90)
set_tests_properties(8.183_moving_tries_sink_after_last_driver_trial PROPERTIES TIMEOUT 90)
set_tests_properties(8.180_moving_restarts_near_the_original_output_loads PROPERTIES TIMEOUT 90)
set_tests_properties(8.179_moving_preserves_driver_with_multiple_routed_inputs PROPERTIES TIMEOUT 90)
set_tests_properties(8.178_moving_detects_unrouted_feedback_on_a_packed_driver PROPERTIES TIMEOUT 90)
set_tests_properties(8.177_moving_preserves_trees_feeding_a_distant_driver PROPERTIES TIMEOUT 90)
set_tests_properties(8.176_moving_ranks_branches_for_unrouted_feedback PROPERTIES TIMEOUT 90)
set_tests_properties(8.175_moving_preserves_connected_input_of_displaced_sink PROPERTIES TIMEOUT 90)
set_tests_properties(8.174_moving_preserves_branches_when_closing_feedback PROPERTIES TIMEOUT 90)
set_tests_properties(8.173_moving_bounds_fanout_retries_while_holding_neighbors PROPERTIES TIMEOUT 90)
set_tests_properties(8.172_moving_checks_packed_driver_landing_before_relocation PROPERTIES TIMEOUT 90)
set_tests_properties(8.171_moving_bounds_driver_sites_by_its_input_sources PROPERTIES TIMEOUT 90)
set_tests_properties(8.170_moving_preserves_distant_input_of_nearby_driver PROPERTIES TIMEOUT 90)
set_tests_properties(8.169_moving_relocates_single_input_sink_on_shared_tile PROPERTIES TIMEOUT 90)
set_tests_properties(8.168_moving_reconnects_blocked_feedback_input PROPERTIES TIMEOUT 90)
set_tests_properties(8.167_moving_restarts_forward_feedback_placement PROPERTIES TIMEOUT 90)
set_tests_properties(8.166_moving_traces_to_sink_with_fewer_inputs PROPERTIES TIMEOUT 90)
set_tests_properties(8.165_moving_keeps_driver_near_its_inputs PROPERTIES TIMEOUT 90)
set_tests_properties(8.164_moving_traces_forward_after_landing_refusal PROPERTIES TIMEOUT 90)
set_tests_properties(8.163_moving_extends_shared_branch_with_child_moves PROPERTIES TIMEOUT 90)
set_tests_properties(8.162_moving_restarts_forward_trunk_placement PROPERTIES TIMEOUT 90)
set_tests_properties(8.161_moving_preserves_larger_nearby_input_group PROPERTIES TIMEOUT 90)
set_tests_properties(8.160_moving_preserves_input_driver_feedback PROPERTIES TIMEOUT 90)
set_tests_properties(8.157_moving_retries_nearby_first_trunk_input PROPERTIES TIMEOUT 90)
set_tests_properties(8.154_moving_bounds_input_checks_at_each_sink_position PROPERTIES TIMEOUT 90)
set_tests_properties(8.156_moving_keeps_first_branching_sink_in_place PROPERTIES TIMEOUT 90)
set_tests_properties(8.153_moving_reconnects_distant_input_after_routing_siblings PROPERTIES TIMEOUT 90)
set_tests_properties(8.152_moving_preserves_nearby_output_on_distant_input PROPERTIES TIMEOUT 90)
set_tests_properties(8.151_moving_prioritizes_large_tree_with_remote_input PROPERTIES TIMEOUT 90)
set_tests_properties(8.150_moving_tests_high_fanout_sink_before_moving_siblings PROPERTIES TIMEOUT 90)
set_tests_properties(8.149_moving_preserves_site_after_reconnecting_a_sibling PROPERTIES TIMEOUT 90)
set_tests_properties(8.147_moving_changes_site_before_displacing_high_fanout_sink PROPERTIES TIMEOUT 90)
set_tests_properties(8.146_moving_reconnects_shared_input_after_changing_driver_site PROPERTIES TIMEOUT 90)
set_tests_properties(8.144_moving_rebuilds_seventy_outputs_from_central_sink PROPERTIES TIMEOUT 90)
set_tests_properties(8.141_moving_preserves_eight_branches_before_retrying_sink PROPERTIES TIMEOUT 90)
set_tests_properties(8.200_moving_replaces_landing_with_eight_siblings PROPERTIES TIMEOUT 90)
set_tests_properties(8.201_moving_prefers_connected_sink_after_blocked_driver PROPERTIES TIMEOUT 90)
set_tests_properties(8.98_moving_replays_shared_fanout_preemption PROPERTIES TIMEOUT 90)
set_tests_properties(8.99_moving_preserves_checked_feedback_source PROPERTIES TIMEOUT 90)
set_tests_properties(8.101_moving_limits_input_landing_replacements PROPERTIES TIMEOUT 90)
set_tests_properties(8.102_moving_retries_driver_with_retained_input PROPERTIES TIMEOUT 90)
set_tests_properties(8.103_moving_prefers_nearby_free_input_landings PROPERTIES TIMEOUT 90)
set_tests_properties(8.104_moving_prioritizes_nearby_fanout_inputs PROPERTIES TIMEOUT 90)
set_tests_properties(8.105_moving_reconnects_displaced_fanout_at_fixed_endpoints PROPERTIES TIMEOUT 90)
set_tests_properties(8.108_moving_preserves_high_fanout_sink_at_occupied_landing PROPERTIES TIMEOUT 90)
set_tests_properties(8.110_moving_preserves_single_routed_output_at_occupied_landing PROPERTIES TIMEOUT 90)
set_tests_properties(8.111_moving_checks_constrained_input_landings_first PROPERTIES TIMEOUT 90)
set_tests_properties(8.112_moving_preserves_fanout_input_order PROPERTIES TIMEOUT 90)
set_tests_properties(8.113_moving_reconnects_held_outputs_before_displacing_drivers PROPERTIES TIMEOUT 90)
set_tests_properties(8.114_moving_preserves_packed_input_driver PROPERTIES TIMEOUT 90)
set_tests_properties(8.115_moving_preserves_high_fanout_input_driver PROPERTIES TIMEOUT 90)
set_tests_properties(8.116_moving_retains_driver_of_held_input PROPERTIES TIMEOUT 90)
set_tests_properties(8.117_moving_tries_another_landing_after_takeoff_refusal PROPERTIES TIMEOUT 90)
set_tests_properties(8.125_moving_stops_exhausted_landing_scan PROPERTIES TIMEOUT 90)
set_tests_properties(8.128_moving_stops_after_both_retraces_exhaust PROPERTIES TIMEOUT 90)
set_tests_properties(8.137_moving_preserves_inputs_of_local_trunk_driver PROPERTIES TIMEOUT 90)
set_tests_properties(8.135_moving_retries_distant_trunk_input PROPERTIES TIMEOUT 90)
set_tests_properties(8.134_moving_finishes_displaced_fanout_at_held_sink PROPERTIES TIMEOUT 90)
set_tests_properties(8.133_moving_finishes_last_driver_placement PROPERTIES TIMEOUT 90)
set_tests_properties(8.132_moving_revalidates_free_driver_path PROPERTIES TIMEOUT 90)
set_tests_properties(8.131_moving_rechecks_driver_input_blockers PROPERTIES TIMEOUT 90)
set_tests_properties(8.100_moving_replays_rejected_input_preemptions PROPERTIES TIMEOUT 90)
set_property(TEST 7.20_moving_validates_retained_prefix_once APPEND PROPERTY
    ENVIRONMENT "SCALEPNR_ROUTE_HISTORY_NODE=0,4,LOCAL,10" "SCALEPNR_ROUTE_HISTORY_LOG=-")
set_property(TEST 8.39_moving_held_route_retries_seven_tile_overshoot APPEND PROPERTY
    ENVIRONMENT "SCALEPNR_AUDIT_FAILED_SOURCE=1")
set_tests_properties(8.39_moving_held_route_retries_seven_tile_overshoot PROPERTIES
    FAIL_REGULAR_EXPRESSION "BACKWARD_TRACE tile=")
