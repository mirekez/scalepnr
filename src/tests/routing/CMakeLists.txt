set(routing_engine_cases
    1.1_start_from_local_also_preemption
    1.2_trace_backward
    1.2_trace_backward_root_timeout
    1.3_trace_backward_moving_source
    1.4_trace_docking_5x5
    2.1_finish_to_local_also_preemption
    2.2_trace_forward
    2.2_trace_forward_tile_visits
    2.2_trace_forward_attempt_budget
    2.3_trace_forward_moving_destination
    2.4_trace_forward_docking_5x5
    3.1_start_grounding_within_five
    3.2_grounding_via_local_relay
    3.3_endpoint_preemption_proof
    3.4_io_grounding
    4.1_fixed_driver_takeoff
    4.2_docking_driver_preemption
    4.3_docking_driver_io
    4.4_secondary_register_takeoff
    4.5_prepared_takeoff_local_ownership
    4.6_fixed_takeoff_skips_disconnected_anchors
    5.1_repair_after_cut
    5.2_join_retained_fragment
    5.3_failed_repair_preserves_other_bus_drivers
    5.4_repair_deadline_identifies_cut_connection
    5.5_gap_indexes_active_tile_claims
    5.7_repair_restarts_after_success
    5.8_repair_defers_external_moving_restart
    6.1_close_nearby_gap
    6.1_repair_skips_disconnected_nearby_arrivals
    6.2_finish_retained_gap
    6.2_repair_last_physical_hop
    5.3_repair_retained_island
    5.4_repair_retained_terminal
    6.2_repair_shared_state_allowance
    6.2_repair_direct_retained_join
    6.2_repair_open_landing
    7.0_moving_destination_find_branch
    7.1_moving_destination_find_place
    7.2_moving_destination_preempt_place
    7.3_moving_destination_fix_other_inputs
    7.4_moving_destination_to_io
    7.5_moving_preserves_deferred_fanout
    7.6_unattempted_fanout_at_placed_sink
    7.7_nested_trunk_displaced_fanout
    7.8_restore_takeoff_after_failed_repair
    7.9_pending_generic_before_sibling
    7.10_watchdog_after_moving_requeue
    7.11_moving_prefers_nearby_branch
    7.12_moving_reports_rejected_destination
    7.13_moving_preserves_deadline_cancellation
    7.14_moving_checks_later_grounding_before_detour
    7.15_moving_branches_from_intra_crossbar_jump
    7.16_start_fanouts_from_retained_trunks
    7.17_moving_checks_single_anchor_exits
    7.18_moving_rechecks_takeoff_after_packing
    7.19_moving_bounds_output_probe_before_relocation
    7.20_moving_validates_retained_prefix_once
    7.21_moving_keeps_driver_probe_after_retained_limit
    7.22_moving_retries_from_original_branch
    7.23_moving_checks_input_through_physical_net
    7.24_moving_retries_after_displaced_output
    7.25_moving_claims_typed_grounding_arrival
    7.26_moving_recovers_placed_fanout
    7.27_moving_recovers_displaced_output_in_place
    7.28_moving_preserves_candidate_const_grounding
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
    7.39_moving_rejoins_retained_branch_through_typed_grounding
    8.1_moving_source_find_place_preemption
    8.2_moving_source_fix_inputs
    8.3_moving_trunks_move_grounding_preemption
    8.4_moving_trunks_keep_unbound_output
    8.5_moving_trunks_respect_grounding_reservations
    8.6_moving_trunks_find_typed_only_grounding
    8.7_moving_trunks_bounds_fixed_forward_probe
    8.8_nested_trunk_allows_parent_retry
    8.9_moving_trunks_preserve_candidate_const_grounding
    8.10_recursive_input_reuses_active_driver
    8.11_moving_uses_takeoff_freed_by_driver_move
    8.12_moving_cuts_transit_of_detached_input
    8.13_moving_uses_ingress_freed_by_grounding
    9.1_const_repair_during_preemption
    9.2_transit_preserves_pending_const
    10.1_const_competing_local_paths
    11.1_clock_repair_batches_released_branches
)
target_sources(grounding_preemption PRIVATE Mesh.cpp Run.cpp)
foreach(case IN LISTS routing_engine_cases)
    target_sources(grounding_preemption PRIVATE ${case}.cpp)
    add_test(NAME ${case} COMMAND grounding_preemption routing_engine ${case})
    set_tests_properties(${case} PROPERTIES
        LABELS routing_engines
        TIMEOUT 30
        ENVIRONMENT "SCALEPNR_FAILURE_ARTIFACT_DIR=${CMAKE_CURRENT_BINARY_DIR}/${case}"
    )
endforeach()
set_property(TEST 7.20_moving_validates_retained_prefix_once APPEND PROPERTY
    ENVIRONMENT "SCALEPNR_ROUTE_HISTORY_NODE=0,4,LOCAL,10" "SCALEPNR_ROUTE_HISTORY_LOG=-")
