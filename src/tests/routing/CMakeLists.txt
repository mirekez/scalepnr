set(routing_engine_cases
    1.1_start_from_local_also_preemption
    1.2_trace_backward
    1.3_trace_backward_moving_source
    1.4_trace_docking_5x5
    2.1_finish_to_local_also_preemption
    2.2_trace_forward
    2.3_trace_forward_moving_destination
    2.4_trace_forward_docking_5x5
    3.1_start_grounding_within_five
    3.3_endpoint_preemption_proof
    3.4_io_grounding
    4.1_fixed_driver_takeoff
    4.2_docking_driver_preemption
    4.3_docking_driver_io
    4.4_secondary_register_takeoff
    5.1_repair_after_cut
    5.2_join_retained_fragment
    5.3_repair_backward_from_retained_src
    5.4_repair_backward_from_retained_terminal
    6.1_close_nearby_gap
    6.2_finish_source_restart_preemption
    6.2_repair_last_physical_hop
    6.2_repair_from_earlier_landing
    6.2_repair_shared_state_allowance
    6.2_repair_direct_retained_join
    6.2_repair_open_landing
    6.3_repair_shared_input_from_fork
    7.0_moving_destination_find_branch
    7.1_moving_destination_find_place
    7.2_moving_destination_preempt_place
    7.3_moving_destination_fix_other_inputs
    7.4_moving_destination_to_io
    7.5_moving_preserves_deferred_fanout
    7.6_unattempted_fanout_at_placed_sink
    7.7_nested_trunk_displaced_fanout
    8.1_moving_source_find_place_preemption
    8.2_moving_source_fix_inputs
    8.3_moving_trunks_move_grounding_preemption
    9.1_const_repair_during_preemption
    10.1_const_competing_local_paths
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
