cmake_minimum_required(VERSION 3.26...3.30)

if(WIN32)
set (CMAKE_LINKER "ld64.lld.exe")
set (CMAKE_C_COMPILER "x86_64-w64-mingw32-gcc")
set (CMAKE_CXX_COMPILER "x86_64-w64-mingw32-g++")
set (CMAKE_GENERATOR "Unix Makefiles")
set (CMAKE_MAKE_PROGRAM make CACHE FILEPATH "Build tool")
set (CMAKE_C_COMPILER_FORCED "TRUE")
set (CMAKE_CXX_COMPILER_FORCED "TRUE")
else()
set (CMAKE_LINKER "x86_64-conda-linux-gnu-ld")
set (CMAKE_C_COMPILER "x86_64-conda-linux-gnu-gcc")
set (CMAKE_CXX_COMPILER "x86_64-conda-linux-gnu-g++")
set (CMAKE_GENERATOR "Unix Makefiles")
set (CMAKE_MAKE_PROGRAM make CACHE FILEPATH "Build tool")
set (CMAKE_C_COMPILER_FORCED "TRUE")
set (CMAKE_CXX_COMPILER_FORCED "TRUE")
endif()


SET (CMAKE_C_FLAGS_INIT                "-Wall -std=c11")
SET (CMAKE_C_FLAGS_DEBUG_INIT          "-g")
SET (CMAKE_C_FLAGS_MINSIZEREL_INIT     "-DNDEBUG")
SET (CMAKE_C_FLAGS_RELEASE_INIT        "-DNDEBUG")
SET (CMAKE_C_FLAGS_RELWITHDEBINFO_INIT "-g")

SET (CMAKE_CXX_FLAGS_INIT                "-Wall -std=c++2c")
SET (CMAKE_CXX_FLAGS_DEBUG_INIT          "-g")
SET (CMAKE_CXX_FLAGS_MINSIZEREL_INIT     "-DNDEBUG")
SET (CMAKE_CXX_FLAGS_RELEASE_INIT        "-DNDEBUG")
SET (CMAKE_CXX_FLAGS_RELWITHDEBINFO_INIT "-g")

set(CMAKE_CXX_FLAGS "-Wall -std=c++2c -g -fno-strict-aliasing ")

project(
  scalepnr
  VERSION 1.0
  LANGUAGES C CXX)

# Use the same optimization level for the router, tests, and bundled libraries.
# Compiler defaults and existing build caches can supply competing configuration flags.
set(optimization_configurations Debug Release RelWithDebInfo MinSizeRel
    ${CMAKE_BUILD_TYPE} ${CMAKE_CONFIGURATION_TYPES})
list(REMOVE_DUPLICATES optimization_configurations)
set(optimization_flag "(^|[ \t])-O([0-9]+|fast|g|s|z)?([ \t]|$)")
foreach(language IN ITEMS C CXX)
    set(flag_variables CMAKE_${language}_FLAGS)
    foreach(configuration IN LISTS optimization_configurations)
        string(TOUPPER "${configuration}" configuration_upper)
        list(APPEND flag_variables CMAKE_${language}_FLAGS_${configuration_upper})
    endforeach()
    foreach(flag_variable IN LISTS flag_variables)
        while("${${flag_variable}}" MATCHES "${optimization_flag}")
            string(REGEX REPLACE "${optimization_flag}" " " ${flag_variable} "${${flag_variable}}")
        endwhile()
        string(STRIP "${${flag_variable}}" ${flag_variable})
    endforeach()
    string(APPEND CMAKE_${language}_FLAGS " -O2")
endforeach()

set(SCALEPNR_PNR_RUN_CELLS 1000 CACHE STRING "Target newly admitted cells per complete PnR run")
if(NOT SCALEPNR_PNR_RUN_CELLS MATCHES "^[1-9][0-9]*$")
    message(FATAL_ERROR "SCALEPNR_PNR_RUN_CELLS must be a positive integer")
endif()
add_compile_definitions(SCALEPNR_PNR_RUN_CELLS=${SCALEPNR_PNR_RUN_CELLS})

set(SCALEPNR_PLACE_REDISTRIBUTION_STEP 0.20 CACHE STRING
    "Maximum continuous register-attraction displacement scale per cooling pass")
if(NOT SCALEPNR_PLACE_REDISTRIBUTION_STEP MATCHES
        "^([0-9]+([.][0-9]*)?|[.][0-9]+)$"
    OR SCALEPNR_PLACE_REDISTRIBUTION_STEP LESS_EQUAL 0)
    message(FATAL_ERROR
        "SCALEPNR_PLACE_REDISTRIBUTION_STEP must be a positive number")
endif()
set_property(SOURCE src/pnr/place/PlaceDesign.cpp APPEND PROPERTY
    COMPILE_DEFINITIONS
        SCALEPNR_PLACE_REDISTRIBUTION_STEP=${SCALEPNR_PLACE_REDISTRIBUTION_STEP})

set(SCALEPNR_PLACE_REDISTRIBUTION_PASSES_FACTOR 2.0 CACHE STRING
    "Placement cooling passes as a multiple of half the device width")
if(NOT SCALEPNR_PLACE_REDISTRIBUTION_PASSES_FACTOR MATCHES
        "^([0-9]+([.][0-9]*)?|[.][0-9]+)$"
    OR SCALEPNR_PLACE_REDISTRIBUTION_PASSES_FACTOR LESS_EQUAL 0)
    message(FATAL_ERROR
        "SCALEPNR_PLACE_REDISTRIBUTION_PASSES_FACTOR must be a positive number")
endif()
set_property(SOURCE src/pnr/place/PlaceDesign.cpp APPEND PROPERTY
    COMPILE_DEFINITIONS
        SCALEPNR_PLACE_REDISTRIBUTION_PASSES_FACTOR=${SCALEPNR_PLACE_REDISTRIBUTION_PASSES_FACTOR})

add_definitions(-DSTATIC_BUILD)

add_subdirectory(libs)

set(SCALEPNR_RE2_ABSL_SOURCES
    libs/re2/re2/re2.cc
    libs/re2/re2/regexp.cc
    libs/re2/re2/compile.cc
    libs/re2/re2/bitmap256.cc
    libs/re2/re2/prog.cc
    libs/re2/re2/parse.cc
    libs/re2/re2/prefilter.cc
    libs/re2/re2/simplify.cc
    libs/re2/re2/dfa.cc
    libs/re2/re2/nfa.cc
    libs/re2/re2/tostring.cc
    libs/re2/re2/onepass.cc
    libs/re2/re2/unicode_groups.cc
    libs/re2/re2/unicode_casefold.cc
    libs/re2/re2/bitstate.cc
    libs/re2/re2/perl_groups.cc
    libs/re2/util/rune.cc
    libs/re2/util/strutil.cc
    libs/abseil-cpp/absl/container/internal/raw_hash_set.cc
    libs/abseil-cpp/absl/base/internal/throw_delegate.cc
    libs/abseil-cpp/absl/base/internal/cycleclock.cc
    libs/abseil-cpp/absl/strings/ascii.cc
    libs/abseil-cpp/absl/strings/numbers.cc
    libs/abseil-cpp/absl/strings/charconv.cc
    libs/abseil-cpp/absl/strings/match.cc
    libs/abseil-cpp/absl/strings/internal/charconv_bigint.cc
    libs/abseil-cpp/absl/strings/internal/charconv_parse.cc
    libs/abseil-cpp/absl/strings/internal/memutil.cc
    libs/abseil-cpp/absl/strings/internal/str_format/bind.cc
    libs/abseil-cpp/absl/strings/internal/str_format/output.cc
    libs/abseil-cpp/absl/strings/internal/str_format/parser.cc
    libs/abseil-cpp/absl/strings/internal/str_format/extension.cc
    libs/abseil-cpp/absl/strings/internal/str_format/arg.cc
    libs/abseil-cpp/absl/strings/internal/str_format/float_conversion.cc
    libs/abseil-cpp/absl/numeric/int128.cc
    libs/abseil-cpp/absl/time/duration.cc
    libs/abseil-cpp/absl/time/clock.cc
    libs/abseil-cpp/absl/hash/internal/hash.cc
    libs/abseil-cpp/absl/hash/internal/low_level_hash.cc
    libs/abseil-cpp/absl/hash/internal/city.cc
)

add_executable(scalepnr
    src/main.cpp
    libs/jsoncpp/src/lib_json/json_reader.cpp
    libs/jsoncpp/src/lib_json/json_value.cpp
    libs/jsoncpp/src/lib_json/json_writer.cpp
    src/common/debug.cpp
    src/fpga/Device.cpp
    src/fpga/Crossbar.cpp
    src/fpga/Tile.cpp
    src/fpga/Wire.cpp
    src/fpga/Visualizer.cpp
    src/rtl/Design.cpp
    src/rtl/getInsts.cpp
    src/rtl/getConns.cpp
    src/rtl/Conn.cpp
    src/rtl/Inst.cpp
    src/rtl/PrintDesign.cpp
    src/clocks/Clocks.cpp
    src/clocks/Timings.cpp
    src/tech/Tech.cpp
    src/pnr/pnr.cpp
    src/pnr/EstimateDesign.cpp
    src/pnr/outline/OutlineDesign.cpp
    src/pnr/place/PlaceDesign.cpp
    src/pnr/place/PlaceTiming.cpp
    src/pnr/place/PlaceSorting.cpp
    src/pnr/place/PlaceSwapping.cpp
    src/pnr/route/FastSearchEndpoints.cpp
    src/pnr/route/RoutePreemption.cpp
    src/pnr/route/TraceRouteForward.cpp
    src/pnr/route/RouteDiagnostic.cpp
    src/pnr/route/TraceRouteBackward.cpp
    src/pnr/route/RouteClocks.cpp
    src/pnr/route/RouteVCC.cpp
    src/pnr/route/RouteDesign.cpp
    src/tcl/tcl_pnr.cpp
    src/tcl/get_tiles_cmd.cpp
    src/tcl/get_ports_cmd.cpp
    src/tcl/get_nets_cmd.cpp
    src/tcl/get_wires_cmd.cpp
    src/tcl/load_spec_cmd.cpp
    src/tcl/create_clock_cmd.cpp
    src/tcl/check_timing_cmd.cpp
    src/tcl/load_design_cmd.cpp
    src/tcl/open_design_cmd.cpp
    src/tcl/place_design_cmd.cpp
    src/tcl/route_design_cmd.cpp
    src/tcl/print_design_cmd.cpp
    src/tcl/set_property_cmd.cpp
    src/tcl/design_state_cmd.cpp
    libs/re2/re2/re2.cc
    libs/re2/re2/regexp.cc
    libs/re2/re2/compile.cc
    libs/re2/re2/bitmap256.cc
    libs/re2/re2/prog.cc
    libs/re2/re2/parse.cc
    libs/re2/re2/prefilter.cc
    libs/re2/re2/simplify.cc
    libs/re2/re2/dfa.cc
    libs/re2/re2/nfa.cc
    libs/re2/re2/tostring.cc
    libs/re2/re2/onepass.cc
    libs/re2/re2/unicode_groups.cc
    libs/re2/re2/unicode_casefold.cc
    libs/re2/re2/bitstate.cc
    libs/re2/re2/perl_groups.cc
    libs/re2/util/rune.cc
    libs/re2/util/strutil.cc
    libs/abseil-cpp/absl/container/internal/raw_hash_set.cc
    libs/abseil-cpp/absl/base/internal/throw_delegate.cc
    libs/abseil-cpp/absl/base/internal/cycleclock.cc
    libs/abseil-cpp/absl/strings/ascii.cc
    libs/abseil-cpp/absl/strings/numbers.cc
    libs/abseil-cpp/absl/strings/charconv.cc
    libs/abseil-cpp/absl/strings/match.cc
    libs/abseil-cpp/absl/strings/internal/charconv_bigint.cc
    libs/abseil-cpp/absl/strings/internal/charconv_parse.cc
    libs/abseil-cpp/absl/strings/internal/memutil.cc
    libs/abseil-cpp/absl/strings/internal/str_format/bind.cc
    libs/abseil-cpp/absl/strings/internal/str_format/output.cc
    libs/abseil-cpp/absl/strings/internal/str_format/parser.cc
    libs/abseil-cpp/absl/strings/internal/str_format/extension.cc
    libs/abseil-cpp/absl/strings/internal/str_format/arg.cc
    libs/abseil-cpp/absl/strings/internal/str_format/float_conversion.cc
    libs/abseil-cpp/absl/numeric/int128.cc
    libs/abseil-cpp/absl/time/duration.cc
    libs/abseil-cpp/absl/time/clock.cc
    libs/abseil-cpp/absl/hash/internal/hash.cc
    libs/abseil-cpp/absl/hash/internal/low_level_hash.cc
    libs/abseil-cpp/absl/hash/internal/city.cc
)

include_directories(
    PRIVATE
        src/clocks
        src/fpga
        src/rtl
        src/common
        src/db
        src/utils
        src/tech
        src/tcl
        src/pnr
        src/pnr/outline
        src/pnr/place
        src/pnr/route
        libs/tcl8.6.14/generic
        libs/tcl8.6.14/win
        libs/tcl8.6.14/unix
        libs/jsoncpp/include
        libs/jsoncpp/src/lib_json
        libs/re2
        libs/abseil-cpp
)

add_library(tcl_imported STATIC IMPORTED)
set_target_properties(tcl_imported PROPERTIES IMPORTED_LOCATION ${CMAKE_CURRENT_BINARY_DIR}/libs/tcl8.6.14/libtcl.a)
target_link_libraries(scalepnr PRIVATE tcl_imported)
add_dependencies(scalepnr tcl)

target_link_options(scalepnr PRIVATE -static-libgcc -static-libstdc++)

if(WIN32)

target_link_libraries(scalepnr PUBLIC ws2_32.lib)
target_link_libraries(scalepnr PUBLIC Netapi32.lib)
target_link_libraries(scalepnr PUBLIC Userenv.lib)
target_link_libraries(scalepnr PUBLIC stdc++exp.lib)

target_link_libraries(scalepnr PUBLIC libpthread.a)

else()

target_link_libraries(scalepnr PUBLIC stdc++exp)
target_link_libraries(scalepnr PUBLIC pthread)
target_link_libraries(scalepnr PUBLIC dl)

endif()

find_package(PNG REQUIRED)
target_link_libraries(scalepnr PUBLIC PNG::PNG)

enable_testing()

find_package(Python3 COMPONENTS Interpreter QUIET)
if(Python3_Interpreter_FOUND)
    add_test(NAME backend.scripts
        COMMAND ${Python3_EXECUTABLE} -m unittest discover
            -s ${CMAKE_CURRENT_SOURCE_DIR}/tests/prjxray -p "*_test.py")
    set_tests_properties(backend.scripts PROPERTIES TIMEOUT 60)
endif()

add_executable(routing_test
    src/tests/fpga/routing_test.cpp
    libs/jsoncpp/src/lib_json/json_reader.cpp
    libs/jsoncpp/src/lib_json/json_value.cpp
    libs/jsoncpp/src/lib_json/json_writer.cpp
    src/common/debug.cpp
    src/fpga/Device.cpp
    src/fpga/Crossbar.cpp
    src/fpga/Tile.cpp
    src/fpga/Wire.cpp
    src/rtl/Conn.cpp
    src/rtl/Inst.cpp
)

target_include_directories(routing_test
    PRIVATE
        src/clocks
        src/fpga
        src/rtl
        src/common
        src/db
        src/utils
        src/tech
        src/pnr
        libs/jsoncpp/include
        libs/jsoncpp/src/lib_json
)

add_test(NAME fpga.routing COMMAND routing_test)
add_test(NAME fpga.routing_landing_owner COMMAND routing_test landing_owner)
add_test(NAME fpga.routing_discard_owner COMMAND routing_test discard_owner)
add_test(NAME fpga.routing_history_watch COMMAND routing_test history_watch)

add_executable(grounding_preemption
    src/tests/fpga/grounding_preemption.cpp
    src/tests/fpga/fixed_endpoint_routing.cpp
    src/tests/fpga/fixed_endpoint_preemption.cpp
    src/tests/fpga/source_candidate_inputs.cpp
    src/tests/fpga/destination_input_order.cpp
    src/tests/fpga/destination_input_preemption.cpp
    src/tests/fpga/destination_prefix_output.cpp
    src/tests/fpga/destination_retained_shared_ce.cpp
    src/tests/fpga/fanout_diagnostic_work.cpp
    src/tests/fpga/source_input_preflight.cpp
    src/tests/fpga/source_input_path_reuse.cpp
    src/tests/fpga/source_shared_terminal.cpp
    src/tests/fpga/repair_trace_placement.cpp
    src/tests/fpga/source_exhausted_retry.cpp
    src/tests/fpga/destination_output_island.cpp
    src/tests/fpga/moving_numeric_input_anchor.cpp
    src/tests/fpga/moving_input_peer_scope.cpp
    src/tests/fpga/moving_completed_retirement.cpp
    src/tests/fpga/moving_source_exit_preemption.cpp
    src/tests/fpga/numeric_transit_annotations.cpp
    src/tests/fpga/ownership_query_work.cpp
    src/tests/fpga/source_boundary_restarts.cpp
    src/tests/fpga/source_local_input.cpp
    src/tests/fpga/source_local_output.cpp
    src/tests/fpga/source_input_frontier.cpp
    src/tests/fpga/failure_placement_map.cpp
    src/tests/fpga/moving_fixed_cells.cpp
    src/tests/fpga/source_input_preemption.cpp
    src/tests/fpga/cut_preview_work.cpp
    src/tests/fpga/owner_working_set.cpp
    src/tests/fpga/destination_triangle.cpp
    src/tests/fpga/source_triangle.cpp
    src/tests/fpga/source_input_branch_preemption.cpp
    src/tests/fpga/moving_incident_retry.cpp
    src/tests/fpga/partial_preemption.cpp
    src/tests/fpga/fanout_trunk_handoff.cpp
    src/tests/fpga/fanout_local_trunk.cpp
    src/tests/fpga/basic_transit_local.cpp
    src/tests/fpga/fanout_gap_replay.cpp
    libs/jsoncpp/src/lib_json/json_reader.cpp
    libs/jsoncpp/src/lib_json/json_value.cpp
    libs/jsoncpp/src/lib_json/json_writer.cpp
    src/common/debug.cpp
    src/fpga/Device.cpp
    src/fpga/Crossbar.cpp
    src/fpga/Tile.cpp
    src/fpga/Wire.cpp
    src/fpga/Visualizer.cpp
    src/rtl/Design.cpp
    src/rtl/getInsts.cpp
    src/rtl/getConns.cpp
    src/rtl/Conn.cpp
    src/rtl/Inst.cpp
    src/rtl/PrintDesign.cpp
    src/clocks/Clocks.cpp
    src/clocks/Timings.cpp
    src/tech/Tech.cpp
    src/pnr/EstimateDesign.cpp
    src/pnr/outline/OutlineDesign.cpp
    src/pnr/place/PlaceDesign.cpp
    src/pnr/place/PlaceTiming.cpp
    src/pnr/place/PlaceSorting.cpp
    src/pnr/place/PlaceSwapping.cpp
    src/pnr/route/FastSearchEndpoints.cpp
    src/pnr/route/RoutePreemption.cpp
    src/pnr/route/TraceRouteForward.cpp
    src/pnr/route/RouteDiagnostic.cpp
    src/pnr/route/TraceRouteBackward.cpp
    src/pnr/route/RouteClocks.cpp
    src/pnr/route/RouteVCC.cpp
    src/pnr/route/RouteDesign.cpp
    ${SCALEPNR_RE2_ABSL_SOURCES}
)

target_include_directories(grounding_preemption
    PRIVATE
        src/clocks
        src/fpga
        src/rtl
        src/common
        src/db
        src/utils
        src/tech
        src/pnr
        src/pnr/outline
        src/pnr/place
        src/pnr/route
        libs/jsoncpp/include
        libs/jsoncpp/src/lib_json
        libs/re2
        libs/abseil-cpp
)

add_test(NAME fpga.grounding_preemption COMMAND grounding_preemption)
add_subdirectory(src/tests/routing)
add_test(NAME fpga.failure_placement_map COMMAND grounding_preemption failure_placement_map)
add_test(NAME fpga.moving_incident_retry COMMAND grounding_preemption moving_incident_retry)
add_test(NAME fpga.numeric_transit_annotations COMMAND grounding_preemption numeric_transit_annotations)
set_tests_properties(fpga.numeric_transit_annotations PROPERTIES TIMEOUT 30)
add_test(NAME fpga.destination_output_island COMMAND grounding_preemption destination_output_island)
add_test(NAME fpga.destination_output_island_open COMMAND grounding_preemption destination_output_island_open)
add_test(NAME fpga.destination_output_island_preemption COMMAND grounding_preemption destination_output_island_preemption)
set_tests_properties(fpga.destination_output_island fpga.destination_output_island_open fpga.destination_output_island_preemption PROPERTIES TIMEOUT 60)
add_test(NAME fpga.moving_numeric_input_anchor COMMAND grounding_preemption moving_numeric_input_anchor)
add_test(NAME fpga.moving_input_peer_scope COMMAND grounding_preemption moving_input_peer_scope)
add_test(NAME fpga.moving_retarget_retirement COMMAND grounding_preemption moving_retarget_retirement)
add_test(NAME fpga.moving_void_retirement COMMAND grounding_preemption moving_void_retirement)
foreach(case IN ITEMS)
    add_test(NAME fpga.${case} COMMAND grounding_preemption ${case})
endforeach()
add_test(NAME fpga.ownership_query_work COMMAND grounding_preemption ownership_query_work)
set_tests_properties(fpga.ownership_query_work PROPERTIES TIMEOUT 60 RUN_SERIAL TRUE)
set_tests_properties(fpga.moving_numeric_input_anchor PROPERTIES TIMEOUT 60 RUN_SERIAL TRUE)
set_tests_properties(fpga.moving_input_peer_scope fpga.moving_retarget_retirement
    fpga.moving_void_retirement PROPERTIES TIMEOUT 15 RUN_SERIAL TRUE)
set_tests_properties(fpga.moving_incident_retry PROPERTIES TIMEOUT 60 RUN_SERIAL TRUE)
foreach(case basic_transit_local basic_transit_local_direct basic_transit_local_blocked)
    add_test(NAME fpga.${case} COMMAND grounding_preemption ${case})
    file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/tests/${case}")
    set_tests_properties(fpga.${case} PROPERTIES TIMEOUT 30
        WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/tests/${case}")
endforeach()
add_test(NAME fpga.fanout_island_audit COMMAND grounding_preemption island_audit)
set_tests_properties(fpga.fanout_island_audit PROPERTIES TIMEOUT 30)
add_test(NAME fpga.partial_preemption COMMAND grounding_preemption partial)
add_test(NAME fpga.fanout_trunk_handoff COMMAND grounding_preemption trunk_handoff)
foreach(mode takeoff_handoff)
    add_test(NAME fpga.fanout_${mode} COMMAND grounding_preemption ${mode})
    set_tests_properties(fpga.fanout_${mode} PROPERTIES TIMEOUT 30)
endforeach()
add_test(NAME fpga.fanout_local_trunk COMMAND grounding_preemption local_trunk)
add_test(NAME fpga.fanout_local_trunk_blocked COMMAND grounding_preemption local_trunk_blocked)
set_tests_properties(fpga.fanout_local_trunk fpga.fanout_local_trunk_blocked PROPERTIES TIMEOUT 30)
set_tests_properties(fpga.fanout_trunk_handoff
    PROPERTIES TIMEOUT 30 RUN_SERIAL TRUE)
foreach(case fixed_endpoint_routing fixed_endpoint_control fixed_endpoint_blocked)
    add_test(NAME fpga.${case} COMMAND grounding_preemption ${case})
    file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/tests/${case}")
    set_tests_properties(fpga.${case} PROPERTIES TIMEOUT 30 RUN_SERIAL TRUE
        WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/tests/${case}")
endforeach()
foreach(case fixed_endpoint_takeoff_protected moving_wire_first_takeoff_protected)
    add_test(NAME fpga.${case} COMMAND grounding_preemption ${case})
    file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/tests/${case}")
    set_tests_properties(fpga.${case} PROPERTIES TIMEOUT 30 RUN_SERIAL TRUE
        WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/tests/${case}")
endforeach()
foreach(case trunk_handoff takeoff_handoff)
    file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/tests/${case}")
    set_tests_properties(fpga.fanout_${case} PROPERTIES
        WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/tests/${case}")
endforeach()
add_test(NAME fpga.route_owner_query COMMAND grounding_preemption owner_query)
add_test(NAME fpga.resource_pin_audit COMMAND grounding_preemption resource_pin_audit)
add_test(NAME fpga.source_exhausted_budget_retry COMMAND grounding_preemption source_exhausted_budget_retry)
set_tests_properties(fpga.source_exhausted_budget_retry PROPERTIES TIMEOUT 30 RUN_SERIAL TRUE)
foreach(case repair_trace_placement source_shared_terminal source_input_path_reuse source_input_path_conflict source_input_path_banks source_input_preflight source_input_preflight_open source_input_dependency_invalidation)
    add_test(NAME fpga.${case} COMMAND grounding_preemption ${case})
    set_tests_properties(fpga.${case} PROPERTIES TIMEOUT 30 RUN_SERIAL TRUE)
endforeach()
foreach(case fanout_diagnostic_work fanout_diagnostic_work_quiet fanout_diagnostic_work_explicit)
    add_test(NAME fpga.${case} COMMAND grounding_preemption ${case})
    set_tests_properties(fpga.${case} PROPERTIES TIMEOUT 30 RUN_SERIAL TRUE)
endforeach()
foreach(case destination_input_preemption destination_input_preemption_closed destination_input_preemption_free destination_input_preemption_work destination_input_preemption_work_open destination_input_preemption_work_saturated destination_input_preemption_component destination_input_preemption_component_open)
    add_test(NAME fpga.${case} COMMAND grounding_preemption ${case})
    set_tests_properties(fpga.${case} PROPERTIES TIMEOUT 30 RUN_SERIAL TRUE)
endforeach()
foreach(case destination_input_order destination_input_order_control destination_input_order_closed destination_input_trigger_gate destination_input_late_reject destination_input_late_reject_control destination_input_late_reject_closed destination_input_probe_budget destination_input_probe_budget_control destination_input_probe_budget_closed destination_input_probe_budget_saturated)
    add_test(NAME fpga.${case} COMMAND grounding_preemption ${case})
    set_tests_properties(fpga.${case} PROPERTIES TIMEOUT 30 RUN_SERIAL TRUE)
endforeach()
foreach(case routing_fixed_source_move routing_fixed_destination_move source_local_output_frontier source_local_output source_local_input source_candidate_inputs source_candidate_inputs_output_conflict source_candidate_input_depth source_disconnected_control source_timeout_diagnostics source_fan_input_frontier source_generic_relocation fixed_sink_source_relocation moving_destination_promoted_source)
    add_test(NAME fpga.${case} COMMAND grounding_preemption ${case})
    set_tests_properties(fpga.${case} PROPERTIES TIMEOUT 30 RUN_SERIAL TRUE)
endforeach()
add_test(NAME fpga.fixed_sink_task_relocation COMMAND grounding_preemption fixed_sink_task_relocation)
set_tests_properties(fpga.fixed_sink_task_relocation PROPERTIES TIMEOUT 30 RUN_SERIAL TRUE)

target_link_libraries(grounding_preemption PUBLIC PNG::PNG)

add_executable(moving_test
    src/tests/fpga/moving_test.cpp
    src/tests/fpga/recursive_moving.cpp
    src/tests/fpga/moving_input_crossbar_replay.cpp
    libs/jsoncpp/src/lib_json/json_reader.cpp
    libs/jsoncpp/src/lib_json/json_value.cpp
    libs/jsoncpp/src/lib_json/json_writer.cpp
    src/common/debug.cpp
    src/fpga/Device.cpp
    src/fpga/Crossbar.cpp
    src/fpga/Tile.cpp
    src/fpga/Wire.cpp
    src/fpga/Visualizer.cpp
    src/rtl/Design.cpp
    src/rtl/getInsts.cpp
    src/rtl/getConns.cpp
    src/rtl/Conn.cpp
    src/rtl/Inst.cpp
    src/rtl/PrintDesign.cpp
    src/clocks/Clocks.cpp
    src/clocks/Timings.cpp
    src/tech/Tech.cpp
    src/pnr/EstimateDesign.cpp
    src/pnr/outline/OutlineDesign.cpp
    src/pnr/place/PlaceDesign.cpp
    src/pnr/place/PlaceTiming.cpp
    src/pnr/place/PlaceSorting.cpp
    src/pnr/place/PlaceSwapping.cpp
    src/pnr/route/FastSearchEndpoints.cpp
    src/pnr/route/RoutePreemption.cpp
    src/pnr/route/TraceRouteForward.cpp
    src/pnr/route/RouteDiagnostic.cpp
    src/pnr/route/TraceRouteBackward.cpp
    src/pnr/route/RouteClocks.cpp
    src/pnr/route/RouteVCC.cpp
    src/pnr/route/RouteDesign.cpp
    ${SCALEPNR_RE2_ABSL_SOURCES}
)

target_include_directories(moving_test
    PRIVATE
        src/clocks
        src/fpga
        src/rtl
        src/common
        src/db
        src/utils
        src/tech
        src/pnr
        src/pnr/outline
        src/pnr/place
        src/pnr/route
        libs/jsoncpp/include
        libs/jsoncpp/src/lib_json
        libs/re2
        libs/abseil-cpp
)

add_test(NAME fpga.moving COMMAND moving_test)
add_test(NAME fpga.moving_placement_observer_work COMMAND moving_test moving_placement_observer_work)
set_tests_properties(fpga.moving_placement_observer_work PROPERTIES TIMEOUT 60)
add_executable(task_timing_test src/tests/fpga/task_timing.cpp)
target_include_directories(task_timing_test PRIVATE src/pnr/route)
add_test(NAME fpga.task_timing COMMAND task_timing_test)
set_tests_properties(fpga.task_timing PROPERTIES TIMEOUT 10)
foreach(case forward_growth forward_exhaustion forward_path_metadata forward_no_depth_restart forward_anchor_order forward_local_anchor forward_deep_recursion forward_local_controls destination_branch_open destination_branch_closed grounding_default grounding_blocked grounding_packing grounding_support grounding_support_replay grounding_replay grounding_retained grounding_root grounding_retained_root grounding_retained_source_focus grounding_retained_generated_source grounding_generated_source)
    add_test(NAME fpga.moving_${case} COMMAND moving_test ${case})
    set_tests_properties(fpga.moving_${case} PROPERTIES TIMEOUT 60)
endforeach()

target_link_libraries(moving_test PUBLIC PNG::PNG)

add_executable(packing_test
    src/tests/fpga/packing_test.cpp
    src/tests/fpga/incremental_grounding_packing.cpp
    src/tests/fpga/incremental_constant_packing.cpp
    libs/jsoncpp/src/lib_json/json_reader.cpp
    libs/jsoncpp/src/lib_json/json_value.cpp
    libs/jsoncpp/src/lib_json/json_writer.cpp
    src/common/debug.cpp
    src/fpga/Device.cpp
    src/fpga/Crossbar.cpp
    src/fpga/Tile.cpp
    src/fpga/Wire.cpp
    src/rtl/Conn.cpp
    src/rtl/Inst.cpp
)

target_include_directories(packing_test
    PRIVATE
        src/clocks
        src/fpga
        src/rtl
        src/common
        src/db
        src/utils
        src/tech
        src/pnr
        libs/jsoncpp/include
        libs/jsoncpp/src/lib_json
)

add_test(NAME fpga.packing COMMAND packing_test)
add_test(NAME fpga.sparse_bridge_capacity COMMAND packing_test sparse_bridge_capacity)
set_tests_properties(fpga.sparse_bridge_capacity PROPERTIES TIMEOUT 30)
add_test(NAME fpga.incremental_grounding_snapshot COMMAND packing_test incremental_grounding_snapshot)
add_test(NAME fpga.incremental_grounding_packing COMMAND packing_test incremental_grounding_packing)
set_tests_properties(fpga.incremental_grounding_snapshot fpga.incremental_grounding_packing PROPERTIES TIMEOUT 30)
add_test(NAME fpga.incremental_constant_snapshot COMMAND packing_test incremental_constant_snapshot)
add_test(NAME fpga.incremental_constant_packing COMMAND packing_test incremental_constant_packing)
set_tests_properties(fpga.incremental_constant_snapshot fpga.incremental_constant_packing PROPERTIES TIMEOUT 30)

get_target_property(PACKING_PERF_SOURCES packing_test SOURCES)
list(REMOVE_ITEM PACKING_PERF_SOURCES src/tests/fpga/packing_test.cpp)
get_target_property(PACKING_PERF_INCLUDES packing_test INCLUDE_DIRECTORIES)
add_executable(packing_perf src/tests/fpga/packing_perf.cpp ${PACKING_PERF_SOURCES})
target_include_directories(packing_perf PRIVATE ${PACKING_PERF_INCLUDES})
target_link_libraries(packing_perf PRIVATE $<IF:$<PLATFORM_ID:Windows>,stdc++exp.lib,stdc++exp>)
add_test(NAME fpga.packing_perf COMMAND packing_perf)

add_executable(passthrough_test
    src/tests/fpga/passthrough_test.cpp
    libs/jsoncpp/src/lib_json/json_reader.cpp
    libs/jsoncpp/src/lib_json/json_value.cpp
    libs/jsoncpp/src/lib_json/json_writer.cpp
    src/common/debug.cpp
    src/fpga/Device.cpp
    src/fpga/Crossbar.cpp
    src/fpga/Tile.cpp
    src/fpga/Wire.cpp
    src/rtl/Conn.cpp
    src/rtl/Inst.cpp
)

target_include_directories(passthrough_test
    PRIVATE
        src/clocks
        src/fpga
        src/rtl
        src/common
        src/db
        src/utils
        src/tech
        src/pnr
        libs/jsoncpp/include
        libs/jsoncpp/src/lib_json
)

add_test(NAME fpga.passthrough COMMAND passthrough_test)
add_test(NAME fpga.passthrough_global_control COMMAND passthrough_test global_control)
add_test(NAME fpga.passthrough_grounded_predecessor COMMAND passthrough_test grounded_predecessor)
add_test(NAME fpga.passthrough_dedicated_output_alias COMMAND passthrough_test dedicated_output_alias)
add_test(NAME fpga.passthrough_rehome_unused_mux_lane COMMAND passthrough_test rehome_unused_mux_lane)
set_tests_properties(fpga.passthrough_global_control PROPERTIES TIMEOUT 30)

add_executable(clock_routing_test
    src/tests/fpga/clock_routing_test.cpp
    libs/jsoncpp/src/lib_json/json_reader.cpp
    libs/jsoncpp/src/lib_json/json_value.cpp
    libs/jsoncpp/src/lib_json/json_writer.cpp
    src/common/debug.cpp
    src/fpga/Device.cpp
    src/fpga/Crossbar.cpp
    src/fpga/Tile.cpp
    src/fpga/Wire.cpp
    src/rtl/Conn.cpp
    src/rtl/Inst.cpp
)

target_include_directories(clock_routing_test
    PRIVATE
        src/clocks
        src/fpga
        src/rtl
        src/common
        src/db
        src/utils
        src/tech
        src/pnr
        libs/jsoncpp/include
        libs/jsoncpp/src/lib_json
)

add_test(NAME fpga.clock_routing COMMAND clock_routing_test)

add_executable(angle_priority
    src/tests/fpga/angle_priority.cpp
    src/common/debug.cpp
    src/fpga/Crossbar.cpp
)

target_include_directories(angle_priority
    PRIVATE
        src/fpga
        src/common
        src/utils
)

add_test(NAME fpga.angle_priority COMMAND angle_priority)

add_executable(route_source_test src/tests/rtl/route_source.cpp
    src/rtl/Conn.cpp src/rtl/Inst.cpp src/common/debug.cpp)
target_link_libraries(route_source_test PRIVATE $<IF:$<PLATFORM_ID:Windows>,stdc++exp.lib,stdc++exp>)
add_test(NAME rtl.route_source_allocation_work COMMAND route_source_test)
set_tests_properties(rtl.route_source_allocation_work PROPERTIES TIMEOUT 10)

add_executable(source_order_collision_test
    src/tests/fpga/source_order_collision.cpp
    src/common/debug.cpp
    src/fpga/Crossbar.cpp
)
target_include_directories(source_order_collision_test PRIVATE
    src/fpga src/common src/utils src/db libs/jsoncpp/include)
foreach(case snapshot dst_first local_first directions)
    add_test(NAME fpga.source_order_${case}
        COMMAND source_order_collision_test ${case})
    set_tests_properties(fpga.source_order_${case} PROPERTIES TIMEOUT 10)
endforeach()

add_executable(cb_names_test
    src/tests/fpga/cb_names_test.cpp
    src/tests/fpga/conn_names_test.cpp
    src/common/debug.cpp
    src/fpga/Crossbar.cpp
)

target_include_directories(cb_names_test
    PRIVATE
        src/fpga
        src/common
        src/utils
        src/db
)

add_test(NAME fpga.cb_names COMMAND cb_names_test)
add_test(NAME fpga.conn_names COMMAND cb_names_test --shared-connections)
set_tests_properties(fpga.conn_names PROPERTIES TIMEOUT 10)

add_executable(cb_sharing_test
    src/tests/fpga/cb_sharing_test.cpp
    src/common/debug.cpp
    src/fpga/Crossbar.cpp
)
target_link_libraries(cb_sharing_test PRIVATE $<IF:$<PLATFORM_ID:Windows>,stdc++exp.lib,stdc++exp>)
add_test(NAME fpga.cb_sharing COMMAND cb_sharing_test)

add_executable(dst_by_src_test
    src/tests/fpga/dst_by_src_test.cpp
    libs/jsoncpp/src/lib_json/json_reader.cpp
    libs/jsoncpp/src/lib_json/json_value.cpp
    libs/jsoncpp/src/lib_json/json_writer.cpp
    src/common/debug.cpp
    src/fpga/Device.cpp
    src/fpga/Crossbar.cpp
    src/fpga/Tile.cpp
    src/fpga/Wire.cpp
    src/rtl/Conn.cpp
    src/rtl/Inst.cpp
)

target_include_directories(dst_by_src_test
    PRIVATE
        src/clocks
        src/fpga
        src/rtl
        src/common
        src/db
        src/utils
        src/tech
        src/pnr
        libs/jsoncpp/include
        libs/jsoncpp/src/lib_json
)

add_test(NAME fpga.dst_by_src COMMAND dst_by_src_test)

add_executable(subtype_test
    src/tests/fpga/subtype_test.cpp
    libs/jsoncpp/src/lib_json/json_reader.cpp
    libs/jsoncpp/src/lib_json/json_value.cpp
    libs/jsoncpp/src/lib_json/json_writer.cpp
    src/common/debug.cpp
    src/fpga/Device.cpp
    src/fpga/Crossbar.cpp
    src/fpga/Tile.cpp
    src/fpga/Wire.cpp
    src/pnr/route/FastSearchEndpoints.cpp
    src/pnr/route/RoutePreemption.cpp
    src/pnr/route/TraceRouteForward.cpp
    src/pnr/route/RouteDiagnostic.cpp
    src/pnr/route/TraceRouteBackward.cpp
    src/rtl/Conn.cpp
    src/rtl/Inst.cpp
)

target_include_directories(subtype_test
    PRIVATE
        src/clocks
        src/fpga
        src/rtl
        src/common
        src/db
        src/utils
        src/tech
        src/pnr
        src/pnr/route
        libs/jsoncpp/include
        libs/jsoncpp/src/lib_json
)

target_compile_definitions(subtype_test PRIVATE SCALEPNR_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
add_test(NAME fpga.subtypes COMMAND subtype_test)
set_tests_properties(fpga.subtypes PROPERTIES TIMEOUT 600 LABELS database)

add_executable(endpoint_search
    src/tests/fpga/endpoint_search.cpp
    libs/jsoncpp/src/lib_json/json_reader.cpp
    libs/jsoncpp/src/lib_json/json_value.cpp
    libs/jsoncpp/src/lib_json/json_writer.cpp
    src/common/debug.cpp
    src/fpga/Device.cpp
    src/fpga/Crossbar.cpp
    src/fpga/Tile.cpp
    src/fpga/Wire.cpp
    src/pnr/route/FastSearchEndpoints.cpp
    src/pnr/route/RoutePreemption.cpp
    src/pnr/route/TraceRouteForward.cpp
    src/pnr/route/RouteDiagnostic.cpp
    src/pnr/route/TraceRouteBackward.cpp
    src/rtl/Conn.cpp
    src/rtl/Inst.cpp
)

target_include_directories(endpoint_search
    PRIVATE
        src/clocks
        src/fpga
        src/rtl
        src/common
        src/db
        src/utils
        src/tech
        src/pnr
        src/pnr/route
        libs/jsoncpp/include
        libs/jsoncpp/src/lib_json
)

add_test(NAME fpga.bounded_deadend COMMAND endpoint_search bounded_deadend)
set_tests_properties(fpga.bounded_deadend PROPERTIES TIMEOUT 30 RUN_SERIAL TRUE)
add_test(NAME fpga.backward_closed_cycle_deadend COMMAND endpoint_search backward_closed_cycle_deadend)
set_tests_properties(fpga.backward_closed_cycle_deadend PROPERTIES TIMEOUT 30 RUN_SERIAL TRUE)
add_executable(backwards_resolve_test
    src/tests/fpga/backwards_resolve.cpp
    libs/jsoncpp/src/lib_json/json_reader.cpp
    libs/jsoncpp/src/lib_json/json_value.cpp
    libs/jsoncpp/src/lib_json/json_writer.cpp
    src/common/debug.cpp
    src/fpga/Device.cpp
    src/fpga/Crossbar.cpp
    src/fpga/Tile.cpp
    src/fpga/Wire.cpp
    src/pnr/route/FastSearchEndpoints.cpp
    src/pnr/route/RoutePreemption.cpp
    src/pnr/route/TraceRouteForward.cpp
    src/pnr/route/RouteDiagnostic.cpp
    src/pnr/route/TraceRouteBackward.cpp
    src/rtl/Conn.cpp
    src/rtl/Inst.cpp
)

target_include_directories(backwards_resolve_test
    PRIVATE
        src/clocks
        src/fpga
        src/rtl
        src/common
        src/db
        src/utils
        src/tech
        src/pnr
        src/pnr/route
        libs/jsoncpp/include
        libs/jsoncpp/src/lib_json
)

add_test(NAME fpga.backwards_resolve COMMAND backwards_resolve_test)
add_test(NAME fpga.moving_source_trace COMMAND backwards_resolve_test source_trace)
add_test(NAME fpga.backward_typed_ingress COMMAND backwards_resolve_test typed_ingress)
add_test(NAME fpga.backward_midtrace_local COMMAND backwards_resolve_test backward_midtrace_local)
add_test(NAME fpga.backward_remote_local_reservation COMMAND backwards_resolve_test backward_remote_local_reservation)
add_test(NAME fpga.backward_child_return COMMAND backwards_resolve_test backward_child_return)
add_test(NAME fpga.backward_rejected_placement_preserves_src COMMAND backwards_resolve_test backward_rejected_placement_preserves_src)
add_test(NAME fpga.backward_local_successor_return COMMAND backwards_resolve_test backward_local_successor_return)
add_test(NAME fpga.backward_short_hops COMMAND backwards_resolve_test short_hops)
add_test(NAME fpga.destination_forward_child_retry COMMAND backwards_resolve_test forward_child_retry)
add_test(NAME fpga.destination_forward_local_terminal COMMAND backwards_resolve_test forward_local_terminal)
add_test(NAME fpga.destination_forward_resolved_local_src COMMAND backwards_resolve_test forward_resolved_local_src)

add_executable(pnr_db_test
    src/tests/fpga/pnr_db_test.cpp
    libs/jsoncpp/src/lib_json/json_reader.cpp
    libs/jsoncpp/src/lib_json/json_value.cpp
    libs/jsoncpp/src/lib_json/json_writer.cpp
)

target_include_directories(pnr_db_test
    PRIVATE
        src/db
        libs/jsoncpp/include
        libs/jsoncpp/src/lib_json
)

add_test(NAME fpga.pnr_db COMMAND pnr_db_test)

add_executable(visualizer_test
    src/tests/fpga/visualizer_test.cpp
    libs/jsoncpp/src/lib_json/json_reader.cpp
    libs/jsoncpp/src/lib_json/json_value.cpp
    libs/jsoncpp/src/lib_json/json_writer.cpp
    src/common/debug.cpp
    src/fpga/Device.cpp
    src/fpga/Crossbar.cpp
    src/fpga/Tile.cpp
    src/fpga/Wire.cpp
    src/fpga/Visualizer.cpp
    src/rtl/Conn.cpp
    src/rtl/Inst.cpp
)

target_include_directories(visualizer_test
    PRIVATE
        src/clocks
        src/fpga
        src/rtl
        src/common
        src/db
        src/utils
        src/tech
        src/pnr
        libs/jsoncpp/include
        libs/jsoncpp/src/lib_json
)

add_test(NAME fpga.visualizer COMMAND visualizer_test)
target_link_libraries(visualizer_test PUBLIC PNG::PNG)

add_executable(device_format_test
    src/tests/fpga/device_format_test.cpp
    src/common/debug.cpp
)

target_include_directories(device_format_test
    PRIVATE
        src/common
        src/db
        src/fpga
        src/utils
        libs/jsoncpp/include
)

add_test(NAME fpga.device_format COMMAND device_format_test)

add_executable(outline_test
    src/tests/fpga/outline_test.cpp
)

target_include_directories(outline_test
    PRIVATE
        src/pnr/outline
)

add_test(NAME fpga.outline COMMAND outline_test)

add_executable(pin_lookup_cache_test src/tests/fpga/pin_lookup_cache_test.cpp)
target_include_directories(pin_lookup_cache_test PRIVATE src/common src/fpga src/utils)
add_test(NAME fpga.pin_lookup_cache COMMAND pin_lookup_cache_test)

add_executable(arena_test
    src/tests/fpga/arena_test.cpp
    libs/jsoncpp/src/lib_json/json_reader.cpp
    libs/jsoncpp/src/lib_json/json_value.cpp
    libs/jsoncpp/src/lib_json/json_writer.cpp
    src/common/debug.cpp
    src/fpga/Device.cpp
    src/fpga/Crossbar.cpp
    src/fpga/Tile.cpp
    src/fpga/Wire.cpp
    src/fpga/Visualizer.cpp
    src/rtl/Design.cpp
    src/rtl/getInsts.cpp
    src/rtl/getConns.cpp
    src/rtl/Conn.cpp
    src/rtl/Inst.cpp
    src/rtl/PrintDesign.cpp
    src/clocks/Clocks.cpp
    src/clocks/Timings.cpp
    src/tech/Tech.cpp
    src/pnr/EstimateDesign.cpp
    src/pnr/outline/OutlineDesign.cpp
    src/pnr/place/PlaceDesign.cpp
    src/pnr/place/PlaceTiming.cpp
    src/pnr/place/PlaceSorting.cpp
    src/pnr/place/PlaceSwapping.cpp
    src/pnr/route/FastSearchEndpoints.cpp
    src/pnr/route/RoutePreemption.cpp
    src/pnr/route/TraceRouteForward.cpp
    src/pnr/route/RouteDiagnostic.cpp
    src/pnr/route/TraceRouteBackward.cpp
    src/pnr/route/RouteClocks.cpp
    src/pnr/route/RouteVCC.cpp
    src/pnr/route/RouteDesign.cpp
    ${SCALEPNR_RE2_ABSL_SOURCES}
)

target_include_directories(arena_test
    PRIVATE
        src/clocks
        src/fpga
        src/rtl
        src/common
        src/db
        src/utils
        src/tech
        src/pnr
        src/pnr/outline
        src/pnr/place
        src/pnr/route
        libs/jsoncpp/include
        libs/jsoncpp/src/lib_json
        libs/re2
        libs/abseil-cpp
)

add_test(NAME fpga.arena COMMAND arena_test)
add_test(NAME fpga.routing_fail_fast COMMAND arena_test fail_fast)
set_tests_properties(fpga.routing_fail_fast PROPERTIES TIMEOUT 120)
foreach(mode closed open)
    add_test(NAME fpga.destination_triangle_${mode}
        COMMAND grounding_preemption destination_triangle_${mode})
    file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/tests/destination_triangle_${mode}")
    set_tests_properties(fpga.destination_triangle_${mode} PROPERTIES TIMEOUT 30 RUN_SERIAL TRUE
        WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/tests/destination_triangle_${mode}")
endforeach()
foreach(family mux5 mux7 carry register)
    foreach(mode closed open)
        add_test(NAME fpga.destination_triangle_${family}_${mode}
            COMMAND grounding_preemption destination_triangle_${family}_${mode})
        file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/tests/destination_triangle_${family}_${mode}")
        set_tests_properties(fpga.destination_triangle_${family}_${mode} PROPERTIES TIMEOUT 30 RUN_SERIAL TRUE
            WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/tests/destination_triangle_${family}_${mode}")
    endforeach()
endforeach()
foreach(family "" "mux5_" "mux7_" "carry_" "register_")
    foreach(mode closed open)
        add_test(NAME fpga.source_triangle_${family}${mode}
            COMMAND grounding_preemption source_triangle_${family}${mode})
        file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/tests/source_triangle_${family}${mode}")
        set_tests_properties(fpga.source_triangle_${family}${mode} PROPERTIES TIMEOUT 30 RUN_SERIAL TRUE
            WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/tests/source_triangle_${family}${mode}")
    endforeach()
endforeach()
foreach(mode moving control blocked)
    add_test(NAME fpga.source_input_preemption_${mode}
        COMMAND grounding_preemption source_input_preemption_${mode})
    file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/tests/source_input_preemption_${mode}")
    set_tests_properties(fpga.source_input_preemption_${mode} PROPERTIES TIMEOUT 30 RUN_SERIAL TRUE
        WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/tests/source_input_preemption_${mode}")
endforeach()
foreach(mode moving control far blocked work private_conflict repeater cut_replay private_retry)
    add_test(NAME fpga.source_input_branch_preemption_${mode}
        COMMAND grounding_preemption source_input_branch_preemption_${mode})
    file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/tests/source_input_branch_preemption_${mode}")
    set_tests_properties(fpga.source_input_branch_preemption_${mode} PROPERTIES TIMEOUT 30 RUN_SERIAL TRUE
        WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/tests/source_input_branch_preemption_${mode}")
endforeach()
add_test(NAME fpga.routing_active_failure COMMAND arena_test active_failure)
set_tests_properties(fpga.routing_active_failure PROPERTIES TIMEOUT 30 RUN_SERIAL TRUE)
add_test(NAME fpga.target_deadend_commit COMMAND arena_test target_deadend)
add_test(NAME fpga.immediate_docking COMMAND arena_test immediate_docking)
add_test(NAME fpga.fanout_source COMMAND arena_test fanout_source)
add_test(NAME fpga.fanout_spread COMMAND arena_test fanout_spread)
add_test(NAME fpga.fanout_destination COMMAND arena_test fanout_destination)

target_link_libraries(arena_test PUBLIC PNG::PNG)

add_executable(routing_puzzle_test
    src/tests/puzzle/routing_puzzle.cpp
    libs/jsoncpp/src/lib_json/json_reader.cpp
    libs/jsoncpp/src/lib_json/json_value.cpp
    libs/jsoncpp/src/lib_json/json_writer.cpp
    src/common/debug.cpp
    src/fpga/Device.cpp
    src/fpga/Crossbar.cpp
    src/fpga/Tile.cpp
    src/fpga/Wire.cpp
    src/fpga/Visualizer.cpp
    src/rtl/Design.cpp
    src/rtl/getInsts.cpp
    src/rtl/getConns.cpp
    src/rtl/Conn.cpp
    src/rtl/Inst.cpp
    src/rtl/PrintDesign.cpp
    src/clocks/Clocks.cpp
    src/clocks/Timings.cpp
    src/tech/Tech.cpp
    src/pnr/EstimateDesign.cpp
    src/pnr/outline/OutlineDesign.cpp
    src/pnr/place/PlaceDesign.cpp
    src/pnr/place/PlaceTiming.cpp
    src/pnr/place/PlaceSorting.cpp
    src/pnr/place/PlaceSwapping.cpp
    src/pnr/route/FastSearchEndpoints.cpp
    src/pnr/route/RoutePreemption.cpp
    src/pnr/route/TraceRouteForward.cpp
    src/pnr/route/RouteDiagnostic.cpp
    src/pnr/route/TraceRouteBackward.cpp
    src/pnr/route/RouteClocks.cpp
    src/pnr/route/RouteVCC.cpp
    src/pnr/route/RouteDesign.cpp
    ${SCALEPNR_RE2_ABSL_SOURCES}
)

target_include_directories(routing_puzzle_test
    PRIVATE
        src/clocks
        src/fpga
        src/rtl
        src/common
        src/db
        src/utils
        src/tech
        src/pnr
        src/pnr/outline
        src/pnr/place
        src/pnr/route
        libs/jsoncpp/include
        libs/jsoncpp/src/lib_json
        libs/re2
        libs/abseil-cpp
)

# The puzzle ladder adds one routing pressure at each level. Keep the
# Basic-only case first so trunk regressions remain separate from fanout bugs.
add_test(NAME puzzle.routing_basic
    COMMAND routing_puzzle_test 10000 50 50 50 0)
add_test(NAME puzzle.routing
    COMMAND routing_puzzle_test 10000 50 50 50 10)
add_test(NAME puzzle.routing_90
    COMMAND routing_puzzle_test 10000 50 50 90 10)
add_test(NAME puzzle.routing_50k
    COMMAND routing_puzzle_test 50000 100 100 50 4)
add_test(NAME puzzle.routing_50k_90
    COMMAND routing_puzzle_test 50000 100 100 90 4)
add_test(NAME puzzle.routing_fanout_forest
    COMMAND routing_puzzle_test 50000 100 100 50 80 12000)
set_tests_properties(puzzle.routing_basic PROPERTIES TIMEOUT 300)
set_tests_properties(puzzle.routing PROPERTIES TIMEOUT 300)
set_tests_properties(puzzle.routing_90 PROPERTIES TIMEOUT 300)
set_tests_properties(puzzle.routing_50k PROPERTIES TIMEOUT 300)
set_tests_properties(puzzle.routing_50k_90 PROPERTIES TIMEOUT 300)
set_tests_properties(puzzle.routing_fanout_forest PROPERTIES TIMEOUT 300)
set_tests_properties(
    puzzle.routing_basic puzzle.routing puzzle.routing_90
    puzzle.routing_50k puzzle.routing_50k_90 puzzle.routing_fanout_forest
    PROPERTIES LABELS "puzzle")
target_link_libraries(routing_puzzle_test PUBLIC PNG::PNG)

set(PLACING_PUZZLE_SOURCES
    src/tests/puzzle/placing_puzzle.cpp
    libs/jsoncpp/src/lib_json/json_reader.cpp
    libs/jsoncpp/src/lib_json/json_value.cpp
    libs/jsoncpp/src/lib_json/json_writer.cpp
    src/common/debug.cpp
    src/fpga/Device.cpp
    src/fpga/Crossbar.cpp
    src/fpga/Tile.cpp
    src/fpga/Wire.cpp
    src/fpga/Visualizer.cpp
    src/rtl/Design.cpp
    src/rtl/getInsts.cpp
    src/rtl/getConns.cpp
    src/rtl/Conn.cpp
    src/rtl/Inst.cpp
    src/rtl/PrintDesign.cpp
    src/clocks/Clocks.cpp
    src/clocks/Timings.cpp
    src/tech/Tech.cpp
    src/pnr/EstimateDesign.cpp
    src/pnr/outline/OutlineDesign.cpp
    src/pnr/place/PlaceDesign.cpp
    src/pnr/place/PlaceTiming.cpp
    src/pnr/place/PlaceSorting.cpp
    src/pnr/place/PlaceSwapping.cpp
    src/pnr/route/FastSearchEndpoints.cpp
    src/pnr/route/RoutePreemption.cpp
    src/pnr/route/TraceRouteForward.cpp
    src/pnr/route/RouteDiagnostic.cpp
    src/pnr/route/TraceRouteBackward.cpp
    src/pnr/route/RouteClocks.cpp
    src/pnr/route/RouteVCC.cpp
    src/pnr/route/RouteDesign.cpp
    ${SCALEPNR_RE2_ABSL_SOURCES}
)

function(configure_placing_puzzle_target target)
    add_executable(${target} ${PLACING_PUZZLE_SOURCES})
    target_include_directories(${target} PRIVATE
        src/clocks
        src/fpga
        src/rtl
        src/common
        src/db
        src/utils
        src/tech
        src/pnr
        src/pnr/outline
        src/pnr/place
        src/pnr/route
        libs/jsoncpp/include
        libs/jsoncpp/src/lib_json
        libs/re2
        libs/abseil-cpp
    )
    target_link_libraries(${target} PUBLIC PNG::PNG)
endfunction()

configure_placing_puzzle_target(placing_puzzle_test)
configure_placing_puzzle_target(placing_puzzle_100_test)

add_test(NAME puzzle.placing COMMAND placing_puzzle_test 12 50)
set_tests_properties(puzzle.placing PROPERTIES TIMEOUT 300 LABELS "puzzle")
add_test(NAME puzzle.placing_50x50 COMMAND placing_puzzle_test 50 50)
set_tests_properties(
    puzzle.placing_50x50
    PROPERTIES TIMEOUT 300 LABELS "puzzle")
add_test(NAME puzzle.placing_100x100 COMMAND placing_puzzle_100_test 100 50)
set_tests_properties(
    puzzle.placing_100x100
    PROPERTIES TIMEOUT 600 LABELS "puzzle")
add_test(NAME puzzle.placing_100x100_2clocks COMMAND placing_puzzle_100_test 100 50 2)
set_tests_properties(
    puzzle.placing_100x100_2clocks
    PROPERTIES TIMEOUT 600 LABELS "puzzle;multiclock")
# Fixed optimization deadlines make search quality sensitive to contention.
# Keep these stress tests isolated without relaxing their timing assertions.
set_tests_properties(
    puzzle.placing_100x100 puzzle.placing_100x100_2clocks
    PROPERTIES RUN_SERIAL TRUE)
# Fast coverage of clock-domain generation and retention through the same flow.
add_test(NAME puzzle.placing_2clocks COMMAND placing_puzzle_100_test 12 50 2)
set_tests_properties(
    puzzle.placing_2clocks
    PROPERTIES TIMEOUT 60 LABELS "puzzle;multiclock")

add_executable(repair_prefixes_test
    src/tests/fpga/repair_prefixes.cpp
    libs/jsoncpp/src/lib_json/json_reader.cpp
    libs/jsoncpp/src/lib_json/json_value.cpp
    libs/jsoncpp/src/lib_json/json_writer.cpp
    src/common/debug.cpp
    src/fpga/Device.cpp
    src/fpga/Crossbar.cpp
    src/fpga/Tile.cpp
    src/fpga/Wire.cpp
    src/fpga/Visualizer.cpp
    src/rtl/Design.cpp
    src/rtl/getInsts.cpp
    src/rtl/getConns.cpp
    src/rtl/Conn.cpp
    src/rtl/Inst.cpp
    src/rtl/PrintDesign.cpp
    src/clocks/Clocks.cpp
    src/clocks/Timings.cpp
    src/tech/Tech.cpp
    src/pnr/EstimateDesign.cpp
    src/pnr/outline/OutlineDesign.cpp
    src/pnr/place/PlaceDesign.cpp
    src/pnr/place/PlaceTiming.cpp
    src/pnr/place/PlaceSorting.cpp
    src/pnr/place/PlaceSwapping.cpp
    src/pnr/route/FastSearchEndpoints.cpp
    src/pnr/route/RoutePreemption.cpp
    src/pnr/route/TraceRouteForward.cpp
    src/pnr/route/RouteDiagnostic.cpp
    src/pnr/route/TraceRouteBackward.cpp
    src/pnr/route/RouteClocks.cpp
    src/pnr/route/RouteVCC.cpp
    src/pnr/route/RouteDesign.cpp
    ${SCALEPNR_RE2_ABSL_SOURCES}
)

target_include_directories(repair_prefixes_test
    PRIVATE
        src/clocks
        src/fpga
        src/rtl
        src/common
        src/db
        src/utils
        src/tech
        src/pnr
        src/pnr/outline
        src/pnr/place
        src/pnr/route
        libs/jsoncpp/include
        libs/jsoncpp/src/lib_json
        libs/re2
        libs/abseil-cpp
)

add_test(NAME fpga.repair_prefixes COMMAND repair_prefixes_test)
target_link_libraries(repair_prefixes_test PUBLIC PNG::PNG)

add_executable(place_timing_test
    src/tests/placing/place_timing.cpp
    libs/jsoncpp/src/lib_json/json_reader.cpp
    libs/jsoncpp/src/lib_json/json_value.cpp
    libs/jsoncpp/src/lib_json/json_writer.cpp
    src/common/debug.cpp
    src/fpga/Device.cpp
    src/fpga/Crossbar.cpp
    src/fpga/Tile.cpp
    src/fpga/Wire.cpp
    src/fpga/Visualizer.cpp
    src/rtl/Design.cpp
    src/rtl/getInsts.cpp
    src/rtl/getConns.cpp
    src/rtl/Conn.cpp
    src/rtl/Inst.cpp
    src/rtl/PrintDesign.cpp
    src/clocks/Clocks.cpp
    src/clocks/Timings.cpp
    src/tech/Tech.cpp
    src/pnr/EstimateDesign.cpp
    src/pnr/outline/OutlineDesign.cpp
    src/pnr/place/PlaceDesign.cpp
    src/pnr/place/PlaceTiming.cpp
    src/pnr/place/PlaceSorting.cpp
    src/pnr/place/PlaceSwapping.cpp
    src/pnr/route/FastSearchEndpoints.cpp
    src/pnr/route/RoutePreemption.cpp
    src/pnr/route/TraceRouteForward.cpp
    src/pnr/route/RouteDiagnostic.cpp
    src/pnr/route/TraceRouteBackward.cpp
    src/pnr/route/RouteClocks.cpp
    src/pnr/route/RouteVCC.cpp
    src/pnr/route/RouteDesign.cpp
    ${SCALEPNR_RE2_ABSL_SOURCES}
)

target_include_directories(place_timing_test
    PRIVATE
        src/clocks
        src/fpga
        src/rtl
        src/common
        src/db
        src/utils
        src/tech
        src/pnr
        src/pnr/outline
        src/pnr/place
        src/pnr/route
        libs/jsoncpp/include
        libs/jsoncpp/src/lib_json
        libs/re2
        libs/abseil-cpp
)

add_test(NAME placing.timing COMMAND place_timing_test)
add_test(NAME placing.input_routing_pressure COMMAND place_timing_test routing_pressure)
set_tests_properties(placing.input_routing_pressure PROPERTIES TIMEOUT 60 LABELS placing)
target_link_libraries(place_timing_test PUBLIC PNG::PNG)

# Exercise the real Tcl clock commands and the same engines used by placement
# and routing. Keep clock regressions independent of large puzzle runtimes.
get_target_property(MULTI_CLOCK_SOURCES place_timing_test SOURCES)
list(REMOVE_ITEM MULTI_CLOCK_SOURCES src/tests/placing/place_timing.cpp)
add_executable(multi_clock_test src/tests/placing/multi_clock.cpp
    src/tcl/create_clock_cmd.cpp src/tcl/get_ports_cmd.cpp ${MULTI_CLOCK_SOURCES})
get_target_property(MULTI_CLOCK_INCLUDES scalepnr INCLUDE_DIRECTORIES)
target_include_directories(multi_clock_test PRIVATE ${MULTI_CLOCK_INCLUDES})
target_link_libraries(multi_clock_test PRIVATE PNG::PNG tcl_imported)
add_dependencies(multi_clock_test tcl)
if(WIN32)
    target_link_libraries(multi_clock_test PRIVATE stdc++exp.lib ws2_32.lib Netapi32.lib Userenv.lib)
else()
    target_link_libraries(multi_clock_test PRIVATE stdc++exp pthread dl)
endif()
foreach(mode tcl timing max_delay estimate placement routing routing_conflict incremental_routing flow packing ambiguous_clock sorting swapping max_delay_sorting max_delay_swapping data_routing)
    add_test(NAME multi_clock.${mode} COMMAND multi_clock_test ${mode})
    set_tests_properties(multi_clock.${mode} PROPERTIES TIMEOUT 60)
endforeach()

add_executable(swapping_placing_test
    src/tests/placing/swapping_placing.cpp
    libs/jsoncpp/src/lib_json/json_reader.cpp
    libs/jsoncpp/src/lib_json/json_value.cpp
    libs/jsoncpp/src/lib_json/json_writer.cpp
    src/common/debug.cpp
    src/fpga/Device.cpp
    src/fpga/Crossbar.cpp
    src/fpga/Tile.cpp
    src/fpga/Wire.cpp
    src/fpga/Visualizer.cpp
    src/rtl/Design.cpp
    src/rtl/getInsts.cpp
    src/rtl/getConns.cpp
    src/rtl/Conn.cpp
    src/rtl/Inst.cpp
    src/rtl/PrintDesign.cpp
    src/clocks/Clocks.cpp
    src/clocks/Timings.cpp
    src/tech/Tech.cpp
    src/pnr/EstimateDesign.cpp
    src/pnr/outline/OutlineDesign.cpp
    src/pnr/place/PlaceDesign.cpp
    src/pnr/place/PlaceTiming.cpp
    src/pnr/place/PlaceSorting.cpp
    src/pnr/place/PlaceSwapping.cpp
    src/pnr/route/FastSearchEndpoints.cpp
    src/pnr/route/RoutePreemption.cpp
    src/pnr/route/TraceRouteForward.cpp
    src/pnr/route/RouteDiagnostic.cpp
    src/pnr/route/TraceRouteBackward.cpp
    src/pnr/route/RouteClocks.cpp
    src/pnr/route/RouteVCC.cpp
    src/pnr/route/RouteDesign.cpp
    ${SCALEPNR_RE2_ABSL_SOURCES}
)

target_include_directories(swapping_placing_test
    PRIVATE
        src/clocks
        src/fpga
        src/rtl
        src/common
        src/db
        src/utils
        src/tech
        src/pnr
        src/pnr/outline
        src/pnr/place
        src/pnr/route
        libs/jsoncpp/include
        libs/jsoncpp/src/lib_json
        libs/re2
        libs/abseil-cpp
)

add_test(NAME placing.swapping COMMAND swapping_placing_test)
target_link_libraries(swapping_placing_test PUBLIC PNG::PNG)

add_executable(sorting_placing_test
    src/tests/placing/sorting_placing.cpp
    libs/jsoncpp/src/lib_json/json_reader.cpp
    libs/jsoncpp/src/lib_json/json_value.cpp
    libs/jsoncpp/src/lib_json/json_writer.cpp
    src/common/debug.cpp
    src/fpga/Device.cpp
    src/fpga/Crossbar.cpp
    src/fpga/Tile.cpp
    src/fpga/Wire.cpp
    src/fpga/Visualizer.cpp
    src/rtl/Design.cpp
    src/rtl/getInsts.cpp
    src/rtl/getConns.cpp
    src/rtl/Conn.cpp
    src/rtl/Inst.cpp
    src/rtl/PrintDesign.cpp
    src/clocks/Clocks.cpp
    src/clocks/Timings.cpp
    src/tech/Tech.cpp
    src/pnr/EstimateDesign.cpp
    src/pnr/outline/OutlineDesign.cpp
    src/pnr/place/PlaceDesign.cpp
    src/pnr/place/PlaceTiming.cpp
    src/pnr/place/PlaceSorting.cpp
    src/pnr/place/PlaceSwapping.cpp
    src/pnr/route/FastSearchEndpoints.cpp
    src/pnr/route/RoutePreemption.cpp
    src/pnr/route/TraceRouteForward.cpp
    src/pnr/route/RouteDiagnostic.cpp
    src/pnr/route/TraceRouteBackward.cpp
    src/pnr/route/RouteClocks.cpp
    src/pnr/route/RouteVCC.cpp
    src/pnr/route/RouteDesign.cpp
    ${SCALEPNR_RE2_ABSL_SOURCES}
)

target_include_directories(sorting_placing_test
    PRIVATE
        src/clocks
        src/fpga
        src/rtl
        src/common
        src/db
        src/utils
        src/tech
        src/pnr
        src/pnr/outline
        src/pnr/place
        src/pnr/route
        libs/jsoncpp/include
        libs/jsoncpp/src/lib_json
        libs/re2
        libs/abseil-cpp
)

add_test(NAME placing.sorting COMMAND sorting_placing_test)
add_test(NAME placing.sorting_pending_timing COMMAND sorting_placing_test pending_timing)
add_test(NAME placing.sorting_tied_progress COMMAND sorting_placing_test tie_convergence)
target_link_libraries(sorting_placing_test PUBLIC PNG::PNG)

add_executable(estimate_design_test
    src/tests/placing/estimate_design.cpp
    src/common/debug.cpp
    src/rtl/Conn.cpp
    src/rtl/Inst.cpp
    src/pnr/EstimateDesign.cpp
)

target_include_directories(estimate_design_test
    PRIVATE
        src/clocks
        src/fpga
        src/rtl
        src/common
        src/db
        src/utils
        src/tech
        src/pnr
        src/pnr/outline
        src/pnr/place
        src/pnr/route
        libs/jsoncpp/include
        libs/jsoncpp/src/lib_json
        libs/re2
        libs/abseil-cpp
)

add_test(NAME placing.estimate_design COMMAND estimate_design_test)
add_test(NAME placing.estimate_design.deep COMMAND estimate_design_test deep)
add_test(NAME placing.estimate_design.deep_bunches COMMAND estimate_design_test deep_bunches)
set_tests_properties(placing.estimate_design.deep PROPERTIES TIMEOUT 30)
target_link_libraries(estimate_design_test PUBLIC PNG::PNG)

add_executable(outline_design_test
    src/tests/placing/outline_design.cpp
    libs/jsoncpp/src/lib_json/json_reader.cpp
    libs/jsoncpp/src/lib_json/json_value.cpp
    libs/jsoncpp/src/lib_json/json_writer.cpp
    src/common/debug.cpp
    src/fpga/Device.cpp
    src/fpga/Crossbar.cpp
    src/fpga/Tile.cpp
    src/fpga/Wire.cpp
    src/fpga/Visualizer.cpp
    src/rtl/Design.cpp
    src/rtl/getInsts.cpp
    src/rtl/getConns.cpp
    src/rtl/Conn.cpp
    src/rtl/Inst.cpp
    src/rtl/PrintDesign.cpp
    src/clocks/Clocks.cpp
    src/clocks/Timings.cpp
    src/tech/Tech.cpp
    src/pnr/EstimateDesign.cpp
    src/pnr/outline/OutlineDesign.cpp
    src/pnr/place/PlaceDesign.cpp
    src/pnr/place/PlaceTiming.cpp
    src/pnr/place/PlaceSorting.cpp
    src/pnr/place/PlaceSwapping.cpp
    src/pnr/route/FastSearchEndpoints.cpp
    src/pnr/route/RoutePreemption.cpp
    src/pnr/route/TraceRouteForward.cpp
    src/pnr/route/RouteDiagnostic.cpp
    src/pnr/route/TraceRouteBackward.cpp
    src/pnr/route/RouteClocks.cpp
    src/pnr/route/RouteVCC.cpp
    src/pnr/route/RouteDesign.cpp
    ${SCALEPNR_RE2_ABSL_SOURCES}
)

target_include_directories(outline_design_test
    PRIVATE
        src/clocks
        src/fpga
        src/rtl
        src/common
        src/db
        src/utils
        src/tech
        src/pnr
        src/pnr/outline
        src/pnr/place
        src/pnr/route
        libs/jsoncpp/include
        libs/jsoncpp/src/lib_json
        libs/re2
        libs/abseil-cpp
)

add_test(NAME placing.outline_design COMMAND outline_design_test directional)
add_test(NAME placing.outline_design.memory COMMAND outline_design_test memory)
add_test(NAME placing.outline_design.anchored_capacity COMMAND outline_design_test capacity)
add_test(NAME placing.outline_design.deep_bunch_traversal COMMAND outline_design_test deep_bunch_traversal)
add_test(NAME placing.outline_design.deep_shared_comb COMMAND outline_design_test deep_shared_comb)
add_test(NAME placing.outline_design.100Kcells COMMAND outline_design_test 100Kcells)
target_link_libraries(outline_design_test PUBLIC PNG::PNG)

add_executable(outline_attractor_test
    src/tests/placing/outline_attractor.cpp
    libs/jsoncpp/src/lib_json/json_reader.cpp
    libs/jsoncpp/src/lib_json/json_value.cpp
    libs/jsoncpp/src/lib_json/json_writer.cpp
    src/common/debug.cpp
    src/fpga/Device.cpp
    src/fpga/Crossbar.cpp
    src/fpga/Tile.cpp
    src/fpga/Wire.cpp
    src/fpga/Visualizer.cpp
    src/rtl/Design.cpp
    src/rtl/getInsts.cpp
    src/rtl/getConns.cpp
    src/rtl/Conn.cpp
    src/rtl/Inst.cpp
    src/rtl/PrintDesign.cpp
    src/clocks/Clocks.cpp
    src/clocks/Timings.cpp
    src/tech/Tech.cpp
    src/pnr/EstimateDesign.cpp
    src/pnr/outline/OutlineDesign.cpp
    src/pnr/place/PlaceDesign.cpp
    src/pnr/place/PlaceTiming.cpp
    src/pnr/place/PlaceSorting.cpp
    src/pnr/place/PlaceSwapping.cpp
    src/pnr/route/FastSearchEndpoints.cpp
    src/pnr/route/RoutePreemption.cpp
    src/pnr/route/TraceRouteForward.cpp
    src/pnr/route/RouteDiagnostic.cpp
    src/pnr/route/TraceRouteBackward.cpp
    src/pnr/route/RouteClocks.cpp
    src/pnr/route/RouteVCC.cpp
    src/pnr/route/RouteDesign.cpp
    ${SCALEPNR_RE2_ABSL_SOURCES}
)

target_include_directories(outline_attractor_test
    PRIVATE
        src/clocks
        src/fpga
        src/rtl
        src/common
        src/db
        src/utils
        src/tech
        src/pnr
        src/pnr/outline
        src/pnr/place
        src/pnr/route
        libs/jsoncpp/include
        libs/jsoncpp/src/lib_json
        libs/re2
        libs/abseil-cpp
)

add_test(NAME placing.outline_attractor COMMAND outline_attractor_test)
add_test(NAME placing.outline_attractor.path_span COMMAND outline_attractor_test span)
add_test(NAME placing.outline_attractor.comb_direction COMMAND outline_attractor_test comb)
target_link_libraries(outline_attractor_test PUBLIC PNG::PNG)

get_target_property(PNR_TEST_SOURCES moving_test SOURCES)
list(REMOVE_ITEM PNR_TEST_SOURCES src/tests/fpga/moving_test.cpp)
get_target_property(PNR_TEST_INCLUDES moving_test INCLUDE_DIRECTORIES)
add_executable(pnr_test src/tests/pnr/pnr.cpp src/tests/placing/place_routing.cpp src/pnr/pnr.cpp ${PNR_TEST_SOURCES})
target_include_directories(pnr_test PRIVATE ${PNR_TEST_INCLUDES})
target_link_libraries(pnr_test PUBLIC PNG::PNG)
add_test(NAME pnr.plan COMMAND pnr_test planner)
add_test(NAME pnr.shared_cone COMMAND pnr_test shared_cone)
set_tests_properties(pnr.shared_cone PROPERTIES TIMEOUT 30)
add_test(NAME pnr.shared_cone_scale COMMAND pnr_test shared_cone_scale)
set_tests_properties(pnr.shared_cone_scale PROPERTIES TIMEOUT 90)
add_test(NAME pnr.carry_chain_placement COMMAND pnr_test carry_chain_placement)
set_tests_properties(pnr.carry_chain_placement PROPERTIES TIMEOUT 30)
add_test(NAME placing.routing_pressure COMMAND pnr_test routing_pressure)
add_test(NAME pnr.routing_aware COMMAND pnr_test routing_aware)
add_test(NAME pnr.duplicate_rectangle COMMAND pnr_test duplicate_rectangle)
set_tests_properties(pnr.duplicate_rectangle PROPERTIES TIMEOUT 30)
add_test(NAME pnr.preview_capacity_skip COMMAND pnr_test preview_capacity_skip)
set_tests_properties(pnr.preview_capacity_skip PROPERTIES TIMEOUT 30)
add_test(NAME pnr.incremental COMMAND pnr_test incremental)
add_test(NAME pnr.failure COMMAND pnr_test failure)
add_test(NAME pnr.clock COMMAND pnr_test clock)
add_test(NAME pnr.clock_batch COMMAND pnr_test clock_batch)
add_test(NAME pnr.clock_cleanup COMMAND pnr_test clock_cleanup)
add_test(NAME pnr.clock_fail_fast COMMAND pnr_test clock_fail_fast)
add_test(NAME pnr.clock_src_deadend COMMAND pnr_test clock_src_deadend)
set_tests_properties(pnr.clock_cleanup PROPERTIES TIMEOUT 60)
set_tests_properties(pnr.clock_batch PROPERTIES TIMEOUT 60)
add_test(NAME pnr.constants COMMAND pnr_test constants)
add_test(NAME pnr.moving_constant_alias COMMAND pnr_test moving_constant_alias)
add_test(NAME pnr.mesh COMMAND pnr_test mesh)
add_test(NAME pnr.mesh_fanout COMMAND pnr_test mesh_fanout)
add_test(NAME pnr.moving_deferred COMMAND pnr_test moving_deferred)
add_test(NAME pnr.run_budget COMMAND pnr_test run_budget)
set_tests_properties(pnr.run_budget PROPERTIES TIMEOUT 60)
set_tests_properties(pnr.moving_deferred PROPERTIES TIMEOUT 60)
add_test(NAME pnr.tcl COMMAND scalepnr ${CMAKE_CURRENT_SOURCE_DIR}/src/tests/pnr/pnr.tcl)
set_tests_properties(pnr.tcl PROPERTIES TIMEOUT 30
    ENVIRONMENT "TCL_LIBRARY=${CMAKE_CURRENT_SOURCE_DIR}/libs/tcl8.6.14/library")
set_tests_properties(pnr.plan pnr.incremental pnr.failure pnr.clock pnr.constants pnr.mesh pnr.mesh_fanout PROPERTIES TIMEOUT 60)

if(WIN32)
target_link_libraries(pnr_test PUBLIC stdc++exp.lib)
target_link_libraries(routing_test PUBLIC stdc++exp.lib)
target_link_libraries(grounding_preemption PUBLIC stdc++exp.lib)
target_link_libraries(moving_test PUBLIC stdc++exp.lib)
target_link_libraries(packing_test PUBLIC stdc++exp.lib)
target_link_libraries(passthrough_test PUBLIC stdc++exp.lib)
target_link_libraries(clock_routing_test PUBLIC stdc++exp.lib)
target_link_libraries(angle_priority PUBLIC stdc++exp.lib)
target_link_libraries(source_order_collision_test PUBLIC stdc++exp.lib)
target_link_libraries(cb_names_test PUBLIC stdc++exp.lib)
target_link_libraries(dst_by_src_test PUBLIC stdc++exp.lib)
target_link_libraries(subtype_test PUBLIC stdc++exp.lib)
target_link_libraries(endpoint_search PUBLIC stdc++exp.lib)
target_link_libraries(backwards_resolve_test PUBLIC stdc++exp.lib)
target_link_libraries(pnr_db_test PUBLIC stdc++exp.lib)
target_link_libraries(visualizer_test PUBLIC stdc++exp.lib)
target_link_libraries(arena_test PUBLIC stdc++exp.lib)
target_link_libraries(routing_puzzle_test PUBLIC stdc++exp.lib)
target_link_libraries(placing_puzzle_test PUBLIC stdc++exp.lib)
target_link_libraries(placing_puzzle_100_test PUBLIC stdc++exp.lib)
target_link_libraries(repair_prefixes_test PUBLIC stdc++exp.lib)
target_link_libraries(outline_test PUBLIC stdc++exp.lib)
target_link_libraries(pin_lookup_cache_test PUBLIC stdc++exp.lib)
target_link_libraries(place_timing_test PUBLIC stdc++exp.lib)
target_link_libraries(swapping_placing_test PUBLIC stdc++exp.lib)
target_link_libraries(sorting_placing_test PUBLIC stdc++exp.lib)
target_link_libraries(estimate_design_test PUBLIC stdc++exp.lib)
target_link_libraries(outline_design_test PUBLIC stdc++exp.lib)
target_link_libraries(outline_attractor_test PUBLIC stdc++exp.lib)
else()
target_link_libraries(pnr_test PUBLIC stdc++exp)
target_link_libraries(routing_test PUBLIC stdc++exp)
target_link_libraries(grounding_preemption PUBLIC stdc++exp)
target_link_libraries(moving_test PUBLIC stdc++exp)
target_link_libraries(packing_test PUBLIC stdc++exp)
target_link_libraries(passthrough_test PUBLIC stdc++exp)
target_link_libraries(clock_routing_test PUBLIC stdc++exp)
target_link_libraries(angle_priority PUBLIC stdc++exp)
target_link_libraries(source_order_collision_test PUBLIC stdc++exp)
target_link_libraries(cb_names_test PUBLIC stdc++exp)
target_link_libraries(dst_by_src_test PUBLIC stdc++exp)
target_link_libraries(subtype_test PUBLIC stdc++exp)
target_link_libraries(endpoint_search PUBLIC stdc++exp)
target_link_libraries(backwards_resolve_test PUBLIC stdc++exp)
target_link_libraries(pnr_db_test PUBLIC stdc++exp)
target_link_libraries(visualizer_test PUBLIC stdc++exp)
target_link_libraries(arena_test PUBLIC stdc++exp)
target_link_libraries(routing_puzzle_test PUBLIC stdc++exp)
target_link_libraries(placing_puzzle_test PUBLIC stdc++exp)
target_link_libraries(placing_puzzle_100_test PUBLIC stdc++exp)
target_link_libraries(repair_prefixes_test PUBLIC stdc++exp)
target_link_libraries(outline_test PUBLIC stdc++exp)
target_link_libraries(pin_lookup_cache_test PUBLIC stdc++exp)
target_link_libraries(place_timing_test PUBLIC stdc++exp)
target_link_libraries(swapping_placing_test PUBLIC stdc++exp)
target_link_libraries(sorting_placing_test PUBLIC stdc++exp)
target_link_libraries(estimate_design_test PUBLIC stdc++exp)
target_link_libraries(outline_design_test PUBLIC stdc++exp)
target_link_libraries(outline_attractor_test PUBLIC stdc++exp)
endif()

# Numeric route search uses the bundled Abseil hash table. Provide
# that dependency and the routing implementation to lightweight fabric fixtures.
add_library(scalepnr_search_hash STATIC
    libs/abseil-cpp/absl/container/internal/raw_hash_set.cc
    libs/abseil-cpp/absl/base/internal/throw_delegate.cc
    libs/abseil-cpp/absl/hash/internal/hash.cc
    libs/abseil-cpp/absl/hash/internal/low_level_hash.cc
    libs/abseil-cpp/absl/hash/internal/city.cc
)
target_include_directories(scalepnr_search_hash PUBLIC libs/abseil-cpp)
# Small Crossbar fixtures use the local selectors without linking the Device search.
set_property(SOURCE src/pnr/route/FastSearch.cpp APPEND PROPERTY
    COMPILE_DEFINITIONS
        "$<$<BOOL:$<TARGET_PROPERTY:SCALEPNR_WITH_DEVICE_SEARCH>>:SCALEPNR_DEVICE_ROUTE_SEARCH>")
# Scheduler-facing preemption also needs RouteDesign's task queue and stage state.
set_property(SOURCE src/pnr/route/RoutePreemption.cpp APPEND PROPERTY
    COMPILE_DEFINITIONS
        "$<$<BOOL:$<TARGET_PROPERTY:SCALEPNR_WITH_ROUTE_DESIGN>>:SCALEPNR_ROUTE_DESIGN_PREEMPTION>")
set_property(SOURCE src/pnr/route/RouteDump.cpp APPEND PROPERTY
    COMPILE_DEFINITIONS
        "$<$<BOOL:$<TARGET_PROPERTY:SCALEPNR_WITH_ROUTE_DESIGN>>:SCALEPNR_ROUTE_DESIGN_DUMP>")
get_property(scalepnr_targets DIRECTORY PROPERTY BUILDSYSTEM_TARGETS)
find_package(Threads REQUIRED)
foreach(target IN LISTS scalepnr_targets)
    get_target_property(target_sources ${target} SOURCES)
    if("src/pnr/route/RouteDesign.cpp" IN_LIST target_sources)
        set_property(TARGET ${target} PROPERTY SCALEPNR_WITH_ROUTE_DESIGN TRUE)
        target_sources(${target} PRIVATE
            src/pnr/route/RouteFanouts.cpp src/pnr/route/RouteMoving.cpp)
        target_link_libraries(${target} PRIVATE Threads::Threads)
    endif()
    if("src/fpga/Crossbar.cpp" IN_LIST target_sources)
        target_sources(${target} PRIVATE
            src/pnr/route/FastSearch.cpp
            src/pnr/route/LocalSearch.cpp)
        target_include_directories(${target} PRIVATE
            src/pnr/route libs/abseil-cpp)
    endif()
    if("src/fpga/Wire.cpp" IN_LIST target_sources)
        set_property(TARGET ${target} PROPERTY SCALEPNR_WITH_DEVICE_SEARCH TRUE)
        foreach(route_source FastSearchEndpoints RouteHelpers RoutePreemption TraceRouteForward RouteDiagnostic RouteDump TraceRouteBackward)
            set(route_file "src/pnr/route/${route_source}.cpp")
            if(NOT route_file IN_LIST target_sources)
                target_sources(${target} PRIVATE ${route_file})
            endif()
        endforeach()
        target_link_libraries(${target} PRIVATE scalepnr_search_hash)
    endif()
endforeach()

foreach(case destination_prefix_alternate_output destination_prefix_alternate_output_closed destination_prefix_alternate_output_protected destination_prefix_alternate_output_unmapped)
    add_test(NAME fpga.${case} COMMAND grounding_preemption ${case})
    set_tests_properties(fpga.${case} PROPERTIES TIMEOUT 30 RUN_SERIAL TRUE)
endforeach()

foreach(case destination_retained_shared_ce destination_retained_shared_ce_foreign)
    add_test(NAME fpga.${case} COMMAND grounding_preemption ${case})
    set_tests_properties(fpga.${case} PROPERTIES TIMEOUT 30 RUN_SERIAL TRUE)
endforeach()





add_test(NAME fpga.cut_preview_work COMMAND grounding_preemption cut_preview_work)
set_tests_properties(fpga.cut_preview_work PROPERTIES TIMEOUT 30 RUN_SERIAL TRUE)
add_test(NAME fpga.owner_working_set COMMAND grounding_preemption owner_working_set)
set_tests_properties(fpga.owner_working_set PROPERTIES TIMEOUT 30 RUN_SERIAL TRUE)









add_test(NAME fpga.retired_local_pin_release COMMAND grounding_preemption retired_local_pin 0)
set_tests_properties(fpga.retired_local_pin_release PROPERTIES TIMEOUT 30 RUN_SERIAL TRUE)

add_test(NAME fpga.retired_local_pin_alias_release COMMAND grounding_preemption retired_local_pin 1)
set_tests_properties(fpga.retired_local_pin_alias_release PROPERTIES TIMEOUT 30 RUN_SERIAL TRUE)

add_test(NAME fpga.retired_local_pin_tree COMMAND grounding_preemption retired_local_pin 2)
set_tests_properties(fpga.retired_local_pin_tree PROPERTIES TIMEOUT 30 RUN_SERIAL TRUE)

add_test(NAME fpga.retired_local_pin_alias_tree COMMAND grounding_preemption retired_local_pin 3)
set_tests_properties(fpga.retired_local_pin_alias_tree PROPERTIES TIMEOUT 30 RUN_SERIAL TRUE)
# Synthesized, technology-independent RTL placement acceptance suite.
add_subdirectory(tests/placing)
add_subdirectory(tests/routing)

add_test(NAME fpga.directional_deadend_destination COMMAND grounding_preemption directional_deadend_destination)
set_tests_properties(fpga.directional_deadend_destination PROPERTIES TIMEOUT 120)
add_test(NAME fpga.backward_dst_deadends COMMAND grounding_preemption backward_dst_deadends)
set_tests_properties(fpga.backward_dst_deadends PROPERTIES TIMEOUT 120)
add_test(NAME fpga.takeoff_dst_deadends COMMAND grounding_preemption takeoff_dst_deadends)
set_tests_properties(fpga.takeoff_dst_deadends PROPERTIES TIMEOUT 120)

# Root test registrations use src/tests except for the backend script suite.
# Child directories register and label their own tests.
get_property(src_regression_tests DIRECTORY PROPERTY TESTS)
list(REMOVE_ITEM src_regression_tests backend.scripts)
if(src_regression_tests)
    set_property(TEST ${src_regression_tests} APPEND PROPERTY LABELS regression)
endif()
