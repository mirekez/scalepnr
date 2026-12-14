option(SCALEPNR_SYNTH_ROUTING_TESTS "Enable long Artix-7 synthesized routing tests" OFF)
if(NOT SCALEPNR_SYNTH_ROUTING_TESTS)
    return()
endif()
find_package(Python3 COMPONENTS Interpreter REQUIRED)
find_program(SCALEPNR_YOSYS NAMES yosys HINTS "${CMAKE_SOURCE_DIR}/.conda/bin" REQUIRED)
set(designs "${CMAKE_CURRENT_SOURCE_DIR}/../placing")
add_test(NAME routing.replay.1k.map_reduce_driver_move
    COMMAND "${Python3_EXECUTABLE}"
        "${CMAKE_CURRENT_SOURCE_DIR}/replay/map_reduce_driver_move.py"
        --scalepnr $<TARGET_FILE:scalepnr>
        --work "${CMAKE_CURRENT_BINARY_DIR}/replay/map_reduce_driver_move")
set_tests_properties(routing.replay.1k.map_reduce_driver_move PROPERTIES
    TIMEOUT 600 LABELS "routing;replay;1k" RESOURCE_LOCK routing_artix7_memory)

foreach(size 1k 5k 10k 30k 50k 80k 100k)
    foreach(variant "" "2clk/")
        file(READ "${designs}/${size}/${variant}manifest.json" manifest)
        string(JSON families LENGTH "${manifest}")
        math(EXPR last "${families} - 1")
        foreach(i RANGE 0 ${last})
            string(JSON family MEMBER "${manifest}" ${i})
            string(REPLACE "/" "." prefix "${variant}")
            set(name "routing.synth.${size}.${prefix}${family}")
            add_test(NAME "${name}" COMMAND "${Python3_EXECUTABLE}"
                "${CMAKE_CURRENT_SOURCE_DIR}/run.py" --yosys "${SCALEPNR_YOSYS}"
                --scalepnr $<TARGET_FILE:scalepnr>
                --source "${designs}/${size}/${variant}${family}.sv"
                --work "${CMAKE_CURRENT_BINARY_DIR}/${size}/${variant}${family}")
            set_tests_properties("${name}" PROPERTIES TIMEOUT 21600
                LABELS "routing;long;${size}" RESOURCE_LOCK routing_artix7_memory)
            if(variant)
                set_property(TEST "${name}" APPEND PROPERTY LABELS 2clk)
            endif()
        endforeach()
    endforeach()
    if(size MATCHES "^(5k|10k|50k|100k)$")
        foreach(variant "" "2clk/")
            string(REPLACE "/" "." prefix "${variant}")
            set(layouts tight bangle random)
            if(variant)
                set(layouts split shared random)
            endif()
            foreach(family mesh wide_pipeline)
                foreach(layout IN LISTS layouts)
                    set(name "routing.synth.${size}.spider.${prefix}${family}.${layout}")
                    add_test(NAME "${name}" COMMAND "${Python3_EXECUTABLE}"
                        "${CMAKE_CURRENT_SOURCE_DIR}/run.py" --yosys "${SCALEPNR_YOSYS}"
                        --scalepnr $<TARGET_FILE:scalepnr> --layout "${layout}"
                        --source "${designs}/spider/${size}/${variant}${family}.sv"
                        --work "${CMAKE_CURRENT_BINARY_DIR}/spider/${size}/${variant}${family}/${layout}")
                    set_tests_properties("${name}" PROPERTIES TIMEOUT 21600
                        LABELS "routing;long;spider;${size};${layout}" RESOURCE_LOCK routing_artix7_memory)
                    if(variant)
                        set_property(TEST "${name}" APPEND PROPERTY LABELS 2clk)
                    endif()
                endforeach()
            endforeach()
        endforeach()
    endif()
endforeach()
