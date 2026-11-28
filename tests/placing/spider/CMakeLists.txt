foreach(size 5k 10k 50k 100k)
  foreach(clocking single 2clk)
    set(directory ${size})
    set(prefix_base placing.spider.${size})
    set(labels "placing;spider;${size}")
    set(layouts tight bangle random)
    if(clocking STREQUAL "2clk")
        string(APPEND directory /2clk)
        string(APPEND prefix_base .2clk)
        list(APPEND labels 2clk)
        set(layouts split shared random)
    endif()
    foreach(design mesh wide_pipeline)
        set(prefix ${prefix_base}.${design})
        set(source "${CMAKE_CURRENT_SOURCE_DIR}/${directory}/${design}.sv")
        set(work "${CMAKE_CURRENT_BINARY_DIR}/${directory}/${design}")
        add_test(NAME ${prefix}.synthesis
            COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/benchmark.py"
                --source "${source}" --work "${work}" --yosys "${SCALEPNR_YOSYS}")
        set_tests_properties(${prefix}.synthesis PROPERTIES
            FIXTURES_REQUIRED placing_yosys FIXTURES_SETUP ${prefix}
            LABELS "${labels};synthesis" TIMEOUT 650 PROCESSORS 2)
        foreach(layout IN LISTS layouts)
            add_test(NAME ${prefix}.${layout}
                COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/benchmark.py"
                    --source "${source}" --work "${work}" --layout "${layout}"
                    --placer $<TARGET_FILE:placing_synth_test>)
            set_tests_properties(${prefix}.${layout} PROPERTIES
                FIXTURES_REQUIRED ${prefix} LABELS "${labels};${layout}"
                TIMEOUT 1850 PROCESSORS 2)
        endforeach()
    endforeach()
  endforeach()
endforeach()
