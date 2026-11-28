foreach(size 5k 10k 50k 100k)
    foreach(design mesh wide_pipeline)
        set(prefix placing.spider.${size}.${design})
        set(source "${CMAKE_CURRENT_SOURCE_DIR}/${size}/${design}.sv")
        set(work "${CMAKE_CURRENT_BINARY_DIR}/${size}/${design}")
        add_test(NAME ${prefix}.synthesis
            COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/benchmark.py"
                --source "${source}" --work "${work}" --yosys "${SCALEPNR_YOSYS}")
        set_tests_properties(${prefix}.synthesis PROPERTIES
            FIXTURES_REQUIRED placing_yosys FIXTURES_SETUP ${prefix}
            LABELS "placing;spider;synthesis;${size}" TIMEOUT 650 PROCESSORS 2)
        foreach(layout tight bangle random)
            add_test(NAME ${prefix}.${layout}
                COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/benchmark.py"
                    --source "${source}" --work "${work}" --layout "${layout}"
                    --placer $<TARGET_FILE:placing_synth_test>)
            set_tests_properties(${prefix}.${layout} PROPERTIES
                FIXTURES_REQUIRED ${prefix} LABELS "placing;spider;${size};${layout}"
                TIMEOUT 1850 PROCESSORS 2)
        endforeach()
    endforeach()
endforeach()
