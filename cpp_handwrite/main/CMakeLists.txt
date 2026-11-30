option(NECK_SMOKE_ONLY "Build the non-actuating starter for exercise 05" OFF)
if(NECK_SMOKE_ONLY)
    idf_component_register(SRCS "../steps/05_idf_smoke.cpp" INCLUDE_DIRS ".")
    return()
endif()

idf_component_register(SRCS "geometry.cpp" "input.cpp" "motion.cpp" "neck_app.cpp" "board_io.c"
                       INCLUDE_DIRS "." REQUIRES driver esp_timer esp_hw_support)
option(NECK_THREADED_SERIAL "Run the serial reader in a separate FreeRTOS task" OFF)
if(NECK_THREADED_SERIAL)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE NECK_THREADED_SERIAL=1)
endif()
