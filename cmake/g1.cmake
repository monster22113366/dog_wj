find_package(Python3 REQUIRED COMPONENTS Interpreter)

set(g1_dir "${CMAKE_CURRENT_SOURCE_DIR}/USER")
set(g1_rt "${g1_dir}/Component/RT-Thread")
set(g1_rtt "${g1_dir}/Component/SEGGER_RTT/RTT")
set(o01_tools "${CMAKE_CURRENT_SOURCE_DIR}/tools/telemetry")
set(o01_output "${CMAKE_CURRENT_BINARY_DIR}/telemetry")
set(o01_source "${o01_output}/telemetry_generated.c")
set(o01_header "${o01_output}/telemetry_generated.h")
set(o01_registry "${o01_tools}/telemetry_config.json")

add_custom_command(
    OUTPUT "${o01_source}" "${o01_header}" "${o01_output}/schema.json"
    COMMAND "${CMAKE_COMMAND}" -E env PYTHONDONTWRITEBYTECODE=1
        "${Python3_EXECUTABLE}" "${o01_tools}/generate.py"
        --config "${o01_registry}" --out "${o01_output}"
    DEPENDS "${o01_registry}" "${o01_tools}/generate.py" "${o01_tools}/protocol.py"
    VERBATIM
)

set(g1_rt_c
    "${g1_rt}/src/clock.c"
    "${g1_rt}/src/idle.c"
    "${g1_rt}/src/ipc.c"
    "${g1_rt}/src/irq.c"
    "${g1_rt}/src/kservice.c"
    "${g1_rt}/src/object.c"
    "${g1_rt}/src/scheduler.c"
    "${g1_rt}/src/thread.c"
    "${g1_rt}/src/timer.c"
    "${g1_rt}/libcpu/arm/cortex-m7/cpuport.c"
)
# Upstream Nano uses empty export macros, GNU pointer casts, and placeholders
# for disabled features. Retain all other warnings for the imported files.
set_property(SOURCE ${g1_rt_c} APPEND PROPERTY COMPILE_OPTIONS -Wno-pedantic)
set_property(SOURCE "${g1_rt}/src/idle.c" "${g1_rt}/src/ipc.c" "${g1_rt}/src/thread.c"
    APPEND PROPERTY COMPILE_OPTIONS -Wno-unused-parameter)
set_property(SOURCE "${g1_rt}/libcpu/arm/cortex-m7/cpuport.c"
    APPEND PROPERTY COMPILE_OPTIONS -Wno-unused-variable)
set_property(SOURCE "${g1_rt}/src/kservice.c"
    APPEND PROPERTY COMPILE_OPTIONS -Wno-implicit-fallthrough)

target_sources(${PROJECT_NAME} PRIVATE
    "${o01_source}" "${o01_header}"
    "${g1_dir}/BSP/rtthread/bsp_rtos.c"
    "${g1_dir}/Component/periodic/app_periodic.c"
    "${g1_dir}/APP/thread/app_thread.c"
    "${g1_dir}/APP/app_init.c"
    "${g1_dir}/APP/observer/app_observer.c"
    "${g1_dir}/Component/transport/rtt_transport.c"
    "${g1_dir}/Component/telemetry/telemetry.c"
    "${g1_rtt}/SEGGER_RTT.c"
    "${g1_rtt}/SEGGER_RTT_ASM_ARMv7M.S"
    ${g1_rt_c}
    "${g1_rt}/libcpu/arm/cortex-m7/context_gcc.S"
)
target_include_directories(${PROJECT_NAME} PRIVATE
    "${o01_output}"
    "${g1_dir}/BSP/rtthread"
    "${g1_dir}/APP/thread"
    "${g1_dir}/Component/periodic"
    "${g1_dir}/APP"
    "${g1_dir}/APP/observer"
    "${g1_dir}/Component/transport"
    "${g1_dir}/Component/telemetry"
    "${g1_rtt}"
)
target_include_directories(${PROJECT_NAME} SYSTEM PRIVATE "${g1_rt}/include")

option(G1_SELF_TEST "Enable the 500 Hz thread, FPU context and RTT down-channel probes" OFF)
if(G1_SELF_TEST)
    target_compile_definitions(${PROJECT_NAME} PRIVATE G1_SELF_TEST)
endif()
