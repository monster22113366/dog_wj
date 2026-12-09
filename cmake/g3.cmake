target_sources(${PROJECT_NAME} PRIVATE
    USER/BSP/bmi088/bmi088.c
    USER/BSP/sbus_uart/sbus_uart.c
    USER/Component/eskf/eskf.c
    USER/Component/sbus/sbus.c
    USER/APP/attitude/app_attitude.c
    USER/APP/remote/app_remote.c
    USER/APP/remote/remote_logic.c
    USER/APP/motor/motor_local.c
)
target_include_directories(${PROJECT_NAME} PRIVATE
    USER/BSP/bmi088
    USER/BSP/sbus_uart
    USER/Component/eskf
    USER/Component/sbus
    USER/APP/attitude
    USER/APP/remote
)
target_compile_definitions(${PROJECT_NAME} PRIVATE HAL_UART5_SBUS)

option(G3_SELF_TEST "Enable isolated ESKF and SBUS start-up math vectors" OFF)
if(G3_SELF_TEST)
    target_sources(${PROJECT_NAME} PRIVATE USER/Tests/g3/g3_test.c)
    target_include_directories(${PROJECT_NAME} PRIVATE USER/Tests/g3)
    target_compile_definitions(${PROJECT_NAME} PRIVATE G3_SELF_TEST)
endif()
