target_sources(${PROJECT_NAME} PRIVATE
    USER/BSP/rs485/rs485.c
    USER/Component/im6014/im6014.c
    USER/Component/pd/pd.c
    USER/APP/motor/app_motor.c
    USER/APP/motor/motor_policy.c
    USER/APP/motor/motor_profile.c
)
target_include_directories(${PROJECT_NAME} PRIVATE
    USER/BSP/rs485
    USER/Component/im6014
    USER/Component/pd
    USER/APP/motor
)
target_link_libraries(${PROJECT_NAME} m)

option(G2_SELF_TEST "Enable the guarded motor bench mailbox and firmware golden vectors" OFF)
if(G2_SELF_TEST)
    target_sources(${PROJECT_NAME} PRIVATE USER/Tests/g2/g2_test.c)
    target_include_directories(${PROJECT_NAME} PRIVATE USER/Tests/g2)
    target_compile_definitions(${PROJECT_NAME} PRIVATE G2_SELF_TEST)
endif()
