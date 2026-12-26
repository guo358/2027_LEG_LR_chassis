cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME Balanced-infantry)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME}
        Task/debug_task.c
        Task/debug_task.h
        user/test/angle_test.c
        user/test/angle_test.h
        user/test/left_leg_calibration.c
        user/test/left_leg_calibration.h
        user/test/motor_test.c
        user/test/motor_test.h
        user/Small_Stool_test/motor_test.c
        user/Small_Stool_test/motor_test.h)

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    Task/chassis_task.c
    application/chassis_control/chassis_lqr_controller.c
    application/chassis_control/chassis_output_gate.c
    application/chassis_control/chassis_motor_output.c
    application/chassis_control/chassis_control.c
    application/chassis_control/chassis_rl_controller.c
    application/chassis_control/chassis_righting.c
    application/chassis_control/chassis_stair.c
    application/chassis_control/chassis_rl_shadow.c
    application/chassis_control/chassis_zero_speed.c
    Task/send_task.c
    Task/INS_task.c
    Task/detect_task.c
    Task/referee_system_task.c
    Task/debug_task.c
    application/chassis_control/chassis_input.c
    user/Small_Stool_test/small_stool.c
    user/rtt/chassis_rtt.c
    user/test/test_task.c
    user/test/test_task.h
    user/test/right_joint_enable.c
    user/test/right_joint_enable.h
    application/chassis_behaviour.c
    application/remote_control.c
    application/CAN_receive.c
    application/USART7_Receive.c
    application/referee_packet.c
    application/Image_Trans_Receive.c
    algorithm/PID.c
    algorithm/user_lib.c
    algorithm/rm26_leg_model.c
    algorithm/rm26_leg_parameters.c
    algorithm/LQR_K.c
    algorithm/kalman_filter.c
    algorithm/MPC.c
    algorithm/KNN.c
    algorithm/ClimbKNN.c
    boards/bsp_rc.c
    boards/bsp_can.c
    boards/bsp_spi.c
    boards/bsp_imu_pwm.c
    boards/bsp_delay.c
    boards/BMI088driver.c
    boards/BMI088Middleware.c
    boards/bsp_usart7.c
    boards/bap_usart10.c
    boards/bsp_usart1.c
    system_view/SEGGER_RTT.c
    system_view/SEGGER_RTT_printf.c
    system_view/SEGGER_SYSVIEW.c
    system_view/SEGGER_SYSVIEW_Config_FreeRTOS.c
    system_view/SEGGER_SYSVIEW_FreeRTOS.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    algorithm
    application
    application/chassis_control
    boards
    Task
    user
    user/test
    system_view
    Drivers/CMSIS/Core/Include
    Drivers/CMSIS/DSP/Include
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    ARM_MATH_CM7
    __FPU_PRESENT=1U
    RTT_USE_ASM=0
    SEGGER_RTT_SECTION=".rtt"
    BUFFER_SIZE_UP=4096
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
    ${CMAKE_CURRENT_SOURCE_DIR}/Drivers/CMSIS/DSP/Lib/GCC/libarm_cortexM7lfdp_math.a

    # Add user defined libraries
)

# Enable float formatting in printf/snprintf with newlib-nano
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE
    -u _printf_float
)
