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
set(CMAKE_PROJECT_NAME Informatics)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    bsp/bq25896.c
    app/power.c
    bsp/bq27220.c
    app/battery.c
    bsp/motor_drv.c
    app/motor.c
    bsp/servo_drv.c
    app/servo.c
    components/lidar/STM32_implementation/App/lidar.c
    components/lidar/STM32_implementation/App/lidar_cans.c
    bsp/bsp_lidar_g4.c
    bsp/bsp_lidar_motor_g4.c
    app/lidar_app.c
    app/localization.c
    app/approach.c
    app/mission.c
    app/mission_robot.c
    app/color_id.c
    app/color_reader.c
    bsp/apds9960.c
    components/TOFF_couleur/app/color.c
    app/ota.c
    app/shell.c
    bsp/uart_console.c
)

# IA : inference int8 ecrite a la main (poids dans components/ai/robot_poids_int8.h).
# -DTBD_AVEC_IA=OFF compile le firmware SANS IA (fonctions vides) pour comparer avec / sans IA.
option(TBD_AVEC_IA "Inclure l'IA embarquee (ia_drive + ia_policy)" ON)
if(TBD_AVEC_IA)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE app/ia_policy.c app/ia_drive.c)
else()
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE app/ia_stub.c)
endif()

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths    
    Core/Inc
    bsp
    app
    ota
    components/lidar/STM32_implementation/App
    components/lidar/STM32_implementation/BSP
    components/ai
    components/TOFF_couleur/app
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

target_link_options(${CMAKE_PROJECT_NAME} PRIVATE
    -T "${CMAKE_SOURCE_DIR}/STM32G431xx_FLASH.ld"
    -Wl,-Map=${CMAKE_PROJECT_NAME}.map
    -u _printf_float
)

add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${CMAKE_PROJECT_NAME}> ${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.bin
    COMMENT "Generating ${CMAKE_PROJECT_NAME}.bin for OTA"
)

# -----------------------------------------------------------------------------
# Bootloader UART3 (0x08000000 .. 0x08003FFF, 16 Ko)
# -----------------------------------------------------------------------------
add_executable(Informatics_Bootloader
    bootloader/boot_main.c
    Core/Src/syscalls.c
    Core/Src/sysmem.c
    startup_stm32g431xx.s
)

target_include_directories(Informatics_Bootloader PRIVATE
    Core/Inc
    ota
)

target_compile_options(Informatics_Bootloader PRIVATE
    -O2
)

target_link_libraries(Informatics_Bootloader PRIVATE
    STM32_Drivers
    ${TOOLCHAIN_LINK_LIBRARIES}
)

target_link_options(Informatics_Bootloader PRIVATE
    -T "${CMAKE_SOURCE_DIR}/bootloader/STM32G431xx_BOOT.ld"
    -Wl,-Map=Informatics_Bootloader.map
)

add_custom_command(TARGET Informatics_Bootloader POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:Informatics_Bootloader> ${CMAKE_CURRENT_BINARY_DIR}/Informatics_Bootloader.bin
    COMMENT "Generating Informatics_Bootloader.bin"
)

