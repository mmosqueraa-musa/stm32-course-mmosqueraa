# Set the minimum version of CMake that can be used
cmake_minimum_required(VERSION 3.20)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)
set(CMAKE_C_COMPILER_FORCED TRUE)
set(CMAKE_CXX_COMPILER_FORCED TRUE)

# Set target definition variables required by the toolchain file
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/target.cmake)

# Set the toolchain file for cross-compilation
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/gcc-arm-none-eabi.cmake)

# Project definition
project(Parcial_Taller5)

# Enable CMake support for ASM and C/CPP languages
enable_language(C CXX ASM)

set(PROJECT_NAME Parcial_Taller5)

# Los .h de la HAL y del CMSIS (copiados de STM32Cube_FW_F4_V1.28.3) estan DENTRO del
# proyecto, en Drivers/. Asi el proyecto compila en cualquier PC sin instalar ese paquete.
set(CMSIS_ROOT "${CMAKE_CURRENT_SOURCE_DIR}")

# Create an executable object type
add_executable(${PROJECT_NAME})

# Include additional CMake files for flags, components, and files
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/flags.cmake)
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/components.cmake)
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/files.cmake)

# Add sources to executable/library
target_sources(${PROJECT_NAME} PRIVATE
    # Archivos del proyecto (main.c, startup, syscall.c y sysmem.c ya los pone la
    # extension en cmake/files.cmake: no se repiten aqui)
    ${CMAKE_SOURCE_DIR}/Core/Src/stm32f4xx_it.c
    ${CMAKE_SOURCE_DIR}/Core/Src/system_stm32f4xx.c

    # Modulos del parcial
    ${CMAKE_SOURCE_DIR}/Core/Src/system.c       # reloj 100 MHz
    ${CMAKE_SOURCE_DIR}/Core/Src/heartbeat.c    # LED de estado, TIM2
    ${CMAKE_SOURCE_DIR}/Core/Src/mco.c          # MCO1 en PA8
    ${CMAKE_SOURCE_DIR}/Core/Src/uart.c         # UART2 + DMA
    ${CMAKE_SOURCE_DIR}/Core/Src/cmd_parser.c   # separa los comandos
    ${CMAKE_SOURCE_DIR}/Core/Src/commands.c     # lo que hace cada comando
    ${CMAKE_SOURCE_DIR}/Core/Src/i2c_bus.c      # I2C1 (MPU + OLED) e I2C2 (DS1307)
    ${CMAKE_SOURCE_DIR}/Core/Src/rtc.c          # RTC DS1307 por I2C2
    ${CMAKE_SOURCE_DIR}/Core/Src/servo.c        # servo MG995, TIM3_CH4 PWM en PB1
    ${CMAKE_SOURCE_DIR}/Core/Src/mpu6050.c      # acelerometro, I2C1 + DMA + EXTI2
    ${CMAKE_SOURCE_DIR}/Core/Src/oled.c         # OLED SSD1306, I2C1 + DMA
    ${CMAKE_SOURCE_DIR}/Core/Src/display.c      # lo que se ve en la OLED (reloj o bolita)
    ${CMAKE_SOURCE_DIR}/Core/Src/ball.c         # la fisica de la bolita

    # Drivers HAL
    ${CMAKE_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal.c
    ${CMAKE_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc.c
    ${CMAKE_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc_ex.c
    ${CMAKE_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_gpio.c
    ${CMAKE_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim.c
    ${CMAKE_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim_ex.c
    ${CMAKE_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma.c
    ${CMAKE_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_cortex.c
    ${CMAKE_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash.c
    ${CMAKE_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr.c
    ${CMAKE_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr_ex.c
    ${CMAKE_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_uart.c
    ${CMAKE_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_i2c.c
)

# Add include directories
target_include_directories(${PROJECT_NAME} PRIVATE
    ${CMAKE_SOURCE_DIR}/Core/Inc                             # stm32f4xx_hal_conf.h
    ${CMSIS_ROOT}/Drivers/STM32F4xx_HAL_Driver/Inc           # HAL headers
    ${CMSIS_ROOT}/Drivers/CMSIS/Core/Include                 # core_cm4.h
    ${CMSIS_ROOT}/Drivers/CMSIS/Device/ST/STM32F4xx/Include  # stm32f4xx.h
)

# Compiler options
target_compile_options(${PROJECT_NAME} PRIVATE
  # User defined compiler options
)

# Add additional defined symbols
target_compile_definitions(${PROJECT_NAME} PRIVATE
    STM32F411xE
)

# Linker options
target_link_options(${PROJECT_NAME} PRIVATE 
  # User defined linker options
)

# Add additional linker search directories
target_link_directories(${PROJECT_NAME} PRIVATE
  # Add additional linker search directories here
)

# Add additional linker libraries
target_link_libraries(${PROJECT_NAME} PRIVATE
  # Add additional linker libraries here
)
