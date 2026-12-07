#----------------------------------------------------
# Versión mínima de CMake con la que se puede configurar el proyecto
cmake_minimum_required(VERSION 3.20)

# Genera compile_commands.json para que clangd (el autocompletado) entienda el proyecto
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)
set(CMAKE_C_COMPILER_FORCED TRUE)      # se salta la prueba del compilador: sin linker script no enlazaría
set(CMAKE_CXX_COMPILER_FORCED TRUE)

# Variables del microcontrolador que necesita el archivo de la toolchain
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/target.cmake)

# Toolchain para compilación cruzada: arm-none-eabi-gcc genera código para el Cortex-M4
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/gcc-arm-none-eabi.cmake)

# Definición del proyecto
project(Examen_TallerV)

# Habilita C y ensamblador (el startup_stm32f411xx.S está en ensamblador)
enable_language(C ASM)

set(PROJECT_NAME Examen_TallerV)
# Ruta del paquete STM32CubeF4, de donde salen los encabezados de la HAL y de CMSIS.
# Ojo: si el paquete está en otra carpeta o versión, hay que cambiar esta ruta.
set(CMSIS_ROOT "$ENV{HOME}/STM32Cube/Repository/STM32Cube_FW_F4_V1.28.0"
    CACHE PATH "STM32CubeF4 firmware package")

# Crea el ejecutable (.elf) que se graba en la placa
add_executable(${PROJECT_NAME})

# Incluye los archivos de CMake de la extensión: banderas, componentes y fuentes.
# Ojo: esos archivos los regenera la extensión; lo que se cambie ahí se pierde.
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/flags.cmake)
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/components.cmake)
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/files.cmake)

# ---- Selector de aplicación ------------------------------------------
# Un solo main.c fijo y varias aplicaciones: APP decide cuál app.c se compila.
# Cada etapa nueva agrega su nombre a la lista STRINGS y una línea APP_DIR_<nombre>.
# Ojo: después de cambiar APP (en .vscode/settings.json, -DAPP=...) hay que
# volver a ejecutar "CMake: Configure"; un build normal reutiliza la caché
# con el APP anterior. La línea ">>> Building APP = ..." confirma cuál quedó.
set(APP "servo_adc" CACHE STRING "Application to build")   # valor por defecto si no se pasa -DAPP
set_property(CACHE APP PROPERTY STRINGS base rtc_lcd servo_adc)   # opciones válidas (una por etapa del examen)

# Carpeta de cada etapa: solo se compila el app.c de la carpeta elegida
set(APP_DIR_base ${CMAKE_SOURCE_DIR}/Core/app_1_base)   # etapa 1: UART + comandos + joystick
set(APP_DIR_rtc_lcd ${CMAKE_SOURCE_DIR}/Core/app_2_rtc_lcd)   # etapa 2: + I2C, DS1307, LCD y botón
set(APP_DIR_servo_adc ${CMAKE_SOURCE_DIR}/Core/app_3_servo_adc)   # etapa 3: + servo, rate, capture y adcdump

# Si APP no corresponde a ninguna carpeta, la configuración se detiene con un error claro
if(NOT DEFINED APP_DIR_${APP})
    message(FATAL_ERROR "Unknown APP='${APP}': there is no APP_DIR_${APP} line in CMakeLists.txt")
endif()

target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE ${CMAKE_SOURCE_DIR}/Core/common)   # app.h, system.h, etc.
target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${APP_DIR_${APP}}/app.c)   # el único app.c del build
message(STATUS ">>> Building APP = ${APP}")

# ---- Módulos comunes, se compilan en todas las aplicaciones -----------
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_SOURCE_DIR}/Core/common/system.c
    ${CMAKE_SOURCE_DIR}/Core/common/heartbeat.c
    ${CMAKE_SOURCE_DIR}/Core/common/cmd_parser.c
    ${CMAKE_SOURCE_DIR}/Core/common/commands.c
    ${CMAKE_SOURCE_DIR}/Core/common/joystick.c
    ${CMAKE_SOURCE_DIR}/Core/common/i2c_bus.c
    ${CMAKE_SOURCE_DIR}/Core/common/ds1307.c
    ${CMAKE_SOURCE_DIR}/Core/common/lcd.c
    ${CMAKE_SOURCE_DIR}/Core/common/button.c
    ${CMAKE_SOURCE_DIR}/Core/common/display.c
    ${CMAKE_SOURCE_DIR}/Core/common/servo.c
)

# Excepciones del núcleo y arranque del sistema (system_stm32f4xx.c es de ST)
target_sources(${PROJECT_NAME} PRIVATE
    ${CMAKE_SOURCE_DIR}/Core/Src/stm32f4xx_it.c
    ${CMAKE_SOURCE_DIR}/Core/Src/system_stm32f4xx.c
)

# Drivers de la HAL: la lista de la Tercera Tarea, más PWR (respaldo del LSE), ADC e I2C.
# Ojo: cada módulo también debe estar habilitado en stm32f4xx_hal_conf.h; con el
# define y sin el .c falla el enlazado (undefined reference to `HAL_UART_Init').
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal.c
    ${CMAKE_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_cortex.c
    ${CMAKE_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma.c
    ${CMAKE_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_gpio.c
    ${CMAKE_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc.c
    ${CMAKE_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim.c
    ${CMAKE_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim_ex.c
    ${CMAKE_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_uart.c   # Añadimos el driver de UART para la comunicación serial
    ${CMAKE_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr.c    # HAL_PWR_EnableBkUpAccess(): permite encender el LSE
    ${CMAKE_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_adc.c    # ADC: parte genérica (Init, ConfigChannel, Start_DMA)
    ${CMAKE_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_adc_ex.c # ADC: extensión; HAL_ADC_IRQHandler llama funciones de aquí
    ${CMAKE_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_i2c.c    # I2C1: DS1307 y LCD
)

# Carpetas de encabezados
target_include_directories(${PROJECT_NAME} PRIVATE
  # Carpetas de encabezados definidas por el usuario
  ${CMAKE_SOURCE_DIR}/Core/Inc # stm32f4xx_hal_conf.h
  ${CMSIS_ROOT}/Drivers/STM32F4xx_HAL_Driver/Inc # stm32f4xx_hal_*.h
  ${CMSIS_ROOT}/Drivers/CMSIS/Core/Include # core_cm4.h
  ${CMSIS_ROOT}/Drivers/CMSIS/Device/ST/STM32F4xx/Include # stm32f4xx.h
)

# Opciones del compilador
target_compile_options(${PROJECT_NAME} PRIVATE
  # Opciones del compilador definidas por el usuario

)

# Símbolos definidos adicionales
target_compile_definitions(${PROJECT_NAME} PRIVATE
  # Aquí van los símbolos adicionales
  STM32F411xE   # le dice a stm32f4xx.h cuál microcontrolador es (mapa de registros)
)

# Opciones del enlazador
target_link_options(${PROJECT_NAME} PRIVATE 
  # Opciones del enlazador definidas por el usuario
)

# Carpetas adicionales donde el enlazador busca bibliotecas
target_link_directories(${PROJECT_NAME} PRIVATE
  # Aquí van las carpetas adicionales del enlazador
)

# Bibliotecas adicionales para el enlazador
target_link_libraries(${PROJECT_NAME} PRIVATE
  # Aquí van las bibliotecas adicionales
)
