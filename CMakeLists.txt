# fc_sdk — dùng được theo 2 cách:
#  1. Component ESP-IDF: thêm thư mục cha của fc_sdk vào EXTRA_COMPONENT_DIRS
#     (xem examples/esp32_idf). Platform esp32 tự được chọn.
#  2. Thư viện CMake thường (STM32 CMake, RA e2studio CMake, host):
#       set(FC_SDK_PLATFORM stm32)      # stm32 | ra4m2 | host
#       add_subdirectory(fc_sdk)
#       target_link_libraries(app PRIVATE fc_sdk)
#     Target phải tự cung cấp include path của HAL hãng (main.h /
#     hal_data.h) qua target_include_directories(fc_sdk PRIVATE ...).

set(FC_SDK_COMMON_SRCS
    sdk/utils/sm_ringbuf.c
    sdk/fc/alt_ekf.c
    sdk/fc/attitude.c
    sdk/fc/fc.c
    sdk/fc/filters.c
    sdk/fc/mixer.c
    sdk/fc/params.c
    sdk/fc/pid.c
    sdk/fc/rc_link.c
    sdk/fc/rc_ppm.c
    sdk/fc/telemetry.c
    sdk/fc/vibe.c
    sdk/drivers/bmp388.c
    sdk/drivers/icm20602.c
    sdk/drivers/esc_dshot.c
)

set(FC_SDK_COMMON_INCS sdk/utils sdk/hal sdk/fc sdk/ctrl sdk/drivers)
set(FC_SDK_CTRL_SRCS sdk/ctrl/rc_ctrl.c)

if(ESP_PLATFORM)
    file(GLOB FC_SDK_PLATFORM_SRCS ${CMAKE_CURRENT_LIST_DIR}/sdk/platforms/esp32/hal/*.c)
    idf_component_register(
        SRCS ${FC_SDK_COMMON_SRCS} ${FC_SDK_CTRL_SRCS} ${FC_SDK_PLATFORM_SRCS}
        INCLUDE_DIRS ${FC_SDK_COMMON_INCS} sdk/platforms/esp32/hal
        REQUIRES driver esp_timer esp_adc
    )
    target_compile_options(${COMPONENT_LIB} PRIVATE -Wdouble-promotion)
    return()
endif()

cmake_minimum_required(VERSION 3.16)
project(fc_sdk C)

if(NOT FC_SDK_PLATFORM)
    set(FC_SDK_PLATFORM host)
endif()

file(GLOB FC_SDK_PLATFORM_SRCS
     ${CMAKE_CURRENT_LIST_DIR}/sdk/platforms/${FC_SDK_PLATFORM}/hal/*.c)

add_library(fc_sdk STATIC ${FC_SDK_COMMON_SRCS} ${FC_SDK_CTRL_SRCS} ${FC_SDK_PLATFORM_SRCS})
target_include_directories(fc_sdk PUBLIC
    ${FC_SDK_COMMON_INCS}
    sdk/platforms/${FC_SDK_PLATFORM}/hal)
set_target_properties(fc_sdk PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED ON)
target_compile_options(fc_sdk PRIVATE -Wall -Wextra -Wdouble-promotion)
target_link_libraries(fc_sdk PUBLIC m)
