cmake_minimum_required(VERSION 3.16)

# Firmware bộ điều khiển. Dùng component fc_sdk (chỉ rc_link + rc_ctrl
# + sm_hal được gọi; phần lõi bay không được link vì không ai tham chiếu).
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../..")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(fc_uart_controller)
