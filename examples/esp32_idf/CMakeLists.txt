cmake_minimum_required(VERSION 3.16)

# fc_sdk là một component ESP-IDF (xem fc_sdk/CMakeLists.txt).
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../..")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(fc_esp32)
