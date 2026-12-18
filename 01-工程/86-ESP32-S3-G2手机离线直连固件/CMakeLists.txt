cmake_minimum_required(VERSION 3.22)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_LIST_DIR}/web/dashboard.html" "${CMAKE_CURRENT_LIST_DIR}/tools/pack.py")
find_package(Python3 REQUIRED COMPONENTS Interpreter)
execute_process(COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_LIST_DIR}/tools/pack.py"
                RESULT_VARIABLE pack_result)
if(NOT pack_result EQUAL 0)
    message(FATAL_ERROR "Could not package local dashboard")
endif()
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
set(PROJECT_VER "1.6.64-g2-offline")
project(g2_offline)

