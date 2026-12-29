# PC 离线测试。优先使用已激活的虚拟环境，其次使用当前机器已有的解释器。
cmake_minimum_required(VERSION 3.22)
find_program(R3_PYTHON NAMES python3 python NAMES_PER_DIR
    HINTS "$ENV{VIRTUAL_ENV}/Scripts" "$ENV{VIRTUAL_ENV}/bin"
          "$ENV{USERPROFILE}/.cache/codex-runtimes/codex-primary-runtime/dependencies/python"
    REQUIRED)
if(R3_WORKBENCH)
    if(R3_OPEN)
        set(open_option --open)
    endif()
    execute_process(COMMAND "${R3_PYTHON}" -B -X utf8 host/field.py ${open_option}
        WORKING_DIRECTORY "${CMAKE_CURRENT_LIST_DIR}/.."
        COMMAND_ERROR_IS_FATAL ANY)
    return()
endif()
foreach(script IN ITEMS tests/check.py tests/check_arm.py)
    execute_process(COMMAND "${R3_PYTHON}" -B -X utf8 "${script}"
        WORKING_DIRECTORY "${CMAKE_CURRENT_LIST_DIR}/.."
        COMMAND_ERROR_IS_FATAL ANY)
endforeach()
message(STATUS "R3 workbench: ${CMAKE_CURRENT_LIST_DIR}/../build/court/index.html")
