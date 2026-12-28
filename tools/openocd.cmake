# 由 VS Code 单独启动。仅解析配置可传 -DCHECK_ONLY=ON。
cmake_minimum_required(VERSION 3.22)
find_program(OPENOCD_EXE NAMES openocd
    HINTS "$ENV{OPENOCD_ROOT}/bin"
    PATHS "D:/STM32_Tool_Chain/xpack-openocd-0.12.0-7/bin"
    REQUIRED)
get_filename_component(bin "${OPENOCD_EXE}" DIRECTORY)
find_path(scripts NAMES target/stm32h7x.cfg
    PATHS "${bin}/../openocd/scripts" "${bin}/../share/openocd/scripts"
    NO_DEFAULT_PATH REQUIRED)
set(args -s "${scripts}" -f "${CMAKE_CURRENT_LIST_DIR}/daplink-h723.cfg")
if(CHECK_ONLY)
    list(APPEND args -c noinit -c shutdown)
endif()
message(STATUS "OpenOCD: ${OPENOCD_EXE}")
execute_process(COMMAND "${OPENOCD_EXE}" ${args} COMMAND_ERROR_IS_FATAL ANY)
