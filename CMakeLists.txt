cmake_minimum_required(VERSION 3.22)

# 在加载工具链之前确定目标名，链接器用它生成同名 .map 文件。
set(CMAKE_PROJECT_NAME RC27-R3)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Debug)
endif()

project(${CMAKE_PROJECT_NAME} LANGUAGES C CXX ASM)
message(STATUS "Build type: ${CMAKE_BUILD_TYPE}")

# 固件中的 __FILE__ 采用相对路径，DWARF 仍保留 Ozone 定位源码所需的路径。
if(CMAKE_C_COMPILER_ID STREQUAL "GNU")
    add_compile_options("$<$<COMPILE_LANGUAGE:C,CXX>:-fmacro-prefix-map=${PROJECT_SOURCE_DIR}=.>")
endif()

# 复用 TR2 的 CubeMX 板级配置和构建信息。
add_executable(${PROJECT_NAME})
add_subdirectory(cmake/stm32cubemx)
add_subdirectory(MODULE/build_info)
target_compile_definitions(STM32_Drivers PRIVATE DATA_IN_D2_SRAM)

# 仅扫描固件目录，PC 回放代码和上位机脚本不参与交叉编译。
function(add_header_dirs dir)
    target_include_directories(${PROJECT_NAME} PRIVATE "${dir}")
    file(GLOB children LIST_DIRECTORIES true CONFIGURE_DEPENDS "${dir}/*")
    foreach(child IN LISTS children)
        if(IS_DIRECTORY "${child}")
            add_header_dirs("${child}")
        endif()
    endforeach()
endfunction()

foreach(dir IN ITEMS APP BSP MODULE Algorithm)
    add_header_dirs("${PROJECT_SOURCE_DIR}/${dir}")
    file(GLOB_RECURSE sources CONFIGURE_DEPENDS "${dir}/*.c" "${dir}/*.cpp")
    target_sources(${PROJECT_NAME} PRIVATE ${sources})
endforeach()

# 断言失败时可在 Ozone 中查看 Asserter::source。
option(ENABLE_RUNTIME_ASSERT "Enable runtime assertions" ON)
target_compile_definitions(${PROJECT_NAME} PRIVATE ENABLE_RUNTIME_ASSERT=$<BOOL:${ENABLE_RUNTIME_ASSERT}>)
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)
target_link_libraries(${PROJECT_NAME} stm32cubemx build_info)
target_link_options(${PROJECT_NAME} PRIVATE LINKER:-u,_printf_float LINKER:-u,_scanf_float)
