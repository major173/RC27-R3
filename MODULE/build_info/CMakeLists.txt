find_package(Git QUIET)

set(BUILD_INFO_SOURCE_DIR "${PROJECT_SOURCE_DIR}")
set(BUILD_INFO_HEADER "${CMAKE_CURRENT_BINARY_DIR}/git_info.h")

# 配置阶段也生成头文件，供编译数据库和代码索引使用。
include("${CMAKE_CURRENT_SOURCE_DIR}/generate_git_info.cmake")

# 每次构建都检查 Git，头文件仅在信息变化时更新。
add_custom_target(update_build_info
    COMMAND "${CMAKE_COMMAND}"
        "-DGIT_EXECUTABLE:FILEPATH=${GIT_EXECUTABLE}"
        "-DBUILD_INFO_SOURCE_DIR:PATH=${BUILD_INFO_SOURCE_DIR}"
        "-DBUILD_INFO_HEADER:FILEPATH=${BUILD_INFO_HEADER}"
        -P "${CMAKE_CURRENT_SOURCE_DIR}/generate_git_info.cmake"
    BYPRODUCTS "${BUILD_INFO_HEADER}"
    COMMENT "Updating firmware Git information"
    VERBATIM
)

add_library(build_info INTERFACE)
add_dependencies(build_info update_build_info)

# 自动向固件的 C/C++ 源文件注入宏，无需手动包含生成的头文件。
target_compile_options(build_info INTERFACE
    "$<$<COMPILE_LANGUAGE:C,CXX>:SHELL:-include \"${BUILD_INFO_HEADER}\">"
)
