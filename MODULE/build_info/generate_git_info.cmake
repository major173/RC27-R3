function(build_info_read_git output_variable)
    # 任一步提取失败都保留统一回退值，不影响固件构建。
    set(${output_variable} "unknown" PARENT_SCOPE)
    if(NOT GIT_EXECUTABLE)
        return()
    endif()

    execute_process(
        COMMAND "${GIT_EXECUTABLE}" rev-parse --verify HEAD
        WORKING_DIRECTORY "${BUILD_INFO_SOURCE_DIR}"
        OUTPUT_VARIABLE git_commit
        OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_QUIET
        RESULT_VARIABLE commit_result
        TIMEOUT 5
    )
    if(NOT commit_result STREQUAL "0" OR NOT git_commit MATCHES "^[0-9a-fA-F]+$")
        return()
    endif()
    string(LENGTH "${git_commit}" commit_length)
    if(commit_length LESS 7)
        return()
    endif()

    execute_process(
        COMMAND "${GIT_EXECUTABLE}" symbolic-ref --quiet --short HEAD
        WORKING_DIRECTORY "${BUILD_INFO_SOURCE_DIR}"
        OUTPUT_VARIABLE git_branch
        OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_QUIET
        RESULT_VARIABLE branch_result
        TIMEOUT 5
    )
    if(branch_result STREQUAL "1")
        set(git_branch "detached")
    elseif(NOT branch_result STREQUAL "0" OR git_branch STREQUAL "")
        return()
    endif()

    execute_process(
        COMMAND "${GIT_EXECUTABLE}" status --porcelain --untracked-files=normal --ignore-submodules=none
        WORKING_DIRECTORY "${BUILD_INFO_SOURCE_DIR}"
        OUTPUT_VARIABLE git_status
        OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_QUIET
        RESULT_VARIABLE status_result
        TIMEOUT 5
    )
    if(NOT status_result STREQUAL "0")
        return()
    endif()

    # 截取完整哈希，确保恰好 7 位，不受 Git 短哈希消歧规则影响。
    string(SUBSTRING "${git_commit}" 0 7 git_hash)
    set(git_suffix "")
    if(NOT git_status STREQUAL "")
        set(git_suffix "*")
    endif()
    set(${output_variable} "${git_branch}@${git_hash}${git_suffix}" PARENT_SCOPE)
endfunction()

build_info_read_git(git_info)
# 将 Git 文本转义为合法的 C/C++ 字符串字面量。
string(REPLACE "\\" "\\\\" git_info "${git_info}")
string(REPLACE "\"" "\\\"" git_info "${git_info}")

# file(CONFIGURE) 仅在内容改变时写入，避免无改动构建反复重编译。
file(CONFIGURE OUTPUT "${BUILD_INFO_HEADER}"
    CONTENT "#pragma once\n#define GIT_INFO \"@git_info@\"\n"
    @ONLY
)
