# 板上跑的是哪次提交

串口接 USART3，波特率选 115200。复位后，[启动任务](../../APP/tasks/initialization_task.cpp)会打印一行版本信息。下面拿仓库刚建好时的版本举例。

```text
R3  main@0cb606d  outputs=0x00
```

`main` 是编译时的分支，`0cb606d` 是那次提交的前 7 位。和电脑上的 `git rev-parse --short=7 HEAD` 对一下。最后的 `outputs=0x00` 是这份固件允许哪些机构输出，和 Git 版本分开看。

| 看到的字样 | 含义 |
| --- | --- |
| `main@0cb606d*` | 编译时还有没提交的内容，包括暂存、未暂存和没被忽略的新文件。只改文档也会有星号 |
| `detached@0cb606d` | 当时直接检出了某次提交，没停在分支上 |
| `unknown` | 例如从没有 `.git` 的压缩包编译，或 Git 不可用、读取超时。版本读不到仍可编译 |

[模块的 CMake 文件](CMakeLists.txt)通过 `update_build_info` 在构建前运行[生成脚本](generate_git_info.cmake)，把 `GIT_INFO` 写入当前构建目录的 `MODULE/build_info/git_info.h`，再让 C/C++ 源文件都能用到这个宏。内容没变就不碰头文件时间戳。要改启动日志去改调用处，别手改生成文件。
