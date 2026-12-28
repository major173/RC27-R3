# build_info

根目录通过 `add_subdirectory(MODULE/build_info)` 和链接 `build_info` 接入模块。
`update_build_info` 自定义目标在每次固件构建前读取 Git 信息，
生成构建目录下的 `MODULE/build_info/git_info.h`，自动向固件目标的 C/C++ 源文件注入字符串宏 `GIT_INFO`。

```cpp
printf("Firmware: %s\n", GIT_INFO);
// Firmware: main@1234567
```

- 字符串格式：`分支名@7位哈希`，如 `main@1234567`。
- 存在暂存、未暂存或未跟踪的非忽略文件时，末尾追加 `*`，如 `main@1234567*`。
- 分离 HEAD 时，分支名为 `detached`。
- Git 不可用、命令超时或任一步信息提取失败时，统一回退为 `unknown`，不中断构建。

Git 信息不变时保留头文件时间戳，不会因此重新编译。宏只有被代码引用时才会成为固件内容。
