# 在 R3 上改代码

这套固件用 C++23、FreeRTOS 和 CMake，主控是 STM32H723。改 `APP/`、`BSP/`、`MODULE/` 或 `Algorithm/` 前，先读[代码约定](docs/coding_guide.md)，按里面的规则写。

- 这台车用了哪些设备、任务怎么跑、机构怎么配合，都写在 `APP/`。
- 串口、CAN、RS485 和内存布局放在 `BSP/`。设备驱动和其他可复用模块放在 `MODULE/`。这两层都不要依赖 `APP/`。
- 通用数据结构和工具放在 `Algorithm/`。
- 要改外设，用 CubeMX 打开 `RC27-TR2.ioc`，改完重新生成代码。不要手改 `.ioc`。把它和对应的生成文件一起提交。`Core/` 里有生成代码，`Drivers/` 和 `Middlewares/` 是第三方代码。

每个提交只做一件事，有依赖的先提交被依赖的部分。标题写成 `type(scope): 中文摘要`，例如 `fix(chassis): 修正航向保持`。改动不属于某个模块时可省略 `scope`。

提交前看一遍 `git diff --cached`，保留工作区里其他人的改动。为了在调试器里看数临时加的全局变量，别合进 `main`。
