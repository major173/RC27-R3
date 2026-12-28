# RC27-R3

STM32H723 固件，使用 FreeRTOS、C++23 和 CMake。

## 项目结构

- `APP/` 放对象实例、RTOS 任务和应用层业务逻辑。
- `BSP/` 封装 UART、CAN、RS485 和内存布局等板级资源。
- `MODULE/` 存放其余功能模块逻辑。
- `Algorithm/` 存放通用数据结构和工具。
- `RC27-TR2.ioc` 和 `Core/` 保存 CubeMX 配置及其生成代码，`Drivers/` 和 `Middlewares/` 保存第三方代码。

## 开发约定

- 修改 `APP/`、`BSP/`、`MODULE/` 或 `Algorithm/` 前，阅读并遵守 [编码指南](docs/coding_guide.md)。`BSP/` 和 `MODULE/` 不依赖 `APP/`。
- 不要直接编辑 `*.ioc`。调整外设配置时，通过 CubeMX 修改并重新生成代码，将 `.ioc` 和对应的生成代码一起提交。

## Git 惯例

- 提交标题用 `type(scope): 中文摘要`，如 `fix(chassis): 修正航向保持`。无明确模块时可省略 `scope`。
- 按功能拆分提交，按依赖顺序提交。提交前核对暂存区，保留无关改动。因调试临时新增的、用于监视的全局变量不合入 `main`。
