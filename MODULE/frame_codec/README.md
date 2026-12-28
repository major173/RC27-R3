# 拿一条气控板报文看组帧和拆包

跑完[离线测试](../../docs/validation.md)，打开 `build/tests/air.bin`。文件里只有下面这 12 个字节，正好是一条发往 1 号节点的 SET_OUTPUTS。

```text
AA 55  10  01  10  04  0B 00  03 00  A0 43
```

| 字节 | 对照 [AirCTRL 定义](../air_ctrl/air_ctrl_protocol.hpp) 怎么读 |
| --- | --- |
| `AA 55` | 帧头，不参加这条帧的 CRC |
| `10 01 10 04` | 版本、节点号、命令、载荷长度。这两个 `10` 的意思不同 |
| `0B 00` | 掩码 `0x000B`，这一次只写 bit 0、1、3 |
| `03 00` | 目标 `0x0003`，开 bit 0、1，关 bit 3，别的位不碰 |
| `A0 43` | CRC16/Modbus，结果 `0x43A0`，低字节先发 |

按[共泵接法的例子](../air_ctrl/README.md)，这条命令会请求开泵和夹爪阀、关推杆阀。下面只在内存里组包再拆回来，不碰串口。

```cpp
#include "air_ctrl_protocol.hpp"
#include <cassert>

int main() {
    using Packet = air_ctrl::SetOutputs;
    static_assert(Packet::size() == 12);

    auto bytes = Packet::serialize({1, 0x000B, 0x0003});
    const auto result = Packet::deserialize(bytes);
    assert(result.has_value());
    const auto [node, mask, value] = *result;
    assert(node == 1 && mask == 0x000B && value == 0x0003);
    assert(bytes[10] == 0xA0 && bytes[11] == 0x43);

    bytes[8] ^= 1;
    const auto bad = Packet::deserialize(bytes);
    assert(!bad && bad.error() == frame::Error::CrcMismatch);
}
```

## 明明有 12 字节，为什么只填了三个数

`SetOutputs` 的定义里，节点号是一个 `Byte`，掩码和目标各是一个 `Word`。只有这些随每次命令变化的值需要按顺序填进 `DataTuple`。帧头、版本、命令、长度这几个固定字节已经写在类型里。最后两个字节由编解码器计算。

```cpp
using SetOutputs =
    frame::Frame<frame::Header<0xAA, 0x55>, frame::Begin<Region>, frame::Header<0x10>, Byte,
                 frame::Header<0x10, 4>, Word, Word, frame::End<Region>, Check>;
```

这段摘自 `namespace air_ctrl`。`Region` 和 `Check` 也在[同一个头文件](../air_ctrl/air_ctrl_protocol.hpp)里。CRC 从第一个 `10` 开始算，算到 `03 00` 为止。拿分析仪对账时，先查有没有多算开头的 `AA 55`，再查 CRC 两个字节的顺序。

[`Frame`](frame_codec.hpp) 在编译时就确定了帧长、偏移、区域和 `DataTuple` 的类型。`serialize()` 返回完整字节数组，`deserialize()` 只接收长度刚好等于 `size()` 的一帧，返回 `std::expected<DataTuple, Error>`。先判断成功再取值。`matches_prefix()` 只用已收到的固定字段和长度排除不可能的帧，CRC 仍要等完整帧才能查。

## DMA 一次只给了半帧

串口流交给 [`FrameParser`](frame_parser.hpp)。[气控接收代码](../air_ctrl/air_ctrl_protocol.hpp)用一个解析器同时等 Status、Ping 和 Info 三种回复。一次 DMA 读到多少就喂多少，别把整个数组的容量都传进去。

```cpp
using Parser = frame::FrameParser<Status, Ping, Info>;
Parser m_parser{{status, status, info}, this};
```

前两个回调都填 `status`，因为 Status 和 Ping 的载荷格式相同。第三个回调处理 Info。回调要和类型的顺序对应，不关心的可以填 `nullptr`。传进去的 `this` 存在 `m_callback_context` 里，回调从这里找到自己的 `Decoder`，然后核对节点号，保存反馈和接收时间。

- `feed_and_parse(byte)` 返回这一个字节有没有凑成帧。传一段 `span` 时返回本次认出的帧数。返回 0 可能只是还差几个字节，可以看 `buffered_size()`。
- 同一个解析器跨多次读取保留半帧。`reset()` 会丢掉缓存但保留回调，只有确实要放弃旧数据时再调。回调里的数据用完就失效，要留就复制。上下文对象的地址也得一直有效。
- 同一个实例由一个任务按顺序调用，别在回调里再调它自己的 `feed_and_parse()`。遇到坏帧时它会继续找下一帧。
- 几种回复都以 `AA 55 12` 开头，靠后面的命令和长度区分。长帧没收齐时也会试已经收齐的短帧。若同一起点有几种完整帧都合法，按模板顺序取第一种。设计协议时尽量别让一个完整短帧恰好是另一种长帧的开头。

`FrameParser` 的默认缓存能装下最长帧。要自己指定容量就用 `FrameParserWithBuffer<N, ...>`，N 不能小于最长帧。用 GCC 编译时，组帧和流解析模板局部开了 `O2`，所以调 Debug 时单步可能跳行。调用方仍沿用工程的优化选项。

## 写新协议时查这张表

[元素定义](frame_element.hpp) 和[布局检查](frame_layout.hpp)决定下面这些写法能不能一起用。

| 元素 | 用法 |
| --- | --- |
| `Header<...>`、`Footer<...>` | 固定字节，收包时逐个比对。中间固定的命令码也能写成 Header |
| `Field<T>` | 1、2、4、8 字节整数、单精度 float 或定长字节数组。多字节数默认小端，大端显式写 `Field<std::uint16_t, std::endian::big>` |
| `BitField<Bits, T>` | 用无符号整数装若干位。默认 `LsbFirst`，从高位开始用 `BitOrder::MsbFirst`。连续位域要凑齐字节再换顺序，值超出位宽要自己拦 |
| `RegionTag<Id>`、`Begin<R>`、`End<R>` | 给一段字节标范围，标记本身不占空间。同一个 R 要成对使用 |
| `Length<T, LengthOf<R>>` | 自动填写并检查区域的字节数。每种帧长度仍固定，长度字段要能放下这个数 |
| `Crc<R, Type, Order>` | 对指定区域算校验，默认 `Crc16`，结果默认小端。范围可以含前面算好的校验值，不能包含自己或尚未算出的校验值 |

[遥控器](../remote_controller/remote_controller.hpp)是位域的现成例子。CRSF 把 16 个 11 位通道排进 22 字节，取出来还是 16 个通道值。校验从帧类型 `0x16` 开始。

| `CrcType` | 仓库里的算法和用途 |
| --- | --- |
| `Crc16Modbus` | AirCTRL，初值 `0xFFFF`，低位优先，多项式 `0xA001`。用 ASCII `123456789` 自查应得 `0x4B37` |
| `Crc16` | 初值 `0xFFFF`，多项式 `0x1021`，不反射，无最终异或 |
| `Crc8`、`Crc8DvbS2` | 初值 0，多项式分别为 `0x07` 和 `0xD5`。CRSF 用后者 |
| `Sum8` | [IMU](../../APP/imu/imu.hpp)用的逐字节累加，保留低 8 位 |
| `Crc32Mpeg2` | 按线上字节顺序计算 |
| `Crc32Mpeg2WordLe` | [IM6014](../motor/im6014.hpp) 每四字节组成一个小端字再计算。末组不足四个字节只在计算时补零 |

自己拆单帧时，`result.error()` 会给出第一个没通过的检查。`BufferSizeMismatch` 先看传进来的字节数，`HeaderMismatch` 和 `FooterMismatch` 查固定字节，`LengthMismatch` 查自动长度字段，`CrcMismatch` 查校验范围、算法和字节序。上面的 AirCTRL 长度 4 写在 `Header` 里，改错它会报 `HeaderMismatch`。
