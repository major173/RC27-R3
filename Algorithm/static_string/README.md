# 一行日志要留多少空间

[`StaticString<N>`](static_string.hpp) 把文字放在对象自己的数组里，最多装 N 个字节，结尾的 `\0` 另留一格。要在一行里同时记两台发射电机过门时的转速，可以这样拼。

```cpp
#include "static_string.hpp"

StaticString<32> gate_log(int a, int b) {
    StaticString<32> line{"G1 rpm=%d/%d", a, b};
    if (!line.try_append(StaticString{" ok"})) {
        return StaticString<32>{"G1 log too long"};
    }
    return line;
}
```

`gate_log(98, 99)` 得到 `G1 rpm=98/99 ok`。这里只有文字，真正发串口要交给日志任务。工程里还用它保存[任务名](../../APP/tasks/control_task.cpp)。

## 字符串满了会怎样

- **构造时会截断。** 传 C 字符串或 `std::string_view`，只拷贝放得下的部分。C 字符串要有效，别传空指针。构造时有额外参数才调用 `snprintf`，格式化失败得到空串。所以 `StaticString<8>{"100%"}` 里的百分号不用转义。
- **追加时整段放不下就不改。** `try_append()` 返回 `false`，传空串也会返回 `false`。`try_push_back('!')` 一次加一个字节，满了同样返回 `false`。
- **省略容量就没有余量。** `StaticString{"G1"}` 只有两个字节的容量。还要往后写就给出容量。中文按编码后的字节数算，截在一个字中间会乱码。

`size()` 看已用字节，`capacity()` 看上限，`empty()` 判空，`clear()` 清空。容量不同也能直接用 `==` 比内容。

`c_str()` 和 `data()` 指向同一块只读数据，`view()` 另外带长度。它们都借用原对象的内存，别把局部变量的指针或视图返回给外面。格式化时 `%s` 配 `text.c_str()`。传 `std::string_view v` 时用 `%.*s`，后面依次给 `static_cast<int>(v.size())` 和 `v.data()`。
