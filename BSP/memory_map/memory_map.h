#pragma once

// DTCMRAM 不可由 DMA1/DMA2 访问；D2 SRAM 用于 DMA 缓冲区。
#if defined(__GNUC__)

// 每个对象或函数使用全项目唯一的 ID，避免不同 inline 定义进入同一 COMDAT 组。
// D2 SRAM：DATA 从 Flash 复制初值，BSS 在启动时清零；DMA 缓冲区按 32 字节对齐。
#define DMA_BUFFER_DATA(id) __attribute__((section(".dma_buffer_data." #id), aligned(32)))
#define DMA_BUFFER_BSS(id) __attribute__((section(".dma_buffer_bss." #id), aligned(32)))

// D1 AXI SRAM：DATA 从 Flash 复制初值，BSS 在启动时清零。
#define RAM_D1_DATA(id) __attribute__((section(".ram_d1_data." #id), aligned(8)))
#define RAM_D1_BSS(id) __attribute__((section(".ram_d1_bss." #id), aligned(8)))

// 保留旧名称作为 BSS 宏的别名。
#define DMA_BUFFER(id) DMA_BUFFER_BSS(id)
#define RAM_D1(id) RAM_D1_BSS(id)

// 每个函数使用独立的输入段，链接时统一放入 ITCM。
#define ITCM_FUNCTION(id) __attribute__((section(".itcm_text." #id), noinline))

#else
#error "Unsupported compiler"
#endif
