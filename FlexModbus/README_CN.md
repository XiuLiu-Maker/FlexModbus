# FlexModbus — 轻量级 Modbus 协议栈

FlexModbus 是一款为资源受限的嵌入式 MCU 设计的轻量级 Modbus RTU/TCP/UDP 协议栈。
支持全部四种标准数据区（Coils、Discrete Inputs、Input Registers、Holding Registers），
提供编译期功能裁剪和可插拔的寄存器后端。

## 特性

- **多传输协议**：RTU（串口）、TCP、UDP — 共用同一套协议核心
- **四种数据区**：Coils、Discrete Inputs、Input Registers、Holding Registers
- **可配置寄存器后端**：支持 packed C struct 或纯 uint16_t 数组
- **编译期裁剪**：只编译所需的功能码和协议类型，未启用部分零体积
- **多实例**：每个端口一个 handle，数据区可共享或隔离
- **可移植 HAL**：仅需实现 3 个函数即可移植到任意 MCU
- **零动态内存**：所有缓冲区由用户提供，无 malloc
- **极小体积**：~2-4 KB ROM，每实例 <100 字节 RAM（最小配置）

## 快速开始

`c
#include "modbus_core.h"
#include "modbus_port.h"

mb_handle_t g_mb1;
uint8_t     g_rx[256], g_tx[256];

int main(void) {
    mb_init(&g_mb1, 1, g_rx, g_tx, 256, 20,
            mb_port_send, MB_TRANSPORT_RTU, &g_registry);
            mb_port_set_active(&g_mb1);
            mb_port_uart_init(9600, 0, 1, 8);
            mb_port_timer_init();

    while (1) {
        Task_Scheduler_Run();
    }
}
`

## 文件结构

`
Modbus/                         协议栈库
  modbus_config.h               编译期配置（功能码/协议/字节序等）
  modbus_core.h/c               协议核心（帧状态机、CRC、FC 分发）
  modbus_register.h/c           寄存器后端（struct、array、位操作）
  modbus_port.h/c               平台 HAL（UART 初始化/ISR）
  user_data.h/c                 寄存器数据定义（测试示例）
HARDWEAR/
  User_Timer.h/c                任务调度器（示例）
User/
  main.c                        应用入口
`

## 配置项

| 宏 | 默认值 | 说明 |
|-------|---------|------|
| MB_ENABLE_RTU | 1 | 启用 RTU 传输 |
| MB_ENABLE_TCP | 0 | 启用 TCP 传输 |
| MB_ENABLE_UDP | 0 | 启用 UDP 传输 |
| MB_ENABLE_FC01~FC16 | 0/1 | 启用各功能码 |
| MB_HOLDING_BACKEND | STRUCT | Holding 寄存器后端类型 |
| MB_INPUT_BACKEND | STRUCT | Input 寄存器后端类型 |
| MB_ORDER_32/64 | 0 | 多寄存器字节序 |
| MB_CRC_USE_TABLE | 1 | CRC 策略：查表或实时计算 |
| MB_ENABLE_BROADCAST | 1 | 从机地址 0 广播 |
| MB_SYNC_CRITICAL | 0 | 临界段保护（RTOS 场景） |
| MB_MAX_FRAME_LEN | 256 | 最大帧长度（字节） |
| MB_T35_TIMEOUT_MS | 20 | T3.5 帧间隔超时（毫秒） |

## 移植到新 MCU

### 第一步：实现 HAL

新建 modbus_port.c，实现 3 个函数：

| 函数 | 用途 |
|------|------|
| mb_port_uart_init() | 配置 UART 波特率/校验/停止位，使能 RX 中断 |
| mb_port_send() | 发送一段字节数据（轮询或 DMA） |
| mb_port_timer_init() | 启动 1ms 周期定时器中断 |

### 第二步：对接 ISR

`c
// UART 接收中断
void USART_IRQHandler(void) {
    uint8_t byte = USART_ReceiveData(USART);
    mb_rx_byte(&g_mb1, byte);
}

// 1ms 定时器中断
void TIM_IRQHandler(void) {
    mb_tick_1ms(&g_mb1);
}
`

### 第三步：定义寄存器数据

选择 struct 后端（混合数据类型）或数组后端（纯 uint16）。
参考 user_data.c 中的示例。

### 第四步：配置 modbus_config.h

只启用项目需要的功能码和传输协议。未启用的功能在编译后不占空间。

## TCP/UDP 移植

TCP 和 UDP 使用 MBAP 帧格式。网络栈收到完整帧后调用 mb_mbap_rx()
替代 mb_rx_byte()。响应通过 mb_init() 注册的 send_func 回调发出。

`c
void on_tcp_frame(uint8_t *buf, uint16_t len) {
    mb_mbap_rx(&g_mb1, buf, len);
    mb_process(&g_mb1);
}
`

## 多实例

每个物理端口独立分配一个 handle：

`c
mb_handle_t g_rtu_port;      // RS-485
mb_handle_t g_tcp_port;      // 以太网

mb_init(&g_rtu_port, 1, rx, tx, 256, 20, send, MB_TRANSPORT_RTU, &reg);
mb_init(&g_tcp_port, 1, rx, tx, 256, 20, send, MB_TRANSPORT_TCP, &reg);
`

## 许可证

MIT
