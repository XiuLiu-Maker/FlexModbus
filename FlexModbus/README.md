# FlexModbus — Lightweight Modbus Protocol Stack

FlexModbus is a lightweight, portable Modbus RTU/TCP/UDP protocol stack designed
for resource-constrained embedded systems (MCUs). It supports all four standard
data areas (Coils, Discrete Inputs, Input Registers, Holding Registers) with
compile-time feature selection and pluggable register backends.

## Features

- **Multiple transport protocols**: RTU (serial), TCP, UDP — same core code
- **Four Modbus data areas**: Coils, Discrete Inputs, Input Registers, Holding Registers
- **Configurable register backends**: packed C struct or plain uint16_t array
- **Compile-time trimming**: enable only the function codes and features you need
- **Multi-instance**: one handle per port, share or isolate register data
- **Pluggable HAL**: port to any MCU by implementing only 3 functions
- **No dynamic memory**: all buffers are user-provided, zero malloc
- **Tiny footprint**: ~2-4 KB ROM, <100 bytes RAM per instance (minimal config)

## Quick Start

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

## File Structure

`
Modbus/                          Protocol stack library
  modbus_config.h                Compile-time configuration
  modbus_core.h/c                Protocol core (state machine, CRC, FC dispatch)
  modbus_register.h/c            Register backends (struct, array, bit ops)
  modbus_port.h/c                Platform HAL (UART init/ISR)
  user_data.h/c                  Register data definition (test demo)
HARDWEAR/
  User_Timer.h/c                 Generic task scheduler (example)
User/
  main.c                         Application entry
`

## Configuration

| Macro | Default | Description |
|-------|---------|-------------|
| MB_ENABLE_RTU | 1 | Enable RTU transport |
| MB_ENABLE_TCP | 0 | Enable TCP transport |
| MB_ENABLE_UDP | 0 | Enable UDP transport |
| MB_ENABLE_FC01~FC16 | 0/1 | Enable individual function codes |
| MB_HOLDING_BACKEND | STRUCT | Holding register backend type |
| MB_INPUT_BACKEND | STRUCT | Input register backend type |
| MB_ORDER_32/64 | 0 | Multi-register byte order |
| MB_CRC_USE_TABLE | 1 | CRC strategy |
| MB_ENABLE_BROADCAST | 1 | Slave address 0 broadcast |
| MB_SYNC_CRITICAL | 0 | Critical section (for RTOS) |
| MB_MAX_FRAME_LEN | 256 | Max frame size (bytes) |
| MB_T35_TIMEOUT_MS | 20 | T3.5 timeout (ms) |

## Porting to a New MCU

### Step 1: Implement the HAL

Create a new modbus_port.c with 3 functions:

| Function | Purpose |
|----------|---------|
| mb_port_uart_init() | Configure UART baud rate, parity, stop bits, enable RX interrupt |
| mb_port_send() | Transmit a byte buffer (polled or DMA) |
| mb_port_timer_init() | Start a 1 ms periodic timer interrupt |

### Step 2: Wire up the ISRs

`c
// UART RX ISR
void USART_IRQHandler(void) {
    uint8_t byte = USART_ReceiveData(USART);
    mb_rx_byte(&g_mb1, byte);
}

// Timer ISR (1 ms)
void TIM_IRQHandler(void) {
    mb_tick_1ms(&g_mb1);
}
`

### Step 3: Define register data

Choose the struct backend (for mixed data types) or array backend (for uniform regs).
See examples in user_data.c.

### Step 4: Configure modbus_config.h

Enable only the function codes and transports your project needs.
Unused features compile to zero bytes.

## TCP/UDP

TCP and UDP use the MBAP frame format. Feed incoming frames via mb_mbap_rx()
instead of mb_rx_byte(). The response is returned through the same send_func
callback registered in mb_init().

`c
void on_tcp_frame(uint8_t *buf, uint16_t len) {
    mb_mbap_rx(&g_mb1, buf, len);
    mb_process(&g_mb1);
}
`

## Multi-Instance

Each physical port gets its own handle:

`c
mb_handle_t g_rtu_port;
mb_handle_t g_tcp_port;

mb_init(&g_rtu_port, 1, rx, tx, 256, 20, send, MB_TRANSPORT_RTU, &reg);
mb_init(&g_tcp_port, 1, rx, tx, 256, 20, send, MB_TRANSPORT_TCP, &reg);
`

## License

MIT
