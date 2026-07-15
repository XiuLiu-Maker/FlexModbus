#ifndef MB_PORT_H
#define MB_PORT_H

#include <stdint.h>
#include "modbus_core.h"

/* ========================================================================== */
/*  Port Layer API — CH32V30x specific                                       */
/* ========================================================================== */

   /**
   * @brief  Set the active Modbus instance for ISR dispatch.
   *         Must be called before enabling interrupts.
   */
   void mb_port_set_active(mb_handle_t *mb);
   
/**
   * @brief  Initialize USART1 for Modbus RTU communication.
   *         Configures GPIO (PA9=TX, PA10=RX), USART1, and NVIC.
   *         Registers the UART ISR that feeds bytes into mb_rx_byte().
   */
void mb_port_uart_init(uint32_t baudrate,
                        uint8_t  parity,
                        uint8_t  stopbits,
                        uint8_t  wordlength);

/**
   * @brief  USART1 send function — wired to mb_handle_t::send_func.
   *         Blocking polled TX on USART1.
   */
void mb_port_send(const uint8_t *buf, uint16_t len);

#endif /* MB_PORT_H */
