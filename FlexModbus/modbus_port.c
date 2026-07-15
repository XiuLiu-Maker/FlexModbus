   /* ========================================================================== */
   /*  Modbus Port Layer — CH32V30x Specific                                    */
    /*  USART1 init/ISR, send function.                                         */
   /*  This is the only file that includes ch32v30x.h.                         */
   /* ========================================================================== */

   #include "ch32v30x.h"
   #include "modbus_core.h"
   #include "modbus_port.h"
   
   /* ========================================================================== */
   /*  Active Modbus Instance (for ISR dispatch)                                */
   /*  In multi-instance scenarios, extend with a look-up table.                */
   /* ========================================================================== */
   static mb_handle_t *s_active_mb = NULL;
   
   void mb_port_set_active(mb_handle_t *mb)
   {
       s_active_mb = mb;
   }
   
   /* ========================================================================== */
   /*  USART1 Initialization                                                    */
   /* ========================================================================== */
   void mb_port_uart_init(uint32_t baudrate,
                          uint8_t  parity,
                          uint8_t  stopbits,
                          uint8_t  wordlength)
   {
       GPIO_InitTypeDef  GPIO_InitStructure;
       USART_InitTypeDef USART_InitStructure;
       NVIC_InitTypeDef  NVIC_InitStructure;
   
       RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1 | RCC_APB2Periph_GPIOA, ENABLE);
   
       /* TX: PA9 push-pull alternate */
       GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_9;
       GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
       GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
       GPIO_Init(GPIOA, &GPIO_InitStructure);
   
       /* RX: PA10 input pull-up */
       GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_10;
       GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
       GPIO_Init(GPIOA, &GPIO_InitStructure);
   
       USART_DeInit(USART1);
   
       /* Word length / parity configuration */
       if (wordlength == 9) {
           USART_InitStructure.USART_WordLength = USART_WordLength_9b;
           USART_InitStructure.USART_Parity     = USART_Parity_No;
       } else {
           USART_InitStructure.USART_WordLength = USART_WordLength_8b;
           switch (parity) {
           case 1: /* ODD */
               USART_InitStructure.USART_Parity = USART_Parity_Odd;
               break;
           case 2: /* EVEN */
               USART_InitStructure.USART_Parity = USART_Parity_Even;
               break;
           default:
               USART_InitStructure.USART_Parity = USART_Parity_No;
               break;
           }
       }
   
       /* Stop bits */
       if (stopbits == 2)
           USART_InitStructure.USART_StopBits = USART_StopBits_2;
       else
           USART_InitStructure.USART_StopBits = USART_StopBits_1;
   
       USART_InitStructure.USART_BaudRate            = baudrate;
       USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
       USART_InitStructure.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
   
       USART_Init(USART1, &USART_InitStructure);
   
       /* Enable RXNE interrupt */
       USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
   
       NVIC_InitStructure.NVIC_IRQChannel                   = USART1_IRQn;
       NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority  = 1;
       NVIC_InitStructure.NVIC_IRQChannelSubPriority         = 1;
       NVIC_InitStructure.NVIC_IRQChannelCmd                 = ENABLE;
       NVIC_Init(&NVIC_InitStructure);
   
       USART_Cmd(USART1, ENABLE);
   }
   
   /* ========================================================================== */
   /*  USART1 ISR                                                              */
   /* ========================================================================== */
   void USART1_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
   void USART1_IRQHandler(void)
   {
       if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET) {
           uint8_t ch = USART_ReceiveData(USART1);
           if (s_active_mb != NULL) {
               mb_rx_byte(s_active_mb, ch);
           }
       }
   }
   
   /* ========================================================================== */
   /*  USART1 Send (polled TX)                                                 */
   /* ========================================================================== */
   void mb_port_send(const uint8_t *buf, uint16_t len)
   {
       for (uint16_t i = 0; i < len; i++) {
           while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
           USART_SendData(USART1, buf[i]);
       }
   }
