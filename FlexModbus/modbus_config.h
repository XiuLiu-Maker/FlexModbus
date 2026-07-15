#ifndef MB_CONFIG_H
#define MB_CONFIG_H

/* ========================================================================== */
/*  Modbus Protocol Stack Compile-Time Configuration                          */
/*  Adjust these macros to match your target resource and feature needs       */
/* ========================================================================== */

/* ------------------------------------------------------------------------- */
/*  Protocol Type Selection                                                  */
/* ------------------------------------------------------------------------- */
#define MB_ENABLE_RTU          1
#define MB_ENABLE_TCP          0
#define MB_ENABLE_UDP          0

#define MB_TRANSPORT_MBAP  (MB_ENABLE_TCP || MB_ENABLE_UDP)

/* ------------------------------------------------------------------------- */
/*  Function Code Enable (0 = exclude, 1 = include)                          */
/* ------------------------------------------------------------------------- */
#define MB_ENABLE_FC01         1   /* Read Coils             */
#define MB_ENABLE_FC02         1   /* Read Discrete Inputs   */
#define MB_ENABLE_FC03         1   /* Read Holding Registers */
#define MB_ENABLE_FC04         1   /* Read Input Registers   */
#define MB_ENABLE_FC05         1   /* Write Single Coil      */
#define MB_ENABLE_FC06         1   /* Write Single Register  */
#define MB_ENABLE_FC15         1   /* Write Multiple Coils   */
#define MB_ENABLE_FC16         1   /* Write Multiple Registers */

/* ------------------------------------------------------------------------- */
/*  Resource Limits                                                          */
/* ------------------------------------------------------------------------- */
#define MB_MAX_FRAME_LEN       256
#define MB_T35_TIMEOUT_MS      20

/* ------------------------------------------------------------------------- */
/*  CRC Strategy                                                             */
/*  1 = table lookup (256-entry, ~512B ROM)                                  */
/*  0 = runtime compute (save ROM, slower)                                   */
/* ------------------------------------------------------------------------- */
#define MB_CRC_USE_TABLE       1

/* ------------------------------------------------------------------------- */
/*  Byte Order                                                               */
/*  This stack assumes little-endian CPU (CH32V30x, STM32, etc.).            */
/*  Wire byte order for 32/64-bit multi-register values is independently     */
/*  controlled by MB_ORDER_32 / MB_ORDER_64 below — no separate endianness   */
/*  config needed.                                                           */
/* ------------------------------------------------------------------------- */

/* ------------------------------------------------------------------------- */
/*  Broadcast Support                                                        */
/* ------------------------------------------------------------------------- */
#define MB_ENABLE_BROADCAST    1
   
/* ------------------------------------------------------------------------- */
/*  Holding/Input Register Backend Selection                                 */
/*  MB_BACKEND_STRUCT: data is stored in a packed C struct                   */
/*  MB_BACKEND_ARRAY:  data is stored in a uint16_t array                    */
/* ------------------------------------------------------------------------- */
#define MB_BACKEND_STRUCT   0
#define MB_BACKEND_ARRAY    1
#define MB_HOLDING_BACKEND  MB_BACKEND_STRUCT
#define MB_INPUT_BACKEND    MB_BACKEND_ARRAY
 
/* ------------------------------------------------------------------------- */
/*  Multi-Register Byte Order for 32-bit and 64-bit Data Types               */
/*  Defines how memory bytes map to consecutive Modbus registers.            */
/*                                                                           */
/*  Given a 32-bit value 0x12345678 (AA=0x12 BB=0x34 CC=0x56 DD=0x78)        */
/*  stored in little-endian memory: base[0]=DD, base[1]=CC, base[2]=BB,      */
/*  base[3]=AA, the four formats are:                                        */
/*                                                                           */
/*  0 = ABCD : Reg N = AA BB, Reg N+1 = CC DD  (standard Modbus, big-endian) */
/*  1 = DCBA : Reg N = DD CC, Reg N+1 = BB AA                                */
/*  2 = CDAB : Reg N = CC DD, Reg N+1 = AA BB                                */
/*  3 = BADC : Reg N = BB AA, Reg N+1 = DD CC                                */
/* ------------------------------------------------------------------------- */
#define MB_ORDER_32    0
#define MB_ORDER_64    0
 
/* ------------------------------------------------------------------------- */
/*  Critical Section Protection                                              */
/*  0 = no protection (fast, for single-thread baremetal)                    */
/*  1 = disable local IRQ during multi-register access                       */
/*                                                                           */
/*  When enabled, wrap register access with user-provided macros:            */
/*    Bare-metal (CH32V30x):                                                 */
/*      #define MB_ENTER_CRITICAL()  __disable_irq()                         */
/*      #define MB_EXIT_CRITICAL()   __enable_irq()                          */
/*    FreeRTOS:                                                              */
/*      #define MB_ENTER_CRITICAL()  taskENTER_CRITICAL()                    */
/*      #define MB_EXIT_CRITICAL()   taskEXIT_CRITICAL()                     */
/*                                                                           */
/*  Macros default to empty — no protection if not overridden.               */
/* ------------------------------------------------------------------------- */
#define MB_SYNC_CRITICAL       0

#ifndef MB_ENTER_CRITICAL
#define MB_ENTER_CRITICAL()
#endif
#ifndef MB_EXIT_CRITICAL
#define MB_EXIT_CRITICAL()
#endif

#endif /* MB_CONFIG_H */
