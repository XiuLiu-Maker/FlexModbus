#ifndef USER_DATA_H
#define USER_DATA_H

#include <stdint.h>

/* ========================================================================== */
/*  User Data — Application Register Pool (Test Demo)                        */
/*                                                                           */
/*  This packed C struct is mapped to Modbus register address space via      */
/*  mb_data_layout_t. The struct fields are test data — their semantic       */
/*  meaning is irrelevant to the protocol stack.                             */
/*                                                                           */
/*  NOTE: cnt8b must be an even number. See modbus_register.h for details.   */
/* ========================================================================== */
struct __attribute__((packed)) UserDataStruct
{
    uint8_t   Wiring_Mode;
    uint8_t   Flag_data;

    uint16_t  Modbus_Addr;
    uint16_t  CurrentPage;
    short     Now_Password;
    short     Password;

    uint32_t  pulseConstant;

    float     Range_U;
    float     Range_I;
    float     Range_PT;
    float     Range_CT;

    float     ua;
    float     ub;
    float     uc;

    long long int data;
};

#endif /* USER_DATA_H */
