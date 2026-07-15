/* ========================================================================== */
/*  User Data — Test Register Data Pool                                      */
/*                                                                           */
/*  Defines the register data that backs Holding, Input, Coils and           */
/*  Discrete Inputs areas. Separated from main.c so test configurations      */
/*  can be swapped without touching the protocol init flow.                  */
/*                                                                           */
/*  This file demonstrates both the struct backend and the array backend.    */
/* ========================================================================== */

#include "modbus_register.h"
#include "user_data.h"

/* ========================================================================== */
/*  User Data Instance — actual register data                                */
/* ========================================================================== */
struct UserDataStruct user_data = {
    .Wiring_Mode  = 1,
    .Flag_data    = 0x03,
    .Modbus_Addr         = 1,
    .CurrentPage         = 3,
    .Now_Password        = 0,
    .Password            = 0,
    .pulseConstant       = 0,
    .Range_U             = 220.9,
    .Range_I             = 5.1,
    .Range_PT            = 1.1,
    .Range_CT            = 1.43,
    .ua                  = 220.1,
    .ub                  = 220.2,
    .uc                  = 119.9,
    .data                = 0x1234567890ABCDEF,
};

/* ========================================================================== */
/*  Data Layout — maps UserDataStruct to Modbus register address space       */
/* ========================================================================== */
const mb_data_layout_t data_map = {
    .cnt8b  = 2,
    .cnt16b = 4,
    .cnt32b = 8,
    .cnt64b = 1
};

/* ========================================================================== */
/*  Test Data Buffers — Coils / Discrete Inputs / Input Registers            */
/* ========================================================================== */
uint8_t      g_coils[2]       = { 0x55, 0xAA };
uint8_t      g_discrete[1]    = { 0x0F };
uint16_t     g_input_regs[10] = { 100, 200, 300, 400, 500, 600, 700, 800, 900, 1000 };

/* ========================================================================== */
/*  Struct Backend Context — ties user_data + data_map to mb_registry        */
/* ========================================================================== */
mb_register_struct_ctx_t g_holding_ctx = {
    .data_base  = &user_data,
    .layout     = &data_map,
};

/* ========================================================================== */
/*  Port Registry — links all data areas to this port                        */
/* ========================================================================== */
mb_registry_t g_registry = {
    .holding_ctx    = &g_holding_ctx,
    .holding_count  = 25,
    .coils          = g_coils,
    .coils_count    = 16,
    .discrete       = g_discrete,
    .discrete_count = 8,
    .input_ctx      = g_input_regs,
    .input_count    = 10,
};
