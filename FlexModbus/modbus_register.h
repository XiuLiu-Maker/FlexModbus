#ifndef MB_REGISTER_H
#define MB_REGISTER_H

#include <stdint.h>
#include "modbus_core.h"

/* ========================================================================== */
/*  Data Layout Descriptor (used by struct backend)                          */
/*  Describes how a packed C struct maps to the Modbus register address      */
/*  space: registers are allocated as 8-bit vars, 16-bit, 32-bit, 64-bit.   */
/*                                                                           */
/*  NOTE: cnt8b must be an even number. Each Modbus register in the 8-bit   */
/*  region consumes 2 bytes (MSB + LSB). An odd cnt8b leaves one byte       */
/*  orphaned and misaligns the 16-bit region.                               */
/*                                                                           */
/*  Example: cnt8b=2 -> bytes[0..1] = reg0; cnt8b=4 -> bytes[0..3] = reg0-1 */
/*           cnt8b=3 -> byte[2] orphaned (never read, skips to 16-bit)       */
/* ========================================================================== */
typedef struct {
    uint16_t cnt8b;
    uint16_t cnt16b;
    uint16_t cnt32b;
    uint16_t cnt64b;
} mb_data_layout_t;

/* ========================================================================== */
/*  Port Registry — describes what data areas are attached to a port         */
/*  NULL / 0 means that area is not present (FC returns illegal func).       */
/* ========================================================================== */
typedef struct mb_registry {
    /* Holding Registers */
    void     *holding_ctx;
    uint16_t  holding_count;

    /* Input Registers */
    void     *input_ctx;
    uint16_t  input_count;

    /* Coils — simple bit array, 8 coils per byte */
    uint8_t  *coils;
    uint16_t  coils_count;

    /* Discrete Inputs — simple bit array */
    uint8_t  *discrete;
    uint16_t  discrete_count;


} mb_registry_t;

/* ========================================================================== */
/*  Backend Interface — one-element-at-a-time                                */
/*  Core dispatches by calling these; backends implement the storage logic.  */
/*  Return MB_EX_ILLEGAL_FUNC if the area is not supported.                 */
/* ========================================================================== */
mb_error_t mbr_holding_read(void *ctx, uint16_t addr, uint16_t *val);
mb_error_t mbr_holding_write(void *ctx, uint16_t addr, uint16_t val);
mb_error_t mbr_coil_read(void *ctx, uint16_t addr, uint8_t *val);
mb_error_t mbr_coil_write(void *ctx, uint16_t addr, uint8_t val);
mb_error_t mbr_discrete_read(void *ctx, uint16_t addr, uint8_t *val);
mb_error_t mbr_input_read(void *ctx, uint16_t addr, uint16_t *val);
   
 /* ========================================================================== */
 /*  Struct Backend Context Type                                             */
 /*  Used when mb_registry_t::holding_ctx is backed by a packed C struct.        */
 /*  Define an instance of this struct and pass as reg_ctx to mb_init().     */
 /* ========================================================================== */
 typedef struct {
     void                   *data_base;
     const mb_data_layout_t *layout;   // pointer to const layout
 } mb_register_struct_ctx_t;
 
   #endif /* MB_REGISTER_H */
