/* ========================================================================== */
/*  Modbus Register Layer — Backend Dispatch + Coils/DI Bit Ops            */
/*  Holding & Input backends: #if-selects between STRUCT and ARRAY.        */
/*  Coils & Discrete Inputs: always bit-array operations.                  */
/* ========================================================================== */

#include <stdint.h>
#include <stddef.h>
#include "modbus_register.h"

/* ==================================================================== */
/*  Shared Struct Backend Internals (used by both Holding & Input)       */
/* ==================================================================== */
#if MB_HOLDING_BACKEND == MB_BACKEND_STRUCT || MB_INPUT_BACKEND == MB_BACKEND_STRUCT
   /*  Register Address Boundaries — computed from layout                       */
   /* ========================================================================== */
static void mb_get_region_bounds(const mb_data_layout_t *layout,
                                 uint16_t *addr_16b,
                                 uint16_t *addr_32b,
                                 uint16_t *addr_64b)
{
    *addr_16b = layout->cnt8b / 2;
    *addr_32b = *addr_16b + layout->cnt16b;
    *addr_64b = *addr_32b + layout->cnt32b * 2;
}

/* ========================================================================== */
/*  Internal Register Read                                                   */
/* ========================================================================== */
static uint16_t reg_read_internal(mb_register_struct_ctx_t *ctx, uint16_t reg_addr) {
    uint8_t *base = (uint8_t *)ctx->data_base;
    uint16_t addr_16b, addr_32b, addr_64b;
    mb_get_region_bounds(ctx->layout, &addr_16b, &addr_32b, &addr_64b);

    if (reg_addr < addr_16b) {
        uint32_t offset = (uint32_t)reg_addr * 2;
        return ((uint16_t)base[offset] << 8) | base[offset + 1];
    }

    if (reg_addr < addr_32b) {
        uint32_t offset = ctx->layout->cnt8b +
                          ((uint32_t)(reg_addr - addr_16b) * 2);
        return ((uint16_t)base[offset + 1] << 8) | base[offset];
    }

    if (reg_addr < addr_64b) {
        uint32_t base32 = ctx->layout->cnt8b +
                          (uint32_t)ctx->layout->cnt16b * 2;
        uint16_t idx32  = (reg_addr - addr_32b) / 2;
        uint8_t  part   = (reg_addr - addr_32b) % 2;
        uint32_t offset = base32 + (uint32_t)idx32 * 4;

        uint16_t value;
        #if MB_ORDER_32 == 0   /* ABCD */
            if (part == 0) value = ((uint16_t)base[offset + 3] << 8) | base[offset + 2];
            else           value = ((uint16_t)base[offset + 1] << 8) | base[offset];
        #elif MB_ORDER_32 == 1 /* DCBA: fully reversed */
            if (part == 0) value = ((uint16_t)base[offset + 0] << 8) | base[offset + 1];
            else           value = ((uint16_t)base[offset + 2] << 8) | base[offset + 3];
        #elif MB_ORDER_32 == 2 /* CDAB: swapped register pair */
            if (part == 0) value = ((uint16_t)base[offset + 1] << 8) | base[offset + 0];
            else           value = ((uint16_t)base[offset + 3] << 8) | base[offset + 2];
        #elif MB_ORDER_32 == 3 /* BADC: byte-swapped within each reg */
            if (part == 0) value = ((uint16_t)base[offset + 2] << 8) | base[offset + 3];
            else           value = ((uint16_t)base[offset + 0] << 8) | base[offset + 1];
        #else
            #error "Invalid MB_ORDER_32"
        #endif
        return value;
    }

    if (reg_addr < addr_64b + ctx->layout->cnt64b * 4) {
        uint32_t base64 = ctx->layout->cnt8b +
                          (uint32_t)ctx->layout->cnt16b * 2 +
                          (uint32_t)ctx->layout->cnt32b * 4;
        uint16_t idx64  = (uint16_t)((reg_addr - addr_64b) / 4);
        uint8_t  part   = (uint8_t)((reg_addr - addr_64b) % 4);
        uint32_t offset = base64 + (uint32_t)idx64 * 8;

        uint16_t value;
        #if MB_ORDER_64 == 0   /* ABCD */
            if (part == 0) value = ((uint16_t)base[offset + 7] << 8) | base[offset + 6];
            else if (part == 1) value = ((uint16_t)base[offset + 5] << 8) | base[offset + 4];
            else if (part == 2) value = ((uint16_t)base[offset + 3] << 8) | base[offset + 2];
            else value = ((uint16_t)base[offset + 1] << 8) | base[offset + 0];
        #elif MB_ORDER_64 == 1 /* DCBA: fully reversed */
            if (part == 0) value = ((uint16_t)base[offset + 0] << 8) | base[offset + 1];
            else if (part == 1) value = ((uint16_t)base[offset + 2] << 8) | base[offset + 3];
            else if (part == 2) value = ((uint16_t)base[offset + 4] << 8) | base[offset + 5];
            else value = ((uint16_t)base[offset + 6] << 8) | base[offset + 7];
        #elif MB_ORDER_64 == 2 /* CDAB: swapped register pair per 32-bit word */
            if (part == 0) value = ((uint16_t)base[offset + 5] << 8) | base[offset + 4];
            else if (part == 1) value = ((uint16_t)base[offset + 7] << 8) | base[offset + 6];
            else if (part == 2) value = ((uint16_t)base[offset + 1] << 8) | base[offset + 0];
            else value = ((uint16_t)base[offset + 3] << 8) | base[offset + 2];
        #elif MB_ORDER_64 == 3 /* BADC */
            if (part == 0) value = ((uint16_t)base[offset + 6] << 8) | base[offset + 7];
            else if (part == 1) value = ((uint16_t)base[offset + 4] << 8) | base[offset + 5];
            else if (part == 2) value = ((uint16_t)base[offset + 2] << 8) | base[offset + 3];
            else value = ((uint16_t)base[offset + 0] << 8) | base[offset + 1];
        #else
            #error "Invalid MB_ORDER_64"
        #endif
        return value;
    }

    return 0;
}

/* ========================================================================== */
/*  Internal Register Write                                                  */
/* ========================================================================== */
#if MB_HOLDING_BACKEND == MB_BACKEND_STRUCT
static void reg_write_internal(mb_register_struct_ctx_t *ctx, uint16_t reg_addr, uint16_t value) {
    uint8_t *base = (uint8_t *)ctx->data_base;
    uint16_t addr_16b, addr_32b, addr_64b;
    mb_get_region_bounds(ctx->layout, &addr_16b, &addr_32b, &addr_64b);

    if (reg_addr < addr_16b) {
        uint32_t offset = (uint32_t)reg_addr * 2;
        base[offset]     = (uint8_t)((value >> 8) & 0xFF);
        base[offset + 1] = (uint8_t)(value & 0xFF);
        return;
    }

    if (reg_addr < addr_32b) {
        uint32_t offset = ctx->layout->cnt8b +
                          ((uint32_t)(reg_addr - addr_16b) * 2);
        base[offset + 1] = (uint8_t)((value >> 8) & 0xFF);
        base[offset]     = (uint8_t)(value & 0xFF);
        return;
    }

    if (reg_addr < addr_64b) {
        uint32_t base32 = ctx->layout->cnt8b +
                          (uint32_t)ctx->layout->cnt16b * 2;
        uint16_t idx32  = (reg_addr - addr_32b) / 2;
        uint8_t  part   = (reg_addr - addr_32b) % 2;
        uint32_t offset = base32 + (uint32_t)idx32 * 4;

        #if MB_ORDER_32 == 0   /* ABCD */
            if (part == 0) {
                base[offset + 3] = (uint8_t)((value >> 8) & 0xFF);
                base[offset + 2] = (uint8_t)(value & 0xFF);
            } else {
                base[offset + 1] = (uint8_t)((value >> 8) & 0xFF);
                base[offset]     = (uint8_t)(value & 0xFF);
            }
        #elif MB_ORDER_32 == 1 /* DCBA: fully reversed */
            if (part == 0) {
                base[offset + 0] = (uint8_t)((value >> 8) & 0xFF);
                base[offset + 1] = (uint8_t)(value & 0xFF);
            } else {
                base[offset + 2] = (uint8_t)((value >> 8) & 0xFF);
                base[offset + 3] = (uint8_t)(value & 0xFF);
            }
        #elif MB_ORDER_32 == 2 /* CDAB: swapped register pair */
            if (part == 0) {
                base[offset + 1] = (uint8_t)((value >> 8) & 0xFF);
                base[offset]     = (uint8_t)(value & 0xFF);
            } else {
                base[offset + 3] = (uint8_t)((value >> 8) & 0xFF);
                base[offset + 2] = (uint8_t)(value & 0xFF);
            }
        #elif MB_ORDER_32 == 3 /* BADC: byte-swapped within each reg */
            if (part == 0) {
                base[offset + 2] = (uint8_t)((value >> 8) & 0xFF);
                base[offset + 3] = (uint8_t)(value & 0xFF);
            } else {
                base[offset + 0] = (uint8_t)((value >> 8) & 0xFF);
                base[offset + 1] = (uint8_t)(value & 0xFF);
            }
        #else
            #error "Invalid MB_ORDER_32"
        #endif
        return;
    }

    if (reg_addr < addr_64b + ctx->layout->cnt64b * 4) {
        uint32_t base64 = ctx->layout->cnt8b +
                          (uint32_t)ctx->layout->cnt16b * 2 +
                          (uint32_t)ctx->layout->cnt32b * 4;
        uint16_t idx64  = (uint16_t)((reg_addr - addr_64b) / 4);
        uint8_t  part   = (uint8_t)((reg_addr - addr_64b) % 4);
        uint32_t offset = base64 + (uint32_t)idx64 * 8;

        #if MB_ORDER_64 == 0   /* ABCD */
            if (part == 0) {
                base[offset + 7] = (uint8_t)((value >> 8) & 0xFF);
                base[offset + 6] = (uint8_t)(value & 0xFF);
            } else if (part == 1) {
                base[offset + 5] = (uint8_t)((value >> 8) & 0xFF);
                base[offset + 4] = (uint8_t)(value & 0xFF);
            } else if (part == 2) {
                base[offset + 3] = (uint8_t)((value >> 8) & 0xFF);
                base[offset + 2] = (uint8_t)(value & 0xFF);
            } else {
                base[offset + 1] = (uint8_t)((value >> 8) & 0xFF);
                base[offset + 0] = (uint8_t)(value & 0xFF);
            }
        #elif MB_ORDER_64 == 1 /* DCBA: fully reversed */
            if (part == 0) {
                base[offset + 0] = (uint8_t)((value >> 8) & 0xFF);
                base[offset + 1] = (uint8_t)(value & 0xFF);
            } else if (part == 1) {
                base[offset + 2] = (uint8_t)((value >> 8) & 0xFF);
                base[offset + 3] = (uint8_t)(value & 0xFF);
            } else if (part == 2) {
                base[offset + 4] = (uint8_t)((value >> 8) & 0xFF);
                base[offset + 5] = (uint8_t)(value & 0xFF);
            } else {
                base[offset + 6] = (uint8_t)((value >> 8) & 0xFF);
                base[offset + 7] = (uint8_t)(value & 0xFF);
            }
        #elif MB_ORDER_64 == 2 /* CDAB: swapped register pair per 32-bit word */
            if (part == 0) {
                base[offset + 5] = (uint8_t)((value >> 8) & 0xFF);
                base[offset + 4] = (uint8_t)(value & 0xFF);
            } else if (part == 1) {
                base[offset + 7] = (uint8_t)((value >> 8) & 0xFF);
                base[offset + 6] = (uint8_t)(value & 0xFF);
            } else if (part == 2) {
                base[offset + 1] = (uint8_t)((value >> 8) & 0xFF);
                base[offset + 0] = (uint8_t)(value & 0xFF);
            } else {
                base[offset + 3] = (uint8_t)((value >> 8) & 0xFF);
                base[offset + 2] = (uint8_t)(value & 0xFF);
            }
        #elif MB_ORDER_64 == 3 /* BADC */
            if (part == 0) {
                base[offset + 6] = (uint8_t)((value >> 8) & 0xFF);
                base[offset + 7] = (uint8_t)(value & 0xFF);
            } else if (part == 1) {
                base[offset + 4] = (uint8_t)((value >> 8) & 0xFF);
                base[offset + 5] = (uint8_t)(value & 0xFF);
            } else if (part == 2) {
                base[offset + 2] = (uint8_t)((value >> 8) & 0xFF);
                base[offset + 3] = (uint8_t)(value & 0xFF);
            } else {
                base[offset + 0] = (uint8_t)((value >> 8) & 0xFF);
                base[offset + 1] = (uint8_t)(value & 0xFF);
            }
        #else
            #error "Invalid MB_ORDER_64"
        #endif
        return;
    }
}

/* ========================================================================== */
/*  Public API — mbr_holding_read/write                                      */
/* ========================================================================== */
#endif /* MB_HOLDING_BACKEND (reg_write) */
#endif /* MB_BACKEND_STRUCT (shared struct internals) */

/* Holding struct backend wrappers */
#if MB_HOLDING_BACKEND == MB_BACKEND_STRUCT
static uint16_t holding_read_internal(void *vctx, uint16_t addr) {
    return reg_read_internal((mb_register_struct_ctx_t *)vctx, addr);
}
static void holding_write_internal(void *vctx, uint16_t addr, uint16_t val) {
    reg_write_internal((mb_register_struct_ctx_t *)vctx, addr, val);
}
#endif

/* ==================================================================== */
/*  Input Read (reuses struct logic)                                         */
/* ==================================================================== */
#if MB_INPUT_BACKEND == MB_BACKEND_STRUCT
static uint16_t input_read_internal(void *vctx, uint16_t addr) {
    return reg_read_internal((mb_register_struct_ctx_t *)vctx, addr);
}
#endif

/* ==================================================================== */
/*  Array Backend Internals (simple uint16_t[] access)                  */
/* ==================================================================== */
#if MB_HOLDING_BACKEND == MB_BACKEND_ARRAY
static uint16_t holding_read_internal(void *ctx, uint16_t addr) {
    return ((uint16_t *)ctx)[addr];
}
static void holding_write_internal(void *ctx, uint16_t addr, uint16_t val) {
    ((uint16_t *)ctx)[addr] = val;
}
#endif

#if MB_INPUT_BACKEND == MB_BACKEND_ARRAY
static uint16_t input_read_internal(void *ctx, uint16_t addr) {
    return ((uint16_t *)ctx)[addr];
}
#endif

/* ==================================================================== */
/*  Public API — Holding Registers                                     */
/* ==================================================================== */
#if MB_HOLDING_BACKEND == MB_BACKEND_STRUCT || MB_HOLDING_BACKEND == MB_BACKEND_ARRAY
mb_error_t mbr_holding_read(void *ctx, uint16_t addr, uint16_t *val) {
    if (ctx == NULL || val == NULL) return MB_EX_SLAVE_DEVICE_FAIL;
#if MB_SYNC_CRITICAL
    MB_ENTER_CRITICAL();
#endif
    *val = holding_read_internal(ctx, addr);
#if MB_SYNC_CRITICAL
    MB_EXIT_CRITICAL();
#endif
    return MB_ERR_OK;
}
mb_error_t mbr_holding_write(void *ctx, uint16_t addr, uint16_t val) {
    if (ctx == NULL) return MB_EX_SLAVE_DEVICE_FAIL;
#if MB_SYNC_CRITICAL
    MB_ENTER_CRITICAL();
#endif
    holding_write_internal(ctx, addr, val);
#if MB_SYNC_CRITICAL
    MB_EXIT_CRITICAL();
#endif
    return MB_ERR_OK;
}
#else /* unsupported backend */
mb_error_t mbr_holding_read(void *ctx, uint16_t addr, uint16_t *val) { (void)ctx; (void)addr; (void)val; return MB_EX_ILLEGAL_FUNC; }
mb_error_t mbr_holding_write(void *ctx, uint16_t addr, uint16_t val) { (void)ctx; (void)addr; (void)val; return MB_EX_ILLEGAL_FUNC; }
#endif

/* ==================================================================== */
/*  Public API — Input Registers (read-only)                            */
/* ==================================================================== */
#if MB_INPUT_BACKEND == MB_BACKEND_STRUCT || MB_INPUT_BACKEND == MB_BACKEND_ARRAY
mb_error_t mbr_input_read(void *ctx, uint16_t addr, uint16_t *val) {
    if (ctx == NULL || val == NULL) return MB_EX_SLAVE_DEVICE_FAIL;
#if MB_SYNC_CRITICAL
    MB_ENTER_CRITICAL();
#endif
    *val = input_read_internal(ctx, addr);
#if MB_SYNC_CRITICAL
    MB_EXIT_CRITICAL();
#endif
    return MB_ERR_OK;
}
#else /* unsupported backend */
mb_error_t mbr_input_read(void *ctx, uint16_t addr, uint16_t *val) { (void)ctx; (void)addr; (void)val; return MB_EX_ILLEGAL_FUNC; }
#endif

/* ==================================================================== */
/*  Public API — Coils (bit array, 8/byte)                              */
/* ==================================================================== */
mb_error_t mbr_coil_read(void *ctx, uint16_t addr, uint8_t *val) {
    uint8_t *bits = (uint8_t *)ctx;
    if (bits == NULL || val == NULL) return MB_EX_SLAVE_DEVICE_FAIL;
#if MB_SYNC_CRITICAL
    MB_ENTER_CRITICAL();
#endif
    *val = (bits[addr / 8] >> (addr % 8)) & 1;
#if MB_SYNC_CRITICAL
    MB_EXIT_CRITICAL();
#endif
    return MB_ERR_OK;
}
mb_error_t mbr_coil_write(void *ctx, uint16_t addr, uint8_t val) {
    uint8_t *bits = (uint8_t *)ctx;
    if (bits == NULL) return MB_EX_SLAVE_DEVICE_FAIL;
#if MB_SYNC_CRITICAL
    MB_ENTER_CRITICAL();
#endif
    if (val & 1) bits[addr / 8] |=  (1 << (addr % 8));
    else         bits[addr / 8] &= ~(1 << (addr % 8));
#if MB_SYNC_CRITICAL
    MB_EXIT_CRITICAL();
#endif
    return MB_ERR_OK;
}

/* ==================================================================== */
/*  Public API — Discrete Inputs (bit array, 8/byte)                    */
/* ==================================================================== */
mb_error_t mbr_discrete_read(void *ctx, uint16_t addr, uint8_t *val) {
    uint8_t *bits = (uint8_t *)ctx;
    if (bits == NULL || val == NULL) return MB_EX_SLAVE_DEVICE_FAIL;
#if MB_SYNC_CRITICAL
    MB_ENTER_CRITICAL();
#endif
    *val = (bits[addr / 8] >> (addr % 8)) & 1;
#if MB_SYNC_CRITICAL
    MB_EXIT_CRITICAL();
#endif
    return MB_ERR_OK;
}
