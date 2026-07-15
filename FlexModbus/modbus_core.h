#ifndef MB_CORE_H
#define MB_CORE_H

#include <stdint.h>
#include "modbus_config.h"

/* ========================================================================== */
/*  Error and Exception Codes                                                */
/* ========================================================================== */
typedef enum {
    MB_ERR_OK             = 0,
    MB_ERR_OVERFLOW,        /* Rx buffer overflow          */
    MB_ERR_TIMEOUT,         /* T3.5 expired, lost tail     */
    MB_ERR_CRC              /* CRC mismatch                */
} mb_error_t;

/* Modbus standard exception codes (for exception response frames) */
#define MB_EX_ILLEGAL_FUNC      0x01
#define MB_EX_ILLEGAL_DATA_ADDR 0x02
#define MB_EX_ILLEGAL_DATA_VAL  0x03    /* reserved — value validation not yet implemented */
#define MB_EX_SLAVE_DEVICE_FAIL 0x04
#define MB_EX_ACK               0x05    /* reserved — no async operations yet */
#define MB_EX_SLAVE_BUSY        0x06    /* reserved — no multi-task contention */

/* ========================================================================== */
/*  Frame State                                                              */
/* ========================================================================== */
typedef enum {
    MB_STATE_IDLE    = 0,
    MB_STATE_RECVING,
    MB_STATE_READY,         /* Complete frame received, ready to process */
    MB_STATE_ERROR
} mb_state_t;

/* Forward declaration - defined in modbus_register.h */
struct mb_registry;

/* ========================================================================== */
/*  Transport Send Function Pointer                                          */
/* ========================================================================== */
typedef void (*mb_send_t)(const uint8_t *buf, uint16_t len);

/* ========================================================================== */
/*  Modbus Instance Handle                                                   */
/*  Fully stateful — one instance per Modbus port.                           */
/*  User must provide buffers, send function, and register backend ctx.     */
/* ========================================================================== */
typedef struct {
    /* ---- Configuration (set at init, read-only after) ---- */
    uint8_t         slave_addr;         /* 1..247, or 0 for broadcast */
    uint16_t        max_frame_len;      /* maximum frame size, byte   */
    uint16_t        timeout_t35;        /* T3.5 in milliseconds       */
    uint8_t         transport;          /* MB_TRANSPORT_RTU / _TCP / _UDP */

    /* ---- Rx/Tx Buffers (user-provided storage) ---- */
    uint8_t        *rx_buf;
    uint16_t        rx_len;
    uint8_t        *tx_buf;
    uint16_t        tx_len;

    /* ---- Transport Send ---- */
    mb_send_t       send_func;          /* Function to send bytes               */

    /* ---- Register Layer ---- */
    struct mb_registry *registry;

    /* ---- Internal State (do not touch from outside) ---- */
    uint8_t         frame_done;
    uint8_t         cnt_enable;
    uint16_t        cnt;
    uint8_t         error;

#if MB_TRANSPORT_MBAP
    uint16_t    tcp_trans_id;
    uint8_t     tcp_unit_id;
#endif
} mb_handle_t;

/* ========================================================================== */
/*  Transport Identifiers (used by transport field)                          */
/* ========================================================================== */
#define MB_TRANSPORT_RTU    0
#define MB_TRANSPORT_TCP    1
#define MB_TRANSPORT_UDP    2

/* ========================================================================== */
/*  API Functions                                                            */
/* ========================================================================== */

/**
 * @brief  Initialize a Modbus handle with user-provided configuration.
 *
 * Must be called once per port before any other API functions.
 * All buffers and config must remain valid for the handle lifetime.
 *
 * @param  mb        Pointer to handle to initialize
 * @param  addr      Slave address (1..247).
 *                   RTU: device address. TCP/UDP: unit ID.
 * @param  rx_buf    Receive buffer — at least max_len bytes
 * @param  tx_buf    Transmit buffer — at least max_len bytes
 * @param  max_len   Max frame length. Typically MB_MAX_FRAME_LEN.
 * @param  t35_ms    T3.5 timeout in ms (RTU). 0 = MB_T35_TIMEOUT_MS
 * @param  send_fn   Callback to transmit data.
 *                   RTU: raw bytes. TCP/UDP: MBAP frame by core.
 * @param  transport MB_TRANSPORT_RTU, _TCP, or _UDP
 * @param  registry  Pointer to mb_registry_t (data areas).
 *                   Must remain valid for handle lifetime.
 */
void mb_init(mb_handle_t *mb,
             uint8_t      addr,
             uint8_t     *rx_buf,
             uint8_t     *tx_buf,
             uint16_t     max_len,
             uint16_t     t35_ms,
             mb_send_t    send_fn,
             uint8_t      transport,
             struct mb_registry *registry);

/**
 * @brief  Feed a received byte into the Modbus RTU state machine.
 *         Call from UART RX ISR for each byte received.
 *         Stores the byte, resets T3.5, marks frame incomplete.
 *
 * @param  mb    Pointer to handle
 * @param  byte  Received byte
 */
void mb_rx_byte(mb_handle_t *mb, uint8_t byte);

#if MB_TRANSPORT_MBAP
/**
 * @brief  Feed a complete MBAP frame (TCP/UDP) into the core.
 *         Call from network stack callback when a complete frame arrives.
 *         Stores the entire frame into rx_buf; mb_process() re-parses the
 *         MBAP header and extracts the PDU.
 *
 * @param  mb     Pointer to handle
 * @param  frame  Complete MBAP frame (header + PDU)
 * @param  len    Total frame length in bytes
 */
void mb_mbap_rx(mb_handle_t *mb, const uint8_t *frame, uint16_t len);
#endif

/**
 * @brief  1ms periodic tick timer.
 *         Call from a 1ms timer ISR (e.g. TIM6).
 *         RTU: drives T3.5 inter-frame timeout.
 *         TCP/UDP: no-op (returns immediately).
 *
 * @param  mb  Pointer to handle
 */
void mb_tick_1ms(mb_handle_t *mb);

/**
 * @brief  Process a completed Modbus frame and generate a response.
 *         Call periodically from main-loop task (every 5-20 ms).
 *         Checks frame_done, parses frame (RTU or MBAP), dispatches
 *         function code, reads/writes register data, sends response.
 *
 * @param  mb  Pointer to handle
 */
void mb_process(mb_handle_t *mb);

/**
 * @brief  Compute Modbus CRC16 over a data buffer.
 *         Table lookup (fast, ~512B ROM) if MB_CRC_USE_TABLE=1,
 *         else bit-by-bit (slow, smaller ROM).
 *
 * @param  buf  Pointer to data buffer
 * @param  len  Buffer length in bytes
 * @return      CRC16 value
 */
uint16_t mb_crc16(const uint8_t *buf, uint16_t len);

#endif /* MB_CORE_H */
