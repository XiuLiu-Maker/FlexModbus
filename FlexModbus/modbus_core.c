/* ========================================================================== */
/*  Modbus Protocol Core — Pure C, no MCU dependency                         */
/*  Handles: frame state machine, CRC, FC dispatch, register access,         */
/*           exception response                                              */
/* ========================================================================== */

#include <stdint.h>
#include <stddef.h>
#include "modbus_core.h"
#include "modbus_register.h"

/* ========================================================================== */
/*  CRC16 Lookup Table (512B ROM, ~8x faster than runtime compute)           */
/* ========================================================================== */
#if MB_CRC_USE_TABLE
static const uint16_t s_crc16_table[256] = {
    0x0000, 0xC0C1, 0xC181, 0x0140, 0xC301, 0x03C0, 0x0280, 0xC241,
    0xC601, 0x06C0, 0x0780, 0xC741, 0x0500, 0xC5C1, 0xC481, 0x0440,
    0xCC01, 0x0CC0, 0x0D80, 0xCD41, 0x0F00, 0xCFC1, 0xCE81, 0x0E40,
    0x0A00, 0xCAC1, 0xCB81, 0x0B40, 0xC901, 0x09C0, 0x0880, 0xC841,
    0xD801, 0x18C0, 0x1980, 0xD941, 0x1B00, 0xDBC1, 0xDA81, 0x1A40,
    0x1E00, 0xDEC1, 0xDF81, 0x1F40, 0xDD01, 0x1DC0, 0x1C80, 0xDC41,
    0x1400, 0xD4C1, 0xD581, 0x1540, 0xD701, 0x17C0, 0x1680, 0xD641,
    0xD201, 0x12C0, 0x1380, 0xD341, 0x1100, 0xD1C1, 0xD081, 0x1040,
    0xF001, 0x30C0, 0x3180, 0xF141, 0x3300, 0xF3C1, 0xF281, 0x3240,
    0x3600, 0xF6C1, 0xF781, 0x3740, 0xF501, 0x35C0, 0x3480, 0xF441,
    0x3C00, 0xFCC1, 0xFD81, 0x3D40, 0xFF01, 0x3FC0, 0x3E80, 0xFE41,
    0xFA01, 0x3AC0, 0x3B80, 0xFB41, 0x3900, 0xF9C1, 0xF881, 0x3840,
    0x2800, 0xE8C1, 0xE981, 0x2940, 0xEB01, 0x2BC0, 0x2A80, 0xEA41,
    0xEE01, 0x2EC0, 0x2F80, 0xEF41, 0x2D00, 0xEDC1, 0xEC81, 0x2C40,
    0xE401, 0x24C0, 0x2580, 0xE541, 0x2700, 0xE7C1, 0xE681, 0x2640,
    0x2200, 0xE2C1, 0xE381, 0x2340, 0xE101, 0x21C0, 0x2080, 0xE041,
    0xA001, 0x60C0, 0x6180, 0xA141, 0x6300, 0xA3C1, 0xA281, 0x6240,
    0x6600, 0xA6C1, 0xA781, 0x6740, 0xA501, 0x65C0, 0x6480, 0xA441,
    0x6C00, 0xACC1, 0xAD81, 0x6D40, 0xAF01, 0x6FC0, 0x6E80, 0xAE41,
    0xAA01, 0x6AC0, 0x6B80, 0xAB41, 0x6900, 0xA9C1, 0xA881, 0x6840,
    0x7800, 0xB8C1, 0xB981, 0x7940, 0xBB01, 0x7BC0, 0x7A80, 0xBA41,
    0xBE01, 0x7EC0, 0x7F80, 0xBF41, 0x7D00, 0xBDC1, 0xBC81, 0x7C40,
    0xB401, 0x74C0, 0x7580, 0xB541, 0x7700, 0xB7C1, 0xB681, 0x7640,
    0x7200, 0xB2C1, 0xB381, 0x7340, 0xB101, 0x71C0, 0x7080, 0xB041,
    0x5000, 0x90C1, 0x9181, 0x5140, 0x9301, 0x53C0, 0x5280, 0x9241,
    0x9601, 0x56C0, 0x5780, 0x9741, 0x5500, 0x95C1, 0x9481, 0x5440,
    0x9C01, 0x5CC0, 0x5D80, 0x9D41, 0x5F00, 0x9FC1, 0x9E81, 0x5E40,
    0x5A00, 0x9AC1, 0x9B81, 0x5B40, 0x9901, 0x59C0, 0x5880, 0x9841,
    0x8801, 0x48C0, 0x4980, 0x8941, 0x4B00, 0x8BC1, 0x8A81, 0x4A40,
    0x4E00, 0x8EC1, 0x8F81, 0x4F40, 0x8D01, 0x4DC0, 0x4C80, 0x8C41,
    0x4400, 0x84C1, 0x8581, 0x4540, 0x8701, 0x47C0, 0x4680, 0x8641,
    0x8201, 0x42C0, 0x4380, 0x8341, 0x4100, 0x81C1, 0x8081, 0x4040
};
#endif

/* ========================================================================== */
/*  CRC16 Computation                                                        */
/* ========================================================================== */
uint16_t mb_crc16(const uint8_t *buf, uint16_t len)
{
    uint16_t crc = 0xFFFF;

#if MB_CRC_USE_TABLE
    while (len--) {
        crc = (crc >> 8) ^ s_crc16_table[(crc ^ *buf++) & 0xFF];
    }
#else
    while (len--) {
        crc ^= *buf++;
        for (uint8_t i = 0; i < 8; i++) {
            if (crc & 0x0001)
                crc = (crc >> 1) ^ 0xA001;
            else
                crc >>= 1;
        }
    }
#endif

    return crc;
}

/* ========================================================================== */
/*  Frame: [slave_addr][0x80 | func][exception_code][CRC_L][CRC_H]          */
/* ========================================================================== */
static void mb_send_exception(mb_handle_t *mb, uint8_t func, uint8_t exception)
{
#if MB_TRANSPORT_MBAP
    if (mb->transport >= MB_TRANSPORT_TCP) {
        uint8_t tcp_frame[260];
        tcp_frame[0] = (uint8_t)(mb->tcp_trans_id >> 8);
        tcp_frame[1] = (uint8_t)(mb->tcp_trans_id & 0xFF);
        tcp_frame[2] = 0; tcp_frame[3] = 0;
        tcp_frame[4] = 0; tcp_frame[5] = 3;
        tcp_frame[6] = mb->tcp_unit_id;
        tcp_frame[7] = func | 0x80;
        tcp_frame[8] = exception;
        mb->tx_len = 9;
        mb->send_func(tcp_frame, mb->tx_len);
        return;
    }
#endif
    uint16_t crc;
    mb->tx_buf[0] = mb->slave_addr;
    mb->tx_buf[1] = func | 0x80;
    mb->tx_buf[2] = exception;
    crc = mb_crc16(mb->tx_buf, 3);
    mb->tx_buf[3] = (uint8_t)(crc & 0xFF);
    mb->tx_buf[4] = (uint8_t)((crc >> 8) & 0xFF);
    mb->tx_len = 5;
    mb->send_func(mb->tx_buf, mb->tx_len);
}

/* ========================================================================== */
/*  API: mb_init                                                             */
/* ========================================================================== */
void mb_init(mb_handle_t *mb,
             uint8_t      addr,
             uint8_t     *rx_buf,
             uint8_t     *tx_buf,
             uint16_t     max_len,
             uint16_t     t35_ms,
             mb_send_t    send_fn,
             uint8_t      transport,
             struct mb_registry *registry)
{
    mb->slave_addr    = addr;
    mb->max_frame_len = max_len;
    mb->timeout_t35   = (t35_ms != 0) ? t35_ms : MB_T35_TIMEOUT_MS;
    mb->transport     = transport;

    mb->rx_buf        = rx_buf;
    mb->tx_buf        = tx_buf;
    mb->rx_len        = 0;
    mb->tx_len        = 0;

    mb->registry      = registry;

    mb->send_func     = send_fn;

    mb->frame_done    = 0;
    mb->cnt_enable    = 0;
    mb->cnt           = 0;
    mb->error         = (uint8_t)MB_ERR_OK;
}

/* ========================================================================== */
/*  API: mb_rx_byte                                                          */
/*  Feed a received byte into the state machine.                             */
/*  Called from UART RX ISR.                                                 */
/* ========================================================================== */
void mb_rx_byte(mb_handle_t *mb, uint8_t byte)
{
    if (mb->rx_len >= mb->max_frame_len) {
        mb->error = (uint8_t)MB_ERR_OVERFLOW;
        return;
    }

    mb->rx_buf[mb->rx_len++] = byte;

    /* Reset T3.5 counter on every byte received */
    mb->cnt        = 0;
    mb->cnt_enable = 1;
    mb->frame_done = 0;
}

/* ========================================================================== */
/*  API: mb_tick_1ms                                                         */
/*  Drives T3.5 timeout. Call from 1ms timer ISR.                           */
/* ========================================================================== */
void mb_tick_1ms(mb_handle_t *mb)
{
#if MB_ENABLE_RTU
    if (mb->transport != MB_TRANSPORT_RTU) return;
    if (mb->cnt_enable) {
        mb->cnt++;
        if (mb->cnt >= mb->timeout_t35) {
            mb->cnt_enable = 0;
            mb->frame_done = 1;
            mb->cnt        = 0;
        }
    }
#else
    (void)mb;
#endif
}

/* ========================================================================== */
/*  API: mb_process                                                          */
/*  Process a completed frame. Call from main-loop task.                     */
/* ========================================================================== */


/* ========================================================================== */
/*  mb_send_pdu — unified send for RTU & TCP                                */
/*  frame_len:  bytes from tx_buf[0] for RTU (incl. slave_addr)          */
/*  pdu_len:   bytes from tx_buf[1] for MBAP (func + data)            */
/* ========================================================================== */
static void mb_send_pdu(mb_handle_t *mb, uint16_t frame_len, uint16_t pdu_len) {
#if MB_TRANSPORT_MBAP
    if (mb->transport >= MB_TRANSPORT_TCP) {
        uint8_t tcp_frame[MB_MAX_FRAME_LEN + 7];
        tcp_frame[0] = (uint8_t)(mb->tcp_trans_id >> 8);
        tcp_frame[1] = (uint8_t)(mb->tcp_trans_id & 0xFF);
        tcp_frame[2] = 0;  tcp_frame[3] = 0;
        tcp_frame[4] = (uint8_t)((pdu_len + 1) >> 8);
        tcp_frame[5] = (uint8_t)(pdu_len + 1);
        tcp_frame[6] = mb->tcp_unit_id;
        for (uint16_t i = 0; i < pdu_len; i++) tcp_frame[7 + i] = mb->tx_buf[1 + i];
        mb->tx_len = pdu_len + 7;
        mb->send_func(tcp_frame, mb->tx_len);
        return;
    }
#endif
    uint16_t crc = mb_crc16(mb->tx_buf, frame_len);
    mb->tx_buf[frame_len]     = (uint8_t)(crc & 0xFF);
    mb->tx_buf[frame_len + 1] = (uint8_t)((crc >> 8) & 0xFF);
    mb->tx_len = frame_len + 2;
    mb->send_func(mb->tx_buf, mb->tx_len);
}

#if MB_TRANSPORT_MBAP
/* ========================================================================== */
/*  mb_mbap_rx — feed a complete MBAP frame (TCP/UDP)                    */
/*  Stores the entire frame into rx_buf. mb_process() re-parses the MBAP   */
/*  header and extracts the PDU — consistent with byte-by-byte RX path.    */
/* ========================================================================== */
void mb_mbap_rx(mb_handle_t *mb, const uint8_t *frame, uint16_t len) {
    uint16_t protocol;
    if (len < 7 || len > mb->max_frame_len) return;
    protocol = (uint16_t)frame[2] << 8 | frame[3];
    if (protocol != 0) return;
    for (uint16_t i = 0; i < len; i++) mb->rx_buf[i] = frame[i];
    mb->rx_len = len;
    mb->cnt_enable = 0;
    mb->cnt = 0;
    mb->frame_done = 1;
}
#endif /* MB_TRANSPORT_MBAP */

void mb_process(mb_handle_t *mb)
{

    if (mb->frame_done == 0)
        return;

    /* ---- Minimum frame sanity ---- */
#if MB_TRANSPORT_MBAP
    if (mb->transport >= MB_TRANSPORT_TCP) {
        uint16_t proto = (uint16_t)mb->rx_buf[2] << 8 | mb->rx_buf[3];
        if (mb->rx_len < 7 || proto != 0) goto reset;
        mb->tcp_trans_id = (uint16_t)mb->rx_buf[0] << 8 | mb->rx_buf[1];
        mb->tcp_unit_id  = mb->rx_buf[6];
        uint16_t pdu_len = (uint16_t)(mb->rx_buf[4] << 8 | mb->rx_buf[5]) - 1;
        if (pdu_len > mb->max_frame_len) pdu_len = mb->max_frame_len;
        mb->rx_buf[0] = mb->tcp_unit_id;
        for (uint16_t i = 0; i < pdu_len; i++) mb->rx_buf[1 + i] = mb->rx_buf[7 + i];
        mb->rx_len = pdu_len + 1;
    }
#endif
    if (mb->rx_len < 2) {
        goto reset;
    }

    /* ---- Address check ---- */
    {
        uint8_t rx_addr = mb->rx_buf[0];
        if (rx_addr != mb->slave_addr
#if MB_ENABLE_BROADCAST
            && rx_addr != 0
#endif
            ) {
            goto reset;
        }
    }

    /* ---- RTU CRC check ---- */
#if MB_ENABLE_RTU
    if (mb->transport == MB_TRANSPORT_RTU) {
        uint16_t calc_crc = mb_crc16(mb->rx_buf, mb->rx_len - 2);
        uint16_t rx_crc   = (uint16_t)mb->rx_buf[mb->rx_len - 1] << 8 |
                             mb->rx_buf[mb->rx_len - 2];
        if (calc_crc != rx_crc) {
            mb->error = (uint8_t)MB_ERR_CRC;
            goto reset;
        }
    }
#endif

    /* ---- Function code dispatch ---- */
    {
        uint8_t  func = mb->rx_buf[1];
        uint8_t  slave_addr = mb->rx_buf[0];

        switch (func) {

#if MB_ENABLE_FC03
        case 0x03:  /* Read Holding Registers */
        {
            uint16_t reg_addr = (uint16_t)mb->rx_buf[2] << 8 | mb->rx_buf[3];
            uint16_t reg_num  = (uint16_t)mb->rx_buf[4] << 8 | mb->rx_buf[5];
            uint16_t pos;

            if (mb->registry == NULL || (uint32_t)reg_addr + reg_num > mb->registry->holding_count) {
                mb_send_exception(mb, func, MB_EX_ILLEGAL_DATA_ADDR);
                goto reset;
            }

#if MB_ENABLE_BROADCAST
            if (slave_addr == 0) goto reset;
#endif
            mb->tx_buf[0] = slave_addr;
            mb->tx_buf[1] = func;
            mb->tx_buf[2] = (uint8_t)(reg_num * 2);

            pos = 3;
            for (uint16_t i = 0; i < reg_num; i++) {
                uint16_t val;
                if (mbr_holding_read(mb->registry->holding_ctx, reg_addr + i, &val) != MB_ERR_OK) {
                    mb_send_exception(mb, func, MB_EX_SLAVE_DEVICE_FAIL);
                    goto reset;
                }
                mb->tx_buf[pos++] = (uint8_t)(val >> 8);
                mb->tx_buf[pos++] = (uint8_t)(val & 0xFF);
            }

            mb_send_pdu(mb, pos, pos - 1);
            break;
        }
#endif /* MB_ENABLE_FC03 */

#if MB_ENABLE_FC06
        case 0x06:  /* Write Single Register */
        {
            uint16_t reg_addr    = (uint16_t)mb->rx_buf[2] << 8 | mb->rx_buf[3];
            uint16_t write_value = (uint16_t)mb->rx_buf[4] << 8 | mb->rx_buf[5];
            if (mb->registry == NULL || reg_addr >= mb->registry->holding_count) {
                mb_send_exception(mb, func, MB_EX_ILLEGAL_DATA_ADDR);
                goto reset;
            }

            if (mbr_holding_write(mb->registry->holding_ctx, reg_addr, write_value) != MB_ERR_OK) {
                mb_send_exception(mb, func, MB_EX_SLAVE_DEVICE_FAIL);
                goto reset;
            }

            /* Echo back the request as response */
            for (uint8_t i = 0; i < 6; i++)
                mb->tx_buf[i] = mb->rx_buf[i];

#if MB_ENABLE_BROADCAST
            if (slave_addr != 0)
#endif
            mb_send_pdu(mb, 6, 5);
            break;
        }
#endif /* MB_ENABLE_FC06 */

#if MB_ENABLE_FC16
        case 0x10:  /* Write Multiple Registers */
        {
            uint16_t reg_addr = (uint16_t)mb->rx_buf[2] << 8 | mb->rx_buf[3];
            uint16_t reg_num  = (uint16_t)mb->rx_buf[4] << 8 | mb->rx_buf[5];
            uint8_t  data_ptr;

            if (mb->registry == NULL || (uint32_t)reg_addr + reg_num > mb->registry->holding_count) {
                mb_send_exception(mb, func, MB_EX_ILLEGAL_DATA_ADDR);
                goto reset;
            }

            data_ptr = 7;
            for (uint16_t i = 0; i < reg_num; i++) {
                uint16_t write_val = (uint16_t)mb->rx_buf[data_ptr] << 8 |
                                      mb->rx_buf[data_ptr + 1];
                data_ptr += 2;
                if (mbr_holding_write(mb->registry->holding_ctx, reg_addr + i, write_val) != MB_ERR_OK) {
                    mb_send_exception(mb, func, MB_EX_SLAVE_DEVICE_FAIL);
                    goto reset;
                }
            }

            /* Response: slave + func + starting_addr + reg_count + CRC */
            mb->tx_buf[0] = slave_addr;
            mb->tx_buf[1] = func;
            mb->tx_buf[2] = mb->rx_buf[2];  /* addr MSB */
            mb->tx_buf[3] = mb->rx_buf[3];  /* addr LSB */
            mb->tx_buf[4] = mb->rx_buf[4];  /* count MSB */
            mb->tx_buf[5] = mb->rx_buf[5];  /* count LSB */

#if MB_ENABLE_BROADCAST
            if (slave_addr != 0)
#endif
            mb_send_pdu(mb, 6, 5);
            break;
        }
#endif /* MB_ENABLE_FC16 */

#if MB_ENABLE_FC01
        case 0x01:  /* Read Coils */
        {
            uint16_t coil_addr = (uint16_t)mb->rx_buf[2] << 8 | mb->rx_buf[3];
            uint16_t coil_num  = (uint16_t)mb->rx_buf[4] << 8 | mb->rx_buf[5];
            uint8_t  byte_cnt;
            uint8_t  coil_bit;
            uint16_t pos;

            if (mb->registry == NULL || (uint32_t)coil_addr + coil_num > mb->registry->coils_count) {
                mb_send_exception(mb, func, MB_EX_ILLEGAL_DATA_ADDR);
                goto reset;
            }

            byte_cnt = (uint8_t)((coil_num + 7) / 8);
            mb->tx_buf[0] = slave_addr;
            mb->tx_buf[1] = func;
            mb->tx_buf[2] = byte_cnt;

            for (uint16_t i = 0; i < coil_num; i++) {
                if (i % 8 == 0) mb->tx_buf[3 + i/8] = 0;
                mb_error_t err = mbr_coil_read(mb->registry->coils, coil_addr + i, &coil_bit);
                if (err) { mb_send_exception(mb, func, err); goto reset; }
                if (coil_bit) mb->tx_buf[3 + i/8] |= (1 << (i % 8));
            }

#if MB_ENABLE_BROADCAST
            if (slave_addr == 0) goto reset;
#endif
            pos = 3 + byte_cnt;
            mb_send_pdu(mb, pos, pos - 1);
            break;
        }
#endif /* MB_ENABLE_FC01 */

#if MB_ENABLE_FC02
        case 0x02:  /* Read Discrete Inputs */
        {
            uint16_t di_addr  = (uint16_t)mb->rx_buf[2] << 8 | mb->rx_buf[3];
            uint16_t di_num   = (uint16_t)mb->rx_buf[4] << 8 | mb->rx_buf[5];
            uint8_t  byte_cnt;
            uint8_t  di_bit;
            uint16_t pos;

            if (mb->registry == NULL || (uint32_t)di_addr + di_num > mb->registry->discrete_count) {
                mb_send_exception(mb, func, MB_EX_ILLEGAL_DATA_ADDR);
                goto reset;
            }

            byte_cnt = (uint8_t)((di_num + 7) / 8);
            mb->tx_buf[0] = slave_addr;
            mb->tx_buf[1] = func;
            mb->tx_buf[2] = byte_cnt;

            for (uint16_t i = 0; i < di_num; i++) {
                if (i % 8 == 0) mb->tx_buf[3 + i/8] = 0;
                mb_error_t err = mbr_discrete_read(mb->registry->discrete, di_addr + i, &di_bit);
                if (err) { mb_send_exception(mb, func, err); goto reset; }
                if (di_bit) mb->tx_buf[3 + i/8] |= (1 << (i % 8));
            }

#if MB_ENABLE_BROADCAST
            if (slave_addr == 0) goto reset;
#endif
            pos = 3 + byte_cnt;
            mb_send_pdu(mb, pos, pos - 1);
            break;
        }

#endif /* MB_ENABLE_FC02 */

#if MB_ENABLE_FC04
        case 0x04:  /* Read Input Registers */
        {
            uint16_t reg_addr = (uint16_t)mb->rx_buf[2] << 8 | mb->rx_buf[3];
            uint16_t reg_num  = (uint16_t)mb->rx_buf[4] << 8 | mb->rx_buf[5];
            uint16_t pos;

            if (mb->registry == NULL || (uint32_t)reg_addr + reg_num > mb->registry->input_count) {
                mb_send_exception(mb, func, MB_EX_ILLEGAL_DATA_ADDR);
                goto reset;
            }

#if MB_ENABLE_BROADCAST
            if (slave_addr == 0) goto reset;
#endif
            mb->tx_buf[0] = slave_addr;
            mb->tx_buf[1] = func;
            mb->tx_buf[2] = (uint8_t)(reg_num * 2);

            pos = 3;
            for (uint16_t i = 0; i < reg_num; i++) {
                uint16_t val;
                mb_error_t err = mbr_input_read(mb->registry->input_ctx, reg_addr + i, &val);
                if (err) { mb_send_exception(mb, func, err); goto reset; }
                mb->tx_buf[pos++] = (uint8_t)(val >> 8);
                mb->tx_buf[pos++] = (uint8_t)(val & 0xFF);
            }

            mb_send_pdu(mb, pos, pos - 1);
            break;
        }

#endif /* MB_ENABLE_FC04 */

#if MB_ENABLE_FC05
        case 0x05:  /* Write Single Coil */
        {
            uint16_t coil_addr = (uint16_t)mb->rx_buf[2] << 8 | mb->rx_buf[3];
            uint16_t coil_val  = (uint16_t)mb->rx_buf[4] << 8 | mb->rx_buf[5];

            if (mb->registry == NULL || coil_addr >= mb->registry->coils_count) {
                mb_send_exception(mb, func, MB_EX_ILLEGAL_DATA_ADDR);
                goto reset;
            }

            mb_error_t err = mbr_coil_write(mb->registry->coils, coil_addr, (coil_val != 0) ? 1 : 0);
            if (err) { mb_send_exception(mb, func, err); goto reset; }

            for (uint8_t i = 0; i < 6; i++)
                mb->tx_buf[i] = mb->rx_buf[i];

#if MB_ENABLE_BROADCAST
            if (slave_addr != 0)
#endif
            mb_send_pdu(mb, 6, 5);
            break;
        }
#endif

#if MB_ENABLE_FC15
        case 0x0F:  /* Write Multiple Coils */
        {
            uint16_t coil_addr = (uint16_t)mb->rx_buf[2] << 8 | mb->rx_buf[3];
            uint16_t coil_num  = (uint16_t)mb->rx_buf[4] << 8 | mb->rx_buf[5];

            if (mb->registry == NULL || (uint32_t)coil_addr + coil_num > mb->registry->coils_count) {
                mb_send_exception(mb, func, MB_EX_ILLEGAL_DATA_ADDR);
                goto reset;
            }

            for (uint16_t i = 0; i < coil_num; i++) {
                uint8_t byte_idx = 7 + i / 8;
                uint8_t bit_val  = (mb->rx_buf[byte_idx] >> (i % 8)) & 1;
                mb_error_t err = mbr_coil_write(mb->registry->coils, coil_addr + i, bit_val);
                if (err) { mb_send_exception(mb, func, err); goto reset; }
            }

#if MB_ENABLE_BROADCAST
            if (slave_addr == 0) goto reset;
#endif
            mb->tx_buf[0] = slave_addr;
            mb->tx_buf[1] = func;
            mb->tx_buf[2] = mb->rx_buf[2];
            mb->tx_buf[3] = mb->rx_buf[3];
            mb->tx_buf[4] = mb->rx_buf[4];
            mb->tx_buf[5] = mb->rx_buf[5];

#if MB_ENABLE_BROADCAST
            if (slave_addr != 0)
#endif
            mb_send_pdu(mb, 6, 5);
            break;
        }
#endif
        default:
            mb_send_exception(mb, func, MB_EX_ILLEGAL_FUNC);
            break;
        }
    }

reset:
    mb->rx_len     = 0;
    mb->frame_done = 0;
    mb->cnt        = 0;
    mb->cnt_enable = 0;
}

