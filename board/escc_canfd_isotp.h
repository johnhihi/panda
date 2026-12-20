#ifndef BOARD_ESCC_CANFD_ISOTP_H
#define BOARD_ESCC_CANFD_ISOTP_H

// ISO-TP transport and request dispatch for the bootstub's CAN flasher (protocol in
// board/escc_canfd_flash_defs.h). No hardware access; the user provides escc_isotp_send_frame().

#include "board/escc_canfd_flash_defs.h"

#define ESCC_FLASH_BULK_HEADER   4U
#define ESCC_ISOTP_RX_MAX        (0x200U + ESCC_FLASH_BULK_HEADER)
#define ESCC_ISOTP_TX_MAX        0x48U   // control responses are at most 0x40 bytes

void escc_isotp_send_frame(const uint8_t dat[8]);

typedef struct {
  uint8_t rx_buf[ESCC_ISOTP_RX_MAX] __attribute__((aligned(4)));
  uint32_t rx_len;
  uint32_t rx_pos;
  uint8_t rx_idx;
  bool rx_active;
  uint8_t tx_buf[ESCC_ISOTP_TX_MAX];
  uint32_t tx_len;
  bool tx_wait_fc;
} escc_isotp_t;

static uint32_t escc_flash_handle_request(const uint8_t *req, uint32_t len, uint8_t *resp) {
  uint32_t resp_len;
  if ((len == 6U) && (req[0] == ESCC_FLASH_REQ_CONTROL)) {
    ControlPacket_t ctrl = {0};
    ctrl.request = req[1];
    ctrl.param1 = (uint16_t)req[2] | ((uint16_t)req[3] << 8);
    ctrl.param2 = (uint16_t)req[4] | ((uint16_t)req[5] << 8);
    ctrl.length = 0x40U;
    resp[0] = ESCC_FLASH_REQ_CONTROL;
    resp_len = 1U + (uint32_t)comms_control_handler(&ctrl, &resp[1]);
  } else if ((len > ESCC_FLASH_BULK_HEADER) && (req[0] == ESCC_FLASH_REQ_BULK)) {
    comms_endpoint2_write(&req[ESCC_FLASH_BULK_HEADER], len - ESCC_FLASH_BULK_HEADER);
    resp[0] = ESCC_FLASH_REQ_BULK;
    resp_len = 1U;
  } else {
    resp[0] = ESCC_FLASH_RESP_REFUSED;
    resp[1] = req[0];
    resp_len = 2U;
  }
  return resp_len;
}

static void escc_isotp_send_consecutive(const escc_isotp_t *st) {
  uint8_t idx = 1U;
  for (uint32_t pos = 6U; pos < st->tx_len; pos += 7U) {
    uint8_t frame[8] = {0};
    frame[0] = 0x20U | (idx & 0xFU);
    for (uint32_t i = 0U; (i < 7U) && ((pos + i) < st->tx_len); i++) {
      frame[1U + i] = st->tx_buf[pos + i];
    }
    escc_isotp_send_frame(frame);
    idx++;
  }
}

static void escc_isotp_respond(escc_isotp_t *st, uint32_t len) {
  uint8_t frame[8] = {0};
  st->tx_len = len;
  st->tx_wait_fc = false;
  if (len <= 7U) {
    frame[0] = (uint8_t)len;
    for (uint32_t i = 0U; i < len; i++) {
      frame[1U + i] = st->tx_buf[i];
    }
    escc_isotp_send_frame(frame);
  } else {
    frame[0] = 0x10U | (uint8_t)(len >> 8);
    frame[1] = (uint8_t)(len & 0xFFU);
    for (uint32_t i = 0U; i < 6U; i++) {
      frame[2U + i] = st->tx_buf[i];
    }
    st->tx_wait_fc = true;
    escc_isotp_send_frame(frame);
  }
}

static void escc_isotp_complete(escc_isotp_t *st, uint32_t len) {
  uint32_t resp_len = escc_flash_handle_request(st->rx_buf, len, st->tx_buf);
  escc_isotp_respond(st, resp_len);
}

// handle one 8-byte frame received on ESCC_FLASH_REQ_ADDR
static void escc_isotp_rx(escc_isotp_t *st, const uint8_t dat[8]) {
  uint8_t type = dat[0] >> 4;
  if (type == 0U) {
    // single frame
    uint32_t len = dat[0] & 0xFU;
    st->rx_active = false;
    if ((len >= 1U) && (len <= 7U)) {
      for (uint32_t i = 0U; i < len; i++) {
        st->rx_buf[i] = dat[1U + i];
      }
      escc_isotp_complete(st, len);
    }
  } else if (type == 1U) {
    // first frame
    uint32_t len = (((uint32_t)dat[0] & 0xFU) << 8) | dat[1];
    uint8_t fc[8] = {0};
    if ((len > 7U) && (len <= ESCC_ISOTP_RX_MAX)) {
      for (uint32_t i = 0U; i < 6U; i++) {
        st->rx_buf[i] = dat[2U + i];
      }
      st->rx_len = len;
      st->rx_pos = 6U;
      st->rx_idx = 1U;
      st->rx_active = true;
      fc[0] = 0x30U;  // continue to send, no block size, no separation time
    } else {
      st->rx_active = false;
      fc[0] = 0x32U;  // overflow
    }
    escc_isotp_send_frame(fc);
  } else if (type == 2U) {
    // consecutive frame, a lost or reordered one aborts the transfer
    if (st->rx_active && ((dat[0] & 0xFU) == (st->rx_idx & 0xFU))) {
      for (uint32_t i = 0U; (i < 7U) && (st->rx_pos < st->rx_len); i++) {
        st->rx_buf[st->rx_pos] = dat[1U + i];
        st->rx_pos++;
      }
      st->rx_idx++;
      if (st->rx_pos >= st->rx_len) {
        st->rx_active = false;
        escc_isotp_complete(st, st->rx_len);
      }
    } else {
      st->rx_active = false;
    }
  } else if (type == 3U) {
    // flow control for a multi-frame response
    if (st->tx_wait_fc && (dat[0] == 0x30U)) {
      st->tx_wait_fc = false;
      escc_isotp_send_consecutive(st);
    }
  } else {
    // reserved frame types are ignored
  }
}

#endif  // BOARD_ESCC_CANFD_ISOTP_H
