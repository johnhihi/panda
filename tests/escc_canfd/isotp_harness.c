// Host build of board/escc_canfd_isotp.h with a simulated bootstub flasher,
// driven by tests/escc_canfd/test_can_flash.py.
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "board/comms_definitions.h"
#include "board/escc_canfd_isotp.h"

#define SECTOR_SIZE 0x20000U
#define APP_SECTORS 6U
#define TX_QUEUE_LEN 1024U

uint8_t flash[SECTOR_SIZE * APP_SECTORS];
uint32_t prog_off = 0U;
uint32_t erased_mask = 0U;
uint32_t reset_cnt = 0U;
static bool unlocked = false;
static const char version[] = "DEV-0123abcd-DEBUG";

static uint8_t tx_frames[TX_QUEUE_LEN][8];
static uint32_t tx_head = 0U;
static uint32_t tx_tail = 0U;
static escc_isotp_t st;

void escc_isotp_send_frame(const uint8_t dat[8]) {
  if ((tx_head - tx_tail) < TX_QUEUE_LEN) {
    memcpy(tx_frames[tx_head % TX_QUEUE_LEN], dat, 8);
    tx_head++;
  }
}

// mirrors the requests board/flasher.h handles during flashing
int comms_control_handler(ControlPacket_t *req, uint8_t *resp) {
  int resp_len = 0xc;
  memset(resp, 0, 4);
  memcpy(resp + 4, "\xde\xad\xd0\x0d", 4);
  resp[0] = 0xff;
  resp[2] = req->request;
  resp[3] = ~req->request;

  switch (req->request) {
    case 0xb0:
      resp[1] = 0xff;
      break;
    case 0xb1:
      unlocked = true;
      prog_off = 0U;
      resp[1] = 0xff;
      break;
    case 0xb2:
      if (unlocked && (req->param1 >= 1U) && (req->param1 <= APP_SECTORS)) {
        memset(&flash[(req->param1 - 1U) * SECTOR_SIZE], 0xff, SECTOR_SIZE);
        erased_mask |= 1UL << req->param1;
        resp[1] = 0xff;
      }
      break;
    case 0xd6:
      memcpy(resp, version, sizeof(version));
      resp_len = sizeof(version) - 1U;
      break;
    case 0xd8:
      // the real one resets here and never answers
      reset_cnt++;
      resp_len = 0;
      break;
    default:
      break;
  }
  return resp_len;
}

void comms_endpoint2_write(const uint8_t *data, uint32_t len) {
  uint32_t n = (len / 4U) * 4U;
  if (unlocked && ((prog_off + n) <= sizeof(flash))) {
    memcpy(&flash[prog_off], data, n);
    prog_off += n;
  }
}

void harness_reset(void) {
  memset(&st, 0, sizeof(st));
  memset(flash, 0, sizeof(flash));
  prog_off = 0U;
  erased_mask = 0U;
  reset_cnt = 0U;
  unlocked = false;
  tx_head = 0U;
  tx_tail = 0U;
}

void harness_rx(const uint8_t *dat) {
  escc_isotp_rx(&st, dat);
}

bool harness_tx_pop(uint8_t *out) {
  bool ret = false;
  if (tx_tail != tx_head) {
    memcpy(out, tx_frames[tx_tail % TX_QUEUE_LEN], 8);
    tx_tail++;
    ret = true;
  }
  return ret;
}
