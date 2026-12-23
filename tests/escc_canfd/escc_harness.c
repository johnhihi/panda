// Host build of board/safety/escc_canfd.h with stubbed CAN driver, timer and harness,
// driven by tests/escc_canfd/test_escc_canfd.py.
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "opendbc/safety/can.h"

#define ESCC_CANFD_HOST_TEST

static int critical_depth = 0;
#define ENTER_CRITICAL() (critical_depth++)
#define EXIT_CRITICAL() (critical_depth--)

#define HARNESS_STATUS_NC 0U
#define HARNESS_STATUS_NORMAL 1U
#define HARNESS_STATUS_FLIPPED 2U

struct harness_t {
  uint8_t status;
  bool relay_driven;
} harness;

uint32_t now_us = 0U;
uint32_t microsecond_timer_get(void) { return now_us; }
uint32_t get_ts_elapsed(uint32_t ts, uint32_t ts_last) { return ts - ts_last; }
void can_set_checksum(CANPacket_t *packet) { packet->checksum = 0U; }

#define SENT_MAX 8192U
typedef struct {
  uint8_t bus;
  uint32_t addr;
  uint8_t data_len_code;
  uint8_t fd;
  uint8_t data[CANPACKET_DATA_SIZE_MAX];
} sent_t;
static sent_t sent[SENT_MAX];
uint32_t sent_cnt = 0U;
uint32_t sent_in_critical = 0U;
uint32_t sent_with_tx_hook = 0U;

void can_send(CANPacket_t *to_push, uint8_t bus_number, bool skip_tx_hook) {
  sent_in_critical += (critical_depth != 0) ? 1U : 0U;
  sent_with_tx_hook += skip_tx_hook ? 0U : 1U;
  if (sent_cnt < SENT_MAX) {
    sent[sent_cnt].bus = bus_number;
    sent[sent_cnt].addr = to_push->addr;
    sent[sent_cnt].data_len_code = to_push->data_len_code;
    sent[sent_cnt].fd = to_push->fd;
    memcpy(sent[sent_cnt].data, to_push->data, CANPACKET_DATA_SIZE_MAX);
  }
  sent_cnt++;
}

// hardware stubs
uint32_t radar_tx_slots = 415U;
uint8_t tec[3] = {0U, 0U, 0U};
uint32_t radar_core_resets = 0U;

static uint32_t escc_canfd_radar_tx_slots(void) { return radar_tx_slots; }
static uint8_t escc_canfd_tec(uint8_t bus) { return tec[bus]; }
static uint32_t escc_canfd_radar_core_resets(void) { return radar_core_resets; }

#include "board/safety/escc_canfd.h"

// ***** API for the python test *****

void h_reset(void) {
  memset(&escc_canfd_counters, 0, sizeof(escc_canfd_counters));
  escc_canfd_block = false;
  escc_canfd_op_scc_last = 0U;
  escc_canfd_radar_alive = false;
  escc_canfd_radar_ever_seen = false;
  escc_canfd_radar_last = 0U;
  escc_canfd_beacon_last = 0U;
  escc_canfd_diag_page = 0U;
  escc_canfd_diag_counter = 0U;
  harness.status = HARNESS_STATUS_NORMAL;
  harness.relay_driven = true;
  now_us = 0U;
  sent_cnt = 0U;
  sent_in_critical = 0U;
  sent_with_tx_hook = 0U;
  radar_tx_slots = 415U;
  memset(tec, 0, sizeof(tec));
  radar_core_resets = 0U;
  critical_depth = 0;
}

void h_rx(uint8_t bus, uint32_t addr, uint8_t data_len_code, uint8_t fill) {
  CANPacket_t pkt = {0};
  pkt.fd = (data_len_code > 8U) ? 1U : 0U;
  pkt.bus = bus;
  pkt.addr = addr;
  pkt.data_len_code = data_len_code;
  pkt.returned = 1U;  // must be cleared on relay
  memset(pkt.data, fill, dlc_to_len[data_len_code]);
  escc_canfd_process(&pkt, bus);
}

void h_tick(void) { escc_canfd_tick(); }

bool h_sent(uint32_t i, uint8_t *bus, uint32_t *addr, uint8_t *data_len_code, uint8_t *fd, uint8_t *data) {
  bool ret = false;
  if ((i < sent_cnt) && (i < SENT_MAX)) {
    *bus = sent[i].bus;
    *addr = sent[i].addr;
    *data_len_code = sent[i].data_len_code;
    *fd = sent[i].fd;
    memcpy(data, sent[i].data, CANPACKET_DATA_SIZE_MAX);
    ret = true;
  }
  return ret;
}

void h_counters(uint32_t out[4]) {
  out[0] = escc_canfd_counters.car_to_radar;
  out[1] = escc_canfd_counters.radar_to_car;
  out[2] = escc_canfd_counters.radar_scc_blocked;
  out[3] = escc_canfd_counters.op_scc_seen;
}

void h_set_harness(uint8_t status, bool relay_driven) {
  harness.status = status;
  harness.relay_driven = relay_driven;
}

bool h_block(void) { return escc_canfd_block; }
bool h_alive(void) { return escc_canfd_radar_alive; }
int h_critical_depth(void) { return critical_depth; }
