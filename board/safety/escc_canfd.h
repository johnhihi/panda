#pragma once

// ESCC for CAN-FD radar-SCC (LFA steering) Hyundai/Kia platforms -- standalone interceptor firmware.
//
// On these cars the front radar (UDS 0x7d0) sends both SCC_CONTROL and ADRV_0x160 (AEB)
// on E-CAN, so disabling it for openpilot longitudinal also loses stock AEB. This is a
// DEDICATED firmware build for a second, physically separate CAN-FD panda with a harness
// relay (e.g. red panda + harness box), whose 26-pin harness connector is wired into the
// radar's connector: radar E-CAN car side on CAN0 (bus 0), radar side on CAN2 (bus 2).
// It is NEVER connected to a host: runs standalone from power-on, and does not use
// opendbc's per-car safety modes. It is called from can_rx() in board/drivers/fdcan.h in
// place of the normal forwarding (PANDA_ESCC_CANFD_INTERCEPTOR, its own SConscript
// build_project()); board/main.c runs it in NOOUTPUT with the relay split open and calls
// escc_canfd_tick() at 8Hz.
//
// The relay is the fail-safe: when not driven (unpowered, crashed, fault_safe_state()'s
// SILENT, or no harness detected) the radar is wired straight to E-CAN as stock.
//
// Forwarding logic -- deliberately minimal, mirrors sunnypilot/panda's classic-CAN ESCC
// (escc-smdps branch):
//   - everything from the radar is forwarded unmodified, including ADRV_0x160 (AEB) and
//     the radar track messages, except the radar's own SCC_CONTROL while openpilot's
//     SCC_CONTROL has been seen on the car side within ESCC_CANFD_LIVENESS_TIMEOUT_US
//   - everything from the car side is forwarded to the radar unmodified and unconditionally,
//     except openpilot's SCC_CONTROL, which would collide there with the radar's own copy
//     under the same arbitration ID
//   - the block timeout is re-checked on every received frame and at every tick, and
//     latched off on expiry, so the 32-bit microsecond timer wrapping (~71.6 min) can never
//     reopen it
//   - nothing is transmitted unless the relay is actually driven: with the buses wired
//     together, relaying would put a duplicate of every frame on the same bus
//
// Frames the interceptor adds on the car side, via can_send(..., skip_tx_hook=true):
//   - 0x2AB beacon (no payload) for the main panda's fingerprint auto-detection
//   - 0x2AD diagnostic frame at 8 Hz (escc_canfd_send_diag()), readable in openpilot's rlog,
//     since once installed there is no USB access. Observation only: nothing in the
//     forwarding depends on what it reports.
//
// NOT YET VALIDATED ON REAL HARDWARE. Green LED on = relay split open and forwarding.
// Bus numbers are logical (board/main.c applies the harness orientation), so bus 0 is
// always the harness "TO CAR" side -- the harness must put the radar's E-CAN pair on
// CAN0/CAN2, not on a pass-through (PT) pair.

#define ESCC_CANFD_CAR_BUS          0U     // harness car side: rest of E-CAN / main openpilot panda
#define ESCC_CANFD_RADAR_BUS        2U     // harness camera side: the front radar

#define ESCC_CANFD_SCC_CONTROL_ADDR 0x1A0U // SCC_CONTROL -- the message we selectively block
#define ESCC_CANFD_ADRV_0x160_ADDR  0x160U // ADRV_0x160 -- radar's AEB message, forwarded unmodified; paces the beacon
#define ESCC_CANFD_BEACON_ADDR      0x2ABU // presence beacon for interface.py; same ID classic ESCC uses, unused on CAN-FD
#define ESCC_CANFD_DIAG_ADDR        0x2ADU // diagnostic counters; never seen on any bus in 12.7M frames of Sorento MQ4 rlogs

// how long we keep blocking the radar's own SCC_CONTROL after the last time we saw
// openpilot's own SCC_CONTROL on the car bus. Mirrors escc-smdps's 150000 (microseconds).
#define ESCC_CANFD_LIVENESS_TIMEOUT_US 150000U

// openpilot only fingerprints for ~1 s right after ignition, so the beacon must be
// frequent enough to land in that window. Sent on ADRV_0x160 arrival (50 Hz), at most this often.
#define ESCC_CANFD_BEACON_INTERVAL_US 20000U

// diag only: the radar sends SCC_CONTROL and ADRV_0x160 at 50 Hz whenever it is awake
#define ESCC_CANFD_RADAR_ALIVE_TIMEOUT_US 200000U

// diag frame flags (byte 7 of every page)
#define ESCC_CANFD_FLAG_RELAY_DRIVEN    1U
#define ESCC_CANFD_FLAG_RADAR_ALIVE     2U
#define ESCC_CANFD_FLAG_RADAR_EVER_SEEN 4U
#define ESCC_CANFD_FLAG_SCC_BLOCK       8U
#define ESCC_CANFD_FLAG_HARNESS_FLIPPED 16U

typedef struct {
  uint32_t car_to_radar;       // car frames forwarded to the radar side
  uint32_t radar_to_car;       // radar frames forwarded to the car side
  uint32_t radar_scc_blocked;  // radar SCC_CONTROL frames dropped
  uint32_t op_scc_seen;        // openpilot SCC_CONTROL frames seen on the car side
} escc_canfd_counters_t;

static escc_canfd_counters_t escc_canfd_counters;

// shared between the FDCAN RX interrupts and the tick; only touched inside critical sections
static bool escc_canfd_block = false;
static uint32_t escc_canfd_op_scc_last = 0U;
static bool escc_canfd_radar_alive = false;      // diag only
static bool escc_canfd_radar_ever_seen = false;  // diag only
static uint32_t escc_canfd_radar_last = 0U;      // diag only
// file scope rather than function statics so the host unit tests can reset them
// cppcheck-suppress misra-c2012-8.9
static uint32_t escc_canfd_beacon_last = 0U;
// only touched from the tick
// cppcheck-suppress misra-c2012-8.9
static uint8_t escc_canfd_diag_page = 0U;
// cppcheck-suppress misra-c2012-8.9
static uint8_t escc_canfd_diag_counter = 0U;

// hardware reads for the diag frame, replaced by stubs in the host unit tests (tests/escc_canfd)
#ifndef ESCC_CANFD_HOST_TEST
static uint32_t escc_canfd_radar_tx_slots(void) {
  return can_slots_empty(can_queues[ESCC_CANFD_RADAR_BUS]);
}

static uint8_t escc_canfd_tec(uint8_t bus) {
  const FDCAN_GlobalTypeDef *FDCANx = CANIF_FROM_CAN_NUM(CAN_NUM_FROM_BUS_NUM(bus));
  return (uint8_t)((FDCANx->ECR & FDCAN_ECR_TEC) >> FDCAN_ECR_TEC_Pos);
}

static uint32_t escc_canfd_radar_core_resets(void) {
  return can_health[CAN_NUM_FROM_BUS_NUM(ESCC_CANFD_RADAR_BUS)].can_core_reset_cnt;
}
#endif

static void escc_canfd_relay(const CANPacket_t *to_push, uint8_t dest_bus) {
  CANPacket_t to_send = *to_push;
  to_send.returned = 0U;
  to_send.rejected = 0U;
  can_set_checksum(&to_send);
  can_send(&to_send, dest_bus, true);  // skip_tx_hook: unconditional, not gated by controls_allowed
}

static void escc_canfd_send_car(uint32_t addr, const uint8_t dat[8]) {
  CANPacket_t pkt = {0};
  pkt.addr = addr;
  pkt.bus = ESCC_CANFD_CAR_BUS;
  pkt.data_len_code = 8U;
  for (uint8_t i = 0U; i < 8U; i++) {
    pkt.data[i] = dat[i];
  }
  can_set_checksum(&pkt);
  can_send(&pkt, ESCC_CANFD_CAR_BUS, true);
}

// latch the SCC block (and the diag-only radar alive flag) off once expired.
// Called with interrupts disabled.
static void escc_canfd_expire(uint32_t ts) {
  if (escc_canfd_block && (get_ts_elapsed(ts, escc_canfd_op_scc_last) > ESCC_CANFD_LIVENESS_TIMEOUT_US)) {
    escc_canfd_block = false;
  }
  if (escc_canfd_radar_alive && (get_ts_elapsed(ts, escc_canfd_radar_last) > ESCC_CANFD_RADAR_ALIVE_TIMEOUT_US)) {
    escc_canfd_radar_alive = false;
  }
}

static void escc_canfd_process(const CANPacket_t *to_push, uint8_t bus_number) {
  // with the relay in passthrough the buses are already joined in hardware: stay quiet
  if (harness.relay_driven) {
    uint32_t ts = microsecond_timer_get();
    uint32_t addr = to_push->addr;
    bool forward = false;
    uint8_t dest_bus = ESCC_CANFD_CAR_BUS;
    bool beacon = false;

    ENTER_CRITICAL();
    escc_canfd_expire(ts);
    if (bus_number == ESCC_CANFD_CAR_BUS) {
      if (addr == ESCC_CANFD_SCC_CONTROL_ADDR) {
        escc_canfd_block = true;
        escc_canfd_op_scc_last = ts;
        escc_canfd_counters.op_scc_seen += 1U;
        // deliberately not relayed to the radar side -- see file header comment
      } else {
        escc_canfd_counters.car_to_radar += 1U;
        forward = true;
        dest_bus = ESCC_CANFD_RADAR_BUS;
      }
    } else if (bus_number == ESCC_CANFD_RADAR_BUS) {
      escc_canfd_radar_alive = true;
      escc_canfd_radar_ever_seen = true;
      escc_canfd_radar_last = ts;
      if (escc_canfd_block && (addr == ESCC_CANFD_SCC_CONTROL_ADDR)) {
        escc_canfd_counters.radar_scc_blocked += 1U;
      } else {
        escc_canfd_counters.radar_to_car += 1U;
        forward = true;
      }
      if ((addr == ESCC_CANFD_ADRV_0x160_ADDR) &&
          (get_ts_elapsed(ts, escc_canfd_beacon_last) >= ESCC_CANFD_BEACON_INTERVAL_US)) {
        escc_canfd_beacon_last = ts;
        beacon = true;
      }
    } else {
      // any other bus on this device is unused/unexpected -- do nothing
    }
    EXIT_CRITICAL();

    if (forward) {
      escc_canfd_relay(to_push, dest_bus);
    }
    if (beacon) {
      // no payload is read by interface.py's fingerprint check, so the data bytes are zeroed
      const uint8_t dat[8] = {0};
      escc_canfd_send_car(ESCC_CANFD_BEACON_ADDR, dat);
    }
  }
}

static void escc_canfd_put_u16(uint8_t *dat, uint8_t offset, uint32_t value) {
  dat[offset] = (uint8_t)(value & 0xFFU);
  dat[offset + 1U] = (uint8_t)((value >> 8U) & 0xFFU);
}

// one 8-byte page per tick (8 Hz), 2 pages: each page updates at 4 Hz.
// byte 0: page in bit 0, rolling counter in bits 4-7. Byte 7: ESCC_CANFD_FLAG_*.
// Counters are the low 16 bits and wrap: rates come from differences between pages.
//   page 0: car_to_radar, radar_to_car, radar_scc_blocked (u16 LE at bytes 1, 3, 5)
//   page 1: op_scc_seen (u16 LE, byte 1), radar CAN core resets (u16 LE, byte 3),
//           radar TX error count (byte 5), radar TX queue free slots (byte 6, max 255)
static void escc_canfd_send_diag(void) {
  uint8_t page = escc_canfd_diag_page;
  uint8_t dat[8] = {0};

  ENTER_CRITICAL();
  escc_canfd_counters_t c = escc_canfd_counters;
  uint8_t flags = 0U;
  flags |= harness.relay_driven ? ESCC_CANFD_FLAG_RELAY_DRIVEN : 0U;
  flags |= escc_canfd_radar_alive ? ESCC_CANFD_FLAG_RADAR_ALIVE : 0U;
  flags |= escc_canfd_radar_ever_seen ? ESCC_CANFD_FLAG_RADAR_EVER_SEEN : 0U;
  flags |= escc_canfd_block ? ESCC_CANFD_FLAG_SCC_BLOCK : 0U;
  flags |= (harness.status == HARNESS_STATUS_FLIPPED) ? ESCC_CANFD_FLAG_HARNESS_FLIPPED : 0U;
  EXIT_CRITICAL();

  dat[0] = (uint8_t)(page | (uint8_t)(escc_canfd_diag_counter << 4U));
  dat[7] = flags;
  if (page == 0U) {
    escc_canfd_put_u16(dat, 1U, c.car_to_radar);
    escc_canfd_put_u16(dat, 3U, c.radar_to_car);
    escc_canfd_put_u16(dat, 5U, c.radar_scc_blocked);
  } else {
    uint32_t slots = escc_canfd_radar_tx_slots();
    escc_canfd_put_u16(dat, 1U, c.op_scc_seen);
    escc_canfd_put_u16(dat, 3U, escc_canfd_radar_core_resets());
    dat[5] = escc_canfd_tec(ESCC_CANFD_RADAR_BUS);
    dat[6] = (slots > 255U) ? 255U : (uint8_t)slots;
  }
  escc_canfd_send_car(ESCC_CANFD_DIAG_ADDR, dat);

  escc_canfd_diag_page = (page + 1U) & 0x1U;
  escc_canfd_diag_counter = (escc_canfd_diag_counter + 1U) & 0xFU;
}

// called at 8 Hz from tick_handler()
static void escc_canfd_tick(void) {
  if (harness.relay_driven) {
    uint32_t ts = microsecond_timer_get();

    // re-check the timeout here too: with every bus quiet no frame arrives to do it
    ENTER_CRITICAL();
    escc_canfd_expire(ts);
    EXIT_CRITICAL();

    escc_canfd_send_diag();
  }
}
