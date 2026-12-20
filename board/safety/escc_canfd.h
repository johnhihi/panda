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
// build_project()); board/main.c runs it in NOOUTPUT with the relay split open.
//
// The relay is the fail-safe: when not driven (unpowered, crashed, fault_safe_state()'s
// SILENT, or no harness detected) the radar is wired straight to E-CAN as stock.
//
// Architecture mirrors sunnypilot/panda's classic-CAN ESCC (escc-smdps branch):
//   - everything from the radar is forwarded unmodified, including ADRV_0x160 (AEB) and
//     the radar track messages
//   - the radar's own SCC_CONTROL is blocked only while openpilot's own SCC_CONTROL has
//     been seen on the car side within ESCC_CANFD_LIVENESS_TIMEOUT_US; otherwise this is
//     pure passthrough. The timeout is re-checked on every received frame on any bus.
//   - openpilot's SCC_CONTROL is never relayed to the radar side, where it would collide
//     with the radar's own copy under the same arbitration ID
//   - a 0x2AB beacon (no payload) is injected on the car side via
//     can_send(..., skip_tx_hook=true) for the main panda's fingerprint auto-detection
//
//   - nothing is transmitted unless the relay is actually driven: with the buses wired
//     together, relaying would put a duplicate of every frame on the same bus
//
// Updates go over CAN, since the device has no USB access once installed: requests on
// ESCC_FLASH_REQ_ADDR (board/escc_canfd_flash_defs.h) from the car side are answered here
// and never forwarded; "enter flasher" reboots into the bootstub's CAN flasher
// (board/flasher.h), refused while openpilot's SCC_CONTROL is being relayed.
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

// how long we keep blocking the radar's own SCC_CONTROL after the last time we saw
// openpilot's own SCC_CONTROL on the car bus. Mirrors escc-smdps's 150000 (microseconds).
#define ESCC_CANFD_LIVENESS_TIMEOUT_US 150000U

// openpilot only fingerprints for ~1 s right after ignition, so the beacon must be
// frequent enough to land in that window. Sent on ADRV_0x160 arrival (50 Hz), at most this often.
#define ESCC_CANFD_BEACON_INTERVAL_US 20000U

// set from the CAN ISR, acted on by tick_handler() in board/main.c once the reply is out
static volatile bool escc_canfd_enter_flasher = false;

static void escc_canfd_flash_respond(const uint8_t *dat, uint8_t len) {
  CANPacket_t pkt = {0};
  pkt.addr = ESCC_FLASH_RESP_ADDR;
  pkt.data_len_code = 8U;  // ISO-TP single frame, padded to 8 bytes
  pkt.data[0] = len;
  for (uint8_t i = 0U; i < len; i++) {
    pkt.data[1U + i] = dat[i];
  }
  can_set_checksum(&pkt);
  can_send(&pkt, ESCC_CANFD_CAR_BUS, true);
}

// single frame control request: [len 6, control, request, param1 LE16, param2 LE16]
static void escc_canfd_flash_request(const CANPacket_t *to_push, bool op_controlling) {
  if ((to_push->data_len_code == 8U) && (to_push->data[0] == 6U) && (to_push->data[1] == ESCC_FLASH_REQ_CONTROL)) {
    uint8_t request = to_push->data[2];
    uint16_t param1 = (uint16_t)to_push->data[3] | ((uint16_t)to_push->data[4] << 8);

    if (request == 0xd6U) {
      // the 6 characters after the first '-' of GITVERSION ("<builder>-<git hash>-<build type>")
      static const char version[] = GITVERSION;
      uint8_t resp[7] = {ESCC_FLASH_REQ_CONTROL, 0U, 0U, 0U, 0U, 0U, 0U};
      uint32_t start = 0U;
      while ((version[start] != '\0') && (version[start] != '-')) {
        start++;
      }
      if (version[start] == '-') {
        start++;
      }
      for (uint32_t i = 0U; (i < 6U) && (version[start + i] != '\0'); i++) {
        resp[1U + i] = (uint8_t)version[start + i];
      }
      escc_canfd_flash_respond(resp, 7U);
    } else if ((request == 0xd1U) && (param1 == 1U)) {
      if (op_controlling) {
        const uint8_t refused[2] = {ESCC_FLASH_RESP_REFUSED, request};
        escc_canfd_flash_respond(refused, 2U);
      } else {
        const uint8_t ok[1] = {ESCC_FLASH_REQ_CONTROL};
        escc_canfd_flash_respond(ok, 1U);
        escc_canfd_enter_flasher = true;
      }
    } else {
      const uint8_t refused[2] = {ESCC_FLASH_RESP_REFUSED, request};
      escc_canfd_flash_respond(refused, 2U);
    }
  }
}

static void escc_canfd_relay(const CANPacket_t *to_push, uint8_t dest_bus) {
  CANPacket_t to_send = *to_push;
  to_send.returned = 0U;
  to_send.rejected = 0U;
  can_set_checksum(&to_send);
  can_send(&to_send, dest_bus, true);  // skip_tx_hook: unconditional, not gated by controls_allowed
}

// no payload is read by interface.py's fingerprint check, so the data bytes are zeroed
static void escc_canfd_send_beacon(void) {
  static uint32_t last_beacon_sent = 0U;

  uint32_t ts = microsecond_timer_get();
  if (get_ts_elapsed(ts, last_beacon_sent) >= ESCC_CANFD_BEACON_INTERVAL_US) {
    last_beacon_sent = ts;

    CANPacket_t pkt = {0};
    pkt.addr = ESCC_CANFD_BEACON_ADDR;
    pkt.data_len_code = 8U;
    can_set_checksum(&pkt);
    can_send(&pkt, ESCC_CANFD_CAR_BUS, true);
  }
}

static void escc_canfd_process(const CANPacket_t *to_push, uint8_t bus_number) {
  static bool block = false;

  if ((bus_number == ESCC_CANFD_CAR_BUS) && (to_push->addr == ESCC_FLASH_REQ_ADDR)) {
    // answered even in passthrough, so a device with an undetected harness can still be updated
    escc_canfd_flash_request(to_push, block);
  } else if (harness.relay_driven) {
    static uint32_t last_seen_sunnypilot = 0U;
    uint32_t ts = microsecond_timer_get();
    if (block && (get_ts_elapsed(ts, last_seen_sunnypilot) > ESCC_CANFD_LIVENESS_TIMEOUT_US)) {
      // re-checked on every frame regardless of bus, so a silent car bus still fails open
      ENTER_CRITICAL();
      block = false;
      EXIT_CRITICAL();
    }

    if (bus_number == ESCC_CANFD_CAR_BUS) {
      if (to_push->addr == ESCC_CANFD_SCC_CONTROL_ADDR) {
        ENTER_CRITICAL();
        block = true;
        last_seen_sunnypilot = ts;
        EXIT_CRITICAL();
        // deliberately not relayed to the radar side -- see file header comment
      } else {
        escc_canfd_relay(to_push, ESCC_CANFD_RADAR_BUS);
      }
    } else if (bus_number == ESCC_CANFD_RADAR_BUS) {
      ENTER_CRITICAL();
      bool blocked = block && (to_push->addr == ESCC_CANFD_SCC_CONTROL_ADDR);
      EXIT_CRITICAL();
      if (!blocked) {
        escc_canfd_relay(to_push, ESCC_CANFD_CAR_BUS);
      }
      if (to_push->addr == ESCC_CANFD_ADRV_0x160_ADDR) {
        escc_canfd_send_beacon();
      }
    } else {
      // any other bus on this device is unused/unexpected -- do nothing
    }
  } else {
    // relay in passthrough: the buses are already joined in hardware, stay quiet
  }
}
