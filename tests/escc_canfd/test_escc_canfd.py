#!/usr/bin/env python3
"""
Unit tests for the standalone ESCC CAN-FD interceptor forwarding logic (board/safety/escc_canfd.h),
built for the host with a stubbed CAN driver, timer and harness (escc_harness.c).
"""
import ctypes
import os
import random
import subprocess
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
PANDA_DIR = os.path.abspath(os.path.join(HERE, "../.."))

CAR, RADAR = 0, 2
SCC_CONTROL = 0x1A0
ADRV_0x160 = 0x160
BEACON = 0x2AB
DIAG = 0x2AD
DLC_8, DLC_32 = 8, 13

MS = 1000
LIVENESS_TIMEOUT = 150 * MS
ALIVE_TIMEOUT = 200 * MS
BEACON_INTERVAL = 20 * MS
TICK = 125 * MS

HARNESS_NC, HARNESS_NORMAL, HARNESS_FLIPPED = 0, 1, 2
FLAG_RELAY_DRIVEN, FLAG_RADAR_ALIVE, FLAG_RADAR_EVER_SEEN, FLAG_SCC_BLOCK, FLAG_HARNESS_FLIPPED = 1, 2, 4, 8, 16
COUNTERS = ("car_to_radar", "radar_to_car", "radar_scc_blocked", "op_scc_seen")


def build_harness(out_dir):
  import opendbc
  so = os.path.join(out_dir, "libescc_canfd.so")
  subprocess.run(["gcc", "-shared", "-fPIC", "-std=gnu11", "-Wall", "-Wextra", "-Werror",
                  f"-I{PANDA_DIR}", f"-I{os.path.dirname(os.path.dirname(opendbc.__file__))}",
                  os.path.join(HERE, "escc_harness.c"), "-o", so], check=True)
  lib = ctypes.CDLL(so)
  lib.h_sent.restype = ctypes.c_bool
  lib.h_block.restype = ctypes.c_bool
  lib.h_alive.restype = ctypes.c_bool
  return lib


class TestEsccCanfd(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    cls.tmp = tempfile.TemporaryDirectory()
    cls.lib = build_harness(cls.tmp.name)

  @classmethod
  def tearDownClass(cls):
    cls.tmp.cleanup()

  def setUp(self):
    self.lib.h_reset()
    self.now = 1  # the microsecond timer is not 0 by the time the first frame arrives

  # ***** helpers *****

  def _var(self, ctype, name):
    return ctype.in_dll(self.lib, name)

  def _set_time(self, t):
    self.now = t
    self._var(ctypes.c_uint32, "now_us").value = t & 0xFFFFFFFF

  def advance(self, dt):
    self._set_time(self.now + dt)

  def rx(self, bus, addr, dlc=DLC_32, fill=0):
    self._var(ctypes.c_uint32, "now_us").value = self.now & 0xFFFFFFFF
    self.lib.h_rx(bus, addr, dlc, fill)

  def tick(self):
    self.lib.h_tick()

  def sent(self, clear=True):
    out = []
    bus, addr, dlc, fd = ctypes.c_uint8(), ctypes.c_uint32(), ctypes.c_uint8(), ctypes.c_uint8()
    data = (ctypes.c_uint8 * 64)()
    i = 0
    while self.lib.h_sent(i, ctypes.byref(bus), ctypes.byref(addr), ctypes.byref(dlc), ctypes.byref(fd), data):
      out.append((bus.value, addr.value, dlc.value, fd.value, bytes(data)))
      i += 1
    if clear:
      self._var(ctypes.c_uint32, "sent_cnt").value = 0
    return out

  def sent_addrs(self, bus=None, exclude=(BEACON, DIAG)):
    return [s[1] for s in self.sent() if (bus is None or s[0] == bus) and s[1] not in exclude]

  def counters(self):
    out = (ctypes.c_uint32 * 4)()
    self.lib.h_counters(out)
    return dict(zip(COUNTERS, out, strict=True))

  def radar_alive(self):
    self.rx(RADAR, ADRV_0x160)

  def tearDown(self):
    # invariants for every test
    self.assertEqual(self._var(ctypes.c_uint32, "sent_in_critical").value, 0, "can_send() called inside a critical section")
    self.assertEqual(self._var(ctypes.c_uint32, "sent_with_tx_hook").value, 0, "can_send() without skip_tx_hook")
    self.assertEqual(self.lib.h_critical_depth(), 0, "unbalanced ENTER/EXIT_CRITICAL")

  # ***** relay *****

  def test_silent_while_relay_not_driven(self):
    self.lib.h_set_harness(HARNESS_NC, False)
    for _ in range(20):
      self.rx(RADAR, ADRV_0x160)
      self.rx(RADAR, SCC_CONTROL)
      self.rx(CAR, 0x100)
      self.rx(CAR, SCC_CONTROL)
      self.tick()
      self.advance(10 * MS)
    self.assertEqual(self.sent(), [])
    self.assertTrue(all(v == 0 for v in self.counters().values()))

  def test_other_bus_ignored(self):
    self.radar_alive()
    self.sent()
    for addr in (0x100, SCC_CONTROL, ADRV_0x160, 0x7D0):
      self.rx(1, addr)
    self.assertEqual(self.sent(), [])

  # ***** radar -> car *****

  def test_radar_frames_forwarded_unmodified(self):
    for addr, dlc, fill in ((ADRV_0x160, DLC_32, 0x11), (0x180, DLC_32, 0x22), (SCC_CONTROL, DLC_32, 0x33), (0x7D8, DLC_8, 0x44)):
      self.rx(RADAR, addr, dlc, fill)
      frames = [s for s in self.sent() if s[1] not in (BEACON, DIAG)]
      self.assertEqual(len(frames), 1)
      bus, sent_addr, sent_dlc, fd, data = frames[0]
      self.assertEqual((bus, sent_addr, sent_dlc, fd), (CAR, addr, dlc, int(dlc > 8)))
      n = 32 if dlc == DLC_32 else 8
      self.assertEqual(data[:n], bytes([fill]) * n)

  def test_beacon_paced_by_adrv(self):
    beacons = 0
    for _ in range(100):  # 1 s of ADRV_0x160 at 100 Hz
      self.rx(RADAR, ADRV_0x160)
      frames = self.sent()
      beacons += sum(1 for s in frames if s[1] == BEACON)
      for s in frames:
        if s[1] == BEACON:
          self.assertEqual((s[0], s[2], s[4][:8]), (CAR, 8, bytes(8)))
      self.advance(10 * MS)
    self.assertIn(beacons, (49, 50))
    # no beacon from anything else
    for addr in (0x180, SCC_CONTROL):
      self.advance(BEACON_INTERVAL)
      self.rx(RADAR, addr)
      self.assertNotIn(BEACON, self.sent_addrs(exclude=()))

  # ***** SCC_CONTROL block *****

  def test_radar_scc_passes_without_openpilot(self):
    self.rx(RADAR, SCC_CONTROL)
    self.assertEqual(self.sent_addrs(CAR), [SCC_CONTROL])

  def test_openpilot_scc_blocks_radar_scc(self):
    self.radar_alive()
    self.rx(CAR, SCC_CONTROL)
    self.assertEqual(self.sent_addrs(RADAR), [], "openpilot SCC_CONTROL must never reach the radar side")
    self.advance(LIVENESS_TIMEOUT)
    self.rx(RADAR, SCC_CONTROL)
    self.assertEqual(self.sent_addrs(CAR), [], "still within the liveness timeout")
    self.assertTrue(self.lib.h_block())
    self.advance(1)
    self.rx(RADAR, SCC_CONTROL)
    self.assertEqual(self.sent_addrs(CAR), [SCC_CONTROL], "openpilot stopped: radar SCC_CONTROL passes again")
    c = self.counters()
    self.assertEqual((c["op_scc_seen"], c["radar_scc_blocked"]), (1, 1))

  def test_block_expires_at_tick_and_survives_timer_wrap(self):
    self.radar_alive()
    self.rx(CAR, SCC_CONTROL)
    self.sent()
    self.advance(LIVENESS_TIMEOUT + 1)
    self.tick()  # no frames on any bus: only the tick can expire it
    self.assertFalse(self.lib.h_block())
    # 2^32 us later the timer reads op_scc_last + 50 ms again; the latch must stay off
    self._set_time(self.now - LIVENESS_TIMEOUT - 1 + (1 << 32) + 50 * MS)
    self.rx(RADAR, SCC_CONTROL)
    self.assertEqual(self.sent_addrs(CAR), [SCC_CONTROL])

  def test_block_only_affects_scc(self):
    self.radar_alive()
    self.rx(CAR, SCC_CONTROL)
    self.sent()
    for addr in (ADRV_0x160, 0x180, 0x184, 0x7D8):
      self.rx(RADAR, addr)
    self.assertEqual(self.sent_addrs(CAR), [ADRV_0x160, 0x180, 0x184, 0x7D8])

  # ***** car -> radar: unconditional *****

  def test_car_to_radar_forwarded_unmodified(self):
    for addr, dlc, fill in ((0x100, DLC_8, 0x5A), (0x260, DLC_32, 0x11), (0x7D0, DLC_8, 0x22), (BEACON, DLC_8, 0x33)):
      self.rx(CAR, addr, dlc, fill)
      frames = self.sent()
      self.assertEqual(len(frames), 1)
      bus, sent_addr, sent_dlc, fd, data = frames[0]
      self.assertEqual((bus, sent_addr, sent_dlc, fd), (RADAR, addr, dlc, int(dlc > 8)))
      n = 32 if dlc == DLC_32 else 8
      self.assertEqual(data[:n], bytes([fill]) * n)

  def test_car_to_radar_not_gated(self):
    # radar never seen since power-on
    for i in range(300):
      self.rx(CAR, 0x300 + i)
      self.advance(10 * MS)
    self.assertEqual(self.sent_addrs(RADAR), [0x300 + i for i in range(300)])
    # radar seen, then silent long enough to have expired
    self.radar_alive()
    self.advance(ALIVE_TIMEOUT + 1)
    self.tick()
    self.sent()
    for addr in (0x100, 0x101, 0x7D0):
      self.rx(CAR, addr)
    self.assertEqual(self.sent_addrs(RADAR), [0x100, 0x101, 0x7D0])
    # radar TX queue state is not consulted
    self._var(ctypes.c_uint32, "radar_tx_slots").value = 0
    self.rx(CAR, 0x102)
    self.assertEqual(self.sent_addrs(RADAR), [0x102])
    self.assertEqual(self.counters()["car_to_radar"], 304)

  def test_car_to_radar_unaffected_by_block(self):
    self.radar_alive()
    self.rx(CAR, SCC_CONTROL)
    self.sent()
    for addr in (0x100, 0x7D0, ADRV_0x160):
      self.rx(CAR, addr)
    self.assertEqual(self.sent_addrs(RADAR), [0x100, 0x7D0, ADRV_0x160])
    self.assertTrue(self.lib.h_block())

  # ***** tick *****

  def test_tick_sends_only_diag(self):
    self.radar_alive()
    self.rx(CAR, SCC_CONTROL)
    self.sent()
    for _ in range(16):
      self.tick()
      self.assertEqual([s[1] for s in self.sent()], [DIAG])
      self.advance(TICK)

  # ***** diag frame *****

  def _diag_pages(self, n):
    pages = []
    for _ in range(n):
      self.tick()
      d = [s for s in self.sent() if s[1] == DIAG]
      self.assertEqual(len(d), 1)
      self.assertEqual((d[0][0], d[0][2], d[0][3]), (CAR, 8, 0))
      pages.append(d[0][4][:8])
      self.advance(TICK)
    return pages

  @staticmethod
  def _u16(d, i):
    return d[i] | (d[i + 1] << 8)

  def test_diag_pages(self):
    for _ in range(3):
      self.rx(RADAR, 0x180)
    for _ in range(2):
      self.rx(CAR, 0x100)
    self.rx(CAR, SCC_CONTROL)
    self.rx(RADAR, SCC_CONTROL)
    self._var(ctypes.c_uint8 * 3, "tec")[RADAR] = 7
    self._var(ctypes.c_uint8 * 3, "tec")[CAR] = 3
    self._var(ctypes.c_uint32, "radar_core_resets").value = 0x10005
    self.sent()

    pages = self._diag_pages(8)
    self.assertEqual([p[0] & 0x1 for p in pages], [0, 1] * 4)
    self.assertEqual([p[0] & 0x0E for p in pages], [0] * 8)
    self.assertEqual([p[0] >> 4 for p in pages], list(range(8)))
    self.assertEqual(pages[0][7], FLAG_RELAY_DRIVEN | FLAG_RADAR_ALIVE | FLAG_RADAR_EVER_SEEN | FLAG_SCC_BLOCK)
    c = self.counters()
    p0, p1 = pages[:2]
    self.assertEqual([self._u16(p0, i) for i in (1, 3, 5)], [c["car_to_radar"], c["radar_to_car"], c["radar_scc_blocked"]])
    self.assertEqual([self._u16(p0, i) for i in (1, 3, 5)], [2, 3, 1])
    self.assertEqual((self._u16(p1, 1), self._u16(p1, 3), p1[5], p1[6]), (1, 0x0005, 7, 255))
    # after a second without frames the block and the radar alive flag are gone
    self.assertEqual(pages[-1][7], FLAG_RELAY_DRIVEN | FLAG_RADAR_EVER_SEEN)

  def test_diag_counters_wrap(self):
    self.radar_alive()
    self.sent()
    for _ in range(0x10002):
      self.rx(RADAR, 0x180)
    self.sent()
    p0 = self._diag_pages(1)[0]
    self.assertEqual(self._u16(p0, 3), (0x10003) & 0xFFFF)

  def test_diag_flipped_and_slots(self):
    self.lib.h_set_harness(HARNESS_FLIPPED, True)
    self._var(ctypes.c_uint32, "radar_tx_slots").value = 100
    pages = self._diag_pages(2)
    self.assertEqual(pages[0][7], FLAG_RELAY_DRIVEN | FLAG_HARNESS_FLIPPED)
    self.assertEqual(pages[1][6], 100)

  def test_radar_alive_flag_expiry_and_timer_wrap(self):
    self.radar_alive()
    t_radar = self.now
    self.advance(ALIVE_TIMEOUT)
    self.tick()
    self.assertTrue(self.lib.h_alive())
    self.advance(1)
    self.tick()
    self.assertFalse(self.lib.h_alive())
    self._set_time(t_radar + (1 << 32) + 50 * MS)
    self.tick()
    self.assertFalse(self.lib.h_alive())

  # ***** randomized, against a reference model *****

  def test_random_traffic_matches_model(self):
    rng = random.Random(0)
    addrs = [SCC_CONTROL, ADRV_0x160, 0x180, 0x100, 0x7D0, 0x7D8, 0x50, 0x2AB]
    last_op_scc = None
    block = False
    blocked = 0
    for _ in range(20000):
      self.advance(rng.choice((0, 100, 2 * MS, 30 * MS, 149 * MS, 151 * MS, 250 * MS)))
      if block and self.now - last_op_scc > LIVENESS_TIMEOUT:
        block = False
      if rng.random() < 0.05:
        self.tick()
        expected = []
      else:
        bus = rng.choice((CAR, CAR, RADAR, RADAR, 1))
        addr = rng.choice(addrs)
        fill = rng.randrange(256)
        self.rx(bus, addr, DLC_32, fill)
        if bus == CAR and addr == SCC_CONTROL:
          last_op_scc, block = self.now, True
          expected = []
        elif bus == CAR:
          expected = [(RADAR, addr, fill)]
        elif bus == RADAR and addr == SCC_CONTROL and block:
          blocked += 1
          expected = []
        elif bus == RADAR:
          expected = [(CAR, addr, fill)]
        else:
          expected = []
      frames = self.sent()
      # relayed frames here are all DLC_32; the interceptor's own beacon/diag are 8 bytes on the car side
      injected = [s for s in frames if s[2] == DLC_8]
      self.assertTrue(all(s[0] == CAR and s[1] in (BEACON, DIAG) for s in injected))
      got = [(s[0], s[1], s[4][0]) for s in frames if s[2] == DLC_32]
      self.assertEqual(got, expected)
      self.assertTrue(all(s[4][:32] == bytes([s[4][0]]) * 32 for s in frames if s[2] == DLC_32))
      self.assertEqual(self.lib.h_block(), block)
    c = self.counters()
    self.assertEqual(c["radar_scc_blocked"], blocked)
    self.assertGreater(blocked, 0)


if __name__ == "__main__":
  unittest.main()
