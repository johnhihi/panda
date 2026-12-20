#!/usr/bin/env python3
"""
End-to-end check of flashing the ESCC CAN-FD interceptor over CAN, without hardware: the
real host side (board/escc_canfd_flash.py's EsccCanHandle + Panda.flash_static()) talks
over a simulated CAN bus to the real board/escc_canfd_isotp.h, built for the host with a
simulated flasher (isotp_harness.c).
"""
import ctypes
import os
import random
import subprocess
import tempfile
import unittest

from opendbc.car.uds import MessageTimeoutError
from panda import Panda, McuType
from panda.board.escc_canfd_flash import REQ_ADDR, RESP_ADDR, EsccCanHandle, RefusedError, binary_version, flasher_running

HERE = os.path.dirname(os.path.abspath(__file__))
PANDA_DIR = os.path.abspath(os.path.join(HERE, "../.."))
SECTOR_SIZE = 0x20000
BUS = 0


def build_harness(out_dir):
  so = os.path.join(out_dir, "libescc_isotp.so")
  subprocess.run(["gcc", "-shared", "-fPIC", "-std=gnu11", "-Wall", "-Wextra", "-Werror", f"-I{PANDA_DIR}",
                  os.path.join(HERE, "isotp_harness.c"), "-o", so], check=True)
  lib = ctypes.CDLL(so)
  lib.harness_tx_pop.restype = ctypes.c_bool
  return lib


class FakeBus:
  """Delivers frames sent to REQ_ADDR on BUS to the harness and returns its replies, mixed with unrelated traffic.
  tamper(frame) -> list of frames actually delivered, to simulate lost or repeated frames."""
  def __init__(self, lib, tamper=None):
    self.lib = lib
    self.tamper = tamper

  def can_send(self, addr, dat, bus, **kwargs):
    if addr == REQ_ADDR and bus == BUS:
      for frame in (self.tamper(dat) if self.tamper is not None else [dat]):
        self.lib.harness_rx((ctypes.c_uint8 * 8)(*frame.ljust(8, b"\x00")))

  def can_recv(self):
    msgs = [(0x1A0, bytes(32), BUS), (RESP_ADDR, bytes(8), 2)]  # other traffic, and the response ID on another bus
    buf = (ctypes.c_uint8 * 8)()
    while self.lib.harness_tx_pop(buf):
      msgs.append((RESP_ADDR, bytes(buf), BUS))
    return msgs


class TestEsccCanFlash(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    cls.tmp = tempfile.TemporaryDirectory()
    cls.lib = build_harness(cls.tmp.name)

  @classmethod
  def tearDownClass(cls):
    cls.tmp.cleanup()

  def setUp(self):
    self.lib.harness_reset()
    self.bus = FakeBus(self.lib)
    self.handle = EsccCanHandle(self.bus.can_send, self.bus.can_recv, BUS)

  def _flash(self):
    return (ctypes.c_uint8 * (SECTOR_SIZE * 6)).in_dll(self.lib, "flash")

  def _u32(self, name):
    return ctypes.c_uint32.in_dll(self.lib, name).value

  def test_flasher_present(self):
    self.assertTrue(flasher_running(self.handle))

  def test_multi_frame_response(self):
    self.assertEqual(self.handle.controlRead(Panda.REQUEST_IN, 0xd6, 0, 0, 0x40), b"DEV-0123abcd-DEBUG")

  def test_flash_static(self):
    rng = random.Random(0)
    code = bytes(rng.getrandbits(8) for _ in range(81020))
    Panda.flash_static(self.handle, code, McuType.H7)

    padded = code + (Panda.FLASH_FILL * (SECTOR_SIZE // len(Panda.FLASH_FILL)))[len(code):]
    self.assertEqual(self._u32("erased_mask"), 1 << 1)
    self.assertEqual(self._u32("prog_off"), SECTOR_SIZE)
    self.assertEqual(bytes(self._flash()[:SECTOR_SIZE]), padded)
    self.assertEqual(self._u32("reset_cnt"), 1)

  def _check_tampered_bulk_aborts(self, tamper_first_cf):
    self.handle.controlWrite(Panda.REQUEST_IN, 0xb1, 0, 0, b"")
    tampered = []

    def tamper(dat):
      if (dat[0] >> 4) == 2 and not tampered:
        tampered.append(dat)
        return tamper_first_cf(dat)
      return [dat]

    self.bus.tamper = tamper
    data = bytes(range(256)) * 2
    with self.assertRaises(MessageTimeoutError):
      self.handle.bulkWrite(2, data)
    self.assertEqual(self._u32("prog_off"), 0)  # nothing written

    self.handle.bulkWrite(2, data)
    self.assertEqual(self._u32("prog_off"), 0x200)
    self.assertEqual(bytes(self._flash()[:0x200]), data)

  def test_lost_consecutive_frame_aborts(self):
    self._check_tampered_bulk_aborts(lambda dat: [])

  def test_repeated_consecutive_frame_aborts(self):
    # without the sequence number check the repeat would complete the transfer early with shifted data
    self._check_tampered_bulk_aborts(lambda dat: [dat, dat])

  def test_unknown_request_refused(self):
    with self.assertRaises(RefusedError):
      self.handle._transact(bytes([0x05, 1, 2, 3]), 1.0)

  def test_binary_version(self):
    self.assertEqual(binary_version(b"\x00junk DEV-e47419a7-DEBUG\x00"), "e47419")
    self.assertIsNone(binary_version(b"no version here"))


if __name__ == "__main__":
  unittest.main()
