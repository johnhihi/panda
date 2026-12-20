#!/usr/bin/env python3
"""
Flash the ESCC CAN-FD interceptor (PANDA_ESCC_CANFD_INTERCEPTOR build) over CAN, from the
comma device through its own panda.

The interceptor sits at the front radar with no USB access once installed. Its firmware
and its bootstub answer the ISO-TP requests in board/escc_canfd_flash_defs.h; EsccCanHandle
wraps them as a panda BaseHandle so the regular Panda.flash_static() does the flashing.
Only the app is flashed over CAN: the bootstub stays as flashed over USB on the bench.

On radar-SCC LFA steering cars (e.g. Kia Sorento MQ4) E-CAN is the comma panda's bus 0.
Run with the car parked and the ignition on (the interceptor is powered with the radar),
and openpilot stopped:
  sudo systemctl stop comma       # restart afterwards with: sudo systemctl restart comma
"""
import argparse
import re
import struct
import subprocess
import sys
import time

from opendbc.car.structs import CarParams
from opendbc.car.uds import CanClient, IsoTpMessage, MessageTimeoutError

from panda import Panda, McuType
from panda.python.base import BaseHandle, TIMEOUT

REQ_ADDR = 0x6A0
RESP_ADDR = 0x6A8
REQ_CONTROL = 0x00
REQ_BULK = 0x02
RESP_REFUSED = 0x7F
BULK_HEADER = bytes([REQ_BULK, 0, 0, 0])

BEACON_ADDR = 0x2AB
CONTROL_TIMEOUT_S = 1.0
ERASE_TIMEOUT_S = 5.0  # a 128 KiB H7 sector erase can take a couple of seconds


class RefusedError(Exception):
  pass


class EsccCanHandle(BaseHandle):
  def __init__(self, can_send, can_recv, bus: int):
    self._client = CanClient(can_send, can_recv, REQ_ADDR, RESP_ADDR, bus)

  def _transact(self, dat: bytes, timeout: float, expect_response: bool = True) -> bytes:
    isotp = IsoTpMessage(self._client, timeout=timeout)
    isotp.send(dat)
    if not expect_response:
      return b""
    resp, _ = isotp.recv()
    if not resp:
      raise MessageTimeoutError("empty response")
    if resp[0] == RESP_REFUSED:
      raise RefusedError(f"request 0x{dat[1]:02x} refused")
    if resp[0] != dat[0]:
      raise Exception(f"unexpected response type 0x{resp[0]:02x}")
    return resp[1:]

  def _control(self, request: int, value: int, index: int, expect_response: bool = True) -> bytes:
    dat = struct.pack("<BBHH", REQ_CONTROL, request, value, index)
    timeout = ERASE_TIMEOUT_S if request == 0xb2 else CONTROL_TIMEOUT_S
    return self._transact(dat, timeout, expect_response)

  def close(self) -> None:
    pass

  def controlWrite(self, request_type: int, request: int, value: int, index: int, data, timeout: int = TIMEOUT, expect_disconnect: bool = False):
    self._control(request, value, index, expect_response=not expect_disconnect)
    return 0

  def controlRead(self, request_type: int, request: int, value: int, index: int, length: int, timeout: int = TIMEOUT) -> bytes:
    return self._control(request, value, index)[:length]

  def bulkWrite(self, endpoint: int, data: bytes, timeout: int = TIMEOUT) -> int:
    assert endpoint == 2, "only the flash write endpoint is supported over CAN"
    self._transact(BULK_HEADER + bytes(data), CONTROL_TIMEOUT_S)
    return len(data)

  def bulkRead(self, endpoint: int, length: int, timeout: int = TIMEOUT) -> bytes:
    raise NotImplementedError


def flasher_running(handle: EsccCanHandle) -> bool:
  try:
    return Panda.flasher_present(handle)
  except (MessageTimeoutError, RefusedError):
    return False


def app_version(handle: EsccCanHandle) -> str | None:
  """The running interceptor firmware answers with the first 6 characters of its git hash."""
  try:
    return handle.controlRead(Panda.REQUEST_IN, 0xd6, 0, 0, 6).decode(errors="replace")
  except (MessageTimeoutError, RefusedError):
    return None


def binary_version(code: bytes) -> str | None:
  m = re.search(rb"-([0-9a-f]{8})-(?:DEBUG|RELEASE)", code)
  return m.group(1)[:6].decode() if m else None


def enter_flasher(handle: EsccCanHandle, wait_s: float = 5.0) -> None:
  handle.controlWrite(Panda.REQUEST_IN, 0xd1, 1, 0, b"")
  deadline = time.monotonic() + wait_s
  while time.monotonic() < deadline:
    time.sleep(0.25)
    if flasher_running(handle):
      return
  raise Exception("interceptor did not come back in its CAN flasher")


def openpilot_running() -> bool:
  return subprocess.run(["pidof", "pandad"], capture_output=True).returncode == 0


def ensure_openpilot_stopped(stop: bool) -> None:
  if not openpilot_running():
    return
  if not stop:
    sys.exit("pandad is running: stop openpilot first (sudo systemctl stop comma), or pass --stop-openpilot")
  print("stopping openpilot ...")
  subprocess.run(["sudo", "systemctl", "stop", "comma"], check=True)
  deadline = time.monotonic() + 30
  while openpilot_running():
    if time.monotonic() > deadline:
      sys.exit("pandad still running after stopping openpilot")
    time.sleep(0.5)


def beacon_seen(panda: Panda, bus: int, duration_s: float = 1.0) -> bool:
  deadline = time.monotonic() + duration_s
  while time.monotonic() < deadline:
    if any(addr == BEACON_ADDR and b == bus for addr, _, b in panda.can_recv()):
      return True
    time.sleep(0.05)
  return False


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument("fn", nargs="?", help="signed firmware, board/obj/panda_h7_escc_canfd.bin.signed")
  parser.add_argument("--bus", type=int, default=0, help="comma panda bus on E-CAN (default 0)")
  parser.add_argument("--version", action="store_true", help="only print the interceptor's firmware version")
  parser.add_argument("--stop-openpilot", action="store_true", help="run 'sudo systemctl stop comma' if openpilot is running")
  parser.add_argument("--restart-openpilot", action="store_true", help="run 'sudo systemctl restart comma' when done")
  args = parser.parse_args()
  if not args.version and args.fn is None:
    parser.error("firmware file required (or --version)")

  code = b""
  expected = None
  if not args.version:
    with open(args.fn, "rb") as f:
      code = f.read()
    expected = binary_version(code)

  ensure_openpilot_stopped(args.stop_openpilot)

  panda = Panda()
  panda.set_safety_mode(CarParams.SafetyModel.elm327, 1)  # param 1: keep bus 1 on the car, not OBD-II
  panda.set_heartbeat_disabled()  # flashing takes longer than the heartbeat timeout
  handle = EsccCanHandle(panda.can_send, panda.can_recv, args.bus)

  if flasher_running(handle):
    version = handle.controlRead(Panda.REQUEST_IN, 0xd6, 0, 0, 0x40).decode(errors="replace")
    print(f"interceptor is in its CAN flasher (bootstub {version})")
  else:
    version = app_version(handle)
    if version is None:
      sys.exit(f"no answer from the interceptor on bus {args.bus}: ignition on? wiring?")
    print(f"interceptor firmware: {version}")
    if args.version:
      return
    print("entering CAN flasher ...")
    try:
      enter_flasher(handle)
    except RefusedError:
      sys.exit("refused: openpilot's SCC_CONTROL is being relayed (longitudinal active)")

  if args.version:
    return

  print(f"flashing {args.fn} ({len(code)} bytes) ...")
  start = time.monotonic()
  Panda.flash_static(handle, code, McuType.H7)
  print(f"flashed in {time.monotonic() - start:.1f} s, waiting for the new firmware ...")

  version = None
  deadline = time.monotonic() + 10
  while version is None and time.monotonic() < deadline:
    time.sleep(0.5)
    if flasher_running(handle):
      sys.exit("still in the CAN flasher after flashing: the bootstub rejected the new firmware (signature)")
    version = app_version(handle)
  if version is None:
    sys.exit("no answer after flashing: the new firmware may be crashing")
  print(f"interceptor firmware: {version}" + ("" if expected is None else f" (expected {expected})"))
  if expected is not None and version != expected:
    sys.exit("version mismatch")

  print("0x2AB beacon on bus %d: %s" % (args.bus, "seen" if beacon_seen(panda, args.bus) else
        "not seen (expected only with the harness relay engaged and the radar sending ADRV_0x160)"))

  if args.restart_openpilot:
    subprocess.run(["sudo", "systemctl", "restart", "comma"], check=True)
  else:
    print("done, restart openpilot with: sudo systemctl restart comma")


if __name__ == "__main__":
  main()
