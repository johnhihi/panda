#ifndef BOARD_ESCC_CANFD_FLASH_DEFS_H
#define BOARD_ESCC_CANFD_FLASH_DEFS_H

// Flashing the ESCC CAN-FD interceptor over CAN (see board/escc_canfd_flash.py).
// ISO-TP over classic 8-byte CAN frames, in the range the main panda's ELM327 safety
// mode is allowed to send (0x600-0x7FF), on IDs never seen on the car's buses.
// A request carries the same control/bulk requests as USB flashing:
//   control: [ESCC_FLASH_REQ_CONTROL, request, param1 (LE16), param2 (LE16)]
//   bulk:    [ESCC_FLASH_REQ_BULK, 0, 0, 0, data...]  (data stays 4-byte aligned)
// and is answered with [request type, response bytes...].
// The bootstub's CAN flasher handles all of them (board/escc_canfd_isotp.h); the running
// firmware only answers 0xd6 (version) and 0xd1/1 (enter the CAN flasher) as single frames.

#define ESCC_FLASH_REQ_ADDR      0x6A0U
#define ESCC_FLASH_RESP_ADDR     0x6A8U

#define ESCC_FLASH_REQ_CONTROL   0x00U
#define ESCC_FLASH_REQ_BULK      0x02U
#define ESCC_FLASH_RESP_REFUSED  0x7FU

#endif  // BOARD_ESCC_CANFD_FLASH_DEFS_H
