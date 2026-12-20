#ifndef BOARD_FLASHER_H
#define BOARD_FLASHER_H

// from the linker script
#define APP_START_ADDRESS 0x8020000U

// flasher state variables
uint32_t *prog_ptr = NULL;
bool unlocked = false;

int comms_control_handler(ControlPacket_t *req, uint8_t *resp) {
  int resp_len = 0;

  // flasher machine
  memset(resp, 0, 4);
  memcpy(resp+4, "\xde\xad\xd0\x0d", 4);
  resp[0] = 0xff;
  resp[2] = req->request;
  resp[3] = ~req->request;
  *((uint32_t **)&resp[8]) = prog_ptr;
  resp_len = 0xc;

  int sec;
  switch (req->request) {
    // **** 0xb0: flasher echo
    case 0xb0:
      resp[1] = 0xff;
      break;
    // **** 0xb1: unlock flash
    case 0xb1:
      if (flash_is_locked()) {
        flash_unlock();
        resp[1] = 0xff;
      }
      led_set(LED_GREEN, 1);
      unlocked = true;
      prog_ptr = (uint32_t *)APP_START_ADDRESS;
      break;
    // **** 0xb2: erase sector
    case 0xb2:
      sec = req->param1;
      if (flash_erase_sector(sec, unlocked)) {
        resp[1] = 0xff;
      }
      break;
    // **** 0xc1: get hardware type
    case 0xc1:
      resp[0] = hw_type;
      resp_len = 1;
      break;
    // **** 0xc3: fetch MCU UID
    case 0xc3:
      (void)memcpy(resp, ((uint8_t *)UID_BASE), 12);
      resp_len = 12;
      break;
    // **** 0xd0: fetch serial number
    case 0xd0:
      // addresses are OTP
      if (req->param1 == 1) {
        memcpy(resp, (void *)DEVICE_SERIAL_NUMBER_ADDRESS, 0x10);
        resp_len = 0x10;
      } else {
        get_provision_chunk(resp);
        resp_len = PROVISION_CHUNK_LEN;
      }
      break;
    // **** 0xd1: enter bootloader mode
    case 0xd1:
      // this allows reflashing of the bootstub
      switch (req->param1) {
        case 0:
          print("-> entering bootloader\n");
          enter_bootloader_mode = ENTER_BOOTLOADER_MAGIC;
          NVIC_SystemReset();
          break;
        case 1:
          print("-> entering softloader\n");
          enter_bootloader_mode = ENTER_SOFTLOADER_MAGIC;
          NVIC_SystemReset();
          break;
      }
      break;
    // **** 0xd6: get version
    case 0xd6:
      COMPILE_TIME_ASSERT(sizeof(GITVERSION) <= USBPACKET_MAX_SIZE);
      memcpy(resp, GITVERSION, sizeof(GITVERSION));
      resp_len = sizeof(GITVERSION) - 1U;
      break;
    // **** 0xd8: reset ST
    case 0xd8:
      flush_write_buffer();
      NVIC_SystemReset();
      break;
  }
  return resp_len;
}

void comms_can_write(const uint8_t *data, uint32_t len) {
  UNUSED(data);
  UNUSED(len);
}

int comms_can_read(uint8_t *data, uint32_t max_len) {
  UNUSED(data);
  UNUSED(max_len);
  return 0;
}

void refresh_can_tx_slots_available(void) {}

void comms_endpoint2_write(const uint8_t *data, uint32_t len) {
  led_set(LED_RED, 0);
  for (uint32_t i = 0; i < len/4; i++) {
    flash_write_word(prog_ptr, *(uint32_t*)(data+(i*4)));

    //*(uint64_t*)(&spi_tx_buf[0x30+(i*4)]) = *prog_ptr;
    prog_ptr++;
  }
  led_set(LED_RED, 1);
}


#ifdef PANDA_ESCC_CANFD_INTERCEPTOR
// The interceptor sits in the engine bay with no USB access, so its flasher also
// listens on CAN (see board/escc_canfd_isotp.h). Polled, no interrupts: the bootstub
// registers no FDCAN handlers. The bootstub never drives the harness relay, so the car
// and radar sides are joined in hardware and FDCAN1 (bus 0) reaches E-CAN either way.
#include "board/stm32h7/llfdcan.h"
#include "board/escc_canfd_isotp.h"

#define ESCC_FLASH_FDCAN FDCAN1
#define ESCC_FLASH_CAN_NUM 0U

static escc_isotp_t escc_isotp;

void escc_isotp_send_frame(const uint8_t dat[8]) {
  FDCAN_GlobalTypeDef *FDCANx = ESCC_FLASH_FDCAN;

  // ~100ms for the single TX FIFO slot to free up, then drop the frame
  for (uint32_t i = 0U; ((FDCANx->TXFQS & FDCAN_TXFQS_TFQF) != 0U) && (i < 10000U); i++) {
    delay(100);
  }

  if ((FDCANx->TXFQS & FDCAN_TXFQS_TFQF) == 0U) {
    uint32_t TxFIFOSA = FDCAN_START_ADDRESS + (ESCC_FLASH_CAN_NUM * FDCAN_OFFSET) + (FDCAN_RX_FIFO_0_EL_CNT * FDCAN_RX_FIFO_0_EL_SIZE);
    uint32_t tx_index = (FDCANx->TXFQS >> FDCAN_TXFQS_TFQPI_Pos) & 0x1FU;
    canfd_fifo *fifo = (canfd_fifo *)(TxFIFOSA + (tx_index * FDCAN_TX_FIFO_EL_SIZE));

    fifo->header[0] = ESCC_FLASH_RESP_ADDR << 18;  // standard ID
    fifo->header[1] = 8UL << 16;                   // classic CAN, DLC 8, no BRS
    BYTE_ARRAY_TO_WORD(fifo->data_word[0], &dat[0]);
    BYTE_ARRAY_TO_WORD(fifo->data_word[1], &dat[4]);
    FDCANx->TXBAR = (1UL << tx_index);
  }
}

static void escc_flash_can_init(void) {
  RCC->APB1HENR |= RCC_APB1HENR_FDCANEN;
  current_board->init();  // GPIO, including FDCAN1 pins and transceiver enables
  current_board->enable_can_transceiver(1U, true);
  (void)llcan_set_speed(ESCC_FLASH_FDCAN, 5000U, 20000U, false, false, false);  // E-CAN: 500k / 2M
  (void)llcan_init(ESCC_FLASH_FDCAN);
  llcan_irq_disable(ESCC_FLASH_FDCAN);
}

static void escc_flash_can_poll(void) {
  FDCAN_GlobalTypeDef *FDCANx = ESCC_FLASH_FDCAN;
  while ((FDCANx->RXF0S & FDCAN_RXF0S_F0FL) != 0U) {
    uint32_t rx_fifo_idx = (FDCANx->RXF0S >> FDCAN_RXF0S_F0GI_Pos) & 0x3FU;
    // RX FIFO is in overwrite mode: when full, the get index is the slot being overwritten
    if ((FDCANx->RXF0S & FDCAN_RXF0S_F0F) == FDCAN_RXF0S_F0F) {
      rx_fifo_idx = ((rx_fifo_idx + 1U) >= FDCAN_RX_FIFO_0_EL_CNT) ? 0U : (rx_fifo_idx + 1U);
    }

    uint32_t RxFIFO0SA = FDCAN_START_ADDRESS + (ESCC_FLASH_CAN_NUM * FDCAN_OFFSET);
    const canfd_fifo *fifo = (const canfd_fifo *)(RxFIFO0SA + (rx_fifo_idx * FDCAN_RX_FIFO_0_EL_SIZE));
    bool extended = ((fifo->header[0] >> 30) & 0x1U) != 0U;
    bool fd = ((fifo->header[1] >> 21) & 0x1U) != 0U;
    uint32_t addr = (fifo->header[0] >> 18) & 0x7FFU;
    uint32_t dlc = (fifo->header[1] >> 16) & 0xFU;

    if (!extended && !fd && (addr == ESCC_FLASH_REQ_ADDR) && (dlc == 8U)) {
      uint8_t dat[8];
      WORD_TO_BYTE_ARRAY(&dat[0], fifo->data_word[0]);
      WORD_TO_BYTE_ARRAY(&dat[4], fifo->data_word[1]);
      // release the slot first: handling may take long (sector erase) or reset
      FDCANx->RXF0A = rx_fifo_idx;
      escc_isotp_rx(&escc_isotp, dat);
    } else {
      FDCANx->RXF0A = rx_fifo_idx;
    }
  }
}
#endif

void soft_flasher_start(void) {
  print("\n\n\n************************ FLASHER START ************************\n");
  print("MCU UID: "); hexdump((const uint8_t *)UID_BASE, 12);

  enter_bootloader_mode = 0;

  flasher_peripherals_init();

  gpio_usb_init();
  led_init();

  // enable comms
  usb_init();
  if (current_board->has_spi) {
    gpio_spi_init();
    spi_init();
  }

  #ifdef PANDA_ESCC_CANFD_INTERCEPTOR
  escc_flash_can_init();
  #endif

  // green LED on for flashing
  led_set(LED_GREEN, 1);

  enable_interrupts();

  #ifdef PANDA_ESCC_CANFD_INTERCEPTOR
  // keep polling CAN, so blink without blocking delays
  uint32_t loop_cnt = 0U;
  for (;;) {
    escc_flash_can_poll();
    loop_cnt++;
    led_set(LED_GREEN, (loop_cnt & 0x40000U) != 0U);
  }
  #else
  for (;;) {
    // blink the green LED fast
    led_set(LED_GREEN, 0);
    delay(500000);
    led_set(LED_GREEN, 1);
    delay(500000);
  }
  #endif
}

#endif  // BOARD_FLASHER_H
