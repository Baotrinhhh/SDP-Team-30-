#include <Arduino.h>
#include "dw3000.h"
#include "twr4_protocol.h"

using namespace twr4;

// TAG exchanges four over-the-air transmissions per SUCCESSFUL cycle:
//   Tag POLL -> A0 RESP -> A1 RESP -> Tag FINAL.
// Tag does not calculate ranges and sends no separate distance report.
// FINAL contains Poll TX, both Response RX, and predicted Final TX timestamps.

static dwt_config_t radioConfig = {
    5, DWT_PLEN_128, DWT_PAC8, 9, 9, 1, DWT_BR_6M8,
    DWT_PHRMODE_STD, DWT_PHRRATE_STD, (129 + 8 - 8),
    DWT_STS_MODE_OFF, DWT_STS_LEN_64, DWT_PDOA_M0
};
extern dwt_txconfig_t txconfig_options;
static uint8_t seq = 0;
static uint32_t failures = 0;
static uint8_t rxbuf[RX_BUF_LEN];

static void clearRx() {
  dwt_write32bitreg(SYS_STATUS_ID,
    SYS_STATUS_RXFCG_BIT_MASK | SYS_STATUS_ALL_RX_ERR | SYS_STATUS_ALL_RX_TO);
}
static bool waitTx(uint32_t maxMs = 30) {
  uint32_t begin = millis();
  while (!(dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS_BIT_MASK)) {
    if (millis() - begin >= maxMs) {
      dwt_forcetrxoff();
      dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
      return false;
    }
    yield();
  }
  dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
  return true;
}

enum class RxState { OK, OTHER, TIMEOUT };
static RxState awaitRx(uint8_t *buf, uint16_t &len, uint64_t &rxTs,
                       uint32_t maxMs = 22) {
  uint32_t begin = millis();
  for (;;) {
    uint32_t st = dwt_read32bitreg(SYS_STATUS_ID);
    if (st & SYS_STATUS_RXFCG_BIT_MASK) {
      rxTs = get_rx_timestamp_u64();
      const uint32_t rawLen = dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;
      clearRx();
      if (rawLen < FCS_LEN + 10 || rawLen - FCS_LEN > RX_BUF_LEN) {
        return RxState::OTHER;
      }
      len = uint16_t(rawLen - FCS_LEN);
      dwt_readrxdata(buf, len, 0);
      return RxState::OK;
    }
    if (st & (SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR)) {
      clearRx();
      return (st & SYS_STATUS_ALL_RX_TO) ? RxState::TIMEOUT : RxState::OTHER;
    }
    if (millis() - begin >= maxMs) {
      dwt_forcetrxoff();
      clearRx();
      return RxState::TIMEOUT;
    }
    yield();
  }
}

static void radioInit() {
  UART_init();
  spiBegin(DW3000_PIN_IRQ, DW3000_PIN_RST);
  spiSelect(DW3000_PIN_CS);
  delay(2);
  dwt_softreset();
  delay(2);
  while (!dwt_checkidlerc()) { Serial.println("ERR: IDLE"); delay(500); }
  if (dwt_initialise(DWT_DW_INIT) == DWT_ERROR) {
    Serial.println("ERR: INIT"); while (true) delay(1000);
  }
  if (dwt_configure(&radioConfig)) {
    Serial.println("ERR: CONFIG"); while (true) delay(1000);
  }
  dwt_configuretxrf(&txconfig_options);
  dwt_setrxantennadelay(RX_ANT_DLY);
  dwt_settxantennadelay(TX_ANT_DLY);
  dwt_setlnapamode(DWT_LNA_ENABLE | DWT_PA_ENABLE);
  dwt_setrxaftertxdelay(0);
  dwt_setrxtimeout(14000);
  Serial.println("TWR4 TAG READY (no range calculation on Tag)");
}

void setup() { radioInit(); }

void loop() {
  const uint8_t cycle = seq++;
  uint8_t poll[SHORT_FRAME_LEN];
  header(poll, sizeof(poll), cycle, TAG_ID, 0xFFFF, POLL);
  dwt_forcetrxoff();
  clearRx();
  dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
  dwt_setrxaftertxdelay(0);
  dwt_setrxtimeout(14000);
  dwt_writetxdata(sizeof(poll), poll, 0);
  dwt_writetxfctrl(sizeof(poll), 0, 1);
  if (dwt_starttx(DWT_START_TX_IMMEDIATE | DWT_RESPONSE_EXPECTED) != DWT_SUCCESS ||
      !waitTx()) {
    Serial.printf("TAG seq=%u POLL TX FAILED\n", cycle);
    delay(FRAME_PERIOD_MS);
    return;
  }
  const uint32_t pollTx = uint32_t(get_tx_timestamp_u64());
  uint32_t a0Rx = 0, a1Rx = 0;
  uint64_t lastRxFull = 0;
  bool a0 = false, a1 = false;
  const uint32_t begin = millis();
  while (!(a0 && a1) && millis() - begin < 25) {
    uint16_t len = 0;
    uint64_t rxTs = 0;
    RxState st = awaitRx(rxbuf, len, rxTs);
    if (st == RxState::TIMEOUT) break;
    if (st == RxState::OK && len >= 10 && rxbuf[2] == cycle &&
        get16(rxbuf + 3) == PAN && get16(rxbuf + 5) == TAG_ID &&
        rxbuf[9] == RESPONSE) {
      const uint16_t source = get16(rxbuf + 7);
      if (source == A0_ID && !a0) { a0 = true; a0Rx = uint32_t(rxTs); lastRxFull = rxTs; }
      if (source == A1_ID && !a1) { a1 = true; a1Rx = uint32_t(rxTs); lastRxFull = rxTs; }
    }
    if (!(a0 && a1)) {
      dwt_setrxtimeout(14000);
      dwt_rxenable(DWT_START_RX_IMMEDIATE);
    }
  }
  if (!(a0 && a1)) {
    ++failures;
    Serial.printf("TAG seq=%u MISSING A0=%u A1=%u failures=%lu\n",
                  cycle, unsigned(a0), unsigned(a1), (unsigned long)failures);
    dwt_forcetrxoff();
    delay(FRAME_PERIOD_MS);
    return;
  }

  // Precompute the precise (antenna-delay-adjusted) scheduled Final TX timestamp.
  const uint32_t txTime = uint32_t((lastRxFull +
      uint64_t(TAG_FINAL_UUS) * UUS_TO_DWT) >> 8);
  const uint32_t finalTx = uint32_t((uint64_t(txTime & 0xFFFFFFFEUL) << 8)
                                    + TX_ANT_DLY);
  uint8_t finalFrame[FINAL_FRAME_LEN];
  header(finalFrame, sizeof(finalFrame), cycle, TAG_ID, 0xFFFF, FINAL);
  put32(finalFrame + FINAL_POLL_TX_INDEX, pollTx);
  put32(finalFrame + FINAL_A0_RX_INDEX, a0Rx);
  put32(finalFrame + FINAL_A1_RX_INDEX, a1Rx);
  put32(finalFrame + FINAL_TX_INDEX, finalTx);

  dwt_forcetrxoff();
  clearRx();
  dwt_setdelayedtrxtime(txTime);
  dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
  dwt_writetxdata(sizeof(finalFrame), finalFrame, 0);
  dwt_writetxfctrl(sizeof(finalFrame), 0, 1);
  if (dwt_starttx(DWT_START_TX_DELAYED) != DWT_SUCCESS || !waitTx()) {
    ++failures;
    Serial.printf("TAG seq=%u FINAL TX FAILED failures=%lu\n",
                  cycle, (unsigned long)failures);
  } else {
    Serial.printf("TAG seq=%u COMPLETE (A0+A1)\n", cycle);
  }
  delay(FRAME_PERIOD_MS);
}
