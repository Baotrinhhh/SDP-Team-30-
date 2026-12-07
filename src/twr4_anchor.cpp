#include <Arduino.h>
#include "dw3000.h"
#include "twr4_protocol.h"

using namespace twr4;
#ifndef TWR4_ANCHOR_ID
#error "Set -DTWR4_ANCHOR_ID=0xA0 or 0xA1 in platformio.ini"
#endif
static_assert(TWR4_ANCHOR_ID == A0_ID || TWR4_ANCHOR_ID == A1_ID,
              "Unsupported anchor ID");
constexpr uint16_t SELF_ID = TWR4_ANCHOR_ID;
constexpr uint8_t ANCHOR_INDEX = SELF_ID == A0_ID ? 0 : 1;
constexpr uint32_t RESPONSE_DELAY_UUS = ANCHOR_INDEX == 0 ?
                                        A0_RESPONSE_UUS : A1_RESPONSE_UUS;

static dwt_config_t radioConfig = {
    5, DWT_PLEN_128, DWT_PAC8, 9, 9, 1, DWT_BR_6M8,
    DWT_PHRMODE_STD, DWT_PHRRATE_STD, (129 + 8 - 8),
    DWT_STS_MODE_OFF, DWT_STS_LEN_64, DWT_PDOA_M0
};
extern dwt_txconfig_t txconfig_options;
static uint8_t rxbuf[RX_BUF_LEN];
static uint32_t cyclesOk = 0, txFails = 0, finalMisses = 0;
static uint32_t lastDiag = 0;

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
                       uint32_t maxMs = 24) {
  uint32_t begin = millis();
  for (;;) {
    const uint32_t st = dwt_read32bitreg(SYS_STATUS_ID);
    if (st & SYS_STATUS_RXFCG_BIT_MASK) {
      rxTs = get_rx_timestamp_u64();
      const uint32_t frameLen = dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;
      clearRx();
      if (frameLen < FCS_LEN + 10 || frameLen - FCS_LEN > RX_BUF_LEN) {
        return RxState::OTHER;
      }
      len = uint16_t(frameLen - FCS_LEN);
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
  UART_init();                 // USB serial debug at 115200.
  Serial2.begin(115200, SERIAL_8N1, 16, 17); // RX=16 (unused), TX=17 -> S3.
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
  dwt_setrxtimeout(20000);
  Serial.printf("TWR4 A%u READY, UART TX GPIO17\n", unsigned(ANCHOR_INDEX));
}

void setup() { radioInit(); }

void loop() {
  // Listen for Poll; no master beacon and no other wireless report.
  dwt_forcetrxoff();
  clearRx();
  dwt_setrxtimeout(18000);
  dwt_rxenable(DWT_START_RX_IMMEDIATE);
  uint16_t len = 0;
  uint64_t pollRxFull = 0;
  if (awaitRx(rxbuf, len, pollRxFull) != RxState::OK || len < 10 ||
      get16(rxbuf + 3) != PAN || get16(rxbuf + 7) != TAG_ID ||
      get16(rxbuf + 5) != 0xFFFF || rxbuf[9] != POLL) {
    // Print diagnostics only infrequently, never in response scheduling path.
    if (millis() - lastDiag > 5000) {
      Serial.printf("A%u ok=%lu txfail=%lu finalmiss=%lu\n",
                    unsigned(ANCHOR_INDEX), (unsigned long)cyclesOk,
                    (unsigned long)txFails, (unsigned long)finalMisses);
      lastDiag = millis();
    }
    return;
  }
  const uint8_t seq = rxbuf[2];
  const uint32_t pollRx = uint32_t(pollRxFull);
  const uint32_t responseStart = uint32_t((pollRxFull +
      uint64_t(RESPONSE_DELAY_UUS) * UUS_TO_DWT) >> 8);
  const uint32_t responseTx = uint32_t(
      (uint64_t(responseStart & 0xFFFFFFFEUL) << 8) + TX_ANT_DLY);

  uint8_t response[SHORT_FRAME_LEN];
  header(response, sizeof(response), seq, SELF_ID, TAG_ID, RESPONSE);
  dwt_forcetrxoff();
  clearRx();
  dwt_setrxaftertxdelay(0);
  dwt_setrxtimeout(18000);
  dwt_setdelayedtrxtime(responseStart);
  dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
  dwt_writetxdata(sizeof(response), response, 0);
  dwt_writetxfctrl(sizeof(response), 0, 1);
  if (dwt_starttx(DWT_START_TX_DELAYED | DWT_RESPONSE_EXPECTED) != DWT_SUCCESS ||
      !waitTx()) {
    ++txFails;
    dwt_forcetrxoff();
    return;
  }

  // A0 may receive A1's response before Tag FINAL; skip unrelated frames.
  const uint32_t begin = millis();
  bool gotFinal = false;
  uint32_t finalRx = 0;
  uint8_t finalFrame[FINAL_FRAME_LEN];
  while (millis() - begin < 24) {
    uint16_t frameLen = 0;
    uint64_t eventTs = 0;
    const RxState status = awaitRx(rxbuf, frameLen, eventTs);
    if (status == RxState::TIMEOUT) break;
    if (status == RxState::OK && frameLen >= FINAL_FRAME_LEN - FCS_LEN &&
        validHeader(rxbuf, frameLen, FINAL, TAG_ID, 0xFFFF, seq)) {
      memcpy(finalFrame, rxbuf, FINAL_FRAME_LEN - FCS_LEN);
      finalRx = uint32_t(eventTs);
      gotFinal = true;
      break;
    }
    dwt_setrxtimeout(18000);
    dwt_rxenable(DWT_START_RX_IMMEDIATE);
  }
  if (!gotFinal) {
    ++finalMisses;
    dwt_forcetrxoff();
    return;
  }

  const uint32_t pollTx = get32(finalFrame + FINAL_POLL_TX_INDEX);
  const uint32_t respRx = get32(finalFrame +
      (ANCHOR_INDEX == 0 ? FINAL_A0_RX_INDEX : FINAL_A1_RX_INDEX));
  const uint32_t finalTx = get32(finalFrame + FINAL_TX_INDEX);

  // All four are unsigned 32-bit differences (correct across 32-bit rollover).
  const uint32_t rt = respRx - pollTx;      // Tag clock: Poll TX -> Response RX
  const uint32_t dt = finalTx - respRx;     // Tag clock: Response RX -> Final TX
  const uint32_t ra = finalRx - responseTx; // Anchor clock: Response TX -> Final RX
  const uint32_t da = responseTx - pollRx;  // Anchor clock: Poll RX -> Response TX

  // One fully timestamped exchange per UART message. Sequence used for pairing.
  Serial2.printf("T,%u,%u,%lu,%lu,%lu,%lu\n", unsigned(seq),
                 unsigned(ANCHOR_INDEX), (unsigned long)rt,
                 (unsigned long)dt, (unsigned long)ra, (unsigned long)da);
  ++cyclesOk;
  if (millis() - lastDiag > 2000) {
    Serial.printf("A%u seq=%u ok=%lu finalmiss=%lu\n",
                  unsigned(ANCHOR_INDEX), unsigned(seq),
                  (unsigned long)cyclesOk, (unsigned long)finalMisses);
    lastDiag = millis();
  }
}
