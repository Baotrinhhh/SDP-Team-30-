#pragma once

// Shared, experimental protocol for Makerfabs ESP32 + DW3000.
// Assumes the existing project's lib/Dw3000 (Makerfabs library).
#include <Arduino.h>
#include <cstring>

namespace twr4 {
constexpr uint16_t PAN = 0xDECA;
constexpr uint16_t TAG_ID = 0x0001;
constexpr uint16_t A0_ID = 0x00A0;
constexpr uint16_t A1_ID = 0x00A1;
constexpr uint8_t POLL = 0xE0;
constexpr uint8_t RESPONSE = 0xE1;
constexpr uint8_t FINAL = 0xE2;

// Both anchors schedule responses from their OWN Poll RX timestamp.
// Values in Qorvo UWB microseconds (UUS), not Arduino microseconds.
constexpr uint32_t A0_RESPONSE_UUS = 2200;
constexpr uint32_t A1_RESPONSE_UUS = 7000;
constexpr uint32_t TAG_FINAL_UUS = 3500;  // After reception of A1 response.
constexpr uint32_t UUS_TO_DWT = 63898UL;
constexpr uint16_t TX_ANT_DLY = 16385; // Uncalibrated example value.
constexpr uint16_t RX_ANT_DLY = 16385; // Calibrate each physical board later.
constexpr uint32_t FRAME_PERIOD_MS = 150;

// Frame = 802.15.4 header [0..8], function [9], optional payload, FCS [last2].
// The DW3000 itself supplies/checks the FCS.
constexpr size_t SHORT_FRAME_LEN = 12;
constexpr size_t FINAL_FRAME_LEN = 28;
constexpr size_t FINAL_POLL_TX_INDEX = 10;
constexpr size_t FINAL_A0_RX_INDEX = 14;
constexpr size_t FINAL_A1_RX_INDEX = 18;
constexpr size_t FINAL_TX_INDEX = 22;
constexpr size_t RX_BUF_LEN = 64;

inline void put16(uint8_t *p, uint16_t value) {
  p[0] = uint8_t(value);
  p[1] = uint8_t(value >> 8);
}
inline uint16_t get16(const uint8_t *p) {
  return uint16_t(p[0]) | (uint16_t(p[1]) << 8);
}
inline void put32(uint8_t *p, uint32_t value) {
  for (unsigned i = 0; i != 4; ++i) p[i] = uint8_t(value >> (8 * i));
}
inline uint32_t get32(const uint8_t *p) {
  uint32_t value = 0;
  for (unsigned i = 0; i != 4; ++i) value |= uint32_t(p[i]) << (8 * i);
  return value;
}
inline void header(uint8_t *p, size_t size, uint8_t seq, uint16_t src,
                   uint16_t dst, uint8_t func) {
  memset(p, 0, size);
  p[0] = 0x41;
  p[1] = 0x88;
  p[2] = seq;
  put16(p + 3, PAN);
  put16(p + 5, dst);
  put16(p + 7, src);
  p[9] = func;
}
inline bool validHeader(const uint8_t *p, size_t len, uint8_t func,
                        uint16_t src, uint16_t dst, uint8_t seq) {
  return len >= 10 && p[0] == 0x41 && p[1] == 0x88 &&
         get16(p + 3) == PAN && get16(p + 5) == dst &&
         get16(p + 7) == src && p[9] == func && p[2] == seq;
}
} // namespace twr4
