#include <Arduino.h>
#include <HardwareSerial.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

// The new protocol streams timing intervals, not precomputed distances.
// Both anchor UARTs use 115200, 3.3 V logic, common ground.
// A0 GPIO17 TX -> S3 GPIO18 RX, A1 GPIO17 TX -> S3 GPIO16 RX.

#ifndef ANCHOR_BASELINE_M
#define ANCHOR_BASELINE_M 0.0f // MUST enter measured antenna separation!
#endif
#ifndef FILTER_ALPHA
#define FILTER_ALPHA 0.25f
#endif
static constexpr double DW_TIME_UNIT_S = 1.0 / (499.2e6 * 128.0);
static constexpr double DW_SPEED_OF_LIGHT = 299702547.0;
static constexpr double MAX_PLAUSIBLE_RANGE_M = 30.0;
static constexpr unsigned long MAX_PAIR_AGE_MS = 450;
static constexpr unsigned long STALE_MS = 1200;

static HardwareSerial a0Serial(1);
static HardwareSerial a1Serial(2);
static char lines[2][120];
static size_t used[2] = {0, 0};

struct Sample {
  bool valid = false;
  uint8_t seq = 0;
  uint32_t rt = 0, dt = 0, ra = 0, da = 0;
  uint32_t receivedMs = 0;
};
static Sample latest[2];
static bool filtered = false;
static double f0 = 0, f1 = 0;
static bool outputSeqValid = false;
static uint8_t outputSeq = 0;
static unsigned long lastValidMs = 0;
static bool stalePrinted = false;

static bool rangeFromTimings(const Sample &s, double &meters) {
  const double rt = double(s.rt), dt = double(s.dt);
  const double ra = double(s.ra), da = double(s.da);
  const double denom = rt + dt + ra + da;
  if (rt <= 0 || dt <= 0 || ra <= 0 || da <= 0 || denom <= 0) return false;
  const double tofUnits = (rt * ra - dt * da) / denom;
  meters = tofUnits * DW_TIME_UNIT_S * DW_SPEED_OF_LIGHT;
  return isfinite(meters) && meters > 0 && meters <= MAX_PLAUSIBLE_RANGE_M;
}

static void producePosition() {
  if (!latest[0].valid || !latest[1].valid) return;
  if (latest[0].seq != latest[1].seq) return;
  if (millis() - latest[0].receivedMs > MAX_PAIR_AGE_MS ||
      millis() - latest[1].receivedMs > MAX_PAIR_AGE_MS) return;
  const uint8_t seq = latest[0].seq;
  if (outputSeqValid && outputSeq == seq) return;
  outputSeq = seq;
  outputSeqValid = true;

  double d0, d1;
  if (!rangeFromTimings(latest[0], d0) ||
      !rangeFromTimings(latest[1], d1)) {
    Serial.printf("seq=%u INVALID TOF/RANGE\n", unsigned(seq));
    return;
  }
  Serial.printf("seq=%u RAW d0=%.3fm d1=%.3fm\n", unsigned(seq), d0, d1);

  const double baseline = double(ANCHOR_BASELINE_M);
  if (!(baseline > 0.0)) {
    Serial.println("NO BEARING: measure baseline and set ANCHOR_BASELINE_M in platformio.ini");
    return;
  }
  if (fabs(d0 - d1) > baseline || d0 + d1 < baseline) {
    Serial.println("INVALID RAW GEOMETRY (not used by filter)");
    return;
  }

  if (!filtered) { f0 = d0; f1 = d1; filtered = true; }
  else {
    f0 += FILTER_ALPHA * (d0 - f0);
    f1 += FILTER_ALPHA * (d1 - f1);
  }
  const double x = (f0*f0 - f1*f1) / (2.0 * baseline);
  double y2 = f0*f0 - (x + baseline/2)*(x + baseline/2);
  if (y2 < -1e-6) {
    Serial.println("INVALID FILTERED GEOMETRY");
    return;
  }
  if (y2 < 0) y2 = 0;
  const double y = sqrt(y2); // Front-half-plane assumption
  const double bearing = atan2(x, y) * 180.0 / PI; // Right positive
  const double dist = sqrt(x*x + y*y);
  lastValidMs = millis();
  stalePrinted = false;
  Serial.printf("seq=%u d0=%.3fm d1=%.3fm x=%+.3fm y=%.3fm bearing=%+.1fdeg distance=%.3fm\n",
                unsigned(seq), f0, f1, x, y, bearing, dist);
}

static void consumeLine(int source, char *line) {
  unsigned seq, anchor;
  unsigned long rt, dt, ra, da;
  if (sscanf(line, "T,%u,%u,%lu,%lu,%lu,%lu",
             &seq, &anchor, &rt, &dt, &ra, &da) != 6 ||
      seq > 255 || anchor != unsigned(source)) return;
  Sample &s = latest[source];
  s.valid = true;
  s.seq = uint8_t(seq);
  s.rt = uint32_t(rt);
  s.dt = uint32_t(dt);
  s.ra = uint32_t(ra);
  s.da = uint32_t(da);
  s.receivedMs = millis();
  producePosition();
}
static void pumpUart(int source, HardwareSerial &port) {
  while (port.available()) {
    char ch = char(port.read());
    if (ch == '\r') continue;
    if (ch == '\n') {
      lines[source][used[source]] = '\0';
      if (used[source]) consumeLine(source, lines[source]);
      used[source] = 0;
      continue;
    }
    if (used[source] < sizeof(lines[source]) - 1) {
      lines[source][used[source]++] = ch;
    } else {
      used[source] = 0; // Drop overlong/corrupted line.
    }
  }
}

void setup() {
  Serial.begin(115200);
  a0Serial.begin(115200, SERIAL_8N1, 18, -1);
  a1Serial.begin(115200, SERIAL_8N1, 16, -1);
  delay(200);
  Serial.printf("TWR4 S3 READY | baseline=%.4fm | UART RX A0=GPIO18 A1=GPIO16\n",
                double(ANCHOR_BASELINE_M));
  if (ANCHOR_BASELINE_M <= 0.0f) Serial.println("WARNING: baseline not set; raw distances only");
  lastValidMs = millis();
}
void loop() {
  pumpUart(0, a0Serial);
  pumpUart(1, a1Serial);
  if (!stalePrinted && millis() - lastValidMs > STALE_MS) {
    Serial.println("STALE TARGET: no recent valid position; stop robot motors");
    stalePrinted = true;
  }
  delay(1);
}
