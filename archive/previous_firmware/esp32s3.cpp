#include <Arduino.h>
#include <math.h>
#include <stdio.h>

// Change this to your measured anchor separation.
constexpr float BASELINE_M = 0.40f;

// Initial test value; tune using measured data.
// Not a coefficient specified by the paper.
constexpr float FILTER_ALPHA = 0.35f;

constexpr int UART_RX_PIN = 18;
constexpr int UART_TX_PIN = 17;

char inputLine[80];
size_t inputIndex = 0;

float filteredD0 = -1.0f;
float filteredD1 = -1.0f;

void processReport(const char* line) {
    unsigned int tagId = 0;
    unsigned int mask = 0;
    int d0_cm = 0;
    int d1_cm = 0;

    // Expected: R,0,3,120,135
    int count = sscanf(
        line,
        "R,%u,%u,%d,%d",
        &tagId, &mask, &d0_cm, &d1_cm
    );

    Serial.printf(
    "RAW: tag=%u mask=0x%X d0=%d d1=%d\n",
    tagId, mask, d0_cm, d1_cm
    );

    if (count != 4) {
        Serial.println("INVALID UART MESSAGE");
        return;
    }

    // Require Tag 0 and valid responses from both anchors.
    if (tagId != 0 || (mask & 0x03) != 0x03 ||
        d0_cm <= 0 || d1_cm <= 0) {
        Serial.println("MISSING VALID ANCHOR RANGES");
        return;
    }

    // Convert centimeters to meters.
    float d0 = d0_cm / 100.0f;
    float d1 = d1_cm / 100.0f;

    // Low-pass filtering.
    if (filteredD0 < 0 || filteredD1 < 0) {
        filteredD0 = d0;
        filteredD1 = d1;
    } else {
        filteredD0 += FILTER_ALPHA * (d0 - filteredD0);
        filteredD1 += FILTER_ALPHA * (d1 - filteredD1);
    }

    // Geometry:
    // A0 = (-b/2, 0)
    // A1 = (+b/2, 0)
    float b = BASELINE_M;

    float x = (
        filteredD0 * filteredD0 -
        filteredD1 * filteredD1
    ) / (2.0f * b);

    float ySquared = (
        filteredD0 * filteredD0 -
        (x + b / 2.0f) * (x + b / 2.0f)
    );

    if (ySquared < 0.0f) {
        Serial.println("INVALID RANGE GEOMETRY");
        return;
    }

    // Positive root: assume the tag is in front.
    float y = sqrtf(ySquared);

    // Bearing relative to robot's forward direction.
    float bearingDeg = atan2f(x, y) * 180.0f / PI;

    // Distance from midpoint between the anchors.
    float distanceM = sqrtf(x * x + y * y);

    Serial.printf(
        "d0=%.2f m d1=%.2f m | "
        "x=%+.2f m y=%.2f m | "
        "bearing=%+.1f deg | "
        "distance=%.2f m\n",
        filteredD0, filteredD1,
        x, y, bearingDeg, distanceM
    );
}

void setup() {
    Serial.begin(115200);

    Serial1.begin(
        115200,
        SERIAL_8N1,
        UART_RX_PIN,
        UART_TX_PIN
    );

    delay(500);
    Serial.println("ESP32-S3 UWB TRACKING READY");
}

void loop() {
    while (Serial1.available()) {
        char c = (char)Serial1.read();

        if (c == '\n') {
            inputLine[inputIndex] = '\0';

            if (inputIndex > 0) {
                processReport(inputLine);
            }

            inputIndex = 0;
        } else if (c != '\r') {
            if (inputIndex < sizeof(inputLine) - 1) {
                inputLine[inputIndex++] = c;
            } else {
                inputIndex = 0;
            }
        }
    }
}
