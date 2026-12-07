# TWR4 two-anchor UWB bearing

This PlatformIO project uses three Makerfabs ESP32 + DW3000 boards (tag, A0, A1) and an ESP32-S3. The tag exchanges a poll, two anchor responses, and a final frame. Each anchor sends timing intervals over UART to the S3. The S3 pairs the messages by sequence number, computes two ranges, and reports bearing relative to the midpoint between the anchors. The tag does not compute a range.

## Hardware and wiring

| Board | PlatformIO environment | Upload/monitor port | UART connection |
| --- | --- | --- | --- |
| Tag | `twr4_tag` | COM18 | UWB only |
| Anchor A0 | `twr4_anchor_A0` | COM10 | GPIO17 TX → S3 GPIO18 RX |
| Anchor A1 | `twr4_anchor_A1` | COM17 | GPIO17 TX → S3 GPIO16 RX |
| ESP32-S3 | `twr4_s3` | COM16 | Receives both anchor UARTs |

The UART links use 115200 baud and 3.3 V logic. Connect the anchor grounds and S3 ground. The two S3 RX pins must receive the corresponding anchor IDs above; swapping the physical anchors reverses the bearing sign.

The measured anchor separation for this setup is **0.38 m**, configured as `ANCHOR_BASELINE_M=0.38f` in `platformio.ini`.

## Build, upload, and monitor

From the PlatformIO project directory, upload each firmware to its board:

```powershell
platformio run -e twr4_tag -t upload
platformio run -e twr4_anchor_A0 -t upload
platformio run -e twr4_anchor_A1 -t upload
platformio run -e twr4_s3 -t upload
platformio device monitor -e twr4_s3
```

Use the PlatformIO terminal in VS Code if `platformio` is not on the system PATH. Check the COM ports in `platformio.ini` if Windows assigns different ones. Do not open two monitors on the same COM port at once.

Successful startup prints `TWR4 TAG READY` on the tag, `TWR4 A0 READY` and `TWR4 A1 READY` on the anchors, and `TWR4 S3 READY | baseline=0.3800m | UART RX A0=GPIO18 A1=GPIO16` on the S3. A paired sample on the S3 prints `RAW d0=...`, then filtered `d0`, `d1`, `x`, `y`, `bearing`, and `distance`. If the S3 prints `STALE TARGET`, it has not produced a recent valid position.

## Bearing calculation

The S3 uses the two measured ranges `d0` and `d1` and baseline `b=0.38 m`:

```text
x = (d0² - d1²) / (2b)
y = sqrt(d0² - (x + b/2)²)
bearing = atan2(x, y) in degrees
```

Zero degrees is straight ahead on the perpendicular bisector; positive is toward A1 (to the right if A0 is placed on the left). The calculation assumes the tag is in front of the anchors. `distance` is measured from the **anchor midpoint**, not from either anchor.

There is **no bearing zero offset** and no hard-coded target angle. `FILTER_ALPHA=0.10f` in `platformio.ini` applies an exponential moving average to each range before the bearing calculation. The raw ranges are printed separately. The S3 rejects invalid range/triangle geometry and requires matching, recent A0 and A1 sequence numbers.

The radio code uses `TX_ANT_DLY=16385` and `RX_ANT_DLY=16385` from `src/twr4_protocol.h`. These are uncalibrated example antenna delays. The similarly named `TWR4_TX_ANT_DLY` and `TWR4_RX_ANT_DLY` flags in `platformio.ini` are **not read by the current source**, so changing those flags alone has no effect. A0, A1, and the tag have not been individually calibrated in this code.

## Recorded stationary result

In the provided log, the tag was placed approximately **0.35 m from each anchor** with a **0.38 m** anchor baseline. If the two true distances were equal, the reference bearing was 0°. The following values summarize 246 displayed, filtered S3 readings:

| Quantity | Reference | Log mean | Error |
| --- | ---: | ---: | ---: |
| A0-to-tag range | 35.0 cm | 33.2 cm | 5.1% low |
| A1-to-tag range | 35.0 cm | 32.6 cm | 6.8% low |
| Midpoint-to-tag distance | 29.4 cm | 26.9 cm | 8.5% low |
| Bearing | 0° | +1.07° signed mean | 1.67° mean absolute error |

The midpoint reference is `sqrt(0.35² - 0.19²) ≈ 0.294 m`. The logged bearing ranged from −6.3° to +5.9°. Percentage bearing error relative to 0° is undefined; report it in degrees. These range percentages are estimates because the physical 35 cm placement is approximate. This stationary result does not establish accuracy for moving tags or other layouts.

## Source files

- `src/twr4_tag.cpp`: tag poll/response/final exchange.
- `src/twr4_anchor.cpp`: A0/A1 response and UART timing message.
- `src/twr4_s3.cpp`: UART pairing, ranging, filtering, and bearing.
- `src/twr4_protocol.h`: common frame format and radio timing constants.
- `lib/Dw3000`: local DW3000 library used by both anchor and tag firmware.
