# Optical Pulse Oximeter (PPG)

Heart rate and blood-oxygen monitor built on an ESP32-C3 and a MAX30102 optical sensor. Readings display on an onboard OLED and on a self-hosted Wi-Fi dashboard.

![Device](docs/bloodoximeter.jpeg)

## How it works

The MAX30102 shines red (660nm) and infrared (880nm) light into a fingertip and measures how much returns to its photodiode. Oxygenated and deoxygenated hemoglobin absorb these two wavelengths differently, so the ratio between the red and IR signals yields blood-oxygen saturation (SpO₂), while the pulsatile component of either channel yields heart rate. This technique is photoplethysmography (PPG) — the same principle used in commercial pulse oximeters and smartwatches.

## Signal processing

Raw sensor output is noisy and the vendor algorithm's validity flag proved unreliable (it reported "valid" for readings of 23 and 250 BPM). The firmware layers three stages on top of it:

- **Finger detection with hysteresis** — separate on/off thresholds (50,000 / 30,000 IR counts) prevent state chatter when the reading hovers near a single threshold.
- **Plausibility gating** — readings outside 40–180 BPM never enter the averaging window.
- **Median filtering** — a 5-sample median is displayed rather than any single reading, which is structurally immune to outliers. A separate stability flag drives a quality indicator on the display rather than blocking output.

LED drive current was tuned empirically to `0x24`. Lower settings left the IR baseline grazing the detection threshold; higher settings pushed the DC level to ~85% of the 18-bit ADC full scale, leaving no headroom for the pulsatile AC component (which is only 1–2% of DC) and degrading heart-rate output to noise.

## Hardware

| Component | Connection |
|---|---|
| ESP32-C3-DevKitM-1 | — |
| MAX30102 | VIN→3.3V, GND→GND, SCL→GPIO 6, SDA→GPIO 7 |
| SSD1306 128×64 OLED | VCC→3.3V, GND→GND, SCL→GPIO 6, SDA→GPIO 7 |

Both peripherals share one I²C bus (MAX30102 at 0x57, OLED at 0x3C).

## Build

Requires [PlatformIO](https://platformio.org/).

```bash
pio run -t upload -e esp32-c3-devkitm-1
pio device monitor
```

Set `WIFI_SSID` and `WIFI_PASSWORD` in `src/main.cpp` before flashing. The serial monitor prints the dashboard IP on boot.

## Notes

Not a medical device. Built as a learning project in optical sensing and signal processing.