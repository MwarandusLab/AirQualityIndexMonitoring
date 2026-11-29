# Air Quality Index Monitoring (Arduino)

An Arduino sketch that computes an **air-quality index** from a gas sensor, a dust sensor, and temperature/humidity.

---

## What it does

Reads an MQ gas sensor (with Ro calibration against clean air), a dust/particulate sensor, and a DHT temperature/humidity sensor, and combines them into an air-quality reading.

## Tech stack

| | |
|---|---|
| MCU | Arduino |
| Sensors | MQ gas (analog A0), dust sensor (A5), DHT (pin 8, `DHT`/`Adafruit_Sensor`) |

## Project structure

```
code.ino   MQ gas + dust + DHT → air-quality index
```

## Getting started

1. Open in Arduino IDE; install `DHT sensor library` and `Adafruit Unified Sensor`.
2. Calibrate the MQ sensor's `RO` in clean air, wire the dust sensor and DHT, and upload.

---

© MwarandusLab. All rights reserved.
