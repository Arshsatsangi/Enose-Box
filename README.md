# AI E-Nose: Fixed OK vs NG Live Dashboard

Continuous VOC fingerprint comparison dashboard for the dual-BME688 ESP32 E-Nose setup (`Box A` = OK healthy reference part, `Box B` = NG test part). Works fully offline with Python 3 standard library (`pyserial` needed only for live USB serial mode).

## Hardware Wiring

- **MCU:** ESP32 running `enose_firmware/enose_firmware.ino` at `115200` baud.
- **Single BME688 Mode (1 sensor -> Box B, Box A mocked normal):**
  - Connect your single BME688 to **`SDA = GPIO 21`, `SCL = GPIO 22`** (or `25/26`), `VCC = 3V3`, `GND = GND`. Firmware automatically routes it to Box B (`"b"`), and `dashboard.py` automatically fills Box A with normal healthy mock reference data.
- **Dual BME688 Mode (optional):**
  - Sensor A (Box A): `SDA = GPIO 21`, `SCL = GPIO 22`
  - Sensor B (Box B): `SDA = GPIO 25`, `SCL = GPIO 26`
- **Continuity Switch / Wire Check (`GPIO 4`):**
  - Connect test wire / switch between **`GPIO 4`** and **`GND`** (`INPUT_PULLUP`).
  - Switch **ON** (connected to `GND` / `LOW`) → `"c": 1` (**Wire Connected / PASS**).
  - Switch **OFF** (open / `HIGH`) → `"c": 0` (**Wire Disconnected / FAIL** → forces `NG: HOLD FOR INVESTIGATION`).
- **Heater steps:** `F1..F6` = `200, 240, 280, 320, 360, 400 °C`

## Running the Dashboard

```bash
# Live hardware (Windows: COM5, macOS/Linux: /dev/cu.usbserial-* or /dev/ttyUSB0)
# Auto-mocks Box A when only 1 BME688 is connected (pass --mock-a to force, --no-auto-mock-a to disable)
python3 dashboard.py --port COM5

# Live hardware wirelessly via ESP32 SoftAP Hotspot (SSID: ENOSE-BOX, pass: 12345678)
python3 dashboard.py --esp --host 0.0.0.0

# Live hardware over Wi-Fi (ESP32 HTTP POST to /ingest; use --host 0.0.0.0 for LAN/Hotspot)
python3 dashboard.py --wifi --host 0.0.0.0

# Simulator mode (no hardware required; banner reads SIMULATED DATA)
python3 dashboard.py --simulate

# Replay sample Part B VOC + wire switch dataset (banner reads RECORDED DATA)
python3 dashboard.py --replay logs/sample_part_b_voc.jsonl --period 1.0
```

Then open `http://localhost:8000` in your browser. Optional flags: `--http 8000`, `--period 3.0`.

## Demo Setup Order

1. Power the ESP32 and both BME688 sensors at least **24 to 48 hours** before the demo if possible (BME688 burn-in); allow at least **30 minutes** of warm-up before calibration.
2. With both boxes **empty and closed**, open **Controls** and click **Calibrate sensors (empty)** (`CAL-X`, records 30 cycles to learn per-step factor `k[i]`).
3. Place the **OK part** in Box A and the **NG part** in Box B, then close both lids. Wait ~3 minutes until both boxes report **Signal stable**.
4. Click **Set healthy reference** (`REF`, records 30 cycles from Box A only to store `ref[i]`, `cv[i]`, RH, and temperature in `calibration.json`).
5. The dashboard runs continuously and live: Box A reports **OK: RELEASE**, Box B reports **NG: HOLD FOR INVESTIGATION**.
6. Live runs log raw cycles to `logs/*.jsonl` automatically. If hardware fails on stage, replay a recorded run with `--replay logs/FILE.jsonl`.

## Controls & Buttons

- **Calibrate sensors (empty):** Captures 30 cycles across both empty boxes (`CAL-X`) to compute per-step sensor offset factors `k[i]`.
- **Set healthy reference:** Captures 30 cycles from Box A (`REF`) to compute `ref[i]` and per-step limits `max(1.15, 1 + 3 * cv[i])`.
- **Use shape fallback mode / Switch to cross-cal mode:** Fallback mode (`shape`) normalizing each box by its geometric mean when both boxes cannot be calibrated empty (`shape mode, less sensitive`).
- **Reset calibration:** Clears saved `CAL-X` and `REF` data (confirmation prompt required).
- **Run continuity check / Box A & Box B Cont (`PASS`/`FAIL`):** Runs an electrical continuity check or toggles Box A / Box B electrical continuity status (clicking the `Electrical test: PASS/FAIL` badge on either verdict card also toggles it; a `FAIL` forces `NG: HOLD FOR INVESTIGATION`).
- **Sim: toggle NG** *(simulate mode only)*: Toggles Box B between clean/healthy and the simulated NG VOC pattern.
- **Theme selector:** Defaults to **Stage Dark Blue** (`#07122b` / `#0d1d42`) for stage projection, and includes all 19 selectable visual themes (`Skeuomorphism` through `Mid-century Modern`).

## Running Unit Tests

```bash
python3 -m unittest discover -s tests -v
```

## Known Limits

- Thresholds come from calibration data of **one OK part**. They must be validated across **5 to 10 different OK and NG parts** before making claims about general accuracy.
- **F1 to F6 are VOC response channels (sensor heater steps), not individual chemicals.** The system detects that a VOC fingerprint differs from healthy; it does not identify or quantify chemicals, and any listed process cause is a hypothesis that requires validation.
- Sensor drift and ambient room/humidity shifts (`> 8 %RH`) can affect readings; recalibrate whenever the setup or room changes.
- Optional future work: swap-sensor verification (swapping A and B) to prove the difference follows the part rather than the sensor, and a Wi-Fi/Bluetooth gateway in place of USB serial.
