# FYRP 2 climate chamber firmware

Arduino firmware and PC logging software for a small climate chamber used to study
temperature and humidity drift in a four-sensor MOS gas-sensor array (Figaro TGS2600,
TGS2602, TGS2620 and TGS2611). Built for the ENG40008 final-year research project (FYRP 2).

An **Arduino Mega 2560** steps the chamber through a list of temperature and relative
humidity (RH) conditions. An **Arduino Uno** logs the four MOS sensors and regulates their
heater voltage. A Python script on the PC records both boards against one clock and merges
them into a single CSV file.

![System overview](docs/flowcharts/system_overview.png)

## Repository layout

```
Stage1_fixed_heater/
  stage1_chamber_mega/     Mega: chamber controller, fixed recording time per condition
  stage1_mos_uno/          Uno: MOS logger, sensor heater held at 4.5 V
Stage2_stepped_heater/
  stage2_chamber_mega/     Mega: as Stage 1, recording ends after the PC's heater sweep
  stage2_mos_uno/          Uno: as Stage 1, heater voltage set over serial (4.0-5.0 V)
PC_software/
  run_logger.py            logs both boards, steps the heater (Stage 2), writes merged.csv
  requirements.txt
  optional_mqtt_bridge/    optional MQTT bridge and web dashboard for remote watching
docs/
  Firmware_Run_Instructions.docx / .pdf   full set-up and run instructions
  flowcharts/              flowcharts of each program
```

Stage 1 holds the MOS heater at a fixed 4.5 V. Stage 2 steps it from 4.0 V to 5.0 V in
0.1 V steps at every chamber condition.

## Requirements

| Item | Version |
|---|---|
| Arduino IDE 2 or `arduino-cli`, core **Arduino AVR Boards** | `arduino:avr` |
| Library **Sensirion I2C SHT3x** (installs **Sensirion Core**) | Mega sketches only |
| Python | 3.10 or later |
| Python packages | `pyserial`, `pandas` (see `PC_software/requirements.txt`) |

Hardware: Arduino Mega 2560 with an SHT85 sensor (I2C), heater relay (pin 5), humidifier
button relay (pin 7) and humidifier power relay (pin 9); Arduino Uno with the four TGS
sensors on A0-A3, heater voltage on A4, SPI digital potentiometers (chip selects 4-7 for the
load resistors, 9 for the heater) and a calibration switch on pin 2.

## Quick start

1. Open each sketch, edit the **USER SETTINGS** block at the top, and upload the Mega and
   Uno sketches of the same stage.
2. Install the Python requirements and set `STEPPED_HEATER` at the top of
   `run_logger.py` (`False` for Stage 1, `True` for Stage 2):

   ```
   cd PC_software
   python -m venv .venv
   .venv\Scripts\pip install -r requirements.txt
   .venv\Scripts\python run_logger.py
   ```

3. Press **Ctrl+C** to stop. The run is saved in `PC_software/runs/<start time>/`
   (`mega_raw.txt`, `uno_raw.txt`, `events.txt`, `merged.csv`). To merge a run again:

   ```
   .venv\Scripts\python run_logger.py --merge runs\<folder>
   ```

With `arduino-cli`:

```
arduino-cli core install arduino:avr
arduino-cli lib install "Sensirion I2C SHT3x"
arduino-cli compile --fqbn arduino:avr:mega Stage1_fixed_heater/stage1_chamber_mega
arduino-cli upload  --fqbn arduino:avr:mega -p COM5 Stage1_fixed_heater/stage1_chamber_mega
```

## Settings

Every value a user normally changes is a constant at the top of its file:

| File | Main settings |
|---|---|
| `*_chamber_mega.ino` | condition list `COND_T[]` / `COND_RH[]`, `START_COND`, recording and settling times, heater PI gains, safety limits |
| `*_mos_uno.ino` | heater voltage, load potentiometer codes `FIXED_TGS2600` ... `FIXED_TGS2611` |
| `run_logger.py` | `STEPPED_HEATER`, `HEATER_VOLTS`, `READINGS_PER_STEP`, serial ports |

## Output

`merged.csv` has one row per MOS reading (about 1 Hz) with the nearest chamber reading:
`t_sec, pc_time, Temp, RH, DewPt, heater_duty, T_set, RH_set, MOS1-MOS4, heater_V,
heater_V_set, ...`. MOS1-MOS4 are the TGS2600, TGS2602, TGS2620 and TGS2611 output voltages.

## Safety

- Never upload to or reset the Mega during a run: it restarts the condition list.
- Keep `T_ABS_MAX` (60 °C) and the humidity limits; the heater is forced off on any sensor error.
- Check the chamber for water before resuming (`r`) after a humidity-failsafe pause.

## Provenance

The sketches are the last revisions used to record the project data, with their settings
gathered into one block: Stage 1 from `chamber_50c` and `mos_uno` (sessions F8-F10), Stage 2
from `chamber_vsweep_r5` and `mos_vsweep` (session M1). Sessions M2-M5 and the matched
clean-air runs B1-B5 were recorded with lab-laptop firmware (`chamber_3day` v4, `mos_ramp` v1)
that is not in this repository.

## Licence

MIT, see [LICENSE](LICENSE). `PC_software/optional_mqtt_bridge/dashboard/vendor/` contains
MQTT.js under its own MIT licence.
