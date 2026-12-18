> **AI disclosure:** This firmware, the PC software and this document were written with AI assistance (Claude, Anthropic). Both firmware images compile with no warnings on ESP-IDF v5.3.2. The SPI protocol additions pass a C test on a PC. The PC software passes 17 tests against a simulated board that produces the master's exact byte stream. **None of it has run on V1.1 hardware yet**, and full verification needs four identical antennas. See [First run on hardware](#first-run-on-hardware) for what to check first.

# AoA v1: angle of arrival with two-pass self-calibration

This implements the approved *Multi_Ant Angle-of-Arrival Plan*:

- **Firmware:** the transceivers and master run the two-pass self-calibration, and stream CSI and calibration data to the PC.
- **PC software (`tools/aoa.py`):** turns that stream into angles. As the plan says, the maths is prototyped on the PC first and moves to the master once it's proven on hardware.

```mermaid
flowchart LR
    AP["Test AP<br/>(CSI Testing/access_point,<br/>unchanged)"]
    subgraph Board["Multi_Ant V1.1"]
        T["Transceivers T1-T4<br/>transceiver/<br/>capture CSI · send calibration bursts"]
        M["Master<br/>master/<br/>polls over SPI · runs the calibration sequence"]
        T -- "main SPI bus" --> M
    end
    PC["PC: tools/aoa.py<br/>match · clean · calibrate · MUSIC · smooth"]
    AP -- "100 packets/s, ch 6" --> T
    M -- "USB6, stream format 3" --> PC
```

| Folder / file | Runs on | What it is |
|---|---|---|
| `transceiver/` | all four transceivers (same image) | "CSI over SPI" v3 plus calibration bursts, and capture of the other transceivers' bursts |
| `master/` | master | "CSI over SPI" v3 plus the calibration sequencer and `E` event frames |
| `common/csi_link/` | both | SPI link protocol v4 (adds commands). `test/` has a PC test |
| `prebuilt/` | | Ready-to-flash images: channel 6, 2 dBm calibration power, channel search off |
| `tools/aoa.py` | PC | `reference`, `run`, `replay`, `simulate` |
| `tools/aoa/` | PC | The pipeline as a Python package (overview below) |
| `tools/array.json` | PC | Antenna positions. **Edit to match the real mount** |
| `tools/tests/` | PC | `python -m pytest tests -q` (about 15 s) |

## How it works

### Calibration (firmware)

Each receiver's PLL locks at a random phase on every boot. That offset is measured with real Wi-Fi frames and subtracted in software:

1. **The master starts a sequence.** This happens 3 s after all four transceivers are linked, 2 s after any of them restarts, every 120 s, or when you type `cal`.
2. **Pass A:** the master tells T1 to send 20 calibration frames. T1 sends them at 2 dBm and HT MCS0, 5 ms apart, the same settings that passed the PLL relock test. T2, T3 and T4 capture their CSI.
3. **Pass B:** the same with T2 sending, while T1, T3 and T4 listen.
4. **The master reports each step to the PC** as an event: start, pass done, finished. The calibration captures reach the PC as ordinary CSI records, flagged as calibration records.

**Protocol changes (link v4, `csi_link_protocol.h`):**

- The settings block that already rides in every poll gets a command: `cmd`, `cmd_id` and `cmd_arg`, in what used to be a reserved field.
- The master repeats the command in every poll until the transceiver's reply header shows it finished (`cmd_done`).
- Each `cmd_id` runs once, so repeats and SPI resends are harmless.
- Calibration records carry `CSIL_REC_CAL`, and their packet-number field holds `session << 16 | frame`.

### Angle (PC)

```mermaid
flowchart TB
    S["stream.py<br/>decode USB frames: records, events, link counters"]
    subgraph P["pipeline.py"]
        MA["match AP packets by number<br/>across the receivers"]
        CL["dsp.clean: remove each receiver's timing slope,<br/>normalise power"]
        CO["subtract the calibration phases w"]
        ES["every 20 packets: covariance,<br/>Bartlett + MUSIC scan, coherence"]
        SM["smooth: mean of the last 5 good windows"]
        CA["calibration records, grouped by session"]
        SO["calibration.solve: w = d + K"]
        MA --> CL --> CO --> ES --> SM
        CA --> SO --> CO
    end
    S --> MA
    S --> CA
    S -. "SEQ_DONE event" .-> SO
    S -. "a transceiver restarted" .-> X["calibration invalid<br/>until the next one"]
```

**The calibration maths (`calibration.py`).** Phases are measured relative to T3, which never transmits.

| Symbol | Meaning |
|---|---|
| **w<sub>m</sub>** | What we need: receiver *m*'s offset. Its PLL phase, new every boot, plus its fixed RF path |
| **d<sub>t,m</sub>** | What a pass measures: receiver *m* relative to T3 while transceiver *t* sends. The transmitter's own phase cancels. It equals w<sub>m</sub> plus a fixed antenna-to-antenna coupling term |
| **K<sub>t,m</sub> = w<sub>m</sub> − d<sub>t,m</sub>** | Fixed while the antennas and cables stay put. Measured **once** by `aoa.py reference` and saved in `aoa_constants.json` |

After that, every boot uses **w<sub>m</sub> = d<sub>t,m</sub> + K<sub>t,m</sub>**. T4 is measured in both passes, and the two answers should agree. The log reports how closely they do, which is a free health check.

| Module | What it does |
|---|---|
| `stream.py` | COBS frame decoding (same framing as CSI over SPI, plus `E` events), `.bin` log read/write |
| `geometry.py` | Antenna positions, steering vectors, angle convention, `mirror` switch |
| `dsp.py` | CSI bytes to complex values, timing-slope removal (no phase unwrapping needed), covariance, Bartlett, MUSIC, peak refinement, coherence |
| `calibration.py` | Pass measurements, reference measurement, constants file, solver |
| `pipeline.py` | Packet matching, calibration bookkeeping, windows of 20 packets, smoothing |
| `sim.py` | Simulated board (see [Testing](#testing)) |

**Reading the output:**

- **Angle:** 0° is straight ahead, and angles are positive towards T4's side.
- **Coherence:** the share of signal power in one plane wave. 1.0 means a single clean path; low values mean multipath or a weak signal. Windows below 0.5 aren't used for the smoothed angle.
- **Rate:** about 5 estimates per second.

## Setup

1. **Flash.** Flash `prebuilt/transceiver_aoa_v1_merged.bin` onto all four transceivers (USB1–USB4; remember USB4 goes to Transceiver-3), and `prebuilt/master_aoa_v1_merged.bin` onto the master (USB6). Use `esptool.py --chip esp32s3 -p <PORT> write_flash 0x0 <file>`. The test AP keeps its `CSI Testing` firmware.
2. **Antennas.** Mount the antennas rigidly and enter their positions in `tools/array.json`, in cm. The default is a 1×4 line at 6.15 cm (λ/2 on channel 6), left to right T1–T4. Along a straight line, neighbours must be no more than 6.15 cm apart. Farther apart, some angles show a false peak as strong as the real one. A 2×2 square covers the full 360°, but only with sides of about 5 cm (0.4 λ) or less. At exactly 6.15 cm, front and back look identical near the square's axes. The antennas mounted straight on the V1.1 board's SMA connectors form a 9.0 × 3.0 cm rectangle. That's too wide: angles are only unambiguous within about ±20° of straight ahead.
3. **Install:** `pip install -r tools/requirements.txt`.
4. **Measure the constants once.** Put the AP straight in front of the array (0°), at least 2 m away, with clear line of sight, and keep everything still. Then run:
   ```
   python tools/aoa.py reference --port <master port> --angle 0
   ```
   This writes `tools/aoa_constants.json` and prints each receiver's measurement with its spread. Repeat it whenever the antennas, cables or mount change.
5. **Run:**
   ```
   python tools/aoa.py run --port <master port> --plot
   ```
   Every run saves a `.bin` log. `python tools/aoa.py replay <log>.bin --plot` re-analyses it, and `--csv` writes every estimate to a file.

**Master console commands** (with the PC script closed) for checking the calibration by hand:

- `cal` runs a sequence now.
- `cal status` shows how many sequences have run and how the last one ended.
- `cal every <s>` changes the repeat period.

Each transceiver's own console prints `cal heard … sent …` once a second, and `caltx` sends a burst by hand.

### With only two antennas (today's bench)

Fit antennas on T2 and T3 and set `array.json` to those two elements, for example `"T2": [0, 0], "T3": [6.15, 0]`. The passes can't calibrate this setup, because T1 has no antenna. Instead, use the corrections measured by `reference` directly:

```
python tools/aoa.py reference --port <port> --angle 0
python tools/aoa.py run --port <port> --direct --method bartlett
```

This is valid only until a transceiver restarts. The pipeline says so when it happens. It's enough to try the whole chain on real hardware before the four antennas exist.

## First run on hardware

These are assumptions the simulation can't check. They're listed in the order to test them:

1. **Calibration frames produce CSI.** Run `cal` on the master and watch a listening transceiver's console: `cal heard` should go up by about 20 per pass. The frames are broadcast data frames at HT MCS0 from `esp_wifi_80211_tx()`. The PLL relock test proved they reach the other transceivers, but not that they produce CSI. If `cal heard` stays at 0, send me the consoles.
2. **Calibration frames don't saturate.** The receivers are about 6 cm apart, even at 2 dBm. In `reference`, the pass spreads should be a few degrees. Large spreads suggest overload: try `scale` on the master, or more distance between the antennas.
3. **The angle sign.** Whether the ESP32-S3's CSI phase is H or its conjugate isn't documented, and calibrating at 0° can't reveal it. Put the AP on **T4's side** (for example at +30°): the angle must read **positive**. If it reads negative, set `"mirror": true` in `array.json`. You don't need to repeat `reference`.
4. **The T4 consistency figure.** "T4 passes agree within X deg" in the log should be a few degrees. A large value means the passes or the constants are off.
5. **Then the accuracy tests from the plan:** the turntable sweep, and self-calibration compared against a cabled 4-way splitter.

## Testing

`tools/aoa/sim.py` is a simulated board, built from the physics rather than from the solver's assumptions. It models:

- a random PLL phase for each receiver at each boot, and fixed RF-path phases;
- near-field coupling between the antennas, with a fixed reflection;
- a plane wave from the target, plus an optional wall reflection;
- a different packet-timing offset for each receiver on every packet;
- noise, the chip's power-of-two int8 scaling, and lost packets;
- the master's exact byte stream, written as a `.bin` log.

`python -m pytest tests -q` covers:

| Test | Result |
|---|---|
| Reference measurement vs the simulator's true phase offsets | within 1° |
| Constants from one boot, angles from a new boot (−60° to +60°) | within 0.5° |
| Same with 8 dB SNR | RMS < 2°, < 3° within ±45° |
| Wall reflection at −35°, 40 % of the direct path's amplitude | biased up to ~7° at the edges (the plan expects 5–20° indoors) |
| Transceiver restart mid-run | estimates marked uncalibrated until the master's automatic recalibration, then correct again |
| Old calibration kept after a restart | wrong by several times the calibrated error (why restarts are handled) |
| `mirror` switch | flips the sign |
| Two-antenna bench mode (`--direct`) | within 1° |
| Firmware link commands (C, compiled with gcc) | pass |

Not modelled: antenna patterns that differ with angle, AGC phase effects, and temperature drift. The hardware tests will show those.

![simulated sweep with a reflection](docs/simulated_sweep_reflection.png)

*Simulated data:* the target steps from −60° to +60° in 20° steps. A wall reflection at −35° biases the readings by up to about 7° at the ends.

To try it without hardware:

```
cd tools
python aoa.py simulate --scenario reference --out sim_ref.bin
python aoa.py reference --replay sim_ref.bin --angle 0 --constants sim_constants.json
python aoa.py simulate --scenario sweep --out sim_sweep.bin --snr 12 --reflection 0.4
python aoa.py replay sim_sweep.bin --constants sim_constants.json --plot sweep.png
```

## Not in this version

- **Running the maths on the master,** and the display on the secondary SPI bus. Both come after the PC version is proven on hardware.
- **Two transmitters at once.** MUSIC is set up for a single source.
- **Elevation.** That needs a 2-D array with height.

## References

- *Multi_Ant Angle-of-Arrival Plan* (approved): pipeline, two-pass method, expected accuracy.
- [`PLL Relock Test/`](../PLL%20Relock%20Test/): the result this method depends on.
- ESPARGOS: [An Ultra Low-Cost, Realtime-Capable Multi-Antenna WiFi Channel Sounder](https://arxiv.org/html/2502.09405v1).
- [ESP-IDF Wi-Fi guide (ESP32-S3)](https://docs.espressif.com/projects/esp-idf/en/v5.3/esp32s3/api-guides/wifi.html): CSI, `esp_wifi_80211_tx()`, `esp_wifi_config_80211_tx_rate()`.
- R. Schmidt, "Multiple emitter location and signal parameter estimation", *IEEE Trans. Antennas Propag.*, 1986: MUSIC.
