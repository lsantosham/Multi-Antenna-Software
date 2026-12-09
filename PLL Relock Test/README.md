> **AI disclosure:** This firmware, the test script and this document were written with AI assistance (Claude, Anthropic). The firmware compiles cleanly with ESP-IDF v5.3.2. The script was tested end to end on a PC against a simulated pair of transceivers on virtual serial ports, in three modes (bursts never, always and sometimes re-lock the PLL), and gave the right verdict in each. **It ran on V1.1 hardware on 9 Dec 2026: both transmitting transceivers passed** (see [Results](#results-on-v11-9-dec-2026)). The thresholds are starting points; adjust them as more runs come in.

# PLL Relock Test: does transmitting disturb a transceiver's PLL phase?

Fourth bring-up step for Multi_Ant V1.1, and the first AoA step. It answers one question before any self-calibration work starts:

> When a transceiver transmits and then goes back to receiving, does its PLL keep the same phase?

Two-pass AoA self-calibration (see the *Multi_Ant AoA Self-Calibration Method* doc) has transceivers 1 and 2 briefly transmit so the others can measure their phase offsets. That only works if transmitting doesn't re-lock the PLL at a new random phase. ESPARGOS showed the phase changes after a chip reset or a channel change; nobody has published whether a TX→RX switch does the same on the ESP32-S3.

This is the **two-antenna version**: you only need antennas on two transceivers.

```mermaid
flowchart LR
    AP["External ESP32-S3<br/>CSI Testing/access_point<br/>(unchanged)"]
    subgraph Board["Multi_Ant V1.1"]
        DUT["Transceiver-2 (DUT)<br/>antenna A<br/>transmits a burst, then listens"]
        REF["Transceiver-3 (REF)<br/>antenna B<br/>only listens"]
    end
    PC["PC<br/>tools/relock_test.py"]
    AP -- "100 test packets/s, ch 6" --> DUT & REF
    DUT -. "burst frames<br/>(REF counts them)" .-> REF
    DUT -- "USB2" --> PC
    REF -- "USB4" --> PC
```

| Folder / file | Flash onto / run on | What it does |
|---|---|---|
| `../CSI Testing/access_point/` | external ESP32-S3 | The same test AP as before. Leave it as it is. |
| `transceiver/` | the DUT and the REF (same image on both) | CSI capture from `CSI Testing`, plus the test commands below. |
| `tools/relock_test.py` | your PC | Runs the whole test, logs it, prints the verdict and saves a plot. |
| `prebuilt/` | | Ready-to-flash image: channel 6, 2 dBm transmit power, no automatic channel search. |

The master and the SPI bus aren't used. Each transceiver talks to the PC over its own USB port, the same way as in `CSI Testing`.

## How it works

### The measurement

Every AP packet is received by both the DUT and the REF. For each packet the script multiplies the DUT's CSI by the conjugate of the REF's. The AP's own random phase and its frequency offset are the same in both, so they cancel. What's left, per subcarrier, is a straight line:

- **slope** = the two receivers' timing difference (changes from packet to packet; discarded)
- **intercept** = the **DUT's phase relative to the REF**, set by the two PLLs

That intercept, θ, should sit still as long as neither PLL re-locks. The REF never transmits, so if θ jumps, the DUT's PLL moved.

### The trials

| Trial | What the DUT does | Why |
|---|---|---|
| **burst** (×20) | Sends 10 raw frames 5 ms apart, then goes back to receiving | The thing being tested |
| **mark** (×20) | Waits exactly as long as a burst, but sends nothing | Control: how much θ wanders by itself |
| **hop** (×3) | Leaves for another channel for 50 ms and comes back | Control: a channel change is known to re-lock the PLL, so θ **must** jump. Proves the test can see a relock |
| **reset** (optional) | Restarts | Same as hop, using a chip reset |

Bursts and marks are run in random order, so slow drift affects both equally. For each trial the script averages θ over the second before and the second after (skipping 0.2 s next to the action), and reports the change.

### The verdict

| Verdict | Rule | Meaning |
|---|---|---|
| **NO RELOCK** | every burst within the threshold, and the hops did jump | Two-pass self-calibration is viable |
| **RELOCK** | at least half the bursts moved more than the threshold | Self-calibration won't work as planned: use an external beacon or a V1.2 reference path |
| **SOMETIMES RELOCKS** | 2 or more bursts moved, but fewer than half | Self-calibration would need a check after every pass |
| **INCONCLUSIVE** | too few packets, the controls too noisy (> 10° RMS), only one outlier, or the hops didn't jump | Fix what the report says and run again |

**Threshold** = 4 × the RMS change of the mark trials, but at least 3°.

**The REF also counts the DUT's burst frames** (`heard`). This proves the DUT really transmitted, rather than just reporting that it did.

### How the code fits together

```mermaid
flowchart TB
    subgraph FW["transceiver/main/main.c (same image on DUT and REF)"]
        CB["Wi-Fi callbacks<br/>promisc_cb: AP packet numbers + counts other boards' burst frames<br/>csi_cb: one CSI record per AP packet"]
        PT["process_task<br/>prints a CSI line per packet (raw on)<br/>+ a status line per second"]
        CON["console commands<br/>burst / mark / hop / heard / restart<br/>each prints one EVT line"]
        CB --> PT
    end
    subgraph PY["tools/relock_test.py"]
        P1["Port threads (DUT, REF)<br/>read lines, reconnect after a restart"]
        D["Data<br/>CSI by packet number, events"]
        SEQ["sequencer<br/>sends the trials, waits for each EVT"]
        AN["analyse<br/>θ per packet, before/after per trial, verdict"]
        OUT["report + plot + CSV log"]
        P1 --> D --> AN --> OUT
        SEQ --> P1
    end
    PT -- "CSI,... lines" --> P1
    CON -- "EVT,... lines" --> P1
```

**Firmware.** The capture code is the `CSI Testing` transceiver's, and it reuses `csi_stats.c` from that folder (keep the two folders together). Three changes matter for this test:

1. **Automatic channel search is off.** In `CSI Testing` a transceiver searches channels 1–13 if it loses the AP for 3 s. Every channel change re-locks the PLL, which would look like a failed burst. Here it stays on channel 6.
2. **Transmit power is 2 dBm** (the lowest the ESP32-S3 allows), so a burst doesn't overload the receiver 6 cm away.
3. **`burst` and `mark` share one function.** Their timing is identical, so the only difference between test and control is whether frames are sent.

Each test command prints one line for the PC:

```
EVT,<node>,<BURST|MARK|HOP>,<id>,<seq_before>,<seq_after>,<sent>,<failed>,<t_us>
```

`seq_before`/`seq_after` are the last AP packet numbers heard just before the action started and just after it ended. The script uses them to choose the before and after windows, so timing jitter on the USB link doesn't matter.

**Burst frames** are broadcast data frames from the DUT's own MAC, sent with `esp_wifi_80211_tx()`. Their payload starts with `PLLRLCK1`, which is how the REF recognises and counts them.

**Script.** One thread per serial port reads lines into a shared store keyed by AP packet number. If a port disappears (a restart), the thread reopens it and turns the CSI stream back on. The main thread sends the trials one at a time. It waits for each trial's `EVT` reply, waits for the after-window to fill, and prints that trial's result as it goes. At the end it analyses everything, prints the report and saves the plot. The log (`relock_<date>_<time>.csv`, same format as `CSI Testing` logs) holds every line from both ports plus the PC's own actions, so `--replay` gives exactly the same analysis later.

## Setup

1. **Antennas:** antenna A on **Transceiver-2** (DUT), antenna B on **Transceiver-3** (REF). Leave 1 and 4 bare. Fit 50 Ω terminators if you have them, otherwise leave them open.
2. **AP:** run the `CSI Testing` access point 1–3 m away with a clear line of sight. Keep people and objects still around the board during the run.
3. **Flash both transceivers** through their own USB connectors. **Remember: USB4 goes to Transceiver-3** (and USB3 to Transceiver-4).
   ```
   esptool.py --chip esp32s3 -p <T2_PORT> write_flash 0x0 prebuilt/transceiver_pll_relock_test_v1_merged.bin
   esptool.py --chip esp32s3 -p <T3_PORT> write_flash 0x0 prebuilt/transceiver_pll_relock_test_v1_merged.bin
   ```
   At boot each prints `=== Multi_Ant PLL relock test v1 ===`.

To build from source instead (ESP-IDF v5.3+):

```bash
cd "PLL Relock Test/transceiver" && idf.py set-target esp32s3 && idf.py -p <PORT> flash monitor
```

*Multi_Ant PLL relock test* in `idf.py menuconfig` has the transmit power and the channel-search option. The channel and AP rate are shared with `CSI Testing` (*Multi_Ant CSI test* menu).

## Running it

```bash
pip install -r tools/requirements.txt
python tools/relock_test.py --dut COM5 --ref COM7        # COM5 = Transceiver-2, COM7 = Transceiver-3
```

It takes about 2½ minutes. You'll see one line per trial:

```
trial   1/43: burst phase change    +0.4 deg  (spread 1.8) (sent 10, failed 0)
trial   2/43: mark  phase change    -0.2 deg  (spread 1.7)
...
trial  41/43: hop   phase change  -83.1 deg  (spread 1.9)
```

Then a full table, the verdict, and a plot saved next to the log.

| Option | Default | What it does |
|---|---|---|
| `--trials N` | 20 | Burst trials, and as many mark trials |
| `--hops N` | 3 | Channel-hop controls at the end |
| `--resets N` | 0 | Restart controls at the end (the DUT's USB port drops out and comes back each time) |
| `--frames N`, `--gap MS` | 10, 5 | Burst length |
| `--window S`, `--guard S` | 1.0, 0.2 | Seconds averaged before/after, and skipped next to the action |
| `--replay FILE` | | Re-analyse a saved log (try a different `--window` or `--min-thr`) |
| `--plot FILE`, `--no-show` | | Where to save the plot; don't open a window |
| `--verbose` | | Also print each transceiver's once-a-second status line |

**Then test receiver 1 too:** move antenna A from Transceiver-2 to Transceiver-1 and run again with `--dut <T1_PORT>`. The two-pass method uses both as transmitters.

**Run it more than once.** Also try once straight after power-up and once after 30 minutes of warm-up.

### Example output (synthetic data)

These two plots come from the simulated transceivers, not the board. They show what each result looks like.

| No relock: θ steps only at the hops/resets | Relock: θ jumps at every burst |
|---|---|
| ![no relock](docs/synthetic_no_relock.png) | ![relock](docs/synthetic_relock.png) |

**Top panel:** θ over time, with a coloured line at every trial. **Bottom panel:** each trial's phase change. The green band is the threshold.

On real hardware the dots will spread more than in these plots, and the threshold will be wider to match.

### Manual use

Every command also works from any serial terminal on the transceiver's USB port:

| Command | What it does |
|---|---|
| `raw on` / `raw off` | Stream every CSI capture as a CSV line |
| `burst <id> [frames] [gap_ms]` | Transmit, then go back to receiving |
| `mark <id> [frames] [gap_ms]` | Same timing, no transmission |
| `hop <id> [channel] [ms]` | Briefly change channel |
| `heard` | Burst frames received from other transceivers since boot |
| `channel <n>` | Fix the channel (`channel auto` turns the search back on; don't during a test) |
| `restart` | Reboot |
| `info` | Settings, including the transmit power in use |

## Results on V1.1 (9 Dec 2026)

**Verdict: NO RELOCK on both Transceiver-1 and Transceiver-2.** Transmitting and going back to receiving does not move either PLL's phase, so two-pass self-calibration is viable.

Setup: two-antenna variant, Transceiver-3 (MAC ending `0cf8`) as the reference in both runs, CSI Testing AP on channel 6, default settings (20 bursts + 20 marks + 3 hops). Logs and plots are in [`results/`](results/); `python tools/relock_test.py --replay results/<file>.csv` reproduces each analysis.

| | Transceiver-2 (`0c7c`) | Transceiver-1 (`0c8c`) |
|---|---|---|
| Log | `results/T2_relock_20261209_123008.csv` | `results/T1_relock_20261209_123834.csv` |
| Largest burst phase change | 9.0° | 1.4° |
| Burst mean / control (mark) mean | −0.5° / +0.3° | −0.4° / +0.25° |
| Control RMS → threshold | 3.5° → 14.2° | 1.1° → 4.4° |
| Channel hops that jumped (must) | 3/3 (−27° to +158°) | 3/3 (−169° to +170°) |
| Burst frames heard by the reference | 200/200 | 200/200 |
| RSSI, DUT / REF | −44 / −34 dBm | −43 / −40 dBm |
| CSI saturation | 0 % | 0 % |

| Transceiver-2 | Transceiver-1 |
|---|---|
| ![T2 result](results/T2_relock_20261209_123008.png) | ![T1 result](results/T1_relock_20261209_123834.png) |

**Notes from the review:**

- **Transceiver-2's run was noisier.** The phase wandered at around 35–47 s, during both bursts and marks, so it came from the surroundings (most likely movement), not the bursts. Its 14.2° threshold is therefore loose. A relock lands at a random phase, though, so 20 of them all landing within ±14° is effectively impossible. Re-run it with everything still if a tighter bound is wanted.
- **No small systematic shift from transmitting.** In the cleaner Transceiver-1 run, bursts moved the phase by −0.4° on average against +0.25° for the controls. That's well below the ~5° phase error budget for calibration.
- **Stray single packets** sit far from the main band in both runs. They don't affect the one-second averages. Transceiver-1 briefly reported 92–93 % reception and LLTF~HT around −11 dB (normally −23 dB) at about the same time. Worth watching, but not a PLL effect.
- **Transceiver-1's log starts with a ~1 s settling transient** (phase from about −80° to +115°) before the first trial. It didn't affect the result. Worth understanding before calibration relies on the first second after boot.
- **Not yet tested:** drift over a longer warm-up (runs were ~100 s just after start-up), and the restart control (the hops already show the test detects a relock).

## Troubleshooting

| Symptom | Likely cause / what to check |
|---|---|
| Stuck at `Waiting for CSI` | The AP isn't on channel 6, an antenna is missing, or a port still runs older firmware (it must print `PLL relock test` at boot). Check you have the right ports: USB4 is Transceiver-3. |
| `INCONCLUSIVE: the control already moves ... RMS` | Something is changing the channel during the run: people moving, a fan, the AP's cable. Keep everything still and move the AP closer. |
| `no hop/reset control showed a jump` | Either the setup can't see a relock (check the plot: θ should be steady between trials), or channel changes don't re-lock on this chip. Run `--resets 2` to check with restarts. |
| `the REF heard none of the DUT's burst frames` | The DUT's antenna isn't connected, or the REF's is. The firmware says the frames were sent, but they didn't reach the air. |
| `sent 0, failed 10` on every burst | `esp_wifi_80211_tx()` is refusing the frames. Send me the DUT's console output (`--verbose`). |
| `not enough packets around it` for some trials | One transceiver is missing packets. Check RSSI on both with `--verbose`. |
| θ drifts slowly between trials | Normal in small amounts (temperature). The before/after comparison only looks at 2.4 s, so slow drift barely affects it. |

## References

- ESPARGOS: [An Ultra Low-Cost, Realtime-Capable Multi-Antenna WiFi Channel Sounder](https://arxiv.org/html/2502.09405v1). The PLL phase changes after a reset or a channel change.
- [espressif/esp-csi](https://github.com/espressif/esp-csi): the esp-crab self-transmit/self-receive example on co-clocked ESP32-C5s.
- [ESP-IDF Wi-Fi vendor features: `esp_wifi_80211_tx()`](https://docs.espressif.com/projects/esp-idf/en/v5.3/esp32s3/api-guides/wifi.html#wi-fi-80211-packet-send): sending raw frames.
- [ESP-IDF Wi-Fi CSI guide](https://docs.espressif.com/projects/esp-idf/en/v5.3/esp32s3/api-guides/wifi.html#wi-fi-channel-state-information).
