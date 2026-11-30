> **AI disclosure:** This firmware, the monitor script and this document were written with AI assistance (Claude, Anthropic). Both firmware images compile cleanly with ESP-IDF v5.3.2, including with extra compiler warnings. The SPI link logic was stress-tested on a PC for 200,000 polls with injected bit errors, missed transactions, a transceiver reboot and a polling stall. The monitor script was tested on a synthetic master stream. **It has not run on real hardware yet.**

# CSI over SPI: all four transceivers through the master

Third bring-up step for Multi_Ant V1.1. It combines `SPI Testing` and `CSI Testing`:

- The four transceivers capture CSI from the same test access point as in `CSI Testing`.
- The master polls them over the main SPI bus.
- The PC connects only to the master (USB6).

```mermaid
flowchart LR
    AP["External ESP32-S3<br/>CSI Testing/access_point<br/>(unchanged)"]
    subgraph Board["Multi_Ant V1.1"]
        T1["Transceiver-1"]
        T2["Transceiver-2"]
        T3["Transceiver-3"]
        T4["Transceiver-4"]
        M["Master"]
        T1 & T2 & T3 & T4 -- "SPI bus 1<br/>polled, 10 MHz" --> M
    end
    PC["PC<br/>tools/master_monitor.py"]
    AP -- "100 test packets/s" --> T1 & T2 & T3 & T4
    M -- "USB6" --> PC
```

| Folder | Flash onto / run on | What it does |
|---|---|---|
| `../CSI Testing/access_point/` | external ESP32-S3 | The same test AP as before. Leave it as it is. |
| `transceiver/` | all four transceivers | CSI capture and once-a-second checks (same as `CSI Testing`). Buffers up to 64 records, serves them to the master over SPI, and resends anything the master missed. |
| `master/` | the master | Polls T1–T4 (CS1–CS4) 200 times per second each. Merges everything into one USB stream, or one status line per transceiver per second. |
| `tools/master_monitor.py` | your PC | Same plots as `csi_monitor.py`, from the master's port only. Also shows each transceiver's own verdict and SPI link health. |
| `common/csi_link/` | (shared) | The SPI frame format and resend logic, in plain C so it can be tested on a PC. |
| `prebuilt/` | | Ready-to-flash images: 10 MHz SPI, 1024-byte frames, channel 6. |

The transceiver build reuses `csi_stats.c` and the test-packet format from `CSI Testing`, so keep the two folders together.

## How the SPI link works

V1.1 has no "data ready" line, so the master polls. Every poll is one 1024-byte full-duplex frame:

```
master ──MOSI──► [ poll: "I have everything up to record N" ]
master ◄─MISO─── [ header | transceiver's latest checks | up to 3 CSI records starting at N ]
```

**Resend logic (go-back-N).** Each CSI capture gets a record number. A transceiver keeps a record until a later poll confirms it. If a reply is corrupted, the next poll still asks for record N, and the transceiver sends from N again. A bad SPI frame therefore costs a resend, not lost CSI.

**When records can be lost.** Only if the master stops polling for longer than the transceiver's 64-record buffer lasts (about 0.6 s at 100 CSI/s), or if the PC can't keep up with the master's USB output. Both are counted and shown as `drops`.

**Throughput.**

| | Rate |
|---|---|
| Needed | 100 CSI/s × 4 transceivers ≈ 110 kB/s of CSI |
| SPI capacity (200 polls/s × 3 records each) | up to 600 records/s per transceiver |
| SPI bus time | about 3.5 ms of every 5 ms polling round, at 10 MHz |
| USB stream to the PC | about 230 kB/s (CSI is sent as hex text) |

**PC stress test of the link logic** (200,000 polls, one transceiver, 0.6 s polling stall and a reboot included):

| Corruption injected | Result |
|---|---|
| none | every record delivered once, in order |
| 5 % of frames each way, 2 % missed | every record delivered once, in order; resends handled the errors |
| 30 % each way, 10 % missed | every record delivered once, in order |
| 50 % each way, 30 % missed | every record delivered once, in order. Some records were dropped while the buffer was full, and each drop was reported. |

The only gaps in any run were records lost during the deliberate stall or the reboot, and every one was reported as a drop.

## Setup

1. Keep the test AP from `CSI Testing` running.
2. Flash each transceiver through its own USB connector. **Remember: USB3 goes to Transceiver-4 and USB4 to Transceiver-3.**
   ```
   esptool.py --chip esp32s3 -p <PORT> write_flash 0x0 prebuilt/transceiver_csi_over_spi_v1_merged.bin
   ```
3. Flash the master through USB6:
   ```
   esptool.py --chip esp32s3 -p <MASTER_PORT> write_flash 0x0 prebuilt/master_csi_over_spi_v1_merged.bin
   ```
4. Unplug the transceivers' USB cables if you like. Only USB6 is needed now, as long as the board is powered.

To build from source instead (ESP-IDF v5.3+):

```bash
cd "CSI over SPI/transceiver" && idf.py set-target esp32s3 && idf.py -p <PORT> flash
cd "../master"                && idf.py set-target esp32s3 && idf.py -p <MASTER_PORT> flash monitor
```

**Settings in `idf.py menuconfig`:**
- *Multi_Ant master (CSI over SPI)*: the SPI clock at boot (10 MHz by default; keep it comfortably below the highest clean step from your SPI sweep) and polls per second.
- *Multi_Ant CSI over SPI link*: the frame length and SPI mode. These must be the same in the master and transceiver builds.

## Running it

### Master only (any serial terminal on USB6)

```
--- 42.0 s  SPI 10.00 MHz, polling 200 Hz ---
  T1  100 rec/s | CSI PASS rx 100.0% RSSI -41.0 null -24.3 LLTF~HT -19.8 | SPI bad 0 noreply 0 resends 0 drops 0+0
  T2  100 rec/s | CSI PASS ...
```

| Command | What it does |
|---|---|
| `stream on` / `stream off` | Switch to the machine-readable stream (the PC script does this for you). |
| `clock 20` | Change the SPI clock without reflashing (MHz). |
| `poll 100` | Polls per second per transceiver. |
| `status` | Print the status table now. |
| `info` | Settings and pin map. |
| `help` | List all commands. |

### PC

```bash
pip install -r tools/requirements.txt
python tools/master_monitor.py COM9 --log run1.csv        # COM9 = the master (USB6)
python tools/master_monitor.py --replay run1.csv           # look at a saved run later
```

![master_monitor on a synthetic run](docs/master_monitor_synthetic_example.png)

*Synthetic data: T3 set to 96 % reception, and T4 deliberately absent.*

**The plots** are the same as in `CSI Testing`: amplitude on top, phase with the slope removed underneath. Each title shows that transceiver's own verdict, coloured green, orange or red.

**The console report** shows, per transceiver:

| Field | What it is |
|---|---|
| CSI/s and rx % | as received through the master |
| own check | the transceiver's verdict from `CSI Testing`'s checks, relayed over SPI |
| SPI bad / noreply | corrupted or missing replies in the last report period |
| resend | how often the transceiver had to go back and resend |
| drops A+B | A = records lost because the transceiver's buffer filled; B = records lost because the master's USB output couldn't keep up |

The report also includes the packets-captured-by-all count and the exploratory common-phase spread from `CSI Testing`.

### Watching CSI change over time: `csi_timeline.py`

`tools/csi_timeline.py` draws a scrolling **waterfall** for each transceiver:

- **Waterfalls (one per transceiver):** x = time, y = subcarrier (−28…28), colour = amplitude |H|. A blank column is a packet that transceiver didn't receive.
- **Bottom panels:** RSSI and |H| at one chosen subcarrier, one line per transceiver.

The time axis comes from the AP's packet numbers, so all transceivers line up packet-for-packet. The script reads both log formats: the master stream (`CSX` lines) and the direct transceiver logs from `CSI Testing` (`CSI` lines).

```bash
python tools/csi_timeline.py COM9                                   # live, through the master (USB6)
python tools/csi_timeline.py COM5 COM6 --names T1 T3                # live, transceivers on CSI Testing firmware
python tools/csi_timeline.py --replay run1.csv --speed 4            # replay a log, scrolling, 4x real time
python tools/csi_timeline.py --replay run1.csv --whole              # whole log as one image (zoom/pan)
python tools/csi_timeline.py --replay run1.csv --whole --start 60 --end 120 --snapshot part.png
```

| Option | What it does |
|---|---|
| `--window 10` | Seconds shown while scrolling. |
| `--scale raw` | Plain amplitude (the default). |
| `--scale norm` | Divides each packet by its own mean. This removes the receiver's automatic gain changes, which in raw mode appear as alternating bright and dark columns, leaving only the channel's shape. Best for watching movement. |
| `--scale db` | Amplitude in decibels. |
| `--subcarrier 10` | Which subcarrier the bottom panel tracks. |
| `--smooth 10` | Moving average, in packets, for the two line panels. `1` turns it off. |

![Whole-run view of the CSI Testing log (T1 and T3, 10 minutes)](docs/csi_timeline_whole_example.png)

*Real data: the 10-minute `CSI Testing/run1.csv` run, shown with `--whole`.*

![Scrolling view of the CSI over SPI log, --scale norm](docs/csi_timeline_scrolling_example.png)

*Real data: the last 10 s of `CSI over SPI/run1.csv` with `--scale norm`. The many blank columns are packets lost on the master's USB output in that run. The SPI link itself was clean.*

### LEDs

| LED | Pattern | Meaning |
|---|---|---|
| Master DEBUG1 | fast flicker / 1 Hz blink | CSI records flowing / none |
| Master DEBUG2 | solid on | all 4 linked and PASS |
| | slow blink | a WARN, or fewer than 4 linked |
| | fast blink | a FAIL, or none linked |
| Transceiver DEBUG1 | fast flicker / 1 Hz blink | capturing CSI / no CSI |
| Transceiver DEBUG2 | off | polled and PASS |
| | solid on | WARN |
| | blinking | FAIL, or the master isn't polling |

## Suggested test sequence

1. **Baseline.** At 10 MHz the numbers should match what each transceiver reported on its own in `CSI Testing`: rx %, RSSI, null depth and LLTF~HT should all be about the same.
2. **Clean link.** In the report, `SPI bad`, `noreply`, `resend` and `drops` should all stay at 0 for a 10-minute run.
3. **Headroom.** Step the clock up with `clock 13.33`, `clock 20` and `clock 26.67`, and watch `SPI bad` and `resend`. Resends mean the link is correcting errors, so no CSI is lost yet. Run at least one step below where they start.
4. **Stall recovery.** Unplug and replug USB6 while it runs. CSI should resume within about a second, and `drops` shows anything lost meanwhile.

## Troubleshooting

| Symptom | Likely cause / what to check |
|---|---|
| `NO REPLY on CSn` | That transceiver is still running `CSI Testing` or `SPI Testing` firmware, or it isn't powered. Its own USB console prints `CSI over SPI` at boot. |
| `SPI bad` keeps rising | The clock is too high for the link. Lower it with `clock`. |
| `resend` rising, `SPI bad` at 0 | The transceiver is missing polls, i.e. it isn't re-armed in time. Lower `poll`, or raise the frame size. |
| drops `A` rising | The master isn't polling often enough for the CSI rate: raise `poll`. Or the link is losing too many frames. |
| drops `B` rising | The PC isn't reading fast enough. Close other serial monitors, and use `--no-plot` while logging. |
| `built as #n - CS lines swapped?` | The node number set in menuconfig doesn't match the CS line that transceiver answers on. |
| Plots fine but `own check` FAIL | It's a CSI problem, not an SPI problem. See the `CSI Testing` troubleshooting table. |

## References

- [ESP-IDF SPI Master](https://docs.espressif.com/projects/esp-idf/en/v5.3/esp32s3/api-reference/peripherals/spi_master.html) and [SPI Slave](https://docs.espressif.com/projects/esp-idf/en/v5.3/esp32s3/api-reference/peripherals/spi_slave.html) drivers
- [ESP-IDF Wi-Fi CSI guide](https://docs.espressif.com/projects/esp-idf/en/v5.3/esp32s3/api-guides/wifi.html#wi-fi-channel-state-information)
- [Go-back-N ARQ](https://en.wikipedia.org/wiki/Go-Back-N_ARQ): the resend scheme the link uses
