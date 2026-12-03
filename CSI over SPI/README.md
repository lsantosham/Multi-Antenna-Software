> **AI disclosure:** This firmware, the monitor script and this document were written with AI assistance (Claude, Anthropic). Both firmware images compile cleanly with ESP-IDF v5.3.2, including with extra compiler warnings. The SPI link logic was stress-tested on a PC for 200,000 polls with injected bit errors, missed transactions, a transceiver reboot and a polling stall. v1 then ran on V1.1 hardware (`run1.csv`). **v2 (the binary USB stream) has only been tested on a PC so far:** the firmware's own framing code was compiled on a PC and decoded by the Python tools with random byte corruption, and both tools were run on `run1.csv` re-encoded in the new format and through a simulated serial port. It builds against the ESP-IDF v6.1 APIs it uses, but was compiled with v5.3.2.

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

| Folder / file | Flash onto / run on | What it does |
|---|---|---|
| `../CSI Testing/access_point/` | external ESP32-S3 | The same test AP as before. Leave it as it is. |
| `transceiver/` | all four transceivers | CSI capture and once-a-second checks (same as `CSI Testing`). Buffers up to 64 records, serves them to the master over SPI, and resends anything the master missed. |
| `master/` | the master | Polls T1–T4 (CS1–CS4) 200 times per second each. Merges everything into one binary USB stream, or one status line per transceiver per second. |
| `tools/master_monitor.py` | your PC | Same plots as `csi_monitor.py`, from the master's port only. Also shows each transceiver's own verdict, SPI link health and USB load. |
| `tools/csi_timeline.py` | your PC | Scrolling waterfall of each transceiver's CSI over time. |
| `tools/csi_stream.py` | (used by both tools) | Decodes the master's binary stream; reads and writes logs. Keep it next to the two tools. |
| `common/csi_link/` | (shared) | The SPI frame format and resend logic, in plain C so it can be tested on a PC. |
| `prebuilt/` | | Ready-to-flash images: 10 MHz SPI, 1024-byte frames, channel 6. Master v2 (binary stream), transceiver v1 (unchanged). |

The transceiver build reuses `csi_stats.c` and the test-packet format from `CSI Testing`, so keep the two folders together.

## How the SPI link works

V1.1 has no "data ready" line, so the master polls. Every poll is one 1024-byte full-duplex frame:

```
master ──MOSI──► [ poll: "I have everything up to record N" ]
master ◄─MISO─── [ header | transceiver's latest checks | up to 3 CSI records starting at N ]
```

**Resend logic (go-back-N).** Each CSI capture gets a record number. A transceiver keeps a record until a later poll confirms it. If a reply is corrupted, the next poll still asks for record N, and the transceiver sends from N again. A bad SPI frame therefore costs a resend, not lost CSI.

**When records can be lost.** Only if the master stops polling for longer than the transceiver's 64-record buffer lasts (about 0.6 s at 100 CSI/s), or if the master's USB output can't keep up. Both are counted and shown as `drops`.

**Throughput.**

| | Rate |
|---|---|
| Needed | 100 CSI/s × 4 transceivers ≈ 110 kB/s of CSI |
| SPI capacity (200 polls/s × 3 records each) | up to 600 records/s per transceiver |
| SPI bus time | about 3.5 ms of every 5 ms polling round, at 10 MHz |
| USB stream to the PC, v1 (hex text) | about 230 kB/s needed. Only ~120 kB/s got through in `run1.csv`, so about half the CSI was lost. |
| USB stream to the PC, v2 (binary, HT-LTF only) | about 63 kB/s needed. See below. |

## Getting the CSI to the PC: the binary stream (v2)

In `run1.csv`, the SPI link delivered everything, but the master's USB port only carried about 120 kB/s of the ~230 kB/s of hex text. The master's queue filled and about half the records never reached the PC (`drops 0+N`). v2 fixes this in firmware only, with three changes:

1. **Binary instead of hex text.** Hex doubles every byte and adds a ~70-character text header.
2. **HT-LTF only.** Each HT20 capture holds two estimates of the same channel: the LLTF (52 subcarriers) and the HT-LTF (56 subcarriers). The plots and logs only use the HT-LTF. The LLTF~HT agreement check still runs on each transceiver and still arrives in its once-a-second status. `csi full` sends both if you ever want the LLTF.
3. **A bigger USB buffer.** The stock ESP-IDF console installs the USB driver with a 256-byte transmit buffer. The master now installs it with 16 KB and runs its own small command reader.

```
per CSI record              bytes on the wire   × 400 records/s
v1  hex text line                 ~580            ~230 kB/s   ✗ (link carried ~120)
v2  binary, HT-LTF only            156             ~63 kB/s   ✓ (about 2× headroom)
v2  binary, `csi full`             284            ~114 kB/s   ~ (no headroom; avoid)
```

**Frame format** (details in `master/main/stream_frame.h`):

```
 0x00 | COBS(  type | T# | payload | CRC-32  ) | 0x00
  │       │      │    │       │         │           │
  │       │      │    │       │         │           └ end marker
  │       │      │    │       │         └ catches any corrupted frame
  │       │      │    │       └ 'R': layout + record header + 128 HT-LTF bytes
  │       │      │    │         'S': the transceiver's status   'L': SPI link counters
  │       │      │    │         'M': the master's USB numbers (once a second)
  │       │      │    └ transceiver 0-3 (T1-T4)
  │       │      └ frame type
  │       └ removes every 0x00 byte from inside the frame
  └ start marker
```

[COBS (Consistent Overhead Byte Stuffing)](https://en.wikipedia.org/wiki/Consistent_Overhead_Byte_Stuffing) costs one extra byte per frame. It means 0x00 only ever marks a frame boundary. After a corrupted or dropped byte, the PC throws away that one frame and picks up again at the next 0x00. Console text (command replies) never contains 0x00, so it can share the port.

`csi_stream.py` turns each frame back into the same text lines as before (`CSH` for HT-LTF-only records, plus `STAT`/`LINK`). Both tools therefore read old CSV logs, new binary logs and live streams alike. An older master that still sends text also works, and the report tells you to reflash it.

**PC test of v2:**

| Test | Result |
|---|---|
| 4,000 frames from the firmware's own `stream_frame.c` (compiled on a PC), decoded in Python, read in pieces of 1 byte to 4 kB | every field identical |
| Same stream with 150 random byte flips, deletions and insertions | 139 frames rejected, **0 wrong frames accepted**, the rest decoded in order |
| Joining partway through a frame | picks up at the next frame |
| Python decoding speed | ~110,000 frames/s (needs ~420) |
| `run1.csv` re-encoded as a v2 binary log | both tools give identical reports and pixel-identical plots to the original CSV |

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
2. Flash each transceiver through its own USB connector (not needed again if they already run v1: v2 only changes the master). **Remember: USB3 goes to Transceiver-4 and USB4 to Transceiver-3.**
   ```
   esptool.py --chip esp32s3 -p <PORT> write_flash 0x0 prebuilt/transceiver_csi_over_spi_v1_merged.bin
   ```
3. Flash the master through USB6:
   ```
   esptool.py --chip esp32s3 -p <MASTER_PORT> write_flash 0x0 prebuilt/master_csi_over_spi_v2_merged.bin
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
| `stream on` / `stream off` | Switch to the binary stream (the PC scripts do this for you, and switch it off when they close). |
| `stream text` | The old v1 hex text lines instead, if you want to read the stream by eye. |
| `csi ht` / `csi full` | Binary records carry the HT-LTF only (default) or the whole CSI buffer. |
| `clock 20` | Change the SPI clock without reflashing (MHz). |
| `poll 100` | Polls per second per transceiver. |
| `status` | Print the status table now. |
| `info` | Settings and pin map. |
| `help` | List all commands. |

### PC

```bash
pip install -r tools/requirements.txt
python tools/master_monitor.py COM9 --log run2.bin        # COM9 = the master (USB6)
python tools/master_monitor.py --replay run2.bin           # look at a saved run later
python tools/master_monitor.py --replay run2.bin --log run2.csv   # convert to text, e.g. for a spreadsheet
```

**Logs:** `--log NAME.bin` saves the raw bytes from the port with PC timestamps. It is lossless and about a third the size of the CSV. `--log NAME.csv` writes one text line per row, as before. Every tool can replay both formats, plus the old v1 CSVs.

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

A **USB line** shows the load on the master's USB link:

```
  USB master -> PC:   62.8 kB/s, 412 frames/s (format 2, HT-LTF only) | master queue peak 3/48, USB buffer full 0 since boot | PC got 62.9 kB/s, bad frames +0
```

- **kB/s, frames/s:** what the master handed to USB in the last second.
- **master queue peak:** the most records waiting at once. If it nears 48, records are about to drop.
- **USB buffer full:** frames the master had to drop because the PC wasn't reading.
- **PC got / bad frames:** what actually arrived, and how many frames failed their CRC.

The report also includes the packets-captured-by-all count and the exploratory common-phase spread from `CSI Testing`.

### Watching CSI change over time: `csi_timeline.py`

`tools/csi_timeline.py` draws a scrolling **waterfall** for each transceiver:

- **Waterfalls (one per transceiver):** x = time, y = subcarrier (−28…28), colour = amplitude |H|. A blank column is a packet that transceiver didn't receive.
- **Bottom panels:** RSSI and |H| at one chosen subcarrier, one line per transceiver.

The time axis comes from the AP's packet numbers, so all transceivers line up packet-for-packet. The script reads every log format: the master's binary stream and `.bin` logs, v1 CSV logs (`CSX` lines), and the direct transceiver logs from `CSI Testing` (`CSI` lines).

```bash
python tools/csi_timeline.py COM9                                   # live, through the master (USB6)
python tools/csi_timeline.py COM9 --log run2.bin                    # live, and save the stream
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
4. **USB headroom (v2).** With all four transceivers at 100 CSI/s, the USB line should show about 63 kB/s, `PC got` the same, `drops B` at 0 and a small queue peak. For a stress test, try `csi full` (~114 kB/s). If that still runs clean, your PC and cable have plenty of margin.
5. **Stall recovery.** Unplug and replug USB6 while it runs. CSI should resume within about a second, and `drops` shows anything lost meanwhile.

## Troubleshooting

| Symptom | Likely cause / what to check |
|---|---|
| `NO REPLY on CSn` | That transceiver is still running `CSI Testing` or `SPI Testing` firmware, or it isn't powered. Its own USB console prints `CSI over SPI` at boot. |
| `SPI bad` keeps rising | The clock is too high for the link. Lower it with `clock`. |
| `resend` rising, `SPI bad` at 0 | The transceiver is missing polls, i.e. it isn't re-armed in time. Lower `poll`, or raise the frame size. |
| drops `A` rising | The master isn't polling often enough for the CSI rate: raise `poll`. Or the link is losing too many frames. |
| drops `B` rising | The PC isn't reading fast enough. Check the USB line: if `USB buffer full` rises, the PC is the bottleneck. Close other serial monitors, use `--no-plot` while logging, and make sure `csi ht` is set. If `master queue peak` sits near 48 but the buffer never fills, tell me: the master's output task is the limit. |
| Report says `text stream (master has older firmware)` | The master still runs v1. Flash `prebuilt/master_csi_over_spi_v2_merged.bin`. |
| `bad frames` above 0 | Bytes corrupted between the master and the PC. Those frames are skipped, and nothing else is affected. If it keeps rising, try another cable or USB port. |
| `built as #n - CS lines swapped?` | The node number set in menuconfig doesn't match the CS line that transceiver answers on. |
| Plots fine but `own check` FAIL | It's a CSI problem, not an SPI problem. See the `CSI Testing` troubleshooting table. |

## References

- [ESP-IDF SPI Master](https://docs.espressif.com/projects/esp-idf/en/v5.3/esp32s3/api-reference/peripherals/spi_master.html) and [SPI Slave](https://docs.espressif.com/projects/esp-idf/en/v5.3/esp32s3/api-reference/peripherals/spi_slave.html) drivers
- [ESP-IDF Wi-Fi CSI guide](https://docs.espressif.com/projects/esp-idf/en/v5.3/esp32s3/api-guides/wifi.html#wi-fi-channel-state-information)
- [Go-back-N ARQ](https://en.wikipedia.org/wiki/Go-Back-N_ARQ): the resend scheme the link uses
- [Consistent Overhead Byte Stuffing](https://en.wikipedia.org/wiki/Consistent_Overhead_Byte_Stuffing): how the binary stream marks frame boundaries
- [ESP-IDF USB Serial/JTAG controller console](https://docs.espressif.com/projects/esp-idf/en/v6.0.2/esp32s3/api-guides/usb-serial-jtag-console.html): the USB port the master streams over
