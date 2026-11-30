> **AI disclosure:** This firmware, the monitor script and this document were written with AI assistance (Claude, Anthropic). The firmware compiles cleanly with ESP-IDF v5.3.2. The CSI quality checks were unit-tested on synthetic CSI, and the monitor script was tested on a synthetic four-transceiver log. **Nothing here has run on real hardware yet**, and the pass/fail thresholds are starting points to tune once you have real data.

# CSI Testing: does each transceiver receive CSI accurately?

Second bring-up step for Multi_Ant V1.1, after `SPI Testing`. An external ESP32-S3 acts as the access point. The four transceivers each capture CSI from the AP's packets and check it on the spot. A PC script can show all four side by side.

```mermaid
flowchart LR
    AP["External ESP32-S3<br/>access_point/<br/>SoftAP + 100 numbered<br/>test packets/s"]
    subgraph Board["Multi_Ant V1.1"]
        T1["Transceiver-1<br/>transceiver/"]
        T2["Transceiver-2"]
        T3["Transceiver-3"]
        T4["Transceiver-4"]
    end
    PC["PC<br/>tools/csi_monitor.py"]
    AP -- "ESP-NOW broadcast<br/>HT20 MCS0, ch 6" --> T1 & T2 & T3 & T4
    T1 -- "USB1" --> PC
    T2 -- "USB2" --> PC
    T3 -- "USB4" --> PC
    T4 -- "USB3" --> PC
```

| Folder | Flash onto / run on | What it does |
|---|---|---|
| `access_point/` | your separate ESP32-S3 dev board | Open SoftAP `MultiAnt-CSI-AP` on channel 6. Sends 100 numbered test packets per second. |
| `transceiver/` | all four transceivers | Captures CSI from those packets, checks it, and prints one result line per second. |
| `tools/csi_monitor.py` | your PC | Live plot of all four transceivers, packet matching across them, and logging. |
| `common/` | (shared) | Test packet format. Channel and packet rate are set in menuconfig. |
| `prebuilt/` | | Ready-to-flash images: channel 6, 100 packets/s. |

The master and the SPI bus aren't used in this test. Each transceiver reports over its own USB port, so a fault shows up in the RF/CSI path only, not in the SPI link.

## Why the AP sends test packets

CSI is measured on each received OFDM packet. The AP's own beacons are sent at 1 Mb/s (802.11b) and produce no CSI on the ESP32-S3. So the AP also broadcasts its own packets:

- **Fixed rate:** 100 per second by default, matching your 100 CSI frames/s target.
- **Fixed format:** HT20 at MCS0, so every packet carries both an LLTF and an HT-LTF.
- **Fixed sender:** MAC `1a:00:4d:41:4e:54`, so the transceivers can ignore every other device on the channel.
- **Numbered:** each packet carries a 32-bit sequence number. Every transceiver knows exactly which packets it missed, and CSI from different transceivers can be matched packet-for-packet.

This follows the same approach as Espressif's own [esp-csi](https://github.com/espressif/esp-csi) `csi_send`/`csi_recv` examples. The transceivers listen in sniffer (promiscuous) mode, so they don't need to join the AP.

## What "accurate" is checked against

Each transceiver checks the following every second, using only that second's packets:

| Check | What it means | Pass (starting point) |
|---|---|---|
| **rx %** | Share of the AP's packets that produced CSI on this transceiver. | ≥ 95 % (below 80 % fails) |
| **fmt** | CSI is in the expected format: HT, 20 MHz, no STBC, 256 bytes (LLTF + HT-LTF). | ≥ 99 % |
| **null** | Average power on the DC and guard-band subcarriers, relative to the used ones. A real channel estimate has a deep null there; noise or a broken receive chain doesn't. Doesn't depend on the room. | ≤ −10 dB (above −5 dB fails) |
| **LLTF~HT** | Difference between the amplitude shapes of the packet's two training fields. They measure the same channel in the same packet, so a healthy receiver makes them match. Doesn't depend on the room. | ≤ −10 dB (above −5 dB fails) |
| **sat** | Share of CSI values pinned at ±127/−128 (clipping). | ≤ 1 % |
| **RSSI** | Signal strength. Very strong signals can overload the receiver; weak ones get noisy. | −80 to −25 dBm |
| **ampCV** | How much each subcarrier's amplitude varies between packets. Informational: it's small when nothing in the room moves. | (not graded) |

On synthetic data, a clean channel measured about −28 dB for null and −27 dB for LLTF~HT. Pure noise measured about 0 dB on both.

## Setup

1. Screw antennas onto all four transceiver SMA connectors (J2).
2. Put the AP dev board 1–3 m away, with a clear line of sight to start with.
3. Flash the AP. Any ESP32-S3 dev board works; use its "UART"/"COM" port:
   ```
   esptool.py --chip esp32s3 -p <AP_PORT> write_flash 0x0 prebuilt/access_point_csi_test_v1_merged.bin
   ```
   Its console prints `sent  100 pkt/s` every second.
4. Flash each transceiver through its own USB connector. **USB3 is wired to Transceiver-4 and USB4 to Transceiver-3.**
   ```
   esptool.py --chip esp32s3 -p <PORT> write_flash 0x0 prebuilt/transceiver_csi_test_v1_merged.bin
   ```
   This replaces the SPI test firmware. Reflash `SPI Testing/` later to go back.

To build from source instead (ESP-IDF v5.3+):

```bash
cd "CSI Testing/access_point" && idf.py set-target esp32s3 && idf.py -p <AP_PORT> flash monitor
cd "../transceiver"           && idf.py set-target esp32s3 && idf.py -p <PORT> flash monitor
```

In `idf.py menuconfig`:
- *Multi_Ant CSI test*: change the channel or packet rate. Set the same values in both builds. The transceivers also search channels 1–13 if they hear nothing.
- *Multi_Ant transceiver CSI test*: give each transceiver a number, so its lines read T1–T4 instead of the last four hex digits of its MAC.

## Reading the results

### On one transceiver (any serial terminal)

```
[T2 ch6 100/s] rx 100.0% (100/100)  RSSI  -41 dBm  NF  -96  fmt 100%  null -24.3 dB  LLTF~HT -19.8 dB  ampCV  2.1%  sat 0.0%  PASS
```

Commands, typed into the transceiver's terminal:

| Command | What it does |
|---|---|
| `stats` | Full breakdown for the last second and since boot/reset. |
| `reset` | Clears the since-boot totals. Use this before a long run. |
| `period 10` | One summary line per 10 s. |
| `channel 6` / `channel auto` | Fix the channel, or search for the AP. |
| `raw on` / `raw off` | Stream every CSI capture as a text line. The monitor script uses this. |
| `info` | Show settings. |

**LEDs on each transceiver:**

| LED | Pattern | Meaning |
|---|---|---|
| DEBUG1 | fast flicker | CSI arriving |
| | 1 Hz blink | no CSI |
| DEBUG2 | off | last second PASS |
| | solid on | WARN |
| | blinking | FAIL |

### All four at once (PC)

```bash
pip install -r tools/requirements.txt
python tools/csi_monitor.py COM5 COM6 COM7 COM8 --names T1 T2 T3 T4 --log run1.csv
#   macOS/Linux ports look like /dev/tty.usbmodem* or /dev/ttyACM*
python tools/csi_monitor.py --replay run1.csv           # look at a saved run later
```

![Monitor on a synthetic run](docs/csi_monitor_synthetic_example.png)

*The image above is from a synthetic run, not real hardware.*

**What the plots show:**
- **Top row:** HT-LTF amplitude per subcarrier. The blue line is the latest packet; the grey lines are the previous 20. A steady channel gives a tight bundle of grey lines. Expect each transceiver's curve to have its own shape, because each antenna sees different multipath.
- **Bottom row:** phase per subcarrier, with each packet's straight-line slope removed. The slope comes from packet timing and changes randomly every packet.

**What the console report shows, every 2 s:**
- CSI per second and rx % for each transceiver.
- How many AP packets were captured by all four. You need these packets for multi-antenna processing.
- **Common-phase spread vs T1 (exploratory).** For packets every transceiver caught, this is how much the phase offset between two receivers wobbles from packet to packet. Receivers locked to a shared reference, like your 40 MHz co-clock, should give a small, steady value. Free-running receivers give a large one: about 34° in the synthetic test. Treat it as a first look, not pass/fail. The ESP32-S3's own per-packet processing (frequency-offset correction, gain changes) may add phase noise even when the clocks are shared. Compare it with one transceiver's clock deliberately disturbed before reading much into it.

### Over time

To see how each transceiver's CSI changes over time, use `../CSI over SPI/tools/csi_timeline.py`. It reads the logs that `csi_monitor.py --log` saves, for example:

```bash
python "../CSI over SPI/tools/csi_timeline.py" --replay run1.csv --whole
```

It shows a scrolling waterfall of amplitude per subcarrier for each transceiver, plus RSSI over time. See the `CSI over SPI` README for the options.

## Suggested test sequence

1. **One transceiver first.** Flash the AP and Transceiver-1. Expect `PASS` and about 100 % rx within a few seconds.
2. **All four.** Each one should PASS on its own. Compare their RSSI: big differences point to an antenna, connector or RF matching problem on that channel.
3. **Long run.** Type `reset` on each, wait 10 minutes, then type `stats`. Check that rx stays at 99 % or better.
4. **Distance/obstruction.** Move the AP further away, or behind a wall, and watch where rx % and the null depth start to degrade.
5. **Monitor.** Run `csi_monitor.py` to see all four together, then look at the packets-captured-by-all count and the common-phase spread.

## Troubleshooting

| Symptom | Likely cause / what to check |
|---|---|
| `Searching channels 1-13 for the test AP...` repeats | The AP isn't powered or flashed, or is out of range. The AP console should print `sent 100 pkt/s`. |
| `AP heard but no CSI produced` | Packets aren't arriving as HT/OFDM. Check the AP's console for errors. Reflash both images from the same build. |
| rx % low on one transceiver only | Check that transceiver's antenna and connector, its RF matching network, and its 40 MHz clock input. Compare its RSSI with the others. |
| rx % low on all four | Interference on the channel. Try channel 1 or 11 in menuconfig on both builds. |
| `CSI looks like noise` / `LLTF and HT-LTF don't match` | The receive chain is producing an estimate, but not a real one. Check that transceiver's clock and RF path. If all four fail the same way, send me the `stats` output. |
| `clipped` / `signal very strong` | The AP is too close. Move it a few metres away. |
| `captures dropped` | The transceiver couldn't keep up. Usually happens with `raw on` and no program reading the port. |

## References

- [ESP-IDF Wi-Fi guide: Channel State Information](https://docs.espressif.com/projects/esp-idf/en/v5.3/esp32s3/api-guides/wifi.html#wi-fi-channel-state-information): CSI layout and subcarrier tables
- [ESP-IDF ESP-NOW](https://docs.espressif.com/projects/esp-idf/en/v5.3/esp32s3/api-reference/network/esp_now.html)
- [Espressif esp-csi](https://github.com/espressif/esp-csi): reference sender/receiver examples this test is modelled on
- [ESP Web Flasher (esptool-js)](https://espressif.github.io/esptool-js/)
