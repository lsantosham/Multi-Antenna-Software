# Multi Antenna Software

Firmware for the **Multi_Ant** board: four ESP32-S3 Wi-Fi receivers plus a master ESP32-S3 that collects their CSI data over a central SPI bus.

The software is built up in steps, one board feature at a time. Each folder is a self-contained ESP-IDF test.

| Folder | Status | Purpose |
|---|---|---|
| [`SPI Testing/`](SPI%20Testing/) | v1, passed on V1.1 hardware | Bring-up test of the main SPI bus (master ↔ 4 transceivers): shorts, chip-select isolation, clock sweep, turnaround and stress tests. |
| [`CSI Testing/`](CSI%20Testing/) | v1, passed on V1.1 hardware | Checks each transceiver receives CSI correctly from an external ESP32-S3 test access point, plus a PC script to view all four live. |
| [`CSI over SPI/`](CSI%20over%20SPI/) | v2: master sends a binary USB stream (v1 ran on V1.1 hardware; v2 tested on a PC only) | Combines the two: transceivers capture CSI, the master collects it over the SPI bus (with resends), and the PC monitors all four from the master's USB port only. v2 sends compact binary frames (HT-LTF only, ~63 kB/s instead of ~230 kB/s of hex), so the USB link no longer drops CSI. Includes `csi_timeline.py`, a scrolling time view (waterfall) of every transceiver's CSI, live or from a saved log. |

Target hardware: Multi_Ant V1.1. Toolchain: ESP-IDF v5.3+.

> Written with AI assistance (Claude, Anthropic). See each folder's README for details.
