# Multi Antenna Software

Firmware for the **Multi_Ant** board: four ESP32-S3 Wi-Fi receivers plus a master ESP32-S3 that collects their CSI data over a central SPI bus.

The software is built up in steps, one board feature at a time. Each folder is a self-contained ESP-IDF test.

| Folder | Status | Purpose |
|---|---|---|
| [`SPI Testing/`](SPI%20Testing/) | v1, passed on V1.1 hardware | Bring-up test of the main SPI bus (master ↔ 4 transceivers): shorts, chip-select isolation, clock sweep, turnaround and stress tests. |
| [`CSI Testing/`](CSI%20Testing/) | v1 | Checks each transceiver receives CSI correctly from an external ESP32-S3 test access point, plus a PC script to view all four live. |

Target hardware: Multi_Ant V1.1. Toolchain: ESP-IDF v5.3+.

> Written with AI assistance (Claude, Anthropic). See each folder's README for details.
