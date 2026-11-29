# Multi Antenna Software

Firmware for the **Multi_Ant** board: four ESP32-S3 Wi-Fi receivers plus a master ESP32-S3 that collects their CSI data over a central SPI bus.

The software is built up in steps, one board feature at a time. Each folder is a self-contained ESP-IDF test.

| Folder | Status | Purpose |
|---|---|---|
| [`SPI Testing/`](SPI%20Testing/) | v1 | Bring-up test of the main SPI bus (master ↔ 4 transceivers): shorts, chip-select isolation, clock sweep, turnaround and stress tests. |

Target hardware: Multi_Ant V1.1. Toolchain: ESP-IDF v5.3+.

> Written with AI assistance (Claude, Anthropic). See each folder's README for details.
