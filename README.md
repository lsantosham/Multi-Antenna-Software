# Multi Antenna Software

Firmware for the **Multi_Ant** board: four ESP32-S3 Wi-Fi receivers plus a master ESP32-S3 that collects their CSI data over a central SPI bus.

The software is built up in steps, one board feature at a time. Each folder is a self-contained ESP-IDF test.

| Folder | Status | Purpose |
|---|---|---|
| [`SPI Testing/`](SPI%20Testing/) | v1, passed on V1.1 hardware | Bring-up test of the main SPI bus (master ↔ 4 transceivers): shorts, chip-select isolation, clock sweep, turnaround and stress tests. |
| [`CSI Testing/`](CSI%20Testing/) | v1, passed on V1.1 hardware | Checks each transceiver receives CSI correctly from an external ESP32-S3 test access point, plus a PC script to view all four live. |
| [`CSI over SPI/`](CSI%20over%20SPI/) | v3: fixed CSI scaling option (v1 and v2 ran on V1.1 hardware; v3 tested on a PC only) | Combines the two: transceivers capture CSI, the master collects it over the SPI bus (with resends), and the PC monitors all four from the master's USB port only. v2 sends compact binary frames (HT-LTF only), so the USB link no longer drops CSI. v3 lets the master set a fixed CSI scale on the transceivers, and the PC tools undo the chip's 2x auto-scale jumps. Includes `csi_timeline.py`, a scrolling time view (waterfall) of every transceiver's CSI, live or from a saved log. |
| [`PLL Relock Test/`](PLL%20Relock%20Test/) | v1, passed on V1.1 hardware (Transceiver-1 and -2: no relock) | First AoA step. Checks whether a transceiver keeps its PLL phase after it transmits and goes back to receiving, which two-pass self-calibration needs. Two antennas only (Transceiver-2 transmits, Transceiver-3 is the reference); the PC script runs the trials and gives a verdict. |
| [`AoA/`](AoA/) | v1, built and tested on simulated data; not yet run on hardware (needs four identical antennas for full verification) | Angle of arrival per the approved plan: two-pass self-calibration in the transceiver and master firmware, and the AoA pipeline (matching, cleaning, calibration, MUSIC/Bartlett) in Python on the PC. Includes a simulated board and 17 tests. |

Target hardware: Multi_Ant V1.1. Toolchain: ESP-IDF v5.3+.

> Written with AI assistance (Claude, Anthropic). See each folder's README for details.
