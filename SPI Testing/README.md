> **AI disclosure:** This firmware and this document were written with AI assistance (Claude, Anthropic). The pin map was checked against the Multi_Ant V1.1 KiCad schematic. The code compiles cleanly with ESP-IDF v5.3.2 and its logic was run in a host-side simulation with injected faults. It has **not** yet been run on real hardware, so treat the first run as part of the bring-up.

# SPI Testing: main SPI bus bring-up (Multi_Ant V1.1)

Firmware for testing **bus 1**, the central SPI bus that links the master ESP32-S3 (U12) to the four transceiver ESP32-S3s (U4 on the Transceiver-1…4 sheets). It's the first step in testing the board's features one at a time.

There are two programs:

| Folder | Flash it onto | What it does |
|---|---|---|
| `transceiver/` | all four transceivers | Acts as an SPI slave. Echoes every frame it receives and reports its own counters. |
| `master/` | the master | Drives the bus, runs the tests and prints the results on the USB serial console. |
| `common/` | (shared) | Frame format both sides agree on (`spi_test_protocol.h`). |
| `prebuilt/` | | Ready-to-flash images, so you can test without installing ESP-IDF. |

## What gets tested

| # | Test | What it catches |
|---|---|---|
| 1 | **Pin test** (`pins`) | Solder bridges or copper shorts between MOSI1, SCLK1, MISO1 and CS1–CS4. Also nets held high or low by something, such as a transceiver driving MISO while it isn't selected. |
| 2 | **Scan** (`scan`) | Which transceivers answer on CS1–CS4, with each one's MAC address. Also catches two CS lines reaching the same chip, and swapped CS lines (if you set node IDs). |
| 3 | **CS isolation** (`isolate`) | Traffic on CSn must reach transceiver n only. Every CS line is driven, including ones with no answering transceiver. |
| 4 | **Clock sweep** (`sweep`) | Error counts from 1 MHz to 40 MHz, split by direction (MOSI or MISO), plus bit error counts. Reports the highest clock that is clean. |
| – | **Gap** (`gap`) | The shortest pause between frames each transceiver keeps up with. Useful for planning CSI polling. |
| – | **Stress** (`stress`) | Continuous traffic to one transceiver with a once-a-second error count and throughput. |

`all` runs tests 1–4 and prints a summary. It also runs automatically about 3 s after the master boots, and again whenever you press the USER_IN button.

### How the echo test works

Every frame is checked with CRC-32, and the transceiver sends back what it received in its next reply. That separates three kinds of fault:

- **Reply CRC is bad** → a **MISO** problem (transceiver → master).
- **Reply CRC is good, but the echoed bytes differ from what was sent** → a **MOSI** problem (master → transceiver). The differing bits are counted.
- **Reply CRC is good, but it echoes the wrong frame** → the transceiver **missed** a frame because the gap between frames was too short.

## Pin map (from the V1.1 schematic)

| Signal | Master (U12) | Transceiver (U4) |
|---|---|---|
| MOSI1 | GPIO11 | GPIO11 |
| SCLK1 | GPIO12 | GPIO12 |
| MISO1 | GPIO13 | GPIO13 |
| CS1 / CS2 / CS3 / CS4 | GPIO10 / 9 / 8 / 7 | GPIO10 (each transceiver's own CS) |
| DEBUG1 / DEBUG2 LED | GPIO1 / GPIO2 | GPIO8 / GPIO9 |
| USER_IN button | GPIO38 | – |
| USB (console + flashing) | GPIO19/20 | GPIO19/20 |

GPIO10–13 are the ESP32-S3's FSPI IO-MUX pins on both sides, so the bus runs on SPI2 without the GPIO matrix. The master reaches bus 1 through the 0 Ω links R27, R28 and R29.

**USB connectors (check this before flashing):**

| Connector | Goes to |
|---|---|
| USB1 | Transceiver-1 |
| USB2 | Transceiver-2 |
| USB3 | **Transceiver-4** |
| USB4 | **Transceiver-3** |
| USB6 | Master |
| USB5 | power only (no data lines) |

## Option A: flash the prebuilt images (no ESP-IDF needed)

You need Python with `esptool` (`pip install esptool`), or the browser-based [ESP Web Flasher](https://espressif.github.io/esptool-js/).

1. Plug into USB1. If the chip doesn't show up as a serial port, hold **BOOT**, tap **RESET**, then release BOOT.
2. Flash the transceiver image at address `0x0`:
   ```
   esptool.py --chip esp32s3 -p <PORT> write_flash 0x0 prebuilt/transceiver_spi_test_v1_merged.bin
   ```
3. Repeat for USB2, USB3 and USB4.
4. Flash the master through USB6:
   ```
   esptool.py --chip esp32s3 -p <PORT> write_flash 0x0 prebuilt/master_spi_test_v1_merged.bin
   ```
5. Open a serial monitor on the master's port, then press RESET on the master. Any terminal works (PuTTY, `idf.py monitor`, `python -m serial.tools.miniterm <PORT>`). The baud rate doesn't matter over native USB.

The prebuilt transceiver image has node ID 0, so the master identifies transceivers by MAC address.

## Option B: build from source (ESP-IDF v5.3 or newer)

Install ESP-IDF using the [Espressif getting-started guide](https://docs.espressif.com/projects/esp-idf/en/v5.3/esp32s3/get-started/index.html), then:

```bash
cd "SPI Testing/transceiver"
idf.py set-target esp32s3
idf.py -p <PORT_OF_TRANSCEIVER> flash monitor    # repeat for each transceiver

cd "../master"
idf.py set-target esp32s3
idf.py -p <PORT_OF_MASTER> flash monitor
```

**Optional:** give each transceiver its number with `idf.py menuconfig` → *Multi_Ant transceiver* → *Transceiver number*. Then the scan can tell you if CS lines are swapped, for example "the chip on Transceiver-3 answered on CS4". Leave it at 0 to flash one image onto all four.

Other settings are under *Multi_Ant master SPI test* in the master's menuconfig: auto-run, frame size, frames per sweep step, top clock, and the clock the bus must reach to pass (10 MHz by default).

## Running the tests

After boot the master prints its pin map, waits 3 s, then runs `all`. Type `help` at the `multi_ant>` prompt to see every command.

| Command | Example | Notes |
|---|---|---|
| `all` | `all` | Tests 1–4 plus a summary. Same as pressing the USER_IN button. |
| `pins` | `pins` | Releases the SPI peripheral while it runs. |
| `scan` | `scan` | Run this before `isolate` and `sweep`. |
| `isolate` | `isolate` | |
| `sweep [cs] [frames] [maxMHz] [bytes]` | `sweep 2 1000 26.67 1024` | `cs` 0 = all found. |
| `gap <cs> [MHz] [bytes]` | `gap 1 20 512` | |
| `stress <cs> [MHz] [s] [bytes]` | `stress 3 20 60 1024` | |
| `info` | `info` | Pin map and settings. |

### LEDs

| LED | Pattern | Meaning |
|---|---|---|
| Master DEBUG1 | 1 Hz blink / fast flicker | idle / test running |
| Master DEBUG2 | off | no result yet |
| | solid on | last `all` passed with all four transceivers |
| | slow blink | passed, but with warnings (e.g. fewer than 4 found) |
| | fast blink | last `all` failed |
| Transceiver DEBUG1 | 1 Hz blink / fast flicker | alive / receiving good frames |
| Transceiver DEBUG2 | 250 ms flash | received a bad frame |
| Transceiver, both LEDs | on for 0.3 s at power-up | firmware started |

### Example of a healthy result (from the simulation)

```
 SUMMARY - main SPI bus (bus 1)
  [1] Pin / short test ...... PASS
  [2] Transceivers found .... 4/4  (CS1:yes CS2:yes CS3:yes CS4:yes)  PASS
  [3] CS isolation .......... PASS
  [4] Max clean clock ....... CS1 26.67 MHz  CS2 26.67 MHz  CS3 26.67 MHz  CS4 26.67 MHz   PASS
  OVERALL: PASS
```

The 26.67 MHz above is just what the simulation was set to fail at. Your board will give its own number.

## Suggested bring-up order

1. Flash **one** transceiver and the master, then run `all`. The scan should find 1/4, and the pin test should be clean on every net.
2. Flash the remaining transceivers one at a time, running `scan` after each. A new chip should appear on the CS you expect.
3. With all four flashed, run `all`, then run `stress <n> <MHz> 60` on each transceiver at the clock you plan to use for CSI.
4. Run `gap 1 <MHz> <bytes>` with your expected CSI frame size to see how fast you can poll.

## Troubleshooting

| Symptom | Likely cause / what to check |
|---|---|
| Scan: `MISO stayed high: nobody answered` | That transceiver isn't flashed with `transceiver/`, isn't powered, or its CS line is open. Check the transceiver's own serial console (it prints its MAC at boot). |
| Scan: `MISO stayed low` | MISO is shorted to GND, or a transceiver is unpowered and its pin is clamping the net. Compare with the `pins` result for MISO1. |
| Scan: `replies corrupted` | Two transceivers answering at once (run `isolate`), or a bad SCLK or MISO joint. |
| Pin test: `MISO1 held HIGH/LOW` | Something drives MISO while every CS is high. With several transceivers sharing MISO, this corrupts the others' replies. |
| Pin test: `CSx held LOW` | Possible short to GND, or the transceiver on that CS is unpowered. |
| Sweep: MISO errors start at a high clock | Normal at some point. MISO goes through the slave's output delay and then the master's input sampling. Run CSI below the highest clean step, with margin. |
| Sweep: MOSI errors at low clocks | Signal-integrity or joint problem on MOSI1/SCLK1. Reflow U12 pins 16–17 and the matching U4 pins, then check the 0 Ω links R28/R29. |
| `Missed` count rises | The gap between frames is shorter than the transceiver's turnaround. Use `gap` to measure it. |
| Nothing prints on the master | Open the monitor before the 3 s auto-run ends, or just type `all`. The console is on native USB (USB6), not a UART. |

## Notes on the V1.1 design (for the next revision)

- **No data-ready (handshake) line between the transceivers and the master.** Espressif recommends a GPIO handshake so the master knows when the slave is ready for the next transaction ([SPI slave docs](https://docs.espressif.com/projects/esp-idf/en/v5.2/esp32s3/api-reference/peripherals/spi_slave.html)). Without one, the master has to poll and wait out the slave's turnaround (see `gap`). Polling works, but a per-transceiver "CSI ready" line would let the master read data only when there is some.
- **No pull-ups on CS1–CS4** that I could find in the schematic. While the master is in reset or bootloader mode its CS pins float, so a transceiver could see itself selected and drive the shared MISO line. A 10 k pull-up on each CS is cheap insurance.

## References

- [ESP-IDF SPI Master driver (ESP32-S3)](https://docs.espressif.com/projects/esp-idf/en/v5.3/esp32s3/api-reference/peripherals/spi_master.html)
- [ESP-IDF SPI Slave driver (ESP32-S3)](https://docs.espressif.com/projects/esp-idf/en/v5.3/esp32s3/api-reference/peripherals/spi_slave.html): rated to 60 MHz; with DMA, transfers must be multiples of 4 bytes.
- [ESP-IDF console (REPL)](https://docs.espressif.com/projects/esp-idf/en/v5.3/esp32s3/api-reference/system/console.html)
- [ESP32-S3 datasheet](https://www.espressif.com/sites/default/files/documentation/esp32-s3_datasheet_en.pdf): IO-MUX pin functions (FSPI on GPIO10–13)
- [esptool documentation](https://docs.espressif.com/projects/esptool/en/latest/esp32s3/)
