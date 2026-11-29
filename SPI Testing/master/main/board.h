/*
 * board.h - Multi_Ant V1.1 master ESP32-S3 (U12, ant-master.kicad_sch) pin map.
 *
 * Written with AI assistance (Claude). Checked against the V1.1 schematic;
 * re-check if the schematic changes.
 */
#pragma once

#include "driver/spi_master.h"

/* Main SPI bus ("bus 1": master <-> four transceivers).
 * GPIO11/12/13 are the FSPI IO-MUX pins, so the bus can bypass the GPIO matrix. */
#define BUS1_HOST       SPI2_HOST
#define PIN_MOSI1       11      /* MOSI1 */
#define PIN_SCLK1       12      /* SCLK1 */
#define PIN_MISO1       13      /* MISO1 */

#define NUM_XCVR        4
/* CS1..CS4 -> Transceiver-1..4 sheets (top-level Multi_Ant_V1.1.kicad_sch) */
#define PIN_CS1         10      /* FSPICS0 IO-MUX pin */
#define PIN_CS2         9
#define PIN_CS3         8
#define PIN_CS4         7

/* Not tested by this firmware, listed so nothing here collides with them:
 *   bus 2 (screen / UWB): MOSI2 GPIO14, SCLK2 GPIO17, MISO2 GPIO18,
 *   CS5 GPIO4, CS6 GPIO21, SCRN_DC GPIO5, SCRN_RST GPIO6 */

#define PIN_LED_DEBUG1  1       /* D17 through R75 1k, active high */
#define PIN_LED_DEBUG2  2       /* D18 through R76 1k, active high */
#define PIN_USER_IN     38      /* USER_IN (master sheet) = BUTTON_IN (top sheet) */

/* Console + flashing: native USB (GPIO19/20). U0TXD/U0RXD are not connected. */

extern const int g_cs_pins[NUM_XCVR];
