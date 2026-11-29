/*
 * Multi_Ant V1.1 - master firmware for the main-SPI-bus bring-up test.
 *
 * Flash onto the master ESP32-S3 (U12). Flash the transceiver firmware onto
 * the four transceivers first, then open a serial monitor on the master's
 * USB port and type `help`.
 *
 * Written with AI assistance (Claude). Review before relying on it.
 *
 * - Runs the full test (`all`) once automatically after boot.
 * - Pressing the USER_IN button (GPIO38) re-runs `all`.
 * - DEBUG1/DEBUG2 LEDs show activity and the last result (see leds.h).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"
#include "esp_console.h"
#include "esp_log.h"
#include "sdkconfig.h"
#include "board.h"
#include "bus.h"
#include "leds.h"
#include "tests.h"

static SemaphoreHandle_t s_lock;

/* ------------------------------------------------------------------------ */

static bool begin_test(void)
{
    if (xSemaphoreTake(s_lock, 0) != pdTRUE) {
        printf("A test is already running - wait for it to finish.\n");
        return false;
    }
    leds_set_running(true);
    return true;
}

static void end_test(void)
{
    leds_set_running(false);
    xSemaphoreGive(s_lock);
}

static void run_all_and_show(void)
{
    test_result_t r = test_all();
    led_result_t lr = LED_RESULT_FAIL;
    if (r == RES_PASS) {
        lr = LED_RESULT_PASS;
    } else if (r == RES_WARN || r == RES_SKIP) {
        lr = LED_RESULT_WARN;
    }
    leds_set_result(lr);
}

/* ------------------------------------------------------------------------ */
/* argument helpers                                                          */

static long arg_long(int argc, char **argv, int idx, long def)
{
    if (idx >= argc) {
        return def;
    }
    char *end;
    long v = strtol(argv[idx], &end, 10);
    return (*end == '\0') ? v : def;
}

/* MHz given as e.g. "10" or "26.67" */
static uint32_t arg_hz(int argc, char **argv, int idx, uint32_t def_hz)
{
    if (idx >= argc) {
        return def_hz;
    }
    double v = strtod(argv[idx], NULL);
    if (v <= 0 || v > 80) {
        return def_hz;
    }
    return (uint32_t)(v * 1e6 + 0.5);
}

static int arg_cs(int argc, char **argv, int idx)
{
    long cs = arg_long(argc, argv, idx, -1);
    if (cs < 1 || cs > NUM_XCVR) {
        printf("Give a chip select 1-%d, e.g. `%s 1`\n", NUM_XCVR, argv[0]);
        return -1;
    }
    return (int)cs - 1;
}

/* ------------------------------------------------------------------------ */
/* commands                                                                  */

static int cmd_info(int argc, char **argv)
{
    (void)argc; (void)argv;
    tests_print_info();
    return 0;
}

static int cmd_all(int argc, char **argv)
{
    (void)argc; (void)argv;
    if (!begin_test()) return 1;
    run_all_and_show();
    end_test();
    return 0;
}

static int cmd_pins(int argc, char **argv)
{
    (void)argc; (void)argv;
    if (!begin_test()) return 1;
    test_pins();
    end_test();
    return 0;
}

static int cmd_scan(int argc, char **argv)
{
    (void)argc; (void)argv;
    if (!begin_test()) return 1;
    test_scan();
    end_test();
    return 0;
}

static int cmd_isolate(int argc, char **argv)
{
    (void)argc; (void)argv;
    if (!begin_test()) return 1;
    test_isolation();
    end_test();
    return 0;
}

static int cmd_sweep(int argc, char **argv)
{
    /* sweep [cs|0] [frames] [maxMHz] [len] */
    long cs = arg_long(argc, argv, 1, 0);
    uint32_t frames = (uint32_t)arg_long(argc, argv, 2, CONFIG_STP_SWEEP_FRAMES);
    uint32_t max_hz = arg_hz(argc, argv, 3, (uint32_t)CONFIG_STP_SWEEP_MAX_MHZ * 1000000u);
    size_t len = (size_t)arg_long(argc, argv, 4, CONFIG_STP_FRAME_LEN);
    if (cs < 0 || cs > NUM_XCVR || frames == 0) {
        printf("usage: sweep [cs 1-4, 0=all found] [frames] [max MHz] [frame bytes]\n");
        return 1;
    }
    if (!begin_test()) return 1;
    test_sweep(cs ? (1u << (cs - 1)) : 0, frames, max_hz, len);
    end_test();
    return 0;
}

static int cmd_gap(int argc, char **argv)
{
    /* gap <cs> [MHz] [len] */
    int x = arg_cs(argc, argv, 1);
    if (x < 0) return 1;
    uint32_t hz = arg_hz(argc, argv, 2, 10000000);
    size_t len = (size_t)arg_long(argc, argv, 3, CONFIG_STP_FRAME_LEN);
    if (!begin_test()) return 1;
    test_gap(x, hz, len);
    end_test();
    return 0;
}

static int cmd_stress(int argc, char **argv)
{
    /* stress <cs> [MHz] [seconds] [len] */
    int x = arg_cs(argc, argv, 1);
    if (x < 0) return 1;
    uint32_t hz = arg_hz(argc, argv, 2, 10000000);
    uint32_t secs = (uint32_t)arg_long(argc, argv, 3, 10);
    size_t len = (size_t)arg_long(argc, argv, 4, 1024);
    if (secs == 0 || secs > 3600) {
        printf("seconds must be 1-3600\n");
        return 1;
    }
    if (!begin_test()) return 1;
    test_stress(x, hz, secs, len);
    end_test();
    return 0;
}

static void register_commands(void)
{
    const esp_console_cmd_t cmds[] = {
        { .command = "info",    .help = "Show pin map and settings", .func = cmd_info },
        { .command = "all",     .help = "Run pins + scan + isolate + sweep and print a summary "
                                        "(same as the button)", .func = cmd_all },
        { .command = "pins",    .help = "Idle levels and pin-to-pin shorts on MOSI1/SCLK1/MISO1/CS1-4",
                                .func = cmd_pins },
        { .command = "scan",    .help = "Find which transceivers answer on CS1..CS4", .func = cmd_scan },
        { .command = "isolate", .help = "Check traffic on CSn reaches only transceiver n "
                                        "(run scan first)", .func = cmd_isolate },
        { .command = "sweep",   .help = "Clock sweep with error counts per transceiver",
                                .hint = "[cs 0=all] [frames] [max MHz] [bytes]", .func = cmd_sweep },
        { .command = "gap",     .help = "Find the shortest gap between frames a transceiver keeps up with",
                                .hint = "<cs> [MHz=10] [bytes]", .func = cmd_gap },
        { .command = "stress",  .help = "Continuous traffic to one transceiver, reported every second",
                                .hint = "<cs> [MHz=10] [seconds=10] [bytes=1024]", .func = cmd_stress },
    };
    for (size_t i = 0; i < sizeof(cmds) / sizeof(cmds[0]); i++) {
        ESP_ERROR_CHECK(esp_console_cmd_register(&cmds[i]));
    }
    ESP_ERROR_CHECK(esp_console_register_help_command());
}

/* ------------------------------------------------------------------------ */
/* button + autorun                                                          */

static void button_task(void *arg)
{
    (void)arg;
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << PIN_USER_IN,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&io);
    vTaskDelay(pdMS_TO_TICKS(50));
    /* Polarity isn't assumed: "pressed" = different from the level at boot. */
    int idle = gpio_get_level(PIN_USER_IN);
    int count = 0;

#if CONFIG_STP_AUTORUN
    vTaskDelay(pdMS_TO_TICKS(CONFIG_STP_AUTORUN_DELAY_MS));
    if (begin_test()) {
        printf("\nAuto-running the full bus test (type `all` or press the button to repeat)\n");
        run_all_and_show();
        end_test();
    }
#endif

    for (;;) {
        if (gpio_get_level(PIN_USER_IN) != idle) {
            if (++count == 3) {          /* ~60 ms debounce */
                if (begin_test()) {
                    printf("\nButton pressed - running the full bus test\n");
                    run_all_and_show();
                    end_test();
                }
                while (gpio_get_level(PIN_USER_IN) != idle) {
                    vTaskDelay(pdMS_TO_TICKS(20));
                }
            }
        } else {
            count = 0;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

void app_main(void)
{
    s_lock = xSemaphoreCreateMutex();
    leds_init();

    esp_err_t err = bus_init();
    if (err != ESP_OK) {
        ESP_LOGE("main", "SPI bus init failed: %s", esp_err_to_name(err));
        leds_set_result(LED_RESULT_FAIL);
    }

    esp_console_repl_t *repl = NULL;
    esp_console_repl_config_t rc = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    rc.prompt = "multi_ant>";
    rc.max_cmdline_length = 128;
    rc.task_stack_size = 8192;
    esp_console_dev_usb_serial_jtag_config_t hw = ESP_CONSOLE_DEV_USB_SERIAL_JTAG_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_console_new_repl_usb_serial_jtag(&hw, &rc, &repl));
    register_commands();

    tests_print_info();
    printf("\nType `help` for commands, `all` to run the full test.\n");
    ESP_ERROR_CHECK(esp_console_start_repl(repl));

    xTaskCreate(button_task, "button", 8192, NULL, 3, NULL);
}
