#include <stdint.h>
#include "epd_board.h"
#include "epdiy.h"

#include "../output_common/render_method.h"
#include "../output_lcd/lcd_driver.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "epd_board_i2c.h"
#include "pca9555.h"
#include "tps65185.h"

#include <driver/gpio.h>
#include <sdkconfig.h>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <stdio.h>

// Make this compile von the ESP32 without ifdefing the whole file
#if !defined(CONFIG_IDF_TARGET_ESP32S3) && !defined(CONFIG_IDF_TARGET_ESP32S31)
#define GPIO_NUM_40 -1
#define GPIO_NUM_41 -1
#define GPIO_NUM_42 -1
#define GPIO_NUM_43 -1
#define GPIO_NUM_44 -1
#define GPIO_NUM_45 -1
#define GPIO_NUM_46 -1
#define GPIO_NUM_47 -1
#define GPIO_NUM_48 -1
#endif

#ifdef CONFIG_IDF_TARGET_ESP32S31
// ESP32-S31-WROOM-1 keeps the 40 perimeter pads of ESP32-S3-WROOM-1,
// but the GPIO numbers on those physical pads differ. Keep the V7 PCB nets
// unchanged and address the S31 GPIO appearing on the same module pad.
#define CFG_SCL GPIO_NUM_47
#define CFG_SDA GPIO_NUM_46
#define CFG_INTR GPIO_NUM_45

#define D15 GPIO_NUM_39
#define D14 GPIO_NUM_38
#define D13 GPIO_NUM_37
#define D12 GPIO_NUM_36
#define D11 GPIO_NUM_25
#define D10 GPIO_NUM_24
#define D9 GPIO_NUM_23
#define D8 GPIO_NUM_22
#define D7 GPIO_NUM_35
#define D6 GPIO_NUM_7
#define D5 GPIO_NUM_6
#define D4 GPIO_NUM_1
#define D3 GPIO_NUM_0
#define D2 GPIO_NUM_5
#define D1 GPIO_NUM_4
#define D0 GPIO_NUM_3

#define CKV GPIO_NUM_40
#define STH GPIO_NUM_54
#define LEH GPIO_NUM_55
#define STV GPIO_NUM_60
#define CKH GPIO_NUM_2
#else
#define CFG_SCL GPIO_NUM_40
#define CFG_SDA GPIO_NUM_39
#define CFG_INTR GPIO_NUM_38

#define D15 GPIO_NUM_47
#define D14 GPIO_NUM_21
#define D13 GPIO_NUM_14
#define D12 GPIO_NUM_13
#define D11 GPIO_NUM_12
#define D10 GPIO_NUM_11
#define D9 GPIO_NUM_10
#define D8 GPIO_NUM_9

#define D7 GPIO_NUM_8
#define D6 GPIO_NUM_18
#define D5 GPIO_NUM_17
#define D4 GPIO_NUM_16
#define D3 GPIO_NUM_15
#define D2 GPIO_NUM_7
#define D1 GPIO_NUM_6
#define D0 GPIO_NUM_5

/* Control Lines */
#define CKV GPIO_NUM_48
#define STH GPIO_NUM_41
#define LEH GPIO_NUM_42
#define STV GPIO_NUM_45

/* Edges */
#define CKH GPIO_NUM_4
#endif

#define CFG_PIN_OE (PCA_PIN_PC10 >> 8)
#define CFG_PIN_MODE (PCA_PIN_PC11 >> 8)
#define __CFG_PIN_STV (PCA_PIN_PC12 >> 8)
#define CFG_PIN_PWRUP (PCA_PIN_PC13 >> 8)
#define CFG_PIN_VCOM_CTRL (PCA_PIN_PC14 >> 8)
#define CFG_PIN_WAKEUP (PCA_PIN_PC15 >> 8)
#define CFG_PIN_PWRGOOD (PCA_PIN_PC16 >> 8)
#define CFG_PIN_INT (PCA_PIN_PC17 >> 8)

typedef struct {
    epd_board_i2c_context_t i2c;
    bool pwrup;
    bool vcom_ctrl;
    bool wakeup;
    bool others[8];
} epd_config_register_t;

static const epd_board_i2c_bus_config_t board_i2c_config = {
    .port = I2C_NUM_0,
    .sda_io_num = CFG_SDA,
    .scl_io_num = CFG_SCL,
    .bus_speed_hz = 100000,
};

/** The VCOM voltage to use. */
static int vcom = 1600;

static epd_config_register_t config_reg;
static bool display_power_ready;

static bool owns_isr_service;
static bool interrupt_done = false;

static bool wait_for_tps_power_good(void) {
    const int timeout_ms = 1000;
    const int poll_ms = 10;

    for (int elapsed_ms = 0; elapsed_ms < timeout_ms; elapsed_ms += poll_ms) {
        if (pca9555_read_input(config_reg.i2c.pca, 1) & CFG_PIN_PWRGOOD) {
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(poll_ms));
    }

    ESP_LOGE(
        "epdiy",
        "TPS65185 PWRGOOD timeout: REVID=0x%02X PG=0x%02X INT1=0x%02X INT2=0x%02X",
        (unsigned)tps_read_register(config_reg.i2c.tps, TPS_REG_REVID),
        (unsigned)tps_read_register(config_reg.i2c.tps, TPS_REG_PG),
        (unsigned)tps_read_register(config_reg.i2c.tps, TPS_REG_INT1),
        (unsigned)tps_read_register(config_reg.i2c.tps, TPS_REG_INT2)
    );
    return false;
}

static bool wait_for_tps_rails(void) {
    const int timeout_ms = 1000;
    const int poll_ms = 10;
    uint8_t pg = 0;

    for (int elapsed_ms = 0; elapsed_ms < timeout_ms; elapsed_ms += poll_ms) {
        pg = tps_read_register(config_reg.i2c.tps, TPS_REG_PG);
        if ((pg & 0xFA) == 0xFA) {
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(poll_ms));
    }

    ESP_LOGE(
        "epdiy",
        "TPS65185 rail startup failed: PG=0x%02X INT1=0x%02X INT2=0x%02X",
        (unsigned)pg,
        (unsigned)tps_read_register(config_reg.i2c.tps, TPS_REG_INT1),
        (unsigned)tps_read_register(config_reg.i2c.tps, TPS_REG_INT2)
    );
    return false;
}

static void IRAM_ATTR interrupt_handler(void* arg) {
    interrupt_done = true;
}

static lcd_bus_config_t lcd_config = {
    .clock = CKH,
    .ckv = CKV,
    .leh = LEH,
    .start_pulse = STH,
    .stv = STV,
    .data[0] = D0,
    .data[1] = D1,
    .data[2] = D2,
    .data[3] = D3,
    .data[4] = D4,
    .data[5] = D5,
    .data[6] = D6,
    .data[7] = D7,
    .data[8] = D8,
    .data[9] = D9,
    .data[10] = D10,
    .data[11] = D11,
    .data[12] = D12,
    .data[13] = D13,
    .data[14] = D14,
    .data[15] = D15,
};

static void epd_board_init(uint32_t epd_row_width, const EpdInitConfig* init_config) {
    display_power_ready = false;
    gpio_hold_dis(CKH);  // free CKH after wakeup

    ESP_ERROR_CHECK(epd_board_i2c_init(&config_reg.i2c, &board_i2c_config, init_config, true, true)
    );
    config_reg.pwrup = false;
    config_reg.vcom_ctrl = false;
    config_reg.wakeup = false;
    for (int i = 0; i < 8; i++) {
        config_reg.others[i] = false;
    }

    gpio_set_direction(CFG_INTR, GPIO_MODE_INPUT);
    gpio_set_intr_type(CFG_INTR, GPIO_INTR_NEGEDGE);

    esp_err_t isr = gpio_install_isr_service(ESP_INTR_FLAG_EDGE);
    owns_isr_service = isr == ESP_OK;
    if (isr != ESP_ERR_INVALID_STATE) ESP_ERROR_CHECK(isr);

    ESP_ERROR_CHECK(gpio_isr_handler_add(CFG_INTR, interrupt_handler, (void*)CFG_INTR));

    // set all epdiy lines to output except TPS interrupt + PWR good
    ESP_ERROR_CHECK(pca9555_set_config(config_reg.i2c.pca, CFG_PIN_PWRGOOD | CFG_PIN_INT, 1));

    const EpdDisplay_t* display = epd_get_display();

    LcdEpdConfig_t config = {
        .pixel_clock = display->bus_speed * 1000 * 1000,
        .ckv_high_time = 60,
        .line_front_porch = 4,
        .le_high_time = 4,
        .bus_width = display->bus_width,
        .bus = lcd_config,
    };
    epd_lcd_init(&config, display->width, display->height);
}

static void epd_board_deinit() {
    display_power_ready = false;
    epd_lcd_deinit();

    ESP_ERROR_CHECK(pca9555_set_config(
        config_reg.i2c.pca, CFG_PIN_PWRGOOD | CFG_PIN_INT | CFG_PIN_VCOM_CTRL | CFG_PIN_PWRUP, 1
    ));

    int tries = 0;
    while (!((pca9555_read_input(config_reg.i2c.pca, 1) & 0xC0) == 0x80)) {
        if (tries >= 50) {
            ESP_LOGE("epdiy", "failed to shut down TPS65185!");
            break;
        }
        tries++;
        vTaskDelay(1);
    }

    // Not sure why we need this delay, but the TPS65185 seems to generate an interrupt after some
    // time that needs to be cleared.
    vTaskDelay(50);
    pca9555_read_input(config_reg.i2c.pca, 0);
    pca9555_read_input(config_reg.i2c.pca, 1);
    epd_board_i2c_deinit(&config_reg.i2c);

    gpio_isr_handler_remove(CFG_INTR);
    if (owns_isr_service) gpio_uninstall_isr_service();
}

static void epd_board_set_ctrl(epd_ctrl_state_t* state, const epd_ctrl_state_t* const mask) {
    uint8_t value = 0x00;
    if (mask->ep_output_enable || mask->ep_mode || mask->ep_stv) {
        if (state->ep_output_enable)
            value |= CFG_PIN_OE;
        if (state->ep_mode)
            value |= CFG_PIN_MODE;
        // if (state->ep_stv) value |= CFG_PIN_STV;
        if (config_reg.pwrup)
            value |= CFG_PIN_PWRUP;
        if (config_reg.vcom_ctrl)
            value |= CFG_PIN_VCOM_CTRL;
        if (config_reg.wakeup)
            value |= CFG_PIN_WAKEUP;

        ESP_ERROR_CHECK(pca9555_set_value(config_reg.i2c.pca, value, 1));
    }
}

static void epd_board_poweron(epd_ctrl_state_t* state) {
    if (display_power_ready) return;
    epd_ctrl_state_t mask = {
        .ep_output_enable = true,
        .ep_mode = true,
        .ep_stv = true,
    };
    state->ep_stv = true;
    state->ep_mode = false;
    state->ep_output_enable = true;
    config_reg.wakeup = true;
    epd_board_set_ctrl(state, &mask);

    // Check if DISPLAY_UPSEQ_MC2 is set
    const EpdDisplay_t* display = epd_get_display();
    if (display->display_type & DISPLAY_UPSEQ_MC2) {
        vTaskDelay(3);
        tps_set_upseq_carta1300();
        printf("Setting UPSEQ for DISPLAY_UPSEQ_MC2\n");
    }
    config_reg.pwrup = true;
    epd_board_set_ctrl(state, &mask);
    config_reg.vcom_ctrl = true;
    epd_board_set_ctrl(state, &mask);

    // give the IC time to powerup and set lines
    vTaskDelay(1);

    if (!wait_for_tps_power_good()) {
        return;
    }

    ESP_ERROR_CHECK(tps_write_register(config_reg.i2c.tps, TPS_REG_ENABLE, 0x3F));

    tps_set_vcom(config_reg.i2c.tps, vcom);

    state->ep_sth = true;
    mask = (const epd_ctrl_state_t){
        .ep_sth = true,
    };
    epd_board_set_ctrl(state, &mask);

    if (!wait_for_tps_rails()) {
        return;
    }
    display_power_ready = true;

    ESP_LOGI(
        "epdiy",
        "TPS65185 ready: REVID=0x%02X PG=0x%02X VCOM=-%d mV",
        (unsigned)tps_read_register(config_reg.i2c.tps, TPS_REG_REVID),
        (unsigned)tps_read_register(config_reg.i2c.tps, TPS_REG_PG),
        vcom
    );
}

static void epd_board_measure_vcom(epd_ctrl_state_t* state) {
    epd_ctrl_state_t mask = {
        .ep_output_enable = true,
        .ep_mode = true,
        .ep_stv = true,
    };
    state->ep_stv = true;
    state->ep_mode = false;
    state->ep_output_enable = true;
    config_reg.wakeup = true;
    epd_board_set_ctrl(state, &mask);
    config_reg.pwrup = true;
    epd_board_set_ctrl(state, &mask);

    // give the IC time to powerup and set lines
    vTaskDelay(1);
    state->ep_sth = true;
    mask = (const epd_ctrl_state_t){
        .ep_sth = true,
    };
    epd_board_set_ctrl(state, &mask);

    if (!wait_for_tps_power_good()) return;
    ESP_LOGI("epdiy", "Power rails enabled");

    state->ep_sth = true;
    mask = (const epd_ctrl_state_t){
        .ep_sth = true,
    };
    epd_board_set_ctrl(state, &mask);

    int tries = 0;
    while (!((tps_read_register(config_reg.i2c.tps, TPS_REG_PG) & 0xFA) == 0xFA)) {
        if (tries >= 500) {
            ESP_LOGE(
                "epdiy",
                "Power enable failed! PG status: %X",
                tps_read_register(config_reg.i2c.tps, TPS_REG_PG)
            );
            return;
        }
        tries++;
        vTaskDelay(1);
    }
}

static void epd_board_poweroff(epd_ctrl_state_t* state) {
    display_power_ready = false;
    epd_ctrl_state_t mask = {
        .ep_stv = true,
        .ep_output_enable = true,
        .ep_mode = true,
    };
    // The E0470A01 requires XOE low at least 12 us before VPOS/VNEG are
    // removed. First force source outputs to GND while the rails are present.
    state->ep_stv = false;
    state->ep_output_enable = false;
    state->ep_mode = false;
    epd_board_set_ctrl(state, &mask);

    esp_rom_delay_us(20);
    config_reg.vcom_ctrl = false;
    config_reg.pwrup = false;
    epd_board_set_ctrl(state, &mask);
    vTaskDelay(1);
    config_reg.wakeup = false;
    epd_board_set_ctrl(state, &mask);
}

static float epd_board_ambient_temperature() {
    return 20;
}

bool epd_board_v7_rails_good(void) {
    const uint8_t port1 = 1, pg_reg = TPS_REG_PG;
    uint8_t pins, pg;
    return display_power_ready
        && i2c_master_transmit_receive(config_reg.i2c.pca, &port1, 1, &pins, 1, 25) == ESP_OK
        && (pins & CFG_PIN_PWRGOOD)
        && i2c_master_transmit_receive(config_reg.i2c.tps, &pg_reg, 1, &pg, 1, 25) == ESP_OK
        && (pg & 0xFA) == 0xFA;
}

static void set_vcom(int value) {
    vcom = value;
}

const EpdBoardDefinition epd_board_v7 = {
    .init = epd_board_init,
    .deinit = epd_board_deinit,
    .set_ctrl = epd_board_set_ctrl,
    .poweron = epd_board_poweron,
    .poweroff = epd_board_poweroff,

    .measure_vcom = epd_board_measure_vcom,
    .get_temperature = epd_board_ambient_temperature,
    .set_vcom = set_vcom,

    // unimplemented for now, but shares v6 implementation
    .gpio_set_direction = NULL,
    .gpio_read = NULL,
    .gpio_write = NULL,
};
