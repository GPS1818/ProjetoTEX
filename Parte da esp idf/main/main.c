
#include "driver/i2c_master.h"
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <driver/gpio.h>

#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_lvgl_port.h"
#include "lvgl.h"

static const char *TAG = "example";

#define I2C_DISPLAY_BUS_PORT 0
#define I2C_DISPLAY_SDA      5
#define I2C_DISPLAY_SCL      4

#define LCD_H_RES            128
#define LCD_V_RES            64

#define BOTAO GPIO_NUM_27

i2c_master_bus_handle_t i2c_display_bus = NULL;

i2c_master_bus_config_t display_bus_config = {
    .clk_source = I2C_CLK_SRC_DEFAULT,
    .glitch_ignore_cnt = 7,
    .i2c_port = I2C_DISPLAY_BUS_PORT,
    .sda_io_num = I2C_DISPLAY_SDA,
    .scl_io_num = I2C_DISPLAY_SCL,
    .flags.enable_internal_pullup = true,
};

esp_lcd_panel_io_handle_t io_handle = NULL;

esp_lcd_panel_io_i2c_config_t io_config = {
    .dev_addr = 0x3C,
    .scl_speed_hz = 400000,
    .control_phase_bytes = 1,
    .lcd_cmd_bits = 8,
    .lcd_param_bits = 8,
    .dc_bit_offset = 6,
};

#define I2C_SENSOR_BUS_PORT 1
#define I2C_SENSOR_SDA      33
#define I2C_SENSOR_SCL      32

i2c_master_bus_handle_t i2c_sensor_bus = NULL;

i2c_master_bus_config_t sensor_bus_config = {
    .clk_source = I2C_CLK_SRC_DEFAULT,
    .glitch_ignore_cnt = 7,
    .i2c_port = I2C_SENSOR_BUS_PORT,
    .sda_io_num = I2C_SENSOR_SDA,
    .scl_io_num = I2C_SENSOR_SCL,
    .flags.enable_internal_pullup = true,
};

i2c_master_dev_handle_t i2c_smp3011_handle = NULL;

i2c_device_config_t i2c_smp3011_config = {
    .dev_addr_length = I2C_ADDR_BIT_LEN_7,
    .device_address = 0x78,
    .scl_speed_hz = 400000,
    .scl_wait_us = 1000000,
    .flags = {
        .disable_ack_check = 0
    }
};

#define BME280_ADDR_1 0x76
#define BME280_ADDR_2 0x77

static i2c_master_dev_handle_t i2c_bme280_handle = NULL;

static bool bme280_disponivel = false;
static bool bme280_leitura_valida = false;

// Valores finais calculados pelo BMP280/BME280.
static float bme280_pressao_kpa = 0.0f;
static float bme280_temperatura_c = 0.0f;

// Coeficientes de calibracao gravados no sensor.
static struct {
    uint16_t dig_T1;
    int16_t dig_T2;
    int16_t dig_T3;

    uint16_t dig_P1;
    int16_t dig_P2;
    int16_t dig_P3;
    int16_t dig_P4;
    int16_t dig_P5;
    int16_t dig_P6;
    int16_t dig_P7;
    int16_t dig_P8;
    int16_t dig_P9;
} bme280_cal;

void displayInit(void);

void smp3011Init(void);
void smp3011Poll(void);

void bme280Init(void);
void bme280Poll(void);

// MQTT - MANTIDO
void mqtt_start(void);
bool mqtt_enviar_leitura(
    float pressao,
    float temperatura,
    float pressao_bme,
    float temperatura_bme,
    bool bme_valido
);

float pressure = 0;
float temperature = 0;

// Converte dois bytes little-endian para uint16_t.
static uint16_t bme280_u16(const uint8_t *bytes)
{
    return (uint16_t)(
        (uint16_t)bytes[0] |
        ((uint16_t)bytes[1] << 8)
    );
}

// Converte dois bytes para int16_t.
static int16_t bme280_s16(const uint8_t *bytes)
{
    return (int16_t)bme280_u16(bytes);
}

// Le um ou mais registradores do sensor.
static esp_err_t bme280_ler_registros(
    uint8_t reg,
    uint8_t *destino,
    size_t tamanho)
{
    return i2c_master_transmit_receive(
        i2c_bme280_handle,
        &reg,
        1,
        destino,
        tamanho,
        100
    );
}

// Escreve um valor em um registrador do sensor.
static esp_err_t bme280_escrever_registro(
    uint8_t reg,
    uint8_t valor)
{
    uint8_t dados[2] = {reg, valor};

    return i2c_master_transmit(
        i2c_bme280_handle,
        dados,
        sizeof(dados),
        100
    );
}

void bme280Init(void)
{
    uint8_t endereco = 0;

    if (i2c_master_probe(
            i2c_sensor_bus,
            BME280_ADDR_1,
            100
        ) == ESP_OK)
    {
        endereco = BME280_ADDR_1;
    }
    else if (i2c_master_probe(
                 i2c_sensor_bus,
                 BME280_ADDR_2,
                 100
             ) == ESP_OK)
    {
        endereco = BME280_ADDR_2;
    }
    else
    {
        ESP_LOGW(
            TAG,
            "BMP280/BME280 nao encontrado em 0x76 ou 0x77"
        );

        return;
    }

    i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = endereco,
        .scl_speed_hz = 100000,
    };

    esp_err_t err = i2c_master_bus_add_device(
        i2c_sensor_bus,
        &cfg,
        &i2c_bme280_handle
    );

    if (err != ESP_OK)
    {
        ESP_LOGE(
            TAG,
            "BMP280/BME280: erro ao adicionar dispositivo: %s",
            esp_err_to_name(err)
        );
        return;
    }

    uint8_t id = 0;

    err = bme280_ler_registros(0xD0, &id, 1);

    if (err != ESP_OK)
    {
        ESP_LOGE(
            TAG,
            "Erro ao ler chip ID: %s",
            esp_err_to_name(err)
        );

        return;
    }

    ESP_LOGI(
        TAG,
        "Chip ID encontrado: 0x%02X",
        id
    );

    if (id == 0x60)
    {
        ESP_LOGI(TAG, "Sensor identificado: BME280");
    }
    else if (id == 0x58)
    {
        ESP_LOGI(TAG, "Sensor identificado: BMP280");
    }
    else
    {
        ESP_LOGE(
            TAG,
            "Sensor nao reconhecido. Chip ID: 0x%02X",
            id
        );

        return;
    }

    uint8_t c[24] = {0};

    err = bme280_ler_registros(
        0x88,
        c,
        sizeof(c)
    );

    if (err != ESP_OK)
    {
        ESP_LOGE(
            TAG,
            "BMP280/BME280: falha ao ler calibracao: %s",
            esp_err_to_name(err)
        );

        return;
    }

    bme280_cal.dig_T1 = bme280_u16(&c[0]);
    bme280_cal.dig_T2 = bme280_s16(&c[2]);
    bme280_cal.dig_T3 = bme280_s16(&c[4]);

    bme280_cal.dig_P1 = bme280_u16(&c[6]);
    bme280_cal.dig_P2 = bme280_s16(&c[8]);
    bme280_cal.dig_P3 = bme280_s16(&c[10]);
    bme280_cal.dig_P4 = bme280_s16(&c[12]);
    bme280_cal.dig_P5 = bme280_s16(&c[14]);
    bme280_cal.dig_P6 = bme280_s16(&c[16]);
    bme280_cal.dig_P7 = bme280_s16(&c[18]);
    bme280_cal.dig_P8 = bme280_s16(&c[20]);
    bme280_cal.dig_P9 = bme280_s16(&c[22]);

    // Evitar divisao por zero.
    if (bme280_cal.dig_P1 == 0)
    {
        ESP_LOGE(
            TAG,
            "BMP280/BME280: coeficiente dig_P1 invalido"
        );

        return;
    }

    err = ESP_OK;

    // ALTERADO:
    // 0xF2 (umidade) existe somente no BME280.
    if (id == 0x60)
    {
        err = bme280_escrever_registro(
            0xF2,
            0x00
        );
    }

    // Standby 62,5 ms e filtro desativado.
    if (err == ESP_OK)
    {
        err = bme280_escrever_registro(
            0xF5,
            0x20
        );
    }

    // Temperatura x1, pressao x1, modo normal.
    if (err == ESP_OK)
    {
        err = bme280_escrever_registro(
            0xF4,
            0x27
        );
    }

    if (err != ESP_OK)
    {
        ESP_LOGE(
            TAG,
            "BMP280/BME280: falha na configuracao: %s",
            esp_err_to_name(err)
        );

        return;
    }

    bme280_disponivel = true;

    ESP_LOGI(
        TAG,
        "Sensor %s encontrado e configurado no endereco 0x%02X",
        (id == 0x60) ? "BME280" : "BMP280",
        endereco
    );
}

void bme280Poll(void)
{
    if (!bme280_disponivel)
    {
        return;
    }

    uint8_t dados[6];

    // Registradores 0xF7 ate 0xFC.
    // 3 bytes de pressao e 3 bytes de temperatura.
    esp_err_t err = bme280_ler_registros(
        0xF7,
        dados,
        sizeof(dados)
    );

    if (err != ESP_OK)
    {
        bme280_leitura_valida = false;

        ESP_LOGW(
            TAG,
            "BMP280/BME280: falha de leitura I2C: %s",
            esp_err_to_name(err)
        );

        return;
    }

    int32_t adc_p =
        ((int32_t)dados[0] << 12) |
        ((int32_t)dados[1] << 4) |
        (dados[2] >> 4);

    int32_t adc_t =
        ((int32_t)dados[3] << 12) |
        ((int32_t)dados[4] << 4) |
        (dados[5] >> 4);

    if (adc_p == 0x80000 || adc_t == 0x80000)
    {
        bme280_leitura_valida = false;
        return;
    }

    int32_t a =
        (((adc_t >> 3) -
          ((int32_t)bme280_cal.dig_T1 * 2)) *
         (int32_t)bme280_cal.dig_T2) >> 11;

    int32_t delta =
        (adc_t >> 4) -
        (int32_t)bme280_cal.dig_T1;

    int32_t b =
        (((delta * delta) >> 12) *
         (int32_t)bme280_cal.dig_T3) >> 14;

    int32_t t_fine = a + b;

    int32_t temp_cent =
        (t_fine * 5 + 128) >> 8;

    int64_t x = (int64_t)t_fine - 128000;

    int64_t y = x * x * bme280_cal.dig_P6;

    y += (x * bme280_cal.dig_P5) * 131072LL;

    y +=
        (int64_t)bme280_cal.dig_P4 *
        34359738368LL;

    x =
        ((x * x * bme280_cal.dig_P3) >> 8) +
        ((x * bme280_cal.dig_P2) * 4096LL);

    x =
        (((1LL << 47) + x) *
         bme280_cal.dig_P1) >> 33;

    if (x == 0)
    {
        bme280_leitura_valida = false;
        return;
    }

    int64_t p = 1048576 - adc_p;

    p =
        (((p << 31) - y) * 3125LL) / x;

    x =
        (bme280_cal.dig_P9 *
         (p >> 13) *
         (p >> 13)) >> 25;

    y =
        (bme280_cal.dig_P8 * p) >> 19;

    p =
        ((p + x + y) >> 8) +
        ((int64_t)bme280_cal.dig_P7 * 16);

    bme280_temperatura_c =
        (float)temp_cent / 100.0f;

    // Pressao em kPa.
    bme280_pressao_kpa =
        (float)p / 256000.0f;

    bme280_leitura_valida = true;
}

void app_main(void)
{

    ESP_LOGI(TAG, "Initialize I2C bus");

    ESP_ERROR_CHECK(
        i2c_new_master_bus(
            &sensor_bus_config,
            &i2c_sensor_bus
        )
    );

    ESP_ERROR_CHECK(
        i2c_new_master_bus(
            &display_bus_config,
            &i2c_display_bus
        )
    );

    smp3011Init();

    bme280Init();

    displayInit();

    // WI-FI + MQTT 
    
    ESP_LOGI(TAG, "Iniciando Wi-Fi e MQTT...");

    mqtt_start();

    ESP_LOGI(TAG, "Inicializacao de MQTT solicitada");

    lvgl_port_lock(portMAX_DELAY);

    lv_obj_t *scr = lv_disp_get_scr_act(NULL);

    lv_obj_t *lblPressure = lv_label_create(scr);
    lv_label_set_long_mode(lblPressure, LV_LABEL_LONG_CLIP);
    lv_obj_set_size(lblPressure, 128, 16);
    lv_obj_align(lblPressure, LV_ALIGN_TOP_LEFT, 0, 0);
    lv_label_set_text(lblPressure, "P:--.-kPa");

    lv_obj_t *lblTemperature = lv_label_create(scr);
    lv_label_set_long_mode(lblTemperature, LV_LABEL_LONG_CLIP);
    lv_obj_set_size(lblTemperature, 128, 16);
    lv_obj_align(lblTemperature, LV_ALIGN_TOP_LEFT, 0, 16);
    lv_label_set_text(lblTemperature, "T:--C");

    lv_obj_t *lblBmePressure = lv_label_create(scr);
    lv_label_set_long_mode(lblBmePressure, LV_LABEL_LONG_CLIP);
    lv_obj_set_size(lblBmePressure, 128, 16);
    lv_obj_align(lblBmePressure, LV_ALIGN_TOP_LEFT, 0, 32);
    lv_label_set_text(lblBmePressure, "B P:--.-kPa");

    lv_obj_t *lblBmeTemperature = lv_label_create(scr);
    lv_label_set_long_mode(lblBmeTemperature, LV_LABEL_LONG_CLIP);
    lv_obj_set_size(lblBmeTemperature, 128, 16);
    lv_obj_align(lblBmeTemperature, LV_ALIGN_TOP_LEFT, 0, 48);
    lv_label_set_text(lblBmeTemperature, "B T:--.-C");

    lvgl_port_unlock();

    gpio_set_direction(BOTAO, GPIO_MODE_INPUT);

    int anterior = gpio_get_level(BOTAO);
    bool botao_travado = (anterior == 0);
    int contador_solto = 0;

    while (1)
    {

        smp3011Poll();
        bme280Poll();

        vTaskDelay(100 / portTICK_PERIOD_MS);

        int atual = gpio_get_level(BOTAO);

        if (!botao_travado &&
            anterior == 1 &&
            atual == 0)
        {
            ESP_LOGI(TAG, "Botao pressionado");

            botao_travado = true;
            contador_solto = 0;

            // MQTT ENVIA APENAS AS LEITURAS DO SMP3011
            mqtt_enviar_leitura(
                pressure,
                temperature,
                bme280_pressao_kpa,
                bme280_temperatura_c,
                bme280_disponivel && bme280_leitura_valida
        );
        }

        if (botao_travado)
        {
            if (atual == 1)
            {
                contador_solto++;

                if (contador_solto >= 2)
                {
                    botao_travado = false;
                    contador_solto = 0;
                }
            }
            else
            {
                contador_solto = 0;
            }
        }

        anterior = atual;

        char texto_pressao[32];
        char texto_temperatura[32];

        snprintf(
            texto_pressao,
            sizeof(texto_pressao),
            "SMP P: %.1f kPa",
            pressure
        );

        snprintf(
            texto_temperatura,
            sizeof(texto_temperatura),
            "SMP T: %.0f C",
            temperature
        );

        char texto_bme_p[32];
        char texto_bme_t[32];

        if (!bme280_disponivel)
        {
            snprintf(
                texto_bme_p,
                sizeof(texto_bme_p),
                "BME P: ausente"
            );

            snprintf(
                texto_bme_t,
                sizeof(texto_bme_t),
                "BME T: ausente"
            );
        }
        else if (!bme280_leitura_valida)
        {
            snprintf(
                texto_bme_p,
                sizeof(texto_bme_p),
                "BME P: --.- kPa"
            );

            snprintf(
                texto_bme_t,
                sizeof(texto_bme_t),
                "BME T: --.- C"
            );
        }
        else
        {
            snprintf(
                texto_bme_p,
                sizeof(texto_bme_p),
                "BME P: %.1f kPa",
                bme280_pressao_kpa
            );

            snprintf(
                texto_bme_t,
                sizeof(texto_bme_t),
                "BME T: %.1f C",
                bme280_temperatura_c
            );
        }

        lvgl_port_lock(portMAX_DELAY);

        lv_label_set_text(
            lblPressure,
            texto_pressao
        );

        lv_label_set_text(
            lblTemperature,
            texto_temperatura
        );

        lv_label_set_text(
            lblBmePressure,
            texto_bme_p
        );

        lv_label_set_text(
            lblBmeTemperature,
            texto_bme_t
        );

        lvgl_port_unlock();
    }
}

void smp3011Init()
{
    i2c_master_bus_add_device(
        i2c_sensor_bus,
        &i2c_smp3011_config,
        &i2c_smp3011_handle
    );

    uint8_t PressSensorCommand = 0xAC;

    i2c_master_transmit(
        i2c_smp3011_handle,
        (uint8_t *)(&PressSensorCommand),
        1,
        20
    );
}

void smp3011Poll()
{
    uint8_t PressSensorBuffer[6];

    i2c_master_receive(
        i2c_smp3011_handle,
        (uint8_t *)(&PressSensorBuffer),
        sizeof(PressSensorBuffer),
        20
    );

    if ((PressSensorBuffer[0] & 0x20) == 0)
    {
        printf(
            "Raw Data: %02X %02X %02X %02X %02X %02X\n",
            PressSensorBuffer[0],
            PressSensorBuffer[1],
            PressSensorBuffer[2],
            PressSensorBuffer[3],
            PressSensorBuffer[4],
            PressSensorBuffer[5]
        );

        uint8_t PressSensorCommand = 0xAC;

        i2c_master_transmit(
            i2c_smp3011_handle,
            (uint8_t *)(&PressSensorCommand),
            1,
            20
        );

        float pressurePercentage =
            (((uint32_t)PressSensorBuffer[1] << 16) |
             ((uint32_t)PressSensorBuffer[2] << 8) |
             ((uint32_t)PressSensorBuffer[3]));

        pressurePercentage =
            (pressurePercentage / 16777215.0f);

        pressurePercentage -= 0.15f;
        pressurePercentage /= 0.7f;
        pressurePercentage *= 500000.0f;

        float temperaturePercentage =
            (((uint32_t)PressSensorBuffer[4] << 8) |
             ((uint32_t)PressSensorBuffer[5]));

        temperaturePercentage /= 65535.0f;

        temperaturePercentage =
            ((150.0f - (-40.0f)) *
             temperaturePercentage) - 40.0f;

        printf(
            "Pressure: %f  Temperature: %f \n",
            pressurePercentage,
            temperaturePercentage
        );

        pressure = pressurePercentage / 1000.0f;
        temperature = temperaturePercentage;
    }
}

void displayInit()
{
    ESP_LOGI(TAG, "Install panel IO");

    ESP_ERROR_CHECK(
        esp_lcd_new_panel_io_i2c(
            i2c_display_bus,
            &io_config,
            &io_handle
        )
    );

    ESP_LOGI(TAG, "Install SSD1306 panel driver");

    esp_lcd_panel_handle_t panel_handle = NULL;

    esp_lcd_panel_dev_config_t panel_config = {
        .bits_per_pixel = 1,
        .reset_gpio_num = -1,
    };

    esp_lcd_panel_ssd1306_config_t ssd1306_config = {
        .height = LCD_V_RES,
    };

    panel_config.vendor_config = &ssd1306_config;

    ESP_ERROR_CHECK(
        esp_lcd_new_panel_ssd1306(
            io_handle,
            &panel_config,
            &panel_handle
        )
    );

    ESP_ERROR_CHECK(
        esp_lcd_panel_reset(panel_handle)
    );

    ESP_ERROR_CHECK(
        esp_lcd_panel_init(panel_handle)
    );

    ESP_ERROR_CHECK(
        esp_lcd_panel_disp_on_off(
            panel_handle,
            true
        )
    );

    ESP_LOGI(TAG, "Initialize LVGL");

    const lvgl_port_cfg_t lvgl_cfg =
        ESP_LVGL_PORT_INIT_CONFIG();

    lvgl_port_init(&lvgl_cfg);

    const lvgl_port_display_cfg_t disp_cfg = {
        .io_handle = io_handle,
        .panel_handle = panel_handle,
        .buffer_size = LCD_H_RES * LCD_V_RES,
        .double_buffer = true,
        .hres = LCD_H_RES,
        .vres = LCD_V_RES,
        .monochrome = true,
        .rotation = {
            .swap_xy = false,
            .mirror_x = false,
            .mirror_y = false,
        }
    };

    lv_disp_t *disp = lvgl_port_add_disp(&disp_cfg);

    lv_disp_set_rotation(
        disp,
        LV_DISP_ROT_NONE
    );
}