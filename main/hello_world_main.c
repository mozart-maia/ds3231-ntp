/**
 * =============================================================================
 * ESP32 + DS3231 + NTP Sync — ESP-IDF
 * =============================================================================
 *
 * Autor: Mozart Maia
 * Data: 23/02/2026
 * Funcionamento:
 *  1. A cada SYNC_INTERVAL_S segundos, tenta conectar ao WiFi.
 *  2. Se conectar, sincroniza o horário via NTP e grava no DS3231.
 *  3. Se não conectar (WiFi ausente ou credenciais erradas), pula a sync.
 *  4. Em ambos os casos, lê a hora do DS3231 e exibe no monitor serial.
 *
 * Hardware:
 *  - DS3231 conectado via I2C:  SDA → GPIO21,  SCL → GPIO22  (ajustável)
 *  - Alimentação do DS3231:     3.3 V ou 5 V conforme módulo
 *  - Bateria CR2032 no soquete do módulo para manter a hora sem energia
 *
 * Dependências (CMakeLists.txt do componente main):
 *   idf_component_register(SRCS "main.c"
 *       INCLUDE_DIRS "."
 *       REQUIRES nvs_flash esp_wifi esp_event esp_netif driver lwip)
 *
 * Compilado e testado com ESP-IDF v5.1.1
 * =============================================================================
 */

#include <stdio.h>
#include <string.h>
#include <time.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"

#include "esp_system.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "ds3231.h"
// #include "esp_sntp.h"        /* NTP — incluso no ESP-IDF (lwip/sntp) */
#include "nvs_flash.h"
// #include "driver/i2c.h"


/* ===========================================================================
 * CONFIGURAÇÕES — Edite conforme sua necessidade
 * =========================================================================*/

/* WiFi */
#define WIFI_SSID          "VIVOFIBRA-71C8"      /* Nome da rede */
#define WIFI_PASS          "NAOUMASENHA"     /* Senha da rede */
#define WIFI_MAX_RETRY     3                    /* Tentativas antes de desistir */
#define WIFI_TIMEOUT_MS    15000               /* Timeout total de conexão (ms) */

// /* NTP */
// #define NTP_SERVER         "pool.ntp.org"       /* Servidor NTP */
// #define NTP_TIMEOUT_MS     10000               /* Tempo máximo aguardando sync */
// /* Fuso horário POSIX:
//  *   UTC puro      → ""
//  *   Brasília      → "BRT3"          (UTC-3, sem horário de verão)
//  *   São Paulo DST → "BRT3BRST,M10.3.0,M2.3.0" (com horário de verão) */
// #define TIMEZONE           "BRT3"

// /* Intervalo de sincronização */
#define SYNC_INTERVAL_S    10   /* A cada quantos segundos tenta sync NTP */

// /* I2C / DS3231 */
// #define I2C_PORT           I2C_NUM_0
// #define I2C_SDA_PIN        21       /* Pino SDA — ajuste para seu hardware */
// #define I2C_SCL_PIN        22       /* Pino SCL — ajuste para seu hardware */
// #define I2C_FREQ_HZ        100000  /* 100 kHz é seguro para o DS3231 */
// #define DS3231_ADDR        0x68    /* Endereço I2C fixo do chip DS3231 */


/* ===========================================================================
 * VARIÁVEIS GLOBAIS
 * =========================================================================*/

static const char *TAG = "main";

/* Event group para sinalizar resultado da conexão WiFi */
static EventGroupHandle_t s_wifi_event_group;
#define WIFI_CONNECTED_BIT  BIT0
#define WIFI_FAIL_BIT       BIT1

static int s_wifi_retry_num = 0; /* Contador de tentativas de reconexão */


/* ===========================================================================
 * HELPERS BCD ↔ DEC
 * O DS3231 armazena hora/data em BCD (Binary-Coded Decimal).
 * Exemplo: 23 decimal → 0x23 BCD  (nibble alto = dezena, nibble baixo = unidade)
 * =========================================================================*/

// static inline uint8_t bcd_to_dec(uint8_t bcd)
// {
//     return ((bcd >> 4) * 10) + (bcd & 0x0F);
// }

// static inline uint8_t dec_to_bcd(uint8_t dec)
// {
//     return ((dec / 10) << 4) | (dec % 10);
// }


// /* ===========================================================================
//  * I2C — INICIALIZAÇÃO
//  * =========================================================================*/

// static esp_err_t i2c_master_init(void)
// {
//     i2c_config_t conf = {
//         .mode             = I2C_MODE_MASTER,
//         .sda_io_num       = I2C_SDA_PIN,
//         .scl_io_num       = I2C_SCL_PIN,
//         .sda_pullup_en    = GPIO_PULLUP_ENABLE,   /* Resistores internos do ESP32 */
//         .scl_pullup_en    = GPIO_PULLUP_ENABLE,   /* Módulo DS3231 já tem pull-ups externos */
//         .master.clk_speed = I2C_FREQ_HZ,
//     };
//     esp_err_t err = i2c_param_config(I2C_PORT, &conf);
//     if (err != ESP_OK) return err;
//     return i2c_driver_install(I2C_PORT, conf.mode,
//                               0 /* rx buf — não usado em master */,
//                               0 /* tx buf — não usado em master */,
//                               0 /* flags */);
// }


// /* ===========================================================================
//  * DS3231 — LEITURA
//  *
//  * Registradores do DS3231 (começando em 0x00):
//  *   0x00 → Segundos  (BCD, bit7 = Oscillator Stop Flag — ignorar na leitura)
//  *   0x01 → Minutos   (BCD)
//  *   0x02 → Horas     (BCD, bit6=0 → modo 24h)
//  *   0x03 → Dia da semana (1–7, não usamos aqui)
//  *   0x04 → Dia do mês (BCD)
//  *   0x05 → Mês       (BCD, bit7 = century flag)
//  *   0x06 → Ano       (BCD, 00–99 representando 2000–2099)
//  * =========================================================================*/

// static esp_err_t ds3231_get_time(struct tm *t)
// {
//     uint8_t buf[7];
//     uint8_t reg_start = 0x00;

//     /* Passo 1: escreve o endereço do registrador inicial */
//     i2c_cmd_handle_t cmd = i2c_cmd_link_create();
//     i2c_master_start(cmd);
//     i2c_master_write_byte(cmd, (DS3231_ADDR << 1) | I2C_MASTER_WRITE, true);
//     i2c_master_write_byte(cmd, reg_start, true);
//     i2c_master_stop(cmd);
//     esp_err_t err = i2c_master_cmd_begin(I2C_PORT, cmd, pdMS_TO_TICKS(1000));
//     i2c_cmd_link_delete(cmd);
//     if (err != ESP_OK) {
//         ESP_LOGE(TAG, "DS3231 write reg address failed: %s", esp_err_to_name(err));
//         return err;
//     }

//     /* Passo 2: lê 7 bytes consecutivos */
//     cmd = i2c_cmd_link_create();
//     i2c_master_start(cmd);
//     i2c_master_write_byte(cmd, (DS3231_ADDR << 1) | I2C_MASTER_READ, true);
//     i2c_master_read(cmd, buf, 6, I2C_MASTER_ACK);   /* 6 bytes com ACK */
//     i2c_master_read_byte(cmd, &buf[6], I2C_MASTER_NACK); /* último byte com NACK */
//     i2c_master_stop(cmd);
//     err = i2c_master_cmd_begin(I2C_PORT, cmd, pdMS_TO_TICKS(1000));
//     i2c_cmd_link_delete(cmd);
//     if (err != ESP_OK) {
//         ESP_LOGE(TAG, "DS3231 read failed: %s", esp_err_to_name(err));
//         return err;
//     }

//     /* Converte BCD → decimal e preenche struct tm (padrão C) */
//     t->tm_sec  = bcd_to_dec(buf[0] & 0x7F);      /* máscara remove bit OSF */
//     t->tm_min  = bcd_to_dec(buf[1] & 0x7F);
//     t->tm_hour = bcd_to_dec(buf[2] & 0x3F);      /* máscara garante modo 24h */
//     /* buf[3] = dia da semana — ignoramos, mktime() recalcula */
//     t->tm_mday = bcd_to_dec(buf[4] & 0x3F);
//     t->tm_mon  = bcd_to_dec(buf[5] & 0x1F) - 1;  /* struct tm: mês 0–11 */
//     t->tm_year = bcd_to_dec(buf[6]) + 100;        /* struct tm: anos desde 1900
//                                                       DS3231 00 = 2000, logo +100 */
//     t->tm_isdst = -1; /* deixa o sistema calcular horário de verão */
//     return ESP_OK;
// }


// /* ===========================================================================
//  * DS3231 — ESCRITA
//  * =========================================================================*/

// static esp_err_t ds3231_set_time(const struct tm *t)
// {
//     /* data[0] = endereço do registrador; data[1..7] = valores */
//     uint8_t data[8];
//     data[0] = 0x00;                              /* começa no reg 0x00 */
//     data[1] = dec_to_bcd(t->tm_sec);
//     data[2] = dec_to_bcd(t->tm_min);
//     data[3] = dec_to_bcd(t->tm_hour);           /* sempre modo 24h */
//     data[4] = dec_to_bcd(t->tm_wday + 1);       /* DS3231 usa 1–7 */
//     data[5] = dec_to_bcd(t->tm_mday);
//     data[6] = dec_to_bcd(t->tm_mon + 1);        /* DS3231 usa 1–12 */
//     data[7] = dec_to_bcd(t->tm_year - 100);     /* 2-dígitos: 2024 → 24 */

//     i2c_cmd_handle_t cmd = i2c_cmd_link_create();
//     i2c_master_start(cmd);
//     i2c_master_write_byte(cmd, (DS3231_ADDR << 1) | I2C_MASTER_WRITE, true);
//     i2c_master_write(cmd, data, sizeof(data), true);
//     i2c_master_stop(cmd);
//     esp_err_t err = i2c_master_cmd_begin(I2C_PORT, cmd, pdMS_TO_TICKS(1000));
//     i2c_cmd_link_delete(cmd);
//     if (err != ESP_OK) {
//         ESP_LOGE(TAG, "DS3231 write time failed: %s", esp_err_to_name(err));
//     }
//     return err;
// }


/* ===========================================================================
 * WIFI — EVENT HANDLER
 * Chamado pelo sistema de eventos do ESP-IDF quando algo muda no WiFi/IP.
 * =========================================================================*/

static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                                int32_t event_id, void *event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        /* WiFi iniciou → tenta conectar */
        esp_wifi_connect();

    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        /* Desconectou ou falhou → tenta de novo até o limite */
        if (s_wifi_retry_num < WIFI_MAX_RETRY) {
            s_wifi_retry_num++;
            ESP_LOGW(TAG, "WiFi desconectado. Tentativa %d/%d...",
                     s_wifi_retry_num, WIFI_MAX_RETRY);
            esp_wifi_connect();
        } else {
            /* Esgotou tentativas → sinaliza falha */
            xEventGroupSetBits(s_wifi_event_group, WIFI_FAIL_BIT);
        }

    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        /* Obteve IP → sucesso */
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "WiFi conectado! IP: " IPSTR, IP2STR(&event->ip_info.ip));
        s_wifi_retry_num = 0;
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    }
}


/* ===========================================================================
 * WIFI — INICIALIZAÇÃO (configura driver, não conecta ainda)
 * =========================================================================*/

static void wifi_init(void)
{
    s_wifi_event_group = xEventGroupCreate();

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    /* Registra handler para eventos de WiFi e IP */
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL));

    wifi_config_t wifi_config = {
        .sta = {
            .ssid     = WIFI_SSID,
            .password = WIFI_PASS,
            /* threshold mínimo de segurança (opcional — remova se tiver problemas) */
            .threshold.authmode = WIFI_AUTH_WPA2_PSK,
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    /* NÃO chamamos esp_wifi_start() aqui.
     * Fazemos isso em wifi_connect() para controlar quando usar o rádio. */
}


/* ===========================================================================
 * WIFI — CONECTAR
 * Retorna true se conseguiu IP, false se falhou ou não havia rede.
 * =========================================================================*/

static bool wifi_connect(void)
{
    /* Reseta bits e contador a cada tentativa de ciclo */
    s_wifi_retry_num = 0;
    xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECTED_BIT | WIFI_FAIL_BIT);

    esp_wifi_start(); /* dispara WIFI_EVENT_STA_START → handler chama esp_wifi_connect() */

    /* Bloqueia até conectar, falhar ou timeout */
    EventBits_t bits = xEventGroupWaitBits(
        s_wifi_event_group,
        WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
        pdFALSE,   /* não limpa bits ao retornar */
        pdFALSE,   /* aguarda QUALQUER um dos bits (OR) */
        pdMS_TO_TICKS(WIFI_TIMEOUT_MS));

    if (bits & WIFI_CONNECTED_BIT) return true;

    ESP_LOGW(TAG, "WiFi indisponível. Pulando sincronização NTP.");
    return false;
}


/* ===========================================================================
 * WIFI — DESCONECTAR E PARAR
 * Para o rádio WiFi para economizar energia entre ciclos.
 * =========================================================================*/

static void wifi_disconnect(void)
{
    esp_wifi_disconnect();
    esp_wifi_stop();
    ESP_LOGI(TAG, "WiFi desconectado.");
}


// /* ===========================================================================
//  * NTP — SINCRONIZAR E GRAVAR NO DS3231
//  * =========================================================================*/

// static void ntp_sync_and_save_to_ds3231(void)
// {
//     /* Configura e inicia o cliente SNTP */
//     esp_sntp_setoperatingmode(SNTP_OPMODE_POLL);
//     esp_sntp_setservername(0, NTP_SERVER);
//     esp_sntp_init();

//     ESP_LOGI(TAG, "Aguardando sincronização NTP com %s ...", NTP_SERVER);

//     /* Espera até o status mudar de RESET ou esgotar o timeout */
//     int elapsed = 0;
//     while (sntp_get_sync_status() == SNTP_SYNC_STATUS_RESET
//            && elapsed < NTP_TIMEOUT_MS)
//     {
//         vTaskDelay(pdMS_TO_TICKS(500));
//         elapsed += 500;
//     }

//     /* Verifica se o tempo obtido faz sentido (ano > 2020) */
//     time_t now = 0;
//     struct tm timeinfo = {0};
//     time(&now);
//     localtime_r(&now, &timeinfo);

//     if (timeinfo.tm_year > (2020 - 1900)) {
//         /* Aplica fuso horário configurado antes de gravar */
//         setenv("TZ", TIMEZONE, 1);
//         tzset();
//         time(&now);
//         localtime_r(&now, &timeinfo);

//         ESP_LOGI(TAG, "NTP OK → %04d-%02d-%02d %02d:%02d:%02d (TZ: %s)",
//                  timeinfo.tm_year + 1900,
//                  timeinfo.tm_mon  + 1,
//                  timeinfo.tm_mday,
//                  timeinfo.tm_hour,
//                  timeinfo.tm_min,
//                  timeinfo.tm_sec,
//                  TIMEZONE);

//         if (ds3231_set_time(&timeinfo) == ESP_OK) {
//             ESP_LOGI(TAG, "Hora gravada no DS3231 com sucesso.");
//         }
//     } else {
//         ESP_LOGW(TAG, "Sync NTP falhou (ano inválido). DS3231 mantém hora anterior.");
//     }

//     esp_sntp_stop(); /* Para o cliente SNTP — não precisamos dele rodando o tempo todo */
// }


/* ===========================================================================
 * PONTO DE ENTRADA — app_main
 * =========================================================================*/

void app_main(void)
{
    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, "  ESP32 DS3231 + NTP — iniciando...");
    ESP_LOGI(TAG, "========================================");

    /* --- NVS: necessário para armazenar configurações do WiFi internamente --- */
    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES ||
        nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        /* Partição NVS corrompida ou incompatível → apaga e reinicializa */
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(nvs_err);

    /* --- I2C --- */
    ESP_ERROR_CHECK(i2c_master_init());
    ESP_LOGI(TAG, "I2C inicializado (SDA=%d, SCL=%d)", I2C_SDA_PIN, I2C_SCL_PIN);

    /* --- WiFi (apenas configuração, sem conectar) --- */
    wifi_init();

    /* ==========================================================
     * LOOP PRINCIPAL
     * A cada SYNC_INTERVAL_S segundos:
     *  1. Tenta sync NTP via WiFi
     *  2. Lê e exibe hora do DS3231
     * ========================================================*/
    while (1) {

        /* ---- Tentativa de sync NTP ---- */
        if (wifi_connect()) {
            ntp_sync_and_save_to_ds3231();
            wifi_disconnect();
        }
        /* Se wifi_connect() retornou false, a função já logou o aviso
         * e seguimos direto para leitura do DS3231. */

        /* ---- Leitura e exibição do DS3231 ---- */
        struct tm ds_time = {0};
        if (ds3231_get_time(&ds_time) == ESP_OK) {
            ESP_LOGI(TAG, "Hora atual (DS3231): %04d-%02d-%02d %02d:%02d:%02d",
                     ds_time.tm_year + 1900,
                     ds_time.tm_mon  + 1,
                     ds_time.tm_mday,
                     ds_time.tm_hour,
                     ds_time.tm_min,
                     ds_time.tm_sec);
        } else {
            ESP_LOGE(TAG, "Falha ao ler DS3231! Verifique conexão I2C (SDA=%d SCL=%d).",
                     I2C_SDA_PIN, I2C_SCL_PIN);
        }

        /* ---- Aguarda próximo ciclo ---- */
        ESP_LOGI(TAG, "Próxima verificação em %d s.", SYNC_INTERVAL_S);
        vTaskDelay(pdMS_TO_TICKS(SYNC_INTERVAL_S * 1000));
    }
}