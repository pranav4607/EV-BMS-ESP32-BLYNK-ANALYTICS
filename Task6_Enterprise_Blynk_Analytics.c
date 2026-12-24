#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/adc.h"
#include "driver/gpio.h"
#include "driver/i2c.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "nvs_flash.h"

extern void ets_delay_us(uint32_t us);

// ============================================================================
// BLYNK TEMPLATE & WIFI CONFIGURATION
// ============================================================================
#define BLYNK_TEMPLATE_ID           "TMPL33DXOhXTB"
#define BLYNK_TEMPLATE_NAME         "EV BMS Telemetry"
#define BLYNK_AUTH_TOKEN            "JmGyUsIrgQq6-GwsKtgdPV3oyHGlmYc6"

#define WIFI_SSID                   "Wokwi-GUEST"
#define WIFI_PASS                   ""
#define BLYNK_BATCH_URL_FMT         "http://blynk.cloud/external/api/batch/update?token=%s"

#define WIFI_CONNECT_TIMEOUT_MS     8000
#define WIFI_BACKOFF_BASE_MS        1000
#define WIFI_BACKOFF_MAX_MS         16000
#define BLYNK_TX_TIMEOUT_MS         2500

// ============================================================================
// TASK 1: Cell & Pack Telemetry Configuration
// ============================================================================
#define TOTAL_CELLS                 4
#define MAX_SAFETY_CELLS            16

static const adc1_channel_t CELL_CHANNELS[TOTAL_CELLS] = {
    ADC1_CHANNEL_6, // GPIO 34
    ADC1_CHANNEL_7, // GPIO 35
    ADC1_CHANNEL_4, // GPIO 32
    ADC1_CHANNEL_5  // GPIO 33
};

typedef struct {
    float cellVoltages[TOTAL_CELLS];
    float minVoltage;
    float maxVoltage;
    uint8_t minCellIndex;
    uint8_t maxCellIndex;
    float voltageImbalance;
    float averageVoltage;
    float estimatedSoC;
    float adaptiveThreshold;
    bool isImbalanceIncreasing;
} BMSData_t;

// ============================================================================
// TASK 2 & TASK 4: Hardware Pins, Thresholds & Deterministic FSM Config
// ============================================================================
#define RELAY_GPIO                  GPIO_NUM_19
#define BUTTON_GPIO                 GPIO_NUM_18

#define LOOP_PERIOD_MS              50
#define FROZEN_WINDOW_SIZE          6
#define FROZEN_EPSILON_V            0.00005f
#define CELL_MIN_VALID_V            1.00f
#define CELL_MAX_VALID_V            4.50f
#define CELL_OVER_VOLT_TRIP         4.15f
#define CELL_OVER_VOLT_CLR          4.00f
#define CELL_UNDER_VOLT_TRIP        3.10f
#define CELL_UNDER_VOLT_CLR         3.25f
#define IMBALANCE_DEGRADE_RATIO     1.00f
#define IMBALANCE_FAILSAFE_FACTOR   2.50f
#define IMBALANCE_CLR_RATIO         0.70f

#define RECOVERY_HOLD_MS            3000
#define RECOVERY_VERIFY_TICKS       20
#define MAX_FAILSAFE_TRIPS_SHUTDOWN 5
#define FAULT_HISTORY_CAP           12

typedef enum {
    FSM_STATE_NORMAL = 0,
    FSM_STATE_DEGRADED,
    FSM_STATE_FAILSAFE,
    FSM_STATE_SHUTDOWN
} FsmState_t;

typedef enum {
    FAULT_ID_NONE = 0,
    FAULT_ID_CELL_OVERVOLT,
    FAULT_ID_CELL_UNDERVOLT,
    FAULT_ID_CELL_IMBALANCE,
    FAULT_ID_ADC_FROZEN,
    FAULT_ID_ADC_RANGE,
    FAULT_ID_RELAY_MISMATCH,
    FAULT_ID_COMM_I2C_ERR
} FaultId_t;

typedef enum {
    FSM_EVT_NONE = 0,
    FSM_EVT_MINOR_FAULT,
    FSM_EVT_CRITICAL_FAULT,
    FSM_EVT_FAULT_CLEARED,
    FSM_EVT_VERIFY_PASSED,
    FSM_EVT_SHUTDOWN_REQ
} FsmEvent_t;

typedef struct {
    FsmState_t fromState;
    FsmEvent_t event;
    FsmState_t toState;
} FsmTransitionRule_t;

static const FsmTransitionRule_t FSM_TRANSITION_TABLE[] = {
    { FSM_STATE_NORMAL,   FSM_EVT_MINOR_FAULT,    FSM_STATE_DEGRADED },
    { FSM_STATE_NORMAL,   FSM_EVT_CRITICAL_FAULT, FSM_STATE_FAILSAFE },
    { FSM_STATE_NORMAL,   FSM_EVT_SHUTDOWN_REQ,   FSM_STATE_SHUTDOWN },

    { FSM_STATE_DEGRADED, FSM_EVT_CRITICAL_FAULT, FSM_STATE_FAILSAFE },
    { FSM_STATE_DEGRADED, FSM_EVT_FAULT_CLEARED,  FSM_STATE_NORMAL   },
    { FSM_STATE_DEGRADED, FSM_EVT_SHUTDOWN_REQ,   FSM_STATE_SHUTDOWN },

    { FSM_STATE_FAILSAFE, FSM_EVT_VERIFY_PASSED,  FSM_STATE_DEGRADED },
    { FSM_STATE_FAILSAFE, FSM_EVT_SHUTDOWN_REQ,   FSM_STATE_SHUTDOWN },

    { FSM_STATE_SHUTDOWN, FSM_EVT_NONE,           FSM_STATE_SHUTDOWN }
};

#define FSM_TABLE_LEN (sizeof(FSM_TRANSITION_TABLE) / sizeof(FSM_TRANSITION_TABLE[0]))

typedef struct {
    uint32_t seq;
    uint32_t timestampMs;
    FsmState_t fromState;
    FsmState_t toState;
    FaultId_t faultId;
} FaultHistoryEntry_t;

typedef struct {
    FsmState_t state;
    FsmState_t prevState;
    FaultId_t latchedFaultId;
    FaultId_t lastFaultId;
    bool relayCommandedOn;
    bool relayActualState;
    bool relayMismatch;
    bool commFaultActive;
    uint32_t failsafeTripCount;
    uint32_t totalFaultEventCount;
    uint32_t transitionCount;
    uint32_t verifyCleanTicks;
    TickType_t recoveryTimerStart;
    bool recoveryTimerRunning;
    FaultHistoryEntry_t history[FAULT_HISTORY_CAP];
    size_t historyCount;
    size_t historyHead;
} FsmContext_t;

// ============================================================================
// TASK 3: Flicker-Free I2C LCD Engine Configuration
// ============================================================================
#define I2C_MASTER_NUM              I2C_NUM_0
#define I2C_MASTER_SDA_IO           GPIO_NUM_21
#define I2C_MASTER_SCL_IO           GPIO_NUM_22
#define I2C_MASTER_FREQ_HZ          100000
#define LCD_I2C_ADDR                0x27

#define LCD_COLS                    16
#define LCD_ROWS                    2
#define LCD_REFRESH_MS              250
#define PAGE_ROTATE_MS              3000
#define TOTAL_LCD_PAGES             3

#define LCD_BIT_RS                  0x01
#define LCD_BIT_EN                  0x04
#define LCD_BIT_BL                  0x08

typedef struct {
    char prevScreen[LCD_ROWS][LCD_COLS + 1];
    char nextScreen[LCD_ROWS][LCD_COLS + 1];
    uint8_t currentPage;
    bool overrideActive;
    TickType_t lastRefreshTick;
    TickType_t lastPageSwitchTick;
    uint32_t totalCharsUpdated;
    uint32_t totalFramesRendered;
} LCDEngine_t;

// ============================================================================
// TASK 5 & TASK 6 ANALYTICS: Telemetry, Wi-Fi SM, Queue & Risk Engine
// ============================================================================
#define TELEMETRY_QUEUE_CAP         32
#define TELEMETRY_HEARTBEAT_MS      15000
#define DELTA_CELL_VOLT_EVENT       0.08f
#define DELTA_IMBALANCE_EVENT       0.03f
#define DELTA_SOC_EVENT             2.0f
#define DELTA_RSSI_EVENT            8
#define DELTA_RISK_EVENT            5.0f

typedef enum {
    WIFI_SM_INIT = 0,
    WIFI_SM_CONNECTING,
    WIFI_SM_CONNECTED,
    WIFI_SM_BACKOFF
} WifiSmState_t;

typedef struct {
    WifiSmState_t state;
    bool ipAcquired;
    bool blynkReachable;
    int8_t rssi;
    uint32_t backoffMs;
    TickType_t attemptStartTick;
    TickType_t backoffStartTick;
} WifiTelemetryCtx_t;

typedef struct {
    float riskScore;
    float healthScore;
    char riskBand[16];
    char severityIcon[12];
    char recommendation[120];
} AnalyticsReport_t;

typedef struct {
    uint32_t timestampMs;
    char reason[24];
    float cellVoltages[TOTAL_CELLS];
    float averageVoltage;
    float estimatedSoC;
    float voltageImbalance;
    uint8_t minCellIndex;
    float minVoltage;
    uint8_t maxCellIndex;
    float maxVoltage;
    bool relayOn;
    FsmState_t fsmState;
    FaultId_t faultId;
    int8_t rssi;
    bool isQueued;
    AnalyticsReport_t analytics;
} TelemetryEvent_t;

typedef struct {
    TelemetryEvent_t buf[TELEMETRY_QUEUE_CAP];
    size_t head;
    size_t tail;
    size_t count;
    uint32_t droppedCount;
    uint32_t liveSentCount;
    uint32_t queuedReplayedCount;
    bool hasLastSnapshot;
    TelemetryEvent_t lastSnapshot;
    TickType_t lastHeartbeatTick;
} TelemetryEngine_t;

static BMSData_t g_bms;
static FsmContext_t g_fsm;
static LCDEngine_t g_lcd;
static WifiTelemetryCtx_t g_wifi;
static TelemetryEngine_t g_telem;

static float s_prevImbalance = 0.0f;
static float s_adcWindow[MAX_SAFETY_CELLS][FROZEN_WINDOW_SIZE] = {{0}};
static int s_winIdx = 0;
static int s_winCount = 0;
static bool s_wifiDriverStarted = false;

static float abs_f(float x) {
    return (x < 0.0f) ? -x : x;
}

static float clamp_f(float x, float lo, float hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

const char* fsm_state_to_str(FsmState_t s) {
    switch (s) {
        case FSM_STATE_NORMAL:   return "NORMAL";
        case FSM_STATE_DEGRADED: return "DEGRADED";
        case FSM_STATE_FAILSAFE: return "FAILSAFE";
        case FSM_STATE_SHUTDOWN: return "SHUTDOWN";
        default:                 return "UNKNOWN";
    }
}

const char* fsm_fault_to_str(FaultId_t f) {
    switch (f) {
        case FAULT_ID_NONE:            return "NONE";
        case FAULT_ID_CELL_OVERVOLT:  return "CELL_OVERVOLT";
        case FAULT_ID_CELL_UNDERVOLT: return "CELL_UNDERVOLT";
        case FAULT_ID_CELL_IMBALANCE: return "CELL_IMBALANCE";
        case FAULT_ID_ADC_FROZEN:      return "ADC_FROZEN";
        case FAULT_ID_ADC_RANGE:       return "ADC_RANGE";
        case FAULT_ID_RELAY_MISMATCH:  return "RELAY_MISMATCH";
        case FAULT_ID_COMM_I2C_ERR:    return "COMM_I2C_ERR";
        default:                       return "UNKNOWN";
    }
}

static const char* wifi_sm_to_str(WifiSmState_t s) {
    switch (s) {
        case WIFI_SM_INIT:       return "INIT";
        case WIFI_SM_CONNECTING: return "CONNECTING";
        case WIFI_SM_CONNECTED:  return "CONNECTED";
        case WIFI_SM_BACKOFF:    return "BACKOFF";
        default:                 return "UNKNOWN";
    }
}

static const char* rssi_quality_str(int8_t rssi, bool connected) {
    if (!connected) return "OFFLINE";
    if (rssi >= -55) return "EXCELLENT";
    if (rssi >= -67) return "GOOD";
    if (rssi >= -75) return "FAIR";
    return "WEAK";
}

static const char* lcd_page_name(uint8_t page) {
    switch (page) {
        case 0:  return "BAT_SOC";
        case 1:  return "CELL_V";
        case 2:  return "FSM_STAT";
        default: return "UNKNOWN";
    }
}

static void compute_analytics(const BMSData_t *bms,
                              const FsmContext_t *fsm,
                              const WifiTelemetryCtx_t *wifi,
                              size_t queueDepth,
                              AnalyticsReport_t *out) {
    memset(out, 0, sizeof(AnalyticsReport_t));

    float imbalScore = clamp_f((bms->voltageImbalance / 0.60f) * 30.0f, 0.0f, 30.0f);
    if (bms->isImbalanceIncreasing) {
        imbalScore = clamp_f(imbalScore + 5.0f, 0.0f, 35.0f);
    }

    float freqRaw = ((float)fsm->failsafeTripCount * 10.0f) +
                    ((float)fsm->totalFaultEventCount * 2.5f) +
                    ((float)fsm->transitionCount * 1.5f);
    float faultScore = clamp_f(freqRaw, 0.0f, 35.0f);

    float socScore = 0.0f;
    if (bms->estimatedSoC < 15.0f) {
        socScore = 15.0f;
    } else if (bms->estimatedSoC < 25.0f || bms->estimatedSoC > 85.0f) {
        socScore = 8.0f;
    }

    float stateFloor = 0.0f;
    if (fsm->state == FSM_STATE_DEGRADED) {
        stateFloor = 25.0f;
        snprintf(out->riskBand, sizeof(out->riskBand), "MODERATE");
        snprintf(out->severityIcon, sizeof(out->severityIcon), "[WARN]");
    } else if (fsm->state == FSM_STATE_FAILSAFE) {
        stateFloor = 65.0f;
        snprintf(out->riskBand, sizeof(out->riskBand), "HIGH");
        snprintf(out->severityIcon, sizeof(out->severityIcon), "[ALERT]");
    } else if (fsm->state == FSM_STATE_SHUTDOWN) {
        stateFloor = 90.0f;
        snprintf(out->riskBand, sizeof(out->riskBand), "CRITICAL");
        snprintf(out->severityIcon, sizeof(out->severityIcon), "[CRIT]");
    } else {
        snprintf(out->riskBand, sizeof(out->riskBand), "LOW");
        snprintf(out->severityIcon, sizeof(out->severityIcon), "[OK]");
    }

    float hwPenalty = 0.0f;
    if (fsm->commFaultActive) hwPenalty += 8.0f;
    if (fsm->relayMismatch) hwPenalty += 7.0f;

    float composite = imbalScore + faultScore + socScore + hwPenalty;
    if (composite < stateFloor) {
        composite = stateFloor;
    }
    out->riskScore = clamp_f(composite, 0.0f, 100.0f);
    out->healthScore = clamp_f(100.0f - (out->riskScore * 0.85f), 5.0f, 100.0f);

    if (fsm->state == FSM_STATE_SHUTDOWN) {
        snprintf(out->recommendation, sizeof(out->recommendation),
                 "Halt pack & inspect Cell %u (%.2fV) / trips=%lu before reset",
                 bms->maxCellIndex, bms->maxVoltage, (unsigned long)fsm->failsafeTripCount);
    } else if (fsm->latchedFaultId == FAULT_ID_ADC_RANGE) {
        snprintf(out->recommendation, sizeof(out->recommendation),
                 "Check ADC wiring/pot range (1.0V-4.5V); Min C%u=%.2fV Max C%u=%.2fV",
                 bms->minCellIndex, bms->minVoltage, bms->maxCellIndex, bms->maxVoltage);
    } else if (fsm->latchedFaultId == FAULT_ID_ADC_FROZEN) {
        snprintf(out->recommendation, sizeof(out->recommendation),
                 "ADC sample stuck; verify analog input & sampling stability");
    } else if (fsm->latchedFaultId == FAULT_ID_CELL_OVERVOLT) {
        snprintf(out->recommendation, sizeof(out->recommendation),
                 "Stop charging; Cell %u at %.2fV exceeds %.2fV trip limit",
                 bms->maxCellIndex, bms->maxVoltage, CELL_OVER_VOLT_TRIP);
    } else if (fsm->latchedFaultId == FAULT_ID_CELL_UNDERVOLT) {
        snprintf(out->recommendation, sizeof(out->recommendation),
                 "Recharge/unload pack; Cell %u at %.2fV below %.2fV limit",
                 bms->minCellIndex, bms->minVoltage, CELL_UNDER_VOLT_TRIP);
    } else if (bms->voltageImbalance > bms->adaptiveThreshold) {
        snprintf(out->recommendation, sizeof(out->recommendation),
                 "Balance cells: dV=%.3fV (Weak C%u, Strong C%u)",
                 bms->voltageImbalance, bms->minCellIndex, bms->maxCellIndex);
    } else if (queueDepth > 10 || !wifi->ipAcquired) {
        snprintf(out->recommendation, sizeof(out->recommendation),
                 "Telemetry queued (%u); check Wi-Fi (%s) for FIFO replay",
                 (unsigned)queueDepth, wifi_sm_to_str(wifi->state));
    } else if (bms->estimatedSoC < 20.0f) {
        snprintf(out->recommendation, sizeof(out->recommendation),
                 "Low SoC (%.1f%%); schedule charging soon to avoid deep discharge",
                 bms->estimatedSoC);
    } else {
        snprintf(out->recommendation, sizeof(out->recommendation),
                 "Pack healthy; continue routine telemetry & load monitoring");
    }
}

static esp_err_t i2c_lcd_write_byte(uint8_t val) {
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (LCD_I2C_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, val | LCD_BIT_BL, true);
    i2c_master_stop(cmd);
    esp_err_t err = i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, pdMS_TO_TICKS(20));
    i2c_cmd_link_delete(cmd);
    return err;
}

static esp_err_t lcd_pulse_enable(uint8_t data) {
    esp_err_t err = i2c_lcd_write_byte(data | LCD_BIT_EN);
    if (err != ESP_OK) return err;
    ets_delay_us(1);
    err = i2c_lcd_write_byte(data & ~LCD_BIT_EN);
    ets_delay_us(50);
    return err;
}

static esp_err_t lcd_write_nibble(uint8_t nibble, uint8_t mode) {
    uint8_t data = (nibble & 0xF0) | mode;
    esp_err_t err = i2c_lcd_write_byte(data);
    if (err != ESP_OK) return err;
    return lcd_pulse_enable(data);
}

static esp_err_t lcd_send_cmd(uint8_t cmd) {
    esp_err_t err = lcd_write_nibble(cmd & 0xF0, 0);
    if (err != ESP_OK) return err;
    err = lcd_write_nibble((cmd << 4) & 0xF0, 0);
    if (err != ESP_OK) return err;
    if (cmd == 0x01 || cmd == 0x02) {
        ets_delay_us(1600);
    }
    return ESP_OK;
}

static esp_err_t lcd_send_char(char c) {
    esp_err_t err = lcd_write_nibble((uint8_t)c & 0xF0, LCD_BIT_RS);
    if (err != ESP_OK) return err;
    return lcd_write_nibble(((uint8_t)c << 4) & 0xF0, LCD_BIT_RS);
}

static esp_err_t lcd_set_cursor(uint8_t row, uint8_t col) {
    static const uint8_t rowOffsets[2] = {0x00, 0x40};
    return lcd_send_cmd(0x80 | (col + rowOffsets[row & 0x01]));
}

void lcd_engine_init(void) {
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ,
    };
    i2c_param_config(I2C_MASTER_NUM, &conf);
    i2c_driver_install(I2C_MASTER_NUM, conf.mode, 0, 0, 0);

    ets_delay_us(50000);
    lcd_write_nibble(0x30, 0);
    ets_delay_us(4500);
    lcd_write_nibble(0x30, 0);
    ets_delay_us(4500);
    lcd_write_nibble(0x30, 0);
    ets_delay_us(150);
    lcd_write_nibble(0x20, 0);

    lcd_send_cmd(0x28);
    lcd_send_cmd(0x0C);
    lcd_send_cmd(0x06);
    lcd_send_cmd(0x01);

    memset(&g_lcd, 0, sizeof(LCDEngine_t));
    for (int r = 0; r < LCD_ROWS; r++) {
        memset(g_lcd.prevScreen[r], ' ', LCD_COLS);
        g_lcd.prevScreen[r][LCD_COLS] = '\0';
        memset(g_lcd.nextScreen[r], ' ', LCD_COLS);
        g_lcd.nextScreen[r][LCD_COLS] = '\0';
    }
}

static void format_row_16(char *dest, const char *src) {
    int len = (int)strlen(src);
    for (int i = 0; i < LCD_COLS; i++) {
        dest[i] = (i < len) ? src[i] : ' ';
    }
    dest[LCD_COLS] = '\0';
}

static void lcd_flush_diff(void) {
    uint32_t charsChangedThisFrame = 0;
    esp_err_t lastErr = ESP_OK;

    for (uint8_t r = 0; r < LCD_ROWS; r++) {
        int lastColWritten = -2;
        for (uint8_t c = 0; c < LCD_COLS; c++) {
            if (g_lcd.nextScreen[r][c] != g_lcd.prevScreen[r][c]) {
                if ((int)c != lastColWritten + 1) {
                    lastErr = lcd_set_cursor(r, c);
                    if (lastErr != ESP_OK) goto done_flush;
                }
                lastErr = lcd_send_char(g_lcd.nextScreen[r][c]);
                if (lastErr != ESP_OK) goto done_flush;
                g_lcd.prevScreen[r][c] = g_lcd.nextScreen[r][c];
                lastColWritten = (int)c;
                charsChangedThisFrame++;
            }
        }
    }

done_flush:
    g_fsm.commFaultActive = (lastErr != ESP_OK);
    if (!g_fsm.commFaultActive) {
        g_lcd.totalCharsUpdated += charsChangedThisFrame;
        g_lcd.totalFramesRendered++;
    }
}

void lcd_engine_update(TickType_t nowTicks) {
    bool isOverrideState = (g_fsm.state == FSM_STATE_FAILSAFE || g_fsm.state == FSM_STATE_SHUTDOWN);
    bool immediateOverride = (isOverrideState && !g_lcd.overrideActive);
    g_lcd.overrideActive = isOverrideState;

    if (!isOverrideState) {
        if ((nowTicks - g_lcd.lastPageSwitchTick) >= pdMS_TO_TICKS(PAGE_ROTATE_MS)) {
            g_lcd.lastPageSwitchTick = nowTicks;
            g_lcd.currentPage = (g_lcd.currentPage + 1) % TOTAL_LCD_PAGES;
        }
    }

    if (!immediateOverride && (nowTicks - g_lcd.lastRefreshTick) < pdMS_TO_TICKS(LCD_REFRESH_MS)) {
        return;
    }
    g_lcd.lastRefreshTick = nowTicks;

    char line0[32];
    char line1[32];

    if (g_fsm.state == FSM_STATE_SHUTDOWN) {
        snprintf(line0, sizeof(line0), "SHUTDOWN RLY:OFF");
        snprintf(line1, sizeof(line1), "ID:%s", fsm_fault_to_str(g_fsm.latchedFaultId));
    } else if (g_fsm.state == FSM_STATE_FAILSAFE) {
        snprintf(line0, sizeof(line0), "FAILSAFE RLY:OFF");
        snprintf(line1, sizeof(line1), "%s", fsm_fault_to_str(g_fsm.latchedFaultId));
    } else {
        switch (g_lcd.currentPage) {
            case 0:
                snprintf(line0, sizeof(line0), "P1 BAT SoC:%3.0f%%", g_bms.estimatedSoC);
                snprintf(line1, sizeof(line1), "Avg:%.2fV RLY:%s",
                         g_bms.averageVoltage,
                         g_fsm.relayActualState ? "ON" : "OFF");
                break;

            case 1:
                snprintf(line0, sizeof(line0), "P2 C1:%.2f C2:%.2f",
                         g_bms.cellVoltages[0], g_bms.cellVoltages[1]);
                snprintf(line1, sizeof(line1), "   C3:%.2f C4:%.2f",
                         g_bms.cellVoltages[2], g_bms.cellVoltages[3]);
                break;

            case 2:
            default:
                snprintf(line0, sizeof(line0), "P3 ST:%s", fsm_state_to_str(g_fsm.state));
                snprintf(line1, sizeof(line1), "dV:%.3f Q:%u",
                         g_bms.voltageImbalance, (unsigned)g_telem.count);
                break;
        }
    }

    format_row_16(g_lcd.nextScreen[0], line0);
    format_row_16(g_lcd.nextScreen[1], line1);
    lcd_flush_diff();
}

void bms_init(void) {
    adc1_config_width(ADC_WIDTH_BIT_12);
    for (int i = 0; i < TOTAL_CELLS; i++) {
        adc1_config_channel_atten(CELL_CHANNELS[i], ADC_ATTEN_DB_11);
    }
}

void bms_update(BMSData_t *data) {
    float sumVoltage = 0.0f;
    data->minVoltage = 999.0f;
    data->maxVoltage = -999.0f;

    for (int i = 0; i < TOTAL_CELLS; i++) {
        int rawADC = adc1_get_raw(CELL_CHANNELS[i]);
        float voltage = ((float)rawADC / 4095.0f) * 4.2f;
        data->cellVoltages[i] = voltage;
        sumVoltage += voltage;

        if (voltage < data->minVoltage) {
            data->minVoltage = voltage;
            data->minCellIndex = (uint8_t)(i + 1);
        }
        if (voltage > data->maxVoltage) {
            data->maxVoltage = voltage;
            data->maxCellIndex = (uint8_t)(i + 1);
        }
    }

    data->averageVoltage = sumVoltage / (float)TOTAL_CELLS;
    float soc = ((data->averageVoltage - 3.0f) / 1.2f) * 100.0f;
    if (soc < 0.0f) soc = 0.0f;
    if (soc > 100.0f) soc = 100.0f;
    data->estimatedSoC = soc;

    float currentImbalance = data->maxVoltage - data->minVoltage;
    data->isImbalanceIncreasing = (currentImbalance > s_prevImbalance);
    data->voltageImbalance = currentImbalance;
    s_prevImbalance = currentImbalance;

    if (data->estimatedSoC > 80.0f || data->estimatedSoC < 20.0f) {
        data->adaptiveThreshold = 0.05f;
    } else {
        data->adaptiveThreshold = 0.15f;
    }
}

static void record_transition_history(FsmContext_t *fsm,
                                        FsmState_t oldState,
                                        FsmState_t newState,
                                        FaultId_t faultId,
                                        TickType_t nowTicks) {
    FaultHistoryEntry_t entry = {
        .seq = fsm->transitionCount,
        .timestampMs = (uint32_t)(nowTicks * portTICK_PERIOD_MS),
        .fromState = oldState,
        .toState = newState,
        .faultId = faultId
    };
    fsm->history[fsm->historyHead] = entry;
    fsm->historyHead = (fsm->historyHead + 1) % FAULT_HISTORY_CAP;
    if (fsm->historyCount < FAULT_HISTORY_CAP) {
        fsm->historyCount++;
    }
}

static void format_fault_history_summary(const FsmContext_t *fsm, char *out, size_t len) {
    if (fsm->historyCount == 0) {
        snprintf(out, len, "No transitions yet (Boot NORMAL)");
        return;
    }

    size_t showCount = (fsm->historyCount < 3) ? fsm->historyCount : 3;
    size_t startIdx = (fsm->historyHead + FAULT_HISTORY_CAP - showCount) % FAULT_HISTORY_CAP;

    size_t pos = 0;
    for (size_t i = 0; i < showCount && pos < len - 1; i++) {
        size_t idx = (startIdx + i) % FAULT_HISTORY_CAP;
        const FaultHistoryEntry_t *h = &fsm->history[idx];
        int written = snprintf(out + pos, len - pos,
                               "%s#%lu:%s->%s(%s)",
                               (i > 0) ? " | " : "",
                               (unsigned long)h->seq,
                               fsm_state_to_str(h->fromState),
                               fsm_state_to_str(h->toState),
                               fsm_fault_to_str(h->faultId));
        if (written < 0 || (size_t)written >= (len - pos)) break;
        pos += (size_t)written;
    }
}

static void apply_relay_command(FsmContext_t *fsm, bool engage) {
    fsm->relayCommandedOn = engage;
    gpio_set_level(RELAY_GPIO, engage ? 1 : 0);

    int pinLevel = gpio_get_level(RELAY_GPIO);
    fsm->relayActualState = (pinLevel != 0);
    fsm->relayMismatch = (fsm->relayActualState != fsm->relayCommandedOn);
}

static void log_fsm_transition(FsmContext_t *fsm,
                               FsmState_t oldState,
                               FsmState_t newState,
                               FaultId_t faultId,
                               TickType_t nowTicks) {
    fsm->transitionCount++;
    record_transition_history(fsm, oldState, newState, faultId, nowTicks);
    printf("[FSM_LOG #%lu @ %lu ms] Prev=%s -> New=%s | FaultID=%s | Relay=%s\n",
           (unsigned long)fsm->transitionCount,
           (unsigned long)(nowTicks * portTICK_PERIOD_MS),
           fsm_state_to_str(oldState),
           fsm_state_to_str(newState),
           fsm_fault_to_str(faultId),
           fsm->relayActualState ? "ON" : "OFF");
}

static FsmState_t lookup_next_state(FsmState_t current, FsmEvent_t evt) {
    for (size_t i = 0; i < FSM_TABLE_LEN; i++) {
        if (FSM_TRANSITION_TABLE[i].fromState == current &&
            FSM_TRANSITION_TABLE[i].event == evt) {
            return FSM_TRANSITION_TABLE[i].toState;
        }
    }
    return current;
}

static void commit_state_change(FsmContext_t *fsm,
                                FsmState_t nextState,
                                FaultId_t faultId,
                                TickType_t nowTicks) {
    if (nextState == fsm->state) {
        return;
    }
    FsmState_t old = fsm->state;
    fsm->prevState = old;
    fsm->state = nextState;

    if (faultId != FAULT_ID_NONE) {
        fsm->latchedFaultId = faultId;
        fsm->lastFaultId = faultId;
        fsm->totalFaultEventCount++;
    }

    if (nextState == FSM_STATE_FAILSAFE || nextState == FSM_STATE_SHUTDOWN) {
        apply_relay_command(fsm, false);
        fsm->recoveryTimerRunning = false;
        fsm->verifyCleanTicks = 0;
        if (nextState == FSM_STATE_FAILSAFE) {
            fsm->failsafeTripCount++;
        }
    } else if (nextState == FSM_STATE_DEGRADED) {
        if (old != FSM_STATE_FAILSAFE) {
            apply_relay_command(fsm, true);
        }
    } else if (nextState == FSM_STATE_NORMAL) {
        fsm->latchedFaultId = FAULT_ID_NONE;
        fsm->recoveryTimerRunning = false;
        fsm->verifyCleanTicks = 0;
        apply_relay_command(fsm, true);
    }

    log_fsm_transition(fsm, old, nextState,
                       (nextState == FSM_STATE_NORMAL) ? FAULT_ID_NONE : fsm->latchedFaultId,
                       nowTicks);
}

static FaultId_t isolate_critical_fault(FsmContext_t *fsm,
                                        const BMSData_t *data,
                                        bool buttonPressed) {
    if (fsm->commFaultActive) {
        return FAULT_ID_COMM_I2C_ERR;
    }
    if (fsm->relayMismatch) {
        return FAULT_ID_RELAY_MISMATCH;
    }

    for (int i = 0; i < TOTAL_CELLS; i++) {
        if (data->cellVoltages[i] < CELL_MIN_VALID_V || data->cellVoltages[i] > CELL_MAX_VALID_V) {
            return FAULT_ID_ADC_RANGE;
        }
    }

    for (int i = 0; i < TOTAL_CELLS; i++) {
        s_adcWindow[i][s_winIdx] = data->cellVoltages[i];
    }
    s_winIdx = (s_winIdx + 1) % FROZEN_WINDOW_SIZE;
    if (s_winCount < FROZEN_WINDOW_SIZE) {
        s_winCount++;
    }

    if (s_winCount == FROZEN_WINDOW_SIZE) {
        for (int i = 0; i < TOTAL_CELLS; i++) {
            float wMin = 999.0f;
            float wMax = -999.0f;
            for (int k = 0; k < FROZEN_WINDOW_SIZE; k++) {
                float v = s_adcWindow[i][k];
                if (v < wMin) wMin = v;
                if (v > wMax) wMax = v;
            }
            if ((wMax - wMin) <= FROZEN_EPSILON_V) {
                return FAULT_ID_ADC_FROZEN;
            }
        }
    }

    if (data->maxVoltage > CELL_OVER_VOLT_TRIP) {
        return FAULT_ID_CELL_OVERVOLT;
    }
    if (data->minVoltage < CELL_UNDER_VOLT_TRIP) {
        return FAULT_ID_CELL_UNDERVOLT;
    }
    if (buttonPressed || data->voltageImbalance > (data->adaptiveThreshold * IMBALANCE_FAILSAFE_FACTOR)) {
        return FAULT_ID_CELL_IMBALANCE;
    }

    return FAULT_ID_NONE;
}

static bool has_minor_degraded_condition(const BMSData_t *data) {
    return (data->voltageImbalance > (data->adaptiveThreshold * IMBALANCE_DEGRADE_RATIO));
}

static bool conditions_safe_for_recovery(const FsmContext_t *fsm,
                                         const BMSData_t *data,
                                         bool buttonPressed) {
    if (fsm->commFaultActive || fsm->relayMismatch || buttonPressed) {
        return false;
    }
    for (int i = 0; i < TOTAL_CELLS; i++) {
        if (data->cellVoltages[i] < CELL_MIN_VALID_V || data->cellVoltages[i] > CELL_MAX_VALID_V) {
            return false;
        }
    }
    if (data->maxVoltage > CELL_OVER_VOLT_CLR) {
        return false;
    }
    if (data->minVoltage < CELL_UNDER_VOLT_CLR) {
        return false;
    }
    if (data->voltageImbalance > (data->adaptiveThreshold * IMBALANCE_CLR_RATIO)) {
        return false;
    }
    return true;
}

void fsm_init(FsmContext_t *fsm) {
    memset(fsm, 0, sizeof(FsmContext_t));

    gpio_reset_pin(RELAY_GPIO);
    gpio_set_direction(RELAY_GPIO, GPIO_MODE_INPUT_OUTPUT);

    gpio_reset_pin(BUTTON_GPIO);
    gpio_set_direction(BUTTON_GPIO, GPIO_MODE_INPUT);
    gpio_pullup_en(BUTTON_GPIO);

    s_winIdx = 0;
    s_winCount = 0;

    fsm->state = FSM_STATE_NORMAL;
    fsm->prevState = FSM_STATE_NORMAL;
    fsm->latchedFaultId = FAULT_ID_NONE;
    fsm->lastFaultId = FAULT_ID_NONE;
    apply_relay_command(fsm, true);
}

void fsm_update(FsmContext_t *fsm, const BMSData_t *data, TickType_t nowTicks) {
    bool buttonPressed = (gpio_get_level(BUTTON_GPIO) == 0);

    apply_relay_command(fsm, fsm->relayCommandedOn);
    FaultId_t critFault = isolate_critical_fault(fsm, data, buttonPressed);

    if (fsm->state == FSM_STATE_SHUTDOWN) {
        apply_relay_command(fsm, false);
        return;
    }

    if (critFault != FAULT_ID_NONE) {
        fsm->latchedFaultId = critFault;
        fsm->lastFaultId = critFault;
        fsm->recoveryTimerRunning = false;
        fsm->verifyCleanTicks = 0;

        if (fsm->state == FSM_STATE_FAILSAFE &&
            fsm->failsafeTripCount >= MAX_FAILSAFE_TRIPS_SHUTDOWN) {
            FsmState_t next = lookup_next_state(fsm->state, FSM_EVT_SHUTDOWN_REQ);
            commit_state_change(fsm, next, critFault, nowTicks);
            return;
        }

        FsmState_t next = lookup_next_state(fsm->state, FSM_EVT_CRITICAL_FAULT);
        commit_state_change(fsm, next, critFault, nowTicks);
        return;
    }

    switch (fsm->state) {
        case FSM_STATE_FAILSAFE: {
            if (conditions_safe_for_recovery(fsm, data, buttonPressed)) {
                if (!fsm->recoveryTimerRunning) {
                    fsm->recoveryTimerRunning = true;
                    fsm->recoveryTimerStart = nowTicks;
                    fsm->verifyCleanTicks = 1;
                } else {
                    fsm->verifyCleanTicks++;
                    bool holdElapsed = ((nowTicks - fsm->recoveryTimerStart) >= pdMS_TO_TICKS(RECOVERY_HOLD_MS));
                    bool samplesVerified = (fsm->verifyCleanTicks >= RECOVERY_VERIFY_TICKS);

                    if (holdElapsed && samplesVerified) {
                        FsmState_t next = lookup_next_state(fsm->state, FSM_EVT_VERIFY_PASSED);
                        commit_state_change(fsm, next, FAULT_ID_NONE, nowTicks);
                    }
                }
            } else {
                fsm->recoveryTimerRunning = false;
                fsm->verifyCleanTicks = 0;
            }
            break;
        }

        case FSM_STATE_DEGRADED: {
            if (!has_minor_degraded_condition(data) &&
                data->voltageImbalance <= (data->adaptiveThreshold * IMBALANCE_CLR_RATIO)) {
                FsmState_t next = lookup_next_state(fsm->state, FSM_EVT_FAULT_CLEARED);
                commit_state_change(fsm, next, FAULT_ID_NONE, nowTicks);
            }
            break;
        }

        case FSM_STATE_NORMAL: {
            if (has_minor_degraded_condition(data)) {
                fsm->latchedFaultId = FAULT_ID_CELL_IMBALANCE;
                fsm->lastFaultId = FAULT_ID_CELL_IMBALANCE;
                FsmState_t next = lookup_next_state(fsm->state, FSM_EVT_MINOR_FAULT);
                commit_state_change(fsm, next, FAULT_ID_CELL_IMBALANCE, nowTicks);
            }
            break;
        }

        case FSM_STATE_SHUTDOWN:
        default:
            break;
    }
}

static void wifi_event_handler(void *arg,
                               esp_event_base_t event_base,
                               int32_t event_id,
                               void *event_data) {
    (void)arg;
    (void)event_data;

    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        g_wifi.ipAcquired = false;
        g_wifi.blynkReachable = false;
        if (g_wifi.state == WIFI_SM_CONNECTED || g_wifi.state == WIFI_SM_CONNECTING) {
            g_wifi.state = WIFI_SM_BACKOFF;
            g_wifi.backoffStartTick = xTaskGetTickCount();
            printf("[WIFI_SM] Disconnected -> BACKOFF (%lu ms)\n", (unsigned long)g_wifi.backoffMs);
        }
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        g_wifi.ipAcquired = true;
        g_wifi.state = WIFI_SM_CONNECTED;
        g_wifi.backoffMs = WIFI_BACKOFF_BASE_MS;
        wifi_ap_record_t apInfo;
        if (esp_wifi_sta_get_ap_info(&apInfo) == ESP_OK) {
            g_wifi.rssi = apInfo.rssi;
        }
        printf("[WIFI_SM] IP acquired -> CONNECTED | RSSI=%d dBm (%s)\n",
               g_wifi.rssi, rssi_quality_str(g_wifi.rssi, true));
    }
}

static void wifi_sm_init_driver_once(void) {
    if (s_wifiDriverStarted) return;

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }

    esp_netif_init();
    esp_event_loop_create_default();
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_wifi_init(&cfg);

    esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL);

    wifi_config_t wifi_cfg = {0};
    strncpy((char *)wifi_cfg.sta.ssid, WIFI_SSID, sizeof(wifi_cfg.sta.ssid) - 1);
    strncpy((char *)wifi_cfg.sta.password, WIFI_PASS, sizeof(wifi_cfg.sta.password) - 1);
    wifi_cfg.sta.threshold.authmode = WIFI_AUTH_OPEN;

    esp_wifi_set_mode(WIFI_MODE_STA);
    esp_wifi_set_config(WIFI_IF_STA, &wifi_cfg);
    esp_wifi_start();

    s_wifiDriverStarted = true;
}

void wifi_sm_update(WifiTelemetryCtx_t *wifi, TickType_t nowTicks) {
    if (wifi->state == WIFI_SM_INIT) {
        wifi->backoffMs = WIFI_BACKOFF_BASE_MS;
        wifi_sm_init_driver_once();
        wifi->state = WIFI_SM_CONNECTING;
        wifi->attemptStartTick = nowTicks;
        esp_wifi_connect();
        printf("[WIFI_SM] INIT -> CONNECTING\n");
    } else if (wifi->state == WIFI_SM_CONNECTING) {
        if (wifi->ipAcquired) {
            wifi->state = WIFI_SM_CONNECTED;
        } else if ((nowTicks - wifi->attemptStartTick) >= pdMS_TO_TICKS(WIFI_CONNECT_TIMEOUT_MS)) {
            esp_wifi_disconnect();
            wifi->state = WIFI_SM_BACKOFF;
            wifi->backoffStartTick = nowTicks;
            printf("[WIFI_SM] Connect timeout -> BACKOFF (%lu ms)\n", (unsigned long)wifi->backoffMs);
        }
    } else if (wifi->state == WIFI_SM_CONNECTED) {
        wifi_ap_record_t apInfo;
        if (esp_wifi_sta_get_ap_info(&apInfo) == ESP_OK) {
            wifi->rssi = apInfo.rssi;
        }
    } else if (wifi->state == WIFI_SM_BACKOFF) {
        if ((nowTicks - wifi->backoffStartTick) >= pdMS_TO_TICKS(wifi->backoffMs)) {
            wifi->state = WIFI_SM_CONNECTING;
            wifi->attemptStartTick = nowTicks;
            esp_wifi_connect();
            printf("[WIFI_SM] Backoff elapsed -> CONNECTING\n");

            uint32_t nextBackoff = wifi->backoffMs * 2;
            wifi->backoffMs = (nextBackoff > WIFI_BACKOFF_MAX_MS) ? WIFI_BACKOFF_MAX_MS : nextBackoff;
        }
    }
}

static bool queue_push_event(TelemetryEngine_t *telem, const TelemetryEvent_t *ev) {
    if (telem->count >= TELEMETRY_QUEUE_CAP) {
        telem->tail = (telem->tail + 1) % TELEMETRY_QUEUE_CAP;
        telem->count--;
        telem->droppedCount++;
    }
    telem->buf[telem->head] = *ev;
    telem->buf[telem->head].isQueued = true;
    telem->head = (telem->head + 1) % TELEMETRY_QUEUE_CAP;
    telem->count++;
    return true;
}

static bool queue_peek_oldest(const TelemetryEngine_t *telem, TelemetryEvent_t *out) {
    if (telem->count == 0) return false;
    *out = telem->buf[telem->tail];
    return true;
}

static void queue_pop_oldest(TelemetryEngine_t *telem) {
    if (telem->count == 0) return;
    telem->tail = (telem->tail + 1) % TELEMETRY_QUEUE_CAP;
    telem->count--;
}

static bool should_emit_event(TelemetryEngine_t *telem,
                             const BMSData_t *bms,
                             const FsmContext_t *fsm,
                             const WifiTelemetryCtx_t *wifi,
                             const AnalyticsReport_t *analytics,
                             TickType_t nowTicks,
                             char *outReason,
                             size_t reasonLen) {
    if (!telem->hasLastSnapshot) {
        snprintf(outReason, reasonLen, "BOOT_INIT");
        return true;
    }

    const TelemetryEvent_t *prev = &telem->lastSnapshot;

    if (fsm->state != prev->fsmState) {
        snprintf(outReason, reasonLen, "FSM_%s", fsm_state_to_str(fsm->state));
        return true;
    }
    if (fsm->latchedFaultId != prev->faultId) {
        snprintf(outReason, reasonLen, "FAULT_%s", fsm_fault_to_str(fsm->latchedFaultId));
        return true;
    }
    if (fsm->relayActualState != prev->relayOn) {
        snprintf(outReason, reasonLen, "RELAY_%s", fsm->relayActualState ? "ON" : "OFF");
        return true;
    }
    if (abs_f(analytics->riskScore - prev->analytics.riskScore) >= DELTA_RISK_EVENT) {
        snprintf(outReason, reasonLen, "RISK_DELTA");
        return true;
    }
    if (abs_f(bms->estimatedSoC - prev->estimatedSoC) >= DELTA_SOC_EVENT) {
        snprintf(outReason, reasonLen, "SOC_DELTA");
        return true;
    }
    if (abs_f(bms->voltageImbalance - prev->voltageImbalance) >= DELTA_IMBALANCE_EVENT) {
        snprintf(outReason, reasonLen, "IMBAL_DELTA");
        return true;
    }
    for (int i = 0; i < TOTAL_CELLS; i++) {
        if (abs_f(bms->cellVoltages[i] - prev->cellVoltages[i]) >= DELTA_CELL_VOLT_EVENT) {
            snprintf(outReason, reasonLen, "CELL%d_DELTA", i + 1);
            return true;
        }
    }
    if (wifi->ipAcquired && abs_f((float)(wifi->rssi - prev->rssi)) >= (float)DELTA_RSSI_EVENT) {
        snprintf(outReason, reasonLen, "RSSI_DELTA");
        return true;
    }
    if ((nowTicks - telem->lastHeartbeatTick) >= pdMS_TO_TICKS(TELEMETRY_HEARTBEAT_MS)) {
        snprintf(outReason, reasonLen, "HEARTBEAT");
        return true;
    }

    return false;
}

static void build_current_snapshot(TelemetryEvent_t *ev,
                                   const BMSData_t *bms,
                                   const FsmContext_t *fsm,
                                   const WifiTelemetryCtx_t *wifi,
                                   const AnalyticsReport_t *analytics,
                                   const char *reason,
                                   TickType_t nowTicks) {
    memset(ev, 0, sizeof(TelemetryEvent_t));
    ev->timestampMs = (uint32_t)(nowTicks * portTICK_PERIOD_MS);
    strncpy(ev->reason, reason, sizeof(ev->reason) - 1);
    for (int i = 0; i < TOTAL_CELLS; i++) {
        ev->cellVoltages[i] = bms->cellVoltages[i];
    }
    ev->averageVoltage = bms->averageVoltage;
    ev->estimatedSoC = bms->estimatedSoC;
    ev->voltageImbalance = bms->voltageImbalance;
    ev->minCellIndex = bms->minCellIndex;
    ev->minVoltage = bms->minVoltage;
    ev->maxCellIndex = bms->maxCellIndex;
    ev->maxVoltage = bms->maxVoltage;
    ev->relayOn = fsm->relayActualState;
    ev->fsmState = fsm->state;
    ev->faultId = fsm->latchedFaultId;
    ev->rssi = wifi->rssi;
    ev->isQueued = false;
    ev->analytics = *analytics;
}

static bool blynk_send_event(const TelemetryEvent_t *ev,
                             const FsmContext_t *fsm,
                             const WifiTelemetryCtx_t *wifi,
                             size_t currentQueueDepth) {
    if (!wifi->ipAcquired || wifi->state != WIFI_SM_CONNECTED) {
        return false;
    }

    char url[192];
    snprintf(url, sizeof(url), BLYNK_BATCH_URL_FMT, BLYNK_AUTH_TOKEN);

    uint32_t uptimeSec = ev->timestampMs / 1000U;
    char histBuf[220];
    format_fault_history_summary(fsm, histBuf, sizeof(histBuf));

    char v0[128], v1[96], v2[96], v3[32], v4[112], v5[96], v6[64], v7[96], v8[112], v9[144], v10[232], v11[32];

    snprintf(v0, sizeof(v0), "%s H:%.0f%% Up:%lus Flt:%lu St:%s",
             ev->analytics.severityIcon, ev->analytics.healthScore,
             (unsigned long)uptimeSec, (unsigned long)fsm->totalFaultEventCount,
             fsm_state_to_str(ev->fsmState));
    snprintf(v1, sizeof(v1), "C1:%.2f C2:%.2f C3:%.2f C4:%.2f",
             ev->cellVoltages[0], ev->cellVoltages[1], ev->cellVoltages[2], ev->cellVoltages[3]);
    snprintf(v2, sizeof(v2), "Weak:C%u(%.2fV) Strong:C%u(%.2fV)",
             ev->minCellIndex, ev->minVoltage, ev->maxCellIndex, ev->maxVoltage);
    snprintf(v3, sizeof(v3), "%s", ev->relayOn ? "ON" : "OFF");
    snprintf(v4, sizeof(v4), "%s %s | Fault:%s",
             ev->analytics.severityIcon, fsm_state_to_str(ev->fsmState),
             fsm_fault_to_str(ev->faultId));
    snprintf(v5, sizeof(v5), "WIFI_OK | RSSI:%d dBm (%s)",
             ev->rssi, rssi_quality_str(ev->rssi, true));
    snprintf(v6, sizeof(v6), "Q:%u/%u (Drop:%lu)",
             (unsigned)currentQueueDepth, (unsigned)TELEMETRY_QUEUE_CAP,
             (unsigned long)g_telem.droppedCount);
    snprintf(v7, sizeof(v7), "%s | Ev:%s @ %lums",
             ev->isQueued ? "QUEUED_REPLAY" : "LIVE",
             ev->reason, (unsigned long)ev->timestampMs);
    snprintf(v8, sizeof(v8), "Risk:%.1f/100 (%s) dV:%.3f",
             ev->analytics.riskScore, ev->analytics.riskBand, ev->voltageImbalance);
    snprintf(v9, sizeof(v9), "%s", ev->analytics.recommendation);
    snprintf(v10, sizeof(v10), "%s", histBuf);
    snprintf(v11, sizeof(v11), "%.1f", ev->analytics.riskScore);

    char body[1750];
    snprintf(body, sizeof(body),
             "{\"V0\":\"%s\",\"V1\":\"%s\",\"V2\":\"%s\",\"V3\":\"%s\","
             "\"V4\":\"%s\",\"V5\":\"%s\",\"V6\":\"%s\",\"V7\":\"%s\","
             "\"V8\":\"%s\",\"V9\":\"%s\",\"V10\":\"%s\",\"V11\":\"%s\"}",
             v0, v1, v2, v3, v4, v5, v6, v7, v8, v9, v10, v11);

    esp_http_client_config_t http_cfg = {
        .url = url,
        .method = HTTP_METHOD_POST,
        .timeout_ms = BLYNK_TX_TIMEOUT_MS,
    };

    esp_http_client_handle_t client = esp_http_client_init(&http_cfg);
    if (!client) return false;

    esp_http_client_set_header(client, "Content-Type", "application/json");
    esp_http_client_set_post_field(client, body, (int)strlen(body));

    esp_err_t err = esp_http_client_perform(client);
    int status = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);

    bool ok = (err == ESP_OK && status >= 200 && status < 300);
    g_wifi.blynkReachable = ok;
    return ok;
}

void telemetry_engine_init(TelemetryEngine_t *telem) {
    memset(telem, 0, sizeof(TelemetryEngine_t));
    telem->lastHeartbeatTick = xTaskGetTickCount();
}

void telemetry_engine_update(TelemetryEngine_t *telem,
                           const BMSData_t *bms,
                           const FsmContext_t *fsm,
                           WifiTelemetryCtx_t *wifi,
                           TickType_t nowTicks) {
    AnalyticsReport_t analytics;
    compute_analytics(bms, fsm, wifi, telem->count, &analytics);

    char reason[24];
    if (should_emit_event(telem, bms, fsm, wifi, &analytics, nowTicks, reason, sizeof(reason))) {
        TelemetryEvent_t ev;
        build_current_snapshot(&ev, bms, fsm, wifi, &analytics, reason, nowTicks);

        telem->lastSnapshot = ev;
        telem->hasLastSnapshot = true;
        telem->lastHeartbeatTick = nowTicks;

        if (telem->count == 0 && blynk_send_event(&ev, fsm, wifi, 0)) {
            telem->liveSentCount++;
            printf("[TELEM LIVE @ %lu ms] Reason=%s | State=%s | Risk=%.1f(%s) | Q=%u\n",
                   (unsigned long)ev.timestampMs, ev.reason,
                   fsm_state_to_str(ev.fsmState), ev.analytics.riskScore,
                   ev.analytics.riskBand, (unsigned)telem->count);
        } else {
            queue_push_event(telem, &ev);
            printf("[TELEM QUEUED @ %lu ms] Reason=%s | State=%s | Risk=%.1f(%s) | Q=%u/%u\n",
                   (unsigned long)ev.timestampMs, ev.reason,
                   fsm_state_to_str(ev.fsmState), ev.analytics.riskScore,
                   ev.analytics.riskBand, (unsigned)telem->count,
                   (unsigned)TELEMETRY_QUEUE_CAP);
        }
    }

    if (telem->count > 0 && wifi->ipAcquired && wifi->state == WIFI_SM_CONNECTED) {
        TelemetryEvent_t oldest;
        if (queue_peek_oldest(telem, &oldest)) {
            if (blynk_send_event(&oldest, fsm, wifi, telem->count - 1)) {
                queue_pop_oldest(telem);
                telem->queuedReplayedCount++;
                printf("[TELEM REPLAY @ %lu ms -> %lu ms] Reason=%s | RemQ=%u\n",
                       (unsigned long)oldest.timestampMs,
                       (unsigned long)(nowTicks * portTICK_PERIOD_MS),
                       oldest.reason, (unsigned)telem->count);
            }
        }
    }
}

void app_main(void) {
    printf("==================================================================\n");
    printf("  EV BMS TASK 6: ANALYTICS, RISK ENGINE & BLYNK V0-V11 SYNC\n");
    printf("==================================================================\n");

    bms_init();
    fsm_init(&g_fsm);
    lcd_engine_init();
    telemetry_engine_init(&g_telem);
    memset(&g_wifi, 0, sizeof(WifiTelemetryCtx_t));
    g_wifi.state = WIFI_SM_INIT;
    g_wifi.backoffMs = WIFI_BACKOFF_BASE_MS;

    TickType_t lastWake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(LOOP_PERIOD_MS);
    TickType_t lastStatusTick = 0;

    while (true) {
        TickType_t now = xTaskGetTickCount();

        bms_update(&g_bms);
        fsm_update(&g_fsm, &g_bms, now);
        lcd_engine_update(now);
        wifi_sm_update(&g_wifi, now);
        telemetry_engine_update(&g_telem, &g_bms, &g_fsm, &g_wifi, now);

        if ((now - lastStatusTick) >= pdMS_TO_TICKS(2000)) {
            lastStatusTick = now;
            AnalyticsReport_t cur;
            compute_analytics(&g_bms, &g_fsm, &g_wifi, g_telem.count, &cur);
            printf("[STAT @ %lu ms] State=%s | Health=%.0f%% | Risk=%.1f(%s) | Q=%u/%u | Adv: %s\n",
                   (unsigned long)(now * portTICK_PERIOD_MS),
                   fsm_state_to_str(g_fsm.state),
                   cur.healthScore, cur.riskScore, cur.riskBand,
                   (unsigned)g_telem.count, (unsigned)TELEMETRY_QUEUE_CAP,
                   cur.recommendation);
        }

        vTaskDelayUntil(&lastWake, period);
    }
}