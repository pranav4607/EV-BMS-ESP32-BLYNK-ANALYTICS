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
#include "esp_system.h"

extern void ets_delay_us(uint32_t us);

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
#define RECOVERY_VERIFY_TICKS       20      // 20 * 50ms = 1000ms continuous clean verification
#define MAX_FAILSAFE_TRIPS_SHUTDOWN 5       // Escalate to SHUTDOWN if repeated trips occur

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

    // SHUTDOWN is terminal unless reset/re-initialized
    { FSM_STATE_SHUTDOWN, FSM_EVT_NONE,           FSM_STATE_SHUTDOWN }
};

#define FSM_TABLE_LEN (sizeof(FSM_TRANSITION_TABLE) / sizeof(FSM_TRANSITION_TABLE[0]))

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
    uint32_t transitionCount;
    uint32_t verifyCleanTicks;
    TickType_t recoveryTimerStart;
    bool recoveryTimerRunning;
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

static BMSData_t g_bms;
static FsmContext_t g_fsm;
static LCDEngine_t g_lcd;

static float s_prevImbalance = 0.0f;
static float s_adcWindow[MAX_SAFETY_CELLS][FROZEN_WINDOW_SIZE] = {{0}};
static int s_winIdx = 0;
static int s_winCount = 0;

// ============================================================================
// String Helpers
// ============================================================================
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

static const char* lcd_page_name(uint8_t page) {
    switch (page) {
        case 0:  return "BAT_SOC";
        case 1:  return "CELL_V";
        case 2:  return "FSM_STAT";
        default: return "UNKNOWN";
    }
}

// ============================================================================
// Low-Level I2C HD44780 Driver with Error Tracking
// ============================================================================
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
                snprintf(line1, sizeof(line1), "dV:%.3f Lim:%.2f",
                         g_bms.voltageImbalance, g_bms.adaptiveThreshold);
                break;
        }
    }

    format_row_16(g_lcd.nextScreen[0], line0);
    format_row_16(g_lcd.nextScreen[1], line1);
    lcd_flush_diff();
}

// ============================================================================
// TASK 1: Telemetry Acquisition
// ============================================================================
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

// ============================================================================
// TASK 4: Deterministic FSM, Fault Isolation & Structured Recovery
// ============================================================================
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

void app_main(void) {
    printf("========================================================\n");
    printf("  EV BMS TASK 4: DETERMINISTIC FSM & STRUCTURED RECOVERY\n");
    printf("========================================================\n");

    bms_init();
    fsm_init(&g_fsm);
    lcd_engine_init();

    TickType_t lastWake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(LOOP_PERIOD_MS);
    TickType_t lastLogTick = 0;

    while (true) {
        TickType_t now = xTaskGetTickCount();

        bms_update(&g_bms);
        fsm_update(&g_fsm, &g_bms, now);
        lcd_engine_update(now);

        if ((now - lastLogTick) >= pdMS_TO_TICKS(1000)) {
            lastLogTick = now;
            printf("[BMS @ %lu ms] Page=%u(%s) | State=%s | LatchedFault=%s | Verify=%lu | C1=%.2f C2=%.2f C3=%.2f C4=%.2f | dV=%.3f\n",
                   (unsigned long)(now * portTICK_PERIOD_MS),
                   g_lcd.currentPage + 1,
                   lcd_page_name(g_lcd.currentPage),
                   fsm_state_to_str(g_fsm.state),
                   fsm_fault_to_str(g_fsm.latchedFaultId),
                   (unsigned long)g_fsm.verifyCleanTicks,
                   g_bms.cellVoltages[0], g_bms.cellVoltages[1],
                   g_bms.cellVoltages[2], g_bms.cellVoltages[3],
                   g_bms.voltageImbalance);
        }

        vTaskDelayUntil(&lastWake, period);
    }
}