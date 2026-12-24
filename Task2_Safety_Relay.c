#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/adc.h"
#include "driver/gpio.h"
#include "esp_system.h"

// ============================================================================
// TASK 1: Scalable Compile-Time Constant (4 to 16 cells)
// ============================================================================
#define TOTAL_CELLS             4
#define MAX_SAFETY_CELLS        16

// ESP32 ADC1 Channels: GPIO 34 (CH6), GPIO 35 (CH7), GPIO 32 (CH4), GPIO 33 (CH5)
static const adc1_channel_t CELL_CHANNELS[TOTAL_CELLS] = {
    ADC1_CHANNEL_6,
    ADC1_CHANNEL_7,
    ADC1_CHANNEL_4,
    ADC1_CHANNEL_5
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
// TASK 2: Non-Blocking Safety, Relay & Window Anomaly Configuration
// ============================================================================
#define RELAY_GPIO              GPIO_NUM_19
#define BUTTON_GPIO             GPIO_NUM_18

#define LOOP_PERIOD_MS          200
#define DEBOUNCE_TRIP_MS        600
#define DEBOUNCE_CLEAR_MS       800
#define RECOVERY_TIME_MS        4000

#define CELL_MIN_VALID_V        2.50f
#define CELL_MAX_VALID_V        4.50f
#define CELL_OVER_VOLT_TRIP     4.15f
#define CELL_OVER_VOLT_CLR      4.02f
#define CELL_UNDER_VOLT_TRIP    3.10f
#define CELL_UNDER_VOLT_CLR     3.22f
#define IMBALANCE_CLR_RATIO     0.70f

#define SAFETY_WINDOW_SIZE      6
#define JUMP_SPIKE_THRESHOLD    0.65f
#define FROZEN_EPSILON_V        0.003f

typedef enum {
    STATE_NORMAL = 0,
    STATE_FAULT_ACTIVE,
    STATE_RECOVERY_WAIT
} SafetyState_t;

typedef enum {
    FAULT_NONE = 0,
    FAULT_OVER_VOLTAGE,
    FAULT_UNDER_VOLTAGE,
    FAULT_IMBALANCE,
    FAULT_SENSOR_ANOMALY
} FaultType_t;

typedef enum {
    ANOMALY_NONE = 0,
    ANOMALY_FROZEN,
    ANOMALY_OUT_OF_RANGE,
    ANOMALY_UNREALISTIC_JUMP
} AnomalyType_t;

typedef struct {
    SafetyState_t state;
    FaultType_t activeFault;
    AnomalyType_t anomalyType;
    bool relayEngaged;
    bool sensorAnomalyDetected;
    TickType_t tripDebounceStart;
    bool tripDebounceActive;
    TickType_t clearDebounceStart;
    bool clearDebounceActive;
    TickType_t recoveryStartTick;
} SafetyStatus_t;

static BMSData_t g_bms;
static SafetyStatus_t g_safety;
static float s_prevImbalance = 0.0f;

static float s_window[MAX_SAFETY_CELLS][SAFETY_WINDOW_SIZE] = {{0}};
static int s_winIndex = 0;
static int s_winCount = 0;

const char* safety_state_to_str(SafetyState_t s) {
    switch (s) {
        case STATE_NORMAL:        return "NORMAL";
        case STATE_FAULT_ACTIVE:  return "FAULT_ACTIVE";
        case STATE_RECOVERY_WAIT: return "RECOVERY_WAIT";
        default:                  return "UNKNOWN";
    }
}

const char* safety_fault_to_str(FaultType_t f) {
    switch (f) {
        case FAULT_NONE:           return "NONE";
        case FAULT_OVER_VOLTAGE:   return "OVER_VOLTAGE";
        case FAULT_UNDER_VOLTAGE:  return "UNDER_VOLTAGE";
        case FAULT_IMBALANCE:      return "IMBALANCE";
        case FAULT_SENSOR_ANOMALY: return "SENSOR_ANOMALY";
        default:                   return "UNKNOWN";
    }
}

const char* safety_anomaly_to_str(AnomalyType_t a) {
    switch (a) {
        case ANOMALY_NONE:             return "NONE";
        case ANOMALY_FROZEN:           return "FROZEN_READING";
        case ANOMALY_OUT_OF_RANGE:     return "OUT_OF_RANGE";
        case ANOMALY_UNREALISTIC_JUMP: return "UNREALISTIC_JUMP";
        default:                       return "UNKNOWN";
    }
}

static void set_relay_output(SafetyStatus_t *status, bool engage) {
    status->relayEngaged = engage;
    gpio_set_level(RELAY_GPIO, engage ? 1 : 0);
}

static void log_state_transition(SafetyStatus_t *status,
                                 SafetyState_t oldState,
                                 SafetyState_t newState,
                                 TickType_t nowTicks) {
    printf("[TRANSITION @ %lu ms] %s -> %s | Fault: %s | Anomaly: %s | Relay: %s\n",
           (unsigned long)(nowTicks * portTICK_PERIOD_MS),
           safety_state_to_str(oldState),
           safety_state_to_str(newState),
           safety_fault_to_str(status->activeFault),
           safety_anomaly_to_str(status->anomalyType),
           status->relayEngaged ? "ENGAGED" : "TRIPPED");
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

void safety_init(SafetyStatus_t *status) {
    gpio_reset_pin(RELAY_GPIO);
    gpio_set_direction(RELAY_GPIO, GPIO_MODE_OUTPUT);

    gpio_reset_pin(BUTTON_GPIO);
    gpio_set_direction(BUTTON_GPIO, GPIO_MODE_INPUT);
    gpio_pullup_en(BUTTON_GPIO);

    status->state = STATE_NORMAL;
    status->activeFault = FAULT_NONE;
    status->anomalyType = ANOMALY_NONE;
    status->sensorAnomalyDetected = false;
    status->tripDebounceActive = false;
    status->tripDebounceStart = 0;
    status->clearDebounceActive = false;
    status->clearDebounceStart = 0;
    status->recoveryStartTick = 0;

    s_winIndex = 0;
    s_winCount = 0;

    set_relay_output(status, true);
}

static AnomalyType_t detect_anomaly(SafetyStatus_t *status,
                                    const float *cellVoltages,
                                    uint8_t totalCells) {
    uint8_t n = (totalCells > MAX_SAFETY_CELLS) ? MAX_SAFETY_CELLS : totalCells;

    for (uint8_t i = 0; i < n; i++) {
        if (cellVoltages[i] < CELL_MIN_VALID_V || cellVoltages[i] > CELL_MAX_VALID_V) {
            status->sensorAnomalyDetected = true;
            status->anomalyType = ANOMALY_OUT_OF_RANGE;
            return ANOMALY_OUT_OF_RANGE;
        }
    }

    for (uint8_t i = 0; i < n; i++) {
        s_window[i][s_winIndex] = cellVoltages[i];
    }
    s_winIndex = (s_winIndex + 1) % SAFETY_WINDOW_SIZE;
    if (s_winCount < SAFETY_WINDOW_SIZE) {
        s_winCount++;
    }

    if (s_winCount >= 2) {
        int currIdx = (s_winIndex - 1 + SAFETY_WINDOW_SIZE) % SAFETY_WINDOW_SIZE;
        int prevIdx = (s_winIndex - 2 + SAFETY_WINDOW_SIZE) % SAFETY_WINDOW_SIZE;

        for (uint8_t i = 0; i < n; i++) {
            float currV = s_window[i][currIdx];
            float prevV = s_window[i][prevIdx];

            float sum = 0.0f;
            float wMin = 999.0f;
            float wMax = -999.0f;

            for (int k = 0; k < s_winCount; k++) {
                float val = s_window[i][k];
                sum += val;
                if (val < wMin) wMin = val;
                if (val > wMax) wMax = val;
            }

            float mean = sum / (float)s_winCount;
            float stepDiff = fabsf(currV - prevV);
            float meanDiff = fabsf(currV - mean);
            float spread = wMax - wMin;

            if (meanDiff > JUMP_SPIKE_THRESHOLD && stepDiff > (JUMP_SPIKE_THRESHOLD * 0.75f)) {
                status->sensorAnomalyDetected = true;
                status->anomalyType = ANOMALY_UNREALISTIC_JUMP;
                return ANOMALY_UNREALISTIC_JUMP;
            }

            if (s_winCount == SAFETY_WINDOW_SIZE && spread < FROZEN_EPSILON_V) {
                status->sensorAnomalyDetected = true;
                status->anomalyType = ANOMALY_FROZEN;
                return ANOMALY_FROZEN;
            }
        }
    }

    status->sensorAnomalyDetected = false;
    status->anomalyType = ANOMALY_NONE;
    return ANOMALY_NONE;
}

static FaultType_t get_instant_fault(AnomalyType_t anomaly,
                                     bool buttonPressed,
                                     float minVoltage,
                                     float maxVoltage,
                                     float voltageImbalance,
                                     float adaptiveThreshold) {
    if (anomaly != ANOMALY_NONE) {
        return FAULT_SENSOR_ANOMALY;
    }
    if (buttonPressed) {
        return FAULT_IMBALANCE;
    }
    if (maxVoltage > CELL_OVER_VOLT_TRIP) {
        return FAULT_OVER_VOLTAGE;
    }
    if (minVoltage < CELL_UNDER_VOLT_TRIP) {
        return FAULT_UNDER_VOLTAGE;
    }
    if (voltageImbalance > adaptiveThreshold) {
        return FAULT_IMBALANCE;
    }
    return FAULT_NONE;
}

static bool cleared_with_hysteresis(const SafetyStatus_t *status,
                                   bool buttonPressed,
                                   float minVoltage,
                                   float maxVoltage,
                                   float voltageImbalance,
                                   float adaptiveThreshold) {
    if (status->sensorAnomalyDetected || buttonPressed) {
        return false;
    }

    switch (status->activeFault) {
        case FAULT_OVER_VOLTAGE:
            return (maxVoltage <= CELL_OVER_VOLT_CLR);
        case FAULT_UNDER_VOLTAGE:
            return (minVoltage >= CELL_UNDER_VOLT_CLR);
        case FAULT_IMBALANCE:
            return (voltageImbalance <= (adaptiveThreshold * IMBALANCE_CLR_RATIO));
        case FAULT_SENSOR_ANOMALY:
            return !status->sensorAnomalyDetected;
        case FAULT_NONE:
        default:
            return true;
    }
}

void safety_update(SafetyStatus_t *status,
                   const float *cellVoltages,
                   uint8_t totalCells,
                   float minVoltage,
                   float maxVoltage,
                   float voltageImbalance,
                   float adaptiveThreshold,
                   TickType_t nowTicks) {
    AnomalyType_t anomaly = detect_anomaly(status, cellVoltages, totalCells);
    bool buttonPressed = (gpio_get_level(BUTTON_GPIO) == 0);

    FaultType_t faultNow = get_instant_fault(anomaly, buttonPressed,
                                            minVoltage, maxVoltage,
                                            voltageImbalance, adaptiveThreshold);
    SafetyState_t prevState = status->state;

    switch (status->state) {
        case STATE_NORMAL:
            set_relay_output(status, true);
            status->clearDebounceActive = false;

            if (faultNow != FAULT_NONE) {
                if (!status->tripDebounceActive) {
                    status->tripDebounceActive = true;
                    status->tripDebounceStart = nowTicks;
                } else if ((nowTicks - status->tripDebounceStart) >= pdMS_TO_TICKS(DEBOUNCE_TRIP_MS)) {
                    status->tripDebounceActive = false;
                    status->activeFault = faultNow;
                    status->state = STATE_FAULT_ACTIVE;
                    set_relay_output(status, false);
                    log_state_transition(status, prevState, status->state, nowTicks);
                }
            } else {
                status->tripDebounceActive = false;
            }
            break;

        case STATE_FAULT_ACTIVE:
            set_relay_output(status, false);
            status->tripDebounceActive = false;

            if (faultNow != FAULT_NONE && status->activeFault != faultNow) {
                if (faultNow == FAULT_SENSOR_ANOMALY) {
                    FaultType_t oldF = status->activeFault;
                    status->activeFault = faultNow;
                    printf("[FAULT SHIFT @ %lu ms] %s -> %s\n",
                           (unsigned long)(nowTicks * portTICK_PERIOD_MS),
                           safety_fault_to_str(oldF),
                           safety_fault_to_str(status->activeFault));
                }
            }

            if (cleared_with_hysteresis(status, buttonPressed,
                                        minVoltage, maxVoltage,
                                        voltageImbalance, adaptiveThreshold)) {
                if (!status->clearDebounceActive) {
                    status->clearDebounceActive = true;
                    status->clearDebounceStart = nowTicks;
                } else if ((nowTicks - status->clearDebounceStart) >= pdMS_TO_TICKS(DEBOUNCE_CLEAR_MS)) {
                    status->clearDebounceActive = false;
                    status->recoveryStartTick = nowTicks;
                    status->state = STATE_RECOVERY_WAIT;
                    log_state_transition(status, prevState, status->state, nowTicks);
                }
            } else {
                status->clearDebounceActive = false;
            }
            break;

        case STATE_RECOVERY_WAIT:
            set_relay_output(status, false);

            if (faultNow != FAULT_NONE) {
                status->activeFault = faultNow;
                status->state = STATE_FAULT_ACTIVE;
                status->clearDebounceActive = false;
                log_state_transition(status, prevState, status->state, nowTicks);
                break;
            }

            if ((nowTicks - status->recoveryStartTick) >= pdMS_TO_TICKS(RECOVERY_TIME_MS)) {
                status->activeFault = FAULT_NONE;
                status->anomalyType = ANOMALY_NONE;
                status->state = STATE_NORMAL;
                set_relay_output(status, true);
                log_state_transition(status, prevState, status->state, nowTicks);
            }
            break;
    }
}

void app_main(void) {
    printf("========================================================\n");
    printf("  EV BMS TASK 1 + TASK 2: SAFETY & RELAY CONTROLLER     \n");
    printf("========================================================\n");

    bms_init();
    safety_init(&g_safety);

    TickType_t lastWake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(LOOP_PERIOD_MS);

    while (true) {
        TickType_t now = xTaskGetTickCount();

        bms_update(&g_bms);
        safety_update(&g_safety,
                      g_bms.cellVoltages,
                      TOTAL_CELLS,
                      g_bms.minVoltage,
                      g_bms.maxVoltage,
                      g_bms.voltageImbalance,
                      g_bms.adaptiveThreshold,
                      now);

        printf("[BMS @ %lu ms] State=%-13s | Fault=%-14s | Anomaly=%-16s | Relay=%s\n",
               (unsigned long)(now * portTICK_PERIOD_MS),
               safety_state_to_str(g_safety.state),
               safety_fault_to_str(g_safety.activeFault),
               safety_anomaly_to_str(g_safety.anomalyType),
               g_safety.relayEngaged ? "ON " : "OFF");

        printf("   Cells: C1=%.2fV C2=%.2fV C3=%.2fV C4=%.2fV | SoC=%.1f%% | dV=%.3fV (Thr=%.2fV)\n",
               g_bms.cellVoltages[0], g_bms.cellVoltages[1],
               g_bms.cellVoltages[2], g_bms.cellVoltages[3],
               g_bms.estimatedSoC, g_bms.voltageImbalance, g_bms.adaptiveThreshold);

        vTaskDelayUntil(&lastWake, period);
    }
}