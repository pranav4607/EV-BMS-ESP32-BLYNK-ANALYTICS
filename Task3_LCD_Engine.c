#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/adc.h"
#include "driver/gpio.h"
#include "driver/i2c.h"
#include "esp_system.h"

extern void ets_delay_us(uint32_t us);

// ============================================================================
// TASK 1: Scalable Compile-Time Constant (4 to 16 cells)
// ============================================================================
#define TOTAL_CELLS             4
#define MAX_SAFETY_CELLS        16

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
// TASK 2: Non-Blocking Safety, Relay & Window Anomaly Configuration
// ============================================================================
#define RELAY_GPIO              GPIO_NUM_19
#define BUTTON_GPIO             GPIO_NUM_18

#define LOOP_PERIOD_MS          50
#define DEBOUNCE_TRIP_MS        600
#define DEBOUNCE_CLEAR_MS       800
#define RECOVERY_TIME_MS        4000

#define CELL_MIN_VALID_V        1.00f
#define CELL_MAX_VALID_V        4.50f
#define CELL_OVER_VOLT_TRIP     4.15f
#define CELL_OVER_VOLT_CLR      4.02f
#define CELL_UNDER_VOLT_TRIP    3.10f
#define CELL_UNDER_VOLT_CLR     3.22f
#define IMBALANCE_CLR_RATIO     0.70f

#define SAFETY_WINDOW_SIZE      6
#define JUMP_SPIKE_THRESHOLD    0.65f
#define FROZEN_EPSILON_V        0.0001f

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

// ============================================================================
// TASK 3: Flicker-Free I2C LCD Engine Configuration (16x2 PCF8574 @ 0x27)
// ============================================================================
#define I2C_MASTER_NUM          I2C_NUM_0
#define I2C_MASTER_SDA_IO       GPIO_NUM_21
#define I2C_MASTER_SCL_IO       GPIO_NUM_22
#define I2C_MASTER_FREQ_HZ      100000
#define LCD_I2C_ADDR            0x27

#define LCD_COLS                16
#define LCD_ROWS                2
#define LCD_REFRESH_MS          250
#define PAGE_ROTATE_MS          3000
#define TOTAL_LCD_PAGES         3

#define LCD_BIT_RS              0x01
#define LCD_BIT_EN              0x04
#define LCD_BIT_BL              0x08

typedef struct {
  char prevScreen[LCD_ROWS][LCD_COLS + 1];
  char nextScreen[LCD_ROWS][LCD_COLS + 1];
  uint8_t currentPage;
  bool faultOverrideActive;
  TickType_t lastRefreshTick;
  TickType_t lastPageSwitchTick;
  uint32_t totalCharsUpdated;
  uint32_t totalFramesRendered;
} LCDEngine_t;

static BMSData_t g_bms;
static SafetyStatus_t g_safety;
static LCDEngine_t g_lcd;

static float s_prevImbalance = 0.0f;
static float s_window[MAX_SAFETY_CELLS][SAFETY_WINDOW_SIZE] = {{0}};
static int s_winIndex = 0;
static int s_winCount = 0;

static float abs_f(float x) {
  return (x < 0.0f) ? -x : x;
}

// ============================================================================
// String Helpers
// ============================================================================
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

static const char* lcd_page_name(uint8_t page) {
  switch (page) {
    case 0:  return "BAT_SOC";
    case 1:  return "CELL_V";
    case 2:  return "SYS_STAT";
    default: return "UNKNOWN";
  }
}

// ============================================================================
// Low-Level I2C HD44780 Driver (4-bit mode via PCF8574)
// ============================================================================
static void i2c_lcd_write_byte(uint8_t val) {
  i2c_cmd_handle_t cmd = i2c_cmd_link_create();
  i2c_master_start(cmd);
  i2c_master_write_byte(cmd, (LCD_I2C_ADDR << 1) | I2C_MASTER_WRITE, true);
  i2c_master_write_byte(cmd, val | LCD_BIT_BL, true);
  i2c_master_stop(cmd);
  i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, pdMS_TO_TICKS(20));
  i2c_cmd_link_delete(cmd);
}

static void lcd_pulse_enable(uint8_t data) {
  i2c_lcd_write_byte(data | LCD_BIT_EN);
  ets_delay_us(1);
  i2c_lcd_write_byte(data & ~LCD_BIT_EN);
  ets_delay_us(50);
}

static void lcd_write_nibble(uint8_t nibble, uint8_t mode) {
  uint8_t data = (nibble & 0xF0) | mode;
  i2c_lcd_write_byte(data);
  lcd_pulse_enable(data);
}

static void lcd_send_cmd(uint8_t cmd) {
  lcd_write_nibble(cmd & 0xF0, 0);
  lcd_write_nibble((cmd << 4) & 0xF0, 0);
  if (cmd == 0x01 || cmd == 0x02) {
    ets_delay_us(1600);
  }
}

static void lcd_send_char(char c) {
  lcd_write_nibble((uint8_t)c & 0xF0, LCD_BIT_RS);
  lcd_write_nibble(((uint8_t)c << 4) & 0xF0, LCD_BIT_RS);
}

static void lcd_set_cursor(uint8_t row, uint8_t col) {
  static const uint8_t rowOffsets[2] = {0x00, 0x40};
  lcd_send_cmd(0x80 | (col + rowOffsets[row & 0x01]));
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

  for (uint8_t r = 0; r < LCD_ROWS; r++) {
    int lastColWritten = -2;
    for (uint8_t c = 0; c < LCD_COLS; c++) {
      if (g_lcd.nextScreen[r][c] != g_lcd.prevScreen[r][c]) {
        if ((int)c != lastColWritten + 1) {
          lcd_set_cursor(r, c);
        }
        lcd_send_char(g_lcd.nextScreen[r][c]);
        g_lcd.prevScreen[r][c] = g_lcd.nextScreen[r][c];
        lastColWritten = (int)c;
        charsChangedThisFrame++;
      }
    }
  }

  g_lcd.totalCharsUpdated += charsChangedThisFrame;
  g_lcd.totalFramesRendered++;
}

void lcd_engine_update(TickType_t nowTicks) {
  bool isCriticalFault = (g_safety.state == STATE_FAULT_ACTIVE);

  bool immediateOverride = (isCriticalFault && !g_lcd.faultOverrideActive);
  g_lcd.faultOverrideActive = isCriticalFault;

  if (!isCriticalFault) {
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

  if (isCriticalFault) {
    const char *shortFault = "UNKNOWN FAULT";
    switch (g_safety.activeFault) {
      case FAULT_OVER_VOLTAGE:   shortFault = "OVER VOLTAGE!"; break;
      case FAULT_UNDER_VOLTAGE:  shortFault = "UNDER VOLTAGE!"; break;
      case FAULT_IMBALANCE:      shortFault = "CELL IMBALANCE!"; break;
      case FAULT_SENSOR_ANOMALY:
        if (g_safety.anomalyType == ANOMALY_FROZEN)           shortFault = "SNSR FROZEN!";
        else if (g_safety.anomalyType == ANOMALY_OUT_OF_RANGE) shortFault = "SNSR RANGE ERR!";
        else                                                   shortFault = "SNSR SPIKE ERR!";
        break;
      default: break;
    }
    snprintf(line0, sizeof(line0), "!FAULT! RLY:OFF");
    snprintf(line1, sizeof(line1), "%s", shortFault);
  } else {
    switch (g_lcd.currentPage) {
      case 0:
        snprintf(line0, sizeof(line0), "P1 BAT SoC:%3.0f%%", g_bms.estimatedSoC);
        snprintf(line1, sizeof(line1), "Avg:%.2fV RLY:%s",
                 g_bms.averageVoltage,
                 g_safety.relayEngaged ? "ON" : "OFF");
        break;

      case 1:
        snprintf(line0, sizeof(line0), "P2 C1:%.2f C2:%.2f",
                 g_bms.cellVoltages[0], g_bms.cellVoltages[1]);
        snprintf(line1, sizeof(line1), "   C3:%.2f C4:%.2f",
                 g_bms.cellVoltages[2], g_bms.cellVoltages[3]);
        break;

      case 2:
      default:
        snprintf(line0, sizeof(line0), "P3 ST:%s",
                 (g_safety.state == STATE_RECOVERY_WAIT) ? "RECOVERING" : "NORMAL");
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
// TASK 1 + TASK 2 Core Functions
// ============================================================================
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
      float stepDiff = abs_f(currV - prevV);
      float meanDiff = abs_f(currV - mean);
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
  printf("  EV BMS TASK 1 + 2 + 3: FLICKER-FREE LCD DISPLAY       \n");
  printf("========================================================\n");

  bms_init();
  safety_init(&g_safety);
  lcd_engine_init();

  TickType_t lastWake = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(LOOP_PERIOD_MS);
  TickType_t lastLogTick = 0;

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
    lcd_engine_update(now);

    if ((now - lastLogTick) >= pdMS_TO_TICKS(1000)) {
      lastLogTick = now;
      printf("[BMS @ %lu ms] Page=%u(%s) | State=%s | Fault=%s | C1=%.2f C2=%.2f C3=%.2f C4=%.2f | dV=%.3f | Chars=%lu\n",
             (unsigned long)(now * portTICK_PERIOD_MS),
             g_lcd.currentPage + 1,
             lcd_page_name(g_lcd.currentPage),
             safety_state_to_str(g_safety.state),
             safety_fault_to_str(g_safety.activeFault),
             g_bms.cellVoltages[0], g_bms.cellVoltages[1],
             g_bms.cellVoltages[2], g_bms.cellVoltages[3],
             g_bms.voltageImbalance,
             (unsigned long)g_lcd.totalCharsUpdated);
    }

    vTaskDelayUntil(&lastWake, period);
  }
}