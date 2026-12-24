#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>


#define BMS_CONFIG_CELL_COUNT           4U 
#define BMS_TREND_FILTER_THRESHOLD_MV   2U

typedef enum {
    BMS_TREND_STABLE,
    BMS_TREND_INCREASING,
    BMS_TREND_DECREASING
} bms_trend_t;

typedef struct {
    uint16_t voltage_mv;        
    uint16_t temperature_c_x10; 
} bms_cell_t;

typedef struct {
    uint16_t total_voltage_mv;
    uint16_t average_voltage_mv;
    uint16_t min_voltage_mv;
    uint16_t max_voltage_mv;
    uint8_t  min_cell_index;
    uint8_t  max_cell_index;
    uint16_t voltage_imbalance_mv;
    bms_trend_t imbalance_trend;
    bool     imbalance_fault_triggered;
} bms_metrics_t;

typedef struct {
    uint8_t  soc_percentage;    
    int32_t  pack_current_ma;   
} bms_state_inputs_t;

typedef struct {
    bms_cell_t          cells[BMS_CONFIG_CELL_COUNT];
    bms_metrics_t       metrics;
    bms_state_inputs_t  inputs;
    uint16_t            prev_imbalance_mv;
} bms_instance_t;

static uint16_t Calculate_Adaptive_Threshold(const bms_state_inputs_t *const inputs) {
    uint16_t base_threshold_mv = 50U; 

    if ((inputs->soc_percentage < 15U) || (inputs->soc_percentage > 85U)) {
        base_threshold_mv += 40U; 
    }

    if (inputs->pack_current_ma < -60000) {
        base_threshold_mv += 35U; 
    } else if (inputs->pack_current_ma < -20000) {
        base_threshold_mv += 15U; 
    }

    return base_threshold_mv;
}

void BMS_Init(bms_instance_t *const instance) {
    if (instance != NULL) {
        for (uint32_t i = 0U; i < BMS_CONFIG_CELL_COUNT; i++) {
            instance->cells[i].voltage_mv = 0U;
            instance->cells[i].temperature_c_x10 = 250; 
        }
        instance->metrics.total_voltage_mv = 0U;
        instance->metrics.voltage_imbalance_mv = 0U;
        instance->metrics.imbalance_trend = BMS_TREND_STABLE;
        instance->metrics.imbalance_fault_triggered = false;
        instance->prev_imbalance_mv = 0U;
    }
}

void BMS_UpdateInputs(bms_instance_t *const instance, const bms_cell_t *const new_cells, const bms_state_inputs_t *const raw_inputs) {
    if ((instance != NULL) && (new_cells != NULL) && (raw_inputs != NULL)) {
        for (uint32_t i = 0U; i < BMS_CONFIG_CELL_COUNT; i++) {
            instance->cells[i] = new_cells[i];
        }
        instance->inputs = *raw_inputs;
    }
}

void BMS_Process(bms_instance_t *const instance) {
    if (instance != NULL) {
        uint32_t sum_voltage = 0U;
        uint16_t min_v = 0xFFFFU;
        uint16_t max_v = 0U;
        uint8_t  min_idx = 0U;
        uint8_t  max_idx = 0U;
        uint16_t dynamic_threshold;

        for (uint32_t i = 0U; i < BMS_CONFIG_CELL_COUNT; i++) {
            uint16_t v = instance->cells[i].voltage_mv;
            sum_voltage += v;

            if (v < min_v) {
                min_v = v;
                min_idx = (uint8_t)i;
            }
            if (v > max_v) {
                max_v = v;
                max_idx = (uint8_t)i;
            }
        }

        instance->metrics.total_voltage_mv = (uint16_t)sum_voltage;
        instance->metrics.average_voltage_mv = (uint16_t)(sum_voltage / BMS_CONFIG_CELL_COUNT);
        instance->metrics.min_voltage_mv = min_v;
        instance->metrics.max_voltage_mv = max_v;
        instance->metrics.min_cell_index = min_idx;
        instance->metrics.max_cell_index = max_idx;
        
        uint16_t current_imbalance = max_v - min_v;
        instance->metrics.voltage_imbalance_mv = current_imbalance;

        if (current_imbalance > instance->prev_imbalance_mv) {
            if ((current_imbalance - instance->prev_imbalance_mv) > BMS_TREND_FILTER_THRESHOLD_MV) {
                instance->metrics.imbalance_trend = BMS_TREND_INCREASING;
            }
        } else if (current_imbalance < instance->prev_imbalance_mv) {
            if ((instance->prev_imbalance_mv - current_imbalance) > BMS_TREND_FILTER_THRESHOLD_MV) {
                instance->metrics.imbalance_trend = BMS_TREND_DECREASING;
            }
        } else {
            instance->metrics.imbalance_trend = BMS_TREND_STABLE;
        }

        dynamic_threshold = Calculate_Adaptive_Threshold(&(instance->inputs));
        if (current_imbalance > dynamic_threshold) {
            instance->metrics.imbalance_fault_triggered = true;
        } else {
            instance->metrics.imbalance_fault_triggered = false;
        }

        instance->prev_imbalance_mv = current_imbalance;
    }
}
bms_instance_t my_bms;
bms_cell_t simulated_cells[BMS_CONFIG_CELL_COUNT];
bms_state_inputs_t operational_inputs;

void app_main(void) {
    BMS_Init(&my_bms);
    printf("--- ESP-IDF BMS Engine Engine Active ---\n");
    operational_inputs.soc_percentage = 50;     
    operational_inputs.pack_current_ma = -5000; 

    simulated_cells[0].voltage_mv = 3600;
    simulated_cells[1].voltage_mv = 3680;
    simulated_cells[2].voltage_mv = 3590;
    simulated_cells[3].voltage_mv = 3610;

    for(int i = 0; i < BMS_CONFIG_CELL_COUNT; i++) {
        simulated_cells[i].temperature_c_x10 = 250; 
    }

    while (1) {
        BMS_UpdateInputs(&my_bms, simulated_cells, &operational_inputs);
        BMS_Process(&my_bms);

        printf("Voltages: ");
        for(int i = 0; i < BMS_CONFIG_CELL_COUNT; i++) {
            printf("C%d:%dmV  ", i, my_bms.cells[i].voltage_mv);
        }
        
        printf("\n[Metrics] Delta: %dmV | Max: C%d | Min: C%d", 
               my_bms.metrics.voltage_imbalance_mv, 
               my_bms.metrics.max_cell_index, 
               my_bms.metrics.min_cell_index);
        
        printf(" | Fault: %s\n", my_bms.metrics.imbalance_fault_triggered ? "🚨 TRIPPED!" : "🟢 OK");
        printf("-----------------------------------------------------------------------\n");

        for(volatile uint32_t delay = 0; delay < 20000000; delay++);
    }
}
