/**
 * @file keyboard_bms.c
 * @brief Complete keyboard BMS implementation with alert and charging control
 */

#include "keyboard_bms.h"
#include "stm32l0xx_hal.h"
#include "main.h"
#include "logger.h"
#include <string.h>

// =============================================================================
// PRIVATE CONSTANTS
// =============================================================================

#define UPDATE_INTERVAL_DEFAULT     1000    // Default update interval (ms)
#define CHARGE_DETECTION_THRESHOLD  50      // Charging current threshold (mA)
#define CHARGE_COMPLETE_CURRENT     25      // Charge complete current (mA)
#define VOLTAGE_WARNING_LOW         3200    // Low voltage warning (mV)

// Charging control thresholds
#define CHARGE_STOP_SOC             100     // Stop charging at 100%
#define CHARGE_RESUME_SOC           95      // Resume charging at 95%
#define CHARGE_TEMP_MIN             0       // Minimum charge temperature (°C)
#define CHARGE_TEMP_MAX             45      // Maximum charge temperature (°C)
#define CHARGE_VOLTAGE_MAX          4200    // Maximum charge voltage (mV)
#define CHARGE_CURRENT_LIMIT        1000    // Maximum charge current (mA)
#define CHARGE_TIMEOUT_MINUTES      480     // 8 hours default timeout

// Alert thresholds
#define ALERT_SOC_LOW               20      // Low SOC alert (%)
#define ALERT_SOC_CRITICAL          10      // Critical SOC alert (%)
#define ALERT_VOLTAGE_LOW           3200    // Low voltage alert (mV)
#define ALERT_VOLTAGE_HIGH          4250    // High voltage alert (mV)
#define ALERT_TEMP_LOW              -10     // Low temperature alert (°C)
#define ALERT_TEMP_HIGH             60      // High temperature alert (°C)
#define ALERT_CURRENT_LOW           -3000   // High discharge current alert (mA)
#define ALERT_CURRENT_HIGH          2000    // High charge current alert (mA)

// External I2C handle
extern I2C_HandleTypeDef hi2c1;
#define I2C_TIMEOUT_MS 100

// =============================================================================
// PRIVATE FUNCTION DECLARATIONS
// =============================================================================

static bool i2c_write_register(uint8_t addr, uint8_t reg, uint16_t value);
static bool i2c_read_register(uint8_t addr, uint8_t reg, uint16_t *value);
static bool i2c_write_and_verify_register(uint8_t addr, uint8_t reg, uint16_t value);
static bool wait_for_dnr_clear(keyboard_bms_t *kbms);
static bool configure_max17055(keyboard_bms_t *kbms);
static bool configure_alerts(keyboard_bms_t *kbms);
static bool configure_voltage_alerts(keyboard_bms_t *kbms);
static bool configure_temperature_alerts(keyboard_bms_t *kbms);
static bool configure_soc_alerts(keyboard_bms_t *kbms);
static bool configure_current_alerts(keyboard_bms_t *kbms);
static keyboard_battery_level_t determine_battery_level(uint8_t soc_percent);
static keyboard_charge_status_t determine_charge_status(int16_t current_ma, uint8_t soc_percent);
static keyboard_bms_event_t detect_events(keyboard_bms_t *kbms);
static void update_battery_info(keyboard_bms_t *kbms);
static void update_power_status(keyboard_bms_t *kbms);
static void update_charging_control(keyboard_bms_t *kbms, uint32_t current_time_ms);
static bool should_stop_charging(keyboard_bms_t *kbms);
static bool should_start_charging(keyboard_bms_t *kbms);
static keyboard_bms_event_t process_alert_status(keyboard_bms_t *kbms);

// GPIO control functions
static void set_charge_enable(bool enable);
static bool get_power_good(void);
static bool get_charge_status(void);


keyboard_bms_t g_bms;
// =============================================================================
// GPIO CONTROL FUNCTIONS
// =============================================================================

static void set_charge_enable(bool enable)
{
    HAL_GPIO_WritePin(BATT_CHRG_EN_GPIO_Port, BATT_CHRG_EN_Pin,
                      enable ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static bool get_power_good(void)
{
    // BATT_PG is typically active high when power is good
    return HAL_GPIO_ReadPin(BATT_PG_GPIO_Port, BATT_PG_Pin) == GPIO_PIN_SET;
}

static bool get_charge_status(void)
{
    // BATT_STAT interpretation depends on charger IC
    // Typically low when charging, high when complete/not charging
    return HAL_GPIO_ReadPin(BATT_STAT_Port, BATT_STAT_Pin) == GPIO_PIN_RESET;
}

// =============================================================================
// I2C COMMUNICATION
// =============================================================================

static bool i2c_write_register(uint8_t addr, uint8_t reg, uint16_t value)
{
    uint8_t data[2];
    data[0] = (uint8_t)(value & 0xFF);        // LSB first
    data[1] = (uint8_t)(value >> 8);          // MSB second

    HAL_StatusTypeDef status = HAL_I2C_Mem_Write(&hi2c1, addr << 1, reg,
                                                  I2C_MEMADD_SIZE_8BIT, data, 2, I2C_TIMEOUT_MS);

    if (status != HAL_OK) {
        LOG_ERROR("BMS I2C write failed: addr=0x%02X, reg=0x%02X, value=0x%04X", addr, reg, value);
        return false;
    }

    return true;
}

static bool i2c_read_register(uint8_t addr, uint8_t reg, uint16_t *value)
{
    if (!value) return false;

    uint8_t data[2];
    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(&hi2c1, addr << 1, reg,
                                                I2C_MEMADD_SIZE_8BIT, data, 2, I2C_TIMEOUT_MS);

    if (status == HAL_OK) {
        *value = data[0] | (data[1] << 8);    // LSB first, MSB second
        return true;
    }

    LOG_ERROR("BMS I2C read failed: addr=0x%02X, reg=0x%02X", addr, reg);
    return false;
}

static bool i2c_write_and_verify_register(uint8_t addr, uint8_t reg, uint16_t value)
{
    for (int attempt = 0; attempt < 3; attempt++) {
        if (!i2c_write_register(addr, reg, value)) {
            continue;
        }

        HAL_Delay(1); // 1ms delay

        uint16_t read_value;
        if (i2c_read_register(addr, reg, &read_value) && read_value == value) {
            return true;
        }

        LOG_WARNING("BMS register verify failed: reg=0x%02X, expected=0x%04X, read=0x%04X, attempt=%d",
                   reg, value, read_value, attempt + 1);
    }

    LOG_ERROR("BMS register write/verify failed after 3 attempts: reg=0x%02X", reg);
    return false;
}

static bool wait_for_dnr_clear(keyboard_bms_t *kbms)
{
    uint16_t fstat;
    uint32_t timeout = 1000; // 1 second timeout

    LOG_DEBUG("BMS waiting for DNR to clear");

    while (timeout--) {
        if (!i2c_read_register(kbms->i2c_address, REG_FSTAT, &fstat)) {
            return false;
        }

        if (!(fstat & FSTAT_DNR)) {
            LOG_DEBUG("BMS DNR cleared after %d attempts", 1000 - timeout);
            return true;
        }

        HAL_Delay(1);
    }

    LOG_ERROR("BMS DNR timeout");
    return false;
}

// =============================================================================
// MAX17055 CONFIGURATION
// =============================================================================

static bool configure_max17055(keyboard_bms_t *kbms)
{
    uint16_t status;
    uint32_t timeout;

    LOG_INFO("BMS configuring MAX17055 for capacity %dmAh", kbms->design_capacity_mah);

    // Check for power-on reset
    if (!i2c_read_register(kbms->i2c_address, REG_STATUS, &status)) {
        LOG_ERROR("BMS failed to read status register");
        return false;
    }

    if (!(status & STATUS_POR)) {
        LOG_INFO("BMS already configured (no POR detected)");
        return true; // Already configured
    }

    LOG_INFO("BMS POR detected, performing initial configuration");

    // Wait for data to be ready
    if (!wait_for_dnr_clear(kbms)) {
        return false;
    }

    // Store original HibCfg
    uint16_t orig_hibcfg;
    if (!i2c_read_register(kbms->i2c_address, REG_HIBCFG, &orig_hibcfg)) {
        LOG_ERROR("BMS failed to read HibCfg");
        return false;
    }

    // Exit hibernate mode
    LOG_DEBUG("BMS exiting hibernate mode");
    if (!i2c_write_register(kbms->i2c_address, REG_COMMAND, 0x90)) return false;   // Soft wakeup
    if (!i2c_write_register(kbms->i2c_address, REG_HIBCFG, 0x0000)) return false;
    if (!i2c_write_register(kbms->i2c_address, REG_COMMAND, 0x0000)) return false; // Clear command

    // Configure for EZ mode (LiPo battery)
    uint16_t design_cap = kbms->design_capacity_mah / 2;  // Convert to MAX17055 units (0.5mAh/LSB)
    uint16_t dqacc = design_cap / 32;
    uint16_t dpacc = (kbms->design_capacity_mah > 4275) ?
                    (dqacc * 51200 / design_cap) : (dqacc * 44138 / design_cap);

    LOG_DEBUG("BMS EZ config: design_cap=0x%04X, dqacc=0x%04X, dpacc=0x%04X", design_cap, dqacc, dpacc);

    // Write EZ configuration
    if (!i2c_write_register(kbms->i2c_address, REG_DESIGNCAP, design_cap)) return false;
    if (!i2c_write_register(kbms->i2c_address, REG_DQACC, dqacc)) return false;
    if (!i2c_write_register(kbms->i2c_address, REG_ICHGTERM, DEFAULT_ICHGTERM)) return false;
    if (!i2c_write_register(kbms->i2c_address, REG_VEMPTY, DEFAULT_VEMPTY)) return false;
    if (!i2c_write_register(kbms->i2c_address, REG_DPACC, dpacc)) return false;

    // Set ModelCFG for LiPo (4.2V charge voltage)
    if (!i2c_write_register(kbms->i2c_address, REG_MODELCFG, 0x8000)) return false;

    LOG_DEBUG("BMS waiting for model loading");

    // Wait for model loading to complete
    uint16_t modelcfg;
    timeout = 1000;
    do {
        if (!i2c_read_register(kbms->i2c_address, REG_MODELCFG, &modelcfg)) return false;
        HAL_Delay(10);
    } while ((modelcfg & MODELCFG_REFRESH) && --timeout);

    if (timeout == 0) {
        LOG_ERROR("BMS model loading timeout");
        return false;
    }

    LOG_DEBUG("BMS model loading complete");

    // Restore HibCfg
    if (!i2c_write_register(kbms->i2c_address, REG_HIBCFG, orig_hibcfg)) return false;

    // Clear POR bit
    if (!i2c_write_and_verify_register(kbms->i2c_address, REG_STATUS, status & ~STATUS_POR)) return false;

    LOG_INFO("BMS configuration complete");
    return true;
}

// =============================================================================
// ALERT CONFIGURATION
// =============================================================================

static bool configure_alerts(keyboard_bms_t *kbms)
{
    LOG_INFO("BMS configuring alert thresholds");

    // Configure voltage alerts
    if (!configure_voltage_alerts(kbms)) {
        LOG_ERROR("BMS voltage alert config failed");
        return false;
    }

    // Configure temperature alerts
    if (!configure_temperature_alerts(kbms)) {
        LOG_ERROR("BMS temperature alert config failed");
        return false;
    }

    // Configure SOC alerts
    if (!configure_soc_alerts(kbms)) {
        LOG_ERROR("BMS SOC alert config failed");
        return false;
    }

    // Configure current alerts
    if (!configure_current_alerts(kbms)) {
        LOG_ERROR("BMS current alert config failed");
        return false;
    }

    // Enable alerts in Config register
    uint16_t config;
    if (i2c_read_register(kbms->i2c_address, REG_CONFIG, &config)) {
        config |= CONFIG_AEN | CONFIG_BEI | CONFIG_BER;  // Enable alerts and battery detection
        if (i2c_write_register(kbms->i2c_address, REG_CONFIG, config)) {
            kbms->alerts_enabled = true;
            LOG_INFO("BMS alerts enabled");
        }
    }

    return kbms->alerts_enabled;
}

static bool configure_voltage_alerts(keyboard_bms_t *kbms)
{
    // VAlrtTh register format: VMAX[15:8] | VMIN[7:0]
    // Resolution: 20mV per LSB
    uint8_t vmax = (ALERT_VOLTAGE_HIGH / 20) & 0xFF;
    uint8_t vmin = (ALERT_VOLTAGE_LOW / 20) & 0xFF;
    uint16_t valrtth = (vmax << 8) | vmin;

    return i2c_write_register(kbms->i2c_address, REG_VALRTTH, valrtth);
}

static bool configure_temperature_alerts(keyboard_bms_t *kbms)
{
    // TAlrtTh register format: TMAX[15:8] | TMIN[7:0]
    // Resolution: 1°C per LSB, signed 2's complement
    int8_t tmax = ALERT_TEMP_HIGH;
    int8_t tmin = ALERT_TEMP_LOW;
    uint16_t talrtth = ((uint8_t)tmax << 8) | (uint8_t)tmin;

    return i2c_write_register(kbms->i2c_address, REG_TALRTTH, talrtth);
}

static bool configure_soc_alerts(keyboard_bms_t *kbms)
{
    // SAlrtTh register format: SMAX[15:8] | SMIN[7:0]
    // Resolution: 1% per LSB
    uint8_t smax = 100;  // Maximum SOC alert (disabled)
    uint8_t smin = ALERT_SOC_LOW;
    uint16_t salrtth = (smax << 8) | smin;

    return i2c_write_register(kbms->i2c_address, REG_SALRTTH, salrtth);
}

static bool configure_current_alerts(keyboard_bms_t *kbms)
{
    // IAlrtTh register format: IMAX[15:8] | IMIN[7:0]
    // Resolution: 0.4mV/RSENSE per LSB (signed 2's complement)
    // Convert mA to register value: (current_mA * sense_resistor_mohm) / 0.4

    int16_t imax_raw = (ALERT_CURRENT_HIGH * kbms->sense_resistor_mohm) / 0.4;
    int16_t imin_raw = (ALERT_CURRENT_LOW * kbms->sense_resistor_mohm) / 0.4;

    uint8_t imax = (uint8_t)(imax_raw >> 8);  // Upper byte
    uint8_t imin = (uint8_t)(imin_raw >> 8);  // Upper byte
    uint16_t ialrtth = (imax << 8) | imin;

    return i2c_write_register(kbms->i2c_address, REG_IALRTTH, ialrtth);
}

// =============================================================================
// BATTERY INFO UPDATE
// =============================================================================

static keyboard_battery_level_t determine_battery_level(uint8_t soc_percent)
{
    if (soc_percent >= KEYBOARD_BATTERY_FULL) {
        return KEYBOARD_BATTERY_FULL_LEVEL;
    } else if (soc_percent >= KEYBOARD_BATTERY_GOOD) {
        return KEYBOARD_BATTERY_GOOD_LEVEL;
    } else if (soc_percent >= KEYBOARD_BATTERY_LOW) {
        return KEYBOARD_BATTERY_LOW_LEVEL;
    } else if (soc_percent >= KEYBOARD_BATTERY_CRITICAL) {
        return KEYBOARD_BATTERY_CRITICAL_LEVEL;
    } else {
        return KEYBOARD_BATTERY_SHUTDOWN_LEVEL;
    }
}

static keyboard_charge_status_t determine_charge_status(int16_t current_ma, uint8_t soc_percent)
{
    if (current_ma > KEYBOARD_CHARGE_CURRENT_MIN) {
        // Check if charge is complete
        if (soc_percent >= KEYBOARD_BATTERY_FULL && current_ma < KEYBOARD_CHARGE_CURRENT_TERM) {
            return KEYBOARD_CHARGE_CHARGE_COMPLETE;
        }
        return KEYBOARD_CHARGE_CHARGING;
    } else {
        return KEYBOARD_CHARGE_NOT_CHARGING;
    }
}

static void update_battery_info(keyboard_bms_t *kbms)
{
    uint16_t reg_value;

    // Read SOC (RepSOC register, 1/256% per LSB)
    if (i2c_read_register(kbms->i2c_address, REG_REPSOC, &reg_value)) {
        kbms->battery_info.soc_percent = (uint8_t)(reg_value >> 8); // Use upper byte for 1% resolution
    }

    // Read voltage (VCell register, 0.078125mV per LSB)
    if (i2c_read_register(kbms->i2c_address, REG_VCELL, &reg_value)) {
        kbms->battery_info.voltage_mv = (uint16_t)((uint32_t)reg_value * 78125UL / 1000000UL);
    }

    // Read current (Current register, 1.5625μV/RSENSE per LSB, signed)
    if (i2c_read_register(kbms->i2c_address, REG_CURRENT, &reg_value)) {
        int16_t current_raw = (int16_t)reg_value;
        // Convert to mA: (raw * 1.5625μV) / 10mΩ = raw * 0.15625mA
        kbms->battery_info.current_ma = (int16_t)((int32_t)current_raw * 15625L / 100000L);
    }

    // Read remaining capacity (RepCap register, 5.0μVH/RSENSE per LSB)
    if (i2c_read_register(kbms->i2c_address, REG_REPCAP, &reg_value)) {
        // Convert to mAh: (raw * 5.0μVH) / 10mΩ = raw * 0.5mAh
        kbms->battery_info.capacity_mah = (uint16_t)((uint32_t)reg_value / 2);
    }

    // Read time to empty (TTE register, 5.625s per LSB)
    if (i2c_read_register(kbms->i2c_address, REG_TTE, &reg_value)) {
        if (reg_value == 0xFFFF) {
            kbms->battery_info.time_to_empty_min = 0xFFFF;
        } else {
            // Convert from 5.625s units to minutes
            kbms->battery_info.time_to_empty_min = (uint16_t)((uint32_t)reg_value * 5625UL / 60000UL);
        }
    }

    // Read time to full (TTF register, 5.625s per LSB)
    if (i2c_read_register(kbms->i2c_address, REG_TTF, &reg_value)) {
        if (reg_value == 0xFFFF) {
            kbms->battery_info.time_to_full_min = 0xFFFF;
        } else {
            // Convert from 5.625s units to minutes
            kbms->battery_info.time_to_full_min = (uint16_t)((uint32_t)reg_value * 5625UL / 60000UL);
        }
    }

    // Check battery presence (Status register BST bit)
    if (i2c_read_register(kbms->i2c_address, REG_STATUS, &reg_value)) {
        kbms->battery_info.battery_present = !(reg_value & STATUS_BST);
        kbms->battery_present = kbms->battery_info.battery_present;
    }

    // Calculate derived values
    kbms->battery_info.level = determine_battery_level(kbms->battery_info.soc_percent);
    kbms->battery_info.charge_status = determine_charge_status(kbms->battery_info.current_ma,
                                                               kbms->battery_info.soc_percent);
    kbms->battery_info.design_capacity_mah = kbms->design_capacity_mah;

    // Calculate battery health (simple estimation)
    uint16_t full_cap;
    if (i2c_read_register(kbms->i2c_address, REG_FULLCAPREP, &full_cap)) {
        uint16_t full_cap_mah = (uint16_t)((uint32_t)full_cap / 2);
        kbms->battery_info.health_percent = (uint8_t)((uint32_t)full_cap_mah * 100UL / kbms->design_capacity_mah);
        if (kbms->battery_info.health_percent > 100) {
            kbms->battery_info.health_percent = 100;
        }
    }

    // Update safety status
    kbms->safe_to_operate = (kbms->battery_info.voltage_mv >= KEYBOARD_LIPO_VOLTAGE_MIN) &&
                           (kbms->battery_info.level > KEYBOARD_BATTERY_SHUTDOWN_LEVEL) &&
                           kbms->battery_info.battery_present;

    // Log battery info periodically (every 10 updates to avoid spam)
    static uint8_t log_counter = 0;
    if (++log_counter >= 5) {
        log_counter = 0;
        LOG_DEBUG("BMS: SOC=%d%%, V=%dmV, I=%dmA, Cap=%dmAh, Level=%s, Charge=%s",
                 kbms->battery_info.soc_percent,
                 kbms->battery_info.voltage_mv,
                 kbms->battery_info.current_ma,
                 kbms->battery_info.capacity_mah,
                 keyboard_bms_get_level_string(kbms->battery_info.level),
                 keyboard_bms_get_charge_status_string(kbms->battery_info.charge_status));
    }
}

// =============================================================================
// POWER STATUS AND CHARGING CONTROL
// =============================================================================

static void update_power_status(keyboard_bms_t *kbms)
{
    if (!kbms) return;

    // Update power good status
    bool pg = get_power_good();
    keyboard_power_good_t new_pg = pg ? KEYBOARD_POWER_GOOD_PRESENT : KEYBOARD_POWER_GOOD_ABSENT;

    if (new_pg != kbms->power_good) {
        kbms->power_good = new_pg;
        LOG_INFO("BMS power good changed: %s", keyboard_bms_get_power_good_string(new_pg));
    }

    // Update charge status
    bool charging = get_charge_status();
    keyboard_charge_hw_status_t new_status;

    if (kbms->power_good == KEYBOARD_POWER_GOOD_ABSENT) {
        new_status = KEYBOARD_CHARGE_HW_STATUS_UNKNOWN;
    } else if (charging) {
        new_status = KEYBOARD_CHARGE_HW_STATUS_CHARGING;
    } else if (kbms->battery_info.soc_percent >= 95) {
        new_status = KEYBOARD_CHARGE_HW_STATUS_COMPLETE;
    } else {
        new_status = KEYBOARD_CHARGE_HW_STATUS_UNKNOWN;
    }

    if (new_status != kbms->hw_charge_status) {
        kbms->hw_charge_status = new_status;
        LOG_DEBUG("BMS HW charge status: %d", new_status);
    }
}

static void update_charging_control(keyboard_bms_t *kbms, uint32_t current_time_ms)
{
    if (!kbms) return;

    keyboard_charge_control_t prev_state = kbms->charge_state;

    // Check if we should stop charging
    if (kbms->charge_state == KEYBOARD_CHARGE_STATE_ENABLED) {
        if (should_stop_charging(kbms)) {
            keyboard_bms_set_charging(kbms, false);
            LOG_INFO("BMS charging stopped: %s",
                    keyboard_bms_get_stop_reason_string(kbms->stop_reason));
        }

    }else if (kbms->charge_state == KEYBOARD_CHARGE_STATE_DISABLED) {
        if (should_start_charging(kbms)) {
            keyboard_bms_set_charging(kbms, true);
            LOG_INFO("BMS charging started");
        }
    }

    // Log state changes
    if (kbms->charge_state != prev_state) {
        LOG_INFO("BMS charge state: %s -> %s",
                keyboard_bms_get_charge_state_string(prev_state),
                keyboard_bms_get_charge_state_string(kbms->charge_state));
    }
}


static bool should_stop_charging(keyboard_bms_t *kbms)
{
    if (!kbms) return true;

    // Check SOC limit
    if (kbms->battery_info.soc_percent >= kbms->charge_stop_soc) {
        kbms->stop_reason = KEYBOARD_CHARGE_STOP_SOC_FULL;
        return true;
    }

    // Check voltage limit
    if (kbms->battery_info.voltage_mv >= kbms->charge_voltage_max) {
        kbms->stop_reason = KEYBOARD_CHARGE_STOP_VOLTAGE_HIGH;
        return true;
    }

    // Check current limit (charging current is positive)
    if (kbms->battery_info.current_ma > kbms->charge_current_max) {
        kbms->stop_reason = KEYBOARD_CHARGE_STOP_CURRENT_HIGH;
        return true;
    }

    // Check if power is no longer available
    if (kbms->power_good == KEYBOARD_POWER_GOOD_ABSENT) {
        kbms->stop_reason = KEYBOARD_CHARGE_STOP_NONE;
        return true;
    }

    // Check for BMS errors
    if (!kbms->safe_to_operate || !kbms->battery_present) {
        kbms->stop_reason = KEYBOARD_CHARGE_STOP_ERROR;
        return true;
    }

    return false;
}

static bool should_start_charging(keyboard_bms_t *kbms)
{
    if (!kbms) return false;

    // Must have power available
    if (kbms->power_good != KEYBOARD_POWER_GOOD_PRESENT) {
        return false;
    }

    // Must be safe to charge
    if (!keyboard_bms_is_safe_to_charge(kbms)) {
        return false;
    }

    // Check SOC hysteresis
    if (kbms->battery_info.soc_percent < kbms->charge_resume_soc) {
        return true;
    }

    // If we stopped due to full charge, don't restart until SOC drops
    if (kbms->stop_reason == KEYBOARD_CHARGE_STOP_SOC_FULL &&
        kbms->battery_info.soc_percent < kbms->charge_resume_soc) {
        return true;
    }

    return false;
}

// =============================================================================
// ALERT HANDLING
// =============================================================================

static keyboard_bms_event_t process_alert_status(keyboard_bms_t *kbms)
{
    uint16_t status;
    if (!i2c_read_register(kbms->i2c_address, REG_STATUS, &status)) {
        return KEYBOARD_BMS_EVENT_NONE;
    }

    keyboard_bms_event_t event = KEYBOARD_BMS_EVENT_NONE;

    // Check voltage alerts
    if (status & STATUS_VMX) {
        LOG_WARNING("BMS voltage high alert: %dmV", kbms->battery_info.voltage_mv);
        event = KEYBOARD_BMS_EVENT_VOLTAGE_WARNING;
    }
    if (status & STATUS_VMN) {
        LOG_WARNING("BMS voltage low alert: %dmV", kbms->battery_info.voltage_mv);
        event = KEYBOARD_BMS_EVENT_VOLTAGE_WARNING;
    }

    // Check temperature alerts
    if (status & STATUS_TMX) {
        LOG_WARNING("BMS temperature high alert");
        event = KEYBOARD_BMS_EVENT_VOLTAGE_WARNING;  // Reuse for temp
    }
    if (status & STATUS_TMN) {
        LOG_WARNING("BMS temperature low alert");
        event = KEYBOARD_BMS_EVENT_VOLTAGE_WARNING;  // Reuse for temp
    }

    // Check SOC alerts
    if (status & STATUS_SMX) {
        LOG_INFO("BMS SOC high alert");
        event = KEYBOARD_BMS_EVENT_BATTERY_FULL;
    }
    if (status & STATUS_SMN) {
        LOG_WARNING("BMS SOC low alert: %d%%", kbms->battery_info.soc_percent);
        if (kbms->battery_info.soc_percent <= KEYBOARD_BATTERY_CRITICAL) {
            event = KEYBOARD_BMS_EVENT_BATTERY_CRITICAL;
        } else {
            event = KEYBOARD_BMS_EVENT_BATTERY_LOW;
        }
    }

    // Check current alerts
    if (status & STATUS_IMX) {
        LOG_WARNING("BMS current high alert: %dmA", kbms->battery_info.current_ma);
        event = KEYBOARD_BMS_EVENT_VOLTAGE_WARNING;  // Reuse for current
    }
    if (status & STATUS_IMN) {
        LOG_WARNING("BMS current low alert: %dmA", kbms->battery_info.current_ma);
        event = KEYBOARD_BMS_EVENT_VOLTAGE_WARNING;  // Reuse for current
    }

    // Check battery insertion/removal
    if (status & STATUS_BI) {
        LOG_INFO("BMS battery insertion detected");
        event = KEYBOARD_BMS_EVENT_BATTERY_INSERTED;
    }
    if (status & STATUS_BR) {
        LOG_WARNING("BMS battery removal detected");
        event = KEYBOARD_BMS_EVENT_BATTERY_REMOVED;
    }

    return event;
}

static keyboard_bms_event_t detect_events(keyboard_bms_t *kbms)
{
    // Check for battery level changes
    if (kbms->battery_info.level != kbms->last_level) {
        LOG_INFO("BMS battery level changed: %s -> %s",
                keyboard_bms_get_level_string(kbms->last_level),
                keyboard_bms_get_level_string(kbms->battery_info.level));

        kbms->last_level = kbms->battery_info.level;

        switch (kbms->battery_info.level) {
            case KEYBOARD_BATTERY_CRITICAL_LEVEL:
                return KEYBOARD_BMS_EVENT_BATTERY_CRITICAL;
            case KEYBOARD_BATTERY_LOW_LEVEL:
                return KEYBOARD_BMS_EVENT_BATTERY_LOW;
            case KEYBOARD_BATTERY_FULL_LEVEL:
                return KEYBOARD_BMS_EVENT_BATTERY_FULL;
            case KEYBOARD_BATTERY_SHUTDOWN_LEVEL:
                return KEYBOARD_BMS_EVENT_SHUTDOWN_WARNING;
            default:
                break;
        }
    }

    // Check for charging status changes
    if (kbms->battery_info.charge_status != kbms->last_charge_status) {
        LOG_INFO("BMS charge status changed: %s -> %s",
                keyboard_bms_get_charge_status_string(kbms->last_charge_status),
                keyboard_bms_get_charge_status_string(kbms->battery_info.charge_status));

        kbms->last_charge_status = kbms->battery_info.charge_status;

        switch (kbms->battery_info.charge_status) {
            case KEYBOARD_CHARGE_CHARGING:
                return KEYBOARD_BMS_EVENT_CHARGE_START;
            case KEYBOARD_CHARGE_CHARGE_COMPLETE:
                return KEYBOARD_BMS_EVENT_CHARGE_COMPLETE;
            default:
                break;
        }
    }

    // Check for voltage warnings
    if (kbms->battery_info.voltage_mv < VOLTAGE_WARNING_LOW && kbms->battery_info.battery_present) {
        LOG_WARNING("BMS voltage warning: %dmV < %dmV", kbms->battery_info.voltage_mv, VOLTAGE_WARNING_LOW);
        return KEYBOARD_BMS_EVENT_VOLTAGE_WARNING;
    }

    return KEYBOARD_BMS_EVENT_NONE;
}

// =============================================================================
// PUBLIC API IMPLEMENTATION
// =============================================================================

bool keyboard_bms_init(keyboard_bms_t *kbms, uint16_t capacity_mah)
{
    if (!kbms) {
        LOG_ERROR("BMS init: null pointer");
        return false;
    }

    // Initialize structure
    memset(kbms, 0, sizeof(keyboard_bms_t));

    // Set configuration
    kbms->i2c_address = KEYBOARD_BMS_I2C_ADDR;
    kbms->design_capacity_mah = (capacity_mah == 0) ? KEYBOARD_BATTERY_CAPACITY_DEFAULT : capacity_mah;
    kbms->sense_resistor_mohm = KEYBOARD_SENSE_RESISTOR;
    kbms->update_interval_ms = UPDATE_INTERVAL_DEFAULT;

    // Initialize state
    kbms->last_level = KEYBOARD_BATTERY_UNKNOWN;
    kbms->last_charge_status = KEYBOARD_CHARGE_UNKNOWN;
    kbms->battery_info.design_capacity_mah = kbms->design_capacity_mah;

    // Initialize charging control features
    kbms->charge_state = KEYBOARD_CHARGE_STATE_DISABLED;
    kbms->stop_reason = KEYBOARD_CHARGE_STOP_NONE;
    kbms->power_good = KEYBOARD_POWER_GOOD_UNKNOWN;
    kbms->hw_charge_status = KEYBOARD_CHARGE_HW_STATUS_UNKNOWN;

    // Alert configuration
    kbms->alerts_enabled = false;
    kbms->last_alert_time_ms = 0;
    kbms->alert_debounce_ms = 100;  // 100ms debounce

    // Charging parameters (defaults)
    kbms->charge_timeout_minutes = CHARGE_TIMEOUT_MINUTES;
    kbms->charge_start_time_ms = 0;

    // Safety limits
    kbms->charge_temp_min = CHARGE_TEMP_MIN;
    kbms->charge_temp_max = CHARGE_TEMP_MAX;
    kbms->charge_voltage_max = CHARGE_VOLTAGE_MAX;
    kbms->charge_current_max = CHARGE_CURRENT_LIMIT;

    // SOC limits
    kbms->charge_stop_soc = CHARGE_STOP_SOC;
    kbms->charge_resume_soc = CHARGE_RESUME_SOC;

    LOG_INFO("BMS initializing with %dmAh LiPo battery", kbms->design_capacity_mah);
    HAL_Delay(10);
    // Configure MAX17055
    if (!configure_max17055(kbms)) {
        LOG_ERROR("BMS init failed: MAX17055 configuration error");
        return false;
    }

    // Configure alerts
    if (!configure_alerts(kbms)) {
        LOG_WARNING("BMS alert configuration failed");
    }

    // Initial battery info update
    update_battery_info(kbms);
    if (!kbms->battery_info.battery_present) {
        LOG_ERROR("No battery detected during initialization");
        return false;
    }
    HAL_Delay(10);
    // Update initial power status
    update_power_status(kbms);

    kbms->initialized = true;

    LOG_INFO("BMS initialization complete");
    return true;
}

keyboard_bms_event_t keyboard_bms_update(keyboard_bms_t *kbms, uint32_t current_time_ms)
{
    if (!kbms || !kbms->initialized) {
        return KEYBOARD_BMS_EVENT_NONE;
    }

    // Check if it's time to update
    if (current_time_ms - kbms->last_update_time_ms < kbms->update_interval_ms) {
        return KEYBOARD_BMS_EVENT_NONE;
    }

    kbms->last_update_time_ms = current_time_ms;

    // Update power status from GPIO pins
    update_power_status(kbms);

    // Update battery information
    update_battery_info(kbms);

    // Handle charging control
    update_charging_control(kbms, current_time_ms);

    // Detect and return events
    return detect_events(kbms);
}

keyboard_bms_event_t keyboard_bms_handle_alert(keyboard_bms_t *kbms)
{
    if (!kbms || !kbms->initialized || !kbms->alerts_enabled) {
        return KEYBOARD_BMS_EVENT_NONE;
    }

    uint32_t current_time = HAL_GetTick();

    // Debounce alerts
    if (current_time - kbms->last_alert_time_ms < kbms->alert_debounce_ms) {
        return KEYBOARD_BMS_EVENT_NONE;
    }

    kbms->last_alert_time_ms = current_time;

    LOG_DEBUG("BMS processing alert interrupt");

    // Process alert status and determine event
    return process_alert_status(kbms);
}

bool keyboard_bms_set_charging(keyboard_bms_t *kbms, bool enable)
{
    if (!kbms) {
        return false;
    }

    if (enable) {
        // Check if it's safe to charge
        if (!keyboard_bms_is_safe_to_charge(kbms)) {
            kbms->charge_state = KEYBOARD_CHARGE_STATE_ERROR;
            kbms->stop_reason = KEYBOARD_CHARGE_STOP_ERROR;
            LOG_ERROR("BMS cannot enable charging - unsafe conditions");
            return false;
        }

        set_charge_enable(true);
        kbms->charge_state = KEYBOARD_CHARGE_STATE_ENABLED;
        kbms->stop_reason = KEYBOARD_CHARGE_STOP_NONE;
        kbms->charge_start_time_ms = HAL_GetTick();
    } else {
        set_charge_enable(false);
        kbms->charge_state = KEYBOARD_CHARGE_STATE_DISABLED;
        // Keep stop reason for diagnostics
    }

    return true;
}

bool keyboard_bms_is_safe_to_charge(keyboard_bms_t *kbms)
{
    if (!kbms || !kbms->initialized) {
        return false;
    }

    // Basic safety checks
    if (!kbms->battery_present || !kbms->safe_to_operate) {
        return false;
    }

    // Power must be available
    if (kbms->power_good != KEYBOARD_POWER_GOOD_PRESENT) {
        return false;
    }

    // Voltage range check
    if (kbms->battery_info.voltage_mv < KEYBOARD_LIPO_VOLTAGE_MIN ||
        kbms->battery_info.voltage_mv >= kbms->charge_voltage_max) {
        return false;
    }

    // SOC check
    if (kbms->battery_info.soc_percent >= kbms->charge_stop_soc) {
        return false;
    }

    return true;
}

bool keyboard_bms_set_charge_params(keyboard_bms_t *kbms,
                                   uint8_t stop_soc,
                                   uint8_t resume_soc,
                                   uint16_t timeout_minutes)
{
    if (!kbms) {
        return false;
    }

    // Validate parameters
    if (stop_soc > 100 || resume_soc > 100 || resume_soc >= stop_soc) {
        LOG_ERROR("BMS invalid charge parameters: stop=%d%%, resume=%d%%", stop_soc, resume_soc);
        return false;
    }

    kbms->charge_stop_soc = stop_soc;
    kbms->charge_resume_soc = resume_soc;
    kbms->charge_timeout_minutes = timeout_minutes;

    LOG_INFO("BMS charge params: stop=%d%%, resume=%d%%, timeout=%dmin",
             stop_soc, resume_soc, timeout_minutes);
    return true;
}

keyboard_charge_control_t keyboard_bms_get_charge_state(keyboard_bms_t *kbms)
{
    if (!kbms) {
        return KEYBOARD_CHARGE_STATE_ERROR;
    }
    return kbms->charge_state;
}

keyboard_charge_stop_reason_t keyboard_bms_get_stop_reason(keyboard_bms_t *kbms)
{
    if (!kbms) {
        return KEYBOARD_CHARGE_STOP_ERROR;
    }
    return kbms->stop_reason;
}

// Continue with existing functions...
bool keyboard_bms_get_info(keyboard_bms_t *kbms, keyboard_battery_info_t *info)
{
    if (!kbms || !kbms->initialized || !info) {
        return false;
    }

    *info = kbms->battery_info;
    return true;
}

keyboard_battery_level_t keyboard_bms_get_level(keyboard_bms_t *kbms)
{
    if (!kbms || !kbms->initialized) {
        return KEYBOARD_BATTERY_UNKNOWN;
    }

    return kbms->battery_info.level;
}

uint8_t keyboard_bms_get_soc(keyboard_bms_t *kbms)
{
    if (!kbms || !kbms->initialized) {
        return 100; // Error value
    }

    return kbms->battery_info.soc_percent;
}

uint16_t keyboard_bms_get_voltage(keyboard_bms_t *kbms)
{
    if (!kbms || !kbms->initialized) {
        return 0;
    }

    return kbms->battery_info.voltage_mv;
}

int16_t keyboard_bms_get_current(keyboard_bms_t *kbms)
{
    if (!kbms || !kbms->initialized) {
        return 0;
    }

    return kbms->battery_info.current_ma;
}

uint16_t keyboard_bms_get_capacity(keyboard_bms_t *kbms)
{
    if (!kbms || !kbms->initialized) {
        return 0;
    }

    return kbms->battery_info.capacity_mah;
}

bool keyboard_bms_is_charging(keyboard_bms_t *kbms)
{
    if (!kbms || !kbms->initialized) {
        return false;
    }

    return (kbms->battery_info.charge_status == KEYBOARD_CHARGE_CHARGING);
}

bool keyboard_bms_is_battery_present(keyboard_bms_t *kbms)
{
    if (!kbms || !kbms->initialized) {
        return false;
    }

    return kbms->battery_info.battery_present;
}

bool keyboard_bms_is_safe_to_operate(keyboard_bms_t *kbms)
{
    if (!kbms || !kbms->initialized) {
        return false;
    }

    return kbms->safe_to_operate;
}

uint16_t keyboard_bms_get_runtime_minutes(keyboard_bms_t *kbms)
{
    if (!kbms || !kbms->initialized) {
        return 0xFFFF;
    }

    return kbms->battery_info.time_to_empty_min;
}

uint16_t keyboard_bms_get_charge_time_minutes(keyboard_bms_t *kbms)
{
    if (!kbms || !kbms->initialized) {
        return 0xFFFF;
    }

    return kbms->battery_info.time_to_full_min;
}

bool keyboard_bms_set_update_interval(keyboard_bms_t *kbms, uint16_t interval_ms)
{
    if (!kbms || !kbms->initialized) {
        return false;
    }

    LOG_DEBUG("BMS update interval changed: %dms -> %dms", kbms->update_interval_ms, interval_ms);
    kbms->update_interval_ms = interval_ms;
    return true;
}

keyboard_bms_event_t keyboard_bms_force_update(keyboard_bms_t *kbms)
{
    if (!kbms || !kbms->initialized) {
        return KEYBOARD_BMS_EVENT_NONE;
    }

    LOG_DEBUG("BMS forced update");

    // Force immediate update
    kbms->last_update_time_ms = 0;

    // Update and return event
    update_battery_info(kbms);
    return detect_events(kbms);
}

bool keyboard_bms_set_capacity(keyboard_bms_t *kbms, uint16_t capacity_mah)
{
    if (!kbms || !kbms->initialized || capacity_mah == 0) {
        LOG_ERROR("BMS set capacity: invalid parameters");
        return false;
    }

    LOG_INFO("BMS capacity changed: %dmAh -> %dmAh", kbms->design_capacity_mah, capacity_mah);

    kbms->design_capacity_mah = capacity_mah;
    kbms->battery_info.design_capacity_mah = capacity_mah;

    // Update design capacity register
    uint16_t design_cap = capacity_mah / 2;  // Convert to MAX17055 units
    return i2c_write_register(kbms->i2c_address, REG_DESIGNCAP, design_cap);
}

uint16_t keyboard_bms_get_design_capacity(keyboard_bms_t *kbms)
{
    if (!kbms || !kbms->initialized) {
        return 0;
    }

    return kbms->design_capacity_mah;
}

// =============================================================================
// UTILITY FUNCTIONS
// =============================================================================

const char *keyboard_bms_get_level_string(keyboard_battery_level_t level)
{
    switch (level) {
        case KEYBOARD_BATTERY_FULL_LEVEL:     return "Full";
        case KEYBOARD_BATTERY_GOOD_LEVEL:     return "Good";
        case KEYBOARD_BATTERY_LOW_LEVEL:      return "Low";
        case KEYBOARD_BATTERY_CRITICAL_LEVEL: return "Critical";
        case KEYBOARD_BATTERY_SHUTDOWN_LEVEL: return "Shutdown";
        default:                              return "Unknown";
    }
}

const char *keyboard_bms_get_charge_status_string(keyboard_charge_status_t status)
{
    switch (status) {
        case KEYBOARD_CHARGE_NOT_CHARGING:    return "Not Charging";
        case KEYBOARD_CHARGE_CHARGING:        return "Charging";
        case KEYBOARD_CHARGE_CHARGE_COMPLETE: return "Charge Complete";
        case KEYBOARD_CHARGE_ERROR:           return "Charge Error";
        default:                              return "Unknown";
    }
}

const char *keyboard_bms_get_event_string(keyboard_bms_event_t event)
{
    switch (event) {
        case KEYBOARD_BMS_EVENT_NONE:             return "None";
        case KEYBOARD_BMS_EVENT_BATTERY_LOW:      return "Battery Low";
        case KEYBOARD_BMS_EVENT_BATTERY_CRITICAL: return "Battery Critical";
        case KEYBOARD_BMS_EVENT_BATTERY_FULL:     return "Battery Full";
        case KEYBOARD_BMS_EVENT_CHARGE_START:     return "Charge Start";
        case KEYBOARD_BMS_EVENT_CHARGE_COMPLETE:  return "Charge Complete";
        case KEYBOARD_BMS_EVENT_BATTERY_REMOVED:  return "Battery Removed";
        case KEYBOARD_BMS_EVENT_BATTERY_INSERTED: return "Battery Inserted";
        case KEYBOARD_BMS_EVENT_VOLTAGE_WARNING:  return "Voltage Warning";
        case KEYBOARD_BMS_EVENT_SHUTDOWN_WARNING: return "Shutdown Warning";
        default:                                  return "Unknown";
    }
}

const char *keyboard_bms_get_charge_state_string(keyboard_charge_control_t state)
{
    switch (state) {
        case KEYBOARD_CHARGE_STATE_DISABLED:   return "Disabled";
        case KEYBOARD_CHARGE_STATE_ENABLED:    return "Enabled";
        case KEYBOARD_CHARGE_STATE_SUSPENDED:  return "Suspended";
        case KEYBOARD_CHARGE_STATE_ERROR:      return "Error";
        default:                               return "Unknown";
    }
}

const char *keyboard_bms_get_stop_reason_string(keyboard_charge_stop_reason_t reason)
{
    switch (reason) {
        case KEYBOARD_CHARGE_STOP_NONE:         return "None";
        case KEYBOARD_CHARGE_STOP_SOC_FULL:     return "Battery Full";
        case KEYBOARD_CHARGE_STOP_TEMP_HIGH:    return "Temperature High";
        case KEYBOARD_CHARGE_STOP_TEMP_LOW:     return "Temperature Low";
        case KEYBOARD_CHARGE_STOP_VOLTAGE_HIGH: return "Voltage High";
        case KEYBOARD_CHARGE_STOP_CURRENT_HIGH: return "Current High";
        case KEYBOARD_CHARGE_STOP_TIMEOUT:      return "Timeout";
        case KEYBOARD_CHARGE_STOP_ERROR:        return "BMS Error";
        default:                                return "Unknown";
    }
}

const char *keyboard_bms_get_power_good_string(keyboard_power_good_t pg)
{
    switch (pg) {
        case KEYBOARD_POWER_GOOD_UNKNOWN:  return "Unknown";
        case KEYBOARD_POWER_GOOD_PRESENT:  return "Present";
        case KEYBOARD_POWER_GOOD_ABSENT:   return "Absent";
        default:                           return "Invalid";
    }
}

uint8_t keyboard_bms_voltage_to_soc(uint16_t voltage_mv)
{
    // Simple LiPo voltage to SOC approximation curve
    // Based on typical LiPo discharge characteristics
    if (voltage_mv >= 4150) return 100;  // 4.15V+ = 100%
    if (voltage_mv >= 4050) return 95;   // 4.05V = 95%
    if (voltage_mv >= 4000) return 90;   // 4.00V = 90%
    if (voltage_mv >= 3950) return 85;   // 3.95V = 85%
    if (voltage_mv >= 3900) return 80;   // 3.90V = 80%
    if (voltage_mv >= 3850) return 75;   // 3.85V = 75%
    if (voltage_mv >= 3800) return 70;   // 3.80V = 70%
    if (voltage_mv >= 3750) return 60;   // 3.75V = 60%
    if (voltage_mv >= 3700) return 50;   // 3.70V = 50%
    if (voltage_mv >= 3650) return 40;   // 3.65V = 40%
    if (voltage_mv >= 3600) return 30;   // 3.60V = 30%
    if (voltage_mv >= 3550) return 25;   // 3.55V = 25%
    if (voltage_mv >= 3500) return 20;   // 3.50V = 20%
    if (voltage_mv >= 3450) return 15;   // 3.45V = 15%
    if (voltage_mv >= 3400) return 10;   // 3.40V = 10%
    if (voltage_mv >= 3300) return 5;    // 3.30V = 5%
    if (voltage_mv >= 3200) return 2;    // 3.20V = 2%
    return 0;                            // Below 3.2V = 0%
}

// =============================================================================
// POWER STATE FUNCTIONS
// =============================================================================
/**
 * @brief Enter hibernate mode for low power operation
 * @param kbms Pointer to keyboard BMS structure
 * @return true if successful, false otherwise
 */
bool keyboard_bms_enter_hibernate(keyboard_bms_t *kbms)
{
    if (!kbms || !kbms->initialized) {
        LOG_ERROR("BMS not initialized");
        return false;
    }

    LOG_INFO("BMS entering hibernate mode");

    // Read current HibCfg register
    uint16_t hibcfg;
    if (!i2c_read_register(kbms->i2c_address, REG_HIBCFG, &hibcfg)) {
        LOG_ERROR("Failed to read HibCfg register");
        return false;
    }

    // Enable hibernate mode (set EnHib bit)
    hibcfg |= 0x8000;  // Set bit 15 (EnHib)

    if (!i2c_write_register(kbms->i2c_address, REG_HIBCFG, hibcfg)) {
        LOG_ERROR("Failed to enable hibernate mode");
        return false;
    }

    // Store hibernate state
    kbms->in_hibernate = true;

    LOG_DEBUG("BMS hibernate mode enabled, consumption reduced to ~7µA");
    return true;
}

/**
 * @brief Wake up from hibernate mode and return to active operation
 * @param kbms Pointer to keyboard BMS structure
 * @return true if successful, false otherwise
 */
bool keyboard_bms_wake_from_hibernate(keyboard_bms_t *kbms)
{
    if (!kbms || !kbms->initialized) {
        LOG_ERROR("BMS not initialized");
        return false;
    }

    if (!kbms->in_hibernate) {
        LOG_DEBUG("BMS already in active mode");
        return true;
    }

    LOG_INFO("BMS waking from hibernate mode");

    // Send soft-wakeup command to speed up response
    if (!i2c_write_register(kbms->i2c_address, REG_COMMAND, 0x90)) {
        LOG_WARNING("Failed to send soft-wakeup command");
    }

    // Small delay for wakeup
    HAL_Delay(1);

    // Clear command register
    if (!i2c_write_register(kbms->i2c_address, REG_COMMAND, 0x0000)) {
        LOG_WARNING("Failed to clear command register");
    }

    // Read current HibCfg register
    uint16_t hibcfg;
    if (!i2c_read_register(kbms->i2c_address, REG_HIBCFG, &hibcfg)) {
        LOG_ERROR("Failed to read HibCfg register");
        return false;
    }

    // Disable hibernate mode (clear EnHib bit) but keep other settings
    hibcfg &= ~0x8000;  // Clear bit 15 (EnHib)

    if (!i2c_write_register(kbms->i2c_address, REG_HIBCFG, hibcfg)) {
        LOG_ERROR("Failed to disable hibernate mode");
        return false;
    }

    // Clear hibernate state
    kbms->in_hibernate = false;

    // Wait for data to be ready after wakeup (~710ms max, but usually much faster)
    uint16_t fstat;
    uint32_t timeout = 1000;  // 1 second timeout

    while (timeout--) {
        if (i2c_read_register(kbms->i2c_address, REG_FSTAT, &fstat)) {
            if (!(fstat & FSTAT_DNR)) {
                LOG_DEBUG("BMS active mode restored, data ready");
                return true;
            }
        }
        HAL_Delay(1);
    }

    LOG_WARNING("BMS wakeup completed but data not ready within timeout");
    return true;  // Still return true as hibernate was disabled
}

/**
 * @brief Check if BMS is currently in hibernate mode
 * @param kbms Pointer to keyboard BMS structure
 * @return true if in hibernate, false if active or error
 */
bool keyboard_bms_is_hibernating(keyboard_bms_t *kbms)
{
    if (!kbms || !kbms->initialized) {
        return false;
    }

    return kbms->in_hibernate;
}

/**
 * @brief Enter full shutdown mode (lowest power ~1µA)
 * @param kbms Pointer to keyboard BMS structure
 * @param timeout_seconds Timeout before shutdown (0-65535 seconds)
 * @return true if successful, false otherwise
 * @note This will stop all fuel gauge functions. Wake with I2C activity.
 */
bool keyboard_bms_enter_shutdown(keyboard_bms_t *kbms, uint16_t timeout_seconds)
{
    if (!kbms || !kbms->initialized) {
        LOG_ERROR("BMS not initialized");
        return false;
    }

    LOG_INFO("BMS entering shutdown mode with %d second timeout", timeout_seconds);

    // Set shutdown timer (175.8ms resolution)
    uint16_t timer_value = (timeout_seconds * 1000) / 176;  // Convert to timer units
    if (!i2c_write_register(kbms->i2c_address, REG_SHDNTIMER, timer_value)) {
        LOG_ERROR("Failed to set shutdown timer");
        return false;
    }

    // Read current config
    uint16_t config;
    if (!i2c_read_register(kbms->i2c_address, REG_CONFIG, &config)) {
        LOG_ERROR("Failed to read config register");
        return false;
    }

    // Enable shutdown mode
    config |= CONFIG_SHDN;

    if (!i2c_write_register(kbms->i2c_address, REG_CONFIG, config)) {
        LOG_ERROR("Failed to enable shutdown mode");
        return false;
    }

    kbms->in_shutdown = true;

    LOG_WARNING("BMS will shutdown in %d seconds", timeout_seconds);
    return true;
}

void system_wake_from_lpm(void) {
    // Wake BMS first
    keyboard_bms_wake_from_hibernate(&g_bms);

    // Check for faults immediately
    keyboard_bms_event_t event = keyboard_bms_update(&g_bms, HAL_GetTick());

    if (event != KEYBOARD_BMS_EVENT_NONE) {
        // Handle any events/faults
        LOG_INFO("BMS event on wake: %s", keyboard_bms_get_event_string(event));
    }
}
