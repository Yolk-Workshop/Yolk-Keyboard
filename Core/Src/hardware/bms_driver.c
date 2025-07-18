/**
 * @file bms_driver.c
 * @brief Implementation of essential BMS driver for keyboard applications
 */

#include "bms_driver.h"
#include <stdlib.h>

// External I2C functions for I2C Bus 1
extern bool i2c1_write_reg16(uint8_t addr, uint8_t reg, uint16_t value);
extern bool i2c1_read_reg16(uint8_t addr, uint8_t reg, uint16_t *value);

// =============================================================================
// PRIVATE CONSTANTS
// =============================================================================

#define BMS_POR_TIMEOUT_COUNT 20   /**< POR timeout iterations */
#define BMS_DEFAULT_RSENSE_MOHM 10 /**< Default sense resistor (10mΩ) */

// Default safety limits for keyboard application
static const bms_limits_t default_limits = {
    .voltage_min_mv = 3200, // 3.2V minimum (safe for most Li-ion)
    .voltage_max_mv = 4300, // 4.3V maximum (safety margin)
    .temp_min_c = 0,        // 0°C minimum
    .temp_max_c = 60,       // 60°C maximum
    .current_max_ma = 1000, // 1A maximum discharge
    .soc_min_percent = 5    // 5% minimum SOC
};

// =============================================================================
// PRIVATE HELPER FUNCTIONS
// =============================================================================

/**
 * @brief Convert voltage register value to millivolts
 */
static uint16_t voltage_reg_to_mv(uint16_t reg_val)
{
    // MAX17055: 78.125µV per LSB
    return (uint16_t)((uint32_t)reg_val * 78125UL / 1000000UL);
}

/**
 * @brief Convert current register value to milliamps
 */
static int16_t current_reg_to_ma(uint16_t reg_val, uint8_t rsense_mohm)
{
    // Current LSB = 1.5625µV / Rsense
    int32_t current_ua = ((int16_t)reg_val * 15625L) / (rsense_mohm * 10L);
    return (int16_t)(current_ua / 1000);
}

/**
 * @brief Convert temperature register value to Celsius
 */
static int16_t temp_reg_to_celsius(uint16_t reg_val)
{
    // 1/256°C per LSB, offset by -40°C
    return (int16_t)(reg_val / 256) - 40;
}

/**
 * @brief Convert SOC register value to percentage
 */
static uint8_t soc_reg_to_percent(uint16_t reg_val)
{
    // Upper 8 bits are integer percentage
    return (uint8_t)(reg_val >> 8);
}

/**
 * @brief Convert power register value to milliwatts
 */
static int16_t power_reg_to_mw(uint16_t reg_val, uint8_t rsense_mohm)
{
    // Power LSB = 0.8mW with 10mΩ sense resistor
    int32_t power_uw = ((int16_t)reg_val * 8000L * 10L) / rsense_mohm;
    return (int16_t)(power_uw / 1000);
}

/**
 * @brief Wait for power-on reset to complete
 */
static bool wait_for_por_complete(bms_driver_t *bms)
{
    uint16_t status;
    uint8_t timeout = BMS_POR_TIMEOUT_COUNT;

    do
    {
        if (!i2c1_read_reg16(bms->i2c_addr, BMS_STATUS, &status))
        {
            return false;
        }

        if (!(status & BMS_STATUS_POR))
        {
            return true; // POR complete
        }

        timeout--;
    } while (timeout > 0);

    return false; // Timeout
}

/**
 * @brief Configure alert thresholds
 */
static bool configure_alert_thresholds(bms_driver_t *bms)
{
    // Convert voltage limits to register values
    uint16_t vmax = (bms->limits.voltage_max_mv * 1000UL) / 78125UL;
    uint16_t vmin = (bms->limits.voltage_min_mv * 1000UL) / 78125UL;
    uint16_t valrt = (vmax << 8) | (vmin & 0xFF);

    if (!i2c1_write_reg16(bms->i2c_addr, BMS_VALRT_TH, valrt))
    {
        return false;
    }

    // Convert temperature limits to register values
    uint16_t tmax = (bms->limits.temp_max_c + 40) * 256;
    uint16_t tmin = (bms->limits.temp_min_c + 40) * 256;
    uint16_t talrt = (tmax << 8) | (tmin & 0xFF);

    if (!i2c1_write_reg16(bms->i2c_addr, BMS_TALRT_TH, talrt))
    {
        return false;
    }

    // Set SOC alert thresholds
    uint16_t salrt = (0xFF << 8) | bms->limits.soc_min_percent;

    return i2c1_write_reg16(bms->i2c_addr, BMS_SALRT_TH, salrt);
}

// =============================================================================
// PUBLIC API IMPLEMENTATION
// =============================================================================

bool bms_init(bms_driver_t *bms, uint8_t i2c_addr, uint16_t capacity_mah, uint8_t rsense_mohm)
{
    if (bms == NULL)
    {
        return false;
    }

    // Initialize structure
    bms->i2c_addr = i2c_addr;
    bms->design_capacity_mah = capacity_mah;
    bms->rsense_mohm = (rsense_mohm == 0) ? BMS_DEFAULT_RSENSE_MOHM : rsense_mohm;
    bms->limits = default_limits;
    bms->initialized = false;
    bms->alerts_enabled = false;
    bms->low_power_mode = false;

    // Clear status
    bms->status.voltage_mv = 0;
    bms->status.current_ma = 0;
    bms->status.temperature_c = 25;
    bms->status.soc_percent = 0;
    bms->status.capacity_mah = 0;
    bms->status.power_mw = 0;
    bms->status.alerts = 0;
    bms->status.battery_present = false;
    bms->status.charging = false;

    // Wait for power-on reset completion
    if (!wait_for_por_complete(bms))
    {
        return false;
    }

    // Configure for EZ mode operation
    if (!i2c1_write_reg16(bms->i2c_addr, BMS_DESIGN_CAP, capacity_mah))
    {
        return false;
    }

    // Set charge termination current (C/10)
    uint16_t term_current = capacity_mah / 10;
    if (!i2c1_write_reg16(bms->i2c_addr, BMS_ICH_G_TERM, term_current))
    {
        return false;
    }

    // Enable basic configuration with alerts
    uint16_t config = BMS_CONFIG_AEN | BMS_CONFIG_BER | BMS_CONFIG_BEI;
    if (!i2c1_write_reg16(bms->i2c_addr, BMS_CONFIG, config))
    {
        return false;
    }

    bms->initialized = true;
    bms->alerts_enabled = true;

    return true;
}

bool bms_set_limits(bms_driver_t *bms, const bms_limits_t *limits)
{
    if (bms == NULL || !bms->initialized || limits == NULL)
    {
        return false;
    }

    bms->limits = *limits;

    return configure_alert_thresholds(bms);
}

bool bms_update(bms_driver_t *bms)
{
    if (bms == NULL || !bms->initialized)
    {
        return false;
    }

    uint16_t reg_val;

    // Read voltage
    if (!i2c1_read_reg16(bms->i2c_addr, BMS_VCELL, &reg_val))
    {
        return false;
    }
    bms->status.voltage_mv = voltage_reg_to_mv(reg_val);

    // Read current
    if (!i2c1_read_reg16(bms->i2c_addr, BMS_CURRENT, &reg_val))
    {
        return false;
    }
    bms->status.current_ma = current_reg_to_ma(reg_val, bms->rsense_mohm);

    // Read temperature
    if (!i2c1_read_reg16(bms->i2c_addr, BMS_TEMP, &reg_val))
    {
        return false;
    }
    bms->status.temperature_c = temp_reg_to_celsius(reg_val);

    // Read state of charge
    if (!i2c1_read_reg16(bms->i2c_addr, BMS_REP_SOC, &reg_val))
    {
        return false;
    }
    bms->status.soc_percent = soc_reg_to_percent(reg_val);

    // Read remaining capacity
    if (!i2c1_read_reg16(bms->i2c_addr, BMS_REP_CAP, &reg_val))
    {
        return false;
    }
    bms->status.capacity_mah = reg_val;

    // Read power
    if (!i2c1_read_reg16(bms->i2c_addr, BMS_POWER, &reg_val))
    {
        return false;
    }
    bms->status.power_mw = power_reg_to_mw(reg_val, bms->rsense_mohm);

    // Read status and alerts
    if (!i2c1_read_reg16(bms->i2c_addr, BMS_STATUS, &reg_val))
    {
        return false;
    }
    bms->status.alerts = reg_val;
    bms->status.battery_present = !(reg_val & BMS_STATUS_BR);
    bms->status.charging = (bms->status.current_ma > 50); // 50mA threshold for charging

    return true;
}

bool bms_get_status(bms_driver_t *bms, bms_status_t *status)
{
    if (bms == NULL || !bms->initialized || status == NULL)
    {
        return false;
    }

    *status = bms->status;
    return true;
}

uint8_t bms_get_soc(bms_driver_t *bms)
{
    if (bms == NULL || !bms->initialized)
    {
        return 0xFF; // Error value
    }

    return bms->status.soc_percent;
}

uint16_t bms_get_voltage(bms_driver_t *bms)
{
    if (bms == NULL || !bms->initialized)
    {
        return 0;
    }

    return bms->status.voltage_mv;
}

int16_t bms_get_current(bms_driver_t *bms)
{
    if (bms == NULL || !bms->initialized)
    {
        return 0;
    }

    return bms->status.current_ma;
}

int16_t bms_get_temperature(bms_driver_t *bms)
{
    if (bms == NULL || !bms->initialized)
    {
        return 25; // Default room temperature
    }

    return bms->status.temperature_c;
}

bool bms_is_battery_present(bms_driver_t *bms)
{
    if (bms == NULL || !bms->initialized)
    {
        return false;
    }

    return bms->status.battery_present;
}

bool bms_is_charging(bms_driver_t *bms)
{
    if (bms == NULL || !bms->initialized)
    {
        return false;
    }

    return bms->status.charging;
}

uint16_t bms_get_alerts(bms_driver_t *bms)
{
    if (bms == NULL || !bms->initialized)
    {
        return 0;
    }

    // Return only relevant alert bits
    return bms->status.alerts & (BMS_STATUS_VMN | BMS_STATUS_VMX |
                                 BMS_STATUS_TMN | BMS_STATUS_TMX |
                                 BMS_STATUS_SMN | BMS_STATUS_IMX |
                                 BMS_STATUS_BR | BMS_STATUS_BI);
}

bool bms_clear_alerts(bms_driver_t *bms, uint16_t alert_mask)
{
    if (bms == NULL || !bms->initialized)
    {
        return false;
    }

    uint16_t status;
    if (!i2c1_read_reg16(bms->i2c_addr, BMS_STATUS, &status))
    {
        return false;
    }

    // Clear specified alerts
    status &= ~alert_mask;

    return i2c1_write_reg16(bms->i2c_addr, BMS_STATUS, status);
}

bool bms_is_safe(bms_driver_t *bms)
{
    if (bms == NULL || !bms->initialized)
    {
        return false;
    }

    // Check if battery is present
    if (!bms->status.battery_present)
    {
        return false;
    }

    // Check voltage limits
    if (bms->status.voltage_mv < bms->limits.voltage_min_mv ||
        bms->status.voltage_mv > bms->limits.voltage_max_mv)
    {
        return false;
    }

    // Check temperature limits
    if (bms->status.temperature_c < bms->limits.temp_min_c ||
        bms->status.temperature_c > bms->limits.temp_max_c)
    {
        return false;
    }

    // Check SOC minimum
    if (bms->status.soc_percent <= bms->limits.soc_min_percent)
    {
        return false;
    }

    // Check discharge current limit (negative current = discharge)
    if (bms->status.current_ma < -(int16_t)bms->limits.current_max_ma)
    {
        return false;
    }

    return true;
}

bool bms_enter_low_power(bms_driver_t *bms)
{
    if (bms == NULL || !bms->initialized)
    {
        return false;
    }

    uint16_t config2;
    if (!i2c1_read_reg16(bms->i2c_addr, BMS_CONFIG2, &config2))
    {
        return false;
    }

    // Set hibernation mode bit for ultra-low power
    config2 |= 0x8000;

    if (!i2c1_write_reg16(bms->i2c_addr, BMS_CONFIG2, config2))
    {
        return false;
    }

    bms->low_power_mode = true;
    return true;
}

bool bms_exit_low_power(bms_driver_t *bms)
{
    if (bms == NULL || !bms->initialized)
    {
        return false;
    }

    uint16_t config2;
    if (!i2c1_read_reg16(bms->i2c_addr, BMS_CONFIG2, &config2))
    {
        return false;
    }

    // Clear hibernation mode bit
    config2 &= ~0x8000;

    if (!i2c1_write_reg16(bms->i2c_addr, BMS_CONFIG2, config2))
    {
        return false;
    }

    bms->low_power_mode = false;
    return true;
}

bool bms_reset(bms_driver_t *bms)
{
    if (bms == NULL || !bms->initialized)
    {
        return false;
    }

    // For MAX17055, reset is typically done by power cycling
    // or by clearing the POR bit and reinitializing

    // Wait for POR to complete after reset
    if (!wait_for_por_complete(bms))
    {
        return false;
    }

    // Reinitialize with current settings
    return bms_init(bms, bms->i2c_addr, bms->design_capacity_mah, bms->rsense_mohm);
}
