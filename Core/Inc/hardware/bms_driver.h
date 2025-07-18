/**
 * @file bms_driver.h
 * @brief Essential BMS driver for MAX17055 - Keyboard application focused
 * @author K MUMBA
 * @version 1.0
 * @date 2025
 *
 * Minimal BMS driver for keyboard applications using MAX17055 fuel gauge
 * Focuses on essential battery monitoring without advanced features
 * Uses I2C Bus 1 (shared with proximity sensor and LED drivers at 400kHz)
 */

#ifndef INC_HARDWARE_BMS_DRIVER_H
#define INC_HARDWARE_BMS_DRIVER_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C"
{
#endif

// =============================================================================
// REGISTER DEFINITIONS (Essential only)
// =============================================================================

// Core Status and Measurement Registers
#define BMS_STATUS 0x00      /**< Status register */
#define BMS_VALRT_TH 0x01    /**< Voltage alert thresholds */
#define BMS_TALRT_TH 0x02    /**< Temperature alert thresholds */
#define BMS_SALRT_TH 0x03    /**< SOC alert thresholds */
#define BMS_REP_CAP 0x05     /**< Reported capacity */
#define BMS_REP_SOC 0x06     /**< Reported state of charge */
#define BMS_TEMP 0x08        /**< Temperature */
#define BMS_VCELL 0x09       /**< Cell voltage */
#define BMS_CURRENT 0x0A     /**< Current */
#define BMS_AVG_CURRENT 0x0B /**< Average current */

// Configuration Registers
#define BMS_CONFIG 0x1D     /**< Configuration */
#define BMS_DESIGN_CAP 0x18 /**< Design capacity */
#define BMS_ICH_G_TERM 0x22 /**< Charge termination current */
#define BMS_CONFIG2 0xBB    /**< Configuration 2 */

// Power Register
#define BMS_POWER 0xB1 /**< Instantaneous power */

// =============================================================================
// BIT DEFINITIONS
// =============================================================================

// Status Register Bits (Essential alerts only)
#define BMS_STATUS_POR 0x0002 /**< Power-on reset */
#define BMS_STATUS_IMN 0x0040 /**< Current minimum alert */
#define BMS_STATUS_IMX 0x4000 /**< Current maximum alert */
#define BMS_STATUS_VMN 0x0100 /**< Voltage minimum alert */
#define BMS_STATUS_VMX 0x1000 /**< Voltage maximum alert */
#define BMS_STATUS_TMN 0x0200 /**< Temperature minimum alert */
#define BMS_STATUS_TMX 0x2000 /**< Temperature maximum alert */
#define BMS_STATUS_SMN 0x0400 /**< SOC minimum alert */
#define BMS_STATUS_SMX 0x4000 /**< SOC maximum alert */
#define BMS_STATUS_BR 0x8000  /**< Battery removal */
#define BMS_STATUS_BI 0x0800  /**< Battery insertion */

// Configuration Bits
#define BMS_CONFIG_AEN 0x0004 /**< Alert enable */
#define BMS_CONFIG_BER 0x0001 /**< Battery removal detection */
#define BMS_CONFIG_BEI 0x0002 /**< Battery insertion detection */

    // =============================================================================
    // TYPE DEFINITIONS
    // =============================================================================

    /**
     * @brief BMS alert flags
     */
    typedef enum
    {
        BMS_ALERT_NONE = 0x0000,            /**< No alerts */
        BMS_ALERT_VOLTAGE_LOW = 0x0100,     /**< Voltage too low */
        BMS_ALERT_VOLTAGE_HIGH = 0x1000,    /**< Voltage too high */
        BMS_ALERT_TEMP_LOW = 0x0200,        /**< Temperature too low */
        BMS_ALERT_TEMP_HIGH = 0x2000,       /**< Temperature too high */
        BMS_ALERT_SOC_LOW = 0x0400,         /**< State of charge too low */
        BMS_ALERT_CURRENT_HIGH = 0x4000,    /**< Current too high */
        BMS_ALERT_BATTERY_REMOVED = 0x8000, /**< Battery removed */
        BMS_ALERT_BATTERY_INSERTED = 0x0800 /**< Battery inserted */
    } bms_alert_t;

    /**
     * @brief Battery safety limits
     */
    typedef struct
    {
        uint16_t voltage_min_mv; /**< Minimum safe voltage (mV) */
        uint16_t voltage_max_mv; /**< Maximum safe voltage (mV) */
        int16_t temp_min_c;      /**< Minimum safe temperature (°C) */
        int16_t temp_max_c;      /**< Maximum safe temperature (°C) */
        uint16_t current_max_ma; /**< Maximum discharge current (mA) */
        uint8_t soc_min_percent; /**< Minimum SOC before warning (%) */
    } bms_limits_t;

    /**
     * @brief Battery status data
     */
    typedef struct
    {
        uint16_t voltage_mv;   /**< Cell voltage (mV) */
        int16_t current_ma;    /**< Current (mA, + = charge, - = discharge) */
        int16_t temperature_c; /**< Temperature (°C) */
        uint8_t soc_percent;   /**< State of charge (0-100%) */
        uint16_t capacity_mah; /**< Remaining capacity (mAh) */
        int16_t power_mw;      /**< Power (mW) */
        uint16_t alerts;       /**< Active alert flags */
        bool battery_present;  /**< Battery connected */
        bool charging;         /**< Charging status */
    } bms_status_t;

    /**
     * @brief BMS driver state
     */
    typedef struct
    {
        uint8_t i2c_addr;             /**< I2C device address */
        uint16_t design_capacity_mah; /**< Design capacity */
        uint8_t rsense_mohm;          /**< Sense resistor value (mΩ) */
        bms_limits_t limits;          /**< Safety limits */
        bms_status_t status;          /**< Current status */
        bool initialized;             /**< Initialization flag */
        bool alerts_enabled;          /**< Alerts enabled flag */
        bool low_power_mode;          /**< Low power mode flag */
    } bms_driver_t;

    // =============================================================================
    // FUNCTION PROTOTYPES
    // =============================================================================

    /**
     * @brief Initialize BMS driver
     * @param bms Pointer to BMS structure
     * @param i2c_addr I2C address of MAX17055
     * @param capacity_mah Battery design capacity in mAh
     * @param rsense_mohm Sense resistor value in milliohms
     * @return true if successful, false otherwise
     */
    bool bms_init(bms_driver_t *bms, uint8_t i2c_addr, uint16_t capacity_mah, uint8_t rsense_mohm);

    /**
     * @brief Set safety limits
     * @param bms Pointer to BMS structure
     * @param limits Pointer to limits structure
     * @return true if successful, false otherwise
     */
    bool bms_set_limits(bms_driver_t *bms, const bms_limits_t *limits);

    /**
     * @brief Update battery status
     * @param bms Pointer to BMS structure
     * @return true if successful, false otherwise
     */
    bool bms_update(bms_driver_t *bms);

    /**
     * @brief Get current battery status
     * @param bms Pointer to BMS structure
     * @param status Pointer to status structure to fill
     * @return true if successful, false otherwise
     */
    bool bms_get_status(bms_driver_t *bms, bms_status_t *status);

    /**
     * @brief Get state of charge percentage
     * @param bms Pointer to BMS structure
     * @return SOC percentage (0-100), 0xFF on error
     */
    uint8_t bms_get_soc(bms_driver_t *bms);

    /**
     * @brief Get battery voltage in millivolts
     * @param bms Pointer to BMS structure
     * @return Voltage in mV, 0 on error
     */
    uint16_t bms_get_voltage(bms_driver_t *bms);

    /**
     * @brief Get battery current in milliamps
     * @param bms Pointer to BMS structure
     * @return Current in mA (positive = charging, negative = discharging)
     */
    int16_t bms_get_current(bms_driver_t *bms);

    /**
     * @brief Get battery temperature in Celsius
     * @param bms Pointer to BMS structure
     * @return Temperature in °C
     */
    int16_t bms_get_temperature(bms_driver_t *bms);

    /**
     * @brief Check if battery is present
     * @param bms Pointer to BMS structure
     * @return true if battery present, false otherwise
     */
    bool bms_is_battery_present(bms_driver_t *bms);

    /**
     * @brief Check if battery is charging
     * @param bms Pointer to BMS structure
     * @return true if charging, false otherwise
     */
    bool bms_is_charging(bms_driver_t *bms);

    /**
     * @brief Check active alerts
     * @param bms Pointer to BMS structure
     * @return Bitmask of active alerts
     */
    uint16_t bms_get_alerts(bms_driver_t *bms);

    /**
     * @brief Clear specific alerts
     * @param bms Pointer to BMS structure
     * @param alert_mask Bitmask of alerts to clear
     * @return true if successful, false otherwise
     */
    bool bms_clear_alerts(bms_driver_t *bms, uint16_t alert_mask);

    /**
     * @brief Check if it's safe to operate
     * @param bms Pointer to BMS structure
     * @return true if safe, false if any safety limit exceeded
     */
    bool bms_is_safe(bms_driver_t *bms);

    /**
     * @brief Enter low power mode
     * @param bms Pointer to BMS structure
     * @return true if successful, false otherwise
     */
    bool bms_enter_low_power(bms_driver_t *bms);

    /**
     * @brief Exit low power mode
     * @param bms Pointer to BMS structure
     * @return true if successful, false otherwise
     */
    bool bms_exit_low_power(bms_driver_t *bms);

    /**
     * @brief Reset BMS device
     * @param bms Pointer to BMS structure
     * @return true if successful, false otherwise
     */
    bool bms_reset(bms_driver_t *bms);

#ifdef __cplusplus
}
#endif

#endif // INC_HARDWARE_BMS_DRIVER_H
