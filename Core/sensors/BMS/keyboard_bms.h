/**
 * @file keyboard_bms.h
 * @brief Keyboard BMS API with alert and charging control
 */

#ifndef KEYBOARD_BMS_H
#define KEYBOARD_BMS_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// =============================================================================
// MAX17055 REGISTER DEFINITIONS
// =============================================================================

// Primary registers
#define REG_STATUS          0x00
#define REG_VCELL           0x09
#define REG_CURRENT         0x0A
#define REG_AVGCURRENT      0x0B
#define REG_REPSOC          0x06
#define REG_REPCAP          0x05
#define REG_FULLCAPREP      0x10
#define REG_TTE             0x11
#define REG_TTF             0x20
#define REG_TEMP            0x08
#define REG_CYCLES          0x17
#define REG_DESIGNCAP       0x18
#define REG_ICHGTERM        0x1E
#define REG_VEMPTY          0x3A
#define REG_FSTAT           0x3D
#define REG_HIBCFG          0xBA
#define REG_CONFIG          0x1D
#define REG_CONFIG2         0xBB
#define REG_MODELCFG        0xDB
#define REG_DQACC           0x45
#define REG_DPACC           0x46
#define REG_COMMAND         0x60
#define REG_SHDNTIMER  		0x3F

// Alert registers
#define REG_VALRTTH         0x01    // Voltage alert thresholds
#define REG_TALRTTH         0x02    // Temperature alert thresholds
#define REG_SALRTTH         0x03    // SOC alert thresholds
#define REG_IALRTTH         0xB4    // Current alert thresholds

// Status register bits
#define STATUS_POR          0x0002  // Power-on reset
#define STATUS_BST          0x0008  // Battery status
#define STATUS_IMN          0x0004  // Current minimum alert
#define STATUS_IMX          0x0020  // Current maximum alert
#define STATUS_VMN          0x0080  // Voltage minimum alert
#define STATUS_VMX          0x0100  // Voltage maximum alert
#define STATUS_TMN          0x0200  // Temperature minimum alert
#define STATUS_TMX          0x0400  // Temperature maximum alert
#define STATUS_SMN          0x0800  // SOC minimum alert
#define STATUS_SMX          0x1000  // SOC maximum alert
#define STATUS_BI           0x0040  // Battery insertion
#define STATUS_BR           0x8000  // Battery removal

// FStat register bits
#define FSTAT_DNR           0x0001  // Data not ready

// ModelCfg register bits
#define MODELCFG_REFRESH    0x8000

// Config register bits for alerts
#define CONFIG_AEN          0x0004  // Alert enable
#define CONFIG_BEI          0x0002  // Battery insertion alert
#define CONFIG_BER          0x0001  // Battery removal alert
#define CONFIG_SHDN     	0x0080

// Default register values
#define DEFAULT_VEMPTY      0xA561  // 3.3V/3.88V
#define DEFAULT_ICHGTERM    0x0640  // 250mA
#define DEFAULT_CONFIG      0x2210
#define DEFAULT_CONFIG2     0x3658
#define DEFAULT_HIBCFG      0x870C

// =============================================================================
// CONSTANTS
// =============================================================================

#define KEYBOARD_BMS_I2C_ADDR           0x36
#define KEYBOARD_SENSE_RESISTOR         10      // 10mΩ sense resistor
#define KEYBOARD_BATTERY_CAPACITY_DEFAULT 2000  // Default LiPo capacity (mAh)

// LiPo battery specifications
#define KEYBOARD_LIPO_VOLTAGE_MIN       3000    // LiPo minimum voltage (mV)
#define KEYBOARD_LIPO_VOLTAGE_MAX       4200    // LiPo maximum voltage (mV)
#define KEYBOARD_LIPO_VOLTAGE_NOMINAL   3700    // LiPo nominal voltage (mV)
#define KEYBOARD_LIPO_VOLTAGE_EMPTY     3200    // LiPo empty threshold (mV)
#define KEYBOARD_LIPO_VOLTAGE_FULL      4150    // LiPo full threshold (mV)

// Battery level thresholds (%)
#define KEYBOARD_BATTERY_FULL           95      // Full battery
#define KEYBOARD_BATTERY_GOOD           50      // Good battery
#define KEYBOARD_BATTERY_LOW            20      // Low battery
#define KEYBOARD_BATTERY_CRITICAL       10      // Critical battery
#define KEYBOARD_BATTERY_SHUTDOWN       5       // Shutdown threshold

// Update intervals (ms)
#define KEYBOARD_BMS_UPDATE_FAST        500     // Fast update
#define KEYBOARD_BMS_UPDATE_NORMAL      1000    // Normal update
#define KEYBOARD_BMS_UPDATE_SLOW        5000    // Slow update

// Charge detection thresholds
#define KEYBOARD_CHARGE_CURRENT_MIN     50      // Minimum charging current (mA)
#define KEYBOARD_CHARGE_CURRENT_TERM    25      // Charge termination current (mA)

// Charging control thresholds
#define CHARGE_STOP_SOC                 100     // Stop charging at 100%
#define CHARGE_RESUME_SOC               95      // Resume charging at 95% (hysteresis)
#define CHARGE_TEMP_MIN                 0       // Minimum charge temperature (°C)
#define CHARGE_TEMP_MAX                 45      // Maximum charge temperature (°C)
#define CHARGE_VOLTAGE_MAX              4200    // Maximum charge voltage (mV)
#define CHARGE_CURRENT_LIMIT            1000    // Maximum charge current (mA)

// Alert thresholds
#define ALERT_SOC_LOW                   20      // Low SOC alert (%)
#define ALERT_SOC_CRITICAL              10      // Critical SOC alert (%)
#define ALERT_VOLTAGE_LOW               3200    // Low voltage alert (mV)
#define ALERT_VOLTAGE_HIGH              4250    // High voltage alert (mV)
#define ALERT_TEMP_LOW                  -10     // Low temperature alert (°C)
#define ALERT_TEMP_HIGH                 60      // High temperature alert (°C)
#define ALERT_CURRENT_LOW               -3000   // High discharge current alert (mA)
#define ALERT_CURRENT_HIGH              2000    // High charge current alert (mA)

// =============================================================================
// TYPE DEFINITIONS
// =============================================================================

/**
 * @brief Battery level enumeration
 */
typedef enum {
    KEYBOARD_BATTERY_UNKNOWN = 0,
    KEYBOARD_BATTERY_SHUTDOWN_LEVEL,    // < 5%
    KEYBOARD_BATTERY_CRITICAL_LEVEL,    // 5-10%
    KEYBOARD_BATTERY_LOW_LEVEL,         // 10-20%
    KEYBOARD_BATTERY_GOOD_LEVEL,        // 20-95%
    KEYBOARD_BATTERY_FULL_LEVEL         // > 95%
} keyboard_battery_level_t;

/**
 * @brief Charging status
 */
typedef enum {
    KEYBOARD_CHARGE_UNKNOWN = 0,
    KEYBOARD_CHARGE_NOT_CHARGING,       // On battery power
    KEYBOARD_CHARGE_CHARGING,           // Currently charging
    KEYBOARD_CHARGE_CHARGE_COMPLETE,    // Charge complete (full)
    KEYBOARD_CHARGE_ERROR               // Charging error
} keyboard_charge_status_t;

/**
 * @brief Charging control states
 */
typedef enum {
    KEYBOARD_CHARGE_STATE_DISABLED = 0,     // Charging disabled
    KEYBOARD_CHARGE_STATE_ENABLED,          // Charging enabled
    KEYBOARD_CHARGE_STATE_SUSPENDED,        // Temporarily suspended
    KEYBOARD_CHARGE_STATE_ERROR             // Error condition
} keyboard_charge_control_t;

/**
 * @brief Charging stop reasons
 */
typedef enum {
    KEYBOARD_CHARGE_STOP_NONE = 0,          // No stop reason
    KEYBOARD_CHARGE_STOP_SOC_FULL,          // Battery full (100%)
    KEYBOARD_CHARGE_STOP_TEMP_HIGH,         // Temperature too high
    KEYBOARD_CHARGE_STOP_TEMP_LOW,          // Temperature too low
    KEYBOARD_CHARGE_STOP_VOLTAGE_HIGH,      // Voltage too high
    KEYBOARD_CHARGE_STOP_CURRENT_HIGH,      // Current too high
    KEYBOARD_CHARGE_STOP_TIMEOUT,           // Charge timeout
    KEYBOARD_CHARGE_STOP_ERROR              // BMS error
} keyboard_charge_stop_reason_t;

/**
 * @brief Power good status
 */
typedef enum {
    KEYBOARD_POWER_GOOD_UNKNOWN = 0,
    KEYBOARD_POWER_GOOD_PRESENT,            // External power present
    KEYBOARD_POWER_GOOD_ABSENT              // External power absent
} keyboard_power_good_t;

/**
 * @brief Charge status from hardware
 */
typedef enum {
    KEYBOARD_CHARGE_HW_STATUS_UNKNOWN = 0,
    KEYBOARD_CHARGE_HW_STATUS_CHARGING,     // Hardware is charging
    KEYBOARD_CHARGE_HW_STATUS_COMPLETE,     // Hardware charge complete
    KEYBOARD_CHARGE_HW_STATUS_FAULT         // Hardware fault
} keyboard_charge_hw_status_t;

/**
 * @brief Battery information structure
 */
typedef struct {
    uint8_t soc_percent;                    // State of charge (0-100%)
    uint16_t voltage_mv;                    // Battery voltage (mV)
    int16_t current_ma;                     // Current (mA, + = charge, - = discharge)
    uint16_t capacity_mah;                  // Remaining capacity (mAh)
    uint16_t design_capacity_mah;           // Design capacity (mAh)
    keyboard_battery_level_t level;         // Battery level category
    keyboard_charge_status_t charge_status; // Charging status
    bool battery_present;                   // Battery connected
    uint16_t time_to_empty_min;            // Est. time to empty (minutes, 0xFFFF if unknown)
    uint16_t time_to_full_min;             // Est. time to full (minutes, 0xFFFF if not charging)
    uint8_t health_percent;                 // Battery health (0-100%)
} keyboard_battery_info_t;

/**
 * @brief BMS events
 */
typedef enum {
    KEYBOARD_BMS_EVENT_NONE = 0,
    KEYBOARD_BMS_EVENT_BATTERY_LOW,         // Battery level dropped to low
    KEYBOARD_BMS_EVENT_BATTERY_CRITICAL,    // Battery level critical
    KEYBOARD_BMS_EVENT_BATTERY_FULL,        // Battery reached full charge
    KEYBOARD_BMS_EVENT_CHARGE_START,        // Charging started
    KEYBOARD_BMS_EVENT_CHARGE_COMPLETE,     // Charging completed
    KEYBOARD_BMS_EVENT_BATTERY_REMOVED,     // Battery disconnected
    KEYBOARD_BMS_EVENT_BATTERY_INSERTED,    // Battery connected
    KEYBOARD_BMS_EVENT_VOLTAGE_WARNING,     // Voltage outside safe range
    KEYBOARD_BMS_EVENT_SHUTDOWN_WARNING     // Immediate shutdown required
} keyboard_bms_event_t;

/**
 * @brief Main keyboard BMS state structure
 */
typedef struct {
    // Hardware configuration
    uint8_t i2c_address;
    uint16_t design_capacity_mah;
    uint8_t sense_resistor_mohm;

    // Battery state
    keyboard_battery_info_t battery_info;
    keyboard_battery_level_t last_level;
    keyboard_charge_status_t last_charge_status;

    // Timing
    uint32_t last_update_time_ms;
    uint16_t update_interval_ms;

    // Status flags
    bool initialized;
    bool battery_present;
    bool safe_to_operate;

    // Power management state
	bool in_hibernate;
	bool in_shutdown;

    // Charging control
    keyboard_charge_control_t charge_state;
    keyboard_charge_stop_reason_t stop_reason;
    keyboard_power_good_t power_good;
    keyboard_charge_hw_status_t hw_charge_status;

    // Alert configuration
    bool alerts_enabled;
    uint32_t last_alert_time_ms;
    uint16_t alert_debounce_ms;

    // Charging parameters
    uint16_t charge_timeout_minutes;
    uint32_t charge_start_time_ms;

    // Safety limits
    int16_t charge_temp_min;
    int16_t charge_temp_max;
    uint16_t charge_voltage_max;
    uint16_t charge_current_max;

    // SOC charging limits
    uint8_t charge_stop_soc;
    uint8_t charge_resume_soc;

} keyboard_bms_t;


extern keyboard_bms_t g_bms;
// =============================================================================
// CORE API FUNCTIONS
// =============================================================================

/**
 * @brief Initialize keyboard BMS with configurable capacity
 * @param kbms Pointer to keyboard BMS structure
 * @param capacity_mah Battery capacity in mAh (0 = use default 2000mAh)
 * @return true if successful, false otherwise
 */
bool keyboard_bms_init(keyboard_bms_t *kbms, uint16_t capacity_mah);

/**
 * @brief Initialize BMS with alert and charging control
 * @param kbms Pointer to BMS structure
 * @param capacity_mah Battery capacity in mAh
 * @return true if successful, false otherwise
 */
bool keyboard_bms_init_with_charging(keyboard_bms_t *kbms, uint16_t capacity_mah);

/**
 * @brief Update battery status and detect events
 * @param kbms Pointer to keyboard BMS structure
 * @param current_time_ms Current system time in milliseconds
 * @return Detected event (KEYBOARD_BMS_EVENT_NONE if no event)
 */
keyboard_bms_event_t keyboard_bms_update(keyboard_bms_t *kbms, uint32_t current_time_ms);

/**
 * @brief Update BMS with charging control
 * @param kbms Pointer to BMS structure
 * @param current_time_ms Current system time in milliseconds
 * @return BMS event detected
 */
keyboard_bms_event_t keyboard_bms_update_with_charging(keyboard_bms_t *kbms, uint32_t current_time_ms);

/**
 * @brief Handle BMS alert interrupt (call from GPIO interrupt handler)
 * @param kbms Pointer to BMS structure
 * @return BMS event that triggered the alert
 */
keyboard_bms_event_t keyboard_bms_handle_alert(keyboard_bms_t *kbms);

/**
 * @brief Configure BMS alert thresholds
 * @param kbms Pointer to BMS structure
 * @return true if successful, false otherwise
 */
bool keyboard_bms_configure_alerts(keyboard_bms_t *kbms);

/**
 * @brief Get complete battery information
 * @param kbms Pointer to keyboard BMS structure
 * @param info Pointer to battery info structure to fill
 * @return true if successful, false otherwise
 */
bool keyboard_bms_get_info(keyboard_bms_t *kbms, keyboard_battery_info_t *info);

/**
 * @brief Get current battery level category
 * @param kbms Pointer to keyboard BMS structure
 * @return Current battery level category
 */
keyboard_battery_level_t keyboard_bms_get_level(keyboard_bms_t *kbms);

/**
 * @brief Get state of charge percentage
 * @param kbms Pointer to keyboard BMS structure
 * @return SOC percentage (0-100), 255 on error
 */
uint8_t keyboard_bms_get_soc(keyboard_bms_t *kbms);

/**
 * @brief Get battery voltage in millivolts
 * @param kbms Pointer to keyboard BMS structure
 * @return Voltage in mV, 0 on error
 */
uint16_t keyboard_bms_get_voltage(keyboard_bms_t *kbms);

/**
 * @brief Get battery current in milliamps
 * @param kbms Pointer to keyboard BMS structure
 * @return Current in mA (positive = charging, negative = discharging)
 */
int16_t keyboard_bms_get_current(keyboard_bms_t *kbms);

/**
 * @brief Get remaining capacity in mAh
 * @param kbms Pointer to keyboard BMS structure
 * @return Remaining capacity in mAh, 0 on error
 */
uint16_t keyboard_bms_get_capacity(keyboard_bms_t *kbms);

/**
 * @brief Check if battery is currently charging
 * @param kbms Pointer to keyboard BMS structure
 * @return true if charging, false otherwise
 */
bool keyboard_bms_is_charging(keyboard_bms_t *kbms);

/**
 * @brief Check if battery is present and connected
 * @param kbms Pointer to keyboard BMS structure
 * @return true if battery present, false otherwise
 */
bool keyboard_bms_is_battery_present(keyboard_bms_t *kbms);

/**
 * @brief Check if it's safe to operate keyboard
 * @param kbms Pointer to keyboard BMS structure
 * @return true if safe to operate, false if should shutdown
 */
bool keyboard_bms_is_safe_to_operate(keyboard_bms_t *kbms);

/**
 * @brief Get estimated runtime in minutes
 * @param kbms Pointer to keyboard BMS structure
 * @return Estimated runtime in minutes, 0xFFFF if unknown
 */
uint16_t keyboard_bms_get_runtime_minutes(keyboard_bms_t *kbms);

/**
 * @brief Get estimated charge time in minutes
 * @param kbms Pointer to keyboard BMS structure
 * @return Estimated charge time in minutes, 0xFFFF if not charging
 */
uint16_t keyboard_bms_get_charge_time_minutes(keyboard_bms_t *kbms);

/**
 * @brief Set update interval for automatic updates
 * @param kbms Pointer to keyboard BMS structure
 * @param interval_ms Update interval in milliseconds
 * @return true if successful, false otherwise
 */
bool keyboard_bms_set_update_interval(keyboard_bms_t *kbms, uint16_t interval_ms);

/**
 * @brief Force immediate battery status update
 * @param kbms Pointer to keyboard BMS structure
 * @return Detected event from update
 */
keyboard_bms_event_t keyboard_bms_force_update(keyboard_bms_t *kbms);

/**
 * @brief Set custom battery capacity (useful for different battery sizes)
 * @param kbms Pointer to keyboard BMS structure
 * @param capacity_mah New battery capacity in mAh
 * @return true if successful, false otherwise
 */
bool keyboard_bms_set_capacity(keyboard_bms_t *kbms, uint16_t capacity_mah);

/**
 * @brief Get configured battery capacity
 * @param kbms Pointer to keyboard BMS structure
 * @return Configured battery capacity in mAh, 0 on error
 */
uint16_t keyboard_bms_get_design_capacity(keyboard_bms_t *kbms);

// =============================================================================
// CHARGING CONTROL FUNCTIONS
// =============================================================================

/**
 * @brief Enable or disable charging
 * @param kbms Pointer to BMS structure
 * @param enable true to enable charging, false to disable
 * @return true if successful, false otherwise
 */
bool keyboard_bms_set_charging(keyboard_bms_t *kbms, bool enable);

/**
 * @brief Get current charging state
 * @param kbms Pointer to BMS structure
 * @return Current charging control state
 */
keyboard_charge_control_t keyboard_bms_get_charge_state(keyboard_bms_t *kbms);

/**
 * @brief Get charging stop reason
 * @param kbms Pointer to BMS structure
 * @return Reason why charging was stopped
 */
keyboard_charge_stop_reason_t keyboard_bms_get_stop_reason(keyboard_bms_t *kbms);

/**
 * @brief Check if it's safe to charge
 * @param kbms Pointer to BMS structure
 * @return true if safe to charge, false otherwise
 */
bool keyboard_bms_is_safe_to_charge(keyboard_bms_t *kbms);

/**
 * @brief Set charging parameters
 * @param kbms Pointer to BMS structure
 * @param stop_soc SOC level to stop charging (%)
 * @param resume_soc SOC level to resume charging (%)
 * @param timeout_minutes Maximum charge time (minutes)
 * @return true if successful, false otherwise
 */
bool keyboard_bms_set_charge_params(keyboard_bms_t *kbms,
                                   uint8_t stop_soc,
                                   uint8_t resume_soc,
                                   uint16_t timeout_minutes);

/**
 * @brief Get power good status from GPIO
 * @param kbms Pointer to BMS structure
 * @return Power good status
 */
keyboard_power_good_t keyboard_bms_get_power_good(keyboard_bms_t *kbms);

/**
 * @brief Get hardware charge status from GPIO
 * @param kbms Pointer to BMS structure
 * @return Hardware charge status
 */
keyboard_charge_hw_status_t keyboard_bms_get_hw_charge_status(keyboard_bms_t *kbms);

// =============================================================================
// UTILITY FUNCTIONS
// =============================================================================

/**
 * @brief Get string representation of battery level
 * @param level Battery level enum value
 * @return String representation
 */
const char *keyboard_bms_get_level_string(keyboard_battery_level_t level);

/**
 * @brief Get string representation of charge status
 * @param status Charge status enum value
 * @return String representation
 */
const char *keyboard_bms_get_charge_status_string(keyboard_charge_status_t status);

/**
 * @brief Get string representation of BMS event
 * @param event BMS event enum value
 * @return String representation
 */
const char *keyboard_bms_get_event_string(keyboard_bms_event_t event);

/**
 * @brief Get string representation of charge control state
 * @param state Charge control state enum value
 * @return String representation
 */
const char *keyboard_bms_get_charge_state_string(keyboard_charge_control_t state);

/**
 * @brief Get string representation of charge stop reason
 * @param reason Charge stop reason enum value
 * @return String representation
 */
const char *keyboard_bms_get_stop_reason_string(keyboard_charge_stop_reason_t reason);

/**
 * @brief Get string representation of power good status
 * @param pg Power good enum value
 * @return String representation
 */
const char *keyboard_bms_get_power_good_string(keyboard_power_good_t pg);

/**
 * @brief Convert voltage to approximate SOC for LiPo battery
 * @param voltage_mv Battery voltage in mV
 * @return Approximate SOC percentage (0-100)
 */
uint8_t keyboard_bms_voltage_to_soc(uint16_t voltage_mv);

/**
 * @brief Enter hibernate mode for low power operation
 * @param kbms Pointer to keyboard BMS structure
 * @return true if successful, false otherwise
 */
bool keyboard_bms_enter_hibernate(keyboard_bms_t *kbms);

/**
 * @brief Wake up from hibernate mode and return to active operation
 * @param kbms Pointer to keyboard BMS structure
 * @return true if successful, false otherwise
 */
bool keyboard_bms_wake_from_hibernate(keyboard_bms_t *kbms);

/**
 * @brief Check if BMS is currently in hibernate mode
 * @param kbms Pointer to keyboard BMS structure
 * @return true if in hibernate, false if active or error
 */
bool keyboard_bms_is_hibernating(keyboard_bms_t *kbms);

/**
 * @brief Enter full shutdown mode (lowest power ~1µA)
 * @param kbms Pointer to keyboard BMS structure
 * @param timeout_seconds Timeout before shutdown (0-65535 seconds)
 * @return true if successful, false otherwise
 * @note This will stop all fuel gauge functions. Wake with I2C activity.
 */
bool keyboard_bms_enter_shutdown(keyboard_bms_t *kbms, uint16_t timeout_seconds);

void system_wake_from_lpm(void);

#ifdef __cplusplus
}
#endif

#endif // KEYBOARD_BMS_H
