/**
 * @file cap129x.h
 * @brief Updated CAP1293/CAP1296 capacitive touch controller driver with I2C interface
 * @version 2.0
 */

#ifndef SENSORS_DRIVERS_CAP129X_H
#define SENSORS_DRIVERS_CAP129X_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// =============================================================================
// ERROR CODES
// =============================================================================

typedef enum {
    CAP129X_OK = 0,
    CAP129X_ERROR_PARAM,
    CAP129X_ERROR_I2C,
    CAP129X_ERROR_TIMEOUT,
    CAP129X_ERROR_DEVICE,
    CAP129X_ERROR_CALIBRATION
} cap129x_error_t;

// =============================================================================
// I2C INTERFACE DEFINITION
// =============================================================================

typedef struct {
    // Basic I2C operations
    cap129x_error_t (*write)(uint8_t addr, uint8_t *data, uint16_t len);
    cap129x_error_t (*read)(uint8_t addr, uint8_t *data, uint16_t len);

    // Combined write-read operation
    cap129x_error_t (*write_read)(uint8_t addr, const uint8_t *tx_data, uint16_t tx_len,
                                  uint8_t *rx_data, uint16_t rx_len);

    // Register-based operations
    cap129x_error_t (*write_reg_byte)(uint8_t addr, uint8_t reg, uint8_t value);
    cap129x_error_t (*read_reg_byte)(uint8_t addr, uint8_t reg, uint8_t *value);

    // Utility functions
    void (*clear_i2c_irq)(void *i2c_instance);
    void (*delay_ms)(uint32_t ms);
} cap129x_i2c_interface_t;

// =============================================================================
// DEVICE CONFIGURATION
// =============================================================================

// Default SMBus address for both CAP1293 and CAP1296
#define CAP129X_DEFAULT_ADDRESS 0x28  // 0101_000b (7-bit address)

typedef enum {
    CAP129X_VARIANT_CAP1293 = 0,  // 3-channel variant
    CAP129X_VARIANT_CAP1296 = 1   // 6-channel variant
} cap129x_variant_t;

typedef enum {
    CAP129X_GAIN_1X = 0,
    CAP129X_GAIN_2X = 1,
    CAP129X_GAIN_4X = 2,
    CAP129X_GAIN_8X = 3
} cap129x_gain_t;

typedef enum {
    CAP129X_AVG_1_SAMPLE = 0,
    CAP129X_AVG_2_SAMPLES = 1,
    CAP129X_AVG_4_SAMPLES = 2,
    CAP129X_AVG_8_SAMPLES = 3
} cap129x_averaging_t;

typedef enum {
    CAP129X_SAMPLE_320US = 0,
    CAP129X_SAMPLE_640US = 1,
    CAP129X_SAMPLE_1280US = 2,
    CAP129X_SAMPLE_2560US = 3
} cap129x_sample_time_t;

typedef enum {
    CAP129X_CYCLE_35MS = 0,
    CAP129X_CYCLE_70MS = 1,
    CAP129X_CYCLE_105MS = 2,
    CAP129X_CYCLE_140MS = 3
} cap129x_cycle_time_t;

typedef enum {
    CAP129X_POWER_ACTIVE = 0,
    CAP129X_POWER_STANDBY = 1,
    CAP129X_POWER_COMBO = 2,
    CAP129X_POWER_DEEP_SLEEP = 3
} cap129x_power_state_t;

// Configuration structure
typedef struct {
    uint8_t sensitivity;
    uint8_t noise_threshold;
    cap129x_gain_t gain;
    cap129x_averaging_t averaging;
    cap129x_sample_time_t sample_time;
    cap129x_cycle_time_t cycle_time;
    bool signal_guard_enabled;
    bool digital_noise_filter;
    bool analog_noise_filter;
    bool multiple_touch_blocking;
    bool rf_noise_filter;
} cap129x_config_t;

// Status structure
typedef struct {
    bool touch_detected;
    bool multiple_touch;
    bool calibration_error;
    bool base_count_out_of_limit;
    bool power_led_on;
    uint8_t noise_flags;
    uint8_t raw_status;
} cap129x_status_t;

// Device structure
typedef struct {
    uint8_t i2c_addr;
    cap129x_variant_t variant;
    const cap129x_i2c_interface_t *i2c_if;
    cap129x_config_t config;
    cap129x_power_state_t power_state;
    uint8_t enabled_channels;
    uint8_t touch_status;
    uint16_t raw_deltas[6];
    uint16_t base_counts[6];
    uint8_t current_page;
    bool initialized;
    bool calibration_valid;
} cap129x_t;

// =============================================================================
// REGISTER DEFINITIONS
// =============================================================================

// Main registers
#define CAP129X_MAIN_CONTROL                    0x00
#define CAP129X_GENERAL_STATUS                  0x02
#define CAP129X_SENSOR_INPUT_STATUS             0x03
#define CAP129X_NOISE_FLAG_STATUS               0x0A
#define CAP129X_SENSOR_INPUT_1_DELTA_COUNT      0x10
#define CAP129X_SENSOR_INPUT_1_BASE_COUNT       0x50
#define CAP129X_CALIBRATION_ACTIVATE            0x26
#define CAP129X_INTERRUPT_ENABLE                0x27
#define CAP129X_REPEAT_RATE_ENABLE              0x28
#define CAP129X_MULTIPLE_TOUCH_CONFIG           0x2A
#define CAP129X_MULTIPLE_TOUCH_PATTERN          0x2B
#define CAP129X_MULTIPLE_TOUCH_PATTERN_CONFIG   0x2C
#define CAP129X_BASE_COUNT_OUT_OF_LIMIT         0x2D
#define CAP129X_RECALIBRATION_CONFIG            0x2F
#define CAP129X_SENSOR_INPUT_1_THRESHOLD        0x30
#define CAP129X_SENSOR_INPUT_1_NOISE_THRESHOLD  0x38
#define CAP129X_STANDBY_CHANNEL                 0x40
#define CAP129X_STANDBY_CONFIG                  0x41
#define CAP129X_STANDBY_SENSITIVITY             0x42
#define CAP129X_STANDBY_THRESHOLD               0x43
#define CAP129X_CONFIGURATION                   0x20
#define CAP129X_SENSOR_INPUT_ENABLE             0x21
#define CAP129X_SENSOR_INPUT_CONFIG             0x22
#define CAP129X_SENSOR_INPUT_CONFIG2            0x23
#define CAP129X_AVERAGING_SAMPLING              0x24
#define CAP129X_CONFIGURATION2                  0x44
#define CAP129X_POWER_BUTTON                    0x60
#define CAP129X_POWER_BUTTON_CONFIG             0x61
#define CAP129X_PRODUCT_ID                      0xFD
#define CAP129X_MANUFACTURER_ID                 0xFE
#define CAP129X_REVISION                        0xFF

// Register bit definitions
#define CAP129X_MAIN_CTRL_INT       			0x01  // Bit 0 - Interrupt
#define CAP129X_MAIN_CTRL_COMBO     			0x02  // Bit 1 - Combo
#define CAP129X_MAIN_CTRL_DSLEEP    			0x10  // Bit 4 - Deep Sleep
#define CAP129X_MAIN_CTRL_STBY      			0x20  // Bit 5 - Standby
#define CAP129X_MAIN_CTRL_GAIN_MASK 			0xC0  // Bits 6-7 - Gain[1:0]

#define CAP129X_STATUS_TOUCH                    0x01
#define CAP129X_STATUS_MTP                      0x02
#define CAP129X_STATUS_LED                      0x04
#define CAP129X_STATUS_BC_OUT                   0x08
#define CAP129X_STATUS_ACAL_FAIL                0x10
#define CAP129X_STATUS_RESET                    0x20

#define CAP129X_CONFIG_DIS_DIG_NOISE            0x01
#define CAP129X_CONFIG_DIS_ANA_NOISE            0x02
#define CAP129X_CONFIG_MTP_EN                   0x04
#define CAP129X_CONFIG_RPT_EN                   0x08
#define CAP129X_CONFIG_MAX_DUR_EN               0x10

#define CAP129X_CONFIG2_SIG_GUARD_EN            0x01
#define CAP129X_CONFIG2_DIS_RF_NOISE            0x02
#define CAP129X_CONFIG2_SHOW_RF_NOISE           0x04
#define CAP129X_CONFIG2_BLK_PWR_CTRL            0x08
#define CAP129X_CONFIG2_BLK_POL_MIR             0x10
#define CAP129X_CONFIG2_SHOW_RF_NOISE_POL       0x20
#define CAP129X_CONFIG2_DIS_MULT_T              0x40
#define CAP129X_CONFIG2_B_POL                   0x80

// =============================================================================
// FUNCTION PROTOTYPES
// =============================================================================

// Core functions
cap129x_error_t cap129x_init(cap129x_t *dev, uint8_t i2c_addr, cap129x_variant_t variant,
                             const cap129x_i2c_interface_t *i2c_if);
cap129x_error_t cap129x_configure(cap129x_t *dev, const cap129x_config_t *config);
cap129x_error_t cap129x_reset(cap129x_t *dev);
cap129x_error_t cap129x_configure_proximity(cap129x_t *dev, uint8_t active_channel, bool enable_guard);

// Channel management
cap129x_error_t cap129x_enable_channels(cap129x_t *dev, uint8_t channel_mask);
cap129x_error_t cap129x_set_thresholds(cap129x_t *dev, uint8_t channel_mask, uint8_t threshold);
cap129x_error_t cap129x_set_noise_thresholds(cap129x_t *dev, uint8_t channel_mask, uint8_t noise_threshold);

// Touch detection
uint8_t cap129x_read_touches(cap129x_t *dev);
bool cap129x_is_channel_touched(cap129x_t *dev, uint8_t channel);
cap129x_error_t cap129x_read_deltas(cap129x_t *dev, uint16_t deltas[6]);
cap129x_error_t cap129x_read_base_counts(cap129x_t *dev, uint16_t base_counts[6]);

// Calibration
cap129x_error_t cap129x_calibrate(cap129x_t *dev);
cap129x_error_t cap129x_calibrate_channels(cap129x_t *dev, uint8_t channel_mask);
cap129x_error_t cap129x_calibrate_with_sensitivity(cap129x_t *dev, uint8_t channel_mask);

// Status and power
cap129x_error_t cap129x_get_status(cap129x_t *dev, cap129x_status_t *status);
cap129x_error_t cap129x_set_power_state(cap129x_t *dev, cap129x_power_state_t state);

// Interrupts
cap129x_error_t cap129x_enable_interrupts(cap129x_t *dev, uint8_t channel_mask);
cap129x_error_t cap129x_clear_interrupt(cap129x_t *dev);
bool cap129x_is_interrupt_pending(cap129x_t *dev);

// Advanced configuration
cap129x_error_t cap129x_set_gain(cap129x_t *dev, cap129x_gain_t gain);
cap129x_error_t cap129x_set_averaging(cap129x_t *dev, cap129x_averaging_t avg,
                                      cap129x_sample_time_t sample_time, cap129x_cycle_time_t cycle_time);
cap129x_error_t cap129x_enable_signal_guard(cap129x_t *dev, bool enable);
cap129x_error_t cap129x_configure_standby(cap129x_t *dev, uint8_t standby_channels,
                                          uint8_t sensitivity, uint8_t threshold);

// Device information
cap129x_error_t cap129x_read_device_info(cap129x_t *dev, uint8_t *product_id,
                                         uint8_t *manufacturer_id, uint8_t *revision);

// Utility functions
uint8_t cap129x_get_max_channels(cap129x_variant_t variant);
bool cap129x_is_valid_channel(cap129x_variant_t variant, uint8_t channel);

#ifdef __cplusplus
}
#endif

#endif // CAP129X_H
