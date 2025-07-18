/**
 * @file proximity_sensor.h
 * @brief Simplified proximity sensor API for keyboard application
 * @author K MUMBA
 * @version 3.0
 * @date 2025
 *
 * Simplified proximity sensor for large keyboard pad detection:
 * - Single channel CS1 for proximity detection (5-10cm range)
 * - Optimized for large pad capacitance
 * - State machine for typing detection
 * - Memory efficient implementation
 */

#ifndef PROXIMITY_SENSOR_H
#define PROXIMITY_SENSOR_H

#include <stdint.h>
#include <stdbool.h>
#include "cap129x.h"

#ifdef __cplusplus
extern "C" {
#endif

// =============================================================================
// CONFIGURATION
// =============================================================================

#define PROX_I2C_ADDRESS        0x28    // CAP1293 default address
#define PROX_ACTIVE_CHANNEL     0x01    // CS1 only

// Detection levels for keyboard proximity
typedef enum {
    PROX_STATE_IDLE = 0,        // No hands detected (>10cm)
    PROX_STATE_APPROACHING,     // Hands approaching (5-10cm)
    PROX_STATE_ACTIVE,          // Hands in typing position (2-5cm)
    PROX_STATE_TYPING           // Active typing detected (<2cm)
} prox_state_t;

// Configuration for keyboard proximity
typedef struct {
    uint8_t approaching_threshold;  // 10-15 counts for 5-10cm
    uint8_t active_threshold;       // 20-30 counts for 2-5cm
    uint8_t typing_threshold;       // 50-80 counts for <2cm
    uint8_t hysteresis;            // Noise immunity (3-5 counts)
    bool signal_guard_enabled;      // Use CS2 as signal guard
} prox_keyboard_config_t;

// Sensor instance structure
typedef struct {
    cap129x_t cap_device;
    prox_state_t current_state;
    prox_state_t last_state;
    uint16_t raw_delta;
    uint8_t stability_counter;
    bool state_changed;
    bool initialized;
    bool active;
} prox_sensor_t;

// Error codes
typedef enum {
    PROX_OK = 0,
    PROX_ERROR_INIT,
    PROX_ERROR_CONFIG,
    PROX_ERROR_I2C,
    PROX_ERROR_NOT_READY
} prox_error_t;

// =============================================================================
// PUBLIC API
// =============================================================================

/**
 * @brief Initialize proximity sensor for keyboard application
 * @return PROX_OK if successful, error code otherwise
 */
prox_error_t prox_init(void);

/**
 * @brief Configure sensor for keyboard proximity detection
 * @param config Pointer to configuration (NULL for defaults)
 * @return PROX_OK if successful, error code otherwise
 */
prox_error_t prox_configure(const prox_keyboard_config_t *config);

/**
 * @brief Activate proximity detection
 * @return PROX_OK if successful, error code otherwise
 */
prox_error_t prox_activate(void);

/**
 * @brief Update proximity state machine
 * @return Current proximity state
 */
prox_state_t prox_update(void);

/**
 * @brief Get current proximity state
 * @return Current proximity state
 */
prox_state_t prox_get_state(void);

/**
 * @brief Check if state changed since last update
 * @return true if state changed, false otherwise
 */
bool prox_state_changed(void);

/**
 * @brief Get raw delta value for debugging
 * @return Raw delta count (0-255)
 */
uint16_t prox_get_raw_delta(void);

/**
 * @brief Force recalibration
 * @return PROX_OK if successful, error code otherwise
 */
prox_error_t prox_recalibrate(void);

/**
 * @brief Check if hands are detected at any distance
 * @return true if hands detected, false otherwise
 */
bool prox_hands_detected(void);

/**
 * @brief Check if in active typing zone
 * @return true if in typing position, false otherwise
 */
bool prox_typing_detected(void);



// =============================================================================
// UTILITY FUNCTIONS
// =============================================================================

/**
 * @brief Convert state to string for debugging
 * @param state Proximity state
 * @return String representation
 */
const char* prox_state_to_string(prox_state_t state);

/**
 * @brief Convert error to string for debugging
 * @param error Error code
 * @return String representation
 */
const char* prox_error_to_string(prox_error_t error);

void prox_diagnose_calibration_issues(void);
void prox_simple_test(void);

prox_error_t prox_wake_from_power_state(void);
prox_error_t prox_enter_standby_mode(void);
prox_error_t prox_enter_deep_sleep(void);


#ifdef __cplusplus
}
#endif

#endif // PROXIMITY_SENSOR_H
