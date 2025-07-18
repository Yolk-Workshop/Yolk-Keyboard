/**
 * @file touch_slider.h
 * @brief Enhanced touch slider API with integrated haptic feedback
 * @author K MUMBA
 * @version 3.0
 * @date 2025
 *
 * Features:
 * - 7-chevron capacitive touch slider using CAP129x
 * - Integrated haptic feedback system
 * - Volume control with detent feedback
 * - Advanced gesture detection (swipe, tap, hold)
 * - Memory efficient design for STM32L0
 * - Power management integration
 */

#ifndef SENSORS_HAPTIC_SYSTEM_TOUCH_SLIDER_H
#define SENSORS_HAPTIC_SYSTEM_TOUCH_SLIDER_H

#include <stdint.h>
#include <stdbool.h>
#include "cap129x.h"
#include "haptic_driver.h"
#include "stm32l0xx_hal.h"

#ifdef __cplusplus
extern "C"
{
#endif

// =============================================================================
// CONSTANTS AND DEFINITIONS
// =============================================================================

#define SLIDER_I2C_ADDR_DEFAULT 0x28

// Channel mapping for 7-chevron configuration
typedef enum
{
    SLIDER_CHANNEL_WRAP = 0,   /**< CS1: Pad 2&3 shared */
    SLIDER_CHANNEL_CENTER = 1, /**< CS2: Pad 4 */
    SLIDER_CHANNEL_SHIELD = 2, /**< CS3: Shield/guard */
    SLIDER_CHANNEL_END = 3,    /**< CS4: Pad 6 */
    SLIDER_CHANNEL_EDGES = 4,  /**< CS5: Pad 1&7 shared (wrap structure) */
    SLIDER_CHANNEL_GND = 5     /**< CS6: Grounded (not used) */
} slider_channel_t;

typedef enum {
    ENCLOSURE_PLASTIC = 0,      // Low interference - high sensitivity
    ENCLOSURE_GLASS_ACRYLIC,    // Medium interference - medium sensitivity
    ENCLOSURE_METAL,            // High interference - low sensitivity
    ENCLOSURE_CUSTOM            // User-defined settings
} enclosure_material_t;

typedef struct {
    // Software thresholds
    uint8_t touch_threshold;        // Main touch detection threshold
    uint8_t strong_signal_min;      // Strong signal minimum
    uint8_t strong_signal_max;      // Strong signal maximum
    uint8_t pattern_threshold;      // Software pattern threshold
    uint8_t interpolation_threshold; // Neighbor interpolation threshold

    // Hardware IC settings
    cap129x_gain_t ic_gain;         // Analog gain setting
    uint8_t delta_sensitivity;      // Delta sensitivity register (0x1F)
    uint8_t cs1_threshold;          // CS1 hardware threshold (0x30)
    uint8_t cs2_threshold;          // CS2 hardware threshold (0x31)
    uint8_t cs4_threshold;          // CS4 hardware threshold (0x33)
    uint8_t cs5_threshold;          // CS5 hardware threshold (0x34)
    uint8_t noise_threshold;        // Noise rejection threshold
    cap129x_averaging_t averaging;  // Sampling averaging
    cap129x_sample_time_t sample_time; // Sample time setting
    cap129x_cycle_time_t cycle_time;   // Measurement cycle time
} enclosure_sensitivity_profile_t;

// Active channels for 7-chevron (exclude shield and ground)
#define SLIDER_ACTIVE_CHANNELS 0x1B // CS1, CS2, CS4, CS5

// Touch position constants
#define SLIDER_NO_TOUCH 255     /**< No touch detected */
#define SLIDER_MAX_POSITION 127 /**< Maximum position value */
#define SLIDER_MIN_POSITION 0   /**< Minimum position value */

// Position mapping for chevron pads (0-6 representing physical pad numbers)
#define SLIDER_PAD_1_POSITION 18   // Adjusted for 8x8 layout
#define SLIDER_PAD_2_POSITION 36   // Centered positions
#define SLIDER_PAD_3_POSITION 54
#define SLIDER_PAD_4_POSITION 72
#define SLIDER_PAD_5_POSITION 90
#define SLIDER_PAD_6_POSITION 108
#define SLIDER_PAD_7_POSITION 126

#define SLIDER_VELOCITY_SAMPLES 3
#define SLIDER_MIN_HAPTIC_INTERVAL_MS 25

typedef struct {
    uint8_t pos[SLIDER_VELOCITY_SAMPLES]; uint32_t time[SLIDER_VELOCITY_SAMPLES];
    uint8_t idx, cnt, vel;
} slider_velocity_t;

// =============================================================================
// ERROR CODES
// =============================================================================

typedef enum {
    SLIDER_OK = 0,
    SLIDER_ERROR_PARAM,
    SLIDER_ERROR_I2C,
    SLIDER_ERROR_TIMEOUT,
    SLIDER_ERROR_DEVICE,
    SLIDER_ERROR_CALIBRATION,
    SLIDER_ERROR_NOT_INITIALIZED
} slider_error_t;

// =============================================================================
// TYPE DEFINITIONS
// =============================================================================

/**
 * @brief Touch slider configuration
 */
typedef struct
{
    uint8_t sensitivity;        /**< Touch sensitivity threshold */
    uint8_t noise_threshold;    /**< Noise rejection threshold */
    cap129x_gain_t gain;        /**< Analog gain setting */
    bool shield_enabled;        /**< Enable signal guard on CS3 */
    bool interpolation_enabled; /**< Enable position interpolation */
    bool wrap_detection;        /**< Enable wrap-around detection */
    uint8_t debounce_count;     /**< Number of consistent readings required */
} slider_config_t;

/**
 * @brief Touch slider state
 */
typedef struct
{
    cap129x_t cap_device;              /**< Underlying CAP129x device */
    const cap129x_i2c_interface_t *i2c_if; /**< I2C interface */
    slider_config_t config;            /**< Current configuration */
    uint8_t current_position;          /**< Current touch position */
    uint8_t last_position;             /**< Previous touch position */
    bool touch_active;                 /**< Touch currently detected */
    bool position_changed;             /**< Position changed since last read */
    uint16_t raw_deltas[6];            /**< Raw delta count values */
    uint8_t debounce_counter;          /**< Debounce counter */
    uint8_t touch_pattern;             /**< Current touch pattern */
    slider_velocity_t velocity;
	uint32_t last_haptic_time;
    bool initialized;                  /**< Initialization status */
} touch_slider_t;

/**
 * @brief Touch events
 */
typedef enum
{
    SLIDER_EVENT_NONE = 0,    /**< No event */
    SLIDER_EVENT_TOUCH_START, /**< Touch started */
    SLIDER_EVENT_TOUCH_MOVE,  /**< Touch position changed */
    SLIDER_EVENT_TOUCH_END,   /**< Touch ended */
    SLIDER_EVENT_SWIPE_LEFT,  /**< Swipe gesture left */
    SLIDER_EVENT_SWIPE_RIGHT, /**< Swipe gesture right */
    SLIDER_EVENT_TAP,         /**< Quick tap */
    SLIDER_EVENT_LONG_PRESS   /**< Long press detected */
} slider_event_t;

/**
 * @brief Gesture detection data
 */
typedef struct {
    uint8_t start_position;
    uint8_t end_position;
    uint32_t start_time;
    uint32_t duration_ms;
    bool valid;
} gesture_data_t;

/**
 * @brief Haptic feedback status
 */
typedef struct {
    bool enabled;
    bool volume_mode;
    bool hold_active;
    uint8_t last_detent;
    uint32_t hold_duration_ms;
} slider_haptic_status_t;

/**
 * @brief Slider measurement data
 */
typedef struct
{
    uint8_t position;           /**< Current position */
    uint8_t touch_pattern;      /**< Touch pattern bitmask */
    bool touch_active;          /**< Touch status */
    bool position_changed;      /**< Position changed flag */
    uint16_t raw_deltas[6];     /**< Raw delta values */
    uint8_t signal_strength;    /**< Signal strength (0-100%) */
    slider_error_t last_error;  /**< Last operation error */
} slider_measurement_t;


extern volatile bool touch_interrupt_flag;
// =============================================================================
// CORE SLIDER FUNCTIONS
// =============================================================================
uint8_t slider_position_to_hid_volume(uint8_t position);

uint8_t slider_position_to_volume_steps(uint8_t position);

uint8_t slider_get_velocity(touch_slider_t *slider);

/**
 * @brief Initialize touch slider with I2C interface
 * @param slider Pointer to slider structure
 * @param i2c_addr I2C address of CAP129x device
 * @param i2c_if Pointer to I2C interface structure
 * @return SLIDER_OK if successful, error code otherwise
 */
slider_error_t slider_init(touch_slider_t *slider, uint8_t i2c_addr,
                           const cap129x_i2c_interface_t *i2c_if);

/**
 * @brief Configure touch slider
 * @param slider Pointer to slider structure
 * @param config Pointer to configuration structure
 * @return SLIDER_OK if successful, error code otherwise
 */
slider_error_t slider_configure(touch_slider_t *slider, const slider_config_t *config);

/**
 * @brief Calibrate touch slider
 * @param slider Pointer to slider structure
 * @return SLIDER_OK if successful, error code otherwise
 */
slider_error_t slider_calibrate(touch_slider_t *slider);

/**
 * @brief Read current touch position
 * @param slider Pointer to slider structure
 * @param position Pointer to store position value
 * @return SLIDER_OK if successful, error code otherwise
 */
slider_error_t slider_read_position(touch_slider_t *slider, uint8_t *position);

/**
 * @brief Update slider with haptic feedback integration
 * @param slider Pointer to slider structure
 * @param current_time_ms Current time in milliseconds
 * @param event Pointer to store detected event
 * @return SLIDER_OK if successful, error code otherwise
 */
slider_error_t slider_update_with_haptics(touch_slider_t *slider, uint32_t current_time_ms,
                                          slider_event_t *event);

/**
 * @brief Check if slider is currently touched
 * @param slider Pointer to slider structure
 * @param is_touched Pointer to store touch status
 * @return SLIDER_OK if successful, error code otherwise
 */
slider_error_t slider_is_touched(touch_slider_t *slider, bool *is_touched);

/**
 * @brief Get raw touch pattern
 * @param slider Pointer to slider structure
 * @param pattern Pointer to store touch pattern
 * @return SLIDER_OK if successful, error code otherwise
 */
slider_error_t slider_get_touch_pattern(touch_slider_t *slider, uint8_t *pattern);

/**
 * @brief Read raw delta counts for all channels
 * @param slider Pointer to slider structure
 * @param deltas Array to store delta values (must be 6 elements)
 * @return SLIDER_OK if successful, error code otherwise
 */
slider_error_t slider_read_raw_deltas(touch_slider_t *slider, uint16_t deltas[6]);

/**
 * @brief Calculate signal strength
 * @param slider Pointer to slider structure
 * @param strength Pointer to store signal strength (0-100%)
 * @return SLIDER_OK if successful, error code otherwise
 */
slider_error_t slider_calculate_signal_strength(touch_slider_t *slider, uint8_t *strength);

// =============================================================================
// HAPTIC INTEGRATION FUNCTIONS
// =============================================================================

/**
 * @brief Initialize haptic feedback integration
 * @param haptic_driver Pointer to initialized haptic driver
 * @return SLIDER_OK if successful, error code otherwise
 */
slider_error_t slider_haptic_init(haptic_driver_t *haptic_driver);

/**
 * @brief Enable/disable haptic feedback
 * @param enable True to enable, false to disable
 */
void slider_haptic_enable(bool enable);

/**
 * @brief Configure haptic feedback patterns
 * @param touch_start Pattern for touch start
 * @param touch_end Pattern for touch end
 * @param volume_detent Pattern for volume detent hits
 * @param hold_start Pattern for hold gesture start
 */
void slider_haptic_set_patterns(haptic_pattern_t touch_start, haptic_pattern_t touch_end,
                                haptic_pattern_t volume_detent, haptic_pattern_t hold_start);

/**
 * @brief Enable/disable volume control mode with detent feedback
 * @param enable True to enable volume mode
 */
void slider_volume_mode_enable(bool enable);

/**
 * @brief Convert slider position to volume level
 * @param position Slider position (0-127)
 * @return Volume level (0-100)
 */
uint8_t slider_get_volume_level(uint8_t position);

/**
 * @brief Get nearest volume detent index
 * @param position Slider position (0-127)
 * @return Detent index (0-14) or 0xFF if no touch
 */
uint8_t slider_get_nearest_detent(uint8_t position);

/**
 * @brief Set hold detection threshold
 * @param threshold_ms Hold threshold in milliseconds
 */
void slider_set_hold_threshold(uint16_t threshold_ms);

/**
 * @brief Check if hold gesture is active
 * @return True if hold active, false otherwise
 */
bool slider_is_hold_active(void);

/**
 * @brief Simulate button press haptic feedback
 * @return SLIDER_OK if successful, error code otherwise
 */
slider_error_t slider_simulate_button_press(void);

// =============================================================================
// ADVANCED GESTURE DETECTION
// =============================================================================

/**
 * @brief Detect swipe gestures and advanced touch patterns
 * @param slider Pointer to slider structure
 * @param current_time_ms Current time in milliseconds
 * @param gesture_event Pointer to store detected gesture
 * @return SLIDER_OK if successful, error code otherwise
 */
slider_error_t slider_detect_swipe_gesture(touch_slider_t *slider, uint32_t current_time_ms,
                                          slider_event_t *gesture_event);

/**
 * @brief Get data from last detected gesture
 * @return Gesture data structure
 */
gesture_data_t slider_get_last_gesture(void);

// =============================================================================
// POWER MANAGEMENT
// =============================================================================

/**
 * @brief Enter low power standby mode
 * @param slider Pointer to slider structure
 * @return SLIDER_OK if successful, error code otherwise
 */
slider_error_t slider_enter_deepsleep(touch_slider_t *slider);

/**
 * @brief Exit low power standby mode
 * @param slider Pointer to slider structure
 * @return SLIDER_OK if successful, error code otherwise
 */
slider_error_t slider_exit_deepsleep(touch_slider_t *slider);

/**
 * @brief Enable interrupts for wake-up
 * @param slider Pointer to slider structure
 * @return SLIDER_OK if successful, error code otherwise
 */
slider_error_t slider_enable_interrupts(touch_slider_t *slider);

/**
 * @brief Clear interrupt flag
 * @param slider Pointer to slider structure
 * @return SLIDER_OK if successful, error code otherwise
 */
slider_error_t slider_clear_interrupt(touch_slider_t *slider);

// =============================================================================
// CONFIGURATION AND CALIBRATION
// =============================================================================

/**
 * @brief Set touch sensitivity
 * @param slider Pointer to slider structure
 * @param sensitivity Sensitivity value (0-255)
 * @return SLIDER_OK if successful, error code otherwise
 */
slider_error_t slider_set_sensitivity(touch_slider_t *slider, uint8_t sensitivity);

/**
 * @brief Force recalibration
 * @param slider Pointer to slider structure
 * @return SLIDER_OK if successful, error code otherwise
 */
slider_error_t slider_force_recalibration(touch_slider_t *slider);

/**
 * @brief Map touch pattern to position
 * @param pattern Touch pattern bitmask
 * @return Position value or SLIDER_NO_TOUCH
 */
uint8_t slider_map_pattern_to_position(uint8_t pattern);

// =============================================================================
// DIAGNOSTICS AND STATUS
// =============================================================================

/**
 * @brief Get haptic feedback status
 * @param status Pointer to status structure
 */
void slider_get_haptic_status(slider_haptic_status_t *status);

/**
 * @brief Print haptic diagnostics to console
 */
void slider_haptic_diagnostics(void);

/**
 * @brief Convert error code to string
 * @param error Error code
 * @return Error description string
 */
const char* slider_error_to_string(slider_error_t error);

/**
 * @brief Convert event to string
 * @param event Event code
 * @return Event description string
 */
const char* slider_event_to_string(slider_event_t event);

bool touch_haptic_system_init(void);
void touch_haptic_system_update(void);
slider_error_t slider_process_interrupt(touch_slider_t *slider);
void slider_diagnostics(void);
void slider_simple_test(void);
void haptic_test(void);
slider_error_t slider_calibrate_for_sliding(touch_slider_t *slider);

slider_error_t touch_haptic_wakeup_from_lpm(void);
slider_error_t touch_haptic_enter_lpm(void);

slider_error_t slider_check_and_recover_status(touch_slider_t *slider);
// =============================================================================
// I2C2 INTERFACE (EXTERNAL)
// =============================================================================

/**
 * @brief I2C2 interface for CAP129x communication
 */
extern const cap129x_i2c_interface_t cap129x_i2c2_interface;


#ifdef __cplusplus
}
#endif

#endif // SENSORS_HAPTIC_SYSTEM_TOUCH_SLIDER_H
