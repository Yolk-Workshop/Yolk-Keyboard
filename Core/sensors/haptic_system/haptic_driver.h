/**
 * @file haptic_driver.h
 * @brief Memory efficient haptic driver for STM32L0 with LRA motors
 * @author K MUMBA
 * @version 2.0
 * @date 2025
 *
 * Features:
 * - Optimized for resource-constrained hardware
 * - Predefined haptic patterns for common feedback
 * - Custom pattern support
 * - LRA resonant frequency optimization
 * - Power management integration
 */

#ifndef SENSORS_HAPTIC_SYSTEM_HAPTIC_DRIVER_H_
#define SENSORS_HAPTIC_SYSTEM_HAPTIC_DRIVER_H_

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

// =============================================================================
// CONSTANTS AND CONFIGURATION
// =============================================================================

#define MAX_HAPTIC_SEGMENTS     8       // Maximum segments in custom pattern
#define HAPTIC_MIN_FREQUENCY    50      // Minimum PWM frequency (Hz)
#define HAPTIC_MAX_FREQUENCY    1000    // Maximum PWM frequency (Hz)
#define HAPTIC_DEFAULT_LRA_FREQ 200     // Default LRA frequency (Hz)

// =============================================================================
// HAPTIC PATTERN DEFINITIONS
// =============================================================================

/**
 * @brief Predefined haptic feedback patterns
 * Optimized for battery life and user experience
 */
typedef enum {
	HAPTIC_NONE = 0,        // No haptic feedback
	HAPTIC_CLICK_LIGHT,     // Light resonant buzz (300ms @ 50%)
	HAPTIC_CLICK_MEDIUM,    // Medium resonant buzz (400ms @ 65%)
	HAPTIC_CLICK_STRONG,    // Strong resonant buzz (500ms @ 80%)
	HAPTIC_DETENT_CLICK,    // Volume detent feedback (150ms click + settle)
	HAPTIC_SLIDE_CONTINUOUS,// Continuous sliding feedback (800ms @ 45%)
	HAPTIC_CUSTOM           // User-defined pattern
} haptic_pattern_t;

/**
 * @brief Single haptic segment definition
 */
typedef struct {
    uint8_t intensity;          // PWM duty cycle (0-100%)
    uint16_t duration_ms;       // Duration in milliseconds
} haptic_segment_t;

/**
 * @brief Custom haptic pattern definition
 */
typedef struct {
    haptic_segment_t segments[MAX_HAPTIC_SEGMENTS];
    uint8_t segment_count;      // Number of active segments
} haptic_custom_pattern_t;

/**
 * @brief Haptic driver state structure
 */
typedef struct {
    uint8_t pwm_channel;        // PWM channel (1 or 2)
    uint16_t resonant_freq_hz;  // LRA resonant frequency
    uint16_t pwm_frequency_hz;  // Current PWM frequency
    bool active;                // Currently playing effect
    uint32_t effect_start_time; // Start time for current effect
    haptic_pattern_t current_pattern;
    uint8_t current_segment;
    haptic_custom_pattern_t custom_pattern;
} haptic_driver_t;

// =============================================================================
// CORE API FUNCTIONS
// =============================================================================

/**
 * @brief Initialize haptic driver
 * @param haptic Pointer to haptic driver structure
 * @param pwm_channel PWM channel to use (1 or 2)
 * @param lra_freq_hz LRA resonant frequency in Hz (80-300 typical)
 * @return true if successful, false otherwise
 */
bool haptic_init(haptic_driver_t *haptic, uint8_t pwm_channel, uint16_t lra_freq_hz);

/**
 * @brief Play predefined haptic pattern
 * @param haptic Pointer to haptic driver structure
 * @param pattern Pattern to play
 * @return true if successful, false otherwise
 */
bool haptic_play_pattern(haptic_driver_t *haptic, haptic_pattern_t pattern);

/**
 * @brief Play custom haptic pattern
 * @param haptic Pointer to haptic driver structure
 * @param pattern Pointer to custom pattern structure
 * @return true if successful, false otherwise
 */
bool haptic_play_custom(haptic_driver_t *haptic, const haptic_custom_pattern_t *pattern);

/**
 * @brief Stop haptic effect and disable output
 * @param haptic Pointer to haptic driver structure
 * @return true if successful, false otherwise
 */
bool haptic_stop(haptic_driver_t *haptic);

/**
 * @brief Update haptic driver (call regularly from main loop)
 * @param haptic Pointer to haptic driver structure
 * @param current_time_ms Current system time in milliseconds
 * @return true if successful, false otherwise
 */
bool haptic_update(haptic_driver_t *haptic, uint32_t current_time_ms);

/**
 * @brief Check if haptic effect is currently active
 * @param haptic Pointer to haptic driver structure
 * @return true if active, false if idle
 */
bool haptic_is_active(haptic_driver_t *haptic);

/**
 * @brief Set direct intensity (bypasses pattern system)
 * @param haptic Pointer to haptic driver structure
 * @param intensity_percent Intensity as percentage (0-100)
 * @return true if successful, false otherwise
 */
bool haptic_set_intensity(haptic_driver_t *haptic, uint8_t intensity_percent);

// =============================================================================
// HELPER FUNCTIONS
// =============================================================================

/**
 * @brief Create custom haptic pattern from arrays
 * @param pattern Pointer to pattern structure to fill
 * @param segment_count Number of segments
 * @param intensities Array of intensity values (0-100%)
 * @param durations_ms Array of duration values in milliseconds
 * @return true if successful, false otherwise
 */
bool haptic_create_custom_pattern(haptic_custom_pattern_t *pattern,
                                  uint8_t segment_count,
                                  const uint8_t intensities[],
                                  const uint16_t durations_ms[]);

/**
 * @brief Test LRA at specific frequency
 * @param haptic Pointer to haptic driver structure
 * @param test_freq_hz Frequency to test
 * @param duration_ms Test duration in milliseconds
 * @return true if test completed successfully
 */
bool haptic_test_lra_frequency(haptic_driver_t *haptic, uint16_t test_freq_hz, uint16_t duration_ms);

/**
 * @brief Get haptic driver status string
 * @param haptic Pointer to haptic driver structure
 * @param status_buffer Buffer to store status string
 * @param buffer_size Size of status buffer
 */
void haptic_get_status(haptic_driver_t *haptic, char *status_buffer, size_t buffer_size);

// =============================================================================
// PWM PLATFORM INTERFACE (INTERNAL)
// =============================================================================

/**
 * @brief Initialize PWM for haptic channel
 * @param channel PWM channel (1 or 2)
 * @param frequency_hz PWM frequency in Hz
 * @return true if successful, false otherwise
 */
bool pwm_init(uint8_t channel, uint16_t frequency_hz);

/**
 * @brief Set PWM duty cycle
 * @param channel PWM channel (1 or 2)
 * @param duty_percent Duty cycle as percentage (0-100)
 * @return true if successful, false otherwise
 */
bool pwm_set_duty_cycle(uint8_t channel, uint8_t duty_percent);

/**
 * @brief Enable PWM output
 * @param channel PWM channel (1 or 2)
 * @return true if successful, false otherwise
 */
bool pwm_enable(uint8_t channel);

/**
 * @brief Disable PWM output
 * @param channel PWM channel (1 or 2)
 * @return true if successful, false otherwise
 */
bool pwm_disable(uint8_t channel);


void haptic_test_all_patterns(haptic_driver_t *haptic);

#ifdef __cplusplus
}
#endif

#endif /* SENSORS_HAPTIC_SYSTEM_HAPTIC_DRIVER_H_ */
