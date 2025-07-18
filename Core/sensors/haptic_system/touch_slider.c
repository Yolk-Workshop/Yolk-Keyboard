/**
 * @file touch_slider.c
 * @brief Enhanced touch slider implementation with haptic feedback integration
 * @author K MUMBA
 * @version 3.0
 * @date 2025
 *
 * Features:
 * - 7-chevron capacitive touch slider
 * - Integrated haptic feedback system
 * - Volume control with detent feedback
 * - Hold detection and gestures
 * - Memory efficient design
 */

#include "touch_slider.h"
#include "haptic_driver.h"
#include <string.h>
#include "kb_driver.h"
#include "config_ui.h"

// =============================================================================
// EXTERNAL DEPENDENCIES
// =============================================================================
extern I2C_HandleTypeDef hi2c2;
extern TIM_HandleTypeDef htim2;

// =============================================================================
// CONSTANTS AND CONFIGURATION
// =============================================================================
#define CONFIG_TEST 0
#define CAP129X_I2C_TIMEOUT_MS 100



// Position calculation lookup for 7-chevron pattern
static const uint8_t chevron_position_map[32] = {
    SLIDER_NO_TOUCH,       // 0b00000 - No touch
    36,                    // 0b00001 - CS1 only (pad 2)
    72,                    // 0b00010 - CS2 only (pad 4)
    54,                    // 0b00011 - CS1+CS2 (includes IT_1 pad 3)
    SLIDER_NO_TOUCH,       // 0b00100 - CS3 (signal guard)
    36,                    // 0b00101 - CS1+CS3 (ignore guard)
    72,                    // 0b00110 - CS2+CS3 (ignore guard)
    54,                    // 0b00111 - CS1+CS2+CS3 (pad 3 region)
    108,                   // 0b01000 - CS4 only (pad 6)
    72,                    // 0b01001 - CS1+CS4 (wide span)
    90,                    // 0b01010 - CS2+CS4 (includes IT_2 pad 5)
    72,                    // 0b01011 - CS1+CS2+CS4 (center region)
    108,                   // 0b01100 - CS3+CS4 (ignore guard)
    72,                    // 0b01101 - CS1+CS3+CS4
    90,                    // 0b01110 - CS2+CS3+CS4 (pad 5 region)
    72,                    // 0b01111 - CS1+CS2+CS3+CS4 (center)
    9,                     // 0b10000 - CS5 only (differential: pad 1 or pad 7)
    18,                    // 0b10001 - CS1+CS5 (pad 1-2 region)
    45,                    // 0b10010 - CS2+CS5 (CS5 + middle)
    36,                    // 0b10011 - CS1+CS2+CS5
    9,                     // 0b10100 - CS3+CS5 (differential sensing)
    18,                    // 0b10101 - CS1+CS3+CS5
    45,                    // 0b10110 - CS2+CS3+CS5
    36,                    // 0b10111 - CS1+CS2+CS3+CS5
    118,                   // 0b11000 - CS4+CS5 (pad 6-7 region)
    63,                    // 0b11001 - CS1+CS4+CS5 (wide span)
    99,                    // 0b11010 - CS2+CS4+CS5
    72,                    // 0b11011 - CS1+CS2+CS4+CS5 (center)
    118,                   // 0b11100 - CS3+CS4+CS5
    63,                    // 0b11101 - CS1+CS3+CS4+CS5
    99,                    // 0b11110 - CS2+CS3+CS4+CS5
    72,                    // 0b11111 - All active channels
};

// Default slider configuration
static const slider_config_t default_config = {
    .sensitivity = 0x60,        // Slightly higher sensitivity for 8x8mm pads
    .noise_threshold = 0x08,    // Moderate noise rejection
    .gain = CAP129X_GAIN_1X,    // Moderate gain for 8x8 pads
    .shield_enabled = true,     // Enable signal guard
    .interpolation_enabled = true,
    .wrap_detection = false,
    .debounce_count = 2         // Light debounce
};

// Enhanced haptic session structure
static struct {
    bool haptic_session_active;
    uint32_t session_start_time;
    uint8_t last_haptic_position;
    uint32_t last_position_update;
    uint32_t last_haptic_stop_time;    // NEW: Track when last haptic stopped
    bool force_stop_pending;           // NEW: Flag for forced stop
} g_haptic_session = {false, 0, 0, 0, 0, false};

// Minimum intervals for snappy feedback
#define HAPTIC_STOP_GAP_MS      20     // Mandatory gap between haptics
#define HAPTIC_DETENT_INTERVAL  50    // Minimum between detent clicks
#define HAPTIC_MOVEMENT_INTERVAL 20   // Minimum between movement haptics
// Volume control detent positions (0-127 range)
static const uint8_t volume_detents[] = {
    0, 9, 18, 27, 36, 45, 54, 64, 73, 82, 91, 100, 109, 118, 127
};

static const enclosure_sensitivity_profile_t sensitivity_profiles[] = {
    // ENCLOSURE_PLASTIC - High sensitivity for low interference
    {
        .touch_threshold = 25,
        .strong_signal_min = 40,
        .strong_signal_max = 45,
        .pattern_threshold = 35,
        .interpolation_threshold = 30,

        .ic_gain = CAP129X_GAIN_2X,             // Medium gain
        .delta_sensitivity = 0x2F,              // 32x sensitivity (default)
        .cs1_threshold = 30,
        .cs2_threshold = 30,
        .cs4_threshold = 30,
        .cs5_threshold = 20,
        .noise_threshold = 0x08,
        .averaging = CAP129X_AVG_4_SAMPLES,
        .sample_time = CAP129X_SAMPLE_640US,
        .cycle_time = CAP129X_CYCLE_35MS
    },

    // ENCLOSURE_GLASS_ACRYLIC - Medium sensitivity for medium interference
    {
        .touch_threshold = 35,
        .strong_signal_min = 50,
        .strong_signal_max = 55,
        .pattern_threshold = 45,
        .interpolation_threshold = 40,

        .ic_gain = CAP129X_GAIN_1X,             // Lower gain
        .delta_sensitivity = 0x4F,              // 16x sensitivity
        .cs1_threshold = 40,
        .cs2_threshold = 40,
        .cs4_threshold = 40,
        .cs5_threshold = 25,
        .noise_threshold = 0x10,
        .averaging = CAP129X_AVG_2_SAMPLES,
        .sample_time = CAP129X_SAMPLE_320US,
        .cycle_time = CAP129X_CYCLE_70MS
    },

    // ENCLOSURE_METAL - Low sensitivity for high interference
    {
        .touch_threshold = 45,
        .strong_signal_min = 60,
        .strong_signal_max = 70,
        .pattern_threshold = 55,
        .interpolation_threshold = 50,

        .ic_gain = CAP129X_GAIN_1X,             // Lowest gain
        .delta_sensitivity = 0x7F,              // 1x sensitivity (least sensitive)
        .cs1_threshold = 60,
        .cs2_threshold = 60,
        .cs4_threshold = 60,
        .cs5_threshold = 40,
        .noise_threshold = 0x18,
        .averaging = CAP129X_AVG_1_SAMPLE,
        .sample_time = CAP129X_SAMPLE_320US,
        .cycle_time = CAP129X_CYCLE_140MS
    }
};

// Global current profile
static enclosure_material_t g_current_enclosure = ENCLOSURE_PLASTIC;
static enclosure_sensitivity_profile_t g_current_profile;

#define VOLUME_DETENT_COUNT (sizeof(volume_detents) / sizeof(volume_detents[0]))
#define VOLUME_DETENT_TOLERANCE 6

volatile bool touch_interrupt_flag = false;
extern volatile bool slider_volume_pending;
// =============================================================================
// HAPTIC FEEDBACK INTEGRATION
// =============================================================================

/**
 * @brief Haptic feedback configuration for touch slider
 */
typedef struct {
    bool enabled;                       // Enable haptic feedback
    haptic_driver_t *haptic_driver;     // Pointer to haptic driver

    // Feedback patterns
    haptic_pattern_t touch_start;       // Touch begins
    haptic_pattern_t touch_end;         // Touch ends
    haptic_pattern_t volume_detent;     // Volume detent hit
    haptic_pattern_t hold_start;        // Hold gesture starts
    haptic_pattern_t swipe;             // Swipe gesture
    haptic_pattern_t button_press;      // Button press simulation

    // Timing control
    uint32_t last_feedback_time;        // Last haptic feedback time
    uint16_t min_feedback_interval_ms;  // Minimum time between feedback
    uint16_t detent_cooldown_ms;        // Cooldown for volume detents

    // Volume control
    bool volume_mode;                   // Volume control mode active
    uint8_t last_detent_index;          // Last volume detent hit
    uint32_t last_detent_time;          // Time of last detent feedback

    // Hold detection
    uint32_t hold_start_time;           // Hold gesture start time
    uint16_t hold_threshold_ms;         // Hold detection threshold
    bool hold_active;                   // Hold gesture active

} slider_haptic_t;

// Global haptic integration state
static slider_haptic_t g_haptic_config = {
    .enabled = false,
    .haptic_driver = NULL,
    .touch_start = HAPTIC_CLICK_LIGHT,
    .touch_end = HAPTIC_NONE,
    .volume_detent = HAPTIC_CLICK_MEDIUM,
    .hold_start = HAPTIC_CLICK_STRONG,
    .swipe = HAPTIC_SLIDE_CONTINUOUS,
    .button_press = HAPTIC_CLICK_STRONG,
    .min_feedback_interval_ms = 50,
    .detent_cooldown_ms = 100,
    .volume_mode = false,
    .hold_threshold_ms = 500,
    .hold_active = false
};

// Global instances for integrated system
static haptic_driver_t g_integrated_haptic;
static touch_slider_t g_integrated_slider;
static bool g_integration_system_ready = false;

// =============================================================================
// I2C2 INTERFACE IMPLEMENTATION
// =============================================================================

extern I2C_HandleTypeDef hi2c2;

static cap129x_error_t cap129x_i2c2_write(uint8_t addr, uint8_t *data, uint16_t len)
{
    HAL_StatusTypeDef status = HAL_I2C_Master_Transmit(&hi2c2, addr << 1, data, len, CAP129X_I2C_TIMEOUT_MS);
    return (status == HAL_OK) ? CAP129X_OK : CAP129X_ERROR_I2C;
}

static cap129x_error_t cap129x_i2c2_read(uint8_t addr, uint8_t *data, uint16_t len)
{
    HAL_StatusTypeDef status = HAL_I2C_Master_Receive(&hi2c2, addr << 1, data, len, CAP129X_I2C_TIMEOUT_MS);
    return (status == HAL_OK) ? CAP129X_OK : CAP129X_ERROR_I2C;
}

static cap129x_error_t cap129x_i2c2_write_read(uint8_t addr, const uint8_t* tx_data, uint16_t tx_len,
                                               uint8_t* rx_data, uint16_t rx_len)
{
    HAL_StatusTypeDef status = HAL_I2C_Master_Transmit(&hi2c2, addr << 1, (uint8_t*)tx_data, tx_len, CAP129X_I2C_TIMEOUT_MS);
    if (status != HAL_OK) return CAP129X_ERROR_I2C;

    status = HAL_I2C_Master_Receive(&hi2c2, addr << 1, rx_data, rx_len, CAP129X_I2C_TIMEOUT_MS);
    return (status == HAL_OK) ? CAP129X_OK : CAP129X_ERROR_I2C;
}

static cap129x_error_t cap129x_i2c2_write_reg_byte(uint8_t addr, uint8_t reg, uint8_t value)
{
    HAL_StatusTypeDef status = HAL_I2C_Mem_Write(&hi2c2, addr << 1, reg, I2C_MEMADD_SIZE_8BIT, &value, 1, CAP129X_I2C_TIMEOUT_MS);
    return (status == HAL_OK) ? CAP129X_OK : CAP129X_ERROR_I2C;
}

static cap129x_error_t cap129x_i2c2_read_reg_byte(uint8_t addr, uint8_t reg, uint8_t* value)
{
    if (!value) return CAP129X_ERROR_PARAM;
    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(&hi2c2, addr << 1, reg, I2C_MEMADD_SIZE_8BIT, value, 1, CAP129X_I2C_TIMEOUT_MS);
    return (status == HAL_OK) ? CAP129X_OK : CAP129X_ERROR_I2C;
}

static void cap129x_i2c2_clear_irq(void *i2c_instance) {
    (void)i2c_instance;  // Unused parameter
}

const cap129x_i2c_interface_t cap129x_i2c2_interface = {
    .write = cap129x_i2c2_write,
    .read = cap129x_i2c2_read,
    .write_read = cap129x_i2c2_write_read,
    .write_reg_byte = cap129x_i2c2_write_reg_byte,
    .read_reg_byte = cap129x_i2c2_read_reg_byte,
    .clear_i2c_irq = cap129x_i2c2_clear_irq,
    .delay_ms = HAL_Delay
};

// =============================================================================
// PRIVATE HELPER FUNCTIONS
// =============================================================================
#if CONFIG_TEST

// Configuration test structure
typedef struct {
    uint8_t gain;           // 0=1X, 1=2X, 2=4X, 3=8X
    uint8_t sensitivity;    // Delta sensitivity (0x1F register bits 6:4)
    uint8_t sample_time;    // Sample time setting
    uint8_t averaging;      // Averaging setting
    uint8_t threshold;      // Touch threshold
    uint8_t cal_sensitivity; // Calibration sensitivity per channel
} cap1296_test_config_t;

static const cap1296_test_config_t test_configs[] = {
    // PCB-specific configs for long traces and parasitic capacitance
    {0, 2, 3, 3, 80, 0},  // 1X gain, med sensitive, longest sample, heavy avg, high threshold, 1X cal
    {0, 1, 3, 3, 70, 0},  // 1X gain, high sensitive, longest sample, heavy avg
    {1, 2, 3, 3, 90, 0},  // 2X gain, med sensitive, longest sample, heavy avg
    {0, 0, 3, 3, 60, 0},  // 1X gain, most sensitive, longest sample, heavy avg
    {1, 1, 3, 2, 100, 0}, // 2X gain, high sensitive, longest sample, med avg

    // Fallback configs with even more conservative settings
    {0, 3, 3, 3, 120, 0}, // 1X gain, least sensitive, longest sample, heavy avg
    {1, 3, 3, 3, 110, 0}, // 2X gain, least sensitive, longest sample, heavy avg
    {0, 2, 2, 3, 90, 0},  // 1X gain, med sensitive, long sample, heavy avg
    {1, 2, 2, 2, 100, 0}, // 2X gain, med sensitive, long sample, med avg
    {0, 1, 2, 2, 80, 0},  // 1X gain, high sensitive, long sample, med avg
};

#define NUM_TEST_CONFIGS (sizeof(test_configs) / sizeof(test_configs[0]))

static slider_error_t slider_apply_recommended_config(touch_slider_t *slider);
static slider_error_t slider_find_optimal_config(touch_slider_t *slider);

#endif

static slider_error_t configure_cap1296_calibration_interrupts(touch_slider_t *slider);

static slider_error_t cap129x_error_to_slider_error(cap129x_error_t cap_error)
{
    switch (cap_error) {
        case CAP129X_OK: return SLIDER_OK;
        case CAP129X_ERROR_PARAM: return SLIDER_ERROR_PARAM;
        case CAP129X_ERROR_I2C: return SLIDER_ERROR_I2C;
        case CAP129X_ERROR_TIMEOUT: return SLIDER_ERROR_TIMEOUT;
        case CAP129X_ERROR_DEVICE: return SLIDER_ERROR_DEVICE;
        case CAP129X_ERROR_CALIBRATION: return SLIDER_ERROR_CALIBRATION;
        default: return SLIDER_ERROR_DEVICE;
    }
}


static void haptic_force_stop_with_gap(uint32_t current_time) {
    if (haptic_is_active(g_haptic_config.haptic_driver)) {
        haptic_stop(g_haptic_config.haptic_driver);
        g_haptic_session.last_haptic_stop_time = current_time;
        g_haptic_session.force_stop_pending = true;
    }
}

static bool haptic_can_start(uint32_t current_time) {
    // Enforce mandatory gap after stop
    if (g_haptic_session.force_stop_pending) {
        if ((current_time - g_haptic_session.last_haptic_stop_time) >= HAPTIC_STOP_GAP_MS) {
            g_haptic_session.force_stop_pending = false;
            return true;
        }
        return false;
    }
    return !haptic_is_active(g_haptic_config.haptic_driver);
}


static slider_error_t configure_touch_interrupts(touch_slider_t *slider) {
    cap129x_error_t err;

    // 1. Set interrupt polarity to active-low
    uint8_t config2;
    err = cap129x_i2c2_read_reg_byte(slider->cap_device.i2c_addr, 0x44, &config2);
    if (err == CAP129X_OK) {
        config2 |= 0x01;  // Set ALERT_POL bit for active-low
        err = cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x44, config2);
        if (err != CAP129X_OK) {
            LOG_ERROR("Failed to set interrupt polarity");
            return cap129x_error_to_slider_error(err);
        }
    }

    // 2. Enable interrupts for specific channels
    err = cap129x_enable_interrupts(&slider->cap_device, SLIDER_ACTIVE_CHANNELS);
    if (err != CAP129X_OK) {
        LOG_ERROR("Failed to enable channel interrupts");
        return cap129x_error_to_slider_error(err);
    }

    // 3. Configure interrupt register for touch and release
    err = cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x44, 0x3F);
    if (err != CAP129X_OK) {
        LOG_ERROR("Failed to configure interrupt register");
        return cap129x_error_to_slider_error(err);
    }

    // 4. Disable repeat rate
    err = cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x28, 0x00);
    if (err != CAP129X_OK) {
        LOG_ERROR("Failed to disable repeat rate");
        return cap129x_error_to_slider_error(err);
    }

    // 5. Clear any pending interrupts
    uint8_t int_status;
    err = cap129x_i2c2_read_reg_byte(slider->cap_device.i2c_addr, 0x03, &int_status);
    if (err == CAP129X_OK && int_status != 0) {
        LOG_INFO("Clearing pending interrupts: 0x%02X", int_status);
        err = cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x03, int_status);
    }

    // 6. Enable NVIC interrupt
    NVIC_EnableIRQ(EXTI0_1_IRQn);
    NVIC_SetPriority(EXTI0_1_IRQn, 2);  // Medium priority

    return SLIDER_OK;
}

static void apply_default_config(touch_slider_t *slider)
{
    slider->config = default_config;
    slider->current_position = SLIDER_NO_TOUCH;
    slider->last_position = SLIDER_NO_TOUCH;
    slider->touch_active = false;
    slider->position_changed = false;
    slider->debounce_counter = 0;
    slider->touch_pattern = 0;

    for (uint8_t i = 0; i < 6; i++) {
        slider->raw_deltas[i] = 0;
    }
}

static cap129x_error_t configure_cap_device(touch_slider_t *slider)
{
    cap129x_config_t cap_config = {
        .sensitivity = slider->config.sensitivity,
        .noise_threshold = slider->config.noise_threshold,
        .gain = slider->config.gain,
        .averaging = CAP129X_AVG_8_SAMPLES,     // Increased averaging for stability
        .sample_time = CAP129X_SAMPLE_1280US,   // Longer sample time
        .cycle_time = CAP129X_CYCLE_35MS,
        .signal_guard_enabled = slider->config.shield_enabled,
        .digital_noise_filter = true,
        .analog_noise_filter = true,
        .multiple_touch_blocking = false,       // Allow more sensitive detection
        .rf_noise_filter = true
    };

    cap129x_error_t err = cap129x_configure(&slider->cap_device, &cap_config);

	//First calibrate CS1, CS2, CS4 WITHOUT CS5
	LOG_INFO("Calibrating CS1, CS2, CS4 first...");
	err = cap129x_enable_channels(&slider->cap_device, 0x0B);  // Only CS1, CS2, CS4

	// Calibrate the working channels
	err = cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x26, 0x0B);  // Calibrate CS1,CS2,CS4
	HAL_Delay(50);

	// Wait for calibration to complete
	uint8_t cal_status;
	for (uint8_t i = 0; i < 10; i++) {
		err = cap129x_i2c2_read_reg_byte(slider->cap_device.i2c_addr, 0x26, &cal_status);
		if (err == CAP129X_OK && (cal_status & 0x0B) == 0) break;
		HAL_Delay(20);
	}

	// Now enable CS5 WITHOUT calibrating it
	LOG_INFO("Enabling CS5 without calibration...");
	err = cap129x_enable_channels(&slider->cap_device, SLIDER_ACTIVE_CHANNELS);  // Add CS5 back

	// Manually set CS5 calibration value to a working value
	// Write a middle-range calibration value directly to CS5
	err = cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0xB5, 0x80);  // CS5 cal high = 128

	// Set CS5 LSB bits in calibration LSB register 2 (0xBA)
	uint8_t cal_lsb2;
	err = cap129x_i2c2_read_reg_byte(slider->cap_device.i2c_addr, 0xBA, &cal_lsb2);
	if (err == CAP129X_OK) {
		cal_lsb2 = (cal_lsb2 & 0xFC) | 0x02;  // Set CS5 LSB to 10b (mid-range)
		cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0xBA, cal_lsb2);
	}

    // Your deltas are 30-50, so threshold of 15 was too high
    err = cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x30, 30);  // CS1 threshold (was 15)
    err |= cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x31, 30); // CS2 threshold
    err |= cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x33, 30); // CS4 threshold
    err |= cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x34, 20);  // CS5 threshold (very low for differential)

    // Set very low noise thresholds
	err = cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x38, 0x10);
	err |= cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x39, 0x10);
	err |= cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x3B, 0x10);
	err |= cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x3C, 0x10); // CS5 noise

	uint8_t cal_sensitivity_reg2;
	err = cap129x_i2c2_read_reg_byte(slider->cap_device.i2c_addr, 0x81, &cal_sensitivity_reg2);
	if (err == CAP129X_OK) {
		cal_sensitivity_reg2 = (cal_sensitivity_reg2 & 0xFC) | 0x03;  // Set CS5 to 4X calibration gain (10b)
		cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x81, cal_sensitivity_reg2);
		LOG_INFO("Set CS5 calibration sensitivity to 4X (maximum) for differential sensing");
	}

	// Force calibrate working channels first (CS1, CS2, CS4)
	LOG_INFO("Calibrating standard channels...");
	err = cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x26, 0x0B);  // CS1+CS2+CS4
	HAL_Delay(10);

	// Try to calibrate CS5 with maximum sensitivity
	LOG_INFO("Attempting CS5 calibration with maximum sensitivity...");
	err = cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x26, 0x10);  // CS5 only
	HAL_Delay(10);  // Extended time for differential calibration

	// Check if CS5 calibrated successfully
	err = cap129x_i2c2_read_reg_byte(slider->cap_device.i2c_addr, 0x26, &cal_status);
	if (err == CAP129X_OK && (cal_status & 0x10)) {
		LOG_WARNING("CS5 calibration still failed - using manual setup");

		// Manually set CS5 calibration to working value
		cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0xB5, 0x80);  // CS5 cal high

		// Set CS5 LSB in calibration register 0xBA
		uint8_t cal_lsb2 = 0x02;  // Mid-range LSB for CS5
		cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0xBA, cal_lsb2);

		// Clear calibration failure flag
		cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x26, 0x00);

		LOG_INFO("CS5 manual calibration applied");
	} else {
		LOG_INFO("CS5 calibration successful with maximum sensitivity!");
	}

    // Configure interrupts
    if (configure_touch_interrupts(slider) != SLIDER_OK) return CAP129X_ERROR_PARAM;

    if (configure_cap1296_calibration_interrupts(slider) != SLIDER_OK) return CAP129X_ERROR_PARAM;
    // Verify base counts
    uint16_t base_counts[6];
    err = cap129x_read_base_counts(&slider->cap_device, base_counts);
    if (err == CAP129X_OK) {
        LOG_INFO("Base Counts after Calibration:");
        LOG_INFO("  CS1: %d", base_counts[0]);
        HAL_Delay(5);
        LOG_INFO("  CS2: %d", base_counts[1]);
        HAL_Delay(5);
        LOG_INFO("  CS4: %d", base_counts[3]);
        HAL_Delay(5);
        LOG_INFO("  CS5: %d", base_counts[4]);
        HAL_Delay(5);
    }

    return SLIDER_OK;
}

static slider_error_t update_raw_deltas(touch_slider_t *slider)
{
    cap129x_error_t err = cap129x_read_deltas(&slider->cap_device, slider->raw_deltas);
    return cap129x_error_to_slider_error(err);
}

// =============================================================================
// HAPTIC FEEDBACK FUNCTIONS
// =============================================================================

static void trigger_haptic_feedback(haptic_pattern_t pattern, uint32_t current_time)
{
    if (!g_haptic_config.enabled || !g_haptic_config.haptic_driver) {
        return;
    }

    // Force stop current haptic for snappy transitions
    if (haptic_is_active(g_haptic_config.haptic_driver)) {
        haptic_stop(g_haptic_config.haptic_driver);
        g_haptic_session.last_haptic_stop_time = current_time;
        g_haptic_session.force_stop_pending = true;
    }

    // Check if we can start new haptic (respects stop gap)
    if (!haptic_can_start(current_time)) {
        return;
    }

    // Check minimum interval between feedback (increased for snappiness)
    if ((current_time - g_haptic_config.last_feedback_time) < g_haptic_config.min_feedback_interval_ms) {
        return;
    }

    haptic_play_pattern(g_haptic_config.haptic_driver, pattern);
    g_haptic_config.last_feedback_time = current_time;
}

// =============================================================================
// PRIVATE HELPER FUNCTIONS
// =============================================================================

static void update_velocity(touch_slider_t *slider, uint8_t pos, uint32_t time) {
    slider_velocity_t *v = &slider->velocity;
    v->pos[v->idx] = pos; v->time[v->idx] = time;
    v->idx = (v->idx + 1) % SLIDER_VELOCITY_SAMPLES;
    if (v->cnt < SLIDER_VELOCITY_SAMPLES) v->cnt++;

    if (v->cnt >= 2) {
        uint8_t latest = (v->idx + SLIDER_VELOCITY_SAMPLES - 1) % SLIDER_VELOCITY_SAMPLES;
        uint8_t prev = (latest + SLIDER_VELOCITY_SAMPLES - 1) % SLIDER_VELOCITY_SAMPLES;
        uint32_t dt = v->time[latest] - v->time[prev];
        if (dt > 0) {
            uint8_t dp = (v->pos[latest] > v->pos[prev]) ?
                        (v->pos[latest] - v->pos[prev]) : (v->pos[prev] - v->pos[latest]);
            v->vel = (dp * 100) / (dt + 1);
            if (v->vel > 100) v->vel = 100;
        }
    }
}

static slider_error_t slider_smart_calibration_for_pcb(touch_slider_t *slider);

// =============================================================================
// PUBLIC API IMPLEMENTATION
// =============================================================================
bool touch_haptic_system_init(void)
{
    LOG_INFO("Initializing touch haptic system for 8x8mm chevron pads...");

    // Initialize haptic driver
    if (!haptic_init(&g_integrated_haptic, 1, 200)) {
        LOG_ERROR("Failed to initialize haptic driver");
        return false;
    }
    LOG_INFO("✓ Haptic driver initialized");

    // Test haptic
    haptic_play_pattern(&g_integrated_haptic, HAPTIC_CLICK_MEDIUM);

    // Initialize touch slider
    slider_error_t err = slider_init(&g_integrated_slider, SLIDER_I2C_ADDR_DEFAULT,
                                    &cap129x_i2c2_interface);
    if (err != SLIDER_OK) {
        LOG_ERROR("Failed to initialize touch slider: %s", slider_error_to_string(err));
        return false;
    }

    // Apply smart calibration approach for your PCB layout
    err = slider_smart_calibration_for_pcb(&g_integrated_slider);
    if (err != SLIDER_OK) {
        LOG_WARNING("Smart calibration had issues, but continuing...");
    }

    // Initialize haptic integration
    slider_haptic_init(&g_integrated_haptic);
    slider_haptic_set_patterns(HAPTIC_CLICK_LIGHT, HAPTIC_NONE,
                              HAPTIC_CLICK_MEDIUM, HAPTIC_CLICK_STRONG);
    slider_volume_mode_enable(true);
    slider_set_hold_threshold(800);
    slider_haptic_enable(true);

    g_integration_system_ready = true;
    LOG_INFO("Touch haptic system ready for chevron pads!");

    // Confirmation buzz
    HAL_Delay(50);
    haptic_play_pattern(&g_integrated_haptic, HAPTIC_CLICK_STRONG);

    return true;
}

// Convert slider position (1-127) to HID volume (0-100)
uint8_t slider_position_to_hid_volume(uint8_t position) {
    if (position == SLIDER_NO_TOUCH) {
        return 0xFF; // Invalid/no change
    }

    // Map position 1-127 to volume 0-100
    return ((position - 1) * 100) / 126;
}

// Convert to Windows volume steps (0-50 for finer control)
uint8_t slider_position_to_volume_steps(uint8_t position) {
    if (position == SLIDER_NO_TOUCH) {
        return 0xFF;
    }

    // Map to 50 volume steps for smoother control
    return ((position - 1) * 50) / 126;
}


slider_error_t slider_init(touch_slider_t *slider, uint8_t i2c_addr, const cap129x_i2c_interface_t *i2c_if)
{
    if (!slider || !i2c_if) {
        return SLIDER_ERROR_PARAM;
    }

    memset(slider, 0, sizeof(touch_slider_t));
    slider->i2c_if = i2c_if;

    cap129x_error_t err = cap129x_init(&slider->cap_device, i2c_addr, CAP129X_VARIANT_CAP1296, i2c_if);
    if (err != CAP129X_OK) {
        return cap129x_error_to_slider_error(err);
    }

    apply_default_config(slider);
    slider_error_t slider_err = configure_cap_device(slider);
    if (slider_err != SLIDER_OK) {
        return slider_err;
    }

    slider->initialized = true;
    return SLIDER_OK;
}

slider_error_t slider_configure(touch_slider_t *slider, const slider_config_t *config)
{
    if (!slider || !slider->initialized) {
        return SLIDER_ERROR_NOT_INITIALIZED;
    }

    if (config != NULL) {
        slider->config = *config;
    }

    return configure_cap_device(slider);
}

slider_error_t slider_calibrate(touch_slider_t *slider)
{
    if (!slider || !slider->initialized) {
        return SLIDER_ERROR_NOT_INITIALIZED;
    }

    cap129x_error_t err = cap129x_calibrate_with_sensitivity(&slider->cap_device, SLIDER_ACTIVE_CHANNELS);
    return cap129x_error_to_slider_error(err);
}

slider_error_t slider_read_position(touch_slider_t *slider, uint8_t *position) {
    if (!slider || !slider->initialized || !position) {
        return SLIDER_ERROR_PARAM;
    }

    // Read raw deltas directly
    slider_error_t err = update_raw_deltas(slider);
    if (err != SLIDER_OK) {
        *position = slider->current_position;
        return err;
    }

    // VALIDATE DELTA RANGE (1-127) - Filter out saturated/invalid values
    uint16_t cs1 = (slider->raw_deltas[0] >= 1 && slider->raw_deltas[0] <= 127) ? slider->raw_deltas[0] : 0;
    uint16_t cs2 = (slider->raw_deltas[1] >= 1 && slider->raw_deltas[1] <= 127) ? slider->raw_deltas[1] : 0;
    uint16_t cs4 = (slider->raw_deltas[3] >= 1 && slider->raw_deltas[3] <= 127) ? slider->raw_deltas[3] : 0;
    uint16_t cs5 = (slider->raw_deltas[4] >= 1 && slider->raw_deltas[4] <= 127) ? slider->raw_deltas[4] : 0;
    if (cs5 > 127) {  // Filter garbage values
        cs5 = 0;  // Treat as no signal
    }
    // Set software pattern for logging (but don't use for position calc)
    uint8_t software_pattern = 0;
    if (cs1 > 40) software_pattern |= 0x01;
    if (cs2 > 40) software_pattern |= 0x02;
    if (cs4 > 40) software_pattern |= 0x08;
    if (cs5 > 40) software_pattern |= 0x10;
    slider->touch_pattern = software_pattern;

    // Check if any significant VALID touch exists
    if (cs1 < 35 && cs2 < 35 && cs4 < 35 && cs5 < 35) {
        slider->touch_active = false;
        slider->current_position = SLIDER_NO_TOUCH;
        slider->position_changed = (slider->last_position != SLIDER_NO_TOUCH);
        slider->last_position = SLIDER_NO_TOUCH;
        slider->debounce_counter = 0;
        *position = SLIDER_NO_TOUCH;
        return SLIDER_OK;
    }

    uint8_t calculated_position = SLIDER_NO_TOUCH;

    // POSITION CALCULATION USING ONLY VALID DELTAS (1-127 range)
    if (cs5 > 60 && (cs1 > 50 && cs4 > 50)) {
        cs5 = 0; // Ignore CS5 when both ends are active - likely noise
    }

    // Case 1: Strong CS5 (differential pads 1 or 7)
    if (cs5 > 60) {
        if (cs1 > 50) {
            // CS5 + CS1 = pad 1 (position 127)
            calculated_position = 127;
        } else if (cs4 > 50) {
            // CS5 + CS4 = pad 7 (position 1)
            calculated_position = 1;
        } else if (cs2 > 50) {
            // CS5 + CS2 = interpolate between center and edges
            if (cs1 > cs4) {
                calculated_position = 100;  // Closer to pad 1
            } else {
                calculated_position = 28;   // Closer to pad 7
            }
        } else {
            // CS5 alone - use other channel bias
            if (cs1 > cs4) {
                calculated_position = 110;  // Lean toward pad 1
            } else {
                calculated_position = 18;   // Lean toward pad 7
            }
        }
    }
    // Case 2: Strong CS1 (pad 2)
    else if (cs1 > 50) {
        calculated_position = 100;  // Base position for pad 2

        // Interpolate based on neighbors
        if (cs2 > 45) {
            // Move toward pad 4 (CS2)
            calculated_position -= (cs2 * 20) / cs1;
        }
        if (cs5 > 45) {
            // Move toward pad 1 (CS5)
            calculated_position += (cs5 * 20) / cs1;
        }
    }
    // Case 3: Strong CS2 (pad 4)
    else if (cs2 > 50) {
        calculated_position = 64;   // Base position for pad 4

        // Interpolate based on neighbors
        if (cs1 > 45) {
            // Move toward pad 2 (CS1)
            calculated_position += (cs1 * 25) / cs2;
        }
        if (cs4 > 45) {
            // Move toward pad 6 (CS4)
            calculated_position -= (cs4 * 25) / cs2;
        }
    }
    // Case 4: Strong CS4 (pad 6)
    else if (cs4 > 50) {
        calculated_position = 28;   // Base position for pad 6

        // Interpolate based on neighbors
        if (cs2 > 45) {
            // Move toward pad 4 (CS2)
            calculated_position += (cs2 * 25) / cs4;
        }
        if (cs5 > 45) {
            // Move toward pad 7 (CS5)
            calculated_position -= (cs5 * 20) / cs4;
        }
    }
    // Case 5: Multiple moderate VALID signals - find centroid
    else {
        uint32_t weighted_sum = 0;
        uint32_t total_weight = 0;

        if (cs1 > 45) {
            weighted_sum += cs1 * 100;  // Pad 2
            total_weight += cs1;
        }
        if (cs2 > 45) {
            weighted_sum += cs2 * 64;   // Pad 4
            total_weight += cs2;
        }
        if (cs4 > 45) {
            weighted_sum += cs4 * 28;   // Pad 6
            total_weight += cs4;
        }
        if (cs5 > 45) {
            // CS5 contributes to both ends - use average
            weighted_sum += cs5 * 64;   // Average of pad 1 (127) and 7 (1)
            total_weight += cs5;
        }

        if (total_weight > 0) {
            calculated_position = weighted_sum / total_weight;
        }
    }

    // Clamp to valid range (1-127)
    if (calculated_position > 127) calculated_position = 127;
    if (calculated_position < 1 && calculated_position != SLIDER_NO_TOUCH) calculated_position = 1;

    static uint8_t position_history[3] = {0};
    static uint8_t history_index = 0;

    if (calculated_position != SLIDER_NO_TOUCH) {
        // Store in circular buffer
        position_history[history_index] = calculated_position;
        history_index = (history_index + 1) % 3;

        // Use median filter to smooth position
        uint8_t sorted[3] = {position_history[0], position_history[1], position_history[2]};
        // Simple bubble sort
        for (int i = 0; i < 2; i++) {
            for (int j = 0; j < 2-i; j++) {
                if (sorted[j] > sorted[j+1]) {
                    uint8_t temp = sorted[j];
                    sorted[j] = sorted[j+1];
                    sorted[j+1] = temp;
                }
            }
        }
        calculated_position = sorted[1];  // Use median value
    }

    // Simple debounce
    static uint8_t last_stable_position = 0xFF;

	if (calculated_position == slider->current_position) {
	  slider->debounce_counter++;
	} else {
	  // Check for large jumps that might need more debouncing
	  uint8_t position_jump = (last_stable_position != 0xFF) ?
		  abs(calculated_position - last_stable_position) : 0;

	  slider->debounce_counter = (position_jump > 40) ? 0 : 1;  // Reset more for big jumps
	}

    if (slider->debounce_counter >= 1) {
        slider->position_changed = (slider->current_position != calculated_position);
        slider->last_position = slider->current_position;
        slider->current_position = calculated_position;
        slider->touch_active = true;
        update_velocity(slider, calculated_position, HAL_GetTick());
    }

    *position = slider->current_position;
    return SLIDER_OK;
}


void touch_haptic_system_update(void) {
    if (!g_integration_system_ready) return;

    if(config_ui_is_active())return;

    uint32_t current_time = HAL_GetTick();
    static uint32_t last_poll_time = 0;

    // Always update haptic driver for pattern playback
    haptic_update(&g_integrated_haptic, current_time);

    // POLLING-BASED: Check touch every 20ms (50Hz)
    if (current_time - last_poll_time >= 20) {
        last_poll_time = current_time;

        // Process position and haptic feedback continuously
        slider_event_t event;
        slider_update_with_haptics(&g_integrated_slider, current_time, &event);
    }

    // Still handle interrupts for immediate response (optional fast path)
    if (touch_interrupt_flag) {
        slider_clear_interrupt(&g_integrated_slider);
        touch_interrupt_flag = false;

        // Immediate processing on interrupt (don't wait for next poll)
        slider_event_t event;
        slider_update_with_haptics(&g_integrated_slider, current_time, &event);
    }
}


slider_error_t slider_update_with_haptics(touch_slider_t *slider, uint32_t current_time_ms, slider_event_t *event) {
	if (!slider || !slider->initialized || !event) {
		return SLIDER_ERROR_PARAM;
	}

	uint8_t position;
	slider_error_t err = slider_read_position(slider, &position);
	if (err != SLIDER_OK) {
		*event = SLIDER_EVENT_NONE;
		return err;
	}

	static uint8_t last_volume_detent = 0xFF;
	static uint32_t last_volume_send_time = 0;

	// EARLY EXIT: No touch protection
	if (position == SLIDER_NO_TOUCH) {
		if (slider->last_position != SLIDER_NO_TOUCH) {
			*event = SLIDER_EVENT_TOUCH_END;
			g_haptic_session.haptic_session_active = false;

			// Clear any pending volume
			if (slider_volume_pending) {
				clear_hid_volume_code();
				reportArbiter();
			}

			haptic_force_stop_with_gap(current_time_ms);
			if (haptic_can_start(current_time_ms)) {
				haptic_play_pattern(g_haptic_config.haptic_driver, HAPTIC_CLICK_STRONG);
			}
		} else {
			*event = SLIDER_EVENT_NONE;
		}
		return SLIDER_OK;
	}

	//LOG_DEBUG("Position: %d", position);
	bool was_touched = (slider->last_position != SLIDER_NO_TOUCH);
	bool is_touched = (position != SLIDER_NO_TOUCH);

	// TOUCH SESSION MANAGEMENT
	if (!was_touched && is_touched) {
		*event = SLIDER_EVENT_TOUCH_START;
		haptic_force_stop_with_gap(current_time_ms);

		g_haptic_session.haptic_session_active = true;
		g_haptic_session.session_start_time = current_time_ms;
		g_haptic_session.last_haptic_position = position;
		g_haptic_session.last_position_update = current_time_ms;

		last_volume_detent = (position - 1) / 8;
		if (last_volume_detent > 15) last_volume_detent = 15;

		if (haptic_can_start(current_time_ms)) {
			haptic_play_pattern(g_haptic_config.haptic_driver, HAPTIC_SLIDE_CONTINUOUS);
		}

	} else if (was_touched && is_touched && g_haptic_session.haptic_session_active) {
		*event = SLIDER_EVENT_TOUCH_MOVE;

		uint8_t position_diff = (position > g_haptic_session.last_haptic_position) ?
							   (position - g_haptic_session.last_haptic_position) :
							   (g_haptic_session.last_haptic_position - position);

		bool significant_movement = position_diff > 8;
		bool detent_crossing = false;

		if (g_haptic_config.volume_mode) {
			static uint8_t volume_zone = 0xFF;
			static uint32_t zone_enter_time = 0;
			static uint32_t last_volume_step_time = 0;
			static uint32_t volume_clear_time = 0;
			static bool volume_needs_clear = false;
			static uint8_t last_valid_position = 0xFF;

			// POSITION JUMP FILTERING - Reject large jumps
			const uint8_t MAX_POSITION_JUMP = 40;
			bool position_valid = true;

			if (last_valid_position != 0xFF) {
				uint8_t position_diff = (position > last_valid_position) ?
									   (position - last_valid_position) :
									   (last_valid_position - position);

				if (position_diff > MAX_POSITION_JUMP) {
					position_valid = false;
					//LOG_DEBUG("VOLUME: Filtered jump %d->%d (diff: %d)", last_valid_position, position, position_diff);
					position = last_valid_position; // Use last valid position instead
				}
			}

			if (position_valid) {
				last_valid_position = position;
			}

			// Handle clearing
			if (volume_needs_clear && (current_time_ms - volume_clear_time) >= 2) {
				clear_hid_volume_code();
				reportArbiter();
				volume_needs_clear = false;
				//LOG_DEBUG("VOL: Clear");
			}

		    // Define volume zones based on position
		    uint8_t current_zone;
		    if (position < 20) current_zone = 0;        // Far left - volume down fast
		    else if (position < 40) current_zone = 1;   // Left - volume down medium
		    else if (position < 55) current_zone = 2;   // Center-left - volume down slow
		    else if (position < 73) current_zone = 3;   // Dead center - no volume change
		    else if (position < 88) current_zone = 4;   // Center-right - volume up slow
		    else if (position < 108) current_zone = 5;  // Right - volume up medium
		    else current_zone = 6;                      // Far right - volume up fast

		    // Check if we've entered a new zone
		    if (current_zone != volume_zone) {
		        volume_zone = current_zone;
		        zone_enter_time = current_time_ms;
		        last_volume_step_time = 0;

		        // Clear any pending volume when changing zones
		        if (volume_needs_clear) {
		            clear_hid_volume_code();
		            reportArbiter();
		            volume_needs_clear = false;
		        }

		       // LOG_DEBUG("Entered volume zone %d (pos: %d)", current_zone, position);
		    }

		    // Only send volume commands if we're in an active zone
		    if (current_zone != 3) { // Not in dead center
		        uint32_t zone_duration = current_time_ms - zone_enter_time;

		        // Different step rates for different zones
		        uint32_t step_interval;
		        uint8_t direction;

		        switch (current_zone) {
		            case 0: step_interval = 120; direction = 2; break;  // Fast down
		            case 1: step_interval = 180; direction = 2; break;  // Medium down
		            case 2: step_interval = 280; direction = 2; break;  // Slow down
		            case 4: step_interval = 280; direction = 1; break;  // Slow up
		            case 5: step_interval = 180; direction = 1; break;  // Medium up
		            case 6: step_interval = 120; direction = 1; break;  // Fast up
		            default: step_interval = 0; direction = 0; break;   // Dead zone
		        }

		        // Add acceleration - but more conservative
		        if (zone_duration > 1500) {
		            step_interval = (step_interval * 8) / 10; // 20% faster after 1.5s
		        }
		        if (zone_duration > 3000) {
		            step_interval = (step_interval * 6) / 10; // 40% faster after 3s
		        }

		        // Minimum step interval to prevent USB overload
		        if (step_interval < 5) step_interval = 5;

		        if (step_interval > 0 && (current_time_ms - last_volume_step_time) >= step_interval) {
		            // Send volume step
		            send_hid_volume_code(direction);
		            reportArbiter();

		            // Schedule single clear
		            volume_clear_time = current_time_ms;
		            volume_needs_clear = true;

		            last_volume_step_time = current_time_ms;
		           // LOG_DEBUG("VOLUME %s: zone %d step (duration: %dms, interval: %dms)",
		                   //  (direction == 1) ? "UP" : "DOWN", current_zone, zone_duration, step_interval);
		        }
		    }
		}

		// Haptic feedback logic remains the same
		if (detent_crossing) {
			if ((current_time_ms - g_haptic_session.last_position_update) >= HAPTIC_DETENT_INTERVAL) {
				haptic_force_stop_with_gap(current_time_ms);
				if (haptic_can_start(current_time_ms)) {
					haptic_play_pattern(g_haptic_config.haptic_driver, HAPTIC_DETENT_CLICK);
					g_haptic_session.last_haptic_position = position;
					g_haptic_session.last_position_update = current_time_ms;
				}
			}
		} else if (significant_movement) {
			if ((current_time_ms - g_haptic_session.last_position_update) >= HAPTIC_MOVEMENT_INTERVAL) {
				haptic_force_stop_with_gap(current_time_ms);
				if (haptic_can_start(current_time_ms)) {
					haptic_play_pattern(g_haptic_config.haptic_driver, HAPTIC_CLICK_MEDIUM);
					g_haptic_session.last_haptic_position = position;
					g_haptic_session.last_position_update = current_time_ms;
				}
			}
		}
	} else {
		*event = SLIDER_EVENT_NONE;
	}

	return SLIDER_OK;
}

// =============================================================================
// HAPTIC INTEGRATION API
// =============================================================================

slider_error_t slider_haptic_init(haptic_driver_t *haptic_driver)
{
    if (!haptic_driver) {
        return SLIDER_ERROR_PARAM;
    }

    g_haptic_config.haptic_driver = haptic_driver;
    g_haptic_config.enabled = true;
    g_haptic_config.last_feedback_time = 0;
    g_haptic_config.last_detent_time = 0;
    g_haptic_config.last_detent_index = 0xFF;
    g_haptic_config.hold_start_time = 0;
    g_haptic_config.hold_active = false;

    return SLIDER_OK;
}

uint8_t slider_get_velocity(touch_slider_t *slider) {
    return slider ? slider->velocity.vel : 0;
}

void slider_haptic_enable(bool enable)
{
    g_haptic_config.enabled = enable;
}

void slider_haptic_set_patterns(haptic_pattern_t touch_start, haptic_pattern_t touch_end,
                                haptic_pattern_t volume_detent, haptic_pattern_t hold_start)
{
    g_haptic_config.touch_start = touch_start;
    g_haptic_config.touch_end = touch_end;
    g_haptic_config.volume_detent = volume_detent;
    g_haptic_config.hold_start = hold_start;
}

void slider_volume_mode_enable(bool enable)
{
    g_haptic_config.volume_mode = enable;
    if (enable) {
        g_haptic_config.last_detent_index = 0xFF; // Reset detent tracking
    }
}

uint8_t slider_get_volume_level(uint8_t position)
{
    if (position == SLIDER_NO_TOUCH) {
        return 0;
    }

    // Map position (0-127) to volume level (0-100)
    return (position * 100) / SLIDER_MAX_POSITION;
}

uint8_t slider_get_nearest_detent(uint8_t position)
{
    if (position == SLIDER_NO_TOUCH) {
        return 0xFF;
    }

    uint8_t nearest_index = 0;
    uint8_t min_distance = 255;

    for (uint8_t i = 0; i < VOLUME_DETENT_COUNT; i++) {
        uint8_t distance = (position > volume_detents[i]) ?
                          (position - volume_detents[i]) :
                          (volume_detents[i] - position);

        if (distance < min_distance) {
            min_distance = distance;
            nearest_index = i;
        }
    }

    return nearest_index;
}

void slider_set_hold_threshold(uint16_t threshold_ms)
{
    g_haptic_config.hold_threshold_ms = threshold_ms;
}

bool slider_is_hold_active(void)
{
    return g_haptic_config.hold_active;
}

slider_error_t slider_simulate_button_press(void)
{
    if (!g_haptic_config.enabled || !g_haptic_config.haptic_driver) {
        return SLIDER_ERROR_DEVICE;
    }

    trigger_haptic_feedback(g_haptic_config.button_press, HAL_GetTick());
    return SLIDER_OK;
}

// =============================================================================
// STANDARD API FUNCTIONS
// =============================================================================

slider_error_t slider_is_touched(touch_slider_t *slider, bool *is_touched)
{
    if (!slider || !slider->initialized || !is_touched) {
        return SLIDER_ERROR_PARAM;
    }
    *is_touched = slider->touch_active;
    return SLIDER_OK;
}

slider_error_t slider_get_touch_pattern(touch_slider_t *slider, uint8_t *pattern)
{
    if (!slider || !slider->initialized || !pattern) {
        return SLIDER_ERROR_PARAM;
    }
    *pattern = slider->touch_pattern;
    return SLIDER_OK;
}

slider_error_t slider_read_raw_deltas(touch_slider_t *slider, uint16_t deltas[6])
{
    if (!slider || !slider->initialized || !deltas) {
        return SLIDER_ERROR_PARAM;
    }

    slider_error_t err = update_raw_deltas(slider);
    if (err != SLIDER_OK) return err;

    for (uint8_t i = 0; i < 6; i++) {
        deltas[i] = slider->raw_deltas[i];
    }
    return SLIDER_OK;
}

slider_error_t slider_calculate_signal_strength(touch_slider_t *slider, uint8_t *strength)
{
    if (!slider || !slider->initialized || !strength) {
        return SLIDER_ERROR_PARAM;
    }

    uint16_t max_delta = 0;
    uint8_t active_channels[] = {0, 1, 3, 4};

    for (uint8_t i = 0; i < 4; i++) {
        uint8_t ch = active_channels[i];
        if (slider->raw_deltas[ch] > max_delta) {
            max_delta = slider->raw_deltas[ch];
        }
    }

    if (slider->config.sensitivity == 0) {
        *strength = 0;
        return SLIDER_OK;
    }

    uint32_t strength_calc = (max_delta * 100UL) / slider->config.sensitivity;
    *strength = (strength_calc > 100) ? 100 : (uint8_t)strength_calc;

    return SLIDER_OK;
}

slider_error_t slider_process_interrupt(touch_slider_t *slider) {
    if (!slider || !slider->initialized) {
        return SLIDER_ERROR_PARAM;
    }

    // Check if interrupt is actually pending
    if (!cap129x_is_interrupt_pending(&slider->cap_device)) {
        return SLIDER_OK;
    }

    // Read current touch status
    uint8_t touch_pattern = cap129x_read_touches(&slider->cap_device);
    slider->touch_pattern = touch_pattern;

    // Update position immediately
    uint8_t position;
    slider_error_t err = slider_read_position(slider, &position);

    // Clear the interrupt
    cap129x_clear_interrupt(&slider->cap_device);

    return err;
}

// =============================================================================
// UTILITY FUNCTIONS
// =============================================================================

const char* slider_error_to_string(slider_error_t error)
{
    switch (error) {
        case SLIDER_OK: return "OK";
        case SLIDER_ERROR_PARAM: return "Invalid parameter";
        case SLIDER_ERROR_I2C: return "I2C communication error";
        case SLIDER_ERROR_TIMEOUT: return "Timeout";
        case SLIDER_ERROR_DEVICE: return "Device error";
        case SLIDER_ERROR_CALIBRATION: return "Calibration error";
        case SLIDER_ERROR_NOT_INITIALIZED: return "Not initialized";
        default: return "Unknown error";
    }
}

const char* slider_event_to_string(slider_event_t event)
{
    switch (event) {
        case SLIDER_EVENT_NONE: return "None";
        case SLIDER_EVENT_TOUCH_START: return "Touch Start";
        case SLIDER_EVENT_TOUCH_MOVE: return "Touch Move";
        case SLIDER_EVENT_TOUCH_END: return "Touch End";
        case SLIDER_EVENT_SWIPE_LEFT: return "Swipe Left";
        case SLIDER_EVENT_SWIPE_RIGHT: return "Swipe Right";
        case SLIDER_EVENT_TAP: return "Tap";
        case SLIDER_EVENT_LONG_PRESS: return "Long Press";
        default: return "Unknown";
    }
}

// =============================================================================
// ADVANCED GESTURE DETECTION
// =============================================================================


static gesture_data_t g_gesture_data = {0};

slider_error_t slider_detect_swipe_gesture(touch_slider_t *slider, uint32_t current_time_ms,
                                          slider_event_t *gesture_event)
{
    if (!slider || !slider->initialized || !gesture_event) {
        return SLIDER_ERROR_PARAM;
    }

    *gesture_event = SLIDER_EVENT_NONE;

    static bool gesture_tracking = false;
    static uint8_t gesture_start_pos = SLIDER_NO_TOUCH;
    static uint32_t gesture_start_time = 0;

    uint8_t current_position = slider->current_position;
    bool touch_active = slider->touch_active;

    if (touch_active && !gesture_tracking) {
        // Start gesture tracking
        gesture_tracking = true;
        gesture_start_pos = current_position;
        gesture_start_time = current_time_ms;
        g_gesture_data.start_position = current_position;
        g_gesture_data.start_time = current_time_ms;
        g_gesture_data.valid = false;
    }
    else if (!touch_active && gesture_tracking) {
        // End gesture tracking
        gesture_tracking = false;

        if (gesture_start_pos != SLIDER_NO_TOUCH && current_position != SLIDER_NO_TOUCH) {
            uint32_t gesture_duration = current_time_ms - gesture_start_time;
            uint8_t movement_distance = (current_position > gesture_start_pos) ?
                                       (current_position - gesture_start_pos) :
                                       (gesture_start_pos - current_position);

            // Store gesture data
            g_gesture_data.end_position = current_position;
            g_gesture_data.duration_ms = gesture_duration;
            g_gesture_data.valid = true;

            // Detect swipe gestures
            if (movement_distance >= 20 && gesture_duration < 500) { // Fast swipe
                if (current_position > gesture_start_pos) {
                    *gesture_event = SLIDER_EVENT_SWIPE_RIGHT;
                    trigger_haptic_feedback(g_haptic_config.swipe, current_time_ms);
                } else {
                    *gesture_event = SLIDER_EVENT_SWIPE_LEFT;
                    trigger_haptic_feedback(g_haptic_config.swipe, current_time_ms);
                }
            }
            else if (movement_distance < 10 && gesture_duration < 200) { // Quick tap
                *gesture_event = SLIDER_EVENT_TAP;
                trigger_haptic_feedback(g_haptic_config.button_press, current_time_ms);
            }
            else if (gesture_duration >= 500) { // Long press
                *gesture_event = SLIDER_EVENT_LONG_PRESS;
                // Haptic already triggered by hold detection
            }
        }
    }

    return SLIDER_OK;
}

gesture_data_t slider_get_last_gesture(void)
{
    return g_gesture_data;
}

// =============================================================================
// POWER MANAGEMENT FUNCTIONS
// =============================================================================

slider_error_t slider_enter_deepsleep(touch_slider_t *slider)
{
    if (!slider || !slider->initialized) {
        return SLIDER_ERROR_NOT_INITIALIZED;
    }
    NVIC_DisableIRQ(EXTI0_1_IRQn);
    cap129x_error_t err = cap129x_set_power_state(&slider->cap_device, CAP129X_POWER_DEEP_SLEEP);
    return cap129x_error_to_slider_error(err);
}

slider_error_t slider_exit_deepsleep(touch_slider_t *slider)
{
    if (!slider || !slider->initialized) {
        return SLIDER_ERROR_NOT_INITIALIZED;
    }
    NVIC_EnableIRQ(EXTI0_1_IRQn);
    cap129x_error_t err = cap129x_set_power_state(&slider->cap_device, CAP129X_POWER_ACTIVE);
    return cap129x_error_to_slider_error(err);
}

slider_error_t slider_enable_interrupts(touch_slider_t *slider)
{
    if (!slider || !slider->initialized) {
        return SLIDER_ERROR_NOT_INITIALIZED;
    }
    NVIC_EnableIRQ(EXTI0_1_IRQn);
    cap129x_error_t err = cap129x_enable_interrupts(&slider->cap_device, SLIDER_ACTIVE_CHANNELS);
    return cap129x_error_to_slider_error(err);
}

slider_error_t slider_clear_interrupt(touch_slider_t *slider)
{
    if (!slider || !slider->initialized) {
        return SLIDER_ERROR_NOT_INITIALIZED;
    }
    cap129x_error_t err = cap129x_clear_interrupt(&slider->cap_device);
    return cap129x_error_to_slider_error(err);
}

slider_error_t touch_haptic_enter_lpm(void) {
    // Systematic shutdown of subsystems
    haptic_stop(&g_integrated_haptic);

    // Disable PWM and power
    HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_1);
    HAL_GPIO_WritePin(HAPTIC_EN_PWM_GPIO_Port, HAPTIC_EN_PWM_Pin, GPIO_PIN_RESET);

    // Enter touch sensor deep sleep
    slider_enter_deepsleep(&g_integrated_slider);

    // Disable timer and clock
    HAL_TIM_Base_Stop(&htim2);
    __HAL_RCC_TIM2_CLK_DISABLE();

    return SLIDER_OK;
}

/**
 * @brief Exit low-power mode and restore touch and haptic systems
 * @return Slider error status
 */
slider_error_t touch_haptic_wakeup_from_lpm(void) {
    // Re-enable peripheral clocks
    __HAL_RCC_TIM2_CLK_ENABLE();

    // Restore haptic driver
    if (!haptic_init(&g_integrated_haptic, 1, 200)) {
        return SLIDER_ERROR_DEVICE;
    }

    // Wake up touch sensor
    slider_error_t err = slider_exit_deepsleep(&g_integrated_slider);
    if (err != SLIDER_OK) {
        return err;
    }

    // Recalibrate with minimal delay
    HAL_Delay(10);  // Reduced stabilization time
    err = slider_calibrate_for_sliding(&g_integrated_slider);

    touch_interrupt_flag = false;
    // Restore haptic power
    HAL_GPIO_WritePin(HAPTIC_PWM_EN_GPIO_Port, HAPTIC_PWM_EN_Pin, GPIO_PIN_SET);

    return err;
}

// =============================================================================
// CONFIGURATION HELPERS
// =============================================================================

slider_error_t slider_set_sensitivity(touch_slider_t *slider, uint8_t sensitivity)
{
    if (!slider || !slider->initialized) {
        return SLIDER_ERROR_NOT_INITIALIZED;
    }

    slider->config.sensitivity = sensitivity;
    cap129x_error_t err = cap129x_set_thresholds(&slider->cap_device, SLIDER_ACTIVE_CHANNELS, sensitivity);
    return cap129x_error_to_slider_error(err);
}

slider_error_t slider_force_recalibration(touch_slider_t *slider)
{
    if (!slider || !slider->initialized) {
        return SLIDER_ERROR_NOT_INITIALIZED;
    }

    cap129x_error_t err = cap129x_calibrate_channels(&slider->cap_device, SLIDER_ACTIVE_CHANNELS);
    return cap129x_error_to_slider_error(err);
}

uint8_t slider_map_pattern_to_position(uint8_t pattern)
{
    uint8_t active_pattern = pattern & 0x1F; // 5 LSBs for CS0-CS4
    if (active_pattern < 32) {
        return chevron_position_map[active_pattern];
    }
    return SLIDER_NO_TOUCH;
}

slider_error_t slider_calibrate_for_sliding(touch_slider_t *slider) {
    if (!slider || !slider->initialized) {
        return SLIDER_ERROR_NOT_INITIALIZED;
    }

    LOG_INFO("Calibrating with CS5 bypass method...");

    // This function now just calls the configure function which handles CS5 properly
    slider_error_t err = configure_cap_device(slider);
    if (err != SLIDER_OK) {
        return err;
    }

    // Verify final state
    uint16_t base_counts[6];
    cap129x_error_t cap_err = cap129x_read_base_counts(&slider->cap_device, base_counts);
    if (cap_err == CAP129X_OK) {
        LOG_INFO("Final calibration state:");
        LOG_INFO("  CS1: %d, CS2: %d, CS4: %d, CS5: %d",
                 base_counts[0], base_counts[1], base_counts[3], base_counts[4]);

        // Check if CS5 now has a reasonable base count
        if (base_counts[4] > 0 && base_counts[4] < 200) {
            LOG_INFO("CS5 manual calibration successful!");
        } else {
            LOG_WARNING("CS5 still problematic, but touch detection should work");
        }
    }

    // Clear any remaining calibration flags
    cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x26, 0x00);

    // Clear ACAL_FAIL by reading and clearing status
    uint8_t status;
    cap129x_i2c2_read_reg_byte(slider->cap_device.i2c_addr, 0x02, &status);

    return SLIDER_OK;
}

// =============================================================================
// DIAGNOSTIC AND STATUS FUNCTIONS
// =============================================================================

void haptic_test(void){
	haptic_test_all_patterns(&g_integrated_haptic);
}

void slider_simple_test(void) {
    static uint32_t last_log_time = 0;
    static uint32_t last_diag_time = 0;
    uint32_t current_time = HAL_GetTick();

    // Full diagnostics every 5 seconds
    if (current_time - last_diag_time >= 5000) {
        last_diag_time = current_time;
        LOG_DUMP("\n"); // Empty line before diagnostics
        slider_diagnostics();
        LOG_DUMP("\n"); // Empty line after diagnostics
        HAL_Delay(100); // Pause after diagnostics
    }

    // Real-time feedback every 200ms
    if (current_time - last_log_time >= 200) {
        last_log_time = current_time;

        // Only process if interrupt flag is set
        if (true) {
            uint8_t position;
            slider_error_t err = slider_read_position(&g_integrated_slider, &position);
            slider_clear_interrupt(&g_integrated_slider);
            if (err == SLIDER_OK) {
                // Read raw deltas for all channels
                uint16_t deltas[6];
                slider_read_raw_deltas(&g_integrated_slider, deltas);

                // Create visual bar for position
                const char* pos_bar = "";
                if (position != SLIDER_NO_TOUCH) {
                    if (position >= 110) pos_bar = "████████████████████";
                    else if (position >= 90) pos_bar = "████████████████";
                    else if (position >= 70) pos_bar = "████████████";
                    else if (position >= 50) pos_bar = "████████";
                    else if (position >= 30) pos_bar = "████";
                    else if (position >= 10) pos_bar = "██";
                    else pos_bar = "█";
                }

                if (position != SLIDER_NO_TOUCH) {
                    LOG_INFO("Position: %3d %s", position, pos_bar);
                    LOG_INFO("  Raw: CS1=%d CS2=%d CS4=%d CS5=%d",
                             deltas[0], deltas[1], deltas[3], deltas[4]);

                    // Show velocity if available
                    uint8_t velocity = slider_get_velocity(&g_integrated_slider);
                    if (velocity > 0) {
                        LOG_INFO("  Velocity: %d", velocity);
                    }

                    // Show volume level
                    uint8_t volume = slider_get_volume_level(position);
                    LOG_INFO("  Volume: %d%%", volume);

                    // Show nearest detent
                    uint8_t detent = slider_get_nearest_detent(position);
                    if (detent != 0xFF) {
                        LOG_INFO("  Detent: %d", detent);
                    }
                } else {
                    LOG_INFO("Position: NO_TOUCH");
                    LOG_INFO("  Raw: CS1=%d CS2=%d CS4=%d CS5=%d",
                             deltas[0], deltas[1], deltas[3], deltas[4]);
                }

                // Show touch pattern
                uint8_t pattern;
                slider_get_touch_pattern(&g_integrated_slider, &pattern);
                LOG_INFO("  Pattern: 0x%02X", pattern);

            } else {
                LOG_ERROR("Failed to read slider position: %s", slider_error_to_string(err));
            }

            // Reset interrupt flag after processing
            touch_interrupt_flag = false;
        }
    }
}


void slider_get_haptic_status(slider_haptic_status_t *status)
{
    if (!status) return;

    status->enabled = g_haptic_config.enabled;
    status->volume_mode = g_haptic_config.volume_mode;
    status->hold_active = g_haptic_config.hold_active;
    status->last_detent = g_haptic_config.last_detent_index;
    status->hold_duration_ms = g_haptic_config.hold_active ?
                              (HAL_GetTick() - g_haptic_config.hold_start_time) : 0;
}

void slider_haptic_diagnostics(void)
{
    printf("=== SLIDER HAPTIC DIAGNOSTICS ===\n");
    printf("Haptic Enabled: %s\n", g_haptic_config.enabled ? "YES" : "NO");
    printf("Volume Mode: %s\n", g_haptic_config.volume_mode ? "YES" : "NO");
    printf("Hold Active: %s\n", g_haptic_config.hold_active ? "YES" : "NO");
    printf("Hold Threshold: %d ms\n", g_haptic_config.hold_threshold_ms);
    printf("Last Detent: %d\n", g_haptic_config.last_detent_index);
    printf("Feedback Interval: %d ms\n", g_haptic_config.min_feedback_interval_ms);

    if (g_haptic_config.haptic_driver) {
        printf("Haptic Driver: Connected\n");
        printf("Driver Active: %s\n", haptic_is_active(g_haptic_config.haptic_driver) ? "YES" : "NO");
    } else {
        printf("Haptic Driver: NOT CONNECTED\n");
    }

    printf("Volume Detents: %d positions\n", VOLUME_DETENT_COUNT);
    printf("Detent Tolerance: ±%d\n", VOLUME_DETENT_TOLERANCE);
    printf("=== END DIAGNOSTICS ===\n");
}

void slider_diagnostics(void) {
    LOG_INFO("=== COMPREHENSIVE CAP1296 SLIDER DIAGNOSTICS ===");
    HAL_Delay(50);

    // 1. DEVICE IDENTIFICATION AND COMMUNICATION
    uint8_t product_id, manufacturer_id, revision;
    cap129x_error_t err = cap129x_read_device_info(&g_integrated_slider.cap_device,
                                                   &product_id, &manufacturer_id, &revision);
    if (err == CAP129X_OK) {
        LOG_INFO("Device ID: PID=0x%02X MID=0x%02X REV=0x%02X", product_id, manufacturer_id, revision);
        if (product_id != 0x69) {
            LOG_ERROR("WRONG DEVICE: Expected CAP1296 (0x69), got 0x%02X", product_id);
        }
    } else {
        LOG_ERROR("CRITICAL: Cannot communicate with CAP1296 - check I2C connection");
        return;
    }

    // 2. MAIN CONTROL REGISTER (0x00) - Critical device state
    uint8_t main_ctrl;
    err = cap129x_i2c2_read_reg_byte(g_integrated_slider.cap_device.i2c_addr, 0x00, &main_ctrl);
    if (err == CAP129X_OK) {
        LOG_INFO("Main Control (0x00): 0x%02X", main_ctrl);
        LOG_INFO("  INT bit: %s", (main_ctrl & 0x01) ? "SET" : "CLEAR");
        LOG_INFO("  DSLEEP: %s", (main_ctrl & 0x10) ? "YES" : "NO");
        LOG_INFO("  STBY: %s", (main_ctrl & 0x20) ? "YES" : "NO");
        LOG_INFO("  COMBO: %s", (main_ctrl & 0x02) ? "YES" : "NO");
        uint8_t gain = (main_ctrl >> 6) & 0x03;
        const char* gain_str[] = {"1X", "2X", "4X", "8X"};
        LOG_INFO("  GAIN: %s", gain_str[gain]);
        HAL_Delay(25);
    }

    // 3. GENERAL STATUS REGISTER (0x02) - Critical for CAP1296
    uint8_t general_status;
    err = cap129x_i2c2_read_reg_byte(g_integrated_slider.cap_device.i2c_addr, 0x02, &general_status);
    if (err == CAP129X_OK) {
        LOG_INFO("General Status (0x02): 0x%02X", general_status);
        LOG_INFO("  TOUCH: %s", (general_status & 0x01) ? "YES" : "NO");
        LOG_INFO("  MTP: %s", (general_status & 0x02) ? "YES" : "NO");
        LOG_INFO("  MULT: %s", (general_status & 0x04) ? "YES" : "NO");
        LOG_INFO("  PWR (Power Button): %s", (general_status & 0x10) ? "YES" : "NO");

        // Critical CAP1296-specific status bits
        if (general_status & 0x20) {  // ACAL_FAIL
            LOG_ERROR("ACAL_FAIL: Analog calibration failed for one or more channels");
        }
        if (general_status & 0x40) {  // BC_OUT
            LOG_ERROR("BC_OUT: Base count out of limit for one or more channels");
        }
        HAL_Delay(25);
    }

    // 4. SENSOR INPUT STATUS (0x03) - Touch detection
    uint8_t sensor_status;
    err = cap129x_i2c2_read_reg_byte(g_integrated_slider.cap_device.i2c_addr, 0x03, &sensor_status);
    if (err == CAP129X_OK) {
        LOG_INFO("Sensor Input Status (0x03): 0x%02X", sensor_status);
        LOG_INFO("  CS1 Touch: %s", (sensor_status & 0x01) ? "YES" : "NO");
        LOG_INFO("  CS2 Touch: %s", (sensor_status & 0x02) ? "YES" : "NO");
        LOG_INFO("  CS4 Touch: %s", (sensor_status & 0x08) ? "YES" : "NO");
        LOG_INFO("  CS5 Touch: %s", (sensor_status & 0x10) ? "YES" : "NO");
        HAL_Delay(25);
    }

    // 5. NOISE FLAG STATUS (0x0A)
    uint8_t noise_flags;
    err = cap129x_i2c2_read_reg_byte(g_integrated_slider.cap_device.i2c_addr, 0x0A, &noise_flags);
    if (err == CAP129X_OK) {
        LOG_INFO("Noise Flags (0x0A): 0x%02X", noise_flags);
        if (noise_flags != 0) {
            LOG_WARNING("Noise detected on channels: 0x%02X", noise_flags);
            LOG_INFO("  CS1 Noise: %s", (noise_flags & 0x01) ? "YES" : "NO");
            LOG_INFO("  CS2 Noise: %s", (noise_flags & 0x02) ? "YES" : "NO");
            LOG_INFO("  CS4 Noise: %s", (noise_flags & 0x08) ? "YES" : "NO");
            LOG_INFO("  CS5 Noise: %s", (noise_flags & 0x10) ? "YES" : "NO");
        }
        HAL_Delay(25);
    }

    // 6. CALIBRATION ACTIVATE AND STATUS (0x26) - Critical for diagnosis
    uint8_t cal_status;
    err = cap129x_i2c2_read_reg_byte(g_integrated_slider.cap_device.i2c_addr, 0x26, &cal_status);
    if (err == CAP129X_OK) {
        LOG_INFO("Calibration Status (0x26): 0x%02X", cal_status);
        if (cal_status != 0) {
            LOG_ERROR("Calibration pending/failed for channels: 0x%02X", cal_status);
            LOG_INFO("  CS1 Cal Status: %s", (cal_status & 0x01) ? "PENDING/FAILED" : "OK");
            LOG_INFO("  CS2 Cal Status: %s", (cal_status & 0x02) ? "PENDING/FAILED" : "OK");
            LOG_INFO("  CS4 Cal Status: %s", (cal_status & 0x08) ? "PENDING/FAILED" : "OK");
            LOG_INFO("  CS5 Cal Status: %s", (cal_status & 0x10) ? "PENDING/FAILED" : "OK");
        }
        HAL_Delay(25);
    }

    // 7. BASE COUNT OUT OF LIMIT REGISTER (0x2E) - CAP1296 specific
    uint8_t bc_out_limit;
    err = cap129x_i2c2_read_reg_byte(g_integrated_slider.cap_device.i2c_addr, 0x2E, &bc_out_limit);
    if (err == CAP129X_OK) {
        LOG_INFO("Base Count Out of Limit (0x2E): 0x%02X", bc_out_limit);
        if (bc_out_limit != 0) {
            LOG_ERROR("Base count out of limit for channels: 0x%02X", bc_out_limit);
        }
        HAL_Delay(25);
    }

    // 8. BASE COUNT ANALYSIS - Critical for 8x8mm pads
    uint16_t base_counts[6];
    err = cap129x_read_base_counts(&g_integrated_slider.cap_device, base_counts);
    if (err == CAP129X_OK) {
        LOG_INFO("Base Counts Analysis:");
        LOG_INFO("  CS1: %d", base_counts[0]);
        LOG_INFO("  CS2: %d", base_counts[1]);
        LOG_INFO("  CS4: %d", base_counts[3]);
        LOG_INFO("  CS5: %d", base_counts[4]);

        // Analyze for 8x8mm chevron pads (typical range: 80-180 for proper CAP1296 operation)
        uint8_t channels[] = {0, 1, 3, 4};
        bool all_same = true;
        uint16_t first_val = base_counts[0];

        for (uint8_t j = 0; j < 4; j++) {
            uint8_t i = channels[j];
            if (base_counts[i] != first_val) all_same = false;

            if (base_counts[i] < 50) {
                LOG_ERROR("CS%d base count TOO LOW (%d) - pad disconnected or wrong gain", i+1, base_counts[i]);
            } else if (base_counts[i] > 240) {
                LOG_ERROR("CS%d base count TOO HIGH (%d) - saturation risk", i+1, base_counts[i]);
            } else if (base_counts[i] < 80) {
                LOG_WARNING("CS%d base count low (%d) - consider higher gain", i+1, base_counts[i]);
            } else if (base_counts[i] > 180) {
                LOG_WARNING("CS%d base count high (%d) - consider lower gain", i+1, base_counts[i]);
            }
        }

        if (all_same) {
            LOG_ERROR("SUSPICIOUS: All base counts identical (%d) - calibration may have failed", first_val);
        }
        HAL_Delay(25);
    }

    // 9. CALIBRATION VALUES ANALYSIS (CAP1296 specific)
    LOG_INFO("Raw Calibration Values:");
    uint8_t cal_high[6], cal_low_1, cal_low_2;

    // Read calibration high bytes
    for (uint8_t i = 0; i < 6; i++) {
        err = cap129x_i2c2_read_reg_byte(g_integrated_slider.cap_device.i2c_addr, 0xB1 + i, &cal_high[i]);
        if (err == CAP129X_OK) {
            LOG_INFO("  CS%d Cal High: 0x%02X", i+1, cal_high[i]);
        }
    }

    // Read calibration low bytes
    err = cap129x_i2c2_read_reg_byte(g_integrated_slider.cap_device.i2c_addr, 0xB9, &cal_low_1);
    err |= cap129x_i2c2_read_reg_byte(g_integrated_slider.cap_device.i2c_addr, 0xBA, &cal_low_2);

    if (err == CAP129X_OK) {
        LOG_INFO("  Cal Low 1 (CS1-CS4): 0x%02X", cal_low_1);
        LOG_INFO("  Cal Low 2 (CS5-CS6): 0x%02X", cal_low_2);

        // Reconstruct 10-bit calibration values for active channels
        uint16_t cal_vals[6];
        cal_vals[0] = ((uint16_t)cal_high[0] << 2) | (cal_low_1 & 0x03);
        cal_vals[1] = ((uint16_t)cal_high[1] << 2) | ((cal_low_1 >> 2) & 0x03);
        cal_vals[3] = ((uint16_t)cal_high[3] << 2) | ((cal_low_1 >> 6) & 0x03);
        cal_vals[4] = ((uint16_t)cal_high[4] << 2) | (cal_low_2 & 0x03);

        LOG_INFO("10-bit Calibration Values:");
        LOG_INFO("  CS1: 0x%03X (%d)", cal_vals[0], cal_vals[0]);
        LOG_INFO("  CS2: 0x%03X (%d)", cal_vals[1], cal_vals[1]);
        LOG_INFO("  CS4: 0x%03X (%d)", cal_vals[3], cal_vals[3]);
        LOG_INFO("  CS5: 0x%03X (%d)", cal_vals[4], cal_vals[4]);

        // Analyze calibration values (0x000 = min, 0x3FF = max indicates failure)
        uint8_t channels[] = {0, 1, 3, 4};
        for (uint8_t j = 0; j < 4; j++) {
            uint8_t i = channels[j];
            if (cal_vals[i] == 0x000) {
                LOG_ERROR("CS%d: Calibration at MINIMUM (0x000) - pad disconnected/too small", i+1);
            } else if (cal_vals[i] == 0x3FF) {
                LOG_ERROR("CS%d: Calibration at MAXIMUM (0x3FF) - pad too large/shorted", i+1);
            } else if (cal_vals[i] < 0x100) {
                LOG_WARNING("CS%d: Low calibration (0x%03X) - consider higher gain", i+1, cal_vals[i]);
            } else if (cal_vals[i] > 0x300) {
                LOG_WARNING("CS%d: High calibration (0x%03X) - consider lower gain", i+1, cal_vals[i]);
            }
        }
        HAL_Delay(25);
    }

    // 10. CONFIGURATION REGISTERS ANALYSIS
    uint8_t config1, config2;
    err = cap129x_i2c2_read_reg_byte(g_integrated_slider.cap_device.i2c_addr, 0x20, &config1);
    err |= cap129x_i2c2_read_reg_byte(g_integrated_slider.cap_device.i2c_addr, 0x44, &config2);

    if (err == CAP129X_OK) {
        LOG_INFO("Configuration Analysis:");
        LOG_INFO("  Config 1 (0x20): 0x%02X", config1);
        LOG_INFO("    DIS_DIG_NOISE: %s", (config1 & 0x01) ? "YES" : "NO");
        LOG_INFO("    DIS_ANA_NOISE: %s", (config1 & 0x02) ? "YES" : "NO");
        LOG_INFO("    MAX_DUR_EN: %s", (config1 & 0x08) ? "YES" : "NO");

        LOG_INFO("  Config 2 (0x44): 0x%02X", config2);
        LOG_INFO("    DIS_RF_NOISE: %s", (config2 & 0x04) ? "YES" : "NO");
        LOG_INFO("    SHOW_RF_NOISE: %s", (config2 & 0x08) ? "YES" : "NO");
        LOG_INFO("    BC_OUT_INT: %s", (config2 & 0x10) ? "ENABLED" : "DISABLED");
        LOG_INFO("    ACAL_FAIL_INT: %s", (config2 & 0x02) ? "ENABLED" : "DISABLED");
        LOG_INFO("    BC_OUT_RECAL: %s", (config2 & 0x40) ? "ENABLED" : "DISABLED");
        HAL_Delay(25);
    }

    // 11. FINAL ANALYSIS AND RECOMMENDATIONS
    LOG_INFO("=== DIAGNOSTIC SUMMARY ===");
    if (general_status & 0x20) {
        LOG_ERROR("CRITICAL: ACAL_FAIL detected - analog calibration failed");
        LOG_INFO("SOLUTION: Clear interrupts, adjust gain, and recalibrate");
    }
    if (general_status & 0x40) {
        LOG_ERROR("CRITICAL: BC_OUT detected - base counts out of operating range");
    }
    if (main_ctrl & 0x01) {
        LOG_WARNING("INT bit is SET - device has pending interrupts");
        LOG_INFO("SOLUTION: Clear interrupt by writing to Main Control register");
    }

    // GPIO pin check
    bool gpio_state = HAL_GPIO_ReadPin(TOUCH_INT_GPIO_Port, TOUCH_INT_Pin);
    LOG_INFO("Physical GPIO State: %s", gpio_state ? "HIGH" : "LOW");

    LOG_INFO("=== END COMPREHENSIVE DIAGNOSTICS ===");
    HAL_Delay(50);
}

/**
 * @brief Handle CAP1296 calibration failure interrupts and status issues
 * @return SLIDER_OK if handled successfully
 */
static slider_error_t handle_cap1296_calibration_failures(touch_slider_t *slider) {
    uint8_t general_status, main_ctrl;
    cap129x_error_t err;

    // Read current status
    err = cap129x_i2c2_read_reg_byte(slider->cap_device.i2c_addr, 0x02, &general_status);
    err |= cap129x_i2c2_read_reg_byte(slider->cap_device.i2c_addr, 0x00, &main_ctrl);

    if (err != CAP129X_OK) {
        LOG_ERROR("Failed to read CAP1296 status registers");
        return cap129x_error_to_slider_error(err);
    }

    // IGNORE ACAL_FAIL - just log it but don't try to fix it
    if (general_status & 0x20) {
        LOG_DEBUG("ACAL_FAIL detected but ignored - continuing operation");
        // Don't attempt recovery for ACAL_FAIL
    }

    // Still handle BC_OUT (bit 6) - Base Count Out of Limit
    if (general_status & 0x40) {
        LOG_WARNING("BC_OUT detected - checking base count limits...");

        uint8_t bc_out_reg;
        err = cap129x_i2c2_read_reg_byte(slider->cap_device.i2c_addr, 0x2E, &bc_out_reg);
        if (err == CAP129X_OK && bc_out_reg != 0) {
            LOG_INFO("Out of limit channels: 0x%02X", bc_out_reg);

            // Enable automatic recalibration for out-of-limit base counts
            uint8_t config2;
            err = cap129x_i2c2_read_reg_byte(slider->cap_device.i2c_addr, 0x44, &config2);
            if (err == CAP129X_OK) {
                config2 |= 0x40;  // Set BC_OUT_RECAL bit
                err = cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x44, config2);
                if (err == CAP129X_OK) {
                    LOG_INFO("Enabled automatic recalibration for out-of-limit base counts");
                }
            }
        }
    }

    // Clear interrupt if set
    if (main_ctrl & 0x01) {
        LOG_DEBUG("Clearing CAP1296 interrupt...");
        // Clear INT bit by writing 0 to it
        main_ctrl &= ~0x01;
        err = cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x00, main_ctrl);
        if (err == CAP129X_OK) {
            LOG_DEBUG("Interrupt cleared successfully");
        } else {
            LOG_ERROR("Failed to clear interrupt");
        }
    }

    return SLIDER_OK;
}

/**
 * @brief Configure CAP1296 calibration failure interrupts
 * @param slider Pointer to slider structure
 * @return SLIDER_OK if successful
 */
static slider_error_t configure_cap1296_calibration_interrupts(touch_slider_t *slider) {
    cap129x_error_t err;

    LOG_INFO("Configuring CAP1296 interrupts (ACAL_FAIL disabled)...");

    // Read current Configuration 2 register
    uint8_t config2;
    err = cap129x_i2c2_read_reg_byte(slider->cap_device.i2c_addr, 0x44, &config2);
    if (err != CAP129X_OK) {
        return cap129x_error_to_slider_error(err);
    }

    // Disable ACAL_FAIL interrupts but keep others
    config2 &= ~0x02;  // Clear ACAL_FAIL_INT bit (bit 1) - DISABLE
    config2 |= 0x10;   // Set BC_OUT_INT bit (bit 4) - keep enabled
    config2 |= 0x40;   // Set BC_OUT_RECAL bit (bit 6) - auto retry calibration

    err = cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x44, config2);
    if (err != CAP129X_OK) {
        return cap129x_error_to_slider_error(err);
    }

    LOG_INFO("Calibration interrupts configured: ACAL_FAIL_INT=DISABLED, BC_OUT_INT=ENABLED, BC_OUT_RECAL=ENABLED");
    return SLIDER_OK;
}

/**
 * @brief Comprehensive CAP1296 status check and recovery
 * @param slider Pointer to slider structure
 * @return SLIDER_OK if status is good or recovered
 */
slider_error_t slider_check_and_recover_status(touch_slider_t *slider) {
    if (!slider || !slider->initialized) {
        return SLIDER_ERROR_NOT_INITIALIZED;
    }

    uint8_t general_status, main_ctrl;
    cap129x_error_t err;

    // Quick status check
    err = cap129x_i2c2_read_reg_byte(slider->cap_device.i2c_addr, 0x02, &general_status);
    err |= cap129x_i2c2_read_reg_byte(slider->cap_device.i2c_addr, 0x00, &main_ctrl);

    if (err != CAP129X_OK) {
        LOG_ERROR("CAP1296 communication failed - device may be unresponsive");
        return cap129x_error_to_slider_error(err);
    }

    // Check for critical status conditions
    bool needs_recovery = false;

    // IGNORE ACAL_FAIL - don't treat it as needing recovery
    if (general_status & 0x20) {  // ACAL_FAIL
        LOG_DEBUG("ACAL_FAIL status present but ignored");
        // Don't set needs_recovery = true for ACAL_FAIL
    }

    if (general_status & 0x40) {  // BC_OUT
        LOG_WARNING("BC_OUT status detected");
        needs_recovery = true;
    }

    if (main_ctrl & 0x01) {  // INT bit set
        LOG_DEBUG("Interrupt pending - clearing");
        needs_recovery = true;
    }

    if (needs_recovery) {
        return handle_cap1296_calibration_failures(slider);
    }

    return SLIDER_OK;
}

slider_error_t slider_smart_calibration_for_pcb(touch_slider_t *slider) {
    if (!slider || !slider->initialized) {
        return SLIDER_ERROR_NOT_INITIALIZED;
    }

    LOG_INFO("=== SMART CALIBRATION FOR RESISTOR NETWORK DESIGN ===");
    LOG_INFO("CS1(100k,pad2), CS2(50k,pad4), CS4(50k,pad6), CS5(5k,differential pad1+7)");

    cap129x_error_t err;

    // Step 1: Disable ACAL_FAIL interrupts to prevent spam
    uint8_t config2;
    err = cap129x_i2c2_read_reg_byte(slider->cap_device.i2c_addr, 0x44, &config2);
    if (err == CAP129X_OK) {
        config2 &= ~0x02;  // Clear ACAL_FAIL_INT
        config2 |= 0x40;   // Enable BC_OUT_RECAL
        cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x44, config2);
        LOG_INFO("Disabled ACAL_FAIL interrupts, enabled auto recalibration");
    }

    // Step 2: Start with 1X gain for high parasitic capacitance
    err = cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x00, 0x00);  // 1X gain
    HAL_Delay(20);

    // Step 3: Use default calibration sensitivity
    err = cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x80, 0x00);  // 1X cal sensitivity

    // Step 4: Enable all noise filtering for long traces
    err = cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x20, 0x00);  // Enable all filters

    // Step 5: Conservative sampling for stability
    err = cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x24, 0x3B);  // 8 samples, 1280us, 70ms cycle

    // Step 6: Set thresholds based on resistor values and expected sensitivity
    LOG_INFO("Setting thresholds based on resistor network...");
    err = cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x30, 30);   // CS1 (100kΩ, lower sensitivity)
    err |= cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x31, 20);  // CS2 (50kΩ, higher sensitivity)
    err |= cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x33, 20);  // CS4 (50kΩ, higher sensitivity)
    err |= cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x34, 15);  // CS5 (5kΩ, highest sensitivity, differential)

    // Step 7: Enable signal guard on CS3
    err = cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x29, SLIDER_ACTIVE_CHANNELS);

    // Step 8: Enable all active channels (CS1, CS2, CS4, CS5)
    err = cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x21, SLIDER_ACTIVE_CHANNELS);  // 0x1B
    HAL_Delay(20);

    // Step 9: Calibrate channels individually due to different resistor values
    LOG_INFO("Individual calibration for different resistor values...");

    // Calibrate CS5 first (differential sensing, most sensitive)
    LOG_INFO("Calibrating CS5 (5kΩ differential)...");
    err = cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x26, 0x10);  // CS5 only
    HAL_Delay(50);

    // Calibrate CS2 and CS4 (50kΩ resistors)
    LOG_INFO("Calibrating CS2, CS4 (50kΩ)...");
    err = cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x26, 0x0A);  // CS2+CS4
    HAL_Delay(50);

    // Calibrate CS1 (100kΩ resistor, lowest sensitivity)
    LOG_INFO("Calibrating CS1 (100kΩ)...");
    err = cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x26, 0x01);  // CS1 only
    HAL_Delay(50);

    // Step 10: Check calibration results and adapt
    uint8_t general_status;
    err = cap129x_i2c2_read_reg_byte(slider->cap_device.i2c_addr, 0x02, &general_status);

    if (general_status & 0x20) {
        LOG_WARNING("Some calibration failed (ACAL_FAIL) but continuing with adaptive thresholds");

        // Read what we actually got and adapt thresholds
        uint16_t base_counts[6];
        if (cap129x_read_base_counts(&slider->cap_device, base_counts) == CAP129X_OK) {
            LOG_INFO("Adapting thresholds to base counts: CS1=%d, CS2=%d, CS4=%d, CS5=%d",
                     base_counts[0], base_counts[1], base_counts[3], base_counts[4]);

            // Adaptive thresholds based on actual base counts and resistor values
            // CS1 (100kΩ) - expect lower signal
            uint8_t cs1_thresh = (base_counts[0] < 80) ? 25 : 35;
            cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x30, cs1_thresh);

            // CS2 (50kΩ) - expect medium signal
            uint8_t cs2_thresh = (base_counts[1] < 80) ? 20 : 30;
            cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x31, cs2_thresh);

            // CS4 (50kΩ) - expect medium signal
            uint8_t cs4_thresh = (base_counts[3] < 80) ? 20 : 30;
            cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x33, cs4_thresh);

            // CS5 (5kΩ differential) - expect highest sensitivity but may be low due to differential
            uint8_t cs5_thresh = (base_counts[4] < 80) ? 10 : 20;
            cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x34, cs5_thresh);

            LOG_INFO("Adaptive thresholds: CS1=%d, CS2=%d, CS4=%d, CS5=%d",
                     cs1_thresh, cs2_thresh, cs4_thresh, cs5_thresh);
        }
    } else {
        LOG_INFO("All calibrations successful!");
        uint16_t base_counts[6];
        if (cap129x_read_base_counts(&slider->cap_device, base_counts) == CAP129X_OK) {
            LOG_INFO("Final base counts: CS1=%d, CS2=%d, CS4=%d, CS5=%d",
                     base_counts[0], base_counts[1], base_counts[3], base_counts[4]);
        }
    }

    // Step 11: Clear any pending interrupts
    err = cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x00, 0x00);

    // Step 12: Enable automatic recalibration for long-term stability
    uint8_t recal_config;
    err = cap129x_i2c2_read_reg_byte(slider->cap_device.i2c_addr, 0x2F, &recal_config);
    if (err == CAP129X_OK) {
        recal_config |= 0x07;  // Enable automatic recalibration every 16 samples
        cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x2F, recal_config);
        LOG_INFO("Enabled automatic recalibration for long-term stability");
    }

    LOG_INFO("Resistor network calibration complete!");
    LOG_INFO("Ready for: pad2(CS1), pad4(CS2), pad6(CS4), pad1+7(CS5 differential)");
    LOG_INFO("IT pads 3&5 will be detected through capacitive coupling");

    return SLIDER_OK;
}

slider_error_t slider_set_enclosure_material(enclosure_material_t material) {
    if (material >= ENCLOSURE_CUSTOM) {
        return SLIDER_ERROR_PARAM;
    }

    g_current_enclosure = material;
    g_current_profile = sensitivity_profiles[material];

    LOG_INFO("Enclosure profile set: %s",
             (material == ENCLOSURE_PLASTIC) ? "PLASTIC" :
             (material == ENCLOSURE_GLASS_ACRYLIC) ? "GLASS/ACRYLIC" : "METAL");

    return SLIDER_OK;
}

#if CONFIG_TEST

/**
 * @brief Apply a test configuration to the CAP1296
 */
static slider_error_t apply_test_config(touch_slider_t *slider, const cap1296_test_config_t *config) {
    cap129x_error_t err;
    uint8_t reg_val;

    LOG_INFO("Testing config: Gain=%dX, Sens=%d, Samp=%d, Avg=%d, Thresh=%d, CalSens=%d",
             1 << config->gain, config->sensitivity, config->sample_time,
             config->averaging, config->threshold, config->cal_sensitivity);

    // 1. Set gain in main control register
    err = cap129x_i2c2_read_reg_byte(slider->cap_device.i2c_addr, 0x00, &reg_val);
    if (err != CAP129X_OK) return cap129x_error_to_slider_error(err);

    reg_val = (reg_val & 0x3F) | (config->gain << 6);  // Set GAIN[1:0]
    err = cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x00, reg_val);
    if (err != CAP129X_OK) return cap129x_error_to_slider_error(err);

    // 2. Set sensitivity control (0x1F)
    reg_val = 0x2F;  // Default base
    reg_val = (reg_val & 0x8F) | (config->sensitivity << 4);  // Set delta sensitivity
    err = cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x1F, reg_val);
    if (err != CAP129X_OK) return cap129x_error_to_slider_error(err);

    // 3. Set averaging and sampling (0x24)
    reg_val = (config->averaging << 4) | (config->sample_time << 2) | 0x01;  // 35ms cycle
    err = cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x24, reg_val);
    if (err != CAP129X_OK) return cap129x_error_to_slider_error(err);

    // 4. Set calibration sensitivity for all active channels (0x80)
    reg_val = (config->cal_sensitivity << 6) | (config->cal_sensitivity << 4) |
              (config->cal_sensitivity << 2) | config->cal_sensitivity;
    err = cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x80, reg_val);
    if (err != CAP129X_OK) return cap129x_error_to_slider_error(err);

    // 5. Set individual thresholds for active channels
    uint8_t channels[] = {0x30, 0x31, 0x33, 0x34};  // CS1, CS2, CS4, CS5
    for (uint8_t i = 0; i < 4; i++) {
        err = cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, channels[i], config->threshold);
        if (err != CAP129X_OK) return cap129x_error_to_slider_error(err);
    }

    // 6. Enable only active channels
    err = cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x21, SLIDER_ACTIVE_CHANNELS);
    if (err != CAP129X_OK) return cap129x_error_to_slider_error(err);

    HAL_Delay(50);  // Let settings settle
    return SLIDER_OK;
}

/**
 * @brief Test calibration with current configuration
 */
static bool test_calibration_success(touch_slider_t *slider) {
    cap129x_error_t err;
    uint8_t general_status, cal_status;
    uint16_t base_counts[6];

    // Force calibration
    err = cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x26, SLIDER_ACTIVE_CHANNELS);
    if (err != CAP129X_OK) return false;

    // Wait for calibration (up to 500ms)
    for (uint8_t attempts = 0; attempts < 10; attempts++) {
        HAL_Delay(50);

        err = cap129x_i2c2_read_reg_byte(slider->cap_device.i2c_addr, 0x26, &cal_status);
        if (err == CAP129X_OK && (cal_status & SLIDER_ACTIVE_CHANNELS) == 0) {
            break;  // Calibration completed
        }
    }

    // Check general status for ACAL_FAIL
    err = cap129x_i2c2_read_reg_byte(slider->cap_device.i2c_addr, 0x02, &general_status);
    if (err != CAP129X_OK || (general_status & 0x20)) {
        LOG_WARNING("Calibration failed - ACAL_FAIL set");
        return false;
    }

    // Check base counts
    err = cap129x_read_base_counts(&slider->cap_device, base_counts);
    if (err != CAP129X_OK) return false;

    // Validate base counts for 8x8mm pads
    uint8_t channels[] = {0, 1, 3, 4};
    bool all_same = true;
    uint16_t first_val = base_counts[0];

    for (uint8_t i = 0; i < 4; i++) {
        uint8_t ch = channels[i];
        if (base_counts[ch] != first_val) all_same = false;

        // Check for reasonable range
        if (base_counts[ch] < 50 || base_counts[ch] > 250) {
            LOG_WARNING("Base count out of range: CS%d = %d", ch+1, base_counts[ch]);
            return false;
        }
    }

    if (all_same) {
        LOG_WARNING("All base counts identical (%d) - suspicious", first_val);
        return false;
    }

    LOG_INFO("Calibration SUCCESS! Base counts: CS1=%d, CS2=%d, CS4=%d, CS5=%d",
             base_counts[0], base_counts[1], base_counts[3], base_counts[4]);

    return true;
}

/**
 * @brief Find optimal configuration for 8x8mm chevron touch slider
 */
static slider_error_t slider_find_optimal_config(touch_slider_t *slider) {
    if (!slider || !slider->initialized) {
        return SLIDER_ERROR_NOT_INITIALIZED;
    }

    LOG_INFO("=== SEARCHING FOR OPTIMAL CAP1296 CONFIGURATION ===");
    LOG_INFO("Testing %d configurations for 8x8mm chevron pads...", NUM_TEST_CONFIGS);

    // Disable calibration failure interrupts during testing
    uint8_t config2;
    cap129x_error_t err = cap129x_i2c2_read_reg_byte(slider->cap_device.i2c_addr, 0x44, &config2);
    if (err == CAP129X_OK) {
        config2 &= ~0x02;  // Clear ACAL_FAIL_INT
        cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x44, config2);
    }

    // Test each configuration
    for (uint8_t i = 0; i < NUM_TEST_CONFIGS; i++) {
        LOG_INFO("--- Testing Configuration %d/%d ---", i+1, NUM_TEST_CONFIGS);

        slider_error_t result = apply_test_config(slider, &test_configs[i]);
        if (result != SLIDER_OK) {
            LOG_ERROR("Failed to apply config %d", i);
            continue;
        }

        // Test calibration
        if (test_calibration_success(slider)) {
            LOG_INFO("*** OPTIMAL CONFIGURATION FOUND! ***");
            LOG_INFO("Config %d: Gain=%dX, Sensitivity=%d, Threshold=%d",
                     i+1, 1 << test_configs[i].gain, test_configs[i].sensitivity, test_configs[i].threshold);

            // Re-enable calibration failure interrupts
            config2 |= 0x02;
            cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x44, config2);

            return SLIDER_OK;
        }

        HAL_Delay(100);  // Brief pause between tests
    }

    LOG_ERROR("No suitable configuration found for 8x8mm chevron pads!");
    LOG_INFO("Hardware recommendations:");
    LOG_INFO("1. Check pad connections and grounding");
    LOG_INFO("2. Verify shield connection on CS3");
    LOG_INFO("3. Check for parasitic capacitance");
    LOG_INFO("4. Consider larger pad sizes if possible");

    return SLIDER_ERROR_CALIBRATION;
}

/**
 * @brief Quick configuration suggestion based on empirical data for 8x8mm pads
 */
static slider_error_t slider_apply_recommended_config(touch_slider_t *slider) {
    if (!slider || !slider->initialized) {
        return SLIDER_ERROR_NOT_INITIALIZED;
    }

    LOG_INFO("Applying recommended configuration for 8x8mm chevron pads...");

    // Recommended config based on CAP1296 datasheet for small pads
    cap1296_test_config_t recommended = {
        .gain = 3,              // 8X gain for maximum sensitivity
        .sensitivity = 0,       // Most sensitive (128x)
        .sample_time = 2,       // 1.28ms sample time
        .averaging = 3,         // 8 samples averaging
        .threshold = 12,        // Very low threshold for 8x8mm
        .cal_sensitivity = 2    // 4X calibration gain for small pads
    };

    slider_error_t result = apply_test_config(slider, &recommended);
    if (result != SLIDER_OK) {
        return result;
    }
    // Enable all noise filtering
    cap129x_error_t err = cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x20, 0x00);  // Enable all noise filters

    // Set very low noise thresholds
    err = cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x38, 0x00);  // 25% noise threshold

    // Enable signal guard on CS3
    err = cap129x_i2c2_write_reg_byte(slider->cap_device.i2c_addr, 0x29, 0x1B);  // Enable guard for active channels

    // Test calibration
    if (test_calibration_success(slider)) {
        LOG_INFO("Recommended configuration applied successfully!");
        return SLIDER_OK;
    } else {
        LOG_WARNING("Recommended config failed, try slider_find_optimal_config()");
        return SLIDER_ERROR_CALIBRATION;
    }
}

#define NUM_TEST_CONFIGS (sizeof(test_configs) / sizeof(test_configs[0]))
#endif
