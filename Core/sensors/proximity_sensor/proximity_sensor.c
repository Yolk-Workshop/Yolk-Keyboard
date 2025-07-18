/**
 * @file proximity_sensor.c
 * @brief Simplified proximity sensor implementation for keyboard application
 * @version 3.0
 */

#include "proximity_sensor.h"
#include "stm32l0xx_hal.h"
#include "logger.h"

// =============================================================================
// PRIVATE VARIABLES
// =============================================================================

// External I2C handle
extern I2C_HandleTypeDef hi2c1;

// Global sensor instance
static prox_sensor_t g_sensor;

// Default configuration optimized for keyboard proximity
static const prox_keyboard_config_t default_config = {
    .approaching_threshold = 5,    // Higher thresholds for large pad
    .active_threshold = 10,         // Adjusted for 1100mm²
    .typing_threshold = 15,         // Higher typing threshold
    .hysteresis = 5,               // Increased hysteresis
    .signal_guard_enabled = true    // Essential for large pads
};

// Stability filtering
#define STABILITY_COUNT 2
#define I2C_TIMEOUT_MS 100

// =============================================================================
// I2C INTERFACE IMPLEMENTATION
// =============================================================================

static cap129x_error_t i2c_write_reg(uint8_t addr, uint8_t reg, uint8_t value)
{
    HAL_StatusTypeDef status = HAL_I2C_Mem_Write(&hi2c1, addr << 1, reg,
                                                I2C_MEMADD_SIZE_8BIT, &value, 1, I2C_TIMEOUT_MS);
    return (status == HAL_OK) ? CAP129X_OK : CAP129X_ERROR_I2C;
}

static cap129x_error_t i2c_read_reg(uint8_t addr, uint8_t reg, uint8_t *value)
{
    if (!value) return CAP129X_ERROR_PARAM;

    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(&hi2c1, addr << 1, reg,
                                               I2C_MEMADD_SIZE_8BIT, value, 1, I2C_TIMEOUT_MS);
    return (status == HAL_OK) ? CAP129X_OK : CAP129X_ERROR_I2C;
}

static cap129x_error_t i2c_write(uint8_t addr, uint8_t *data, uint16_t len)
{
    HAL_StatusTypeDef status = HAL_I2C_Master_Transmit(&hi2c1, addr << 1, data, len, I2C_TIMEOUT_MS);
    return (status == HAL_OK) ? CAP129X_OK : CAP129X_ERROR_I2C;
}

static cap129x_error_t i2c_read(uint8_t addr, uint8_t *data, uint16_t len)
{
    HAL_StatusTypeDef status = HAL_I2C_Master_Receive(&hi2c1, addr << 1, data, len, I2C_TIMEOUT_MS);
    return (status == HAL_OK) ? CAP129X_OK : CAP129X_ERROR_I2C;
}

static cap129x_error_t i2c_write_read(uint8_t addr, const uint8_t *tx_data, uint16_t tx_len,
                                     uint8_t *rx_data, uint16_t rx_len)
{
    cap129x_error_t err = i2c_write(addr, (uint8_t*)tx_data, tx_len);
    if (err != CAP129X_OK) return err;
    return i2c_read(addr, rx_data, rx_len);
}

static void i2c_clear_irq(void *instance) { /* HAL manages interrupts */ }

// I2C interface structure
static const cap129x_i2c_interface_t i2c_interface = {
    .write = i2c_write,
    .read = i2c_read,
    .write_read = i2c_write_read,
    .write_reg_byte = i2c_write_reg,
    .read_reg_byte = i2c_read_reg,
    .clear_i2c_irq = i2c_clear_irq,
    .delay_ms = HAL_Delay
};

// =============================================================================
// PRIVATE FUNCTIONS
// =============================================================================

static prox_error_t cap_to_prox_error(cap129x_error_t cap_err)
{
    switch (cap_err) {
        case CAP129X_OK: return PROX_OK;
        case CAP129X_ERROR_I2C: return PROX_ERROR_I2C;
        default: return PROX_ERROR_CONFIG;
    }
}

static prox_error_t configure_for_keyboard(void)
{
    LOG_DEBUG("Setting up CAP1293 registers for keyboard proximity detection...");

    // Configuration optimized for VERY SMALL pad capacitance
    cap129x_config_t config = {
        .sensitivity = 0x20,
        .noise_threshold = 1,                 // Lower noise threshold for small pad
        .gain = CAP129X_GAIN_8X,             // Maximum gain for tiny capacitance
        .averaging = CAP129X_AVG_4_SAMPLES,
        .sample_time = CAP129X_SAMPLE_640US, // Longer sample time for stability
        .cycle_time = CAP129X_CYCLE_35MS,
        .signal_guard_enabled = default_config.signal_guard_enabled,
        .digital_noise_filter = true,
        .analog_noise_filter = true,
        .multiple_touch_blocking = true,
        .rf_noise_filter = true
    };

    LOG_DEBUG("Applying CAP1293 configuration with 8X gain for small pad...");
    cap129x_error_t err = cap129x_configure(&g_sensor.cap_device, &config);
    if (err != CAP129X_OK) {
        LOG_ERROR("Failed to configure CAP1293 device: %d", err);
        return cap_to_prox_error(err);
    }

    // Enable only CS1
    err = cap129x_enable_channels(&g_sensor.cap_device, PROX_ACTIVE_CHANNEL);
    if (err != CAP129X_OK) {
        LOG_ERROR("Failed to enable CS1 channel: %d", err);
        return cap_to_prox_error(err);
    }

    // Configure proximity detection
    err = cap129x_configure_proximity(&g_sensor.cap_device, 0, default_config.signal_guard_enabled);
    if (err != CAP129X_OK) {
        LOG_ERROR("Failed to configure proximity detection: %d", err);
        return cap_to_prox_error(err);
    }

    // Set much lower thresholds for small pad
    LOG_DEBUG("Setting touch threshold to %d counts for small pad...", default_config.active_threshold);
    err = cap129x_set_thresholds(&g_sensor.cap_device, PROX_ACTIVE_CHANNEL, default_config.active_threshold);
    if (err != CAP129X_OK) {
        LOG_ERROR("Failed to set touch threshold: %d", err);
        return cap_to_prox_error(err);
    }

    // Set lower noise threshold
    LOG_DEBUG("Setting noise threshold to %d counts...", config.noise_threshold);
    err = cap129x_set_noise_thresholds(&g_sensor.cap_device, PROX_ACTIVE_CHANNEL, config.noise_threshold);
    if (err != CAP129X_OK) {
        LOG_ERROR("Failed to set noise threshold: %d", err);
        return cap_to_prox_error(err);
    }

    LOG_DEBUG("CAP1293 configuration completed for small pad");
    return PROX_OK;
}

static prox_state_t determine_state(uint16_t delta)
{
    const prox_keyboard_config_t *cfg = &default_config;

    // Apply hysteresis based on current state
    if (g_sensor.current_state == PROX_STATE_IDLE) {
        // Rising thresholds (no hysteresis)
        if (delta >= cfg->typing_threshold) return PROX_STATE_TYPING;
        if (delta >= cfg->active_threshold) return PROX_STATE_ACTIVE;
        if (delta >= cfg->approaching_threshold) return PROX_STATE_APPROACHING;
        return PROX_STATE_IDLE;
    } else {
        // Falling thresholds (with hysteresis)
        if (delta < cfg->approaching_threshold - cfg->hysteresis) return PROX_STATE_IDLE;
        if (delta < cfg->active_threshold - cfg->hysteresis) return PROX_STATE_APPROACHING;
        if (delta < cfg->typing_threshold - cfg->hysteresis) return PROX_STATE_ACTIVE;
        return PROX_STATE_TYPING;
    }
}

static prox_error_t read_delta(void)
{
    uint8_t delta_val;
    cap129x_error_t err = i2c_read_reg(PROX_I2C_ADDRESS, CAP129X_SENSOR_INPUT_1_DELTA_COUNT, &delta_val);
    if (err != CAP129X_OK) return cap_to_prox_error(err);

    g_sensor.raw_delta = delta_val;
    return PROX_OK;
}

// =============================================================================
// PUBLIC API IMPLEMENTATION
// =============================================================================

prox_error_t prox_init(void)
{
    LOG_INFO("Initializing proximity sensor for keyboard application...");

    // Clear sensor structure
    memset(&g_sensor, 0, sizeof(g_sensor));

    // Initialize CAP1293 device
    cap129x_error_t err = cap129x_init(&g_sensor.cap_device, PROX_I2C_ADDRESS,
                                      CAP129X_VARIANT_CAP1293, &i2c_interface);
    if (err != CAP129X_OK) {
        LOG_ERROR("Failed to initialize CAP1293 device: %d", err);
        return cap_to_prox_error(err);
    }

    // Verify device communication
    uint8_t product_id;
    err = i2c_read_reg(PROX_I2C_ADDRESS, CAP129X_PRODUCT_ID, &product_id);
    if (err != CAP129X_OK) {
        LOG_ERROR("Failed to read product ID: %d", err);
        return cap_to_prox_error(err);
    }

    if (product_id != 0x6F) {
        LOG_ERROR("Invalid product ID: 0x%02X (expected 0x6F for CAP1293)", product_id);
        return PROX_ERROR_INIT;
    }

    LOG_INFO("CAP1293 device detected, Product ID: 0x%02X", product_id);

    g_sensor.current_state = PROX_STATE_IDLE;
    g_sensor.last_state = PROX_STATE_IDLE;
    g_sensor.initialized = true;

    prox_error_t prox_err = prox_configure(NULL);
	if (prox_err == PROX_OK) {
		LOG_INFO("Proximity sensor configured successfully");

		prox_err = prox_activate();
		if (prox_err == PROX_OK) {
			LOG_INFO("Proximity sensor activated - ready for keyboard detection");
		}
	}

    LOG_INFO("Proximity sensor initialization completed successfully");
    return PROX_OK;
}

prox_error_t prox_configure(const prox_keyboard_config_t *config)
{
    if (!g_sensor.initialized) {
        LOG_ERROR("Cannot configure - sensor not initialized");
        return PROX_ERROR_NOT_READY;
    }

    LOG_INFO("Configuring proximity sensor for keyboard application...");

    // Use provided config or defaults
    const prox_keyboard_config_t *cfg = config ? config : &default_config;

    LOG_INFO("Configuration parameters:");
    LOG_INFO("  Approaching threshold: %d counts (~5-10cm)", cfg->approaching_threshold);
    LOG_INFO("  Active threshold: %d counts (~2-5cm)", cfg->active_threshold);
    LOG_INFO("  Typing threshold: %d counts (~<2cm)", cfg->typing_threshold);
    LOG_INFO("  Hysteresis: %d counts", cfg->hysteresis);
    LOG_INFO("  Signal guard: %s", cfg->signal_guard_enabled ? "ENABLED" : "DISABLED");

    prox_error_t result = configure_for_keyboard();
    if (result == PROX_OK) {
        LOG_INFO("Proximity sensor configuration completed successfully");
    } else {
        LOG_ERROR("Failed to configure proximity sensor: %s", prox_error_to_string(result));
    }

    return result;
}

prox_error_t prox_activate(void)
{
    if (!g_sensor.initialized) {
        LOG_ERROR("Cannot activate - sensor not initialized");
        return PROX_ERROR_NOT_READY;
    }

    LOG_INFO("Activating proximity sensor...");

    // Perform initial calibration
    LOG_INFO("Performing initial calibration...");
    cap129x_error_t err = cap129x_calibrate_with_sensitivity(&g_sensor.cap_device, PROX_ACTIVE_CHANNEL);
    if (err != CAP129X_OK) {
        LOG_ERROR("Initial calibration failed: %d", err);
        return cap_to_prox_error(err);
    }

    // Read and log calibration values for verification
    uint8_t base_count;
    if (i2c_read_reg(PROX_I2C_ADDRESS, 0x50, &base_count) == CAP129X_OK) {
        LOG_INFO("Calibration successful - Base count: %d", base_count);
        if (base_count < 150) {
        	LOG_WARNING("Base count is low (%d) - trying 4X gain for very large pad", base_count);

			// Try 4X gain for very large pad (0-12.5pF range)
			err = i2c_write_reg(PROX_I2C_ADDRESS, 0x80, 0x02);  // 4X gain
			if (err == CAP129X_OK) {
				HAL_Delay(100);
				err = cap129x_calibrate_with_sensitivity(&g_sensor.cap_device, PROX_ACTIVE_CHANNEL);
				if (err == CAP129X_OK) {
					if (i2c_read_reg(PROX_I2C_ADDRESS, 0x50, &base_count) == CAP129X_OK) {
						LOG_INFO("Recalibration with 4X gain - Base count: %d", base_count);
					}
				}
			}
        } else if (base_count > 250) {
            LOG_WARNING("Base count is high (%d) - may affect sensitivity", base_count);
        }
    }

    // Enable interrupts (optional)
    LOG_DEBUG("Enabling interrupts for CS1 channel...");
    err = cap129x_enable_interrupts(&g_sensor.cap_device, PROX_ACTIVE_CHANNEL);
    if (err != CAP129X_OK) {
        LOG_WARNING("Failed to enable interrupts: %d (continuing without interrupts)", err);
        // Continue without interrupts - not critical for polling mode
    }

    g_sensor.active = true;
    LOG_INFO("Proximity sensor activation completed successfully");
    LOG_INFO("Sensor ready for keyboard proximity detection (5-10cm range)");

    return PROX_OK;
}

void prox_configure_interrupts() {
    // 1. Enable interrupt for CS1
    i2c_write_reg(PROX_I2C_ADDRESS, 0x00, 0x01);  // CS1_INT_EN

    // 2. Set interrupt polarity (if needed)
    uint8_t config2;
    i2c_read_reg(PROX_I2C_ADDRESS, 0x44, &config2);
    config2 |= 0x01;  // Set ALERT_POL bit for active-low
    i2c_write_reg(PROX_I2C_ADDRESS, 0x44, config2);

    // 3. Clear any pending interrupt
    uint8_t status;
    i2c_read_reg(PROX_I2C_ADDRESS, 0x00, &status);
    i2c_write_reg(PROX_I2C_ADDRESS, 0x00, status);
}

prox_state_t prox_update(void)
{
    if (!g_sensor.initialized) return PROX_STATE_IDLE;

    // Read current delta
    if (read_delta() != PROX_OK) {
        return g_sensor.current_state; // Return last known state on error
    }

    // Determine new state
    prox_state_t new_state = determine_state(g_sensor.raw_delta);

    // Apply stability filtering
    if (new_state == g_sensor.current_state) {
        g_sensor.stability_counter++;
    } else {
        g_sensor.stability_counter = 0;
    }

    // Update state if stable
    if (g_sensor.stability_counter >= STABILITY_COUNT) {
        g_sensor.state_changed = (g_sensor.current_state != new_state);
        g_sensor.last_state = g_sensor.current_state;
        g_sensor.current_state = new_state;
    } else {
        g_sensor.state_changed = false;
    }

    return g_sensor.current_state;
}

prox_state_t prox_get_state(void)
{
    return g_sensor.current_state;
}

bool prox_state_changed(void)
{
    return g_sensor.state_changed;
}

uint16_t prox_get_raw_delta(void)
{
    return g_sensor.raw_delta;
}

prox_error_t prox_recalibrate(void)
{
    if (!g_sensor.initialized) return PROX_ERROR_NOT_READY;

    cap129x_error_t err = cap129x_calibrate_with_sensitivity(&g_sensor.cap_device, PROX_ACTIVE_CHANNEL);
    return cap_to_prox_error(err);
}

bool prox_hands_detected(void)
{
    return g_sensor.current_state > PROX_STATE_IDLE;
}

bool prox_typing_detected(void)
{
    return g_sensor.current_state >= PROX_STATE_ACTIVE;
}

prox_state_t prox_get_current_state(void)
{
    return g_sensor.current_state;
}

bool prox_is_active(void)
{
    return g_sensor.active && g_sensor.initialized;
}

void prox_simple_test(void)
{
    static uint32_t last_log_time = 0;
    static uint32_t last_diag_time = 0;
    uint32_t current_time = HAL_GetTick();

    if (current_time - last_diag_time >= 3000) {
		last_diag_time = current_time;
		LOG_DUMP("\n"); // Empty line before diagnostics
		prox_diagnose_calibration_issues();
		LOG_DUMP("\n"); // Empty line after diagnostics
		HAL_Delay(100); // Pause after diagnostics
	}

    // Log every 200ms for real-time feedback
  if (current_time - last_log_time >= 300) {
        last_log_time = current_time;

        // Read current delta
        if (read_delta() == PROX_OK) {
            uint16_t delta = g_sensor.raw_delta;

            // Show delta with visual indicator
            const char* bar = "";
            if (delta >= 50) bar = "████████████";
            else if (delta >= 40) bar = "██████████";
            else if (delta >= 30) bar = "████████";
            else if (delta >= 20) bar = "██████";
            else if (delta >= 10) bar = "████";
            else if (delta >= 5) bar = "██";
            else if (delta >= 1) bar = "█";

            LOG_INFO("Delta: %3d %s", delta, bar);

            // Show thresholds for reference
            if (delta >= 25) {
                LOG_INFO("  >>> TYPING RANGE (25+)");
            } else if (delta >= 15) {
                LOG_INFO("  >>> ACTIVE RANGE (15-24)");
            } else if (delta >= 8) {
                LOG_INFO("  >>> APPROACHING RANGE (8-14)");
            } else {
                LOG_INFO("  >>> IDLE RANGE (0-7)");
            }
        } else {
            LOG_ERROR("Failed to read delta - check I2C connection");
        }
    }
}



// =============================================================================
// UTILITY FUNCTIONS
// =============================================================================

prox_error_t prox_enter_deep_sleep(void)
{
    if (!g_sensor.initialized) return PROX_ERROR_NOT_READY;

    LOG_INFO("Entering Deep Sleep - proximity wake-up DISABLED");

    // Read current Main Control Register (0x00)
    uint8_t main_ctrl;
    cap129x_error_t err = i2c_read_reg(PROX_I2C_ADDRESS, 0x00, &main_ctrl);
    if (err != CAP129X_OK) return cap_to_prox_error(err);

    // Set DSLEEP bit (B4) - this takes priority over other power states
    main_ctrl |= 0x10;  // Set DSLEEP bit
    err = i2c_write_reg(PROX_I2C_ADDRESS, 0x00, main_ctrl);
    if (err != CAP129X_OK) return cap_to_prox_error(err);

    g_sensor.active = false;
    LOG_INFO("Proximity Sensor entered Deep Sleep mode");
    return PROX_OK;
}

prox_error_t prox_enter_standby_mode(void)
{
    if (!g_sensor.initialized) return PROX_ERROR_NOT_READY;

    LOG_INFO("Entering Standby Mode - maintaining active gain/sensitivity for LPM preparation");

    // Configure standby channel (CS1 only)
    cap129x_error_t err = i2c_write_reg(PROX_I2C_ADDRESS, 0x40, 0x01);  // Enable CS1 in standby
    if (err != CAP129X_OK) return cap_to_prox_error(err);

    // Read current active mode threshold to maintain same sensitivity
    uint8_t active_threshold;
    err = i2c_read_reg(PROX_I2C_ADDRESS, 0x30, &active_threshold);
    if (err != CAP129X_OK) {
        active_threshold = 15;  // Default if read fails
    }

    // Set standby threshold to match active mode sensitivity
    err = i2c_write_reg(PROX_I2C_ADDRESS, 0x43, active_threshold);
    if (err != CAP129X_OK) return cap_to_prox_error(err);

    // Read current active mode sampling configuration
    uint8_t active_sampling;
    err = i2c_read_reg(PROX_I2C_ADDRESS, 0x24, &active_sampling);
    if (err != CAP129X_OK) {
        active_sampling = 0x39;  // Default: 4 avg, 1280us sample, 70ms cycle
    }

    // Configure standby sampling to match active mode (maintain same gain/sensitivity)
    err = i2c_write_reg(PROX_I2C_ADDRESS, 0x42, active_sampling);
    if (err != CAP129X_OK) return cap_to_prox_error(err);

    // Enable interrupts for standby wake-up (CS1)
    err = i2c_write_reg(PROX_I2C_ADDRESS, 0x27, 0x01);  // Enable CS1 interrupt
    if (err != CAP129X_OK) return cap_to_prox_error(err);

    // Configure interrupt polarity for active-low (for LPM wake-up)
    uint8_t config2;
    err = i2c_read_reg(PROX_I2C_ADDRESS, 0x44, &config2);
    if (err != CAP129X_OK) return cap_to_prox_error(err);

    config2 |= 0x01;  // Set ALERT_POL bit for active-low interrupt
    err = i2c_write_reg(PROX_I2C_ADDRESS, 0x44, config2);
    if (err != CAP129X_OK) return cap_to_prox_error(err);

    // Clear any pending interrupts
    uint8_t main_status;
    err = i2c_read_reg(PROX_I2C_ADDRESS, 0x00, &main_status);
    if (err != CAP129X_OK) return cap_to_prox_error(err);

    if (main_status & 0x01) {  // If interrupt pending
        err = i2c_write_reg(PROX_I2C_ADDRESS, 0x00, main_status & 0x01);  // Clear INT bit
        if (err != CAP129X_OK) return cap_to_prox_error(err);
    }

    // Read current Main Control Register
    uint8_t main_ctrl;
    err = i2c_read_reg(PROX_I2C_ADDRESS, 0x00, &main_ctrl);
    if (err != CAP129X_OK) return cap_to_prox_error(err);

    // Preserve current gain settings (B7:B6) and clear other power state bits
    main_ctrl &= ~(0x10 | 0x02);  // Clear DSLEEP and COMBO bits
    main_ctrl |= 0x20;            // Set STBY bit (B3)
    err = i2c_write_reg(PROX_I2C_ADDRESS, 0x00, main_ctrl);
    if (err != CAP129X_OK) return cap_to_prox_error(err);

    LOG_INFO("Device entered Standby mode with active gain/sensitivity maintained");
    LOG_INFO("Interrupts enabled for LPM wake-up preparation");

    return err;
}

prox_error_t prox_wake_from_power_state(void)
{
    LOG_INFO("Waking proximity sensor from power state");

    // Clear all power state bits (return to Active mode)
    uint8_t main_ctrl;
    cap129x_error_t err = i2c_read_reg(&g_sensor.cap_device, 0x00, &main_ctrl);
    if (err != CAP129X_OK) return cap_to_prox_error(err);

    main_ctrl &= ~(0x10 | 0x20 | 0x02);  // Clear DSLEEP, STBY, COMBO bits
    err = i2c_write_reg(&g_sensor.cap_device, 0x00, main_ctrl);
    if (err != CAP129X_OK) return cap_to_prox_error(err);

    // Reconfigure for normal operation
    return prox_configure(NULL);
}

const char* prox_state_to_string(prox_state_t state)
{
    switch (state) {
        case PROX_STATE_IDLE: return "IDLE";
        case PROX_STATE_APPROACHING: return "APPROACHING";
        case PROX_STATE_ACTIVE: return "ACTIVE";
        case PROX_STATE_TYPING: return "TYPING";
        default: return "UNKNOWN";
    }
}

const char* prox_error_to_string(prox_error_t error)
{
    switch (error) {
        case PROX_OK: return "OK";
        case PROX_ERROR_INIT: return "INIT_ERROR";
        case PROX_ERROR_CONFIG: return "CONFIG_ERROR";
        case PROX_ERROR_I2C: return "I2C_ERROR";
        case PROX_ERROR_NOT_READY: return "NOT_READY";
        default: return "UNKNOWN_ERROR";
    }
}

static void check_interrupt_status(void)
{
    uint8_t main_ctrl;
    if (i2c_read_reg(PROX_I2C_ADDRESS, 0x00, &main_ctrl) == CAP129X_OK) {
        bool int_pending = (main_ctrl & 0x01) != 0;  // Check INT bit

        uint8_t touch_status = cap129x_read_touches(&g_sensor.cap_device);
        bool gpio_pin_state = HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_9);

	   LOG_INFO("INT bit: %s, Touch Status: 0x%02X, GPIO Pin: %s",
				int_pending ? "SET" : "CLEAR",
				touch_status,
				gpio_pin_state ? "HIGH" : "LOW");

        // Clear interrupt if set
        if (int_pending) {
            cap129x_clear_interrupt(&g_sensor.cap_device);
            LOG_INFO("Interrupt cleared");
        }
    }
}

void prox_diagnose_calibration_issues(void)
{
	LOG_DUMP("\n");
	LOG_INFO("=== PROXIMITY SENSOR DIAGNOSTICS ===");
    HAL_Delay(50);  // Allow log output to complete

    uint8_t general_status, base_count, delta, cal_high, cal_low;

    // Check calibration status
    if (i2c_read_reg(PROX_I2C_ADDRESS, 0x02, &general_status) == CAP129X_OK) {
        LOG_INFO("General Status: 0x%02X", general_status);
        HAL_Delay(25);
        LOG_INFO("  Touch: %s", (general_status & 0x01) ? "YES" : "NO");
        HAL_Delay(25);
        LOG_INFO("  Cal Error: %s", (general_status & 0x10) ? "YES" : "NO");
        HAL_Delay(25);
        LOG_INFO("  ACAL_FAIL: %s", (general_status & 0x20) ? "YES" : "NO");
        HAL_Delay(25);
        LOG_INFO("  BC_OUT: %s", (general_status & 0x40) ? "YES" : "NO");
        HAL_Delay(25);
    }

    check_interrupt_status();
    HAL_Delay(25);

    // Check base count and delta
    if (i2c_read_reg(PROX_I2C_ADDRESS, 0x50, &base_count) == CAP129X_OK) {
        LOG_INFO("Base Count: %d", base_count);
        HAL_Delay(25);

        if (base_count < 50) {
            LOG_WARNING("Base count very low - may indicate capacitance issue");
            HAL_Delay(25);
        } else if (base_count > 250) {
            LOG_WARNING("Base count very high - may cause saturation");
            HAL_Delay(25);
        }
    }

    if (i2c_read_reg(PROX_I2C_ADDRESS, 0x10, &delta) == CAP129X_OK) {
        LOG_INFO("Current Delta: %d", delta);
        HAL_Delay(25);

        if (delta > 200) {
            LOG_WARNING("Delta near saturation - reduce gain or increase threshold");
            HAL_Delay(25);
        }
    }

    // Check noise flags
    uint8_t noise_flags;
    if (i2c_read_reg(PROX_I2C_ADDRESS, 0x0A, &noise_flags) == CAP129X_OK) {
        LOG_INFO("Noise Flags: 0x%02X", noise_flags);
        HAL_Delay(25);
        if (noise_flags != 0) {
            LOG_WARNING("Noise detected - may affect calibration");
            HAL_Delay(25);
        }
    }

    // Check calibration registers
    uint8_t cal_status;
    if (i2c_read_reg(PROX_I2C_ADDRESS, 0x26, &cal_status) == CAP129X_OK) {
        LOG_INFO("Calibration Status: 0x%02X", cal_status);
        HAL_Delay(25);
        if (cal_status & 0x01) {
            LOG_WARNING("CS1 calibration in progress or failed");
            HAL_Delay(25);
        }
    }

    // Check actual calibration values
    if (i2c_read_reg(PROX_I2C_ADDRESS, 0xB1, &cal_high) == CAP129X_OK &&
        i2c_read_reg(PROX_I2C_ADDRESS, 0xB9, &cal_low) == CAP129X_OK) {
        uint16_t cal_value = ((uint16_t)cal_high << 2) | (cal_low & 0x03);
        LOG_INFO("Calibration Value: 0x%03X (%d)", cal_value, cal_value);
        HAL_Delay(25);

        if (cal_value == 0x000) {
            LOG_ERROR("CRITICAL: Calibration at minimum - pad too small or disconnected");
            HAL_Delay(25);
        } else if (cal_value == 0x3FF) {
            LOG_ERROR("CRITICAL: Calibration at maximum - pad too large or shorted");
            HAL_Delay(25);
        } else if (cal_value < 0x100) {
            LOG_WARNING("Low calibration value - consider higher gain");
            HAL_Delay(25);
        } else if (cal_value > 0x300) {
            LOG_WARNING("High calibration value - consider lower gain");
            HAL_Delay(25);
        }
    }

    // Check current gain setting
    uint8_t main_ctrl;
    if (i2c_read_reg(PROX_I2C_ADDRESS, 0x00, &main_ctrl) == CAP129X_OK) {
        uint8_t gain = (main_ctrl >> 6) & 0x03;
        const char* gain_str[] = {"1X", "2X", "4X", "8X"};
        LOG_INFO("Current Gain: %s", gain_str[gain]);
        HAL_Delay(25);
    }

    // Check sensitivity setting
    uint8_t sensitivity;
    if (i2c_read_reg(PROX_I2C_ADDRESS, 0x1F, &sensitivity) == CAP129X_OK) {
        uint8_t delta_sense = (sensitivity >> 4) & 0x07;
        LOG_INFO("Delta Sensitivity: %d (%s)", delta_sense,
                 delta_sense == 0 ? "128x-most sensitive" :
                 delta_sense == 2 ? "32x-default" :
                 delta_sense == 7 ? "1x-least sensitive" : "custom");
        HAL_Delay(25);
    }

    LOG_INFO("=== END DIAGNOSTICS ===");
    LOG_DUMP("\n");
    HAL_Delay(50);
}
