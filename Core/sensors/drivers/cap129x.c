/**
 * @file cap129x.c
 * @brief Updated implementation of CAP1293/CAP1296 capacitive touch controller driver
 * @version 2.0
 */

#include "cap129x.h"
#include <string.h>
#include "logger.h"

// =============================================================================
// PRIVATE HELPER FUNCTIONS
// =============================================================================

/**
 * @brief Get register address for channel-specific registers
 */
static uint8_t get_channel_register(uint8_t base_reg, uint8_t channel)
{
    return base_reg + channel;
}

/**
 * @brief Write register using device I2C interface
 */
static cap129x_error_t write_register(cap129x_t *dev, uint8_t reg, uint8_t value)
{
    if (!dev || !dev->i2c_if || !dev->i2c_if->write_reg_byte) {
        return CAP129X_ERROR_PARAM;
    }

    return dev->i2c_if->write_reg_byte(dev->i2c_addr, reg, value);
}

/**
 * @brief Read register using device I2C interface
 */
static cap129x_error_t read_register(cap129x_t *dev, uint8_t reg, uint8_t *value)
{
    if (!dev || !dev->i2c_if || !dev->i2c_if->read_reg_byte || !value) {
        return CAP129X_ERROR_PARAM;
    }

    return dev->i2c_if->read_reg_byte(dev->i2c_addr, reg, value);
}

/**
 * @brief Validate channel number for device variant
 */
static bool is_valid_channel(cap129x_t *dev, uint8_t channel)
{
    return channel < cap129x_get_max_channels(dev->variant);
}

/**
 * @brief Wait for calibration to complete
 */
static cap129x_error_t wait_for_calibration(cap129x_t *dev, uint8_t channel_mask)
{
    uint8_t cal_status;
    uint8_t timeout = 100; // 250ms timeout with 10ms delays

    do
    {
        cap129x_error_t err = read_register(dev, CAP129X_CALIBRATION_ACTIVATE, &cal_status);
        if (err != CAP129X_OK) {
            return err;
        }

        if ((cal_status & channel_mask) == 0) {
            return CAP129X_OK; // Calibration complete
        }

        if (dev->i2c_if->delay_ms) {
            dev->i2c_if->delay_ms(10);
        }

        timeout--;
    } while (timeout > 0);

    return CAP129X_ERROR_TIMEOUT;
}

static cap129x_error_t cap129x_set_calibration_sensitivity(cap129x_t *dev, uint8_t channel, uint8_t sensitivity_gain)
{
    if (!dev || !dev->initialized) {
        return CAP129X_ERROR_PARAM;
    }

    uint8_t max_channels = cap129x_get_max_channels(dev->variant);
    if (channel >= max_channels) {
        return CAP129X_ERROR_PARAM;
    }

    // Determine which register to use based on channel
    uint8_t reg_addr;
    uint8_t bit_position;

    if (channel < 4) {
        reg_addr = 0x80; // Calibration Sensitivity Config 1
        bit_position = channel * 2;
    } else {
        reg_addr = 0x81; // Calibration Sensitivity Config 2 (CAP1296 only)
        bit_position = (channel - 4) * 2;
    }

    // Read current register value
    uint8_t reg_value;
    cap129x_error_t err = read_register(dev, reg_addr, &reg_value);
    if (err != CAP129X_OK) {
        return err;
    }

    // Clear the bits for this channel and set new value
    uint8_t mask = ~(0x03 << bit_position);
    reg_value = (reg_value & mask) | ((sensitivity_gain & 0x03) << bit_position);

    return write_register(dev, reg_addr, reg_value);
}

/**
 * @brief Configure signal guard for specific channels based on device variant
 */
static cap129x_error_t cap129x_configure_signal_guard(cap129x_t *dev, uint8_t active_channels, uint8_t guard_channels)
{
    if (!dev || !dev->initialized) {
        return CAP129X_ERROR_PARAM;
    }

    uint8_t max_channels = cap129x_get_max_channels(dev->variant);
    uint8_t valid_mask = (1 << max_channels) - 1;

    // Limit to valid channels
    active_channels &= valid_mask;
    guard_channels &= valid_mask;

    // For signal guard configuration, we need to enable signal guard for the active channels
    // This will automatically make the specified guard channels act as guards

    // Configure Signal Guard Enable Register (0x29)
    cap129x_error_t err = write_register(dev, 0x29, active_channels);
    if (err != CAP129X_OK) {
        return err;
    }

    // Store the configuration in device structure
    dev->config.signal_guard_enabled = (active_channels != 0);

    return CAP129X_OK;
}
// =============================================================================
// PUBLIC API IMPLEMENTATION
// =============================================================================

cap129x_error_t cap129x_init(cap129x_t *dev, uint8_t i2c_addr, cap129x_variant_t variant,
                             const cap129x_i2c_interface_t *i2c_if)
{
    if (!dev || !i2c_if) {
        return CAP129X_ERROR_PARAM;
    }

    // Validate required interface functions
    if (!i2c_if->write_reg_byte || !i2c_if->read_reg_byte) {
        return CAP129X_ERROR_PARAM;
    }

    // Initialize structure
    memset(dev, 0, sizeof(cap129x_t));
    dev->i2c_addr = i2c_addr;
    dev->variant = variant;
    dev->i2c_if = i2c_if;
    dev->power_state = CAP129X_POWER_ACTIVE;
    dev->current_page = 0xFF; // Invalid page initially

    // Set default configuration
    dev->config.sensitivity = 0x40;
    dev->config.noise_threshold = 0x20;
    dev->config.gain = CAP129X_GAIN_1X;
    dev->config.averaging = CAP129X_AVG_1_SAMPLE;
    dev->config.sample_time = CAP129X_SAMPLE_1280US;
    dev->config.cycle_time = CAP129X_CYCLE_35MS;
    dev->config.signal_guard_enabled = false;
    dev->config.digital_noise_filter = true;
    dev->config.analog_noise_filter = true;
    dev->config.multiple_touch_blocking = false;
    dev->config.rf_noise_filter = false;

    // Verify device presence and type
    uint8_t product_id;
    cap129x_error_t err = read_register(dev, CAP129X_PRODUCT_ID, &product_id);
    if (err != CAP129X_OK) {
        return err;
    }

    // Check product ID matches variant
    if ((variant == CAP129X_VARIANT_CAP1293 && product_id != 0x6F) ||
        (variant == CAP129X_VARIANT_CAP1296 && product_id != 0x69)) {
        return CAP129X_ERROR_DEVICE;
    }

    dev->initialized = true;
    return CAP129X_OK;
}

cap129x_error_t cap129x_configure(cap129x_t *dev, const cap129x_config_t *config)
{
    if (!dev || !dev->initialized) {
        return CAP129X_ERROR_PARAM;
    }

    if (config != NULL) {
        dev->config = *config;
    }

    // Configure main control register with gain
    uint8_t main_ctrl = (dev->config.gain << 6);
    cap129x_error_t err = write_register(dev, CAP129X_MAIN_CONTROL, main_ctrl);
    if (err != CAP129X_OK) {
        return err;
    }

    // Configure main configuration register
    uint8_t config_reg = 0;
    if (!dev->config.digital_noise_filter) {
        config_reg |= CAP129X_CONFIG_DIS_DIG_NOISE;
    }
    if (!dev->config.analog_noise_filter) {
        config_reg |= CAP129X_CONFIG_DIS_ANA_NOISE;
    }
    if (dev->config.multiple_touch_blocking) {
        config_reg |= CAP129X_CONFIG_MTP_EN;
    }

    err = write_register(dev, CAP129X_CONFIGURATION, config_reg);
    if (err != CAP129X_OK) {
        return err;
    }

    // Configure Configuration2 register
    uint8_t config2_reg = 0;
    if (dev->config.signal_guard_enabled) {
        config2_reg |= CAP129X_CONFIG2_SIG_GUARD_EN;
    }
    if (dev->config.rf_noise_filter) {
        config2_reg |= CAP129X_CONFIG2_SHOW_RF_NOISE;
    } else {
        config2_reg |= CAP129X_CONFIG2_DIS_RF_NOISE;
    }

    err = write_register(dev, CAP129X_CONFIGURATION2, config2_reg);
    if (err != CAP129X_OK) {
        return err;
    }

    // Configure averaging and sampling
    uint8_t avg_config = (dev->config.averaging << 4) |
                         (dev->config.sample_time << 2) |
                         dev->config.cycle_time;

    return write_register(dev, CAP129X_AVERAGING_SAMPLING, avg_config);
}

cap129x_error_t cap129x_reset(cap129x_t *dev)
{
    if (!dev || !dev->initialized) {
        return CAP129X_ERROR_PARAM;
    }

    // Perform software reset
    uint8_t reset_cmd = 0x80;
    cap129x_error_t err = write_register(dev, CAP129X_MAIN_CONTROL, reset_cmd);
    if (err != CAP129X_OK) {
        return err;
    }

    // Wait for reset to complete
    uint8_t timeout = 10;
    uint8_t status;
    do {
        err = read_register(dev, CAP129X_GENERAL_STATUS, &status);
        if (err != CAP129X_OK) {
            return err;
        }

        if (!(status & CAP129X_STATUS_RESET)) {
            break; // Reset complete
        }

        if (dev->i2c_if->delay_ms) {
            dev->i2c_if->delay_ms(10);
        }

        timeout--;
    } while (timeout > 0);

    if (timeout == 0) {
        return CAP129X_ERROR_TIMEOUT;
    }

    // Reset internal state
    dev->calibration_valid = false;
    dev->power_state = CAP129X_POWER_ACTIVE;
    dev->enabled_channels = 0;
    dev->touch_status = 0;
    dev->current_page = 0xFF;

    return CAP129X_OK;
}

cap129x_error_t cap129x_enable_channels(cap129x_t *dev, uint8_t channel_mask)
{
    if (!dev || !dev->initialized) {
        return CAP129X_ERROR_PARAM;
    }

    // Limit channels based on variant
    uint8_t max_channels = cap129x_get_max_channels(dev->variant);
    uint8_t valid_mask = (1 << max_channels) - 1;
    channel_mask &= valid_mask;

    dev->enabled_channels = channel_mask;

    return write_register(dev, CAP129X_SENSOR_INPUT_ENABLE, channel_mask);
}

cap129x_error_t cap129x_set_thresholds(cap129x_t *dev, uint8_t channel_mask, uint8_t threshold)
{
    if (!dev || !dev->initialized) {
        return CAP129X_ERROR_PARAM;
    }

    for (uint8_t i = 0; i < 6; i++) {
        if ((channel_mask & (1 << i)) && is_valid_channel(dev, i)) {
            uint8_t reg_addr = get_channel_register(CAP129X_SENSOR_INPUT_1_THRESHOLD, i);
            cap129x_error_t err = write_register(dev, reg_addr, threshold);
            if (err != CAP129X_OK) {
                return err;
            }
        }
    }

    dev->config.sensitivity = threshold;
    return CAP129X_OK;
}

cap129x_error_t cap129x_set_noise_thresholds(cap129x_t *dev, uint8_t channel_mask, uint8_t noise_threshold)
{
    if (!dev || !dev->initialized) {
        return CAP129X_ERROR_PARAM;
    }

    for (uint8_t i = 0; i < 6; i++) {
        if ((channel_mask & (1 << i)) && is_valid_channel(dev, i)) {
            uint8_t reg_addr = get_channel_register(CAP129X_SENSOR_INPUT_1_NOISE_THRESHOLD, i);
            cap129x_error_t err = write_register(dev, reg_addr, noise_threshold);
            if (err != CAP129X_OK) {
                return err;
            }
        }
    }

    dev->config.noise_threshold = noise_threshold;
    return CAP129X_OK;
}



cap129x_error_t cap129x_calibrate(cap129x_t *dev)
{
    if (!dev || !dev->initialized) {
        return CAP129X_ERROR_PARAM;
    }

    return cap129x_calibrate_channels(dev, dev->enabled_channels);
}

/**
 * @brief Enhanced calibration function with proper sensitivity configuration
 */
cap129x_error_t cap129x_calibrate_with_sensitivity(cap129x_t *dev, uint8_t channel_mask)
{
    if (!dev || !dev->initialized) {
        return CAP129X_ERROR_PARAM;
    }

    uint8_t max_channels = cap129x_get_max_channels(dev->variant);
    uint8_t valid_mask = (1 << max_channels) - 1;
    channel_mask &= valid_mask;
    channel_mask &= dev->enabled_channels; // Only calibrate enabled channels

    // Step 1: Configure calibration sensitivity for proximity detection
    // Set 2x gain (01b) for 0-25pF range - good for proximity detection
    for (uint8_t i = 0; i < max_channels; i++) {
        if (channel_mask & (1 << i)) {
            cap129x_error_t err = cap129x_set_calibration_sensitivity(dev, i, 0x02); // 2x gain
            if (err != CAP129X_OK) {
                return err;
            }
        }
    }

    // Step 2: Temporarily reduce gain for calibration to prevent saturation
    uint8_t original_main_ctrl;
    cap129x_error_t err = read_register(dev, CAP129X_MAIN_CONTROL, &original_main_ctrl);
    if (err != CAP129X_OK) {
        return err;
    }

    // Set lower gain (2X instead of 8X) during calibration
    uint8_t cal_main_ctrl = (original_main_ctrl & ~CAP129X_MAIN_CTRL_GAIN_MASK) | (CAP129X_GAIN_2X << 6);
    err = write_register(dev, CAP129X_MAIN_CONTROL, cal_main_ctrl);
    if (err != CAP129X_OK) {
        return err;
    }

    // Step 3: Clear any pending noise flags that could prevent calibration
    uint8_t noise_flags;
    err = read_register(dev, CAP129X_NOISE_FLAG_STATUS, &noise_flags);
    if (err == CAP129X_OK && noise_flags != 0) {
        // Wait for noise to settle
        if (dev->i2c_if->delay_ms) {
            dev->i2c_if->delay_ms(50);
        }
    }

    // Step 4: Force calibration of specified channels
    err = write_register(dev, CAP129X_CALIBRATION_ACTIVATE, channel_mask);
    if (err != CAP129X_OK) {
        goto restore_gain;
    }

    // Step 5: Wait for calibration with extended timeout
    uint8_t cal_status;
    uint8_t timeout = 200; // Extended timeout (5 seconds with 25ms delays)

    do {
        err = read_register(dev, CAP129X_CALIBRATION_ACTIVATE, &cal_status);
        if (err != CAP129X_OK) {
            goto restore_gain;
        }

        if ((cal_status & channel_mask) == 0) {
            // Calibration complete - check for errors
            uint8_t general_status;
            err = read_register(dev, CAP129X_GENERAL_STATUS, &general_status);
            if (err == CAP129X_OK) {
                if (general_status & CAP129X_STATUS_ACAL_FAIL) {
                    err = CAP129X_ERROR_CALIBRATION;
                    goto restore_gain;
                }
            }

            // Check actual calibration values for each channel
            for (uint8_t i = 0; i < max_channels; i++) {
                if (channel_mask & (1 << i)) {
                    uint8_t cal_high, cal_low = 0;
                    err = read_register(dev, 0xB1 + i, &cal_high); // Calibration register
                    if (err == CAP129X_OK) {
                        // Read LSB register based on device variant
                        if (i < 4) {
                            err = read_register(dev, 0xB9, &cal_low); // LSB register 1
                        } else if (dev->variant == CAP129X_VARIANT_CAP1296) {
                            err = read_register(dev, 0xBA, &cal_low); // LSB register 2 (CAP1296 only)
                        }

                        if (err == CAP129X_OK) {
                            uint16_t cal_value;
                            if (i < 4) {
                                cal_value = ((uint16_t)cal_high << 2) | ((cal_low >> (i * 2)) & 0x03);
                            } else {
                                cal_value = ((uint16_t)cal_high << 2) | ((cal_low >> ((i - 4) * 2)) & 0x03);
                            }

                            if (cal_value == 0x000 || cal_value == 0x3FF) {
                                err = CAP129X_ERROR_CALIBRATION;
                                goto restore_gain;
                            }
                        }
                    }
                }
            }

            break; // Calibration successful
        }

        if (dev->i2c_if->delay_ms) {
            dev->i2c_if->delay_ms(25);
        }

        timeout--;
    } while (timeout > 0);

    if (timeout == 0) {
        err = CAP129X_ERROR_TIMEOUT;
    } else {
        dev->calibration_valid = true;
        err = CAP129X_OK;
    }

restore_gain:
    // Step 6: Restore original gain setting
    cap129x_error_t restore_err = write_register(dev, CAP129X_MAIN_CONTROL, original_main_ctrl);
    if (restore_err != CAP129X_OK) {
        return restore_err;
    }

    return err;
}

/**
 * @brief Configure proximity detection with proper channel setup
 */
cap129x_error_t cap129x_configure_proximity(cap129x_t *dev, uint8_t active_channel, bool enable_guard)
{
    if (!dev || !dev->initialized) {
        return CAP129X_ERROR_PARAM;
    }

    uint8_t max_channels = cap129x_get_max_channels(dev->variant);
    if (active_channel >= max_channels) {
        return CAP129X_ERROR_PARAM;
    }

    // Step 1: Enable only the active channel
    uint8_t active_mask = (1 << active_channel);
    cap129x_error_t err = cap129x_enable_channels(dev, active_mask);
    if (err != CAP129X_OK) {
        return err;
    }

    // Step 2: Configure signal guard properly
    if (enable_guard) {
        // Determine guard channel based on variant
        uint8_t guard_channel;
        if (dev->variant == CAP129X_VARIANT_CAP1293) {
            guard_channel = 1; // CS2 for CAP1293
        } else {
            guard_channel = 2; // CS3 for CAP1296
        }

        // Enable guard for the active channel
        err = cap129x_configure_signal_guard(dev,
                                           active_mask,
                                           (1 << guard_channel));
        if (err != CAP129X_OK) {
            return err;
        }
    }

    return CAP129X_OK;
}

cap129x_error_t cap129x_calibrate_channels(cap129x_t *dev, uint8_t channel_mask)
{
    if (!dev || !dev->initialized) {
        return CAP129X_ERROR_PARAM;
    }

    // Limit to valid channels AND only enabled channels
    uint8_t max_channels = cap129x_get_max_channels(dev->variant);
    uint8_t valid_mask = (1 << max_channels) - 1;
    channel_mask &= valid_mask;

    // IMPORTANT: Only calibrate enabled channels
    channel_mask &= dev->enabled_channels;  // This should be 0x01 (only CS1)

    LOG_INFO("Calibrating channels: 0x%02X", channel_mask);

    // Force calibration of specified channels
    cap129x_error_t err = write_register(dev, CAP129X_CALIBRATION_ACTIVATE, channel_mask);
    if (err != CAP129X_OK) {
        return err;
    }

    // Wait for calibration to complete
    err = wait_for_calibration(dev, channel_mask);
    if (err == CAP129X_OK) {
        dev->calibration_valid = true;
    }

    return err;
}

uint8_t cap129x_read_touches(cap129x_t *dev)
{
    if (!dev || !dev->initialized) {
        return 0;
    }

    uint8_t touch_status = 0;
    cap129x_error_t err = read_register(dev, CAP129X_SENSOR_INPUT_STATUS, &touch_status);
    if (err != CAP129X_OK) {
        return 0;
    }

    // Mask to enabled channels only
    dev->touch_status = touch_status & dev->enabled_channels;
    return dev->touch_status;
}

bool cap129x_is_channel_touched(cap129x_t *dev, uint8_t channel)
{
    if (!dev || !dev->initialized || !is_valid_channel(dev, channel)) {
        return false;
    }

    uint8_t touch_status = cap129x_read_touches(dev);
    return (touch_status & (1 << channel)) != 0;
}

cap129x_error_t cap129x_read_deltas(cap129x_t *dev, uint16_t deltas[6])
{
    if (!dev || !dev->initialized || !deltas) {
        return CAP129X_ERROR_PARAM;
    }

    uint8_t max_channels = cap129x_get_max_channels(dev->variant);

    for (uint8_t i = 0; i < max_channels; i++) {
        uint8_t reg_addr = get_channel_register(CAP129X_SENSOR_INPUT_1_DELTA_COUNT, i);
        uint8_t delta_val;
        cap129x_error_t err = read_register(dev, reg_addr, &delta_val);
        if (err != CAP129X_OK) {
            return err;
        }
        deltas[i] = delta_val;
        dev->raw_deltas[i] = delta_val;
    }

    // Clear unused channels
    for (uint8_t i = max_channels; i < 6; i++) {
        deltas[i] = 0;
        dev->raw_deltas[i] = 0;
    }

    return CAP129X_OK;
}

cap129x_error_t cap129x_read_base_counts(cap129x_t *dev, uint16_t base_counts[6])
{
    if (!dev || !dev->initialized || !base_counts) {
        return CAP129X_ERROR_PARAM;
    }

    uint8_t max_channels = cap129x_get_max_channels(dev->variant);

    for (uint8_t i = 0; i < max_channels; i++) {
        uint8_t reg_addr = get_channel_register(CAP129X_SENSOR_INPUT_1_BASE_COUNT, i);
        uint8_t base_val;
        cap129x_error_t err = read_register(dev, reg_addr, &base_val);
        if (err != CAP129X_OK) {
            return err;
        }
        base_counts[i] = base_val;
        dev->base_counts[i] = base_val;
    }

    // Clear unused channels
    for (uint8_t i = max_channels; i < 6; i++) {
        base_counts[i] = 0;
        dev->base_counts[i] = 0;
    }

    return CAP129X_OK;
}

cap129x_error_t cap129x_get_status(cap129x_t *dev, cap129x_status_t *status)
{
    if (!dev || !dev->initialized || !status) {
        return CAP129X_ERROR_PARAM;
    }

    uint8_t general_status;
    cap129x_error_t err = read_register(dev, CAP129X_GENERAL_STATUS, &general_status);
    if (err != CAP129X_OK) {
        return err;
    }

    uint8_t noise_flags;
    err = read_register(dev, CAP129X_NOISE_FLAG_STATUS, &noise_flags);
    if (err != CAP129X_OK) {
        return err;
    }

    status->touch_detected = (general_status & CAP129X_STATUS_TOUCH) != 0;
    status->multiple_touch = (general_status & CAP129X_STATUS_MTP) != 0;
    status->calibration_error = (general_status & CAP129X_STATUS_ACAL_FAIL) != 0;
    status->base_count_out_of_limit = (general_status & CAP129X_STATUS_BC_OUT) != 0;
    status->power_led_on = (general_status & CAP129X_STATUS_LED) != 0;
    status->noise_flags = noise_flags;
    status->raw_status = general_status;

    return CAP129X_OK;
}

cap129x_error_t cap129x_set_power_state(cap129x_t *dev, cap129x_power_state_t state)
{
    if (!dev || !dev->initialized) {
        return CAP129X_ERROR_PARAM;
    }

    uint8_t main_ctrl;
    cap129x_error_t err = read_register(dev, CAP129X_MAIN_CONTROL, &main_ctrl);
    if (err != CAP129X_OK) {
        return err;
    }

    // Clear power state bits
    main_ctrl &= ~(CAP129X_MAIN_CTRL_DSLEEP | CAP129X_MAIN_CTRL_STBY | CAP129X_MAIN_CTRL_COMBO);

    switch (state) {
        case CAP129X_POWER_ACTIVE:
            // No additional bits needed
            break;
        case CAP129X_POWER_STANDBY:
            main_ctrl |= CAP129X_MAIN_CTRL_STBY;
            break;
        case CAP129X_POWER_COMBO:
            main_ctrl |= CAP129X_MAIN_CTRL_COMBO;
            break;
        case CAP129X_POWER_DEEP_SLEEP:
            main_ctrl |= CAP129X_MAIN_CTRL_DSLEEP;
            break;
    }

    err = write_register(dev, CAP129X_MAIN_CONTROL, main_ctrl);
    if (err != CAP129X_OK) {
        return err;
    }

    dev->power_state = state;
    return CAP129X_OK;
}

cap129x_error_t cap129x_enable_interrupts(cap129x_t *dev, uint8_t channel_mask)
{
    if (!dev || !dev->initialized) {
        return CAP129X_ERROR_PARAM;
    }

    // Limit to valid channels
    uint8_t max_channels = cap129x_get_max_channels(dev->variant);
    uint8_t valid_mask = (1 << max_channels) - 1;
    channel_mask &= valid_mask;

    return write_register(dev, CAP129X_INTERRUPT_ENABLE, channel_mask);
}

cap129x_error_t cap129x_clear_interrupt(cap129x_t *dev)
{
    if (!dev || !dev->initialized) {
        return CAP129X_ERROR_PARAM;
    }

    uint8_t main_ctrl;
    cap129x_error_t err = read_register(dev, CAP129X_MAIN_CONTROL, &main_ctrl);
    if (err != CAP129X_OK) {
        return err;
    }

    // Clear INT bit
    main_ctrl &= ~CAP129X_MAIN_CTRL_INT;

    return write_register(dev, CAP129X_MAIN_CONTROL, main_ctrl);
}

bool cap129x_is_interrupt_pending(cap129x_t *dev)
{
    if (!dev || !dev->initialized) {
        return false;
    }

    uint8_t main_ctrl;
    cap129x_error_t err = read_register(dev, CAP129X_MAIN_CONTROL, &main_ctrl);
    if (err != CAP129X_OK) {
        return false;
    }

    return (main_ctrl & CAP129X_MAIN_CTRL_INT) != 0;
}

cap129x_error_t cap129x_read_device_info(cap129x_t *dev, uint8_t *product_id,
                                         uint8_t *manufacturer_id, uint8_t *revision)
{
    if (!dev || !dev->initialized) {
        return CAP129X_ERROR_PARAM;
    }

    if (product_id) {
        cap129x_error_t err = read_register(dev, CAP129X_PRODUCT_ID, product_id);
        if (err != CAP129X_OK) return err;
    }

    if (manufacturer_id) {
        cap129x_error_t err = read_register(dev, CAP129X_MANUFACTURER_ID, manufacturer_id);
        if (err != CAP129X_OK) return err;
    }

    if (revision) {
        cap129x_error_t err = read_register(dev, CAP129X_REVISION, revision);
        if (err != CAP129X_OK) return err;
    }

    return CAP129X_OK;
}

// =============================================================================
// ADVANCED CONFIGURATION FUNCTIONS
// =============================================================================

cap129x_error_t cap129x_set_gain(cap129x_t *dev, cap129x_gain_t gain)
{
    if (!dev || !dev->initialized) {
        return CAP129X_ERROR_PARAM;
    }

    uint8_t main_ctrl;
    cap129x_error_t err = read_register(dev, CAP129X_MAIN_CONTROL, &main_ctrl);
    if (err != CAP129X_OK) {
        return err;
    }

    // Clear gain bits and set new gain
    main_ctrl = (main_ctrl & ~CAP129X_MAIN_CTRL_GAIN_MASK) | (gain << 6);

    err = write_register(dev, CAP129X_MAIN_CONTROL, main_ctrl);
    if (err != CAP129X_OK) {
        return err;
    }

    dev->config.gain = gain;
    return CAP129X_OK;
}

cap129x_error_t cap129x_set_averaging(cap129x_t *dev, cap129x_averaging_t avg,
                                      cap129x_sample_time_t sample_time, cap129x_cycle_time_t cycle_time)
{
    if (!dev || !dev->initialized) {
        return CAP129X_ERROR_PARAM;
    }

    uint8_t avg_config = (avg << 4) | (sample_time << 2) | cycle_time;

    cap129x_error_t err = write_register(dev, CAP129X_AVERAGING_SAMPLING, avg_config);
    if (err != CAP129X_OK) {
        return err;
    }

    dev->config.averaging = avg;
    dev->config.sample_time = sample_time;
    dev->config.cycle_time = cycle_time;
    return CAP129X_OK;
}

cap129x_error_t cap129x_enable_signal_guard(cap129x_t *dev, bool enable)
{
    if (!dev || !dev->initialized) {
        return CAP129X_ERROR_PARAM;
    }

    uint8_t config2;
    cap129x_error_t err = read_register(dev, CAP129X_CONFIGURATION2, &config2);
    if (err != CAP129X_OK) {
        return err;
    }

    if (enable) {
        config2 |= CAP129X_CONFIG2_SIG_GUARD_EN;
    } else {
        config2 &= ~CAP129X_CONFIG2_SIG_GUARD_EN;
    }

    err = write_register(dev, CAP129X_CONFIGURATION2, config2);
    if (err != CAP129X_OK) {
        return err;
    }

    dev->config.signal_guard_enabled = enable;
    return CAP129X_OK;
}

cap129x_error_t cap129x_enable_multiple_touch_blocking(cap129x_t *dev, bool enable)
{
    if (!dev || !dev->initialized) {
        return CAP129X_ERROR_PARAM;
    }

    uint8_t config;
    cap129x_error_t err = read_register(dev, CAP129X_CONFIGURATION, &config);
    if (err != CAP129X_OK) {
        return err;
    }

    if (enable) {
        config |= CAP129X_CONFIG_MTP_EN;
    } else {
        config &= ~CAP129X_CONFIG_MTP_EN;
    }

    err = write_register(dev, CAP129X_CONFIGURATION, config);
    if (err != CAP129X_OK) {
        return err;
    }

    dev->config.multiple_touch_blocking = enable;
    return CAP129X_OK;
}

cap129x_error_t cap129x_set_multiple_touch_pattern(cap129x_t *dev, uint8_t pattern)
{
    if (!dev || !dev->initialized) {
        return CAP129X_ERROR_PARAM;
    }

    // Set the multiple touch pattern
    cap129x_error_t err = write_register(dev, CAP129X_MULTIPLE_TOUCH_PATTERN, pattern);
    if (err != CAP129X_OK) {
        return err;
    }

    // Configure multiple touch pattern settings
    uint8_t mtp_config = 0x80; // Enable MTP detection
    return write_register(dev, CAP129X_MULTIPLE_TOUCH_PATTERN_CONFIG, mtp_config);
}

cap129x_error_t cap129x_enable_repeat_rate(cap129x_t *dev, uint8_t channel_mask)
{
    if (!dev || !dev->initialized) {
        return CAP129X_ERROR_PARAM;
    }

    // Limit to valid channels
    uint8_t max_channels = cap129x_get_max_channels(dev->variant);
    uint8_t valid_mask = (1 << max_channels) - 1;
    channel_mask &= valid_mask;

    // Enable repeat rate for specified channels
    cap129x_error_t err = write_register(dev, CAP129X_REPEAT_RATE_ENABLE, channel_mask);
    if (err != CAP129X_OK) {
        return err;
    }

    // Enable repeat rate functionality in main config
    uint8_t config;
    err = read_register(dev, CAP129X_CONFIGURATION, &config);
    if (err != CAP129X_OK) {
        return err;
    }

    config |= CAP129X_CONFIG_RPT_EN;
    return write_register(dev, CAP129X_CONFIGURATION, config);
}

cap129x_error_t cap129x_set_power_button(cap129x_t *dev, uint8_t channel, bool enable)
{
    if (!dev || !dev->initialized || !is_valid_channel(dev, channel)) {
        return CAP129X_ERROR_PARAM;
    }

    uint8_t power_btn = 0;
    if (enable) {
        power_btn = (1 << channel);
    }

    cap129x_error_t err = write_register(dev, CAP129X_POWER_BUTTON, power_btn);
    if (err != CAP129X_OK) {
        return err;
    }

    // Configure power button timing if enabled
    if (enable) {
        uint8_t power_config = 0x22; // Default power button configuration
        return write_register(dev, CAP129X_POWER_BUTTON_CONFIG, power_config);
    }

    return CAP129X_OK;
}

cap129x_error_t cap129x_configure_standby(cap129x_t *dev, uint8_t standby_channels,
                                          uint8_t sensitivity, uint8_t threshold)
{
    if (!dev || !dev->initialized) {
        return CAP129X_ERROR_PARAM;
    }

    // Limit to valid channels
    uint8_t max_channels = cap129x_get_max_channels(dev->variant);
    uint8_t valid_mask = (1 << max_channels) - 1;
    standby_channels &= valid_mask;

    // Configure which channels are active in standby
    cap129x_error_t err = write_register(dev, CAP129X_STANDBY_CHANNEL, standby_channels);
    if (err != CAP129X_OK) {
        return err;
    }

    // Set standby sensitivity
    err = write_register(dev, CAP129X_STANDBY_SENSITIVITY, sensitivity);
    if (err != CAP129X_OK) {
        return err;
    }

    // Set standby threshold
    err = write_register(dev, CAP129X_STANDBY_THRESHOLD, threshold);
    if (err != CAP129X_OK) {
        return err;
    }

    // Configure standby timing (conservative settings for low power)
    uint8_t standby_config = (CAP129X_AVG_1_SAMPLE << 4) |
                             (CAP129X_SAMPLE_1280US << 2) |
                             CAP129X_CYCLE_140MS;
    return write_register(dev, CAP129X_STANDBY_CONFIG, standby_config);
}

// =============================================================================
// UTILITY FUNCTIONS
// =============================================================================

uint8_t cap129x_get_max_channels(cap129x_variant_t variant)
{
    switch (variant) {
        case CAP129X_VARIANT_CAP1293:
            return 3;
        case CAP129X_VARIANT_CAP1296:
            return 6;
        default:
            return 0;
    }
}

bool cap129x_is_valid_channel(cap129x_variant_t variant, uint8_t channel)
{
    return channel < cap129x_get_max_channels(variant);
}

