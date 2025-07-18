/**
 * @file haptic_driver.c
 * @brief Memory efficient haptic driver implementation for STM32L0
 * @author K MUMBA
 * @version 2.0
 * @date 2025
 *
 * Optimized for resource-constrained hardware with LRA haptic motors
 * Uses TIM2 for PWM generation on channels 1 and 2
 */

#include "haptic_driver.h"
#include "stm32l0xx_hal.h"
#include "main.h"
#include "logger.h"

// External timer handle from main.c
extern TIM_HandleTypeDef htim2;

static const haptic_segment_t pattern_library[][4] = {
    // HAPTIC_CLICK_LIGHT - Light resonant buzz (EXTENDED)
    {{70, 100}, {0, 20}, {0, 10}, {0, 0}}, // 300ms for better feel

    // HAPTIC_CLICK_MEDIUM - Medium resonant buzz (EXTENDED)
    {{85, 100}, {0, 20}, {0, 0}, {0, 0}}, // 400ms for sustained feel

    // HAPTIC_CLICK_STRONG - Strong resonant buzz (EXTENDED)
    {{95, 80}, {0, 20}, {0, 0}, {0, 0}}, // 500ms for strong feel

    // HAPTIC_DETENT_CLICK - Specific for volume detents
    {{90, 80}, {0, 20}, {0, 10}, {0, 60}}, // Quick click + settle

    // HAPTIC_SLIDE_CONTINUOUS - For smooth sliding
    {{90, 100}, {0, 50}, {50, 80}, {0, 50}}, // Long sustained for sliding
};

// =============================================================================
// PWM PLATFORM INTERFACE FOR STM32L0
// =============================================================================
bool pwm_init(uint8_t channel, uint16_t frequency_hz)
{
    if (channel != 1) {
        LOG_ERROR("Only channel 1 supported, got: %d", channel);
        return false;
    }

    uint32_t timer_clock = HAL_RCC_GetHCLKFreq();
    uint32_t prescaler = 0;
    uint32_t period;

    // Calculate prescaler to keep period within 16-bit range
    do {
        prescaler++;
        period = (timer_clock / (prescaler * frequency_hz)) - 1;
    } while (period > 65535 && prescaler < 65536);

    if (prescaler >= 65536 || period > 65535) {
        LOG_ERROR("Cannot achieve %dHz with 16-bit timer", frequency_hz);
        return false;
    }

    // Configure timer with HAL
    htim2.Init.Period = (uint16_t)period;
    htim2.Init.Prescaler = (uint16_t)(prescaler - 1);
    htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;

    if (HAL_TIM_PWM_Init(&htim2) != HAL_OK) {
        LOG_ERROR("Failed to initialize TIM2 PWM for %dHz", frequency_hz);
        return false;
    }

    // Configure PWM channel with HAL only
    TIM_OC_InitTypeDef sConfigOC = {0};
    sConfigOC.OCMode = TIM_OCMODE_PWM1;
    sConfigOC.Pulse = 0;
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
    // Remove the OCPreload line - we'll set it directly below

    if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK) {
        LOG_ERROR("Failed to configure PWM channel 1");
        return false;
    }

    // Reinitialize GPIO
    HAL_TIM_MspPostInit(&htim2);

    // Set OCxPE bit directly (enable preload for channel 1)
    TIM2->CCMR1 |= TIM_CCMR1_OC1PE;

    // Generate update event to load all preload registers
    TIM2->EGR |= TIM_EGR_UG;

    // Set enable pin LOW initially
    HAL_GPIO_WritePin(HAPTIC_EN_PWM_GPIO_Port, HAPTIC_EN_PWM_Pin, GPIO_PIN_RESET);

    LOG_INFO("PWM initialized: %dHz, Prescaler=%u, Period=%u",
             frequency_hz, (uint16_t)(prescaler-1), (uint16_t)period);
    return true;
}

bool pwm_set_duty_cycle(uint8_t channel, uint8_t duty_percent)
{
    if (channel != 1 || duty_percent > 100) {
        return false;
    }

    uint32_t period = htim2.Init.Period + 1;
    uint32_t pulse = (period * duty_percent) / 100;

    // Ensure pulse fits in 16-bit
    if (pulse > 65535) pulse = 65535;

    // Set the compare value using HAL
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, (uint16_t)pulse);

    return true;
}

bool pwm_enable(uint8_t channel)
{
    if (channel != 1) {
        return false;
    }

    // Enable DRV8601 first
    HAL_GPIO_WritePin(HAPTIC_EN_PWM_GPIO_Port, HAPTIC_EN_PWM_Pin, GPIO_PIN_SET);

    // Start PWM on channel 1
    if (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1) != HAL_OK) {
        LOG_ERROR("Failed to start PWM");
        return false;
    }

    LOG_DEBUG("PWM enabled");
    return true;
}

bool pwm_disable(uint8_t channel)
{
    if (channel != 1) {
        return false;
    }

    // Stop PWM
    HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_1);

    // Set duty to 0
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0);

    // Disable DRV8601
    HAL_GPIO_WritePin(HAPTIC_EN_PWM_GPIO_Port, HAPTIC_EN_PWM_Pin, GPIO_PIN_RESET);

    LOG_DEBUG("PWM disabled");
    return true;
}

// =============================================================================
// HAPTIC DRIVER CORE IMPLEMENTATION
// =============================================================================

bool haptic_init(haptic_driver_t *haptic, uint8_t pwm_channel, uint16_t lra_freq_hz)
{
    if (!haptic) {
        LOG_ERROR("Null haptic driver pointer");
        return false;
    }

    if (pwm_channel == 0 || pwm_channel > 2) {
        LOG_ERROR("Invalid PWM channel: %d", pwm_channel);
        return false;
    }

    // Validate LRA frequency range
    if (lra_freq_hz < 80 || lra_freq_hz > 300) {
        LOG_WARNING("LRA frequency %d Hz outside typical range (80-300Hz)", lra_freq_hz);
    }

    // Initialize driver structure
    memset(haptic, 0, sizeof(haptic_driver_t));
    haptic->pwm_channel = pwm_channel;
    haptic->resonant_freq_hz = lra_freq_hz;
    haptic->pwm_frequency_hz = lra_freq_hz;
    haptic->active = false;
    haptic->current_pattern = HAPTIC_NONE;
    haptic->current_segment = 0;
    haptic->effect_start_time = 0;

    // Initialize PWM for this channel
    if (!pwm_init(pwm_channel, lra_freq_hz)) {
        LOG_ERROR("Failed to initialize PWM for haptic channel %d", pwm_channel);
        return false;
    }

    if (!pwm_set_duty_cycle(pwm_channel, 80)) {
        LOG_ERROR("Failed to set test duty cycle");
        return false;
    }

    if (!pwm_enable(pwm_channel)) {
        LOG_ERROR("Failed to enable PWM for test");
        return false;
    }

    HAL_Delay(10);  // Brief test pulse

    if (!pwm_disable(pwm_channel)) {
        LOG_WARNING("Failed to disable PWM after test");
    }

    LOG_INFO("Haptic driver initialized: Channel %d, LRA %dHz", pwm_channel, lra_freq_hz);
    return true;
}

bool haptic_play_pattern(haptic_driver_t *haptic, haptic_pattern_t pattern)
{
    if (!haptic) {
        LOG_ERROR("Null haptic driver pointer");
        return false;
    }

    if (pattern == HAPTIC_NONE || pattern >= HAPTIC_CUSTOM) {
        LOG_ERROR("Invalid haptic pattern: %d", pattern);
        return false;
    }

    // Stop any current effect
    if (haptic->active) {
        haptic_stop(haptic);
    }

    haptic->current_pattern = pattern;
    haptic->current_segment = 0;
    haptic->active = true;
    haptic->effect_start_time = 0;  // Will be set on first update

    //LOG_DEBUG("Playing haptic pattern %d", pattern);
    return true;
}

bool haptic_play_custom(haptic_driver_t *haptic, const haptic_custom_pattern_t *pattern)
{
    if (!haptic || !pattern) {
        LOG_ERROR("Null pointer in haptic_play_custom");
        return false;
    }

    if (pattern->segment_count == 0 || pattern->segment_count > MAX_HAPTIC_SEGMENTS) {
        LOG_ERROR("Invalid segment count: %d", pattern->segment_count);
        return false;
    }

    // Validate pattern segments
    for (uint8_t i = 0; i < pattern->segment_count; i++) {
        if (pattern->segments[i].intensity > 100) {
            LOG_WARNING("Segment %d intensity %d%% clamped to 100%%",
                       i, pattern->segments[i].intensity);
        }
        if (pattern->segments[i].duration_ms == 0) {
            LOG_WARNING("Segment %d has zero duration", i);
        }
    }

    // Stop any current effect
    if (haptic->active) {
        haptic_stop(haptic);
    }

    haptic->custom_pattern = *pattern;
    haptic->current_pattern = HAPTIC_CUSTOM;
    haptic->current_segment = 0;
    haptic->active = true;
    haptic->effect_start_time = 0;

    LOG_DEBUG("Playing custom haptic pattern (%d segments)", pattern->segment_count);
    return true;
}

bool haptic_stop(haptic_driver_t *haptic)
{
    if (!haptic) {
        return false;
    }

    haptic->active = false;
    haptic->current_pattern = HAPTIC_NONE;
    haptic->current_segment = 0;
    haptic->effect_start_time = 0;

    // Stop PWM and disable DRV8601
    TIM2->CCR1 = 0;  // PWM = 0%
    HAL_GPIO_WritePin(HAPTIC_EN_PWM_GPIO_Port, HAPTIC_EN_PWM_Pin, GPIO_PIN_RESET);

    //LOG_DEBUG("Haptic stopped");
    return true;
}

bool haptic_update(haptic_driver_t *haptic, uint32_t current_time_ms)
{
    if (!haptic || !haptic->active) {
        return true;
    }

    // Initialize timing and enable on first call
    if (haptic->effect_start_time == 0) {
        haptic->effect_start_time = current_time_ms;
        // Enable DRV8601 for entire pattern duration
        HAL_GPIO_WritePin(HAPTIC_EN_PWM_GPIO_Port, HAPTIC_EN_PWM_Pin, GPIO_PIN_SET);
        //LOG_DEBUG("LRA pattern started - resonant frequency sustained");
    }

    uint32_t elapsed_ms = current_time_ms - haptic->effect_start_time;

    const haptic_segment_t *segments;
    uint8_t max_segments;

    if (haptic->current_pattern == HAPTIC_CUSTOM) {
        segments = haptic->custom_pattern.segments;
        max_segments = haptic->custom_pattern.segment_count;
    } else {
        segments = pattern_library[haptic->current_pattern - 1];
        max_segments = 4;
    }

    // Find current segment
    uint32_t segment_start = 0;
    for (uint8_t i = 0; i < max_segments; i++) {
        uint16_t segment_duration = segments[i].duration_ms;

        if (segment_duration == 0) {
            haptic_stop(haptic);
            return true;
        }

        uint32_t segment_end = segment_start + segment_duration;

        if (elapsed_ms >= segment_start && elapsed_ms < segment_end) {
            // We're in this segment - set amplitude via duty cycle
            uint8_t intensity = segments[i].intensity;

            // Set PWM duty cycle (resonant frequency continues)
            uint32_t period = TIM2->ARR + 1;
            uint32_t compare_value = (period * intensity) / 100;
            TIM2->CCR1 = compare_value; //xxx

            return true;
        }

        segment_start = segment_end;
    }

    // Pattern complete
    haptic_stop(haptic);
    return true;
}

bool haptic_is_active(haptic_driver_t *haptic)
{
    return haptic ? haptic->active : false;
}

bool haptic_set_intensity(haptic_driver_t *haptic, uint8_t intensity_percent)
{
    if (!haptic) {
        return false;
    }

    if (intensity_percent > 100) {
        intensity_percent = 100;
    }

    if (intensity_percent == 0) {
        return pwm_disable(haptic->pwm_channel);
    }

    if (!pwm_set_duty_cycle(haptic->pwm_channel, intensity_percent)) {
        return false;
    }

    return pwm_enable(haptic->pwm_channel);
}

// =============================================================================
// HELPER FUNCTIONS
// =============================================================================
void haptic_test_all_patterns(haptic_driver_t *haptic)
{
    if (!haptic) {
        LOG_ERROR("Null haptic driver");
        return;
    }

    LOG_INFO("=== HAPTIC PATTERN TEST SEQUENCE ===");
    LOG_INFO("Testing all patterns with 2-second intervals...");

    // Array of pattern names for logging
    const char* pattern_names[] = {
        "CLICK_LIGHT",
        "CLICK_MEDIUM",
        "CLICK_STRONG",
        "BUZZ_SHORT",
        "BUZZ_LONG",
        "DOUBLE_CLICK",
        "PULSE_FADE"
    };

    // Test each pattern
    for (uint8_t pattern = HAPTIC_CLICK_LIGHT; pattern <= HAPTIC_SLIDE_CONTINUOUS; pattern++) {
        LOG_INFO("Playing: %s", pattern_names[pattern - 1]);

        // Play the pattern
        haptic_play_pattern(haptic, (haptic_pattern_t)pattern);

        // Wait for pattern to complete + extra time
        uint32_t start_time = HAL_GetTick();
        while (haptic_is_active(haptic)) {
            haptic_update(haptic, HAL_GetTick());
            HAL_Delay(10);  // Small delay to prevent tight loop
        }

        uint32_t pattern_duration = HAL_GetTick() - start_time;
        LOG_INFO("Pattern completed in %lu ms", pattern_duration);

        // 2-second rest between patterns
        LOG_INFO("Resting for 2 seconds...");
        HAL_Delay(2000);
    }

    LOG_INFO("=== PATTERN TEST COMPLETE ===");
}


bool haptic_create_custom_pattern(haptic_custom_pattern_t *pattern,
                                  uint8_t segment_count,
                                  const uint8_t intensities[],
                                  const uint16_t durations_ms[])
{
    if (!pattern || !intensities || !durations_ms) {
        LOG_ERROR("Null pointer in haptic_create_custom_pattern");
        return false;
    }

    if (segment_count == 0 || segment_count > MAX_HAPTIC_SEGMENTS) {
        LOG_ERROR("Invalid segment count: %d", segment_count);
        return false;
    }

    pattern->segment_count = segment_count;

    for (uint8_t i = 0; i < segment_count; i++) {
        pattern->segments[i].intensity = (intensities[i] > 100) ? 100 : intensities[i];
        pattern->segments[i].duration_ms = durations_ms[i];
    }

    // Clear unused segments
    for (uint8_t i = segment_count; i < MAX_HAPTIC_SEGMENTS; i++) {
        pattern->segments[i].intensity = 0;
        pattern->segments[i].duration_ms = 0;
    }

    LOG_DEBUG("Created custom pattern with %d segments", segment_count);
    return true;
}

bool haptic_test_lra_frequency(haptic_driver_t *haptic, uint16_t test_freq_hz, uint16_t duration_ms)
{
    if (!haptic) {
        return false;
    }

    LOG_INFO("Testing LRA at %d Hz for %d ms", test_freq_hz, duration_ms);

    // Save current frequency
    uint16_t original_freq = haptic->pwm_frequency_hz;

    // Reconfigure for test frequency
    if (!pwm_init(haptic->pwm_channel, test_freq_hz)) {
        LOG_ERROR("Failed to set test frequency");
        return false;
    }

    haptic->pwm_frequency_hz = test_freq_hz;

    // Run test pattern
    if (!pwm_set_duty_cycle(haptic->pwm_channel, 60)) {
        LOG_ERROR("Failed to set test duty cycle");
        return false;
    }

    if (!pwm_enable(haptic->pwm_channel)) {
        LOG_ERROR("Failed to enable PWM for test");
        return false;
    }

    HAL_Delay(duration_ms);

    pwm_disable(haptic->pwm_channel);

    // Restore original frequency
    if (!pwm_init(haptic->pwm_channel, original_freq)) {
        LOG_ERROR("Failed to restore original frequency");
        return false;
    }

    haptic->pwm_frequency_hz = original_freq;

    LOG_INFO("LRA frequency test completed");
    return true;
}

void haptic_get_status(haptic_driver_t *haptic, char *status_buffer, size_t buffer_size)
{
    if (!haptic || !status_buffer || buffer_size == 0) {
        return;
    }

    snprintf(status_buffer, buffer_size,
             "Haptic Status: Ch%d, %dHz, %s, Pattern=%d, Seg=%d",
             haptic->pwm_channel,
             haptic->pwm_frequency_hz,
             haptic->active ? "ACTIVE" : "IDLE",
             haptic->current_pattern,
             haptic->current_segment);
}
