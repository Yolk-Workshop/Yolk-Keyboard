#include "auto_switch.h"
#include "kb_ble_api.h"
#include "usbd_core.h"
#include "usb_device.h"

extern UART_HandleTypeDef hlpuart1;
extern USBD_HandleTypeDef hUsbDeviceFS;
extern volatile uint8_t report_ready_flag;
extern volatile bool g_usb_suspended;

mode_switch_state_t switch_state = MODE_SWITCH_IDLE;
uint32_t switch_start_time = 0;
volatile bool mode_switch_pending = false;

// Enhanced state tracking variables
static uint8_t vbus_debounce_count = 0;
static bool last_vbus_state = false;
static uint32_t last_vbus_change = 0;
static uint8_t switch_retry_count = 0;
static uint32_t last_usb_activity = 0;

#define VBUS_DEBOUNCE_MS 100
#define VBUS_DEBOUNCE_REQUIRED 3
#define MAX_SWITCH_RETRIES 3
#define USB_ACTIVITY_TIMEOUT_MS 5000

static void switch_connection_mode(connection_mode_t new_mode);
static bool attempt_usb_enumeration(uint32_t timeout_ms);
static bool init_ble_mode(void);
static bool init_usb_mode(void);

/* ============================================================================
 * Detection Functions
 * ============================================================================ */

static bool is_vbus_stable(void) {
    bool current_vbus = (VBUS_DETECT_GPIO_Port->IDR & VBUS_DETECT_Pin);
    uint32_t current_time = HAL_GetTick();

    // VBUS state changed - reset debounce
    if (current_vbus != last_vbus_state) {
        last_vbus_state = current_vbus;
        last_vbus_change = current_time;
        vbus_debounce_count = 0;
        return false;
    }

    // Same state - check if stable long enough
    if ((current_time - last_vbus_change) >= VBUS_DEBOUNCE_MS) {
        vbus_debounce_count++;
        if (vbus_debounce_count >= VBUS_DEBOUNCE_REQUIRED) {
            return true; // Stable
        }
    }

    return false;
}

static bool is_usb_host_active(void) {
    if (g_connection_mode != CONNECTION_USB) return false;

    // Check USB activity indicators
    uint8_t device_addr = USB->DADDR & 0x7F;
    bool frame_locked = (USB->FNR & USB_FNR_LCK) != 0;
    bool device_enabled = (USB->DADDR & USB_DADDR_EF) != 0;

    if (device_addr > 0 && frame_locked && device_enabled) {
        last_usb_activity = HAL_GetTick();
        return true;
    }

    // Check for activity timeout
    if ((HAL_GetTick() - last_usb_activity) > USB_ACTIVITY_TIMEOUT_MS) {
        LOG_WARNING("USB host activity timeout");
        return false;
    }

    return (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED);
}

/* ============================================================================
 * Mode Shutdown Functions
 * ============================================================================ */

static void shutdown_ble_mode(void) {
    LOG_INFO("Shutting down BLE mode...");

    // Enhanced BLE shutdown with timeout
    if (ble_is_connected()) {
        LOG_DEBUG("Disconnecting BLE...");
        ble_disconnect();

        uint32_t disconnect_start = HAL_GetTick();
        while (ble_is_connected() && (HAL_GetTick() - disconnect_start) < 500) {
            HAL_Delay(10);
            WDG_Refresh();
        }

        if (ble_is_connected()) {
            LOG_WARNING("BLE disconnect timeout - forcing shutdown");
        }
    }

    // Hardware reset with error checking
    if (BT_RESET_GPIO_Port && BT_RESET_Pin) {
        BT_RESET_GPIO_Port->BRR = BT_RESET_Pin;
        UART_MODE_SW_GPIO_Port->BRR = UART_MODE_SW_Pin;
        HAL_Delay(10); // Ensure reset is held
    }

    // Safe UART deinit
    if (hlpuart1.Instance != NULL) {
        HAL_UART_MspDeInit(&hlpuart1);
    }

    // Use existing ble_deinit() with error handling
    ble_deinit();

    // Clear BLE state
    ble_conn_flag = false;
    memset(&g_bm70, 0, sizeof(g_bm70));

    LOG_INFO("BLE mode shutdown complete");
}

static void shutdown_usb_mode(void) {
    LOG_INFO("Shutting down USB mode...");

    // Enhanced USB shutdown
    if (hUsbDeviceFS.pData != NULL) {
        USBD_DeInit(&hUsbDeviceFS);

        // Wait for USB to fully deinitialize
        HAL_Delay(50);
    }

    // Disable USB with proper sequence
    NVIC_DisableIRQ(USB_IRQn);
    __HAL_RCC_USB_CLK_DISABLE();

    // Clear USB state
    g_usb_suspended = false;

    LOG_INFO("USB mode shutdown complete");
}

/* ============================================================================
 * Mode Initialization Functions
 * ============================================================================ */

/**
 * @brief Initialize connection mode based on VBUS detection and USB enumeration
 * @note Call this early in System_Init_Sequence(), before other USB/BLE init
 * @retval connection_mode_t The determined initial connection mode
 */
connection_mode_t auto_switch_init(void) {
    LOG_INFO("Initializing connection mode detection...");

    // Initialize switch state
    switch_state = MODE_SWITCH_IDLE;
    switch_start_time = 0;
    mode_switch_pending = false;

    // Reset tracking variables
    vbus_debounce_count = 0;
    last_vbus_state = false;
    last_vbus_change = 0;
    switch_retry_count = 0;
    last_usb_activity = 0;

    // Check VBUS status first
    bool usb_power_detected = (VBUS_DETECT_GPIO_Port->IDR & VBUS_DETECT_Pin);

    if (!usb_power_detected) {
        // No USB power - go straight to BLE mode
        LOG_INFO("No USB power detected - initializing BLE mode");
        g_connection_mode = CONNECTION_BLE;
        kb_state.connection_mode = CONNECTION_BLE;
        kb_state.output_mode = OUTPUT_BLE;
        return CONNECTION_BLE;
    }

    // USB power detected - test for real USB host vs charger
    LOG_INFO("USB power detected - testing for USB host enumeration");

    if (attempt_usb_enumeration(3000)) {  // 3 second timeout
        // Real USB host detected
        LOG_INFO("USB host enumeration successful - using USB mode");
        g_connection_mode = CONNECTION_USB;
        kb_state.connection_mode = CONNECTION_USB;
        kb_state.output_mode = OUTPUT_USB;
        last_usb_activity = HAL_GetTick();
        init_usb_mode();
        return CONNECTION_USB;
    } else {
        // Just a charger - use BLE mode
        LOG_INFO("USB charger detected (no enumeration) - using BLE mode");
        shutdown_usb_mode();
        if (init_ble_mode()) {
            g_connection_mode = CONNECTION_BLE;
            kb_state.connection_mode = CONNECTION_BLE;
            kb_state.output_mode = OUTPUT_BLE;
        }
        return CONNECTION_BLE;
    }
}

static bool init_ble_mode(void) {
    LOG_INFO("Initializing BLE mode...");

    // Initialize LPUART1 with error checking
    UART_MODE_SW_GPIO_Port->BSRR = UART_MODE_SW_Pin;

    HAL_Delay(50); // UART stabilization

    // Initialize BLE stack with timeout
    uint32_t ble_init_start = HAL_GetTick();
    initBluetooth();

    if ((HAL_GetTick() - ble_init_start) > 2000) {
        LOG_ERROR("BLE initialization timeout");
        return false;
    }

    LOG_INFO("BLE mode initialization complete");
    return true;
}

static bool init_usb_mode(void) {
    LOG_INFO("Initializing USB mode...");

    // Re-enable USB with proper sequence
    __HAL_RCC_USB_CLK_ENABLE();
    HAL_Delay(10);

    // Initialize USB device with error checking
    MX_USB_DEVICE_Init();

    HAL_Delay(100);
    last_usb_activity = HAL_GetTick(); // Reset activity timer

    LOG_INFO("USB mode initialization complete");
    return true;
}

/* ============================================================================
 *  Enumeration with Better Detection
 * ============================================================================ */

static bool attempt_usb_enumeration(uint32_t timeout_ms) {
    LOG_INFO("Attempting USB enumeration...");

    if (!init_usb_mode()) {
        return false;
    }

    uint32_t start_time = HAL_GetTick();
    uint16_t last_frame = 0;
    uint8_t frame_changes = 0;

    while ((HAL_GetTick() - start_time) < timeout_ms) {
        // Primary check: Device address assigned
        uint8_t device_addr = USB->DADDR & 0x7F;
        if (device_addr > 0) {
            LOG_INFO("USB enumeration successful - address %d", device_addr);
            return true;
        }

        // Secondary check: SOF frame progression
        uint32_t fnr = USB->FNR;
        bool locked = (fnr & USB_FNR_LCK) != 0;
        uint16_t current_frame = fnr & 0x7FF;

        if (locked && current_frame != last_frame) {
            frame_changes++;
            last_frame = current_frame;

            if (frame_changes >= 5) { // Multiple frame increments
                LOG_INFO("USB host detected via frame progression");
                return true;
            }
        }

        // Tertiary check: USB device state advancement
        if (hUsbDeviceFS.dev_state >= USBD_STATE_ADDRESSED) {
            LOG_INFO("USB enumeration: Device addressed");
            return true;
        }

        WDG_Refresh();
        HAL_Delay(25); // More frequent checking
    }

    LOG_INFO("USB enumeration timeout - likely charger");
    return false;
}

/* ============================================================================
 * Mode Switching with Retry Logic
 * ============================================================================ */

static void switch_connection_mode(connection_mode_t new_mode) {
    if (g_connection_mode == new_mode || switch_state == MODE_SWITCH_IN_PROGRESS) {
        return;
    }

    LOG_INFO("Mode switch: %s -> %s (attempt %d)",
             g_connection_mode == CONNECTION_BLE ? "BLE" : "USB",
             new_mode == CONNECTION_BLE ? "BLE" : "USB",
             switch_retry_count + 1);

    switch_state = MODE_SWITCH_IN_PROGRESS;
    switch_start_time = HAL_GetTick();

    // Critical: Record activity and ensure we're in active power state
    PM_RecordActivity();
    if (current_pm_state != PM_STATE_ACTIVE) {
        LOG_INFO("Forcing PM to active state for mode switch");
        PM_EnterState(PM_STATE_ACTIVE);
    }

    bool switch_success = false;

    // Shutdown current mode
    if (g_connection_mode == CONNECTION_BLE) {
        shutdown_ble_mode();
    } else {
        shutdown_usb_mode();
    }

    // Initialize new mode with error handling
    if (new_mode == CONNECTION_USB) {
        if (attempt_usb_enumeration(2000)) {
            g_connection_mode = CONNECTION_USB;
            kb_state.connection_mode = CONNECTION_USB;
            kb_state.output_mode = OUTPUT_USB;
            switch_success = true;
            LOG_INFO("USB mode switch successful");
        } else {
            // Fallback to BLE if USB enumeration fails
            LOG_INFO("USB enumeration failed - falling back to BLE");
            if (init_ble_mode()) {
                g_connection_mode = CONNECTION_BLE;
                kb_state.connection_mode = CONNECTION_BLE;
                kb_state.output_mode = OUTPUT_BLE;
                switch_success = true;
            }
        }
    } else {
        // BLE mode
        if (init_ble_mode()) {
            g_connection_mode = CONNECTION_BLE;
            kb_state.connection_mode = CONNECTION_BLE;
            kb_state.output_mode = OUTPUT_BLE;
            switch_success = true;
            LOG_INFO("BLE mode switch successful");
        }
    }

    if (switch_success) {
        switch_state = MODE_SWITCH_COMPLETE;
        switch_retry_count = 0;

        // Update power management with new connection mode
        PM_SetConnectionMode(g_connection_mode);

        // Clear reports
        memset(&kb_state.boot_report, 0, sizeof(kb_state.boot_report));
        memset(&kb_state.consumer_report, 0, sizeof(kb_state.consumer_report));
        report_ready_flag = 0;

        LOG_INFO("Mode switch completed successfully");
    } else {
        LOG_ERROR("Mode switch failed");
        switch_state = MODE_SWITCH_IDLE;

        // Retry logic
        if (switch_retry_count < MAX_SWITCH_RETRIES) {
            switch_retry_count++;
            LOG_INFO("Will retry mode switch (%d/%d)", switch_retry_count, MAX_SWITCH_RETRIES);
        } else {
            LOG_ERROR("Max switch retries exceeded - staying in current mode");
            switch_retry_count = 0;
        }
    }
}

void check_vbus_and_switch_mode(void) {
    static uint32_t last_vbus_check = 0;
    uint32_t current_time = HAL_GetTick();

    // Check every 50ms for better responsiveness
    if (current_time - last_vbus_check < 50) {
        return;
    }
    last_vbus_check = current_time;

    if (switch_state == MODE_SWITCH_IN_PROGRESS || current_pm_state != PM_STATE_ACTIVE) {
        return;
    }

    // Only switch if VBUS is stable
    if (!is_vbus_stable()) {
        return;
    }

    bool usb_power_active = (VBUS_DETECT_GPIO_Port->IDR & VBUS_DETECT_Pin);
    connection_mode_t desired_mode = usb_power_active ? CONNECTION_USB : CONNECTION_BLE;

    if (g_connection_mode == CONNECTION_USB && usb_power_active) {
        if (!is_usb_host_active() || USB_IsHostSuspended()) {
            // Don't switch to BLE just because USB is suspended - that's normal
            if (!is_usb_host_active()) {
                LOG_INFO("USB host inactive - switching to BLE");
                desired_mode = CONNECTION_BLE;
            } else {
                // USB host is just suspended, don't switch
                return;
            }
        }
    }

    // Switch if needed
    if (g_connection_mode != desired_mode) {
        switch_connection_mode(desired_mode);
    }
}

void check_connection(void) {
    uint32_t current_time = HAL_GetTick();

    if (mode_switch_pending) {
		mode_switch_pending = false;
		LOG_INFO("Processing mode switch from LPM VBUS change");
		// Force immediate VBUS check when we're active
		if (current_pm_state == PM_STATE_ACTIVE) {
			check_vbus_and_switch_mode();
		}
	}

    if (switch_state == MODE_SWITCH_IN_PROGRESS) {
        if ((current_time - switch_start_time) > 5000) { // Increased timeout
            LOG_ERROR("Mode switch timeout - attempting recovery");
            switch_state = MODE_SWITCH_IDLE;

            PM_RecordActivity();

            if (g_connection_mode == CONNECTION_BLE) {
                if (!init_ble_mode()) {
                    LOG_ERROR("BLE recovery failed");
                }
            } else {
                if (!init_usb_mode()) {
                    LOG_ERROR("USB recovery failed");
                }
            }
        }
        return;
    }

    // Reset switch state after completion
    if (switch_state == MODE_SWITCH_COMPLETE) {
        switch_state = MODE_SWITCH_IDLE;
    }

    // Don't check VBUS if we're in low power mode - let PM handle wake-up first
    if (current_pm_state == PM_STATE_ACTIVE) {
        check_vbus_and_switch_mode();
    }
}
