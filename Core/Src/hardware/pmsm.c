/**
 * @file    pmsm.c
 * @brief   Power Management State Machine Implementation with STOP Mode
 * @author  Yolk Workshop
 * @version 6.1
 * @date    2025
 */

#include "pmsm.h"
#include "logger.h"
#include "watchdog.h"
#include "usbd_core.h"
#include "kb_ble_api.h"
#include "proximity_sensor.h"
#include "keyboard_bms.h"

extern bm70_handle_t g_bm70;
extern volatile uint8_t ble_conn_flag;
extern PCD_HandleTypeDef hpcd_USB_FS;
extern keyboard_bms_t g_bms;

// Constants for battery check and IWDG feeding
#define BATTERY_CHECK_PERIOD 45000      // Check battery every minute
#define IWDG_FEED_PERIOD_MS  1500       // Feed IWDG every 1.5 seconds (safety margin for 4s timeout)
#define LSI_CLOCK_FREQ       40000      // LSI frequency (typical) - matches watchdog.c

// Global variables
volatile uint32_t last_activity_time = 0;
volatile pm_state_t current_pm_state = PM_STATE_ACTIVE;
volatile connection_mode_t g_connection_mode = CONNECTION_USB;

volatile usb_pm_state_t usb_pm_state = USB_PM_ACTIVE;
volatile bool usb_remote_wakeup_enabled = false;
volatile uint32_t usb_suspend_time = 0;
static volatile uint32_t usb_line_state_stable_time = 0;

static volatile bool lpm_flag = false;
static volatile bool lpm_backlight_off = false;
static volatile bool lpm_backlight_restore = false;
static volatile bool usb_wakeup_pending = false;

// Debugging flag for power management events
#ifdef DEBUG_POWER
volatile uint8_t dbg_pm_events = 0;
#endif

// External variables and functions
extern volatile uint8_t scan_flag;
extern volatile uint8_t startup_complete;
extern void resetRows(void);
extern keyboard_state_t kb_state;
extern USBD_HandleTypeDef hUsbDeviceFS;
extern volatile uint8_t usb_suspend_flag;
extern bm70_handle_t g_bm70;
extern effect_state_t g_effect;
extern uint8_t pmsm_mode;

// External row/column definitions from kb_driver.c
extern const uint16_t row_pins[KEY_ROWS];
extern GPIO_TypeDef *const row_ports[KEY_ROWS];
extern GPIO_TypeDef *const col_ports[KEY_COLS];
extern const uint16_t col_pins[KEY_COLS];

static uint8_t USB_GetLineState(void);
static bool USB_ValidateConnection(void);
static void PM_EnterStopMode(void);

// Function to configure LPTIM for IWDG feeding in STOP mode
static void PM_ConfigureLPTIM(void) {
    // Enable LPTIM clock
    RCC->APB1ENR |= RCC_APB1ENR_LPTIM1EN;

    // Configure LPTIM to use LSI clock source
    RCC->CCIPR = (RCC->CCIPR & ~RCC_CCIPR_LPTIM1SEL) | (0x01 << RCC_CCIPR_LPTIM1SEL_Pos);

    // Enable LSI if not already enabled
    if (!(RCC->CSR & RCC_CSR_LSION)) {
        RCC->CSR |= RCC_CSR_LSION;
        // Wait for LSI to be ready
        while (!(RCC->CSR & RCC_CSR_LSIRDY));
    }

    // Configure LPTIM
    LPTIM1->CFGR = 0;  // Reset configuration
    LPTIM1->CFGR |= LPTIM_CFGR_PRESC_2 | LPTIM_CFGR_PRESC_1 | LPTIM_CFGR_PRESC_0; // Prescaler /128

    // Enable LPTIM
    LPTIM1->CR |= LPTIM_CR_ENABLE;

    // Configure interrupt
    NVIC_SetPriority(LPTIM1_IRQn, 1);
    NVIC_EnableIRQ(LPTIM1_IRQn);
}

// Modified EXTI row functions
static void EXTI_Rows_Init(void) {
    // Enable GPIO clocks and SYSCFG
    RCC->IOPENR |= RCC_IOPENR_GPIODEN;  // All rows are on GPIOD

    // Enable SYSCFG clock for EXTI configuration
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;

    // Clear all EXTI configurations first
    SYSCFG->EXTICR[0] = 0;
    SYSCFG->EXTICR[1] = 0;

    // Configure EXTI lines for each row:
    SYSCFG->EXTICR[0] |= SYSCFG_EXTICR1_EXTI1_PD | SYSCFG_EXTICR1_EXTI2_PD | SYSCFG_EXTICR1_EXTI3_PD;
    SYSCFG->EXTICR[1] |= SYSCFG_EXTICR2_EXTI4_PD | SYSCFG_EXTICR2_EXTI5_PD | SYSCFG_EXTICR2_EXTI6_PD;
}

static inline void EXTI_Rows_Enable(void) {
    const uint32_t mask = 0x007E;  // Lines 1-6 (binary: 0111 1110)

    // Configure falling edge trigger for keyboard matrix
    EXTI->FTSR |= mask;
    EXTI->RTSR &= ~mask;

    // Clear pending flags
    EXTI->PR = mask;

    // Enable interrupt mask
    EXTI->IMR |= mask;

    // Enable NVIC interrupts
    NVIC_EnableIRQ(EXTI0_1_IRQn);    // For EXTI1 (R0)
    NVIC_SetPriority(EXTI0_1_IRQn, 0);
    NVIC_EnableIRQ(EXTI2_3_IRQn);    // For EXTI2-3 (R1-R2)
    NVIC_SetPriority(EXTI2_3_IRQn, 0);
    NVIC_EnableIRQ(EXTI4_15_IRQn);   // For EXTI4-6 (R3-R5)
    NVIC_SetPriority(EXTI4_15_IRQn, 0);
}

static inline void EXTI_Rows_Disable(void) {
    const uint32_t mask = 0x007E;  // Lines 1-6

    // Disable interrupt mask
    EXTI->IMR &= ~mask;

    // Clear pending flags
    EXTI->PR = mask;

    // Disable NVIC interrupts
    NVIC_DisableIRQ(EXTI0_1_IRQn);
    NVIC_DisableIRQ(EXTI2_3_IRQn);
    NVIC_DisableIRQ(EXTI4_15_IRQn);
}

/**
 * @brief Initialize the power management system
 * @retval None
 */
void PM_Init(void) {
    // Record initial time
    last_activity_time = HAL_GetTick();
    current_pm_state = PM_STATE_ACTIVE;

    // Initialize USB power management state
    usb_pm_state = USB_PM_ACTIVE;
    usb_remote_wakeup_enabled = true; // Enable remote wake-up by default
    usb_suspend_time = 0;

    g_effect.config.lpm_backlight_off = false;
    g_effect.config.lpm_backlight_restore = false;
    pmsm_mode = 0;

    // Initialize EXTI for column detection
    EXTI_Rows_Init();

    // Initialize LPTIM for IWDG feeding in STOP mode
    PM_ConfigureLPTIM();

}

/**
 * @brief Enter STOP mode with IWDG feeding support
 * @retval None
 */
static void PM_EnterStopMode(void) {
    // Handle USB suspension properly
    if (g_connection_mode == CONNECTION_USB) {
        // Check if USB is already suspended by host
        if (hpcd_USB_FS.Instance->CNTR & USB_CNTR_FSUSP) {
            LOG_INFO("USB already suspended by host");
        } else {
            // Gracefully stop USB before entering STOP mode
            USBD_Stop(&hUsbDeviceFS);
            // Set suspend mode for USB peripheral
            hpcd_USB_FS.Instance->CNTR |= USB_CNTR_FSUSP;
            hpcd_USB_FS.Instance->CNTR |= USB_CNTR_LPMODE;
        }
    }

    if(g_effect.config.lpm_backlight_off == false){
        Effects_EnterLPM(g_connection_mode == CONNECTION_USB);
        g_effect.config.lpm_backlight_off = true;
        prox_enter_standby_mode();
        touch_haptic_enter_lpm();

        uint32_t primask = __get_PRIMASK();
        __disable_irq();

        // Enhanced USB handling for STOP mode
        if (g_connection_mode == CONNECTION_USB) {
            hpcd_USB_FS.Instance->CNTR |= USB_CNTR_FSUSP;
            hpcd_USB_FS.Instance->CNTR |= USB_CNTR_LPMODE;
        }

        // Configure STOPWUCK to use HSI16 for faster wakeup
        RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_STOPWUCK) | RCC_CFGR_STOPWUCK;

        // Configure wake-up from STOP mode
        PM_ConfigureKeyEXTI(true);

        NVIC->ICPR[0] = 0xFFFFFFFF;
        EXTI->PR = 0xFFFFFFFF;

        // Clear LPUART flags and flush RX buffer
        LPUART1->ICR = USART_ICR_WUCF | USART_ICR_IDLECF | USART_ICR_ORECF |
                       USART_ICR_NECF | USART_ICR_FECF | USART_ICR_PECF;

        // Read and discard any pending LPUART data
        while (LPUART1->ISR & USART_ISR_RXNE) {
            volatile uint8_t dummy = LPUART1->RDR;
            (void)dummy;
        }

        // Calculate timer period for IWDG feeding (LSI/128)
        uint32_t lptim_period = (LSI_CLOCK_FREQ / 128) * IWDG_FEED_PERIOD_MS / 1000;
        if (lptim_period > 0xFFFF) lptim_period = 0xFFFF;

        // Start LPTIM for periodic IWDG feeding
        LPTIM1->ICR = LPTIM_ICR_ARRMCF;
        LPTIM1->IER |= LPTIM_IER_ARRMIE;
        LPTIM1->ARR = lptim_period;
        LPTIM1->CR |= LPTIM_CR_CNTSTRT;

        // Stop TIM3 (scanning timer)
        TIM3->CR1 &= ~TIM_CR1_CEN;

        // Disable systick interrupt during STOP
        SysTick->CTRL &= ~SysTick_CTRL_TICKINT_Msk;
        __set_PRIMASK(primask);
    }

    // Enter STOP mode with regulator in main mode
    PWR->CR = (PWR->CR & ~PWR_CR_LPSDSR) | PWR_CR_CWUF;
    SCB->SCR |= SCB_SCR_SLEEPDEEP_Msk;
    __DSB();
    __WFI();

    // Execution resumes here after wake-up
    SCB->SCR &= ~SCB_SCR_SLEEPDEEP_Msk;

    // Re-enable systick
    if(lpm_backlight_off == false) SysTick->CTRL |= SysTick_CTRL_TICKINT_Msk;
}

/**
 * @brief Handle state transitions
 * @param new_state The state to enter
 * @retval None
 */
void PM_EnterState(pm_state_t new_state) {
    if (new_state == current_pm_state) {
        return;
    }

    if (new_state == PM_STATE_ACTIVE) {
        if (current_pm_state == PM_STATE_STOP) {
        	pmsm_mode = 0; // Active mode
        }
        current_pm_state = PM_STATE_ACTIVE;
    }
    else if (new_state == PM_STATE_STOP) {
        current_pm_state = PM_STATE_STOP;
        pmsm_mode = 1; // Sleep mode
        PM_EnterStopMode();
        PM_EnterState(PM_STATE_ACTIVE);
    }

    // Always refresh the watchdog on any transition
    WDG_Refresh();
}

/**
 * @brief Record user activity to reset timeouts
 * @retval None
 */
void PM_RecordActivity(void) {
    // Update activity timestamp
    last_activity_time = HAL_GetTick();

    // If in STOP state, force return to ACTIVE
    if (current_pm_state != PM_STATE_ACTIVE) {
        PM_EnterState(PM_STATE_ACTIVE);
    }
}

/**
 * @brief Handle key interrupt for wakeup
 * @param GPIO_Pin The pin that triggered the interrupt
 * @retval None
 */
void PM_HandleWakeup(void) {
    #ifdef DEBUG_POWER
    dbg_pm_events++;
    #endif

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    WDG_Refresh();

    // Record activity to reset timeouts
    last_activity_time = HAL_GetTick();

    // Set scan flag for matrix scanning
    scan_flag = 1;
    if (g_connection_mode == CONNECTION_BLE && g_bm70.initialized) {
        lpm_flag = true;
    }

    if (current_pm_state == PM_STATE_STOP) {
        current_pm_state = PM_STATE_ACTIVE;

        LPTIM1->CR &= ~LPTIM_CR_CNTSTRT;
        LPTIM1->IER &= ~LPTIM_IER_ARRMIE;

        // Restart system clock to PLL (32 MHz)
        SystemClock_Config();

        // Restart TIM3 (scanning timer)
        TIM3->CR1 |= TIM_CR1_CEN;

        // Flag to enable backlight
        g_effect.config.lpm_backlight_off = false;
        g_effect.config.lpm_backlight_restore = true;

        // For USB, just check line state and set flag - defer processing to main loop
        if (g_connection_mode == CONNECTION_USB) {
            uint8_t line_state = USB_GetLineState();
            if (line_state == 2 || line_state == 1) { // J-state or K-state = host likely active
                usb_wakeup_pending = true; // Set flag for main loop processing
            }

            // Always restart USB - main loop will handle remote wakeup if needed
            USBD_Start(&hUsbDeviceFS);
        }
        // Disable EXTI for normal operation
        PM_ConfigureKeyEXTI(false);

    }

    __set_PRIMASK(primask);
}

/**
 * @brief Update power management state based on activity timeout
 * Called periodically from main loop
 * @retval None
 */
void PM_Update(void) {
    uint32_t current_time = HAL_GetTick();

    if(usb_wakeup_pending){
        USB_TriggerRemoteWakeup();  // This calls the function
        usb_wakeup_pending = false; // This clears the flag
    }

    // Handle USB suspend flag
	if (usb_suspend_flag && g_connection_mode == CONNECTION_USB
			&& !usb_wakeup_pending) {
		// Host has suspended us, we can enter deeper sleep if no activity
		uint32_t suspend_duration = current_time - usb_suspend_time;
		if (suspend_duration > 5000) { // 5 seconds after USB suspend
			LOG_INFO("USB suspended for 5s - entering system STOP mode");
			PM_EnterState(PM_STATE_STOP);
		}
		usb_suspend_flag = 0; // Clear flag
	}

    // Calculate idle time
    uint32_t idle_time = current_time - last_activity_time;

    // State transition logic based on idle time
    if (idle_time > PM_IDLE_TIMEOUT) {
        if (current_pm_state == PM_STATE_ACTIVE) {
            // Check if USB allows entering STOP mode
            if (g_connection_mode == CONNECTION_USB && !USB_IsHostSuspended()) {

            } else {
                PM_EnterState(PM_STATE_STOP);
            }
        }
    }



    if(g_effect.config.lpm_backlight_off == false
    		&& g_effect.config.lpm_backlight_restore == true){
    		if((Effects_ExitLPM(g_connection_mode == CONNECTION_USB)) == EFFECT_COMPLETE){
    			prox_enter_deep_sleep();
    			touch_haptic_wakeup_from_lpm();
    			system_wake_from_lpm();
    			g_effect.config.lpm_backlight_restore = false;
    		}
    	}

    if (lpm_flag == true){
    	bm70_error_t err = bm70_read_device_name(&g_bm70);
		if (err != BM70_OK) {

			// Hardware says disconnected - sync software state
			ble_conn_flag = false;
			g_bm70.conn_state = BM70_CONN_STATE_DISCONNECTED;
			g_bm70.status = BM70_STATUS_IDLE;// Also sync status
			memset(&g_bm70.conn_info, 0, sizeof(g_bm70.conn_info));
			g_bm70.hid_state.service_ready = false;
			g_bm70.hid_state.notifications_enabled = false;

			// Start advertising
			LOG_INFO("Connection lost during sleep - restarting advertising");
			bm70_start_advertising(&g_bm70);
		}

		lpm_flag = false;
    }

    // Always refresh watchdog in active mode
    if (current_pm_state == PM_STATE_ACTIVE) {
        WDG_Refresh();
    }
}

/**
 * @brief Configure key EXTI for wakeup
 * @param enable Enable or disable EXTI for keys
 * @retval None
 */
void PM_ConfigureKeyEXTI(bool enable) {
    if (enable) {
        // First, configure all rows as inputs with pull-up
        for (uint8_t row = 0; row < KEY_ROWS; row++) {
            uint32_t pin = row_pins[row];
            GPIO_TypeDef* port = row_ports[row];
            uint32_t pin_pos = 0;

            // Find pin position
            while ((pin >> pin_pos) != 1) pin_pos++;

            // Configure as input (MODE = 00)
            port->MODER &= ~(3UL << (pin_pos * 2));

            // Configure pull-up (PUPDR = 01)
            port->PUPDR &= ~(3UL << (pin_pos * 2));
            port->PUPDR |= (1UL << (pin_pos * 2));

            // Ensure no output driver is active
            port->OTYPER &= ~(1UL << pin_pos);
        }

        // Configure all columns as outputs driven low
        for (uint8_t col = 0; col < KEY_COLS; col++) {
            uint32_t pin = col_pins[col];
            GPIO_TypeDef* port = col_ports[col];
            uint32_t pin_pos = 0;

            // Find pin position
            while ((pin >> pin_pos) != 1) pin_pos++;

            // Configure as output (MODE = 01)
            port->MODER &= ~(3UL << (pin_pos * 2));
            port->MODER |= (1UL << (pin_pos * 2));

            // Configure as push-pull (OTYPER = 0)
            port->OTYPER &= ~(1UL << pin_pos);

            // Drive low
            port->ODR &= ~pin;
        }

        // Configure VBUS_DETECT (GPIOD Pin 8) for EXTI wake-up
        GPIOD->MODER &= ~(3UL << (8 * 2)); // Input mode
        GPIOD->PUPDR &= ~(3UL << (8 * 2));
        GPIOD->PUPDR |= (1UL << (8 * 2));  // Pull-up

        // Configure SYSCFG for EXTI8 -> GPIOD (value = 3)
        SYSCFG->EXTICR[2] &= ~(0xF << 0);  // EXTI8 is in EXTICR[2] bits [3:0]
        SYSCFG->EXTICR[2] |= (0x3 << 0);   // 3 = GPIOD

        // Configure EXTI8 for both edges
        EXTI->IMR |= EXTI_IMR_IM8;   // Enable interrupt
        EXTI->FTSR |= EXTI_FTSR_TR8; // Falling edge (VBUS removed)
        EXTI->RTSR |= EXTI_RTSR_TR8; // Rising edge (VBUS applied)
        EXTI->PR = EXTI_PR_PR8;      // Clear any pending

        // Wait for signals to stabilize
        delay_us(100);

        // Enable EXTI for rows
        EXTI_Rows_Enable();

    } else {
        // Disable EXTI first
        EXTI_Rows_Disable();

        // Disable VBUS EXTI
        EXTI->IMR &= ~EXTI_IMR_IM8;   // Disable interrupt
        EXTI->FTSR &= ~EXTI_FTSR_TR8; // Disable falling edge
        EXTI->RTSR &= ~EXTI_RTSR_TR8; // Disable rising edge
        EXTI->PR = EXTI_PR_PR8;       // Clear any pending

        // Configure VBUS back to normal GPIO input
        GPIOD->MODER &= ~(3UL << (8 * 2)); // Input mode
        GPIOD->PUPDR &= ~(3UL << (8 * 2));
        GPIOD->PUPDR |= (1UL << (8 * 2));  // Pull-up (same as before)

        // Configure rows back to outputs
        for (uint8_t row = 0; row < KEY_ROWS; row++) {
            uint32_t pin = row_pins[row];
            GPIO_TypeDef* port = row_ports[row];
            uint32_t pin_pos = 0;

            // Find pin position
            while ((pin >> pin_pos) != 1) pin_pos++;

            // Configure as output (MODE = 01)
            port->MODER &= ~(3UL << (pin_pos * 2));
            port->MODER |= (1UL << (pin_pos * 2));

            // Configure as push-pull
            port->OTYPER &= ~(1UL << pin_pos);

            // Start with row low (normal scanning state)
            port->ODR &= ~pin;
        }

        // Configure columns back to inputs with pull-down
        for (uint8_t col = 0; col < KEY_COLS; col++) {
            uint32_t pin = col_pins[col];
            GPIO_TypeDef* port = col_ports[col];
            uint32_t pin_pos = 0;

            // Find pin position
            while ((pin >> pin_pos) != 1) pin_pos++;

            // Configure as input (MODE = 00)
            port->MODER &= ~(3UL << (pin_pos * 2));

            // Configure pull-down (PUPDR = 10)
            port->PUPDR &= ~(3UL << (pin_pos * 2));
            port->PUPDR |= (2UL << (pin_pos * 2));
        }
    }
}

/**
 * @brief Set the connection mode (USB or BLE)
 * @param mode The connection mode to set
 * @retval None
 */
void PM_SetConnectionMode(connection_mode_t mode) {
    if (g_connection_mode != mode) {
        g_connection_mode = mode;
        // Sync with keyboard state
        kb_state.connection_mode = mode;
    }
}

/**
 * @brief Trigger USB Remote Wake-up
 */
void USB_TriggerRemoteWakeup(void) {
    if (!USB_IsHostSuspended() || !usb_remote_wakeup_enabled) {
        return;
    }

    LOG_INFO("USB: Triggering remote wake-up");

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    // Generate resume signal (hold for 10ms)
    hpcd_USB_FS.Instance->CNTR &= ~USB_CNTR_FSUSP; // Exit suspend
    hpcd_USB_FS.Instance->CNTR |= USB_CNTR_RESUME; // Start resume signal

    __set_PRIMASK(primask);

    // Wait 10ms for resume signal
    HAL_Delay(10);

    __disable_irq();
    // End resume signaling
    hpcd_USB_FS.Instance->CNTR &= ~USB_CNTR_RESUME;
    hpcd_USB_FS.Instance->CNTR &= ~USB_CNTR_LPMODE;

    usb_pm_state = USB_PM_ACTIVE;
    __set_PRIMASK(primask);

    LOG_INFO("USB: Remote wake-up signal sent");
}

/**
 * @brief Get current USB line state
 */
static uint8_t USB_GetLineState(void) {
    uint16_t fnr = hpcd_USB_FS.Instance->FNR;
    uint8_t dp = (fnr & USB_FNR_RXDP) ? 1 : 0;
    uint8_t dm = (fnr & USB_FNR_RXDM) ? 1 : 0;
    return (dp << 1) | dm;  // Returns: 0=SE0, 1=K, 2=J, 3=SE1
}

/**
 * @brief Validate USB connection state with line state checking
 */
static bool USB_ValidateConnection(void) {
    uint8_t line_state = USB_GetLineState();
    uint32_t current_time = HAL_GetTick();

    // Check for stable line state (debounce for 10ms)
    static uint8_t last_line_state = 2; // Start assuming J-state
    if (line_state != last_line_state) {
        last_line_state = line_state;
        usb_line_state_stable_time = current_time;
        return false; // State changing, not stable
    }

    // Require 10ms stable state
    if ((current_time - usb_line_state_stable_time) < 10) {
        return false;
    }

    switch (line_state) {
        case 2: // J-state (D+=1, D-=0) - Normal active
            return true;
        case 0: // SE0 (D+=0, D-=0) - Suspended/Reset/Disconnected
            return false;
        case 1: // K-state (D+=0, D-=1) - Resume signaling or Low Speed device
            return true; // Treat as active during resume
        case 3: // SE1 (D+=1, D-=1) - Invalid state
        default:
            return false;
    }
}

/**
 * @brief Check if USB host is suspended
 */
bool USB_IsHostSuspended(void) {
    // Quick check of software/hardware flags first
    if (usb_pm_state == USB_PM_SUSPENDED || (hpcd_USB_FS.Instance->CNTR & USB_CNTR_FSUSP)) {
        return true;
    }
    // Validate actual connection state
    return !USB_ValidateConnection();
}

/**
 * @brief Check and wake up host if needed
 */
void USB_CheckAndWakeupHost(void) {
    if (g_connection_mode != CONNECTION_USB) {
        return;
    }

    // Check if host is suspended and we have activity
    if (USB_IsHostSuspended()) {
        // Check if enough time has passed since suspend (avoid immediate wake-up)
        uint32_t suspend_duration = HAL_GetTick() - usb_suspend_time;
        if (suspend_duration > 100) { // 100ms minimum suspend time
            USB_TriggerRemoteWakeup();
        }
    }
}
