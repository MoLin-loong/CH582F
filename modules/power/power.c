#include "HAL.h"
#include "board_config.h"
#include "power.h"

#define SENSOR_PINS (HALL_PIN | MOTION_PIN)
#define MOTION_TIMEOUT_MS 20000u
#define RESET_KEEP_SIGNATURE 0xA0u
#define MOTION_SLEEP_MARKER 0xB1u
#define HALL_SLEEP_MARKER 0xB2u
#define SCTLR_SLEEPDEEP (1u << 2)
#define SCTLR_WFITOWFE (1u << 3)
#ifdef WITH_MOTION_HALT
#define MOTION_HALT_MARKER 0xB3u
#endif

_Static_assert((UNUSED_PB_PULLDOWN & SENSOR_PINS) == 0, "Sensor pins need their own input configuration");

static volatile uint32_t motion_edges;
static uint32_t observed_edges;
static uint32_t last_motion_tick;
static uint8_t wake_reason;
static uint8_t reset_cause;
static uint8_t reset_marker;
static uint8_t timing_started;
static uint8_t motion_idle;
static uint8_t hall_pending;
static volatile uint8_t hall_shutdown_armed;
static uint16_t quiet_ms;
#ifdef WITH_USB_DEBUG
static uint32_t idle_ticks;
static uint32_t idle_count;
static uint32_t last_idle_ms;
static uint32_t short_wakes;
static uint8_t fault_valid;
static uint32_t fault_cause;
static uint32_t fault_pc;
static uint32_t fault_val;
__attribute__((section(".noinit"))) static volatile uint32_t crash_log[4];
#endif
static void (*prepare_outputs)(void);

static uint8_t magnet_present(void)
{
    return GPIOB_ReadPortPin(HALL_PIN) == 0;
}

static void configure_run_interrupts(void)
{
    GPIOB_ITModeCfg(HALL_PIN, GPIO_ITMode_FallEdge);
    GPIOB_ITModeCfg(MOTION_PIN, GPIO_ITMode_RiseEdge);
}

#ifdef WITH_USB_DEBUG
__INTERRUPT
__HIGH_CODE
void HardFault_Handler(void)
{
    uint32_t cause, pc, value;
    __asm__ volatile("csrr %0, mcause" : "=r"(cause));
    __asm__ volatile("csrr %0, mepc" : "=r"(pc));
    __asm__ volatile("csrr %0, mtval" : "=r"(value));
    crash_log[0] = 0xC0FFEE42u;
    crash_log[1] = cause;
    crash_log[2] = pc;
    crash_log[3] = value;
    SYS_ResetKeepBuf(0x80u | (R8_GLOB_RESET_KEEP & 0x7Fu));
    sys_safe_access_enable();
    R8_RST_WDOG_CTRL |= RB_SOFTWARE_RESET;
    sys_safe_access_disable();
    for (;;) {
        __nop();
    }
}
#endif

void Power_Init(void (*before_sleep)(void))
{
    prepare_outputs = before_sleep;
    reset_cause = R8_RESET_STATUS & RB_RESET_FLAG;
    reset_marker = R8_GLOB_RESET_KEEP;
#ifdef WITH_USB_DEBUG
    if (crash_log[0] == 0xC0FFEE42u) {
        fault_valid = TRUE;
        fault_cause = crash_log[1];
        fault_pc = crash_log[2];
        fault_val = crash_log[3];
        crash_log[0] = 0;
    }
#endif
    if (reset_marker == HALL_SLEEP_MARKER) {
        wake_reason = WAKE_MAGNET_REMOVED;
    } else if (reset_cause == RST_FLAG_SW &&
        (reset_marker == (RESET_KEEP_SIGNATURE | WAKE_MAGNET_REMOVED) ||
         reset_marker == (RESET_KEEP_SIGNATURE | WAKE_MOTION))) {
        wake_reason = reset_marker & 0x0Fu;
    }
    SYS_ResetKeepBuf(0);

    /* PB12/PB13 share USB2. Keep both USB PHYs and their pull-ups off. */
    R16_PIN_ANALOG_IE &= ~(RB_PIN_USB2_DP_PU | RB_PIN_USB2_IE | RB_PIN_USB_DP_PU | RB_PIN_USB_IE);
    if (UNUSED_PA_PULLDOWN) {
        GPIOA_ModeCfg(UNUSED_PA_PULLDOWN, GPIO_ModeIN_PD);
    }
    if (UNUSED_PB_PULLDOWN) {
        GPIOB_ModeCfg(UNUSED_PB_PULLDOWN, GPIO_ModeIN_PD);
    }
    GPIOB_ModeCfg(HALL_PIN, HALL_INPUT_MODE);
    GPIOB_ModeCfg(MOTION_PIN, MOTION_INPUT_MODE);
    configure_run_interrupts();
    PFIC_EnableIRQ(GPIO_B_IRQn);
}

void Power_StartMotionTimeout(void)
{
    motion_idle = FALSE;
    last_motion_tick = RTC_GetCycle32k();
    timing_started = TRUE;
}

#if defined(WITH_MOTION_SLEEP) || defined(WITH_MOTION_HALT)
static void resume_with_ble(uint8_t reason) __attribute__((noreturn));
static void resume_with_ble(uint8_t reason)
{
    SYS_ResetKeepBuf(RESET_KEEP_SIGNATURE | reason);
    SYS_ResetExecute();
    while (1) {
        __nop();
    }
}

static void wait_for_wake(uint8_t hall_sleep)
{
    if (!hall_sleep && !magnet_present() &&
        (motion_edges != observed_edges || GPIOB_ReadITFlagBit(MOTION_PIN))) {
        return;
    }

    /* App code runs in U-mode on CH58x; never access mstatus (0x300) directly. */
    uint8_t slept = FALSE;
    PFIC_EnableIRQ(GPIO_B_IRQn);
    PWR_PeriphWakeUpCfg(DISABLE, RB_SLP_BAT_WAKE | RB_SLP_RTC_WAKE |
                        RB_SLP_USB_WAKE | RB_SLP_USB2_WAKE, Long_Delay);
    PWR_PeriphWakeUpCfg(ENABLE, RB_SLP_GPIO_WAKE, Long_Delay);
    if (!hall_sleep) {
        /* The port output latch also selects input interrupt polarity. */
        R16_PB_INT_MODE |= MOTION_PIN;
        R32_PB_OUT |= MOTION_PIN;
    }

    for (;;) {
        if (!hall_sleep && magnet_present()) {
            hall_sleep = TRUE;
        }
        if (hall_sleep) {
            /* High level also catches removal while the wake pin is being armed. */
            R16_PB_INT_EN &= ~MOTION_PIN;
            GPIOB_ClearITFlagBit(MOTION_PIN);
            GPIOB_ITModeCfg(HALL_PIN, GPIO_ITMode_HighLevel);
            PFIC_ClearPendingIRQ(GPIO_B_IRQn);
            if (!magnet_present()) {
                resume_with_ble(WAKE_MAGNET_REMOVED);
            }
        } else {
            GPIOB_ClearITFlagBit(HALL_PIN);
            PFIC_ClearPendingIRQ(GPIO_B_IRQn);
            if (magnet_present()) {
                continue;
            }
            if (GPIOB_ReadITFlagBit(MOTION_PIN) || motion_edges != observed_edges) {
                resume_with_ble(WAKE_MOTION);
            }
        }

        if (!slept && prepare_outputs != NULL) {
            prepare_outputs();
        }
#ifdef WITH_MOTION_HALT
        if (!hall_sleep) {
            SYS_ResetKeepBuf(MOTION_HALT_MARKER);
            LowPower_Halt();
        } else
#endif
        {
            SYS_ResetKeepBuf(hall_sleep ? HALL_SLEEP_MARKER : MOTION_SLEEP_MARKER);
            LowPower_Sleep(RB_PWR_RAM2K | RB_PWR_RAM30K);
        }
        slept = TRUE;
        HSECFG_Current(HSE_RCur_100);
        if (!hall_sleep) {
            SetSysClock(CLK_SOURCE_PLL_60MHz);
        }
    }
}
#endif

uint8_t Power_Poll(uint8_t hold_motion_standby)
{
    if (magnet_present()) {
        hall_pending = TRUE;
    } else if (hall_pending) {
        /* Magnet removed before Shutdown: cancel and restart motion timer cleanly. */
        hall_pending = FALSE;
        motion_idle = FALSE;
        quiet_ms = 0;
        observed_edges = motion_edges;
        last_motion_tick = RTC_GetCycle32k();
    }
    if (!timing_started) {
        return FALSE;
    }

    const uint32_t edges = motion_edges;
    const uint32_t now = RTC_GetCycle32k();
    if (motion_idle && edges != observed_edges) {
        wake_reason = WAKE_MOTION;
    }
    if (edges != observed_edges || hold_motion_standby) {
        motion_idle = FALSE;
        observed_edges = edges;
        last_motion_tick = now;
        quiet_ms = 0;
        return FALSE;
    }
    if (quiet_ms == UINT16_MAX) {
        return TRUE;
    }
    const uint32_t elapsed = now >= last_motion_tick ? now - last_motion_tick :
                             RTC_TIMER_MAX_VALUE - last_motion_tick + now;
    const uint32_t elapsed_ms = elapsed / (FREQ_RTC / 1000u);
    quiet_ms = elapsed_ms > UINT16_MAX ? UINT16_MAX : (uint16_t)elapsed_ms;
    return motion_idle || elapsed >= MS_TO_RTC(MOTION_TIMEOUT_MS);
}

uint8_t Power_IsHallPending(void)
{
    return hall_pending && magnet_present();
}

void Power_EnterHallShutdown(void)
{
    uint32_t irq_mask;

    if (!magnet_present()) {
        return;
    }
    /* Keep GPIOB masked at the PFIC until its new polarity is committed. */
    SYS_DisableAllIrq(&irq_mask);
    R16_PB_INT_EN &= ~MOTION_PIN;
    GPIOB_ClearITFlagBit(MOTION_PIN);
    GPIOB_ITModeCfg(HALL_PIN, GPIO_ITMode_RiseEdge);
    PFIC_ClearPendingIRQ(GPIO_B_IRQn);

    if (!magnet_present()) {
        configure_run_interrupts();
        SYS_RecoverIrq(irq_mask);
        return;
    }

    PWR_PeriphWakeUpCfg(DISABLE, RB_SLP_BAT_WAKE | RB_SLP_RTC_WAKE |
                        RB_SLP_USB_WAKE | RB_SLP_USB2_WAKE, Long_Delay);
    PWR_PeriphWakeUpCfg(ENABLE, RB_SLP_GPIO_WAKE, Long_Delay);

    if (prepare_outputs != NULL) {
        prepare_outputs();
    }
    SYS_ResetKeepBuf(HALL_SLEEP_MARKER);
    hall_shutdown_armed = TRUE;
    PFIC_EnableIRQ(GPIO_B_IRQn);
    if (magnet_present()) {
        /* A real Shutdown wake starts at the reset vector. */
        LowPower_Shutdown(0);
    }
    SYS_ResetExecute();
    for (;;) {
        __nop();
    }
}

void Power_EnterMotionStandby(void)
{
#if defined(WITH_MOTION_SLEEP) || defined(WITH_MOTION_HALT)
    wait_for_wake(FALSE);
#else
    /* CH583DS1 §3.4.1: latch events before checking the pins. The SDK's
     * double-wait __WFE() would discard an event arriving just before entry. */
    const uint32_t saved_control = PFIC->SCTLR;
    PFIC->SCTLR = (saved_control & ~SCTLR_SLEEPDEEP) | SCTLR_WFITOWFE;
    while (!magnet_present() && motion_edges == observed_edges &&
           !GPIOB_ReadITFlagBit(MOTION_PIN)) {
        motion_idle = TRUE;
#ifdef WITH_USB_DEBUG
        const uint32_t before = RTC_GetCycle32k();
#endif
        /* WFITOWFE makes this instruction consume exactly one pending event. */
        __asm__ volatile("wfi" ::: "memory");
        __nop();
        __nop();
#ifdef WITH_USB_DEBUG
        const uint32_t after = RTC_GetCycle32k();
        const uint32_t ticks = after >= before ? after - before :
                               RTC_TIMER_MAX_VALUE - before + after;
        idle_ticks += ticks;
        ++idle_count;
        last_idle_ms = (uint32_t)((uint64_t)ticks * 1000u / FREQ_RTC);
        if (ticks < MS_TO_RTC(5)) {
            ++short_wakes;
        }
#endif
    }
    PFIC->SCTLR = saved_control;
#endif
}

PowerStatus Power_GetStatus(void)
{
    return (PowerStatus){
        .wake_reason = wake_reason,
        .hall_high = !magnet_present(),
        .motion_high = GPIOB_ReadPortPin(MOTION_PIN) != 0,
        .reset_cause = reset_cause,
        .reset_marker = reset_marker,
        .motion_edges = motion_edges,
        .quiet_ms = quiet_ms,
#ifdef WITH_USB_DEBUG
        .motion_idle = motion_idle,
        .idle_ticks = idle_ticks,
        .idle_count = idle_count,
        .last_idle_ms = last_idle_ms,
        .short_wakes = short_wakes,
        .fault_valid = fault_valid,
        .fault_cause = fault_cause,
        .fault_pc = fault_pc,
        .fault_val = fault_val,
#endif
    };
}

__INTERRUPT
__HIGH_CODE
void GPIOB_IRQHandler(void)
{
    const uint16_t flags = R16_PB_INT_IF & SENSOR_PINS;
    R16_PB_INT_IF = flags;
    if ((flags & HALL_PIN) && hall_shutdown_armed) {
        /* Removal after the last check but before Shutdown must also restart BLE. */
        SYS_ResetExecute();
    }
    if (flags & MOTION_PIN) {
        ++motion_edges;
    }
    /* WFE is armed before the loop's first sensor check. */
    if (flags && (PFIC->SCTLR & SCTLR_WFITOWFE)) {
        __SEV();
    }
}
