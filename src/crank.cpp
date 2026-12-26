// crank.cpp - crank trigger decoder on PA6 / TIM3_CH1 (hardware input capture)
#include <stm32f4xx_hal.h>
#include <cstdint>
#include "crank.hpp"
#include "outputs.hpp"
#include "tune.hpp"
#include "cylsync.hpp"
#include "trace.hpp"

namespace crank
{
    Status status{};

    static uint16_t last_capture;
    static uint32_t last_period;
    static uint32_t rev_ticks;
    static uint8_t  overflows;
    static bool     have_first_edge;
    static uint32_t wraps;               // TIM3 overflows since boot, for 32-bit timestamps

    // Internal crank simulator (TIM7): when tune "sim rpm" is non-zero, the real PA6 capture
    // is ignored and a perfect 60-2 tooth train is fed straight into the decoder.
    static uint8_t  sim_slot;
    static bool     sim_active;

    static void lose_sync()
    {
        outputs::stop();
        cylsync::reset();                // no crank angle -> no cylinder phase either
        if (status.synced) status.sync_losses++;
        status.synced = false;
        status.tooth  = 0;
        rev_ticks     = 0;
    }

    void init()
    {
        cylsync::verdict_hook = [](uint8_t v, uint8_t cyl) { trace::log(trace::CH_VERDICT, v, now32(), cyl); };

        __HAL_RCC_TIM3_CLK_ENABLE();

        GPIO_InitTypeDef g{};
        g.Pin       = GPIO_PIN_6;
        g.Mode      = GPIO_MODE_AF_PP;
        g.Pull      = GPIO_NOPULL;
        g.Speed     = GPIO_SPEED_FREQ_HIGH;
        g.Alternate = GPIO_AF2_TIM3;
        HAL_GPIO_Init(GPIOA, &g);

        // TIM3 is on APB1: timer clock 84 MHz / 84 = 1 MHz (1 us ticks)
        TIM3->PSC   = 84 - 1;
        TIM3->ARR   = 0xFFFF;
        TIM3->CCMR1 = (1u << TIM_CCMR1_CC1S_Pos) | (0x3u << TIM_CCMR1_IC1F_Pos); // TI1, light filter
        TIM3->CCER  = TIM_CCER_CC1E;                                              // rising edge
        TIM3->DIER  = TIM_DIER_CC1IE | TIM_DIER_UIE;

        // Combustion lines from the DI cassette (B+ pulse when the cylinder burned), through the
        // 39k/10k dividers: PB0 = TIM3_CH3 (pin 17, cyl 1/2), PB1 = TIM3_CH4 (pin 18, cyl 3/4).
        // Captured on the same 1 MHz clock as the crank teeth; see cylsync.hpp.
        __HAL_RCC_GPIOB_CLK_ENABLE();
        g.Pin       = GPIO_PIN_0 | GPIO_PIN_1;
        g.Alternate = GPIO_AF2_TIM3;
        HAL_GPIO_Init(GPIOB, &g);
        TIM3->CCMR2 = (1u << TIM_CCMR2_CC3S_Pos) | (0x3u << TIM_CCMR2_IC3F_Pos)    // TI3, light filter
                    | (1u << TIM_CCMR2_CC4S_Pos) | (0x3u << TIM_CCMR2_IC4F_Pos);   // TI4, light filter
        // Both edges (CCxP + CCxNP): the ISR reads the pin to tell rise from fall. Pulse width and
        // any ringing go to the trace; cylsync only acts on rises.
        TIM3->CCER |= TIM_CCER_CC3E | TIM_CCER_CC3P | TIM_CCER_CC3NP
                    | TIM_CCER_CC4E | TIM_CCER_CC4P | TIM_CCER_CC4NP;
        TIM3->DIER |= TIM_DIER_CC3IE | TIM_DIER_CC4IE;
        TIM3->EGR   = TIM_EGR_UG;
        TIM3->SR    = 0;

        // Priority 1 is above configMAX_SYSCALL_INTERRUPT_PRIORITY: never call FreeRTOS from here.
        HAL_NVIC_SetPriority(TIM3_IRQn, 1, 0);
        HAL_NVIC_EnableIRQ(TIM3_IRQn);
        TIM3->CR1 = TIM_CR1_CEN;

        // Simulator tick: TIM7 (basic timer, APB1 84 MHz -> 1 MHz), one interrupt per tooth slot.
        // Same priority as TIM3 so the two never interleave inside the decoder.
        __HAL_RCC_TIM7_CLK_ENABLE();
        TIM7->PSC  = 84 - 1;
        TIM7->ARR  = 10000 - 1;                     // idle: poll the tune every 10 ms
        TIM7->DIER = TIM_DIER_UIE;
        TIM7->EGR  = TIM_EGR_UG;
        TIM7->SR   = 0;
        HAL_NVIC_SetPriority(TIM7_IRQn, 1, 0);
        HAL_NVIC_EnableIRQ(TIM7_IRQn);
        TIM7->CR1  = TIM_CR1_ARPE | TIM_CR1_CEN;    // ARR changes take effect next period
    }

    // A 16-bit TIM3 value as 32-bit time. wrap_pending: the overflow interrupt for the current
    // wrap hasn't been handled yet, so a value from the bottom half of the count belongs after it.
    static inline uint32_t stamp(uint16_t cnt, bool wrap_pending)
    {
        uint32_t w = wraps + ((wrap_pending && cnt < 0x8000) ? 1u : 0u);
        return (w << 16) | cnt;
    }

    uint32_t now32()
    {
        uint16_t cnt = uint16_t(TIM3->CNT);
        return stamp(cnt, (TIM3->SR & TIM_SR_UIF) != 0);
    }

    // One combustion-line capture. `level` is the pin read in the ISR (after the edge);
    // `lost` = overcapture, an earlier edge was overwritten (pulse shorter than the ISR delay).
    // Trace val: 0 fall, 1 rise, 2 edge lost (time is the later edge). cylsync acts on 1 and 2.
    static inline void comb_capture(cylsync::Line line, uint32_t t, bool level, bool lost)
    {
        uint8_t v = lost ? 2 : uint8_t(level);
        trace::log(line == cylsync::LINE_12 ? trace::CH_COMB12 : trace::CH_COMB34, v, t);
        if (lost) status.comb_lost_edges++;
        if (v) cylsync::on_edge(line, t);
    }

    static inline void on_tooth(uint16_t capture)
    {
        uint16_t prev   = last_capture;
        uint32_t period = uint16_t(capture - prev);   // 16-bit subtraction absorbs one wrap
        last_capture = capture;
        // Only stale if the real period could exceed 65.5 ms: two wraps, or one wrap
        // with the counter already past the previous capture.
        bool stale = overflows >= 2 || (overflows == 1 && capture >= prev);
        overflows = 0;

        if (!have_first_edge || stale)
        {
            if (have_first_edge) status.stale_edges++;
            have_first_edge = true; last_period = 0; lose_sync(); return;
        }

        bool gap = last_period && (period * 2 > last_period * 3);   // > 1.5x previous tooth

        if (gap)
        {
            if (status.synced && status.tooth != REAL_TEETH)
            {
                status.gap_mismatch++;
                lose_sync();
            }
            else
            {
                if (status.synced && rev_ticks)
                    status.rpm = (60u * TICK_HZ) / (rev_ticks + period);
                if (status.tooth == REAL_TEETH || status.synced) status.synced = true;
                status.revs++;
            }
            status.tooth = 1;
            rev_ticks    = 0;
            last_period  = period / (MISSING_TEETH + 1);   // keep the gap from skewing the next compare
            if (status.synced) outputs::on_tooth(1, capture, last_period, status.rpm);
        }
        else
        {
            if (status.tooth) status.tooth++;
            if (status.tooth > REAL_TEETH) { status.overcount++; lose_sync(); }
            rev_ticks  += period;
            last_period = period;
            if (status.synced) outputs::on_tooth(status.tooth, capture, period, status.rpm);
        }
        status.tooth_period = period;
    }
}

extern "C" void TIM3_IRQHandler()
{
    uint32_t sr  = TIM3->SR & TIM3->DIER;   // only sources we enabled (CC1 is off while simulating)
    bool     uif = (sr & TIM_SR_UIF) != 0;
    bool     wrapped = false;

    auto on_wrap = [&]()
    {
        if (!uif || wrapped) return;
        wrapped = true;
        TIM3->SR = ~TIM_SR_UIF;
        crank::wraps++;
        if (crank::overflows < 255) crank::overflows++;
        if (crank::overflows >= 2)               // ~131 ms with no tooth: engine stopped
        {
            if (crank::overflows == 2) crank::status.stopped++;
            crank::lose_sync();
            crank::status.rpm = 0;
        }
    };

    // With a capture and the wrap both pending, a capture in the bottom half of the count
    // happened after the wrap, so the wrap is handled first.
    if (sr & TIM_SR_CC1IF)
    {
        uint16_t ccr = uint16_t(TIM3->CCR1);     // reading CCR1 clears CC1IF
        if (uif && ccr < 0x8000) on_wrap();
        uint32_t t = crank::stamp(ccr, uif && !wrapped);
        crank::on_tooth(ccr);
        trace::log(trace::CH_CRANK, 1, t, crank::status.tooth);
    }
    if (sr & TIM_SR_CC3IF)
    {
        uint16_t ccr = uint16_t(TIM3->CCR3);     // pin 17: cylinders 1/2
        if (uif && ccr < 0x8000) on_wrap();
        uint32_t t = crank::stamp(ccr, uif && !wrapped);
        crank::comb_capture(cylsync::LINE_12, t, (GPIOB->IDR & GPIO_PIN_0) != 0, (TIM3->SR & TIM_SR_CC3OF) != 0);
        TIM3->SR = ~TIM_SR_CC3OF;
    }
    if (sr & TIM_SR_CC4IF)
    {
        uint16_t ccr = uint16_t(TIM3->CCR4);     // pin 18: cylinders 3/4
        if (uif && ccr < 0x8000) on_wrap();
        uint32_t t = crank::stamp(ccr, uif && !wrapped);
        crank::comb_capture(cylsync::LINE_34, t, (GPIOB->IDR & GPIO_PIN_1) != 0, (TIM3->SR & TIM_SR_CC4OF) != 0);
        TIM3->SR = ~TIM_SR_CC4OF;
    }
    on_wrap();

    // sync state changes, as level channels
    static bool    was_synced;
    static uint8_t was_cyl;
    bool    syn = crank::status.synced;
    uint8_t cyl = uint8_t(cylsync::status.state);
    if (syn != was_synced || cyl != was_cyl)
    {
        uint32_t t = crank::now32();
        if (syn != was_synced) trace::log(trace::CH_CRANK_SYNC, syn, t);
        if (cyl != was_cyl)    trace::log(trace::CH_CYL_SYNC, cyl, t);
        was_synced = syn; was_cyl = cyl;
    }
}

extern "C" void TIM7_IRQHandler()
{
    using namespace crank;
    TIM7->SR = ~TIM_SR_UIF;

    uint32_t rpm  = tune_page1.sim_rpm;
    bool     want = rpm != 0;

    if (want != sim_active)
    {
        // Switch tooth source: real capture off while simulating, back on afterwards.
        sim_active = want;
        if (want) TIM3->DIER &= ~TIM_DIER_CC1IE;
        else    { TIM3->SR = ~TIM_SR_CC1IF; TIM3->DIER |= TIM_DIER_CC1IE; }
        have_first_edge   = false;
        lose_sync();
        sim_slot          = 0;
        status.simulating = want;
    }
    if (!want) { TIM7->ARR = 10000 - 1; return; }

    if (rpm < 50)   rpm = 50;                       // below ~46 rpm the 3-slot gap exceeds 65 ms
    if (rpm > 9000) rpm = 9000;
    TIM7->ARR = 1000000u / rpm - 1;                 // 6 deg slot, us = 1e6 / rpm

    if (sim_slot < REAL_TEETH)
    {
        // A TIM3 wrap may be pending but not yet counted (same priority, can't preempt us).
        // Count it first, or the next tooth would look stale.
        if (TIM3->SR & TIM_SR_UIF) TIM3_IRQHandler();
        on_tooth(uint16_t(TIM3->CNT));              // timestamp from the same clock as real captures
    }
    if (++sim_slot >= TOOTH_POSITIONS) sim_slot = 0;
}
