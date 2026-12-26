#include "trace.hpp"

#ifdef STM_TRIONIC_SIM
#define TRACE_RAM
static inline uint32_t irq_save() { return 0; }
static inline void irq_restore(uint32_t) {}
#else
#include "stm32f4xx.h"
#define TRACE_RAM __attribute__((section(".ccmram")))
static inline uint32_t irq_save() { uint32_t p = __get_PRIMASK(); __disable_irq(); return p; }
static inline void irq_restore(uint32_t p) { __set_PRIMASK(p); }
#endif

namespace trace
{
    Control control;
    TRACE_RAM Record ring[CAPACITY];

    Program program;

    static uint16_t head;           // next slot
    static uint32_t stage_t0;       // when the current stage started
    static bool     stage_started;
    static uint16_t post_left;      // records still to take after the trigger

    void init()
    {
        control = {};
        control.trig_ch = TRIG_NONE;
        program = {};
        control.channel_mask = 0xFFFFFFFFu;
        control.pre_records = CAPACITY / 2;
        control.capacity = CAPACITY;
        control.record_size = sizeof(Record);
    }

    static void start()
    {
        head = 0;
        control.first = 0;
        control.count = 0;
        control.trig_index = 0;
        control.trig_t_us = 0;
        control.dropped = 0;
        if (control.pre_records >= CAPACITY) control.pre_records = CAPACITY - 1;
        if (program.n_stages < 1) program.n_stages = 1;
        if (program.n_stages > MAX_STAGE) program.n_stages = MAX_STAGE;
        program.cur_stage = 0;
        program.cur_hits = 0;
        program.restarts = 0;
        stage_started = false;
        control.state = ARMED;
    }

    static void finish()
    {
        control.state = DONE;
        control.first = control.count < CAPACITY ? 0 : head;
    }

    void apply()
    {
        uint32_t p = irq_save();
        switch (control.cmd)
        {
            case CMD_ARM:   start(); break;
            case CMD_STOP:  if (control.state == ARMED || control.state == TRIGGERED) finish(); break;
            case CMD_FORCE: if (control.state == ARMED) { post_left = 0; control.trig_index = head; finish(); } break;
            default: break;
        }
        control.cmd = CMD_NONE;
        control.capacity = CAPACITY;
        control.record_size = sizeof(Record);
        irq_restore(p);
    }

    static inline bool cond_match(const Cond& c, uint8_t ch, uint8_t val, uint16_t aux)
    {
        if (c.ch != ch || (val & c.val_mask) != c.val_eq) return false;
        switch (c.aux_op)
        {
            case AUX_EQ: return aux == c.aux;
            case AUX_NE: return aux != c.aux;
            case AUX_GE: return aux >= c.aux;
            case AUX_LT: return aux <  c.aux;
            default:     return true;
        }
    }

    static bool program_step(uint8_t ch, uint8_t val, uint16_t aux, uint32_t t)
    {
        uint8_t hits = 0;
        for (int k = 0; k < MAX_COND; k++)
            if (cond_match(program.cond[k], ch, val, aux)) hits |= uint8_t(1u << k);

        for (int pass = 0; pass < 2; pass++)          // second pass: retry as stage 0 after a restart
        {
            const Stage& sg = program.stage[program.cur_stage];
            if (stage_started && sg.within_us && uint32_t(t - stage_t0) > sg.within_us)
            {
                program.restarts++;
                program.cur_stage = 0; program.cur_hits = 0; stage_started = false;
                continue;
            }
            if (!(hits & sg.cond_mask)) return false;
            if (!stage_started) { stage_started = true; stage_t0 = t; }
            uint16_t need = sg.count ? sg.count : 1;
            if (++program.cur_hits < need) return false;
            program.cur_hits = 0;
            if (++program.cur_stage >= program.n_stages) return true;
            stage_t0 = t;                             // next stage's window starts now
            return false;
        }
        return false;
    }

    static inline bool is_trigger(uint8_t ch, uint8_t val, uint16_t aux, uint32_t t)
    {
        if (control.trig_ch == TRIG_PROGRAM) return program_step(ch, val, aux, t);
        if (ch != control.trig_ch) return false;
        return control.trig_edge == EDGE_ANY || (control.trig_edge == EDGE_RISE) == (val != 0);
    }

    void log(uint8_t ch, uint8_t val, uint32_t t_us, uint16_t aux)
    {
        uint8_t st = control.state;
        if (st != ARMED && st != TRIGGERED) return;
        if (ch >= 32) return;
        uint32_t p = irq_save();
        st = control.state;                          // recheck under the lock
        // The trigger sees every event, recorded or not: you can trigger on a masked-out channel.
        bool trig = st == ARMED && is_trigger(ch, val, aux, t_us)
                    && (!(control.flags & F_WAIT_PRE) || control.count > control.pre_records);
        if (trig)
        {
            control.state = TRIGGERED;
            control.trig_index = head;               // first record at/after the trigger
            control.trig_t_us = t_us;
            post_left = uint16_t(CAPACITY - 1 - control.pre_records);
            st = TRIGGERED;
        }
        if ((st == ARMED || st == TRIGGERED) && (control.channel_mask & (1u << ch)))
        {
            uint16_t i = head;
            ring[i] = Record{ t_us, ch, val, aux };
            head = uint16_t((i + 1) % CAPACITY);
            if (control.count < CAPACITY) control.count++;
            if (st == TRIGGERED && !trig && post_left) post_left--;
        }
        if (st == TRIGGERED && post_left == 0) finish();
        irq_restore(p);
    }
}
