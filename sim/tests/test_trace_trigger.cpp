// test_trace_trigger.cpp - trace ring + trigger program unit tests (host, no hardware)
#include "trace.hpp"
#include <cstdio>
#include <cstring>

using namespace trace;

static int failures = 0;
#define CHECK(cond) do { if (!(cond)) { std::printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); failures++; } } while (0)

static Cond rise(uint8_t ch)                 { return Cond{ ch, 1, 1, AUX_ANY, 0, 0 }; }
static Cond verdict(uint8_t v, uint8_t cyl)  { return Cond{ CH_VERDICT, 0xFF, v, uint8_t(cyl ? AUX_EQ : AUX_ANY), cyl, 0 }; }

static void arm_program(uint16_t pre = 10, uint32_t mask = 0xFFFFFFFFu)
{
    control.cmd = CMD_ARM; control.trig_ch = TRIG_PROGRAM; control.trig_edge = 0;
    control.flags = 0; control.channel_mask = mask; control.pre_records = pre;
    apply();
}

static void test_single_stage_count()
{
    init(); program = {};
    program.n_stages = 1;
    program.cond[0] = verdict(V_MISFIRE, 3);
    program.stage[0] = Stage{ 1, 0, 3, 0 };                    // third misfire on cylinder 3
    arm_program();
    uint32_t t = 1000;
    log(CH_VERDICT, V_MISFIRE, t += 100, 3);
    log(CH_VERDICT, V_MISFIRE, t += 100, 2);                  // wrong cylinder: no count
    log(CH_VERDICT, V_BURN,    t += 100, 3);                  // burn: no count
    log(CH_VERDICT, V_MISFIRE, t += 100, 3);
    CHECK(control.state == ARMED);
    log(CH_VERDICT, V_MISFIRE, t += 100, 3);
    CHECK(control.state == TRIGGERED && control.trig_t_us == t);
}

static void test_count_within_window_restarts()
{
    init(); program = {};
    program.n_stages = 1;
    program.cond[0] = verdict(V_MISFIRE, 0);
    program.stage[0] = Stage{ 1, 0, 3, 1000 };                // 3 misfires within 1 ms
    arm_program();
    log(CH_VERDICT, V_MISFIRE, 0, 1);
    log(CH_VERDICT, V_MISFIRE, 500, 2);
    log(CH_VERDICT, V_MISFIRE, 1600, 1);                      // too late: restarts, counts as #1
    CHECK(control.state == ARMED && program.restarts == 1 && program.cur_hits == 1);
    log(CH_VERDICT, V_MISFIRE, 1900, 1);
    log(CH_VERDICT, V_MISFIRE, 2500, 4);                      // 3 within 900 us of 1600
    CHECK(control.state == TRIGGERED && control.trig_t_us == 2500);
}

static void test_sequence_with_timeout()
{
    init(); program = {};
    program.n_stages = 2;
    program.cond[0] = Cond{ CH_MODE, 0xFF, 0, AUX_ANY, 0, 0 };  // dropped to wasted
    program.cond[1] = rise(CH_COMB34);
    program.stage[0] = Stage{ 1, 0, 1, 0 };
    program.stage[1] = Stage{ 2, 0, 1, 500 };                 // then a cyl 3/4 burn within 500 us
    arm_program();
    log(CH_COMB34, 1, 100);                                   // B before A: ignored
    log(CH_MODE, 0, 1000);
    CHECK(program.cur_stage == 1);
    log(CH_COMB34, 1, 1700);                                  // too late
    CHECK(control.state == ARMED && program.cur_stage == 0 && program.restarts == 1);
    log(CH_MODE, 0, 2000);
    log(CH_COMB12, 1, 2100);                                  // other line: no
    log(CH_COMB34, 0, 2200);                                  // falling edge: no
    log(CH_COMB34, 1, 2300);
    CHECK(control.state == TRIGGERED && control.trig_t_us == 2300);
}

static void test_or_conditions_in_a_stage()
{
    init(); program = {};
    program.n_stages = 1;
    program.cond[0] = rise(uint8_t(CH_IGN1));
    program.cond[1] = rise(uint8_t(CH_IGN4));
    program.stage[0] = Stage{ 3, 0, 2, 0 };                   // any two of ign1/ign4 rises
    arm_program();
    log(CH_IGN1, 1, 10); log(uint8_t(CH_IGN1 + 1), 1, 20); log(CH_IGN1, 0, 30);
    CHECK(control.state == ARMED);
    log(CH_IGN4, 1, 40);
    CHECK(control.state == TRIGGERED);
}

static void test_trigger_on_masked_channel_and_pre_post()
{
    init(); program = {};
    program.n_stages = 1;
    program.cond[0] = rise(CH_CRANK);
    program.stage[0] = Stage{ 1, 0, 50, 0 };                  // 50th tooth, teeth not recorded
    arm_program(100, ~(1u << CH_CRANK));
    uint32_t t = 0;
    for (int k = 0; k < 49; k++) { log(CH_CRANK, 1, t += 10); log(CH_IGN1, k & 1, t += 1); }
    CHECK(control.state == ARMED && control.count == 49);
    log(CH_CRANK, 1, t += 10);
    CHECK(control.state == TRIGGERED && control.count == 49);  // crank itself not stored
    for (int k = 0; k < CAPACITY; k++) log(CH_IGN1, k & 1, t += 5);
    // post-trigger amount is fixed (CAPACITY-1-pre); history was short, so the ring isn't full
    CHECK(control.state == DONE && control.count == 49 + (CAPACITY - 1 - 100));
    uint16_t at = uint16_t((control.trig_index + CAPACITY - control.first) % CAPACITY);
    CHECK(at == 49);                                           // only 49 existed before the trigger
    for (int k = 0; k < control.count; k++) CHECK(ring[(control.first + k) % CAPACITY].ch != CH_CRANK);
}

static void test_simple_trigger_unchanged()
{
    init();
    control.cmd = CMD_ARM; control.trig_ch = CH_COMB12; control.trig_edge = EDGE_RISE;
    control.flags = F_WAIT_PRE; control.channel_mask = 0xFFFFFFFFu; control.pre_records = 100;
    apply();
    uint32_t t = 0;
    for (int k = 0; k < 50; k++) log(CH_COMB12, 1, t += 10);   // history not full yet: ignored
    CHECK(control.state == ARMED);
    for (int k = 0; k < 60; k++) log(CH_IGN1, 1, t += 10);
    log(CH_COMB12, 0, t += 10);                                 // falling: no
    log(CH_COMB12, 1, t += 10);
    CHECK(control.state == TRIGGERED);
    for (int k = 0; k < CAPACITY; k++) log(CH_IGN1, 0, t += 1);
    uint16_t at = uint16_t((control.trig_index + CAPACITY - control.first) % CAPACITY);
    CHECK(control.state == DONE && at == 100 && ring[control.trig_index].ch == CH_COMB12);
}

int main()
{
    struct { const char* name; void (*fn)(); } tests[] = {
        { "single stage, count, aux match", test_single_stage_count },
        { "count within a window, restart", test_count_within_window_restarts },
        { "two-stage sequence with timeout", test_sequence_with_timeout },
        { "OR of conditions in a stage",     test_or_conditions_in_a_stage },
        { "trigger on a masked-out channel", test_trigger_on_masked_channel_and_pre_post },
        { "simple trigger unchanged",        test_simple_trigger_unchanged },
    };
    for (auto& t : tests) { int f = failures; t.fn(); std::printf("%s  %s\n", failures == f ? "ok  " : "FAIL", t.name); }
    std::printf(failures ? "%d failure(s)\n" : "all passed\n", failures);
    return failures ? 1 : 0;
}
