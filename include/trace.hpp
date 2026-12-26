// Event trace: a built-in logic analyser. Interrupts drop one 8-byte record per edge (crank tooth,
// combustion pulse, injector, coil, sync change) into a ring buffer in CCM RAM. A trigger freezes
// the ring with a chosen amount of history before the trigger point.
//
// Host access rides on the TunerStudio protocol, no new commands:
//   page 4 = trace::Control (read/write with 'p'/'M'; writing `cmd` arms/stops)
//   page 5 = the raw ring, read-only, in chunks with 'p'. Records from `first` (oldest) onward,
//            wrapping at CAPACITY, `count` of them. The host rotates and writes VCD.
// Timestamps are the crank clock (crank::now32, 1 us). Output edges are back-dated to their
// compare match, so they're exact, not ISR-latency late.
#pragma once
#include <cstdint>

namespace trace
{
    enum Channel : uint8_t {
        CH_CRANK = 0, CH_COMB12 = 1, CH_COMB34 = 2,
        CH_INJ1 = 3,  CH_INJ4 = 6,                  // 3..6
        CH_IGN1 = 7,  CH_IGN4 = 10,                 // 7..10
        CH_CRANK_SYNC = 11, CH_CYL_SYNC = 12, CH_MARK = 13,
        // software events
        CH_MODE    = 14,   // val bit0 sequential spark, bit1 sequential fuel (on change)
        CH_VERDICT = 15,   // cylsync window result: val Verdict, aux cylinder 1..4 (0 if unsynced)
        CH_SKIP    = 16,   // output not fired: val SkipWhy, aux output channel
        CH_FUEL    = 17,   // fuel task: new pulse width, aux = pw_us (on change)
        CH_COUNT   = 18
    };

    struct __attribute__((packed)) Record {
        uint32_t t_us;
        uint8_t  ch;
        uint8_t  val;          // edge level 0/1, or a small value (tooth no., sync state)
        uint16_t aux;          // channel specific: tooth period/16, cylinder, ...
    };
    static_assert(sizeof(Record) == 8, "record layout is part of the host protocol");

    constexpr uint16_t CAPACITY = 4096;          // 32 KB

    enum Verdict : uint8_t { V_BURN = 0, V_MISFIRE = 1, V_WRONG_LINE = 2, V_AMBIGUOUS = 3, V_SILENT_LOSS = 4, V_VOTE = 5 };
    enum SkipWhy : uint8_t { SKIP_RECHARGE = 0, SKIP_BUSY = 1, SKIP_REV_LIMIT = 2 };

    enum State : uint8_t { IDLE = 0, ARMED = 1, TRIGGERED = 2, DONE = 3 };
    enum Cmd   : uint8_t { CMD_NONE = 0, CMD_ARM = 1, CMD_STOP = 2, CMD_FORCE = 3 };
    enum Flags : uint8_t { F_WAIT_PRE = 1 };
    constexpr uint8_t TRIG_NONE = 0xFF;          // Control::trig_ch: no trigger (stop/force only)
    constexpr uint8_t TRIG_PROGRAM = 0xFE;       // Control::trig_ch: use the page 6 program

    // ---- ILA-style trigger program (page 6) -------------------------------------------------
    // A condition matches one record: channel, (val & val_mask) == val_eq, and an aux compare.
    // Rise = mask 1 eq 1, fall = mask 1 eq 0, any edge = mask 0. Verdicts/skips compare val to
    // the enum value with mask 0xFF; aux holds the cylinder / output channel / pulse width.
    enum AuxOp : uint8_t { AUX_ANY = 0, AUX_EQ = 1, AUX_NE = 2, AUX_GE = 3, AUX_LT = 4 };
    struct __attribute__((packed)) Cond {
        uint8_t  ch;
        uint8_t  val_mask, val_eq;
        uint8_t  aux_op;           // AuxOp
        uint16_t aux;
        uint16_t _r;
    };
    // Stage: wait for any condition in cond_mask, `count` times (0 = 1), all within `within_us`
    // of the stage starting (0 = no limit) or the sequence starts over at stage 0.
    // A stage starts when the previous one completes; stage 0 starts at its first hit.
    struct __attribute__((packed)) Stage {
        uint8_t  cond_mask;
        uint8_t  _r;
        uint16_t count;
        uint32_t within_us;
    };
    constexpr int MAX_COND = 4, MAX_STAGE = 4;
    struct __attribute__((packed)) Program {
        uint8_t n_stages;          // 1..MAX_STAGE
        uint8_t _r[3];
        Cond    cond[MAX_COND];
        Stage   stage[MAX_STAGE];
        // status (firmware writes, host reads)
        uint8_t  cur_stage;
        uint8_t  _r2;
        uint16_t cur_hits;
        uint32_t restarts;         // sequences abandoned on a timeout
    };
    extern Program program;
    enum Edge  : uint8_t { EDGE_RISE = 0, EDGE_FALL = 1, EDGE_ANY = 2 };

    // Page 4. Host writes the first block; firmware owns everything from `state` on.
    struct __attribute__((packed)) Control {
        uint8_t  cmd;              // write CMD_* to act; firmware clears it
        uint8_t  trig_ch;          // 0xFF = no trigger (CMD_FORCE only)
        uint8_t  trig_edge;        // Edge
        uint8_t  flags;            // bit0: ignore the trigger until `pre_records` of history exist
        uint32_t channel_mask;     // bit per Channel, 1 = record it
        uint16_t pre_records;      // history to keep before the trigger (< CAPACITY)
        // --- firmware status ---
        uint8_t  state;            // State
        uint8_t  _r1;
        uint16_t first;            // index of the oldest record
        uint16_t count;            // valid records
        uint16_t trig_index;       // index of the trigger record
        uint32_t trig_t_us;
        uint32_t dropped;          // records lost (channel masked out doesn't count)
        uint16_t capacity;         // = CAPACITY
        uint16_t record_size;      // = 8
    };

    extern Control control;
    extern Record  ring[CAPACITY];

    void init();
    void apply();                  // after a host write to page 4
    void log(uint8_t ch, uint8_t val, uint32_t t_us, uint16_t aux = 0);   // ISR safe
}
