// cylsync.hpp - cylinder phase sync from the DI cassette's combustion lines
//
// The B204 has no cam sensor. The crank decoder knows angle within one revolution; this module
// works out which revolution of the 720 deg cycle we're in, the way Trionic 5 does it:
//
//   - While unsynced, sparks fire in wasted pairs: A = cylinders 1+4 (0 deg), B = 3+2 (180 deg).
//   - The cassette sends a B+ pulse a few us after a spark only if that cylinder actually burned:
//       pin 17 (PB0, TIM3_CH3) = cylinders 1/2,  pin 18 (PB1, TIM3_CH4) = cylinders 3/4.
//   - Each spark pair splits across the two lines, so every burn is a vote for one phase.
//
// Phase p: cylinder 1 is on its compression stroke at pair-A events in revolutions whose
// parity (crank::Status::revs & 1) equals p. Firing order 1-3-4-2.
//
// Pure logic, no hardware access: the capture ISR calls on_edge(), the spark scheduler calls
// on_spark(), the crank decoder calls reset() on sync loss. Host-tested in sim/tests/test_cylsync.cpp.
#pragma once
#include <cstdint>

namespace cylsync
{
    enum class State : uint8_t { Unsynced, Candidate, Synced };
    enum Line : uint8_t { LINE_12 = 0, LINE_34 = 1 };     // pin 17, pin 18
    enum Pair : uint8_t { PAIR_A = 0, PAIR_B = 1 };       // 1+4 at 0 deg, 3+2 at 180 deg

    struct Config
    {
        uint32_t window_us     = 3000;   // look for a combustion pulse this long after each spark
        uint8_t  votes_to_sync = 4;      // consecutive agreeing votes before committing to a phase
        uint8_t  wrong_to_lose = 3;      // consecutive wrong-line pulses before dropping sync
        uint8_t  silent_to_lose = 4;     // consecutive silent windows (fuel on) before dropping sync:
                                         // under sequential spark a wrong phase sparks the exhaust
                                         // stroke and nothing burns, so silence is the only clue
    };

    struct Status
    {
        State    state = State::Unsynced;
        int8_t   phase = -1;             // 0 or 1 once synced, -1 unknown
        int8_t   candidate = -1;         // phase being voted on
        uint8_t  votes = 0;              // agreeing votes for the candidate
        uint8_t  wrong = 0;              // consecutive wrong-line pulses while synced
        uint8_t  silent = 0;             // consecutive silent windows while synced and fuelled
        uint32_t silent_losses = 0;      // sync dropped by the silence rule
        uint32_t syncs = 0, losses = 0, resets = 0;
        uint32_t ambiguous = 0;          // both lines pulsed in one window
        uint32_t late_edges = 0;         // pulse with no open window
        uint32_t burns[4] = {};          // confirmed combustions per cylinder (synced only)
        uint32_t misfires[4] = {};       // expected cylinder stayed silent (synced only)
    };

    // Optional observer for each closed window (the trace). verdict: 0 burn, 1 misfire,
    // 2 wrong line, 3 ambiguous, 4 sync dropped by silence, 5 vote while not synced. cyl 1..4 or 0.
    using VerdictHook = void (*)(uint8_t verdict, uint8_t cyl);
    extern VerdictHook verdict_hook;

    extern Config config;
    extern Status status;

    void reset();                                               // crank sync lost / engine stopped
    void on_spark(Pair pair, uint8_t rev_parity, uint32_t t_us); // a spark pair was just released
    void on_edge(Line line, uint32_t t_us);                      // rising edge on pin 17 / 18
    void poll(uint32_t t_us);                                    // closes an expired window
    void expect_burns(bool on);      // scheduler: fuel is being delivered (silence means something)

    // Which cylinder (1..4) is on compression at this pair event. 0 while not synced.
    uint8_t firing_cylinder(Pair pair, uint8_t rev_parity);
}
