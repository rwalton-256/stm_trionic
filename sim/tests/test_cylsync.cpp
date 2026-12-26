// test_cylsync.cpp - cranking / phase-sync unit tests for cylsync (host, no hardware)
//
// A tiny cranking model: sparks alternate pair A (start of each revolution) and pair B
// (half a revolution later). The cylinder that is really on compression may burn, and if it
// does, the cassette pulses its line a few hundred us after the spark.
#include "cylsync.hpp"
#include <cstdio>
#include <cstdlib>
#include <functional>

using namespace cylsync;

static int failures = 0;
#define CHECK(cond) do { if (!(cond)) { std::printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); failures++; } } while (0)

struct Crank
{
    int      true_phase;            // cylinder 1 on compression at pair A when parity == true_phase
    uint32_t t_us;
    uint32_t revs = 0;
    uint32_t rev_us = 300000;       // ~200 rpm cranking
    int      event = 0;             // even = pair A, odd = pair B

    explicit Crank(int phase, uint32_t t0 = 1000) : true_phase(phase), t_us(t0) {}

    uint8_t parity() const { return uint8_t(revs & 1); }
    Pair    pair()   const { return (event & 1) ? PAIR_B : PAIR_A; }

    // The cylinder truly on compression at this spark event (firing order 1-3-4-2).
    int true_cylinder() const
    {
        bool direct = parity() == true_phase;
        return pair() == PAIR_A ? (direct ? 1 : 4) : (direct ? 3 : 2);
    }
    static Line line_of(int cyl) { return (cyl == 1 || cyl == 2) ? LINE_12 : LINE_34; }
    static int  partner(int cyl) { return cyl == 1 ? 4 : cyl == 4 ? 1 : cyl == 3 ? 2 : 3; }

    // One spark event. burn(): does the compression cylinder burn? extra: optional extra edge.
    void step(bool burn, int burn_cyl_override = 0, uint32_t pulse_delay = 200,
              const std::function<void()>& extra = nullptr)
    {
        on_spark(pair(), parity(), t_us);
        if (burn)
        {
            int cyl = burn_cyl_override ? burn_cyl_override : true_cylinder();
            on_edge(line_of(cyl), t_us + pulse_delay);
        }
        if (extra) extra();
        poll(t_us + rev_us / 2 - 1);
        t_us += rev_us / 2;
        if (event & 1) revs++;
        event++;
    }
};

static void fresh() { config = Config{}; status = Status{}; reset(); status = Status{}; }

static void run(const char* name, void (*fn)())
{
    int before = failures;
    fresh();
    fn();
    std::printf("%s %s\n", failures == before ? "PASS" : "FAIL", name);
}

// --- cranking ----------------------------------------------------------------------------

static void cold_crank_syncs_phase0()
{
    Crank c(0);
    for (int i = 0; i < 3; i++) c.step(false);             // cold: no combustion yet
    CHECK(status.state == State::Unsynced);
    for (int i = 0; i < 3; i++) c.step(true);
    CHECK(status.state == State::Candidate && status.votes == 3);
    c.step(true);                                          // 4th agreeing vote
    CHECK(status.state == State::Synced);
    CHECK(status.phase == 0);
    CHECK(status.syncs == 1);
}

static void cold_crank_syncs_phase1()
{
    Crank c(1);
    for (int i = 0; i < 6; i++) c.step(true);
    CHECK(status.state == State::Synced);
    CHECK(status.phase == 1);
}

static void firing_cylinder_matches_truth_after_sync()
{
    for (int p = 0; p < 2; p++)
    {
        fresh();
        Crank c(p);
        for (int i = 0; i < 4; i++) c.step(true);
        CHECK(status.state == State::Synced);
        for (int i = 0; i < 8; i++)
        {
            CHECK(firing_cylinder(c.pair(), c.parity()) == c.true_cylinder());
            c.step(true);
        }
    }
}

static void firing_cylinder_zero_while_unsynced()
{
    CHECK(firing_cylinder(PAIR_A, 0) == 0);
    CHECK(firing_cylinder(PAIR_B, 1) == 0);
}

static void contradictory_vote_restarts_count()
{
    Crank c(0);
    c.step(true); c.step(true); c.step(true);               // 3 votes for phase 0
    c.step(true, Crank::partner(c.true_cylinder()));        // noise: partner line pulses
    CHECK(status.state == State::Candidate && status.candidate == 1 && status.votes == 1);
    for (int i = 0; i < 3; i++) c.step(true);
    CHECK(status.state == State::Candidate);                // count restarted, not synced yet
    c.step(true);
    CHECK(status.state == State::Synced && status.phase == 0);
}

static void pulse_outside_window_is_ignored()
{
    Crank c(0);
    for (int i = 0; i < 6; i++) c.step(true, 0, config.window_us + 500);   // every pulse too late
    CHECK(status.state == State::Unsynced);
    CHECK(status.late_edges == 6);
}

static void both_lines_in_one_window_gives_no_vote()
{
    Crank c(0);
    for (int i = 0; i < 6; i++)
    {
        int partner = Crank::partner(c.true_cylinder());
        uint32_t t = c.t_us;
        c.step(true, 0, 200, [&] { on_edge(Crank::line_of(partner), t + 250); });
    }
    CHECK(status.state == State::Unsynced);
    CHECK(status.ambiguous == 6);
}

static void intermittent_burns_still_sync()
{
    Crank c(1);
    bool pattern[] = { false, true, false, true, true, false, true };
    for (bool b : pattern) c.step(b);
    CHECK(status.state == State::Synced && status.phase == 1);   // silence never breaks the count
}

// --- running -------------------------------------------------------------------------------

static void misfires_counted_and_sync_kept()
{
    Crank c(0);
    for (int i = 0; i < 4; i++) c.step(true);
    CHECK(status.state == State::Synced);
    for (int i = 0; i < 40; i++) c.step(c.true_cylinder() != 3);   // cylinder 3 dead
    CHECK(status.state == State::Synced);
    CHECK(status.misfires[2] == 10);
    CHECK(status.misfires[0] == 0 && status.misfires[1] == 0 && status.misfires[3] == 0);
    CHECK(status.burns[0] == 10 && status.burns[1] == 10 && status.burns[3] == 10);
}

static void wrong_phase_drops_and_resyncs()
{
    Crank c(0);
    for (int i = 0; i < 4; i++) c.step(true);
    CHECK(status.state == State::Synced && status.phase == 0);
    c.true_phase = 1;                                      // e.g. the revolution count slipped
    c.step(true); c.step(true);
    CHECK(status.state == State::Synced && status.wrong == 2);
    c.step(true);                                          // third wrong-line pulse
    CHECK(status.state == State::Candidate && status.losses == 1);
    CHECK(firing_cylinder(PAIR_A, 0) == 0);
    for (int i = 0; i < 3; i++) c.step(true);
    CHECK(status.state == State::Synced && status.phase == 1 && status.syncs == 2);
}

static void single_wrong_pulse_does_not_drop_sync()
{
    Crank c(0);
    for (int i = 0; i < 4; i++) c.step(true);
    c.step(true, Crank::partner(c.true_cylinder()));
    c.step(true);
    CHECK(status.state == State::Synced && status.wrong == 0);
}

static void reset_clears_sync()
{
    Crank c(0);
    for (int i = 0; i < 4; i++) c.step(true);
    reset();
    CHECK(status.state == State::Unsynced && status.phase == -1 && status.resets == 1);
    CHECK(firing_cylinder(PAIR_A, 0) == 0);
}

static void survives_microsecond_timer_wrap()
{
    Crank c(1, 0xFFFFFFFFu - 400000u);                     // wraps during the first few events
    for (int i = 0; i < 4; i++) c.step(true);
    CHECK(status.state == State::Synced && status.phase == 1);
    CHECK(status.late_edges == 0);
}

int main()
{
    run("cold_crank_syncs_phase0", cold_crank_syncs_phase0);
    run("cold_crank_syncs_phase1", cold_crank_syncs_phase1);
    run("firing_cylinder_matches_truth_after_sync", firing_cylinder_matches_truth_after_sync);
    run("firing_cylinder_zero_while_unsynced", firing_cylinder_zero_while_unsynced);
    run("contradictory_vote_restarts_count", contradictory_vote_restarts_count);
    run("pulse_outside_window_is_ignored", pulse_outside_window_is_ignored);
    run("both_lines_in_one_window_gives_no_vote", both_lines_in_one_window_gives_no_vote);
    run("intermittent_burns_still_sync", intermittent_burns_still_sync);
    run("misfires_counted_and_sync_kept", misfires_counted_and_sync_kept);
    run("wrong_phase_drops_and_resyncs", wrong_phase_drops_and_resyncs);
    run("single_wrong_pulse_does_not_drop_sync", single_wrong_pulse_does_not_drop_sync);
    run("reset_clears_sync", reset_clears_sync);
    run("survives_microsecond_timer_wrap", survives_microsecond_timer_wrap);
    std::printf("%s (%d failure%s)\n", failures ? "FAILED" : "ALL PASSED", failures, failures == 1 ? "" : "s");
    return failures ? 1 : 0;
}
