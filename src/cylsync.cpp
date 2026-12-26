// cylsync.cpp - see cylsync.hpp
#include "cylsync.hpp"

namespace cylsync
{
    Config config{};
    Status status{};
    VerdictHook verdict_hook = nullptr;

    namespace
    {
        bool     open_ = false;
        Pair     pair_ = PAIR_A;
        uint8_t  parity_ = 0;
        uint32_t t_open_ = 0;
        bool     seen_[2] = {};
        volatile bool expect_ = true;

        // Burn on `line` at `pair` in a revolution of `parity` -> which phase that implies.
        // Pair A: line 12 = cylinder 1 burned (p = parity), line 34 = cylinder 4 (p = parity^1).
        // Pair B: line 34 = cylinder 3 burned (p = parity), line 12 = cylinder 2 (p = parity^1).
        int8_t phase_from(Pair pair, uint8_t parity, Line line)
        {
            bool direct = (pair == PAIR_A) ? (line == LINE_12) : (line == LINE_34);
            return int8_t(direct ? parity : (parity ^ 1));
        }

        Line expected_line(Pair pair, uint8_t parity, int8_t phase)
        {
            bool direct = (parity & 1) == phase;
            if (pair == PAIR_A) return direct ? LINE_12 : LINE_34;
            return direct ? LINE_34 : LINE_12;
        }

        inline void verdict(uint8_t v, uint8_t cyl) { if (verdict_hook) verdict_hook(v, cyl); }

        void close_window()
        {
            if (!open_) return;
            open_ = false;
            bool s12 = seen_[LINE_12], s34 = seen_[LINE_34];

            if (s12 && s34) { status.ambiguous++; verdict(3, 0); return; }    // noise or both burned: no information

            if (status.state == State::Synced)
            {
                Line   exp = expected_line(pair_, parity_, status.phase);
                uint8_t cyl = firing_cylinder(pair_, parity_);
                if (seen_[exp])            { status.burns[cyl - 1]++; status.wrong = 0; status.silent = 0; verdict(0, cyl); }
                else if (s12 || s34)
                {
                    // The partner cylinder (on its exhaust stroke) "burned": phase looks wrong.
                    verdict(2, cyl);
                    if (++status.wrong >= config.wrong_to_lose)
                    {
                        status.losses++;
                        int8_t p = phase_from(pair_, parity_, s12 ? LINE_12 : LINE_34);
                        status.state = State::Candidate;
                        status.phase = -1;
                        status.candidate = p;           // start voting from the evidence we have
                        status.votes = 1;
                        status.wrong = 0;
                    }
                }
                else if (expect_)
                {
                    status.misfires[cyl - 1]++;            // one quiet cylinder: misfire, keep sync
                    verdict(1, cyl);
                    if (++status.silent >= config.silent_to_lose)
                    {
                        // A whole cycle with nothing burning: the phase is probably wrong
                        status.losses++;
                        status.silent_losses++;
                        verdict(4, cyl);
                        status.state = State::Unsynced;
                        status.phase = -1;
                        status.candidate = -1;
                        status.votes = 0;
                        status.wrong = 0;
                        status.silent = 0;
                    }
                }
                return;
            }

            if (!s12 && !s34) return;                          // nothing burned yet (cold crank)
            int8_t p = phase_from(pair_, parity_, s12 ? LINE_12 : LINE_34);
            verdict(5, 0);

            if (status.state == State::Candidate && p == status.candidate)
                status.votes++;
            else
            {
                status.state = State::Candidate;
                status.candidate = p;
                status.votes = 1;
            }

            if (status.votes >= config.votes_to_sync)
            {
                status.state = State::Synced;
                status.phase = p;
                status.wrong = 0;
                status.silent = 0;
                status.syncs++;
            }
        }
    }

    void reset()
    {
        open_ = false;
        seen_[0] = seen_[1] = false;
        if (status.state != State::Unsynced) status.resets++;
        status.state = State::Unsynced;
        status.phase = -1;
        status.candidate = -1;
        status.votes = 0;
        status.wrong = 0;
        status.silent = 0;
    }

    void expect_burns(bool on) { expect_ = on; }

    void on_spark(Pair pair, uint8_t rev_parity, uint32_t t_us)
    {
        close_window();                     // the previous window ends no later than the next spark
        open_   = true;
        pair_   = pair;
        parity_ = rev_parity & 1;
        t_open_ = t_us;
        seen_[0] = seen_[1] = false;
    }

    void on_edge(Line line, uint32_t t_us)
    {
        if (open_ && uint32_t(t_us - t_open_) > config.window_us) close_window();
        if (!open_) { status.late_edges++; return; }
        seen_[line] = true;
    }

    void poll(uint32_t t_us)
    {
        if (open_ && uint32_t(t_us - t_open_) > config.window_us) close_window();
    }

    uint8_t firing_cylinder(Pair pair, uint8_t rev_parity)
    {
        if (status.state != State::Synced) return 0;
        bool direct = (rev_parity & 1) == status.phase;
        if (pair == PAIR_A) return direct ? 1 : 4;
        return direct ? 3 : 2;
    }
}
