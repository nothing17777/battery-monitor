#include <cmath>
#include <cstdio>

#include "../src/sim/load.hpp"
#include "../src/sim/run.hpp"
#include "test.hpp"

using namespace bm;

// These use tuning seeds; the numbers in the README come from seeds 1000 and up.
static void score(bool mismatch, double guessError, ErrorStat& ekf, ErrorStat& cc) {
    Dbc dbc;
    CHECK(loadDbc("config/pack.dbc", dbc));
    for (int seed = 1; seed <= 4; ++seed) {
        RunConfig c;
        c.sim.seed = static_cast<std::uint64_t>(seed);
        c.sim.mismatch = mismatch;
        c.guessError = seed % 2 ? guessError : -guessError;
        const RunResult r = run(dbc, c);
        CHECK(r.faults == 0);
        ekf.merge(r.ekfLate);
        cc.merge(r.coulombLate);
    }
}

TEST(ocv_curve_is_increasing_and_continuous) {
    for (double soc = -0.05; soc < 1.05; soc += 0.001) {
        CHECK(ocv(soc + 0.001) > ocv(soc));
        CHECK(ocv(soc + 0.001) - ocv(soc) < 0.01);
    }
}

TEST(filter_recovers_from_a_wrong_initial_guess) {
    ErrorStat ekf, cc;
    score(false, 0.2, ekf, cc);
    CHECK(ekf.rmse() < 0.015);
    CHECK(cc.rmse() > 0.18);  // coulomb counting can never recover
}

TEST(with_mismatched_parameters_the_filter_is_clearly_worse) {
    ErrorStat matched, matchedCc, off, offCc;
    score(false, 0.0, matched, matchedCc);
    score(true, 0.0, off, offCc);
    CHECK(off.rmse() > 3 * matched.rmse());  // the matched result flatters the filter
    CHECK(off.rmse() < 0.10);                // but it must not diverge
    CHECK(off.rmse() > offCc.rmse());        // and coulomb counting wins if the guess is right
}

TEST(a_seed_reproduces_a_run_exactly) {
    Dbc dbc;
    CHECK(loadDbc("config/pack.dbc", dbc));
    RunConfig c;
    c.sim.scenario = Scenario::NoisyLink;
    c.seconds = 120;
    const RunResult a = run(dbc, c), b = run(dbc, c);
    CHECK(a.ekf.sumSquares == b.ekf.sumSquares && a.dropped == b.dropped);
}
