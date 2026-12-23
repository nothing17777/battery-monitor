// bms_tool: export logs for the dashboard, tune the filter, and print the report tables.
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "../sim/load.hpp"
#include "../sim/run.hpp"

using namespace bm;

namespace {

// Filter and thresholds were chosen on seeds 1..50. Reports use seeds 1000..1199.
int gFirstSeed = 1000;
int gSeeds = 200;

double guessErrorFor(int seed) { return seed % 2 ? 0.2 : -0.2; }  // wrong by 20 points

void tune(const Dbc& dbc) {
    std::printf("EKF grid on tuning seeds 1-20, matched model, 1800 s runs. RMSE in %% SoC.\n");
    std::printf("    qSoc        r   wrong-guess  exact-guess\n");
    for (double q : {1e-11, 1e-10, 1e-9, 1e-8, 1e-7})
        for (double r : {1e-4, 1e-3, 1e-2, 1e-1}) {
            ErrorStat wrong, exact;
            for (int seed = 1; seed <= 20; ++seed) {
                RunConfig c;
                c.sim.seed = seed;
                c.seconds = 1800;
                c.tuning.qSoc = q;
                c.tuning.r = r;
                exact.merge(run(dbc, c).ekf);
                c.guessError = guessErrorFor(seed);
                wrong.merge(run(dbc, c).ekf);
            }
            std::printf("%8.0e %8.0e %12.2f %12.2f\n", q, r, 100 * wrong.rmse(),
                        100 * exact.rmse());
        }
}

void reportSoc(const Dbc& dbc) {
    std::printf("SoC error, seeds %d-%d, 1800 s drive, %d cells. Percent SoC.\n", gFirstSeed,
                gFirstSeed + gSeeds - 1, kCells);
    std::printf("%-28s %9s %9s %9s %9s %11s\n", "case", "EKF rmse", "CC rmse", "EKF >300s",
                "CC >300s", "EKF worse");
    for (int variant = 0; variant < 4; ++variant) {
        const bool mismatch = variant >= 2;
        const bool wrongGuess = variant % 2 == 0;
        ErrorStat ekf, cc, ekfLate, ccLate;
        int worse = 0;
        for (int seed = gFirstSeed; seed < gFirstSeed + gSeeds; ++seed) {
            RunConfig c;
            c.sim.seed = seed;
            c.sim.mismatch = mismatch;
            c.seconds = 1800;
            c.guessError = wrongGuess ? guessErrorFor(seed) : 0.0;
            const RunResult r = run(dbc, c);
            ekf.merge(r.ekf);
            cc.merge(r.coulomb);
            ekfLate.merge(r.ekfLate);
            ccLate.merge(r.coulombLate);
            if (r.ekf.rmse() > r.coulomb.rmse()) ++worse;
        }
        char name[40];
        std::snprintf(name, sizeof name, "%s model, %s guess", mismatch ? "mismatched" : "matched",
                      wrongGuess ? "wrong" : "exact");
        std::printf("%-28s %9.2f %9.2f %9.2f %9.2f %7d/%d\n", name, 100 * ekf.rmse(),
                    100 * cc.rmse(), 100 * ekfLate.rmse(), 100 * ccLate.rmse(), worse, gSeeds);
    }
}

// Latency of one scenario over all seeds.
void latencyRow(const Dbc& dbc, const char* label, const SimConfig& base, double seconds) {
    Fault expected{};
    if (!expectedFault(base.scenario, expected)) return;
    std::vector<double> latency;
    int detected = 0, missed = 0, absent = 0, early = 0, otherFirst = 0;
    for (int seed = gFirstSeed; seed < gFirstSeed + gSeeds; ++seed) {
        RunConfig c;
        c.sim = base;
        c.sim.seed = seed;
        c.seconds = seconds;
        const RunResult r = run(dbc, c);
        const double at = r.raisedAt[static_cast<int>(expected)];
        for (double other : r.raisedAt)
            if (other >= 0.0 && (at < 0.0 || other < at)) {
                ++otherFirst;
                break;
            }
        // "early": noise tripped the fault before the true value crossed the limit, and the
        // contactors then opened, so the true value never did. No latency for those.
        if (at < 0.0) ++(r.onset < 0.0 ? absent : missed);
        else {
            ++detected;
            if (r.onset < 0.0) ++early;
            else latency.push_back(at - r.onset);
        }
    }
    std::sort(latency.begin(), latency.end());
    std::printf("%-22s %7d/%d %7d %7d %7d %11d", label, detected, gSeeds, missed, absent, early,
                otherFirst);
    if (latency.empty()) std::printf("%9s %9s %9s\n", "-", "-", "-");
    else
        std::printf("%9.1f %9.1f %9.1f\n", latency[latency.size() / 2], latency.front(),
                    latency.back());
}

void latencyHeader() {
    std::printf("%-22s %11s %7s %7s %7s %11s %9s %9s %9s\n", "scenario", "detected", "missed",
                "absent", "early", "other first", "median s", "min s", "max s");
}

void reportLatency(const Dbc& dbc) {
    std::printf("Detection latency, seeds %d-%d, 900 s runs.\n", gFirstSeed,
                gFirstSeed + gSeeds - 1);
    latencyHeader();
    for (int s = 0; s < kScenarioCount; ++s) {
        SimConfig c;
        c.scenario = static_cast<Scenario>(s);
        latencyRow(dbc, scenarioName(c.scenario), c, 900);
    }
}

void reportShort(const Dbc& dbc) {
    std::printf("Internal short resistance sweep, seeds %d-%d, 900 s runs (short starts at 120-180 s).\n",
                gFirstSeed, gFirstSeed + gSeeds - 1);
    latencyHeader();
    for (double ohms : {0.1, 0.2, 0.5, 1.0, 2.0}) {
        SimConfig c;
        c.scenario = Scenario::InternalShort;
        c.shortOhms = ohms;
        char label[32];
        std::snprintf(label, sizeof label, "short %.1f ohm", ohms);
        latencyRow(dbc, label, c, 900);
    }
}

void reportFalseAlarms(const Dbc& dbc) {
    struct Case {
        const char* name;
        Scenario scenario;
        bool mismatch;
        double startSoc, seconds;
    };
    const Case cases[] = {
        {"clean link", Scenario::Nominal, false, 0.90, 3600},
        {"1% loss + 1% corrupt", Scenario::NoisyLink, false, 0.90, 3600},
        {"mismatched model", Scenario::Nominal, true, 0.90, 3600},
        {"deep discharge to low", Scenario::Nominal, false, 0.45, 2400},
    };
    const int runs = gSeeds / 2;
    std::printf("False alarms, fault-free runs, seeds %d-%d.\n", gFirstSeed, gFirstSeed + runs - 1);
    std::printf("A run that faulted counts as justified only if a true cell value had already\n"
                "broken a voltage or temperature limit; every other fault is a false alarm.\n");
    std::printf("%-24s %6s %7s %10s %6s  %s\n", "case", "runs", "hours", "justified", "false",
                "first fault in the false-alarm runs");
    for (const Case& k : cases) {
        int alarmed = 0, justified = 0;
        std::array<int, kFaultCount> byFault{};
        long injected = 0, crc = 0, dropped = 0, lost = 0;
        for (int seed = gFirstSeed; seed < gFirstSeed + runs; ++seed) {
            RunConfig c;
            c.sim.scenario = k.scenario;
            c.sim.seed = seed;
            c.sim.mismatch = k.mismatch;
            c.sim.startSoc = k.startSoc;
            c.seconds = k.seconds;
            const RunResult r = run(dbc, c);
            injected += r.corrupted;
            crc += r.link.crcErrors;
            dropped += r.dropped;
            lost += r.link.lost;
            if (r.faults == 0) continue;
            int first = -1;
            for (int f = 0; f < kFaultCount; ++f)
                if (r.raisedAt[f] >= 0 && (first < 0 || r.raisedAt[f] < r.raisedAt[first]))
                    first = f;
            const bool limitFault = first <= static_cast<int>(Fault::OverTemp);
            if (limitFault && r.limitCrossedAt >= 0 && r.limitCrossedAt <= r.raisedAt[first]) {
                ++justified;
                continue;
            }
            ++alarmed;
            ++byFault[first];
        }
        std::printf("%-24s %6d %7.0f %10d %6d ", k.name, runs, runs * k.seconds / 3600, justified,
                    alarmed);
        for (int f = 0; f < kFaultCount; ++f)
            if (byFault[f]) std::printf(" %s:%d", faultName(static_cast<Fault>(f)), byFault[f]);
        std::printf("\n");
        if (k.scenario == Scenario::NoisyLink)
            std::printf("  frames corrupted %ld, rejected by CRC %ld; "
                        "frames dropped or rejected %ld, counted by rolling counter %ld\n",
                        injected, crc, dropped + injected, lost);
    }
}

// One JSON log per scenario, sampled every 2 s, for the dashboard.
bool exportLog(const Dbc& dbc, Scenario scenario, const char* directory) {
    char path[512];
    std::snprintf(path, sizeof path, "%s/%s.json", directory, scenarioName(scenario));
    std::FILE* out = std::fopen(path, "wb");
    if (!out) {
        std::fprintf(stderr, "cannot write %s\n", path);
        return false;
    }
    RunConfig c;
    c.sim.scenario = scenario;
    c.sim.seed = 1000;
    c.seconds = 900;
    c.guessError = -0.2;

    std::fprintf(out, "{\"name\":\"%s\",\"samples\":[", scenarioName(scenario));
    long step = 0;
    const char* separator = "";
    const RunResult r = run(dbc, c, [&](const Simulator& sim, const Bms& bms) {
        if (++step % 20 != 0) return;
        double truth = 0, ekf = 0, cc = 0;
        for (int i = 0; i < kCells; ++i) {
            truth += sim.cell(i).soc / kCells;
            ekf += bms.ekfSoc(i) / kCells;
            cc += bms.coulombSoc(i) / kCells;
        }
        // [time, current, soc, ekf, coulomb, state, faults, [volts], [temps]]
        std::fprintf(out, "%s\n[%.0f,%.1f,%.4f,%.4f,%.4f,%d,%u,[", separator, sim.time(),
                     bms.current(), truth, ekf, cc, static_cast<int>(bms.safety().state()),
                     bms.safety().faults());
        for (int i = 0; i < kCells; ++i)
            std::fprintf(out, "%s%.3f", i ? "," : "", bms.measurements().volts[i]);
        std::fprintf(out, "],[");
        for (int i = 0; i < kCells; ++i)
            std::fprintf(out, "%s%.1f", i ? "," : "", bms.measurements().temps[i]);
        std::fprintf(out, "]]");
        separator = ",";
    });

    // Fault-free scenarios inject nothing, so they get no cell or onset marker.
    Fault expected{};
    const bool faulty = expectedFault(scenario, expected);
    const bool cellFault = faulty && expected != Fault::CommTimeout;
    Simulator probe(dbc, c.sim);
    std::fprintf(out, "],\n\"faultCell\":%d,\"onset\":%.1f,\"events\":[",
                 cellFault ? probe.faultCell() : -1, r.onset);
    separator = "";
    for (int f = 0; f < kFaultCount; ++f)
        if (r.raisedAt[f] >= 0) {
            std::fprintf(out, "%s{\"t\":%.1f,\"fault\":\"%s\"}", separator, r.raisedAt[f],
                         faultName(static_cast<Fault>(f)));
            separator = ",";
        }
    std::fprintf(out, "]}\n");
    std::fclose(out);
    return true;
}

int usage() {
    std::fprintf(stderr,
                 "usage: bms_tool export <dir> | tune | soc | latency | short | false\n"
                 "       report commands accept: <firstSeed> <count>\n");
    return 2;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) return usage();
    Dbc dbc;
    if (!loadDbc("config/pack.dbc", dbc)) return 1;
    const char* command = argv[1];

    if (std::strcmp(command, "export") == 0) {
        if (argc < 3) return usage();
        for (int s = 0; s < kScenarioCount; ++s)
            if (!exportLog(dbc, static_cast<Scenario>(s), argv[2])) return 1;
        return 0;
    }
    if (argc == 4) {
        gFirstSeed = std::atoi(argv[2]);
        gSeeds = std::atoi(argv[3]);
    }
    if (gSeeds < 2) return usage();
    if (std::strcmp(command, "tune") == 0) tune(dbc);
    else if (std::strcmp(command, "soc") == 0) reportSoc(dbc);
    else if (std::strcmp(command, "latency") == 0) reportLatency(dbc);
    else if (std::strcmp(command, "short") == 0) reportShort(dbc);
    else if (std::strcmp(command, "false") == 0) reportFalseAlarms(dbc);
    else return usage();
    return 0;
}
