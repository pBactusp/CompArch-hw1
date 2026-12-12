#include "bp_api.h"

#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <string>

namespace {

int testsRun = 0;

void check(bool condition, const std::string& message) {
    ++testsRun;
    if (!condition) {
        std::cerr << "FAIL: " << message << '\n';
        std::exit(1);
    }
}

void initialize(unsigned entries = 4,
                unsigned historySize = 2,
                unsigned tagSize = 4,
                unsigned initialState = 3,
                bool globalHistory = false,
                bool globalTables = false,
                int share = 0) {
    check(BP_init(entries, historySize, tagSize, initialState,
                  globalHistory, globalTables, share) == 0,
          "BP_init succeeds");
}

bool predict(uint32_t pc, uint32_t expectedDst, const std::string& context) {
    uint32_t dst = 0xdeadbeefu;
    const bool taken = BP_predict(pc, &dst);
    check(dst == expectedDst, context + ": destination");
    return taken;
}

SIM_stats stats() {
    SIM_stats result = {};
    BP_GetStats(&result);
    return result;
}

uint32_t expectedSize(unsigned entries, unsigned historySize,
                      unsigned tagSize, bool globalHistory,
                      bool globalTables) {
    const uint32_t fsmBits = 2u * (1u << historySize);
    const uint32_t perEntry = tagSize + 30u + 1u
        + (globalHistory ? 0u : historySize)
        + (globalTables ? 0u : fsmBits);
    return entries * perEntry
        + (globalHistory ? historySize : 0u)
        + (globalTables ? fsmBits : 0u);
}

void testConfigurationMatrixAndColdMisses() {
    const unsigned entryCounts[] = {1, 2, 4, 8, 16, 32};

    for (unsigned entries : entryCounts) {
        for (unsigned history = 1; history <= 8; ++history) {
            for (unsigned initial = 0; initial <= 3; ++initial) {
                for (unsigned globalHistory = 0; globalHistory <= 1; ++globalHistory) {
                    for (unsigned globalTables = 0; globalTables <= 1; ++globalTables) {
                        for (int share = 0; share <= 2; ++share) {
                            const unsigned tagSize = 0;
                            initialize(entries, history, tagSize, initial,
                                       globalHistory != 0, globalTables != 0, share);

                            const SIM_stats initialStats = stats();
                            check(initialStats.br_num == 0,
                                  "stats start with zero branches");
                            check(initialStats.flush_num == 0,
                                  "stats start with zero flushes");
                            check(initialStats.size == expectedSize(
                                      entries, history, tagSize,
                                      globalHistory != 0, globalTables != 0),
                                  "reported storage size matches configuration");

                            // Probe every direct-mapped BTB slot before it has been filled.
                            for (unsigned slot = 0; slot < entries; ++slot) {
                                const uint32_t pc = 0x100u + 4u * slot;
                                check(!predict(pc, pc + 4u,
                                               "cold BTB miss predicts not-taken"),
                                      "cold BTB miss direction");
                            }
                            const SIM_stats afterMisses = stats();
                            check(afterMisses.br_num == 0 && afterMisses.flush_num == 0,
                                  "prediction calls alone do not affect update stats");
                        }
                    }
                }
            }
        }
    }
}

void testCounterTransitionsAndSaturation() {
    const uint32_t pc = 0x100u;
    const uint32_t target = 0x200u;

    // With local history and a shared table, repeated not-taken outcomes stay
    // at history index zero and exercise the lower saturation boundary.
    initialize(1, 1, 0, 1, false, true, 0); // WNT
    check(!predict(pc, pc + 4u, "first access misses"), "first access is not-taken");
    BP_update(pc, target, false, pc + 4u); // WNT -> SNT
    check(!predict(pc, pc + 4u, "WNT decrements to SNT"), "SNT predicts not-taken");
    BP_update(pc, target, false, pc + 4u); // SNT remains SNT
    check(!predict(pc, pc + 4u, "SNT saturates"), "lower FSM saturation holds");
    BP_update(pc, target, false, pc + 4u);

    // Exercise an upward transition and the upper saturation boundary.
    initialize(1, 1, 0, 2, false, true, 0); // WT
    check(!predict(pc, pc + 4u, "fresh entry misses"), "fresh miss direction");
    BP_update(pc, target, true, pc + 4u); // FSM[0]: WT -> ST, history=1
    check(predict(pc, target, "history index one starts at WT"),
          "WT predicts taken");
    BP_update(pc, target, false, target); // FSM[1]: WT -> WNT, history=0
    check(predict(pc, target, "FSM[0] is ST"), "ST predicts taken");
    BP_update(pc, target, true, target); // FSM[0] stays ST
    BP_update(pc, target, false, target); // FSM[1] -> SNT, history=0
    check(predict(pc, target, "ST upper saturation holds"),
          "upper FSM saturation remains taken");
}

void testBTBIndexingTargetsAndConflictReplacement() {
    initialize(2, 1, 2, 3, false, false, 0);
    const uint32_t pc0 = 0x100u; // index 0
    const uint32_t pc1 = 0x104u; // index 1
    const uint32_t pc0Conflict = 0x108u; // index 0, different tag
    const uint32_t target0 = 0x300u;
    const uint32_t target1 = 0x400u;
    const uint32_t targetConflict = 0x500u;

    BP_update(pc0, target0, true, pc0 + 4u);
    BP_update(pc1, target1, true, pc1 + 4u);
    check(predict(pc0, target0, "slot zero retains target"),
          "slot zero predicts taken");
    check(predict(pc1, target1, "slot one retains target"),
          "slot one predicts taken");

    BP_update(pc0Conflict, targetConflict, true, pc0Conflict + 4u);
    check(!predict(pc0, pc0 + 4u, "old tag misses after replacement"),
          "conflicting tag replaces prior branch");
    check(predict(pc0Conflict, targetConflict, "replacement has new target"),
          "replacement entry predicts taken");

    // A matching partial tag intentionally aliases, as specified for a short tag.
    initialize(1, 1, 1, 3, false, false, 0);
    const uint32_t aliasPc = 0x110u; // same index and tag as pc0 with one tag bit
    BP_update(pc0, target0, true, pc0 + 4u);
    check(predict(aliasPc, target0, "same partial tag aliases"),
          "partial-tag alias reuses stored entry");
}

bool runSharedTableScenario(bool globalTables) {
    initialize(2, 1, 2, 0, false, globalTables, 0); // SNT, no sharing
    const uint32_t a = 0x100u;
    const uint32_t b = 0x104u;
    const uint32_t target = 0x300u;

    predict(a, a + 4u, "branch A cold miss");
    BP_update(a, target, true, a + 4u); // history 0 FSM: SNT -> WNT
    BP_update(a, target, false, target); // history 1 FSM; A history returns to 0
    predict(b, b + 4u, "branch B cold miss");
    BP_update(b, target, true, b + 4u); // updates history-index-zero FSM
    return predict(a, globalTables ? target : a + 4u,
                   "branch A after B update");
}

void testLocalVersusGlobalTables() {
    check(runSharedTableScenario(true),
          "an update through another branch changes a global FSM table");
    check(!runSharedTableScenario(false),
          "an update through another branch does not change a local FSM table");
}

void testGlobalHistoryIsSharedAcrossBranches() {
    initialize(2, 1, 2, 2, true, false, 0); // WT, global history, local tables
    const uint32_t a = 0x100u;
    const uint32_t b = 0x104u;
    const uint32_t target = 0x300u;

    predict(a, a + 4u, "A cold miss");
    BP_update(a, target, false, a + 4u); // A FSM[0]: WT -> WNT, global history=0
    predict(b, b + 4u, "B cold miss");
    BP_update(b, target, true, b + 4u);  // B FSM[0]: WT -> ST, global history=1

    // A selects its local FSM[1] because the global history is now 1. That
    // state is still WT, unlike A's FSM[0] (WNT), so A predicts taken.
    check(predict(a, target, "A uses shared global history"),
          "global history selects the corresponding local FSM index");
}

void testGlobalHistoryAndTableWithSharingModes() {
    // Exercise each supported sharing selector with histories that move and wrap.
    for (int share = 0; share <= 2; ++share) {
        initialize(4, 2, 2, 1, true, true, share);
        const uint32_t pcs[] = {0x100u, 0x104u, 0x108u, 0x10cu};
        for (unsigned i = 0; i < 4; ++i) {
            const uint32_t pc = pcs[i];
            uint32_t dst = 0;
            const bool prediction = BP_predict(pc, &dst);
            check(!prediction && dst == pc + 4u,
                  "cold miss works with global history/table sharing mode");
            BP_update(pc, 0x300u + 4u * i, (i % 2) == 0, dst);
        }
        const SIM_stats s = stats();
        check(s.br_num == 4, "all sharing-mode updates counted");
    }
}

void testStatisticsAndReinitialization() {
    const uint32_t pc = 0x100u;
    const uint32_t target = 0x300u;
    initialize(1, 2, 1, 3, false, false, 0); // ST

    check(!predict(pc, pc + 4u, "cold miss destination"), "cold miss not-taken");
    BP_update(pc, target, true, pc + 4u); // missed taken branch: one flush
    check(predict(pc, target, "trained taken target"), "trained ST predicts taken");
    BP_update(pc, target, true, target); // correct
    check(predict(pc, target, "taken target remains available"), "taken remains predicted");
    BP_update(pc, target, false, target); // wrong direction

    SIM_stats s = stats();
    check(s.br_num == 3, "branch count increments once per update");
    check(s.flush_num == 2, "flush count records incorrect predictions");

    initialize(1, 1, 0, 0, false, false, 0);
    s = stats();
    check(s.br_num == 0 && s.flush_num == 0,
          "reinitialization resets branch and flush counts");
}

} // namespace

int main() {
    testConfigurationMatrixAndColdMisses();
    testCounterTransitionsAndSaturation();
    testBTBIndexingTargetsAndConflictReplacement();
    testLocalVersusGlobalTables();
    testGlobalHistoryIsSharedAcrossBranches();
    testGlobalHistoryAndTableWithSharingModes();
    testStatisticsAndReinitialization();

    std::cout << "PASS: " << testsRun << " checks\n";
    return 0;
}
