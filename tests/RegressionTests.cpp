// Regression test for the respawn world-state accumulation bug.
//
// Repeatedly invokes the same restart path used by death/respawn and the
// pause menu's "New Game" option (GameManager::simulateRestartForTesting(),
// which just calls the private startGameFullscreen()) and checks that the
// per-world-instance containers (roads, blockedPolygons, patrol zones,
// missions, derived intersections, crosswalks) are rebuilt to the same size
// every time rather than growing. Stable intersection/crosswalk counts also
// indirectly confirm IntersectionBuilder's road indices never go stale
// across a reset (a dangling-reference bug would show up as a crash or
// inconsistent counts here, not just silent corruption).
//
// This requires a real window/GL context (same as the game itself), so it
// is an integration-level check, not a headless unit test; run it on a
// machine/session with a display available, the same way oop2_ex04 runs.

#include "GameManager.h"
#include "ResourceInitializer.h"

#include <cstdlib>
#include <ctime>
#include <iostream>

#if defined(_WIN32)
#include <windows.h>
#include <psapi.h>
#else
#include <cstdio>
#endif

namespace {

// Current resident set size in KB, or 0 if it couldn't be determined.
// Used to sanity-check that repeated restarts don't balloon memory usage;
// not a precise leak detector (the allocator rarely returns memory to the
// OS immediately), just a coarse stability signal across cycles.
long currentRssKB() {
#if defined(_WIN32)
    PROCESS_MEMORY_COUNTERS info;
    if (GetProcessMemoryInfo(GetCurrentProcess(), &info, sizeof(info)))
        return static_cast<long>(info.WorkingSetSize / 1024);
    return 0;
#else
    std::FILE* f = std::fopen("/proc/self/status", "r");
    if (!f)
        return 0;
    long rssKB = 0;
    char line[256];
    while (std::fgets(line, sizeof(line), f)) {
        if (std::sscanf(line, "VmRSS: %ld kB", &rssKB) == 1)
            break;
    }
    std::fclose(f);
    return rssKB;
#endif
}

bool countsEqual(const GameManager::WorldStateCounts& a, const GameManager::WorldStateCounts& b) {
    return a.roads == b.roads &&
        a.blockedPolygons == b.blockedPolygons &&
        a.patrolZones == b.patrolZones &&
        a.missions == b.missions &&
        a.intersections == b.intersections &&
        a.crosswalks == b.crosswalks;
}

void printCounts(const GameManager::WorldStateCounts& c) {
    std::cout << "roads=" << c.roads
        << " blockedPolygons=" << c.blockedPolygons
        << " patrolZones=" << c.patrolZones
        << " missions=" << c.missions
        << " intersections=" << c.intersections
        << " crosswalks=" << c.crosswalks;
}

} // namespace

int main() {
    std::srand(static_cast<unsigned int>(std::time(nullptr)));

    constexpr int kCycles = 10;
    bool pass = true;

    try {
        ResourceInitializer::loadInitialResources();
        // The real game loads these via the Slideshow (Slideshow::run() calls
        // ResourceInitializer::loadGameResources()) right before the first
        // startGameFullscreen(); this test calls startGameFullscreen()
        // directly (via simulateRestartForTesting()) and skips the menu/
        // slideshow, so it must load them itself.
        ResourceInitializer::loadGameResources();
        GameManager game;

        GameManager::WorldStateCounts baseline;
        for (int i = 0; i < kCycles; ++i) {
            GameManager::WorldStateCounts counts = game.simulateRestartForTesting();
            long rssKB = currentRssKB();

            std::cout << "restart " << (i + 1) << "/" << kCycles << ": ";
            printCounts(counts);
            if (rssKB > 0)
                std::cout << " rssKB=" << rssKB;
            std::cout << '\n';

            if (i == 0) {
                baseline = counts;
            }
            else if (!countsEqual(counts, baseline)) {
                std::cerr << "FAIL: world-state counts diverged on restart " << (i + 1)
                    << " (expected ";
                printCounts(baseline);
                std::cerr << ", got ";
                printCounts(counts);
                std::cerr << ")\n";
                pass = false;
            }
        }

        if (pass) {
            std::cout << "PASS: world-state counts stable across " << kCycles
                << " restarts (";
            printCounts(baseline);
            std::cout << ")\n";
        }
    }
    catch (const std::exception& ex) {
        std::cerr << "FAIL: exception during regression test: " << ex.what() << '\n';
        pass = false;
    }

    return pass ? 0 : 1;
}
