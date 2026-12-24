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
#include "RoadAwareness.h"
#include "RoadNetworkContext.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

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
        a.crosswalks == b.crosswalks &&
        a.trafficLights == b.trafficLights;
}

void printCounts(const GameManager::WorldStateCounts& c) {
    std::cout << "roads=" << c.roads
        << " blockedPolygons=" << c.blockedPolygons
        << " patrolZones=" << c.patrolZones
        << " missions=" << c.missions
        << " intersections=" << c.intersections
        << " crosswalks=" << c.crosswalks
        << " trafficLights=" << c.trafficLights;
}

bool check(bool condition, const std::string& description) {
    if (!condition) {
        std::cerr << "FAIL: " << description << '\n';
        return false;
    }
    std::cout << "PASS: " << description << '\n';
    return true;
}

// Pedestrian::checkCollision() samples points along the exact movement
// segment and does a plain point-in-polygon test (CollisionUtils::
// isInsideBlockedPolygon) - the 'radius' it's passed is accepted but never
// actually used to inflate the check into a true capsule. So a fixed
// perpendicular margin here would be *more* conservative than the real
// game's own collision model, which backfires for a narrow crosswalk (e.g.
// a 25px-wide crossing): a margin wider than the crosswalk itself probes
// points in adjacent building footprints a pedestrian walking the
// centerline would never actually reach, reporting "blocked" when the real
// game would not. Mirror the real check instead: dense centerline sampling,
// no perpendicular offset, so "clear" here means precisely what it means to
// Pedestrian::checkCollision().
bool isSegmentClearOfBuildings(const GameManager& game, const sf::Vector2f& from, const sf::Vector2f& to) {
    sf::Vector2f delta = to - from;
    float dist = std::sqrt(delta.x * delta.x + delta.y * delta.y);
    int samples = std::max(2, static_cast<int>(dist / 4.f));
    for (int s = 0; s <= samples; ++s) {
        float t = static_cast<float>(s) / static_cast<float>(samples);
        sf::Vector2f p = from + delta * t;
        if (game.isPositionBlocked(p))
            return false;
    }
    return true;
}

// A straight approach path is only usable for a fully deterministic test if
// it stays off every road until right at the target crosswalk's doorstep -
// anywhere else it touches a road (even briefly, even if a lucky random
// backup-redirect would normally recover from it) makes the outcome depend
// on randomness, which is exactly what independent/deterministic test
// conditions must not do. 'allowRoadNearEndDist' exempts only the final
// stretch right next to 'to' (the crosswalk entry/exit point, which sits
// exactly on the road's edge by construction).
bool isApproachPathClear(const GameManager& game, const RoadNetworkContext& ctx,
    const sf::Vector2f& from, const sf::Vector2f& to, float allowRoadNearEndDist)
{
    if (!isSegmentClearOfBuildings(game, from, to))
        return false;
    sf::Vector2f delta = to - from;
    float dist = std::sqrt(delta.x * delta.x + delta.y * delta.y);
    int samples = std::max(2, static_cast<int>(dist / 4.f));
    for (int s = 0; s <= samples; ++s) {
        float t = static_cast<float>(s) / static_cast<float>(samples);
        float remaining = dist * (1.f - t);
        if (remaining <= allowRoadNearEndDist)
            continue;
        sf::Vector2f p = from + delta * t;
        if (RoadAwareness::findRoadAt(p, ctx) >= 0)
            return false;
    }
    return true;
}

// Searches a bounded grid of candidate spawn points (pushed out along
// 'outward', and sideways along 'lateral' to route around anything directly
// behind the crosswalk - e.g. a second, un-crosswalked road segment sharing
// the same axis) for one with a fully verified-clear straight-line path to
// 'entry'. Returns false if none is found within the grid, rather than
// falling back to an unverified guess.
bool findClearSpawnPoint(const GameManager& game, const RoadNetworkContext& ctx,
    const sf::Vector2f& entry, const sf::Vector2f& outward, const sf::Vector2f& lateral,
    sf::Vector2f& outSpawn)
{
    // outMag starts at 0 (a purely lateral approach, same position along the
    // crossing axis as 'entry') rather than skipping straight to a large
    // offset: a stacked series of un-crosswalked road segments running
    // along the same street (confirmed in the real map near one of the two
    // example crosswalks) can make *every* larger outward offset cross back
    // through one of them, while a purely lateral approach at (or very
    // near) entry's own position along that axis never needs to enter that
    // territory at all.
    for (float outMag = 0.f; outMag <= 400.f; outMag += 20.f) {
        for (float latMag = 0.f; latMag <= 320.f; latMag += 40.f) {
            for (float latSign = -1.f; latSign <= 1.f; latSign += 2.f) {
                if (latMag == 0.f && latSign > 0.f)
                    continue;
                if (outMag == 0.f && latMag == 0.f)
                    continue; // degenerate: spawning exactly at 'entry' itself
                sf::Vector2f candidate = entry + outward * outMag + lateral * (latSign * latMag);
                if (isApproachPathClear(game, ctx, candidate, entry, 20.f)) {
                    outSpawn = candidate;
                    return true;
                }
            }
        }
    }
    return false;
}

// Fallback for when no single straight line from any spawn point reaches
// 'aimPoint' while staying off every road: some junctions only let a
// candidate aim point resolve unambiguously to a road whose bounds are so
// large (spanning well beyond the junction itself) that approaching it from
// any real distance is "on that road" for most of the way, not just near
// the end - no straight line from far away can route around a road that
// wide. The fix is a short final hop: search a ring of waypoints *just
// inside* the near-end exemption radius around 'aimPoint' (every one still
// within the "final stretch, on-road is fine" allowance) for one that
// itself is off every road, then route the long first leg (spawn ->
// waypoint, which does need to be genuinely clear, via the existing search)
// to that waypoint instead of all the way to 'aimPoint'. Still fully
// deterministic: every candidate waypoint is fixed by geometry, searched in
// a fixed order.
bool findClearTwoLegPath(const GameManager& game, const RoadNetworkContext& ctx,
    const sf::Vector2f& aimPoint, const sf::Vector2f& outward, const sf::Vector2f& lateral,
    sf::Vector2f& outWaypoint, sf::Vector2f& outSpawn)
{
    constexpr float kNearEndExemption = 20.f;
    constexpr float kWaypointRadius = kNearEndExemption - 2.f; // stay safely inside the exemption
    constexpr int kDirections = 16;
    for (int i = 0; i < kDirections; ++i) {
        float angle = (2.f * 3.14159265f * static_cast<float>(i)) / static_cast<float>(kDirections);
        sf::Vector2f dir(std::cos(angle), std::sin(angle));
        sf::Vector2f waypoint = aimPoint + dir * kWaypointRadius;
        if (RoadAwareness::findRoadAt(waypoint, ctx) >= 0)
            continue; // not off-road itself, not a usable waypoint
        if (!isSegmentClearOfBuildings(game, waypoint, aimPoint))
            continue; // the final hop itself clips a building - buildings are never exempt

        sf::Vector2f spawnPos;
        if (!findClearSpawnPoint(game, ctx, waypoint, outward, lateral, spawnPos))
            continue;
        outWaypoint = waypoint;
        outSpawn = spawnPos;
        return true;
    }
    return false;
}

// Deterministically drives a single test pedestrian across one crosswalk in
// one direction (entry -> exit) and verifies it reaches the far side, not
// just that it engages the crosswalk. Fully independent of global rand()
// state: the approach path is pre-verified collision-free (both buildings
// and any non-target road), so the forced direction is reasserted every
// single frame while Wandering with no risk of ever triggering the
// building-collision backup-and-reroll (which is what consumes rand() and
// is what made earlier versions of this test depend on random luck). Once
// past Wandering, the state machine's own deterministic geometric steering
// (updateApproachingCrosswalk / updateCrossing) is in sole control.
//
// 'lateralHalfWidth' is half the crosswalk's own width along its lateral
// (non-crossing) axis, plus margin: aiming the Wandering approach straight
// at 'entry' walks directly into the crosswalk's covered footprint, which
// Pedestrian::updateWandering treats as an already-legal step (no road
// outside a crosswalk) and simply walks through without ever engaging
// ApproachingCrosswalk/Crossing at all - a real but silent way to safely
// cross that bypasses the very state machine this test needs to exercise.
// Aiming instead at a point offset sideways by more than the crosswalk's
// own width, but still squarely on the same road, guarantees the first
// road contact is *not* crosswalk-covered, which is exactly what triggers
// the formal approach-and-redirect logic; from there
// updateApproachingCrosswalk recomputes the true entry point from the
// pedestrian's actual position every frame, so this detour doesn't need to
// be aimed precisely.
struct CrossingAttemptResult {
    bool everCrossed = false;
    bool completed = false;
    // Fraction of the full entry->exit crossing distance covered by the
    // final position, measured as a projection onto the crossing axis (not
    // raw distance to the exit corner): updateCrossing's steering re-aims
    // at the exit point every frame with gradual turn-rate smoothing, which
    // can put a little lateral wobble into a long crossing's path and make
    // it exit a narrow road slightly early via the offRoad fallback rather
    // than landing exactly on the far corner. That is still a genuine,
    // complete crossing to the opposite side - checking "did it make it
    // most of the way across" is the semantically correct verification of
    // "reached the opposite sidewalk", not "landed within a few pixels of
    // one specific corner".
    float progressFraction = -1.f;
    bool fullySucceeded() const { return everCrossed && completed && progressFraction >= 0.75f; }
};

// Runs one full, deterministic attempt: spawns a test pedestrian at
// 'spawnPos' and drives it through 'waypoints' in order while Wandering
// (reasserted every single frame - each leg is pre-verified collision-free,
// so this can never fight a backup-redirect and keeps every leg a straight
// line), advancing to the next waypoint once within arrival distance of the
// current one, with the final waypoint being the aim point that triggers
// ApproachingCrosswalk. Records whether the pedestrian reached Crossing,
// then returned to Wandering (completed the crossing), and how far across
// the crossing it actually got. Once past Wandering, the state machine's
// own deterministic geometric steering (updateApproachingCrosswalk /
// updateCrossing) is in sole control - nothing here depends on rand().
//
// Multiple waypoints exist because a single straight line can't always
// reach a valid aim point while staying off every road: at some junctions,
// the only road segment a candidate aim point can unambiguously resolve to
// is itself surrounded by a *different* un-crosswalked segment on every
// straight approach from a given side, and the only way around is to
// travel laterally first (staying off all roads) before cutting in for a
// short final approach - still fully deterministic, just two or more fixed
// legs instead of one.
CrossingAttemptResult attemptOneCrossing(GameManager& game, const sf::Vector2f& spawnPos,
    const std::vector<sf::Vector2f>& waypoints, const sf::Vector2f& entry, const sf::Vector2f& exit)
{
    sf::Vector2f aimPoint = waypoints.back();
    std::size_t waypointIndex = 0;
    auto currentTarget = [&]() { return waypoints[waypointIndex]; };
    auto recomputeDir = [&](const sf::Vector2f& from) {
        sf::Vector2f toTarget = currentTarget() - from;
        float len = std::sqrt(toTarget.x * toTarget.x + toTarget.y * toTarget.y);
        return (len > 0.01f) ? toTarget / len : sf::Vector2f(1.f, 0.f);
    };

    sf::Vector2f aimDir = recomputeDir(spawnPos);

    PedestrianManager* pedManager = game.getPedestrianManager();
    pedManager->spawnPedestrian(spawnPos);
    Pedestrian* testPed = pedManager->getPedestrians().back().get();
    testPed->setDirectionForTesting(aimDir);

    const float dt = 0.1f;
    const int steps = 500; // 50 simulated seconds - generous for a pre-verified clear path
    const float kWaypointArrivalDistance = 15.f;
    CrossingAttemptResult result;
    for (int s = 0; s < steps; ++s) {
        if (testPed->getNavState() == PedestrianNavState::Wandering) {
            sf::Vector2f pos = testPed->getPosition();
            if (waypointIndex + 1 < waypoints.size()) {
                sf::Vector2f toCurrent = currentTarget() - pos;
                float distToCurrent = std::sqrt(toCurrent.x * toCurrent.x + toCurrent.y * toCurrent.y);
                if (distToCurrent < kWaypointArrivalDistance) {
                    ++waypointIndex;
                    aimDir = recomputeDir(pos);
                }
            }
            testPed->setDirectionForTesting(aimDir);
        }
        game.advanceSimulationForTesting(dt, 1);

        if (testPed->getNavState() == PedestrianNavState::Crossing)
            result.everCrossed = true;
        if (result.everCrossed && testPed->getNavState() == PedestrianNavState::Wandering) {
            result.completed = true;
            break;
        }
    }

    if (result.completed) {
        sf::Vector2f finalPos = testPed->getPosition();
        sf::Vector2f crossDelta = exit - entry;
        float crossLenSq = crossDelta.x * crossDelta.x + crossDelta.y * crossDelta.y;
        if (crossLenSq > 0.0001f) {
            float progress = ((finalPos.x - entry.x) * crossDelta.x + (finalPos.y - entry.y) * crossDelta.y) / crossLenSq;
            result.progressFraction = progress;
        }
    }
    return result;
}

bool testOneCrossingDirection(GameManager& game, const RoadNetworkContext& ctx,
    const sf::Vector2f& entry, const sf::Vector2f& exit, float lateralHalfWidth, const std::string& label)
{
    sf::Vector2f crossDelta = exit - entry;
    float crossLen = std::sqrt(crossDelta.x * crossDelta.x + crossDelta.y * crossDelta.y);
    if (crossLen < 0.01f)
        return check(false, label + ": degenerate crossing geometry");
    sf::Vector2f crossUnit = crossDelta / crossLen;
    sf::Vector2f outward = -crossUnit;
    sf::Vector2f lateral(-crossUnit.y, crossUnit.x);

    if (!isSegmentClearOfBuildings(game, entry, exit))
        return check(false, label + ": the crossing itself (entry to exit) is not clear of buildings");

    // Nudge a couple of pixels into the road before offsetting laterally:
    // 'entry' sits exactly on a road-segment boundary by construction (it's
    // a crosswalk corner), and real maps can have a second road segment
    // (or the next one over at a junction) whose edge differs from that
    // boundary by a fraction of a pixel. Querying exactly at the boundary
    // can resolve to the wrong segment on floating-point noise alone;
    // nudging inward removes that ambiguity without changing which road is
    // actually being approached.
    sf::Vector2f entryNudged = entry + crossUnit * 2.f;

    // Real intersections can have a second, un-crosswalked road segment
    // sitting just past one specific lateral side of a crosswalk (confirmed
    // for both example crosswalks in this map, on different sides each
    // time) - a pedestrian correctly refuses to cross it, which is exactly
    // what makes a single hardcoded lateral side unreliable here. Try both
    // well-defined candidate aim points in a fixed order and use whichever
    // one actually produces a fully verified, completed crossing. This
    // stays fully deterministic (no randomness) because every candidate's
    // outcome is 100% reproducible every single run - unlike the earlier
    // retry-based design this replaces, nothing here depends on the global
    // rand() stream, so there is nothing to get "lucky" or "unlucky" about.
    sf::Vector2f aimCandidates[2] = {
        entryNudged + lateral * lateralHalfWidth,
        entryNudged - lateral * lateralHalfWidth
    };

    CrossingAttemptResult best;
    bool anyAttemptRun = false;
    for (const sf::Vector2f& candidateAim : aimCandidates) {
        if (RoadAwareness::findRoadAt(candidateAim, ctx) < 0)
            continue;
        std::vector<sf::Vector2f> waypoints;
        sf::Vector2f spawnPos;
        if (findClearSpawnPoint(game, ctx, candidateAim, outward, lateral, spawnPos)) {
            waypoints = { candidateAim };
        }
        else {
            sf::Vector2f waypoint;
            if (!findClearTwoLegPath(game, ctx, candidateAim, outward, lateral, waypoint, spawnPos))
                continue;
            waypoints = { waypoint, candidateAim };
        }

        CrossingAttemptResult result = attemptOneCrossing(game, spawnPos, waypoints, entry, exit);
        anyAttemptRun = true;
        if (result.fullySucceeded()) {
            best = result;
            break;
        }
        // Keep the more informative partial result (further along) in case
        // both candidates end up failing, so the reported failure reason
        // reflects whichever attempt got closer rather than always the
        // last one tried.
        if (result.everCrossed && !best.everCrossed)
            best = result;
    }

    bool pass = check(anyAttemptRun,
        label + ": found at least one geometrically valid candidate approach to attempt (neither lateral side had a verified-clear path)");
    if (!anyAttemptRun)
        return pass;

    pass &= check(best.everCrossed, label + ": pedestrian entered the crosswalk (reached Crossing state) on at least one of the two deterministic approach candidates");
    pass &= check(best.completed, label + ": pedestrian finished crossing (returned to Wandering after Crossing)");
    if (best.completed) {
        pass &= check(best.progressFraction >= 0.75f,
            label + ": pedestrian covered at least 75% of the crossing distance, reaching the opposite sidewalk (actual progress "
            + std::to_string(best.progressFraction * 100.f) + "%)");
    }

    return pass;
}

// Phase 1 (pedestrian crosswalk awareness): for each real crosswalk in the
// loaded map, independently verifies a full, deterministic crossing in both
// directions (no retries - a failure here is a genuine finding, not
// something to average over). See testOneCrossingDirection for how
// determinism is achieved without touching any real gameplay randomness.
bool testCrosswalkApproachAndCrossing(GameManager& game) {
    bool pass = true;
    const auto& roads = game.getRoads();
    const auto& crosswalks = game.getCrosswalks();
    PedestrianManager* pedManager = game.getPedestrianManager();

    pass &= check(crosswalks.size() >= 2, "Crosswalk test: real map defines at least the two known crosswalks");
    pass &= check(pedManager != nullptr, "Crosswalk test: pedestrian manager exists");
    if (!pedManager)
        return pass;

    QuadTree<std::size_t> roadTree(sf::FloatRect(0.f, 0.f, 4640.f, 4672.f));
    for (std::size_t i = 0; i < roads.size(); ++i)
        roadTree.insert(roads[i].bounds, i);
    RoadNetworkContext ctx{ roads, crosswalks, roadTree };

    for (std::size_t i = 0; i < crosswalks.size(); ++i) {
        const sf::FloatRect& b = crosswalks[i].bounds;

        // A point far to the upper-left of the crosswalk is guaranteed to be
        // strictly closer to whichever of the two crossing endpoints has the
        // smaller coordinate (top edge for a horizontal road, left edge for
        // a vertical one) - see nearEntryPoint/farExitPoint's doc comments.
        sf::Vector2f farPoint(b.left - 10000.f, b.top - 10000.f);
        sf::Vector2f pA = RoadAwareness::nearEntryPoint(i, ctx, farPoint);
        sf::Vector2f pB = RoadAwareness::farExitPoint(i, ctx, farPoint);

        // The crosswalk's own dimension perpendicular to the crossing axis
        // (width for a vertical crossing, height for a horizontal one) -
        // see testOneCrossingDirection's comment on why the approach must
        // aim outside of it.
        bool verticalCrossing = std::abs(pB.y - pA.y) >= std::abs(pB.x - pA.x);
        float lateralWidth = verticalCrossing ? b.width : b.height;
        float lateralHalfWidth = lateralWidth / 2.f + 15.f;

        std::string labelA = "Crosswalk " + std::to_string(i) + " (direction A->B)";
        std::string labelB = "Crosswalk " + std::to_string(i) + " (direction B->A)";
        pass &= testOneCrossingDirection(game, ctx, pA, pB, lateralHalfWidth, labelA);
        pass &= testOneCrossingDirection(game, ctx, pB, pA, lateralHalfWidth, labelB);
    }

    return pass;
}

// Phase 1 safety-net invariant: across the ambient population (500
// pedestrians spawned at random positions that only avoid buildings, not
// roads - see GameFactory::createPedestrianManager), after running the
// simulation forward no pedestrian should ever be caught standing on a road
// outside a crosswalk while in the default Wandering state. The per-frame
// safety-net check in Pedestrian::update immediately switches such a
// pedestrian into ExitingRoad, so this should hold by construction; this
// test exists to catch a regression in that logic, not to re-derive it.
//
// Pedestrians currently backing away from a blocked step (getIsBackingUp())
// are excluded: Pedestrian::update() early-returns for that case before the
// Wandering safety-net check even runs (backing up is itself the existing,
// pre-Phase-1 recovery mechanism for any blocked step, building or road), so
// a pedestrian can be legitimately mid-backup - navState still Wandering,
// position still on the road it just bounced off of - at the instant this
// test samples state. That is a bounded, self-correcting transient (the
// same kind of transient a building collision has always produced), not an
// entrapment; excluding it is what keeps this test a check on the invariant
// rather than a flaky check on simulation timing.
bool testNoWanderingPedestrianIllegallyOnRoad(GameManager& game) {
    const auto& roads = game.getRoads();
    const auto& crosswalks = game.getCrosswalks();
    PedestrianManager* pedManager = game.getPedestrianManager();
    if (!pedManager)
        return check(false, "Safety-net test: pedestrian manager exists");

    QuadTree<std::size_t> roadTree(sf::FloatRect(0.f, 0.f, 4640.f, 4672.f));
    for (std::size_t i = 0; i < roads.size(); ++i)
        roadTree.insert(roads[i].bounds, i);
    RoadNetworkContext ctx{ roads, crosswalks, roadTree };

    auto findViolators = [&]() {
        std::vector<Pedestrian*> violators;
        for (const auto& ped : pedManager->getPedestrians()) {
            if (ped->getNavState() != PedestrianNavState::Wandering)
                continue;
            if (ped->getIsBackingUp())
                continue;
            sf::Vector2f pos = ped->getPosition();
            int roadIdx = RoadAwareness::findRoadAt(pos, ctx);
            if (roadIdx >= 0 && RoadAwareness::findCrosswalkCovering(pos, ctx) < 0)
                violators.push_back(ped.get());
        }
        return violators;
    };

    const float dt = 0.1f;
    const int steps = 100; // 10 simulated seconds across the full ambient population
    game.advanceSimulationForTesting(dt, steps);

    std::vector<Pedestrian*> violators = findViolators();

    // Several Approaching/Crossing/ExitingRoad transitions hand control back
    // to Wandering based on arrival/timeout without re-verifying legality in
    // that same call (see e.g. updateExitingRoad's comment on this) - by
    // design, because the Wandering safety-net check at the top of the next
    // update() call re-detects and corrects it immediately if still needed.
    // That means a pedestrian sampled at the exact instant one of those
    // transitions fires can show as a "violation" for one frame even though
    // the system is about to self-correct, not actually stuck. Advance one
    // more frame and only fail for pedestrians still violating afterward.
    for (int extra = 0; extra < 10 && !violators.empty(); ++extra) {
        game.advanceSimulationForTesting(dt, 1);
        violators = findViolators();
    }

    int violations = static_cast<int>(violators.size());

    return check(violations == 0,
        "Safety-net test: no Wandering pedestrian is illegally standing on a road ("
        + std::to_string(violations) + " violation(s) found)");
}

// Shared setup for the Phase 2 crosswalk-1 vehicle-yield tests below:
// resolves crosswalk 1 (the clean, single-road crosswalk) and its road's
// travel direction. Returns false (via the out-params left untouched) if
// anything needed isn't available, so callers can bail out with a single
// check().
bool resolveCrosswalk1(GameManager& game, const Crosswalk*& outCw, const RoadSegment*& outRoad,
    sf::Vector2f& outDirVec, sf::Vector2f& outCenter) {
    const auto& roads = game.getRoads();
    const auto& crosswalks = game.getCrosswalks();
    if (crosswalks.size() < 2)
        return false;
    const Crosswalk& cw = crosswalks[1];
    if (cw.roadIndex >= roads.size())
        return false;
    const RoadSegment& road = roads[cw.roadIndex];

    sf::Vector2f dirVec(0.f, 0.f);
    if (road.direction == "up") dirVec = { 0.f, -1.f };
    else if (road.direction == "down") dirVec = { 0.f, 1.f };
    else if (road.direction == "left") dirVec = { -1.f, 0.f };
    else if (road.direction == "right") dirVec = { 1.f, 0.f };
    if (dirVec.x == 0.f && dirVec.y == 0.f)
        return false;

    outCw = &cw;
    outRoad = &road;
    outDirVec = dirVec;
    outCenter = { cw.bounds.left + cw.bounds.width / 2.f, cw.bounds.top + cw.bounds.height / 2.f };

    // See setGameViewSizeForTesting's declaration comment: without this,
    // every test vehicle spawned near this crosswalk is "off-screen" by
    // default and liable to be silently destroyed-and-respawned elsewhere
    // the moment it stops for any reason other than crosswalk-yielding
    // (e.g. queuing behind another already-stopped test vehicle).
    game.setGameViewSizeForTesting({ 4000.f, 4000.f });
    game.setGameViewCenterForTesting(outCenter);
    return true;
}

// Keeps crosswalk-1 tests isolated from each other's leftover test
// vehicles: once a test is done with a vehicle it spawned, it just keeps
// driving indefinitely (nothing else in this file destroys/recycles it),
// and CarManager's inter-vehicle collision-avoidance check (checked before
// the crosswalk-yield check, in a small area around each vehicle) would
// otherwise treat an earlier test's leftover vehicle still lingering near
// crosswalk 1 as a nearby hazard for a later test's freshly-spawned one -
// a test-isolation confound, not a product bug. Moving it far from any
// real road removes it from every subsequent proximity query outright.
void parkVehicleFarAway(Vehicle* v) {
    if (v)
        v->setPosition({ -100000.f, -100000.f });
}

std::string oppositeDirection(const std::string& dir) {
    if (dir == "up") return "down";
    if (dir == "down") return "up";
    if (dir == "left") return "right";
    if (dir == "right") return "left";
    return "";
}

// Phase 2 (vehicle crosswalk yielding), full behavioral test: deterministically
// places a test vehicle on crosswalk 1's own road, pins a test pedestrian on
// the crosswalk itself, and verifies the vehicle (a) comes to a stop and
// reports isYieldingForCrosswalk() while the pedestrian occupies it, (b)
// never drives through the crosswalk while occupied, and (c) resumes driving
// on its own once the pedestrian is moved off it - no separate "resume"
// signal needed, matching how the stop is implemented (continuously
// refreshed only while the hazard persists, see CarManager::
// tryYieldForCrosswalk). Crosswalk 1 is used here rather than crosswalk 0
// because crosswalk 0 sits inside a real multi-road junction whose "owning"
// road segment is itself only tens of pixels long (see the extensive
// Phase 1 test notes on this same intersection) - not a reasonable place to
// deterministically position an approaching vehicle on a single road. This
// is a full exercise of the same underlying state machine as crosswalk 0,
// which is additionally checked (query-only, no vehicle simulation) in
// testCrosswalkOccupancyDetection below, and visually in the --smoke mode.
bool testVehicleYieldsForOccupiedCrosswalk(GameManager& game) {
    bool pass = true;
    const auto& roads = game.getRoads();
    const auto& crosswalks = game.getCrosswalks();
    CarManager* carManager = game.getCarManager();
    PedestrianManager* pedManager = game.getPedestrianManager();

    pass &= check(carManager != nullptr, "Vehicle-yield test: car manager exists");
    pass &= check(pedManager != nullptr, "Vehicle-yield test: pedestrian manager exists");
    pass &= check(crosswalks.size() >= 2, "Vehicle-yield test: real map defines at least the two known crosswalks");
    if (!carManager || !pedManager || crosswalks.size() < 2)
        return pass;

    const std::size_t cwIndex = 1; // the clean, single-road crosswalk (see comment above)
    const Crosswalk& cw = crosswalks[cwIndex];
    std::size_t roadIdx = cw.roadIndex;
    if (roadIdx >= roads.size())
        return check(false, "Vehicle-yield test: crosswalk's associated road index is out of range");
    const RoadSegment& road = roads[roadIdx];

    sf::Vector2f dirVec(0.f, 0.f);
    if (road.direction == "up") dirVec = { 0.f, -1.f };
    else if (road.direction == "down") dirVec = { 0.f, 1.f };
    else if (road.direction == "left") dirVec = { -1.f, 0.f };
    else if (road.direction == "right") dirVec = { 1.f, 0.f };
    pass &= check(dirVec.x != 0.f || dirVec.y != 0.f, "Vehicle-yield test: road has a recognized direction");
    if (dirVec.x == 0.f && dirVec.y == 0.f)
        return pass;

    sf::Vector2f cwCenter(cw.bounds.left + cw.bounds.width / 2.f, cw.bounds.top + cw.bounds.height / 2.f);
    // See setGameViewSizeForTesting's declaration comment: keeps this test's
    // vehicle "on screen" so it can never be silently destroyed-and-
    // respawned elsewhere if it ever stops for a reason other than
    // crosswalk-yielding (which is separately exempted from that check).
    game.setGameViewSizeForTesting({ 4000.f, 4000.f });
    game.setGameViewCenterForTesting(cwCenter);
    const float startOffset = 150.f; // outside the yield lookahead distance, so the approach is actually exercised
    sf::Vector2f startPos = cwCenter - dirVec * startOffset;

    pedManager->spawnPedestrian(cwCenter);
    Pedestrian* testPed = pedManager->getPedestrians().back().get();

    Vehicle* testVehicle = carManager->spawnVehicleForTesting(roadIdx, 0, startPos, road.direction);
    pass &= check(testVehicle != nullptr, "Vehicle-yield test: test vehicle spawned successfully");
    if (!testVehicle)
        return pass;

    const float dt = 0.1f;
    const int approachSteps = 150; // 15 simulated seconds - generous for a 150px approach at AI cruising speed
    bool everYielded = false;
    bool droveThroughWhileOccupied = false;
    for (int s = 0; s < approachSteps; ++s) {
        testPed->setPosition(cwCenter); // keep the pedestrian pinned on the crosswalk throughout this phase
        game.advanceSimulationForTesting(dt, 1);

        if (testVehicle->isYieldingForCrosswalk())
            everYielded = true;

        sf::Vector2f toVehicle = testVehicle->getPosition() - cwCenter;
        float progressPastCenter = toVehicle.x * dirVec.x + toVehicle.y * dirVec.y;
        if (progressPastCenter > cw.bounds.width / 2.f + cw.bounds.height / 2.f) // past the crosswalk's far side
            droveThroughWhileOccupied = true;
    }

    pass &= check(everYielded, "Vehicle-yield test: vehicle reports yielding while the crosswalk is occupied");
    pass &= check(!droveThroughWhileOccupied, "Vehicle-yield test: vehicle never drove through the occupied crosswalk");

    // Clear the crossing and confirm the vehicle resumes on its own. Moving
    // the pedestrian away does not immediately clear occupancy by itself:
    // getCrosswalkOccupancy() also treats ApproachingCrosswalk/Crossing nav
    // states targeting this crosswalk as occupying it regardless of literal
    // position (see PedestrianManager::getCrosswalkOccupancy) - deliberately,
    // so a pedestrian doesn't flicker a vehicle's yield on/off from minor
    // position jitter near a crosswalk's edge. That nav state only clears
    // once Pedestrian's own kMaxNavStateSeconds (10s) safety-valve abandons
    // the stuck approach/cross, so this waits comfortably longer than that
    // rather than assuming an immediate clear.
    sf::Vector2f farAway = cwCenter + dirVec * 5000.f;

    bool resumed = false;
    const int resumeSteps = 250; // 25 simulated seconds - well past the 10s nav-state abandon timeout
    for (int s = 0; s < resumeSteps && !resumed; ++s) {
        testPed->setPosition(farAway);
        game.advanceSimulationForTesting(dt, 1);
        if (!testVehicle->isYieldingForCrosswalk() && testVehicle->getSpeed() > 10.f)
            resumed = true;
    }
    pass &= check(resumed, "Vehicle-yield test: vehicle resumes driving once the crossing clears");

    parkVehicleFarAway(testVehicle);
    return pass;
}

// Phase 2, occupancy-detection-only check for crosswalk 0: unlike
// testVehicleYieldsForOccupiedCrosswalk above, this does not simulate a
// vehicle driving on crosswalk 0's own (very short, junction-internal)
// road segment - it only verifies that a pedestrian standing on crosswalk 0
// is correctly reported as occupying it, and that
// RoadAwareness::findOccupiedCrosswalkAhead correctly finds it both via its
// own tagged road and via the other road it physically overlaps at the
// junction (mirroring the fix already covered in
// RoadAwarenessTests.cpp's Case 3b/7, but against the real map's geometry
// rather than a synthetic one).
bool testCrosswalkOccupancyDetection(GameManager& game) {
    bool pass = true;
    const auto& roads = game.getRoads();
    const auto& crosswalks = game.getCrosswalks();
    PedestrianManager* pedManager = game.getPedestrianManager();
    if (!pedManager || crosswalks.empty())
        return check(false, "Occupancy-detection test: pedestrian manager and crosswalks are available");

    const std::size_t cwIndex = 0;
    const Crosswalk& cw = crosswalks[cwIndex];
    sf::Vector2f cwCenter(cw.bounds.left + cw.bounds.width / 2.f, cw.bounds.top + cw.bounds.height / 2.f);
    pass &= check(cw.roadIndex < roads.size(), "Occupancy-detection test: crosswalk 0's tagged road index is in range");
    if (cw.roadIndex >= roads.size())
        return pass;
    const RoadSegment& ownRoad = roads[cw.roadIndex];

    sf::Vector2f dirVec(0.f, 0.f);
    if (ownRoad.direction == "up") dirVec = { 0.f, -1.f };
    else if (ownRoad.direction == "down") dirVec = { 0.f, 1.f };
    else if (ownRoad.direction == "left") dirVec = { -1.f, 0.f };
    else if (ownRoad.direction == "right") dirVec = { 1.f, 0.f };
    pass &= check(dirVec.x != 0.f || dirVec.y != 0.f, "Occupancy-detection test: crosswalk 0's road has a recognized direction");
    if (dirVec.x == 0.f && dirVec.y == 0.f)
        return pass;

    // Not checking "unoccupied before" here: this reuses the same live world
    // as the Phase 1 tests above, with an ambient population of pedestrians
    // still moving around it, so some other pedestrian legitimately being on
    // crosswalk 0 at this exact moment is possible and not a bug - the
    // synthetic unit test (RoadAwarenessTests.cpp Case 7) already covers the
    // "unoccupied -> not flagged" case deterministically. This only checks
    // the one thing placing a pedestrian here can deterministically
    // guarantee regardless of ambient state: occupancy becomes true.

    pedManager->spawnPedestrian(cwCenter);
    std::vector<bool> afterOccupied = pedManager->getCrosswalkOccupancy(crosswalks);
    pass &= check(cwIndex < afterOccupied.size() && afterOccupied[cwIndex],
        "Occupancy-detection test: crosswalk 0 is reported occupied once a pedestrian stands on it");

    QuadTree<std::size_t> roadTree(sf::FloatRect(0.f, 0.f, 4640.f, 4672.f));
    for (std::size_t i = 0; i < roads.size(); ++i)
        roadTree.insert(roads[i].bounds, i);
    RoadNetworkContext ctx{ roads, crosswalks, roadTree };

    // Approach from 60px back along the road's own travel direction, the
    // same "vehicle driving toward the crosswalk" scenario
    // findOccupiedCrosswalkAhead is meant to answer, rather than an
    // arbitrary/unrelated direction.
    sf::Vector2f approachFrom = cwCenter - dirVec * 60.f;
    float dist = -1.f;
    int foundViaOwnRoad = RoadAwareness::findOccupiedCrosswalkAhead(
        approachFrom, dirVec, cw.roadIndex, ctx, afterOccupied, 200.f, dist);
    pass &= check(foundViaOwnRoad == static_cast<int>(cwIndex),
        "Occupancy-detection test: occupied crosswalk 0 found via its own tagged road");

    return pass;
}

// Phase 2 finalization: multiple pedestrians simultaneously occupying the
// same crosswalk. Confirms occupancy reflects all of them (not just the
// first found), that an approaching vehicle still yields correctly with
// several hazards present at once, and that occupancy only clears once
// every one of them has actually left (via the same nav-state-timeout
// margin already established in testVehicleYieldsForOccupiedCrosswalk) -
// not as soon as any single one does.
bool testMultiplePedestriansOnCrosswalk(GameManager& game) {
    bool pass = true;
    const Crosswalk* cw = nullptr;
    const RoadSegment* road = nullptr;
    sf::Vector2f dirVec, cwCenter;
    pass &= check(resolveCrosswalk1(game, cw, road, dirVec, cwCenter),
        "Multi-pedestrian test: crosswalk 1 and its road are resolvable");
    if (!cw || !road)
        return pass;

    PedestrianManager* pedManager = game.getPedestrianManager();
    CarManager* carManager = game.getCarManager();
    pass &= check(pedManager != nullptr && carManager != nullptr,
        "Multi-pedestrian test: pedestrian and car managers exist");
    if (!pedManager || !carManager)
        return pass;

    // Spread 3 pedestrians across the crosswalk's own long axis (the axis
    // perpendicular to the road's travel direction) rather than stacking
    // them on a single point, so this is meaningfully "multiple
    // pedestrians on the crosswalk" rather than one position occupied
    // three times.
    sf::Vector2f lateral = (std::abs(dirVec.x) > std::abs(dirVec.y))
        ? sf::Vector2f(0.f, 1.f) : sf::Vector2f(1.f, 0.f);
    float lateralSpan = (std::abs(dirVec.x) > std::abs(dirVec.y)) ? cw->bounds.height : cw->bounds.width;
    float spread = std::min(lateralSpan * 0.3f, 15.f);

    std::vector<sf::Vector2f> pedSpots = {
        cwCenter - lateral * spread,
        cwCenter,
        cwCenter + lateral * spread
    };
    for (const auto& spot : pedSpots)
        pedManager->spawnPedestrian(spot);

    const auto& allPeds = pedManager->getPedestrians();
    std::vector<Pedestrian*> testPeds;
    for (std::size_t i = allPeds.size() - pedSpots.size(); i < allPeds.size(); ++i)
        testPeds.push_back(allPeds[i].get());

    const auto& crosswalksRef = game.getCrosswalks();
    std::vector<bool> occupied = pedManager->getCrosswalkOccupancy(crosswalksRef);
    pass &= check(occupied.size() > 1 && occupied[1],
        "Multi-pedestrian test: crosswalk reports occupied with 3 pedestrians placed on it");

    sf::Vector2f startPos = cwCenter - dirVec * 150.f;
    Vehicle* vehicle = carManager->spawnVehicleForTesting(cw->roadIndex, 0, startPos, road->direction);
    pass &= check(vehicle != nullptr, "Multi-pedestrian test: test vehicle spawned successfully");
    if (!vehicle)
        return pass;

    const float dt = 0.1f;
    bool everYielded = false;
    bool droveThrough = false;
    for (int s = 0; s < 150; ++s) {
        for (std::size_t i = 0; i < testPeds.size(); ++i)
            testPeds[i]->setPosition(pedSpots[i]);
        game.advanceSimulationForTesting(dt, 1);
        if (vehicle->isYieldingForCrosswalk())
            everYielded = true;
        sf::Vector2f toVehicle = vehicle->getPosition() - cwCenter;
        float progress = toVehicle.x * dirVec.x + toVehicle.y * dirVec.y;
        if (progress > cw->bounds.width / 2.f + cw->bounds.height / 2.f)
            droveThrough = true;
    }
    pass &= check(everYielded, "Multi-pedestrian test: vehicle yields with multiple pedestrians present");
    pass &= check(!droveThrough, "Multi-pedestrian test: vehicle never drove through with multiple pedestrians present");

    // Move only the first two away, keep the third pinned: occupancy must
    // still read true (the crosswalk is not "clear" just because some of
    // its occupants left).
    sf::Vector2f farAway = cwCenter + dirVec * 5000.f;
    testPeds[0]->setPosition(farAway);
    testPeds[1]->setPosition(farAway);
    for (int s = 0; s < 10; ++s) {
        testPeds[2]->setPosition(pedSpots[2]);
        game.advanceSimulationForTesting(dt, 1);
    }
    std::vector<bool> stillOccupied = pedManager->getCrosswalkOccupancy(crosswalksRef);
    pass &= check(stillOccupied.size() > 1 && stillOccupied[1],
        "Multi-pedestrian test: crosswalk remains occupied while even one pedestrian is still on it");

    // Now clear all three and confirm the vehicle resumes once every
    // pedestrian's nav state has actually abandoned the crossing.
    bool resumed = false;
    for (int s = 0; s < 250 && !resumed; ++s) {
        for (auto* p : testPeds)
            p->setPosition(farAway);
        game.advanceSimulationForTesting(dt, 1);
        if (!vehicle->isYieldingForCrosswalk() && vehicle->getSpeed() > 10.f)
            resumed = true;
    }
    pass &= check(resumed, "Multi-pedestrian test: vehicle resumes once all pedestrians have cleared");

    parkVehicleFarAway(vehicle);
    return pass;
}

// Phase 2 finalization: two vehicles approaching the same occupied
// crosswalk from opposite directions on the same road. Both must detect
// and yield for the hazard independently (tryYieldForCrosswalk derives
// each vehicle's own travel direction and road position purely from that
// vehicle - see its declaration comment - so this exercises that there is
// no shared/one-vehicle-only state that would let the second vehicle slip
// through), and neither should deadlock the other (stopping is a timed,
// self-refreshing brake, not a mutual wait).
bool testOpposingVehiclesBothYield(GameManager& game) {
    bool pass = true;
    const Crosswalk* cw = nullptr;
    const RoadSegment* road = nullptr;
    sf::Vector2f dirVec, cwCenter;
    pass &= check(resolveCrosswalk1(game, cw, road, dirVec, cwCenter),
        "Opposing-traffic test: crosswalk 1 and its road are resolvable");
    if (!cw || !road)
        return pass;

    std::string oppositeDir = oppositeDirection(road->direction);
    pass &= check(!oppositeDir.empty(), "Opposing-traffic test: road direction has a known opposite");
    if (oppositeDir.empty())
        return pass;

    PedestrianManager* pedManager = game.getPedestrianManager();
    CarManager* carManager = game.getCarManager();
    pass &= check(pedManager != nullptr && carManager != nullptr,
        "Opposing-traffic test: pedestrian and car managers exist");
    if (!pedManager || !carManager)
        return pass;

    pedManager->spawnPedestrian(cwCenter);
    Pedestrian* testPed = pedManager->getPedestrians().back().get();

    // Vehicle A approaches in the road's own direction from behind;
    // vehicle B approaches from the far side, traveling the opposite way.
    sf::Vector2f startA = cwCenter - dirVec * 150.f;
    sf::Vector2f startB = cwCenter + dirVec * 150.f;
    Vehicle* vehicleA = carManager->spawnVehicleForTesting(cw->roadIndex, 0, startA, road->direction);
    Vehicle* vehicleB = carManager->spawnVehicleForTesting(cw->roadIndex, 0, startB, oppositeDir);
    pass &= check(vehicleA != nullptr && vehicleB != nullptr,
        "Opposing-traffic test: both test vehicles spawned successfully");
    if (!vehicleA || !vehicleB)
        return pass;

    const float dt = 0.1f;
    bool aYielded = false, bYielded = false;
    bool aDroveThrough = false, bDroveThrough = false;
    for (int s = 0; s < 150; ++s) {
        testPed->setPosition(cwCenter);
        game.advanceSimulationForTesting(dt, 1);
        if (vehicleA->isYieldingForCrosswalk()) aYielded = true;
        if (vehicleB->isYieldingForCrosswalk()) bYielded = true;

        sf::Vector2f toA = vehicleA->getPosition() - cwCenter;
        if (toA.x * dirVec.x + toA.y * dirVec.y > cw->bounds.width / 2.f + cw->bounds.height / 2.f)
            aDroveThrough = true;
        sf::Vector2f toB = vehicleB->getPosition() - cwCenter;
        if (-(toB.x * dirVec.x + toB.y * dirVec.y) > cw->bounds.width / 2.f + cw->bounds.height / 2.f)
            bDroveThrough = true;
    }
    pass &= check(aYielded, "Opposing-traffic test: vehicle approaching in the road's own direction yields");
    pass &= check(bYielded, "Opposing-traffic test: vehicle approaching from the opposite direction yields");
    pass &= check(!aDroveThrough && !bDroveThrough, "Opposing-traffic test: neither vehicle drove through the occupied crosswalk");

    sf::Vector2f farAway = cwCenter + dirVec * 5000.f;
    bool bothResumed = false;
    for (int s = 0; s < 250 && !bothResumed; ++s) {
        testPed->setPosition(farAway);
        game.advanceSimulationForTesting(dt, 1);
        bool aOk = !vehicleA->isYieldingForCrosswalk() && vehicleA->getSpeed() > 10.f;
        bool bOk = !vehicleB->isYieldingForCrosswalk() && vehicleB->getSpeed() > 10.f;
        if (aOk && bOk)
            bothResumed = true;
    }
    pass &= check(bothResumed, "Opposing-traffic test: both vehicles resume once the crossing clears, without deadlocking each other");

    parkVehicleFarAway(vehicleA);
    parkVehicleFarAway(vehicleB);
    return pass;
}

// Phase 2 finalization: several vehicles side by side (simulating distinct
// lanes of the same road) all approaching the same occupied crosswalk must
// all yield independently - the per-vehicle loop in CarManager::updateImpl
// evaluates each vehicle on its own, but this confirms that explicitly
// rather than just assuming it from reading the loop.
bool testMultipleLanesAllYield(GameManager& game) {
    bool pass = true;
    const Crosswalk* cw = nullptr;
    const RoadSegment* road = nullptr;
    sf::Vector2f dirVec, cwCenter;
    pass &= check(resolveCrosswalk1(game, cw, road, dirVec, cwCenter),
        "Multi-lane test: crosswalk 1 and its road are resolvable");
    if (!cw || !road)
        return pass;

    PedestrianManager* pedManager = game.getPedestrianManager();
    CarManager* carManager = game.getCarManager();
    pass &= check(pedManager != nullptr && carManager != nullptr,
        "Multi-lane test: pedestrian and car managers exist");
    if (!pedManager || !carManager)
        return pass;

    pedManager->spawnPedestrian(cwCenter);
    Pedestrian* testPed = pedManager->getPedestrians().back().get();

    // Three lateral offsets standing in for three lanes of the same road,
    // all heading the same direction. Also staggered longitudinally (each
    // starting a bit farther back than the last) so the three test
    // vehicles' own sprites never sit close enough to trip CarManager's
    // *inter-vehicle* collision-avoidance (stopForSeconds(1.f) for nearby
    // vehicles, checked before the crosswalk-yield check and otherwise a
    // confound this test doesn't care about) against each other - a small
    // lateral-only offset with identical starting distance left all three
    // within that check's query box.
    sf::Vector2f lateral = (std::abs(dirVec.x) > std::abs(dirVec.y))
        ? sf::Vector2f(0.f, 1.f) : sf::Vector2f(1.f, 0.f);
    // Clamped to the road's own cross-section so an offset "lane" vehicle
    // still lands within road->bounds - RoadAwareness::findRoadAt (which
    // tryYieldForCrosswalk relies on) requires the vehicle's literal
    // position to be inside the road rectangle. Deliberately pushed close
    // to that limit (rather than a conservative, narrower offset): all
    // three lanes independently converge toward the same ~90-100px-before-
    // the-crosswalk stopping line regardless of starting distance (that's
    // where tryYieldForCrosswalk's own lookahead triggers), so a too-narrow
    // lateral gap would leave them within CarManager's inter-vehicle
    // collision-avoidance range of each other once stopped side by side -
    // which, now that this crosswalk-1 test cluster sits inside the
    // generously-sized test view set by resolveCrosswalk1, no longer risks
    // the silent destroy-and-respawn confound, but would still make a lane
    // stop because of its queued neighbor rather than the crosswalk itself.
    float roadCrossSpan = (std::abs(dirVec.x) > std::abs(dirVec.y)) ? road->bounds.height : road->bounds.width;
    const float laneOffset = (roadCrossSpan / 2.f) * 0.85f; // stays inside the road's half-width, with a margin
    const float longitudinalStagger = 60.f;
    std::vector<Vehicle*> vehicles;
    int laneNum = 0;
    for (float off : { -laneOffset, 0.f, laneOffset }) {
        float backDistance = 150.f + laneNum * longitudinalStagger;
        sf::Vector2f start = cwCenter - dirVec * backDistance + lateral * off;
        Vehicle* v = carManager->spawnVehicleForTesting(cw->roadIndex, 0, start, road->direction);
        vehicles.push_back(v);
        ++laneNum;
    }
    pass &= check(vehicles.size() == 3 && vehicles[0] && vehicles[1] && vehicles[2],
        "Multi-lane test: all three lane test vehicles spawned successfully");
    if (vehicles.size() != 3 || !vehicles[0] || !vehicles[1] || !vehicles[2])
        return pass;

    const float dt = 0.1f;
    std::vector<bool> everYielded(3, false);
    std::vector<bool> droveThrough(3, false);
    for (int s = 0; s < 150; ++s) {
        testPed->setPosition(cwCenter);
        game.advanceSimulationForTesting(dt, 1);
        for (int i = 0; i < 3; ++i) {
            if (vehicles[i]->isYieldingForCrosswalk())
                everYielded[i] = true;
            sf::Vector2f toV = vehicles[i]->getPosition() - cwCenter;
            float prog = toV.x * dirVec.x + toV.y * dirVec.y;
            if (prog > cw->bounds.width / 2.f + cw->bounds.height / 2.f)
                droveThrough[i] = true;
        }
    }
    // All three lanes independently converge toward the same ~90-100px-
    // before-the-crosswalk stopping line (tryYieldForCrosswalk's lookahead
    // is purely a function of each vehicle's own distance to the
    // crosswalk, not of other vehicles), so once the nearest lane (lane 0)
    // is parked there, a trailing lane can legitimately end up queuing
    // behind it via CarManager's ordinary nearby-vehicle collision-
    // avoidance before ever closing to its own crosswalk-lookahead
    // distance - correct traffic behavior (it still never drives through),
    // just not attributed to isYieldingForCrosswalk() specifically. So the
    // crosswalk-yield flag is only asserted for the nearest lane, which
    // has an unobstructed approach; "never drove through" is the real
    // per-lane safety invariant and is checked for all three.
    pass &= check(everYielded[0], "Multi-lane test: nearest lane's vehicle yields for the occupied crosswalk");
    for (int i = 0; i < 3; ++i) {
        pass &= check(!droveThrough[i], "Multi-lane test: lane " + std::to_string(i) + " vehicle never drove through the occupied crosswalk");
    }

    for (auto* v : vehicles)
        parkVehicleFarAway(v);
    return pass;
}

// Phase 2 finalization: direct, explicit regression coverage for the
// resumeCruising() bug fixed in this phase (see Vehicle::resumeCruising's
// declaration comment) - asserts the actual speed values at each stage
// (near-zero while yielding, restored to a real cruising speed once
// clear), rather than only inferring it indirectly through position deltas
// the way the other tests above do.
bool testVehicleSpeedInvariantsAcrossYield(GameManager& game) {
    bool pass = true;
    const Crosswalk* cw = nullptr;
    const RoadSegment* road = nullptr;
    sf::Vector2f dirVec, cwCenter;
    pass &= check(resolveCrosswalk1(game, cw, road, dirVec, cwCenter),
        "Speed-invariant test: crosswalk 1 and its road are resolvable");
    if (!cw || !road)
        return pass;

    PedestrianManager* pedManager = game.getPedestrianManager();
    CarManager* carManager = game.getCarManager();
    pass &= check(pedManager != nullptr && carManager != nullptr,
        "Speed-invariant test: pedestrian and car managers exist");
    if (!pedManager || !carManager)
        return pass;

    pedManager->spawnPedestrian(cwCenter);
    Pedestrian* testPed = pedManager->getPedestrians().back().get();
    sf::Vector2f startPos = cwCenter - dirVec * 150.f;
    Vehicle* vehicle = carManager->spawnVehicleForTesting(cw->roadIndex, 0, startPos, road->direction);
    pass &= check(vehicle != nullptr, "Speed-invariant test: test vehicle spawned successfully");
    if (!vehicle)
        return pass;

    const float dt = 0.1f;
    bool sawNearZeroWhileYielding = false;
    for (int s = 0; s < 150; ++s) {
        testPed->setPosition(cwCenter);
        game.advanceSimulationForTesting(dt, 1);
        if (vehicle->isYieldingForCrosswalk() && vehicle->getSpeed() < 0.1f)
            sawNearZeroWhileYielding = true;
    }
    pass &= check(sawNearZeroWhileYielding,
        "Speed-invariant test: vehicle's speed is actually driven to ~0 while yielding (not just the position frozen)");

    sf::Vector2f farAway = cwCenter + dirVec * 5000.f;
    bool resumedWithRealSpeed = false;
    for (int s = 0; s < 250 && !resumedWithRealSpeed; ++s) {
        testPed->setPosition(farAway);
        game.advanceSimulationForTesting(dt, 1);
        // Matches Vehicle::kDefaultCruiseSpeed (70.f) - checked with a
        // tolerance rather than exact equality since dt-sized overshoot
        // past the target speed isn't the point of this assertion.
        if (!vehicle->isYieldingForCrosswalk() && vehicle->getSpeed() > 60.f)
            resumedWithRealSpeed = true;
    }
    pass &= check(resumedWithRealSpeed,
        "Speed-invariant test: vehicle's speed is restored to a real cruising value (not left at 0) once the crossing clears");

    parkVehicleFarAway(vehicle);
    return pass;
}

// Phase 3 (traffic lights): deterministic, fully synthetic (no GameManager,
// no real map) verification of pedestrian/light coordination in
// Pedestrian::updateApproachingCrosswalk. Uses
// setApproachingCrosswalkForTesting() to skip straight past the
// randomized Wandering->ApproachingCrosswalk trigger (already covered by
// the real-map Phase 1 tests above) so this can focus purely on the new
// gating behavior: a pedestrian that has arrived at the curb must wait
// (not abandon the approach, not step onto the road) while crossing isn't
// permitted, and proceed the instant it is.
bool testPedestrianWaitsForLightThenCrosses() {
    bool pass = true;

    RoadSegment road;
    road.bounds = sf::FloatRect(0.f, 90.f, 300.f, 20.f); // horizontal, y in [90,110]
    road.direction = "right";
    road.lanes = 1;
    std::vector<RoadSegment> roads = { road };

    Crosswalk cw;
    cw.bounds = sf::FloatRect(100.f, 90.f, 20.f, 20.f); // crosses vertically at x in [100,120]
    cw.roadIndex = 0;
    cw.intersectionIndex = -1; // not consulted by this test - permits are hand-built directly
    std::vector<Crosswalk> crosswalks = { cw };

    QuadTree<std::size_t> roadTree(sf::FloatRect(0.f, 0.f, 4640.f, 4672.f));
    roadTree.insert(road.bounds, 0);
    RoadNetworkContext ctx{ roads, crosswalks, roadTree };

    sf::Vector2f approachFrom{ 110.f, 50.f }; // above the road
    sf::Vector2f entryPoint = RoadAwareness::nearEntryPoint(0, ctx, approachFrom);

    Pedestrian ped(entryPoint); // already at the curb - dist < kArrivalDistance on the very first update
    ped.setApproachingCrosswalkForTesting(0);

    const float dt = 0.1f;
    const std::vector<std::vector<sf::Vector2f>> noBlockedPolygons;

    // Not permitted: must wait at the curb, not abandon the approach
    // (navState stays ApproachingCrosswalk) and not start crossing, for
    // far longer than kMaxNavStateSeconds (10s) would otherwise tolerate -
    // this is the specific case the gating's navStateTimer reset exists for.
    std::vector<bool> notPermitted = { false };
    bool stayedWaiting = true;
    for (int s = 0; s < 150; ++s) { // 15 simulated seconds - 50% beyond kMaxNavStateSeconds
        ped.update(dt, noBlockedPolygons, ctx, notPermitted);
        if (ped.getNavState() != PedestrianNavState::ApproachingCrosswalk)
            stayedWaiting = false;
    }
    pass &= check(stayedWaiting,
        "Pedestrian-light test: pedestrian keeps waiting at the curb (does not abandon or start crossing) while crossing isn't permitted");
    pass &= check(ped.getTargetCrosswalkIndex() == 0,
        "Pedestrian-light test: pedestrian is still targeting the same crosswalk after a long wait");

    // Now permitted: must proceed into Crossing on the very next update.
    std::vector<bool> permitted = { true };
    ped.update(dt, noBlockedPolygons, ctx, permitted);
    pass &= check(ped.getNavState() == PedestrianNavState::Crossing,
        "Pedestrian-light test: pedestrian starts crossing as soon as crossing becomes permitted");

    // Scenario verification: a pedestrian already mid-crossing must be
    // able to safely finish even if the signal changes back against them
    // (vehicles there turning green again) before they're done -
    // updateCrossing (unlike updateApproachingCrosswalk) never consults
    // crosswalkPermitsCrossing at all, by design: once committed to
    // physically crossing, the pedestrian finishes the crossing
    // regardless of any later light change; pedestrian safety at that
    // point is the vehicle side's job (see
    // testVehicleYieldsToCrossingPedestrianDespiteGreenLight below).
    for (int s = 0; s < 100 && ped.getNavState() == PedestrianNavState::Crossing; ++s)
        ped.update(dt, noBlockedPolygons, ctx, notPermitted); // signal flipped back against this pedestrian
    pass &= check(ped.getNavState() == PedestrianNavState::Wandering,
        "Pedestrian-light test: a pedestrian already crossing finishes and returns to Wandering even after the signal changes back against them");

    return pass;
}

// Phase 3 verification: a vehicle must still yield to a pedestrian
// physically crossing even if that vehicle's own direction currently has
// a green light - Phase 2's crosswalk-yield mechanism (tryYieldForCrosswalk)
// is intentionally independent of traffic-light state, acting purely on
// pedestrian occupancy, so it must keep protecting a mid-crossing
// pedestrian the light-permission gate on the pedestrian side can no
// longer help once they've already stepped out (see the previous test's
// last case). Isolates this from CarManager's own real map/intersections
// entirely by calling CarManager::update() directly with a fully
// synthetic RoadNetworkContext/TrafficLightContext, so there's no
// dependency on a real controlled intersection also having a real
// crosswalk on one of its roads (the real map's only two crosswalks
// don't happen to be at either of the two real controlled intersections).
bool testVehicleYieldsToCrossingPedestrianDespiteGreenLight(GameManager& game) {
    bool pass = true;
    CarManager* carManager = game.getCarManager();
    PedestrianManager* pedManager = game.getPedestrianManager();
    pass &= check(carManager != nullptr && pedManager != nullptr,
        "Green-light-yield test: car and pedestrian managers exist");
    if (!carManager || !pedManager)
        return pass;

    // Placed well outside the real map's own coordinate range (roughly
    // 0..4640 x 0..4672, see the QuadTree bounds used throughout this
    // file) so this synthetic road/crosswalk/intersection can never
    // overlap or be confused with real map geometry.
    RoadSegment road;
    road.bounds = sf::FloatRect(5140.f, 4700.f, 20.f, 300.f); // vertical, x in [5140,5160]
    road.direction = "up"; // travels toward decreasing y
    road.lanes = 1;
    std::vector<RoadSegment> roads = { road };

    Crosswalk cw;
    cw.bounds = sf::FloatRect(5140.f, 4850.f, 20.f, 20.f);
    cw.roadIndex = 0;
    cw.intersectionIndex = 0;
    std::vector<Crosswalk> crosswalks = { cw };

    QuadTree<std::size_t> roadTree(sf::FloatRect(5000.f, 4500.f, 1000.f, 1000.f));
    roadTree.insert(road.bounds, 0);
    RoadNetworkContext roadContext{ roads, crosswalks, roadTree };

    Intersection inter;
    inter.id = 0;
    inter.center = { 5150.f, 4860.f };
    inter.bounds = sf::FloatRect(5130.f, 4840.f, 40.f, 40.f);
    inter.approachRoadIndices = { 0 };
    std::vector<Intersection> intersections = { inter };
    std::vector<bool> controlled = { true };

    // A freshly-constructed controller starts in VerticalGreen (see
    // TrafficLightController's constructor) - "up" is a vertical
    // direction, so this road's light is Green from the very first
    // update() call, with no time advancement needed. If this crosswalk
    // yield still engages despite that, it cannot be the red-light
    // mechanism (tryStopForRedLight returns false outright on Green).
    std::unordered_map<std::size_t, TrafficLightController> controllers;
    controllers.emplace(0, TrafficLightController());
    TrafficLightContext trafficLightContext{ intersections, controlled, controllers };

    sf::Vector2f cwCenter(5150.f, 4860.f);
    sf::Vector2f dirVec(0.f, -1.f); // matches road.direction == "up"
    sf::Vector2f startPos = cwCenter - dirVec * 100.f; // 100px behind the crosswalk
    sf::View view(sf::FloatRect(cwCenter.x - 2000.f, cwCenter.y - 2000.f, 4000.f, 4000.f));

    pedManager->spawnPedestrian(cwCenter);
    Pedestrian* testPed = pedManager->getPedestrians().back().get();

    Vehicle* vehicle = carManager->spawnVehicleForTesting(0, 0, startPos, "up");
    pass &= check(vehicle != nullptr, "Green-light-yield test: test vehicle spawned successfully");
    if (!vehicle)
        return pass;

    const float dt = 0.1f;
    std::vector<bool> crosswalkOccupied = { true };
    bool everYieldedDespiteGreen = false;
    bool everStoppedForRedLight = false;
    bool droveThroughWhileOccupied = false;
    for (int s = 0; s < 150; ++s) {
        testPed->setPosition(cwCenter);
        carManager->update(dt, {}, view, roadContext, crosswalkOccupied, trafficLightContext);
        if (vehicle->isYieldingForCrosswalk())
            everYieldedDespiteGreen = true;
        if (vehicle->isStoppedForRedLight())
            everStoppedForRedLight = true;
        sf::Vector2f toVehicle = vehicle->getPosition() - cwCenter;
        float progress = toVehicle.x * dirVec.x + toVehicle.y * dirVec.y;
        if (progress > cw.bounds.width / 2.f + cw.bounds.height / 2.f)
            droveThroughWhileOccupied = true;
    }
    pass &= check(everYieldedDespiteGreen,
        "Green-light-yield test: vehicle still yields for the physically-occupied crosswalk despite its own green light");
    pass &= check(!everStoppedForRedLight,
        "Green-light-yield test: the stop is from the crosswalk-yield mechanism, not the red-light one (light is green throughout)");
    pass &= check(!droveThroughWhileOccupied,
        "Green-light-yield test: vehicle never drove through the occupied crosswalk despite having a green light");

    parkVehicleFarAway(vehicle);
    return pass;
}

// Phase 3 (traffic lights): integration test on the real map - finds the
// first intersection buildTrafficLights() actually controlled, picks one
// of its horizontal approach roads, and verifies a vehicle on that
// approach stops for a red/yellow light and never drives through, then
// resumes once the light turns green. Deliberately does not assume any
// particular phase at the moment this test starts: 'game' is the same
// long-lived world reused by every test above it, which has already
// advanced the traffic-light cycle by however much cumulative simulated
// time those earlier tests happened to consume - so this waits (bounded
// to just over one full cycle) for a *known* Red state before even
// spawning the vehicle, rather than assuming a fresh VerticalGreen start.
// Also implicitly exercises that the crosswalk-yield mechanism from
// Phase 2 and the red-light mechanism coexist without interfering (both
// go through the same stop/resume machinery in CarManager::updateImpl).
bool testVehicleObeysTrafficLight(GameManager& game) {
    bool pass = true;
    const auto& intersections = game.getIntersections();
    const auto& controlled = game.getIntersectionHasTrafficLight();
    const auto& roads = game.getRoads();

    std::size_t interIdx = intersections.size();
    for (std::size_t i = 0; i < intersections.size() && i < controlled.size(); ++i) {
        if (controlled[i]) { interIdx = i; break; }
    }
    pass &= check(interIdx < intersections.size(), "Traffic-light test: at least one real intersection is controlled");
    if (interIdx >= intersections.size())
        return pass;

    std::size_t horizontalRoadIdx = roads.size();
    for (std::size_t r : intersections[interIdx].approachRoadIndices) {
        if (r < roads.size() && (roads[r].direction == "left" || roads[r].direction == "right")) {
            horizontalRoadIdx = r;
            break;
        }
    }
    pass &= check(horizontalRoadIdx < roads.size(), "Traffic-light test: the controlled intersection has a horizontal approach road");
    if (horizontalRoadIdx >= roads.size())
        return pass;

    const RoadSegment& road = roads[horizontalRoadIdx];
    sf::Vector2f dirVec = (road.direction == "right") ? sf::Vector2f(1.f, 0.f) : sf::Vector2f(-1.f, 0.f);
    sf::Vector2f center = intersections[interIdx].center;

    game.setGameViewSizeForTesting({ 4000.f, 4000.f });
    game.setGameViewCenterForTesting(center);

    const float dt = 0.1f;

    // Wait for a known Red state on this road's axis before spawning
    // anything, bounded to just over one full default cycle (22s).
    bool becameRed = false;
    for (int s = 0; s < 250 && !becameRed; ++s) {
        game.advanceSimulationForTesting(dt, 1);
        auto it = game.getTrafficLights().find(interIdx);
        if (it != game.getTrafficLights().end() && it->second.getStateForDirection(road.direction) == SignalState::Red)
            becameRed = true;
    }
    pass &= check(becameRed, "Traffic-light test: the horizontal approach's light reaches Red within one cycle");
    if (!becameRed)
        return pass;

    sf::Vector2f startPos = center - dirVec * 100.f; // within kIntersectionLookaheadDistance (120)
    CarManager* carManager = game.getCarManager();
    pass &= check(carManager != nullptr, "Traffic-light test: car manager exists");
    if (!carManager)
        return pass;
    Vehicle* vehicle = carManager->spawnVehicleForTesting(horizontalRoadIdx, 0, startPos, road.direction);
    pass &= check(vehicle != nullptr, "Traffic-light test: test vehicle spawned successfully");
    if (!vehicle)
        return pass;

    bool stoppedForRed = false;
    bool droveThroughWhileRed = false;
    // Re-checks the light's state before each step and stops monitoring
    // the instant it's no longer Red, rather than assuming a fixed time
    // window stays red - caught Red could be from the short (1s default)
    // all-red clearance phase, which might flip to green partway through
    // an otherwise-plausible-looking fixed window.
    for (int s = 0; s < 150; ++s) { // bounded safety cap - comfortably more than one full cycle
        auto it = game.getTrafficLights().find(interIdx);
        bool stillRed = it != game.getTrafficLights().end() && it->second.getStateForDirection(road.direction) == SignalState::Red;
        if (!stillRed)
            break;
        game.advanceSimulationForTesting(dt, 1);
        if (vehicle->isStoppedForRedLight())
            stoppedForRed = true;
        sf::Vector2f toVehicle = vehicle->getPosition() - center;
        if (toVehicle.x * dirVec.x + toVehicle.y * dirVec.y > 15.f) // past the intersection's near side
            droveThroughWhileRed = true;
    }
    pass &= check(stoppedForRed, "Traffic-light test: vehicle reports stopped for a red light on its approach");
    pass &= check(!droveThroughWhileRed, "Traffic-light test: vehicle never drove through the intersection while its light was red");

    // Wait (bounded to just over one more full cycle) for the light to
    // turn green, and confirm the vehicle resumes.
    bool resumedOnGreen = false;
    for (int s = 0; s < 250 && !resumedOnGreen; ++s) {
        game.advanceSimulationForTesting(dt, 1);
        if (!vehicle->isStoppedForRedLight() && vehicle->getSpeed() > 10.f)
            resumedOnGreen = true;
    }
    pass &= check(resumedOnGreen, "Traffic-light test: vehicle resumes once its direction's light turns green");

    parkVehicleFarAway(vehicle);
    return pass;
}

// Phase 3 verification: a vehicle executing a turn (Vehicle::isInTurn(),
// moving along a fixed bezier curve rather than straight-line AI movement)
// must still stop before an occupied crosswalk on its destination road,
// not blindly follow the curve through it. This specifically probes a
// real risk in how tryYieldForCrosswalk/tryStopForRedLight re-derive a
// vehicle's road from its *position* (RoadAwareness::findRoadAt) rather
// than its currentRoad pointer (see those functions' declaration
// comments): early in a real turn, the vehicle's position can be
// anywhere along a curve that doesn't exactly track either road's own
// axis, where findRoadAt may not resolve to any road at all. Uses
// Vehicle's public startTurn()/setDirectionVec() directly (bypassing
// CarManager's own randomized turn-selection entirely - lane choice and
// candidate-road order there use rand()/std::shuffle, so there is no
// deterministic way to force a *specific* turn through the normal AI
// path) to build a turn ending on crosswalk 1's own road, approaching
// from a lateral offset (as if merging in from a side street) rather
// than straight down that road - crosswalk 1 is used here (not
// crosswalk 0) because its road's bounds/direction are known-consistent
// (see testVehicleYieldsForOccupiedCrosswalk's declaration comment);
// crosswalk 0's own road is a known-unusual junction-box segment whose
// bounds don't actually line up with a simple "turnFrom offset along the
// road's own direction" construction the way this test needs.
bool testTurningVehicleRespectsOccupiedCrosswalk(GameManager& game) {
    bool pass = true;
    const Crosswalk* cw = nullptr;
    const RoadSegment* road = nullptr;
    sf::Vector2f dirVec, cwCenter;
    pass &= check(resolveCrosswalk1(game, cw, road, dirVec, cwCenter),
        "Turning-vehicle test: crosswalk 1 and its road are resolvable");
    if (!cw || !road)
        return pass;

    PedestrianManager* pedManager = game.getPedestrianManager();
    CarManager* carManager = game.getCarManager();
    pass &= check(pedManager != nullptr && carManager != nullptr,
        "Turning-vehicle test: pedestrian and car managers exist");
    if (!pedManager || !carManager)
        return pass;

    sf::Vector2f lateral = (std::abs(dirVec.x) > std::abs(dirVec.y))
        ? sf::Vector2f(0.f, 1.f) : sf::Vector2f(1.f, 0.f);

    // Approaches from off to the side (as if merging in from a side
    // street) and well behind the crosswalk, curving onto the road and
    // ending just past the crosswalk's far side.
    sf::Vector2f turnFrom = cwCenter - dirVec * 150.f + lateral * 100.f;
    sf::Vector2f turnTo = cwCenter + dirVec * 60.f;
    sf::Vector2f turnControl = cwCenter - dirVec * 60.f + lateral * 50.f;

    game.setGameViewSizeForTesting({ 4000.f, 4000.f });
    game.setGameViewCenterForTesting(cwCenter);

    pedManager->spawnPedestrian(cwCenter);
    Pedestrian* testPed = pedManager->getPedestrians().back().get();

    Vehicle* vehicle = carManager->spawnVehicleForTesting(cw->roadIndex, 0, turnFrom, road->direction);
    pass &= check(vehicle != nullptr, "Turning-vehicle test: test vehicle spawned successfully");
    if (!vehicle)
        return pass;

    // Mirror exactly what CarManager's own turn-execution code does when
    // it commits to a turn (see updateImpl's turnFound branch): set the
    // new direction/road/lane immediately, then start the bezier curve.
    vehicle->setDirectionVec(road->direction);
    vehicle->setCurrentRoad(road);
    vehicle->setCurrentLaneIndex(0);
    vehicle->startTurn(turnFrom, turnControl, turnTo);
    pass &= check(vehicle->isInTurn(), "Turning-vehicle test: vehicle is executing a turn");

    const float dt = 0.1f;
    bool everStoppedForHazard = false;
    bool droveThroughWhileOccupied = false;
    for (int s = 0; s < 150; ++s) {
        testPed->setPosition(cwCenter);
        game.advanceSimulationForTesting(dt, 1);
        if (vehicle->isYieldingForCrosswalk() || vehicle->isStoppedForRedLight())
            everStoppedForHazard = true;
        sf::Vector2f toVehicle = vehicle->getPosition() - cwCenter;
        if (toVehicle.x * dirVec.x + toVehicle.y * dirVec.y > cw->bounds.width / 2.f + cw->bounds.height / 2.f)
            droveThroughWhileOccupied = true;
    }
    pass &= check(everStoppedForHazard, "Turning-vehicle test: a mid-turn vehicle detects and stops for the occupied crosswalk ahead");
    pass &= check(!droveThroughWhileOccupied, "Turning-vehicle test: a mid-turn vehicle never completes its turn through the occupied crosswalk");

    parkVehicleFarAway(vehicle);
    return pass;
}

// Phase 3 verification: traffic lights actually render correctly during
// live gameplay - not just that the data feeding them is correct, but
// that GameManager::renderTrafficLights() really draws the right color at
// the right world position through the real render() path. Captures
// actual rendered pixels (via the new capturePixelAtWorldPositionForTesting
// test hook) at both of a controlled intersection's lamp positions and
// checks them against whatever SignalState its controller currently
// reports, rather than relying on a human looking at a screenshot.
bool testTrafficLightsRenderCorrectly(GameManager& game) {
    bool pass = true;
    const auto& intersections = game.getIntersections();
    const auto& controlled = game.getIntersectionHasTrafficLight();

    std::size_t interIdx = intersections.size();
    for (std::size_t i = 0; i < intersections.size() && i < controlled.size(); ++i) {
        if (controlled[i]) { interIdx = i; break; }
    }
    pass &= check(interIdx < intersections.size(), "Rendering test: at least one real intersection is controlled");
    if (interIdx >= intersections.size())
        return pass;

    auto it = game.getTrafficLights().find(interIdx);
    pass &= check(it != game.getTrafficLights().end(), "Rendering test: a controller exists for the controlled intersection");
    if (it == game.getTrafficLights().end())
        return pass;

    sf::Vector2f center = intersections[interIdx].center;
    game.setGameViewSizeForTesting({ 1920.f, 1080.f });
    game.setGameViewCenterForTesting(center);

    SignalState vState = it->second.getVerticalState();
    SignalState hState = it->second.getHorizontalState();

    // Must match GameManager::renderTrafficLights()'s own lamp offsets exactly.
    sf::Vector2f verticalLampPos = center + sf::Vector2f(-20.f, -35.f);
    sf::Vector2f horizontalLampPos = center + sf::Vector2f(20.f, -35.f);

    sf::Color verticalPixel = game.capturePixelAtWorldPositionForTesting(verticalLampPos);
    sf::Color horizontalPixel = game.capturePixelAtWorldPositionForTesting(horizontalLampPos);

    auto matchesState = [](const sf::Color& c, SignalState s) {
        switch (s) {
        case SignalState::Green:  return c.g > 150 && c.r < 100 && c.b < 100;
        case SignalState::Yellow: return c.r > 150 && c.g > 150 && c.b < 100;
        default:                  return c.r > 150 && c.g < 100 && c.b < 100; // Red
        }
    };

    pass &= check(matchesState(verticalPixel, vState),
        "Rendering test: the vertical lamp's actual rendered pixel color matches its current signal state");
    pass &= check(matchesState(horizontalPixel, hState),
        "Rendering test: the horizontal lamp's actual rendered pixel color matches its current signal state");

    return pass;
}

// Phase 4 (intersection management): unit-level check, directly against
// IntersectionManager, that two conflicting vehicles can never both be
// granted entry to the same intersection before either has physically
// arrived. Uses real Vehicle* (via CarManager::spawnVehicleForTesting,
// positioned irrelevantly far away - IntersectionManager itself has no
// geometry knowledge at all, see its declaration comment) so this is a
// true unit test of just the occupancy/queue logic, independent of
// CarManager's own approach-detection geometry (covered separately by
// testIntersectionDeadlockFreedomFourWay below).
bool testIntersectionPreventsSimultaneousConflictingEntry(GameManager& game) {
    bool pass = true;
    CarManager* carManager = game.getCarManager();
    pass &= check(carManager != nullptr, "Conflict-prevention test: car manager exists");
    if (!carManager)
        return pass;

    IntersectionManager mgr;
    mgr.reset(1);
    mgr.beginFrame();

    sf::Vector2f center(5150.f, 4850.f);
    // Must stay within IntersectionManager's own distance-based staleness
    // purge (kMaxQueueRelevanceDistance, 220px of 'center') - unlike the
    // Vehicle's own road/lane fields, position is *not* fully irrelevant
    // here, since requestEntry() purges granted/queued entries that have
    // drifted too far from the intersection they're relevant to.
    sf::Vector2f nearby(5150.f, 4900.f);
    Vehicle* vUp = carManager->spawnVehicleForTesting(0, 0, nearby, "up");
    Vehicle* vLeft = carManager->spawnVehicleForTesting(0, 0, nearby, "left");
    pass &= check(vUp != nullptr && vLeft != nullptr, "Conflict-prevention test: both test vehicles spawned successfully");
    if (!vUp || !vLeft)
        return pass;

    bool upGranted = mgr.requestEntry(0, vUp, "up", center);
    pass &= check(upGranted, "Conflict-prevention test: the first vehicle (no occupants, empty queue) is granted entry");

    bool leftGrantedWhileUpInFlight = mgr.requestEntry(0, vLeft, "left", center);
    pass &= check(!leftGrantedWhileUpInFlight,
        "Conflict-prevention test: a conflicting vehicle is denied while the first is still only granted (not yet an occupant)");

    // vUp actually arrives (becomes a live occupant).
    mgr.recordOccupant(0, vUp);
    bool leftGrantedWhileUpOccupying = mgr.requestEntry(0, vLeft, "left", center);
    pass &= check(!leftGrantedWhileUpOccupying,
        "Conflict-prevention test: a conflicting vehicle is still denied while the first is a live occupant");

    // vUp clears the intersection (next frame's occupancy snapshot simply
    // doesn't include it anymore - see beginFrame()'s declaration comment).
    mgr.beginFrame();
    bool leftGrantedOnceClear = mgr.requestEntry(0, vLeft, "left", center);
    pass &= check(leftGrantedOnceClear, "Conflict-prevention test: the conflicting vehicle is granted once the box is actually clear");

    parkVehicleFarAway(vUp);
    parkVehicleFarAway(vLeft);
    return pass;
}

// Phase 4: unit-level check that the queue is strictly fair (FIFO) and
// that a steady stream of non-conflicting arrivals can never starve a
// conflicting vehicle that queued first - invariant 2/3 on
// IntersectionManager's declaration comment, exercised directly.
bool testIntersectionFairQueueNoStarvation(GameManager& game) {
    bool pass = true;
    CarManager* carManager = game.getCarManager();
    pass &= check(carManager != nullptr, "Fair-queue test: car manager exists");
    if (!carManager)
        return pass;

    IntersectionManager mgr;
    mgr.reset(1);
    sf::Vector2f center(5150.f, 4850.f);
    // See testIntersectionPreventsSimultaneousConflictingEntry's comment
    // on why this must stay within the distance-based staleness purge.
    sf::Vector2f farAway(5150.f, 4900.f);

    Vehicle* occupantC = carManager->spawnVehicleForTesting(0, 0, farAway, "left");
    Vehicle* vA = carManager->spawnVehicleForTesting(0, 0, farAway, "up");
    Vehicle* vB = carManager->spawnVehicleForTesting(0, 0, farAway, "up");
    Vehicle* vD = carManager->spawnVehicleForTesting(0, 0, farAway, "up"); // arrives later, same axis as A/B
    pass &= check(occupantC && vA && vB && vD, "Fair-queue test: all four test vehicles spawned successfully");
    if (!occupantC || !vA || !vB || !vD)
        return pass;

    // Frame 1: C occupies (conflicting axis), A and B both arrive and are
    // forced to queue behind the conflict.
    mgr.beginFrame();
    mgr.recordOccupant(0, occupantC);
    pass &= check(!mgr.requestEntry(0, vA, "up", center), "Fair-queue test: A is denied while the conflicting occupant is present");
    pass &= check(!mgr.requestEntry(0, vB, "up", center), "Fair-queue test: B is also denied while the conflicting occupant is present");
    pass &= check(mgr.getQueueLength(0, center) == 2, "Fair-queue test: both A and B are now queued");

    // Frame 2: C has left (not re-recorded). D arrives for the first time,
    // same axis as A/B, box genuinely clear - but the queue is non-empty,
    // so D must *not* be allowed to skip ahead of A/B (invariant 3).
    mgr.beginFrame();
    pass &= check(!mgr.requestEntry(0, vD, "up", center),
        "Fair-queue test: a new same-axis arrival cannot skip a non-empty queue, even though it wouldn't itself conflict with anyone");

    // A (front of queue) is granted now that the box is clear.
    pass &= check(mgr.requestEntry(0, vA, "up", center), "Fair-queue test: A (front of queue) is granted once the box is clear");
    pass &= check(mgr.getQueueLength(0, center) == 2, "Fair-queue test: B and D remain queued after A is popped");

    // A actually arrives and clears; next frame B (new front) is granted.
    mgr.recordOccupant(0, vA);
    mgr.beginFrame();
    pass &= check(mgr.requestEntry(0, vB, "up", center), "Fair-queue test: B (now front of queue) is granted in FIFO order, not starved");
    pass &= check(mgr.getQueueLength(0, center) == 1, "Fair-queue test: only D remains queued after B is popped");

    mgr.recordOccupant(0, vB);
    mgr.beginFrame();
    pass &= check(mgr.requestEntry(0, vD, "up", center), "Fair-queue test: D is finally granted once it reaches the front - never starved");

    parkVehicleFarAway(occupantC);
    parkVehicleFarAway(vA);
    parkVehicleFarAway(vB);
    parkVehicleFarAway(vD);
    return pass;
}

// Phase 4: unit-level check that stale queue entries (destroyed/
// deactivated, or simply driven far away without ever entering) are
// purged rather than permanently blocking the queue behind them -
// directly guards against both the stale-vehicle-reference and the
// starvation-via-a-ghost-entry failure modes.
bool testIntersectionStaleEntriesArePurged(GameManager& game) {
    bool pass = true;
    CarManager* carManager = game.getCarManager();
    pass &= check(carManager != nullptr, "Stale-entry test: car manager exists");
    if (!carManager)
        return pass;

    IntersectionManager mgr;
    mgr.reset(1);
    sf::Vector2f center(5150.f, 4850.f);
    sf::Vector2f nearby(5150.f, 4900.f);

    Vehicle* occupantC = carManager->spawnVehicleForTesting(0, 0, nearby, "left");
    Vehicle* vAbandoned = carManager->spawnVehicleForTesting(0, 0, nearby, "up");
    Vehicle* vDeactivated = carManager->spawnVehicleForTesting(0, 0, nearby, "up");
    Vehicle* vReal = carManager->spawnVehicleForTesting(0, 0, nearby, "up");
    pass &= check(occupantC && vAbandoned && vDeactivated && vReal, "Stale-entry test: all four test vehicles spawned successfully");
    if (!occupantC || !vAbandoned || !vDeactivated || !vReal)
        return pass;

    mgr.beginFrame();
    mgr.recordOccupant(0, occupantC);
    mgr.requestEntry(0, vAbandoned, "up", center);
    mgr.requestEntry(0, vDeactivated, "up", center);
    mgr.requestEntry(0, vReal, "up", center);
    pass &= check(mgr.getQueueLength(0, center) == 3, "Stale-entry test: all three are initially queued");

    // vAbandoned drives far away without ever entering (e.g. took a
    // different turn). vDeactivated simulates having been destroyed -
    // setDestroyed(true) only, deliberately *not* setActive(false): that
    // would make this still-referenced-elsewhere (vehicles list, this
    // test) pool vehicle look free to VehiclePool::getVehicle() before
    // CarManager's own cleanup loop has actually removed it, letting a
    // later spawn hand out the same pointer a second time while this
    // test still holds it - isStale() below already treats isDestroyed()
    // the same as !isActive() for purge purposes, so this is sufficient.
    vAbandoned->setPosition({ -50000.f, -50000.f });
    vDeactivated->setDestroyed(true);

    std::vector<Vehicle*> snapshot = mgr.getQueueSnapshot(0, center);
    pass &= check(snapshot.size() == 1 && snapshot[0] == vReal,
        "Stale-entry test: both the abandoned and the deactivated entry are purged, leaving only the real one");

    parkVehicleFarAway(occupantC);
    parkVehicleFarAway(vReal);
    return pass;
}

// Phase 4 integration test: four vehicles approach the same intersection
// simultaneously, one from each direction (two conflicting axis pairs),
// using a fully synthetic context passed directly to CarManager::update()
// (same technique as testVehicleYieldsToCrossingPedestrianDespiteGreenLight
// in Phase 3 - there is no real intersection with all four approaches
// cleanly drivable from a single controlled starting setup, and this
// needs precise control over all four approach vectors anyway). Confirms
// every one of them eventually clears the intersection within a bounded
// number of frames - the actual deadlock-freedom guarantee, not just the
// unit-level invariants above.
bool testIntersectionDeadlockFreedomFourWay(GameManager& game) {
    bool pass = true;
    CarManager* carManager = game.getCarManager();
    pass &= check(carManager != nullptr, "Deadlock-freedom test: car manager exists");
    if (!carManager)
        return pass;

    RoadSegment road;
    road.bounds = sf::FloatRect(5000.f, 4700.f, 300.f, 300.f);
    road.direction = "right";
    road.lanes = 1;
    std::vector<RoadSegment> roads = { road };
    std::vector<Crosswalk> crosswalks;

    QuadTree<std::size_t> roadTree(sf::FloatRect(5000.f, 4500.f, 1000.f, 1000.f));
    roadTree.insert(road.bounds, 0);
    RoadNetworkContext roadContext{ roads, crosswalks, roadTree };

    Intersection inter;
    inter.id = 0;
    inter.center = { 5150.f, 4850.f };
    inter.bounds = sf::FloatRect(5130.f, 4830.f, 40.f, 40.f);
    inter.approachRoadIndices = { 0 };
    std::vector<Intersection> intersections = { inter };
    std::vector<bool> managed = { true };

    IntersectionManager mgr;
    mgr.reset(1);
    IntersectionManagementContext intersectionContext{ intersections, managed, mgr };

    std::unordered_map<std::size_t, TrafficLightController> controllers; // no light here - uncontrolled intersection
    std::vector<bool> trafficControlled = { false };
    TrafficLightContext trafficLightContext{ intersections, trafficControlled, controllers };
    std::vector<bool> crosswalkOccupied;

    sf::Vector2f center = inter.center;
    sf::View view(sf::FloatRect(center.x - 2000.f, center.y - 2000.f, 4000.f, 4000.f));

    struct Approach { sf::Vector2f start; std::string dir; };
    std::vector<Approach> approaches = {
        { center + sf::Vector2f(0.f, 80.f), "up" },
        { center + sf::Vector2f(0.f, -80.f), "down" },
        { center + sf::Vector2f(80.f, 0.f), "left" },
        { center + sf::Vector2f(-80.f, 0.f), "right" },
    };
    std::vector<Vehicle*> testVehicles;
    for (const auto& a : approaches) {
        Vehicle* v = carManager->spawnVehicleForTesting(0, 0, a.start, a.dir);
        testVehicles.push_back(v);
        pass &= check(v != nullptr, "Deadlock-freedom test: approach vehicle (" + a.dir + ") spawned successfully");
    }
    if (std::any_of(testVehicles.begin(), testVehicles.end(), [](Vehicle* v) { return v == nullptr; }))
        return pass;

    const float dt = 0.1f;
    std::vector<bool> everOccupied(4, false);
    std::vector<bool> everCleared(4, false);
    for (int s = 0; s < 400; ++s) { // 40 simulated seconds - generous bound to prove no permanent deadlock
        // Unlike GameManager::update() (which calls this before every
        // carManager->update()), nothing else calls this for a direct,
        // synthetic CarManager::update() invocation like this test's -
        // without it, occupantsThisFrame would just accumulate forever
        // instead of reflecting only *this* frame's true occupants.
        mgr.beginFrame();
        carManager->update(dt, {}, view, roadContext, crosswalkOccupied, trafficLightContext, intersectionContext);
        for (std::size_t i = 0; i < testVehicles.size(); ++i) {
            bool inside = inter.bounds.contains(testVehicles[i]->getPosition());
            if (inside) everOccupied[i] = true;
            if (everOccupied[i] && !inside) everCleared[i] = true; // was inside, now isn't = cleared it
        }
    }
    for (std::size_t i = 0; i < approaches.size(); ++i) {
        pass &= check(everOccupied[i], "Deadlock-freedom test: the " + approaches[i].dir + " approach eventually entered the intersection");
        pass &= check(everCleared[i], "Deadlock-freedom test: the " + approaches[i].dir + " approach eventually cleared the intersection (no permanent deadlock)");
    }

    for (Vehicle* v : testVehicles)
        parkVehicleFarAway(v);
    return pass;
}

// Phase 4 integration test: confirms occupants of a *real* intersection
// are genuinely never gated - keeps driving (speed stays well above 0,
// isWaitingForIntersection() never true) for the entire time it's
// physically inside, matching IntersectionManager's invariant 1 against
// the real game world/CarManager pipeline rather than a synthetic one.
bool testIntersectionOccupantsClearSafely(GameManager& game) {
    bool pass = true;
    const auto& intersections = game.getIntersections();
    const auto& managed = game.getIntersectionManaged();
    const auto& roads = game.getRoads();
    CarManager* carManager = game.getCarManager();
    pass &= check(carManager != nullptr, "Safe-clearing test: car manager exists");
    if (!carManager)
        return pass;

    std::size_t interIdx = 0;
    for (; interIdx < intersections.size() && interIdx < managed.size(); ++interIdx) {
        if (managed[interIdx] && !intersections[interIdx].approachRoadIndices.empty())
            break;
    }
    pass &= check(interIdx < intersections.size(), "Safe-clearing test: at least one managed intersection with an approach road exists");
    if (interIdx >= intersections.size())
        return pass;

    std::size_t roadIdx = intersections[interIdx].approachRoadIndices[0];
    pass &= check(roadIdx < roads.size(), "Safe-clearing test: the approach road index is in range");
    if (roadIdx >= roads.size())
        return pass;
    const RoadSegment& road = roads[roadIdx];

    sf::Vector2f dirVec(0.f, 0.f);
    if (road.direction == "up") dirVec = { 0.f, -1.f };
    else if (road.direction == "down") dirVec = { 0.f, 1.f };
    else if (road.direction == "left") dirVec = { -1.f, 0.f };
    else if (road.direction == "right") dirVec = { 1.f, 0.f };
    pass &= check(dirVec.x != 0.f || dirVec.y != 0.f, "Safe-clearing test: the approach road has a recognized direction");
    if (dirVec.x == 0.f && dirVec.y == 0.f)
        return pass;

    sf::Vector2f center = intersections[interIdx].center;
    game.setGameViewSizeForTesting({ 4000.f, 4000.f });
    game.setGameViewCenterForTesting(center);

    sf::Vector2f startPos = center - dirVec * 80.f;
    Vehicle* vehicle = carManager->spawnVehicleForTesting(roadIdx, 0, startPos, road.direction);
    pass &= check(vehicle != nullptr, "Safe-clearing test: test vehicle spawned successfully");
    if (!vehicle)
        return pass;

    const float dt = 0.1f;
    bool wasEverOccupant = false;
    bool gatedWhileOccupant = false;
    for (int s = 0; s < 150; ++s) {
        game.advanceSimulationForTesting(dt, 1);
        bool inside = intersections[interIdx].bounds.contains(vehicle->getPosition());
        if (inside) {
            wasEverOccupant = true;
            if (vehicle->isWaitingForIntersection() || vehicle->getSpeed() < 10.f)
                gatedWhileOccupant = true;
        }
    }
    pass &= check(wasEverOccupant, "Safe-clearing test: the vehicle actually entered the intersection at some point");
    pass &= check(!gatedWhileOccupant, "Safe-clearing test: the vehicle was never gated or slowed while a live occupant");

    parkVehicleFarAway(vehicle);
    return pass;
}

// Pre-merge review fix: a vehicle that's been granted entry but is
// currently stopped for a red light or a pedestrian (see
// Vehicle::isStoppedForRedLight()/isYieldingForCrosswalk()) must not
// count as a conflict source for a conflicting vehicle requesting entry -
// otherwise it could block that vehicle indefinitely just because it
// hasn't physically arrived yet. See IntersectionManager's declaration
// comment. Covers both externally-blocked reasons the fix treats
// identically.
bool testIntersectionGrantedButExternallyBlockedDoesNotStarveOthers(GameManager& game) {
    bool pass = true;
    CarManager* carManager = game.getCarManager();
    pass &= check(carManager != nullptr, "Externally-blocked test: car manager exists");
    if (!carManager)
        return pass;

    sf::Vector2f center(5150.f, 4850.f);
    // See testIntersectionPreventsSimultaneousConflictingEntry's comment
    // on why this must stay within the distance-based staleness purge.
    sf::Vector2f nearby(5150.f, 4900.f);

    {
        IntersectionManager mgr;
        mgr.reset(1);
        Vehicle* vUp = carManager->spawnVehicleForTesting(0, 0, nearby, "up");
        Vehicle* vLeft = carManager->spawnVehicleForTesting(0, 0, nearby, "left");
        pass &= check(vUp != nullptr && vLeft != nullptr, "Externally-blocked test: red-light scenario's test vehicles spawned successfully");
        if (vUp && vLeft) {
            pass &= check(mgr.requestEntry(0, vUp, "up", center),
                "Externally-blocked test: the first vehicle is granted entry");
            pass &= check(!mgr.requestEntry(0, vLeft, "left", center),
                "Externally-blocked test: sanity check - a conflicting vehicle is denied while the granted vehicle is not yet externally blocked");

            vUp->setStoppedForRedLight(true);
            pass &= check(mgr.requestEntry(0, vLeft, "left", center),
                "Externally-blocked test: the conflicting vehicle is granted once the first is stuck at a still-red light, despite the first remaining granted and not yet an occupant");

            vUp->setStoppedForRedLight(false);
            mgr.recordOccupant(0, vUp);
            pass &= check(mgr.getOccupantCount(0) == 1,
                "Externally-blocked test: the originally-granted vehicle still becomes an occupant normally once the light clears");

            parkVehicleFarAway(vUp);
            parkVehicleFarAway(vLeft);
        }
    }

    {
        IntersectionManager mgr;
        mgr.reset(1);
        Vehicle* vUp = carManager->spawnVehicleForTesting(0, 0, nearby, "up");
        Vehicle* vRight = carManager->spawnVehicleForTesting(0, 0, nearby, "right");
        pass &= check(vUp != nullptr && vRight != nullptr, "Externally-blocked test: crosswalk-yield scenario's test vehicles spawned successfully");
        if (vUp && vRight) {
            pass &= check(mgr.requestEntry(0, vUp, "up", center),
                "Externally-blocked test: the first vehicle is granted entry (crosswalk-yield scenario)");
            vUp->setYieldingForCrosswalk(true);
            pass &= check(mgr.requestEntry(0, vRight, "right", center),
                "Externally-blocked test: a conflicting vehicle is granted once the first is yielding for a pedestrian, despite the first remaining granted and not yet an occupant");

            parkVehicleFarAway(vUp);
            parkVehicleFarAway(vRight);
        }
    }

    return pass;
}

// Pre-merge review fix: a vehicle actively turning (Vehicle::isInTurn())
// has an unpredictable curved path relative to the simple two-axis
// conflict model, so it must conflict with every other direction -
// including, as exercised here, a same-axis vehicle the plain axis model
// alone would otherwise wave straight through. See IntersectionManager's
// declaration comment.
bool testIntersectionTurningVehicleConflictsWithSameAxisTraffic(GameManager& game) {
    bool pass = true;
    CarManager* carManager = game.getCarManager();
    pass &= check(carManager != nullptr, "Turning-conflict test: car manager exists");
    if (!carManager)
        return pass;

    sf::Vector2f center(5150.f, 4850.f);
    sf::Vector2f nearby(5150.f, 4900.f);

    // Sanity baseline: two straight, non-turning, same-axis vehicles never
    // conflict under the plain axis model - establishes that the denials
    // below are actually caused by isInTurn(), not just two same-axis
    // vehicles being denied for some unrelated reason.
    {
        IntersectionManager mgr;
        mgr.reset(1);
        Vehicle* vA = carManager->spawnVehicleForTesting(0, 0, nearby, "up");
        Vehicle* vB = carManager->spawnVehicleForTesting(0, 0, nearby, "up");
        pass &= check(vA != nullptr && vB != nullptr, "Turning-conflict test: baseline test vehicles spawned successfully");
        if (vA && vB) {
            mgr.recordOccupant(0, vA);
            pass &= check(mgr.requestEntry(0, vB, "up", center),
                "Turning-conflict test: sanity check - two straight, same-axis vehicles do not conflict");
            parkVehicleFarAway(vA);
            parkVehicleFarAway(vB);
        }
    }

    // An occupant actively turning conflicts with a same-axis requester.
    {
        IntersectionManager mgr;
        mgr.reset(1);
        Vehicle* occupantTurning = carManager->spawnVehicleForTesting(0, 0, nearby, "up");
        Vehicle* requester = carManager->spawnVehicleForTesting(0, 0, nearby, "up");
        pass &= check(occupantTurning != nullptr && requester != nullptr,
            "Turning-conflict test: occupant-turning scenario's test vehicles spawned successfully");
        if (occupantTurning && requester) {
            occupantTurning->startTurn(nearby, nearby, nearby);
            pass &= check(occupantTurning->isInTurn(), "Turning-conflict test: the occupant is actually mid-turn");
            mgr.recordOccupant(0, occupantTurning);
            pass &= check(!mgr.requestEntry(0, requester, "up", center),
                "Turning-conflict test: a same-axis requester is denied while the occupant is actively turning");
            parkVehicleFarAway(occupantTurning);
            parkVehicleFarAway(requester);
        }
    }

    // A turning requester itself conflicts with a same-axis occupant too.
    {
        IntersectionManager mgr;
        mgr.reset(1);
        Vehicle* occupant = carManager->spawnVehicleForTesting(0, 0, nearby, "up");
        Vehicle* turningRequester = carManager->spawnVehicleForTesting(0, 0, nearby, "up");
        pass &= check(occupant != nullptr && turningRequester != nullptr,
            "Turning-conflict test: turning-requester scenario's test vehicles spawned successfully");
        if (occupant && turningRequester) {
            turningRequester->startTurn(nearby, nearby, nearby);
            pass &= check(turningRequester->isInTurn(), "Turning-conflict test: the requester is actually mid-turn");
            mgr.recordOccupant(0, occupant);
            pass &= check(!mgr.requestEntry(0, turningRequester, "up", center),
                "Turning-conflict test: a turning requester is denied against a same-axis occupant");
            parkVehicleFarAway(occupant);
            parkVehicleFarAway(turningRequester);
        }
    }

    return pass;
}

// Pre-merge review fix ("don't block the box"): even once granted
// right-of-way (no conflicting occupant, empty queue), a vehicle must not
// actually start driving into the intersection if the lane it would exit
// into is currently occupied by a stopped vehicle - see
// isExitLaneBlocked's declaration comment in CarManager.cpp. Uses the
// same fully synthetic single-approach setup as
// testIntersectionDeadlockFreedomFourWay above, with one stationary
// vehicle pinned exactly in the exit lane.
bool testIntersectionDoesNotGrantEntryWhenExitLaneBlocked(GameManager& game) {
    bool pass = true;
    CarManager* carManager = game.getCarManager();
    pass &= check(carManager != nullptr, "Exit-lane-blocked test: car manager exists");
    if (!carManager)
        return pass;

    // Deliberately far from the (5150, 4850)/(5150, 4900) coordinates the
    // other Phase 4 unit tests above use: testIntersectionStaleEntriesArePurged
    // intentionally leaves a permanently-active, never-parked "destroyed"
    // ghost vehicle sitting at (5150, 4900) for the rest of the whole
    // regression run (see its declaration comment) - harmless for those
    // other tests (they only ever talk to a local IntersectionManager
    // directly), but this test calls the real carManager->update() with a
    // custom roadContext covering that area, which would pick the ghost
    // up as a real, moving third vehicle and corrupt the precise
    // frame-by-frame behavior this test checks for.
    RoadSegment road;
    road.bounds = sf::FloatRect(1000.f, 1000.f, 300.f, 300.f);
    road.direction = "up";
    road.lanes = 1;
    std::vector<RoadSegment> roads = { road };
    std::vector<Crosswalk> crosswalks;

    QuadTree<std::size_t> roadTree(sf::FloatRect(1000.f, 800.f, 1000.f, 1000.f));
    roadTree.insert(road.bounds, 0);
    RoadNetworkContext roadContext{ roads, crosswalks, roadTree };

    Intersection inter;
    inter.id = 0;
    inter.center = { 1150.f, 1150.f };
    inter.bounds = sf::FloatRect(1130.f, 1130.f, 40.f, 40.f);
    inter.approachRoadIndices = { 0 };
    std::vector<Intersection> intersections = { inter };
    std::vector<bool> managed = { true };

    IntersectionManager mgr;
    mgr.reset(1);
    IntersectionManagementContext intersectionContext{ intersections, managed, mgr };

    std::unordered_map<std::size_t, TrafficLightController> controllers; // no light here - uncontrolled intersection
    std::vector<bool> trafficControlled = { false };
    TrafficLightContext trafficLightContext{ intersections, trafficControlled, controllers };
    std::vector<bool> crosswalkOccupied;

    sf::Vector2f center = inter.center;
    sf::View view(sf::FloatRect(center.x - 2000.f, center.y - 2000.f, 4000.f, 4000.f));

    sf::Vector2f requesterStart = center + sf::Vector2f(0.f, 80.f); // approaching "up"
    // Exactly the exit point CarManager::isExitLaneBlocked checks: just
    // past the box's far edge along the approach direction (half the
    // box's extent plus its margin - see kExitLaneCheckMargin).
    sf::Vector2f blockerPos = center + sf::Vector2f(0.f, -(inter.bounds.height / 2.f + 30.f));

    Vehicle* requester = carManager->spawnVehicleForTesting(0, 0, requesterStart, "up");
    Vehicle* blocker = carManager->spawnVehicleForTesting(0, 0, blockerPos, "up");
    pass &= check(requester != nullptr && blocker != nullptr, "Exit-lane-blocked test: both test vehicles spawned successfully");
    if (!requester || !blocker)
        return pass;

    const float dt = 0.1f;
    bool everWaitingWhileBlocked = false;
    bool everEnteredWhileBlocked = false;
    for (int s = 0; s < 100; ++s) { // 10 simulated seconds - the blocker never moves, so this is a steady state, not a race
        blocker->setPosition(blockerPos);
        blocker->stopForSeconds(1.f); // keep pinned at ~0 speed, matching a real stalled vehicle
        // CarManager's own stuck-vehicle safety valve (updateImpl's
        // top-of-loop check) would otherwise flag this vehicle destroyed
        // after one frame, since it's stopped without any of the three
        // *recognized* hazard flags set - and isExitLaneBlocked
        // deliberately excludes destroyed vehicles (see its declaration
        // comment), so left alone this would stop acting as a blocker
        // after a single frame. Forcibly un-flagging it every frame keeps
        // it a stable obstacle for the whole of this phase, same as a
        // real vehicle genuinely idling there would need some *other*
        // real reason (a red light, a pedestrian, its own queue) to
        // actually stay put this long in production.
        blocker->setDestroyed(false);
        mgr.beginFrame();
        carManager->update(dt, {}, view, roadContext, crosswalkOccupied, trafficLightContext, intersectionContext);
        if (requester->isWaitingForIntersection())
            everWaitingWhileBlocked = true;
        if (inter.bounds.contains(requester->getPosition()))
            everEnteredWhileBlocked = true;
    }
    pass &= check(everWaitingWhileBlocked,
        "Exit-lane-blocked test: the requester is actually held back (isWaitingForIntersection) while its exit lane is blocked, despite having no conflicting occupant or queue");
    pass &= check(!everEnteredWhileBlocked,
        "Exit-lane-blocked test: the requester never actually enters the intersection while its exit lane remains blocked");

    // Clear the exit lane and confirm the requester - already granted
    // right-of-way the whole time (invariant 3) - proceeds and clears on
    // its own, with no further action needed, rather than this becoming a
    // permanent false block.
    parkVehicleFarAway(blocker);
    bool everEnteredAfterClearing = false;
    bool everClearedAfterEntering = false;
    for (int s = 0; s < 150; ++s) {
        mgr.beginFrame();
        carManager->update(dt, {}, view, roadContext, crosswalkOccupied, trafficLightContext, intersectionContext);
        bool inside = inter.bounds.contains(requester->getPosition());
        if (inside) everEnteredAfterClearing = true;
        if (everEnteredAfterClearing && !inside) everClearedAfterEntering = true;
    }
    pass &= check(everEnteredAfterClearing, "Exit-lane-blocked test: the requester enters the intersection once its exit lane actually clears");
    pass &= check(everClearedAfterEntering, "Exit-lane-blocked test: the requester also clears the intersection normally afterward");

    parkVehicleFarAway(requester);
    parkVehicleFarAway(blocker);
    return pass;
}

// Phase 4: coarse performance guard - with 329 intersections now managed
// (vs. 2 for traffic lights), confirms simulating a representative
// number of frames of the full, real, ambient-population world still
// completes comfortably quickly. Not a tight benchmark (wall-clock
// timing on a shared CI-like machine is inherently noisy) - just a
// generous upper bound that would fail loudly if this feature
// accidentally became quadratic or worse.
// Pre-merge review (Phase 4): the original version of this test only ran
// 100 frames (~10 simulated seconds) with whatever the real ambient spawn
// loop happened to produce - which, per GameManager's world-start spawn
// loop, is a *single* vehicle at a time (off-screen-replaced ones return
// to the pool immediately), far too sparse a population to say anything
// meaningful about traffic flow across all 329 managed intersections.
// Extended to (a) run substantially longer, and (b) spread a real,
// deterministic population of test vehicles across real roads first, then
// verify after the run that the system isn't gridlocked - a regression in
// the conflict/queue logic (e.g. a bug that denies entry to everyone, or a
// fairness bug that starves most directions) would show up here as
// essentially every active vehicle still permanently
// isWaitingForIntersection() at the end of a sustained run.
bool testIntersectionManagementPerformanceBounded(GameManager& game) {
    bool pass = true;
    CarManager* carManager = game.getCarManager();
    pass &= check(carManager != nullptr, "Performance/flow test: car manager exists");
    if (!carManager)
        return pass;

    const auto& roads = carManager->getRoads();
    std::size_t spawned = 0;
    std::vector<Vehicle*> flowVehicles;
    constexpr std::size_t kDesiredFlowVehicles = 24;
    std::size_t stride = roads.empty() ? 1 : std::max<std::size_t>(1, roads.size() / kDesiredFlowVehicles);
    for (std::size_t i = 0; i < roads.size() && spawned < kDesiredFlowVehicles; i += stride) {
        const RoadSegment& road = roads[i];
        sf::Vector2f pos(road.bounds.left + road.bounds.width / 2.f, road.bounds.top + road.bounds.height / 2.f);
        if (Vehicle* v = carManager->spawnVehicleForTesting(i, 0, pos, road.direction)) {
            ++spawned;
            flowVehicles.push_back(v);
        }
    }
    pass &= check(spawned > 0, "Performance/flow test: at least one flow-check vehicle spawned across real roads");

    auto start = std::chrono::steady_clock::now();
    constexpr int kFrames = 600; // 60 simulated seconds - long enough to observe sustained flow, not just a brief snapshot
    game.advanceSimulationForTesting(0.1f, kFrames);
    auto elapsed = std::chrono::steady_clock::now() - start;
    double seconds = std::chrono::duration<double>(elapsed).count();
    pass &= check(seconds < 90.0,
        "Performance test: " + std::to_string(kFrames) + " simulated frames of the full world (329 managed intersections, "
        + std::to_string(spawned) + " extra flow-check vehicles) complete in well under 90s (actual: "
        + std::to_string(seconds) + "s)");

    std::size_t activeCount = 0;
    std::size_t waitingCount = 0;
    for (Vehicle* v : carManager->getVehicles()) {
        if (!v->isActive() || v->isDestroyed() || v->hasDriver())
            continue;
        ++activeCount;
        if (v->isWaitingForIntersection())
            ++waitingCount;
    }
    pass &= check(activeCount > 0, "Performance/flow test: at least one active vehicle exists after running the full world");
    if (activeCount > 0) {
        pass &= check(waitingCount < activeCount,
            "Performance/flow test: not every active vehicle is stuck waiting for an intersection after a sustained run (waiting "
            + std::to_string(waitingCount) + "/" + std::to_string(activeCount) + ")");
    }

    // Unlike every other test in this file's Phase 4 section, this one's
    // spawned test vehicles were never parked far away afterward - left
    // sitting on/near real roads (including, by construction, some of
    // the very first few, since the stride-based spawn loop above always
    // starts at road index 0), they went on to silently contaminate the
    // Phase 5 tests that run after this one, via the ordinary nearby-
    // vehicle collision-avoidance check (not a product bug - a genuine
    // test-isolation gap, same class of issue as the Phase 4 pre-merge
    // review's exit-lane-blocked test originally had).
    for (Vehicle* v : flowVehicles)
        parkVehicleFarAway(v);
    return pass;
}

// Phase 5 (intelligent vehicle routing): without any destination ever
// explicitly assigned, a vehicle approaching its first decision point
// still ends up with one automatically - preserving ambient traffic's
// pre-Phase-5 "always driving somewhere" feel (see
// CarManager::tryFollowRoute's declaration comment), just now steered
// by a shortest path instead of a fully random walk.
bool testAmbientVehicleGetsRandomDestination(GameManager& game) {
    bool pass = true;
    CarManager* carManager = game.getCarManager();
    pass &= check(carManager != nullptr, "Ambient-destination test: car manager exists");
    if (!carManager)
        return pass;
    const auto& roads = carManager->getRoads();
    pass &= check(!roads.empty(), "Ambient-destination test: real map has roads");
    if (roads.empty())
        return pass;

    sf::Vector2f startPos = roads[0].getLaneEdge(0, true);
    // See Route-completion test's comment on why this matters.
    game.setGameViewSizeForTesting({ 6000.f, 6000.f });
    game.setGameViewCenterForTesting(startPos);

    Vehicle* vehicle = carManager->spawnVehicleForTesting(0, 0, startPos,
        RoadAwareness::actualLaneDirection(roads[0], 0));
    pass &= check(vehicle != nullptr, "Ambient-destination test: test vehicle spawned successfully");
    if (!vehicle)
        return pass;
    pass &= check(!vehicle->hasDestination(), "Ambient-destination test: sanity check - a freshly spawned vehicle has no destination yet");

    // spawnVehicleForTesting() deliberately never marks a vehicle as
    // ambient traffic (see Vehicle::isAmbientTraffic's declaration
    // comment - every other Phase 1-4 test in this file depends on its
    // test vehicles *not* being auto-routed), so this test marks it
    // explicitly to exercise the same automatic-destination-assignment
    // path real ambient traffic gets from CarManager::spawnVehicleOffScreen.
    vehicle->setAmbientTraffic(true);

    bool gotDestination = false;
    for (int s = 0; s < 600 && !gotDestination; ++s) {
        game.advanceSimulationForTesting(0.1f, 1);
        if (vehicle->hasDestination())
            gotDestination = true;
    }
    pass &= check(gotDestination,
        "Ambient-destination test: the vehicle is automatically given a random, reachable destination once it reaches a decision point");

    parkVehicleFarAway(vehicle);
    return pass;
}

// Phase 5: a vehicle given an explicit, reachable destination actually
// gets there - the real end-to-end behavior every other Phase 5 unit
// test (RoadGraphTests.cpp, RouterTests.cpp) only verifies the
// individual pieces of. The destination is chosen close enough (within
// 2000px straight-line) to keep the bound below generous but not
// excessive, consistent with this file's existing "generous, not tight"
// performance-bound philosophy.
bool testVehicleFollowsRouteToDestination(GameManager& game) {
    bool pass = true;
    CarManager* carManager = game.getCarManager();
    pass &= check(carManager != nullptr, "Route-completion test: car manager exists");
    if (!carManager)
        return pass;
    const auto& roads = carManager->getRoads();
    pass &= check(!roads.empty(), "Route-completion test: real map has roads");
    if (roads.empty())
        return pass;

    const RoadGraph& graph = game.getRoadGraph();
    Router& router = game.getRouter();

    std::size_t startRoadIdx = 0;
    const RoadSegment& startRoad = roads[startRoadIdx];
    std::string startDir = RoadAwareness::actualLaneDirection(startRoad, 0);
    sf::Vector2f startPos = startRoad.getLaneEdge(0, true);

    // Keep the whole 2000px-radius destination search area (see
    // kMaxDestDistSq below) on-screen for the entire run - otherwise
    // CarManager's own stuck-vehicle safety valve (updateImpl's
    // top-of-loop check) could flag this vehicle destroyed during a
    // single unlucky frame (e.g. the exact frame it stops for a red
    // light, before that frame's gate has set the flag that would
    // otherwise exempt it) and, finding it off-screen, silently recycle
    // it out from under this test - exactly the same test-isolation
    // hazard already documented on Safe-clearing/Route-safety's use of
    // setGameViewSizeForTesting.
    game.setGameViewSizeForTesting({ 6000.f, 6000.f });
    game.setGameViewCenterForTesting(startPos);

    Vehicle* vehicle = carManager->spawnVehicleForTesting(startRoadIdx, 0, startPos, startDir);
    pass &= check(vehicle != nullptr, "Route-completion test: test vehicle spawned successfully");
    if (!vehicle)
        return pass;

    std::size_t startNode = graph.findNode(startRoadIdx, startDir);
    pass &= check(startNode != RoadGraph::npos, "Route-completion test: the start position resolves to a graph node");
    if (startNode == RoadGraph::npos) {
        parkVehicleFarAway(vehicle);
        return pass;
    }

    sf::Vector2f startPoint = graph.node(startNode).exitPoint;
    std::size_t destNode = RoadGraph::npos;
    std::size_t destRoadIdx = 0;
    constexpr float kMaxDestDistSq = 2000.f * 2000.f;
    for (std::size_t candidate = 0; candidate < graph.nodeCount(); ++candidate) {
        if (candidate == startNode || graph.node(candidate).roadIndex == startRoadIdx)
            continue;
        sf::Vector2f d = graph.node(candidate).exitPoint - startPoint;
        if (d.x * d.x + d.y * d.y > kMaxDestDistSq)
            continue;
        if (!router.findRoute(graph, startNode, candidate).empty()) {
            destNode = candidate;
            destRoadIdx = graph.node(candidate).roadIndex;
            break;
        }
    }
    pass &= check(destNode != RoadGraph::npos, "Route-completion test: a reasonably nearby, reachable destination exists on the real map");
    if (destNode == RoadGraph::npos) {
        parkVehicleFarAway(vehicle);
        return pass;
    }

    vehicle->setDestinationNode(destNode);

    // Generous bound: a legitimate route can cross a controlled
    // intersection and need to wait out close to a full light cycle
    // (worst case well under 20s), possibly more than once - 1500 frames
    // (150 simulated seconds) comfortably covers that without the bound
    // itself becoming the limiting factor, consistent with this file's
    // "generous, not tight" performance-bound philosophy elsewhere.
    bool arrived = false;
    for (int s = 0; s < 1500 && !arrived; ++s) {
        game.advanceSimulationForTesting(0.1f, 1);
        if (vehicle->getCurrentRoad() == &roads[destRoadIdx])
            arrived = true;
    }
    pass &= check(arrived, "Route-completion test: the vehicle actually reaches its assigned destination road within a generous frame bound");

    parkVehicleFarAway(vehicle);
    return pass;
}

// Phase 5: a deliberately invalid planned next step (route.front()
// pointing somewhere the vehicle's actual current lane/position can't
// legally or physically reach - see tryExecuteTurnOnto) must not freeze
// the vehicle forever. CarManager::tryFollowRoute recalculates once
// toward the same destination and, failing that, falls back to the
// pre-Phase-5 random turn selection - this checks the vehicle actually
// ends up on a *different* road (the only way either recovery path can
// succeed), not just that it's still cruising toward a dead end.
bool testRouteRecoversFromInvalidPlannedTurn(GameManager& game) {
    bool pass = true;
    CarManager* carManager = game.getCarManager();
    pass &= check(carManager != nullptr, "Invalid-route test: car manager exists");
    if (!carManager)
        return pass;
    const auto& roads = carManager->getRoads();
    const RoadGraph& graph = game.getRoadGraph();
    Router& router = game.getRouter();
    pass &= check(!roads.empty() && graph.nodeCount() > 1, "Invalid-route test: real map has roads and graph nodes");
    if (roads.empty() || graph.nodeCount() < 2)
        return pass;

    sf::Vector2f startPos = roads[0].getLaneEdge(0, true);
    std::string startDir = RoadAwareness::actualLaneDirection(roads[0], 0);
    // See Route-completion test's comment on why this matters - keeps
    // CarManager's stuck-vehicle safety valve from silently recycling
    // this vehicle out from under the test if it's ever off-screen on
    // the exact frame that check runs.
    game.setGameViewSizeForTesting({ 6000.f, 6000.f });
    game.setGameViewCenterForTesting(startPos);

    Vehicle* vehicle = carManager->spawnVehicleForTesting(0, 0, startPos, startDir);
    pass &= check(vehicle != nullptr, "Invalid-route test: test vehicle spawned successfully");
    if (!vehicle)
        return pass;

    // Determinism fix: destinationCandidate must be a node the Router can
    // actually find a path to from the vehicle's real starting node, not
    // merely "any node on a different road". Without this check, an
    // unreachable pick (e.g. across a one-way-only boundary in the
    // directed graph) makes tryFollowRoute's own recalculation attempt
    // fail via ensureRoute() before it ever re-validates a real turn,
    // silently handing the whole rest of the test to CarManager's
    // ordinary ambient-wandering fallback - which has no destination to
    // aim for and can, rarely, take longer than this test's bound to
    // happen off this road by chance. Verifying reachability up front
    // (exactly like production's assignRandomDestination and the
    // six-phase smoke test already do) guarantees the recalculation this
    // test is actually meant to exercise gets a real chance to run, with
    // no change to CarManager/production behavior and no change to the
    // assertion below.
    std::size_t startNode = graph.findNode(0, startDir);
    std::size_t destinationCandidate = RoadGraph::npos;
    std::size_t bogusNode = RoadGraph::npos;
    if (startNode != RoadGraph::npos) {
        for (std::size_t n = 0; n < graph.nodeCount(); ++n) {
            if (graph.node(n).roadIndex == 0)
                continue;
            if (destinationCandidate == RoadGraph::npos && !router.findRoute(graph, startNode, n).empty())
                destinationCandidate = n;
            else if (bogusNode == RoadGraph::npos)
                bogusNode = n;
            if (destinationCandidate != RoadGraph::npos && bogusNode != RoadGraph::npos)
                break;
        }
    }
    pass &= check(destinationCandidate != RoadGraph::npos && bogusNode != RoadGraph::npos,
        "Invalid-route test: a reachable destination and a distinct bogus next step both exist");
    if (destinationCandidate == RoadGraph::npos || bogusNode == RoadGraph::npos) {
        parkVehicleFarAway(vehicle);
        return pass;
    }

    // A single-element "route" straight to an unrelated node, from a
    // road (0) the vehicle isn't even on a matching lane/position for -
    // tryExecuteTurnOnto's real geometry check must reject this, exactly
    // the "planned turn became invalid" scenario.
    vehicle->setDestinationNode(destinationCandidate);
    vehicle->setRoute({ bogusNode, destinationCandidate });

    bool reachedAnotherRoad = false;
    for (int s = 0; s < 1500 && !reachedAnotherRoad; ++s) { // see Route-completion test's comment on this bound
        game.advanceSimulationForTesting(0.1f, 1);
        if (vehicle->getCurrentRoad() != &roads[0])
            reachedAnotherRoad = true;
    }
    pass &= check(reachedAnotherRoad,
        "Invalid-route test: despite a deliberately invalid planned turn, the vehicle still finds its way onto a different road (recalculated or fell back) rather than freezing forever");

    parkVehicleFarAway(vehicle);
    return pass;
}

// Phase 5: a vehicle actively following a route must never treat "my
// route says go through here" as permission to bypass an existing
// safety gate - same real-map setup as testVehicleObeysTrafficLight,
// but with an explicit destination/route crossing the controlled
// intersection assigned before the light is ever checked.
bool testRouteFollowingObeysRedLight(GameManager& game) {
    bool pass = true;
    const auto& intersections = game.getIntersections();
    const auto& controlled = game.getIntersectionHasTrafficLight();
    const auto& roads = game.getRoads();

    std::size_t interIdx = intersections.size();
    for (std::size_t i = 0; i < intersections.size() && i < controlled.size(); ++i) {
        if (controlled[i]) { interIdx = i; break; }
    }
    pass &= check(interIdx < intersections.size(), "Route-safety test: at least one real intersection is controlled");
    if (interIdx >= intersections.size())
        return pass;

    std::size_t horizontalRoadIdx = roads.size();
    for (std::size_t r : intersections[interIdx].approachRoadIndices) {
        if (r < roads.size() && (roads[r].direction == "left" || roads[r].direction == "right")) {
            horizontalRoadIdx = r;
            break;
        }
    }
    pass &= check(horizontalRoadIdx < roads.size(), "Route-safety test: the controlled intersection has a horizontal approach road");
    if (horizontalRoadIdx >= roads.size())
        return pass;

    const RoadSegment& road = roads[horizontalRoadIdx];
    sf::Vector2f dirVec = (road.direction == "right") ? sf::Vector2f(1.f, 0.f) : sf::Vector2f(-1.f, 0.f);
    sf::Vector2f center = intersections[interIdx].center;

    game.setGameViewSizeForTesting({ 4000.f, 4000.f });
    game.setGameViewCenterForTesting(center);

    const float dt = 0.1f;

    bool becameRed = false;
    for (int s = 0; s < 250 && !becameRed; ++s) {
        game.advanceSimulationForTesting(dt, 1);
        auto it = game.getTrafficLights().find(interIdx);
        if (it != game.getTrafficLights().end() && it->second.getStateForDirection(road.direction) == SignalState::Red)
            becameRed = true;
    }
    pass &= check(becameRed, "Route-safety test: the horizontal approach's light reaches Red within one cycle");
    if (!becameRed)
        return pass;

    sf::Vector2f startPos = center - dirVec * 100.f;
    CarManager* carManager = game.getCarManager();
    pass &= check(carManager != nullptr, "Route-safety test: car manager exists");
    if (!carManager)
        return pass;
    Vehicle* vehicle = carManager->spawnVehicleForTesting(horizontalRoadIdx, 0, startPos, road.direction);
    pass &= check(vehicle != nullptr, "Route-safety test: test vehicle spawned successfully");
    if (!vehicle)
        return pass;

    const RoadGraph& graph = game.getRoadGraph();
    std::size_t startNode = graph.findNode(horizontalRoadIdx, road.direction);
    std::size_t destNode = RoadGraph::npos;
    if (startNode != RoadGraph::npos) {
        for (std::size_t n = 0; n < graph.nodeCount(); ++n) {
            if (graph.node(n).roadIndex == horizontalRoadIdx)
                continue;
            if (!game.getRouter().findRoute(graph, startNode, n).empty()) { destNode = n; break; }
        }
    }
    pass &= check(destNode != RoadGraph::npos, "Route-safety test: a destination beyond the start road exists to route toward");
    if (destNode != RoadGraph::npos)
        vehicle->setDestinationNode(destNode);

    bool stoppedForRed = false;
    bool droveThroughWhileRed = false;
    for (int s = 0; s < 150; ++s) {
        auto it = game.getTrafficLights().find(interIdx);
        bool stillRed = it != game.getTrafficLights().end() && it->second.getStateForDirection(road.direction) == SignalState::Red;
        if (!stillRed)
            break;
        game.advanceSimulationForTesting(dt, 1);
        if (vehicle->isStoppedForRedLight())
            stoppedForRed = true;
        sf::Vector2f toVehicle = vehicle->getPosition() - center;
        if (toVehicle.x * dirVec.x + toVehicle.y * dirVec.y > 15.f)
            droveThroughWhileRed = true;
    }
    pass &= check(stoppedForRed, "Route-safety test: a vehicle actively following a route still reports stopped for a red light on its approach");
    pass &= check(!droveThroughWhileRed, "Route-safety test: a vehicle actively following a route never drives through the intersection while its light is red");

    parkVehicleFarAway(vehicle);
    return pass;
}

// Phase 5: VehiclePool::returnVehicle() must clear a recycled vehicle's
// destination/route (see Vehicle::clearRoute()'s declaration comment) -
// exercised through the real destroy-and-recycle path CarManager's own
// cleanup loop uses (flag destroyed, move off whatever view is passed,
// run one real update()), not by calling pool internals directly (the
// pool is private to CarManager).
bool testVehicleRouteClearedOnPoolRecycle(GameManager& game) {
    bool pass = true;
    CarManager* carManager = game.getCarManager();
    pass &= check(carManager != nullptr, "Route-recycle test: car manager exists");
    if (!carManager)
        return pass;
    const auto& roads = carManager->getRoads();
    pass &= check(!roads.empty(), "Route-recycle test: real map has roads");
    if (roads.empty())
        return pass;

    Vehicle* vehicle = carManager->spawnVehicleForTesting(0, 0, roads[0].getLaneEdge(0, true),
        RoadAwareness::actualLaneDirection(roads[0], 0));
    pass &= check(vehicle != nullptr, "Route-recycle test: test vehicle spawned successfully");
    if (!vehicle)
        return pass;

    vehicle->setDestinationNode(0);
    vehicle->setRoute({ 0, 1, 2 });
    pass &= check(vehicle->hasDestination() && !vehicle->getRoute().empty(),
        "Route-recycle test: sanity check - route state is actually set before recycling");

    vehicle->setDestroyed(true);
    vehicle->setPosition({ -100000.f, -100000.f });
    sf::View farView(sf::FloatRect(0.f, 0.f, 500.f, 500.f)); // deliberately nowhere near the vehicle's new position
    carManager->update(0.1f, {}, farView);

    pass &= check(!vehicle->hasDestination() && vehicle->getRoute().empty(),
        "Route-recycle test: the pooled vehicle's destination and route are both cleared once it's recycled");

    return pass;
}

// Phase 5 finalization review: verifies the narrowed collision-avoidance
// deadlock fix (see CarManager.cpp's collision-check declaration
// comment) didn't trade a deadlock for a new safety gap. A vehicle
// approaching from behind at full cruising speed - not yet stopped for
// anything itself - must still brake via the generic collision-
// avoidance check and never overlap a vehicle legitimately stopped
// ahead of it at the same red light. Uses two real vehicles and the
// real traffic-light gate chain (same setup as Route-safety test)
// rather than hand-set flags, so the fix's actual exemption condition
// (both vehicles' real isStoppedForRedLight()/getSpeed() state) is
// genuinely exercised, not bypassed.
bool testFastApproachingVehicleStillBrakesForStoppedVehicle(GameManager& game) {
    bool pass = true;
    const auto& intersections = game.getIntersections();
    const auto& controlled = game.getIntersectionHasTrafficLight();
    const auto& roads = game.getRoads();

    std::size_t interIdx = intersections.size();
    for (std::size_t i = 0; i < intersections.size() && i < controlled.size(); ++i) {
        if (controlled[i]) { interIdx = i; break; }
    }
    pass &= check(interIdx < intersections.size(), "Rear-end-safety test: at least one real intersection is controlled");
    if (interIdx >= intersections.size())
        return pass;

    std::size_t horizontalRoadIdx = roads.size();
    for (std::size_t r : intersections[interIdx].approachRoadIndices) {
        if (r < roads.size() && (roads[r].direction == "left" || roads[r].direction == "right")) {
            horizontalRoadIdx = r;
            break;
        }
    }
    pass &= check(horizontalRoadIdx < roads.size(), "Rear-end-safety test: the controlled intersection has a horizontal approach road");
    if (horizontalRoadIdx >= roads.size())
        return pass;

    const RoadSegment& road = roads[horizontalRoadIdx];
    sf::Vector2f dirVec = (road.direction == "right") ? sf::Vector2f(1.f, 0.f) : sf::Vector2f(-1.f, 0.f);
    sf::Vector2f center = intersections[interIdx].center;

    game.setGameViewSizeForTesting({ 4000.f, 4000.f });
    game.setGameViewCenterForTesting(center);

    const float dt = 0.1f;
    bool becameRed = false;
    for (int s = 0; s < 250 && !becameRed; ++s) {
        game.advanceSimulationForTesting(dt, 1);
        auto it = game.getTrafficLights().find(interIdx);
        if (it != game.getTrafficLights().end() && it->second.getStateForDirection(road.direction) == SignalState::Red)
            becameRed = true;
    }
    pass &= check(becameRed, "Rear-end-safety test: the horizontal approach's light reaches Red within one cycle");
    if (!becameRed)
        return pass;

    CarManager* carManager = game.getCarManager();
    pass &= check(carManager != nullptr, "Rear-end-safety test: car manager exists");
    if (!carManager)
        return pass;

    // Front vehicle: right at the stop line, catches the red light
    // almost immediately. Back vehicle: far enough behind that it's
    // still closing the distance at full cruise speed once the front
    // one is already fully, legitimately stopped - the exact scenario
    // the narrowed exemption needs to stay safe for.
    sf::Vector2f frontStart = center - dirVec * 90.f;
    sf::Vector2f backStart = center - dirVec * 250.f;
    Vehicle* front = carManager->spawnVehicleForTesting(horizontalRoadIdx, 0, frontStart, road.direction);
    Vehicle* back = carManager->spawnVehicleForTesting(horizontalRoadIdx, 0, backStart, road.direction);
    pass &= check(front != nullptr && back != nullptr, "Rear-end-safety test: both test vehicles spawned successfully");
    if (!front || !back)
        return pass;

    bool everOverlapped = false;
    bool frontEverStoppedForRed = false;
    for (int s = 0; s < 150; ++s) {
        game.advanceSimulationForTesting(dt, 1);
        if (front->getSprite().getGlobalBounds().intersects(back->getSprite().getGlobalBounds()))
            everOverlapped = true;
        if (front->isStoppedForRedLight())
            frontEverStoppedForRed = true;
    }
    pass &= check(!everOverlapped,
        "Rear-end-safety test: a vehicle approaching from behind never overlaps a vehicle legitimately stopped ahead of it at the same red light");
    // Tracked across the whole run, not just the final frame - the light
    // may have legitimately cycled back to green for this approach
    // before the run ends, which would be a correct resumption, not a
    // test failure.
    pass &= check(frontEverStoppedForRed,
        "Rear-end-safety test: sanity check - the front vehicle was actually observed stopped for the red light at some point during the run");

    parkVehicleFarAway(front);
    parkVehicleFarAway(back);
    return pass;
}

// Bounded end-to-end smoke test exercising all six traffic-system
// phases together, in one continuous run against the real map: Phase 0
// (intersection/crosswalk detection), Phase 1 (pedestrian crosswalk
// awareness), Phase 2 (vehicle crosswalk yielding), Phase 3 (traffic
// lights), Phase 4 (intersection occupancy/right-of-way), and Phase 5
// (intelligent vehicle routing). Deliberately not a substitute for any
// phase's own focused tests elsewhere in this file - this only confirms
// all six still produce real, observable activity *simultaneously*,
// without interfering with each other, within one bounded run.
bool testSixPhaseEndToEndSmoke(GameManager& game) {
    bool pass = true;

    // Phase 0: intersections/crosswalks were actually detected on the real map.
    pass &= check(!game.getIntersections().empty(), "Smoke test (Phase 0): at least one real intersection was detected");
    pass &= check(!game.getCrosswalks().empty(), "Smoke test (Phase 0): at least one real crosswalk was detected");

    CarManager* carManager = game.getCarManager();
    PedestrianManager* pedManager = game.getPedestrianManager();
    pass &= check(carManager != nullptr && pedManager != nullptr, "Smoke test: car and pedestrian managers exist");
    if (!carManager || !pedManager)
        return pass;

    const auto& crosswalks = game.getCrosswalks();
    const auto& roads = game.getRoads();
    const auto& intersections = game.getIntersections();
    const auto& controlledLights = game.getIntersectionHasTrafficLight();
    const auto& managed = game.getIntersectionManaged();

    // Phase 2 setup: a pedestrian placed directly on a known crosswalk
    // (position alone is enough for occupancy - see
    // PedestrianManager::getCrosswalkOccupancy), with a test vehicle
    // approaching that same crosswalk's road.
    Vehicle* yieldingVehicle = nullptr;
    pass &= check(!crosswalks.empty() && crosswalks[0].roadIndex < roads.size(),
        "Smoke test: crosswalk 0 and its road are resolvable");
    if (!crosswalks.empty() && crosswalks[0].roadIndex < roads.size()) {
        const Crosswalk& cw = crosswalks[0];
        const RoadSegment& road = roads[cw.roadIndex];
        sf::Vector2f cwCenter(cw.bounds.left + cw.bounds.width / 2.f, cw.bounds.top + cw.bounds.height / 2.f);
        pedManager->spawnPedestrian(cwCenter);

        sf::Vector2f dirVec(0.f, 0.f);
        if (road.direction == "up") dirVec = { 0.f, -1.f };
        else if (road.direction == "down") dirVec = { 0.f, 1.f };
        else if (road.direction == "left") dirVec = { -1.f, 0.f };
        else if (road.direction == "right") dirVec = { 1.f, 0.f };
        sf::Vector2f startPos = cwCenter - dirVec * 80.f;
        yieldingVehicle = carManager->spawnVehicleForTesting(cw.roadIndex, 0, startPos, road.direction);
        pass &= check(yieldingVehicle != nullptr, "Smoke test: Phase 2 test vehicle spawned successfully");
    }

    // Phase 3 setup: a test vehicle approaching a controlled
    // intersection. Deterministically waits for that approach's light
    // to actually be Red first (same bounded, re-checked-every-frame
    // pattern as the dedicated Route-safety/Rear-end-safety tests above)
    // rather than hoping the 800-frame run below happens to catch a red
    // phase by luck.
    std::size_t controlledIdx = intersections.size();
    std::size_t controlledRoadIdx = roads.size();
    for (std::size_t i = 0; i < intersections.size() && i < controlledLights.size(); ++i) {
        if (!controlledLights[i]) continue;
        for (std::size_t r : intersections[i].approachRoadIndices) {
            if (r < roads.size()) { controlledIdx = i; controlledRoadIdx = r; break; }
        }
        if (controlledIdx < intersections.size()) break;
    }
    pass &= check(controlledIdx < intersections.size(), "Smoke test: at least one controlled intersection with an approach road exists");
    Vehicle* lightVehicle = nullptr;
    if (controlledRoadIdx < roads.size()) {
        const RoadSegment& road = roads[controlledRoadIdx];

        bool controlledBecameRed = false;
        for (int s = 0; s < 250 && !controlledBecameRed; ++s) {
            game.advanceSimulationForTesting(0.1f, 1);
            auto it = game.getTrafficLights().find(controlledIdx);
            if (it != game.getTrafficLights().end() && it->second.getStateForDirection(road.direction) == SignalState::Red)
                controlledBecameRed = true;
        }
        pass &= check(controlledBecameRed, "Smoke test: the Phase 3 approach's light reaches Red within one cycle");

        sf::Vector2f center = intersections[controlledIdx].center;
        sf::Vector2f dirVec(0.f, 0.f);
        if (road.direction == "up") dirVec = { 0.f, -1.f };
        else if (road.direction == "down") dirVec = { 0.f, 1.f };
        else if (road.direction == "left") dirVec = { -1.f, 0.f };
        else if (road.direction == "right") dirVec = { 1.f, 0.f };
        sf::Vector2f startPos = center - dirVec * 90.f;
        lightVehicle = carManager->spawnVehicleForTesting(controlledRoadIdx, 0, startPos, road.direction);
        pass &= check(lightVehicle != nullptr, "Smoke test: Phase 3 test vehicle spawned successfully");
    }

    // Phase 5 setup: an explicit destination on a different road,
    // reachable within a modest straight-line radius - same technique as
    // Route-completion test.
    const RoadGraph& graph = game.getRoadGraph();
    Router& router = game.getRouter();
    Vehicle* routedVehicle = nullptr;
    std::size_t routedDestRoadIdx = roads.size();
    if (!roads.empty()) {
        std::size_t startRoadIdx = 0;
        std::string startDir = RoadAwareness::actualLaneDirection(roads[startRoadIdx], 0);
        sf::Vector2f startPos = roads[startRoadIdx].getLaneEdge(0, true);
        routedVehicle = carManager->spawnVehicleForTesting(startRoadIdx, 0, startPos, startDir);
        pass &= check(routedVehicle != nullptr, "Smoke test: Phase 5 test vehicle spawned successfully");
        if (routedVehicle) {
            std::size_t startNode = graph.findNode(startRoadIdx, startDir);
            sf::Vector2f startPoint = (startNode != RoadGraph::npos) ? graph.node(startNode).exitPoint : startPos;
            constexpr float kMaxDestDistSq = 2000.f * 2000.f;
            for (std::size_t candidate = 0; candidate < graph.nodeCount() && startNode != RoadGraph::npos; ++candidate) {
                if (candidate == startNode || graph.node(candidate).roadIndex == startRoadIdx)
                    continue;
                sf::Vector2f d = graph.node(candidate).exitPoint - startPoint;
                if (d.x * d.x + d.y * d.y > kMaxDestDistSq)
                    continue;
                if (!router.findRoute(graph, startNode, candidate).empty()) {
                    routedVehicle->setDestinationNode(candidate);
                    routedDestRoadIdx = graph.node(candidate).roadIndex;
                    break;
                }
            }
            pass &= check(routedDestRoadIdx < roads.size(), "Smoke test: a reachable Phase 5 destination exists on the real map");
        }
    }

    // One continuous, bounded run - 800 frames (80 simulated seconds) -
    // sampling evidence of all six phases as it goes, rather than six
    // separate sequential runs.
    bool pedestrianEverCrossed = false;   // Phase 1 (any real ambient pedestrian)
    bool vehicleEverYielded = false;      // Phase 2
    bool vehicleEverStoppedForRed = false; // Phase 3
    bool intersectionEverHadActivity = false; // Phase 4
    bool routedVehicleMadeProgress = false;   // Phase 5

    for (int s = 0; s < 800; ++s) {
        game.advanceSimulationForTesting(0.1f, 1);

        if (!pedestrianEverCrossed) {
            for (const auto& ped : pedManager->getPedestrians()) {
                if (ped->getNavState() == PedestrianNavState::Crossing) {
                    pedestrianEverCrossed = true;
                    break;
                }
            }
        }
        if (yieldingVehicle && yieldingVehicle->isYieldingForCrosswalk())
            vehicleEverYielded = true;
        if (lightVehicle && lightVehicle->isStoppedForRedLight())
            vehicleEverStoppedForRed = true;
        if (!intersectionEverHadActivity && (s % 20 == 0)) {
            IntersectionManager& mgr = game.getIntersectionManager();
            for (std::size_t i = 0; i < intersections.size() && i < managed.size(); ++i) {
                if (!managed[i]) continue;
                if (mgr.getOccupantCount(i) > 0 || mgr.getQueueLength(i, intersections[i].center) > 0) {
                    intersectionEverHadActivity = true;
                    break;
                }
            }
        }
        if (routedVehicle && routedDestRoadIdx < roads.size() &&
            routedVehicle->getCurrentRoad() != (roads.empty() ? nullptr : &roads[0]))
            routedVehicleMadeProgress = true;
    }

    pass &= check(pedestrianEverCrossed, "Smoke test (Phase 1): at least one real ambient pedestrian reached Crossing state during the run");
    pass &= check(vehicleEverYielded, "Smoke test (Phase 2): the deterministic vehicle yielded for the occupied crosswalk at some point");
    pass &= check(vehicleEverStoppedForRed, "Smoke test (Phase 3): the deterministic vehicle reported stopped for a red light at some point");
    pass &= check(intersectionEverHadActivity, "Smoke test (Phase 4): at least one of the 329 managed intersections showed occupancy or queue activity at some point");
    pass &= check(routedVehicleMadeProgress, "Smoke test (Phase 5): the routed vehicle actually left its starting road while following its route");

    if (yieldingVehicle) parkVehicleFarAway(yieldingVehicle);
    if (lightVehicle) parkVehicleFarAway(lightVehicle);
    if (routedVehicle) parkVehicleFarAway(routedVehicle);
    return pass;
}

// Phase 3 (traffic lights): explicitly verifies that a world restart
// resets every controlled intersection's TrafficLightController back to
// its initial phase/timer, rather than a stale mid-cycle phase surviving
// into the new game session. Deliberately advances a controller well off
// its initial phase first, so this can't pass merely by chance ("it was
// already at VerticalGreen"). Performs a real restart
// (simulateRestartForTesting()), so this must run last among the
// GameManager-based tests - every pointer any earlier test held into the
// previous world instance is invalidated once this runs.
bool testTrafficLightsResetOnRestart(GameManager& game) {
    bool pass = true;
    const auto& beforeLights = game.getTrafficLights();
    pass &= check(!beforeLights.empty(), "Traffic-light reset test: at least one intersection is controlled before restarting");
    if (beforeLights.empty())
        return pass;

    game.advanceSimulationForTesting(0.1f, 50); // 5 simulated seconds - well into the first phase

    bool anyAdvanced = false;
    for (const auto& [idx, controller] : game.getTrafficLights()) {
        if (controller.getPhase() != TrafficLightController::Phase::VerticalGreen
            || controller.getPhaseTimeRemaining() < 7.9f) {
            anyAdvanced = true;
            break;
        }
    }
    pass &= check(anyAdvanced, "Traffic-light reset test: simulating time actually advances a controller's phase/timer");

    // Phase 4: also force a vehicle into some intersection's queue before
    // restarting, directly via the IntersectionManager (no geometry
    // needed - see its declaration comment), so the post-restart check
    // below can't pass merely because nothing was ever queued to begin
    // with.
    IntersectionManager& mgrBefore = game.getIntersectionManager();
    CarManager* carManager = game.getCarManager();
    pass &= check(carManager != nullptr, "Traffic-light reset test: car manager exists");
    // Must stay within IntersectionManager's own distance-based staleness
    // purge of whichever center is used below - see
    // testIntersectionPreventsSimultaneousConflictingEntry's comment.
    sf::Vector2f intersectionCenter = game.getIntersections().empty() ? sf::Vector2f(0.f, 0.f) : game.getIntersections()[0].center;
    if (carManager) {
        Vehicle* occupant = carManager->spawnVehicleForTesting(0, 0, intersectionCenter, "left");
        Vehicle* queued = carManager->spawnVehicleForTesting(0, 0, intersectionCenter, "up");
        if (occupant && queued) {
            mgrBefore.beginFrame();
            mgrBefore.recordOccupant(0, occupant);
            mgrBefore.requestEntry(0, queued, "up", intersectionCenter);
            pass &= check(mgrBefore.getQueueLength(0, intersectionCenter) == 1,
                "Traffic-light reset test: a vehicle is actually queued at intersection 0 before restarting");
        }
    }

    // Phase 5: also populate the route cache before restarting, so the
    // post-restart check below can't pass merely because nothing was
    // ever cached to begin with.
    const RoadGraph& graphBefore = game.getRoadGraph();
    Router& routerBefore = game.getRouter();
    std::size_t nodeCountBefore = graphBefore.nodeCount();
    pass &= check(nodeCountBefore > 0, "Traffic-light reset test: the road graph is built before restarting");
    if (nodeCountBefore >= 2) {
        routerBefore.findRoute(graphBefore, 0, 1);
        pass &= check(routerBefore.getCacheSizeForTesting() > 0,
            "Traffic-light reset test: the route cache actually holds something before restarting");
    }

    game.simulateRestartForTesting();

    const auto& afterLights = game.getTrafficLights();
    pass &= check(!afterLights.empty(), "Traffic-light reset test: at least one intersection is controlled again after restarting");
    bool allReset = !afterLights.empty();
    for (const auto& [idx, controller] : afterLights) {
        if (controller.getPhase() != TrafficLightController::Phase::VerticalGreen
            || controller.getPhaseTimeRemaining() < 7.99f) {
            allReset = false;
        }
    }
    pass &= check(allReset, "Traffic-light reset test: every controller is back at a fresh VerticalGreen phase after restarting");

    IntersectionManager& mgrAfter = game.getIntersectionManager();
    sf::Vector2f intersectionCenterAfter = game.getIntersections().empty() ? sf::Vector2f(0.f, 0.f) : game.getIntersections()[0].center;
    pass &= check(mgrAfter.getQueueLength(0, intersectionCenterAfter) == 0,
        "Traffic-light reset test: intersection 0's queue is empty again after restarting - no stale pre-restart vehicle survives");
    pass &= check(mgrAfter.getOccupantCount(0) == 0,
        "Traffic-light reset test: intersection 0's occupancy is also clear immediately after restarting");

    // Phase 5: the road graph is rebuilt fresh (not just left as-is from
    // the previous world) and the route cache is cleared - a cached
    // route computed against the previous world's graph would be
    // meaningless (and, since nodes are just indices, could even
    // silently resolve to an unrelated node in the new graph).
    const RoadGraph& graphAfter = game.getRoadGraph();
    pass &= check(graphAfter.nodeCount() > 0, "Traffic-light reset test: the road graph is rebuilt (non-empty) after restarting");
    pass &= check(game.getRouter().getCacheSizeForTesting() == 0,
        "Traffic-light reset test: the route cache is empty again after restarting - no stale pre-restart route survives");

    return pass;
}

} // namespace

// Bounded, headless-friendly live-visual smoke check: reaches a fully
// populated Playing-state world the same way the regression test does
// (simulateRestartForTesting(), skipping the mouse-driven main menu
// entirely), runs the simulation forward long enough for some ambient
// pedestrians to engage a crosswalk, turns on the F9 debug overlay, and
// renders a handful of real frames (same render() the main loop uses) so an
// external screenshot tool can capture actual gameplay - then exits on its
// own after a fixed number of frames. No wall-clock sleep loop and no
// reliance on synthetic mouse/keyboard input reaching the window.
int runLiveVisualSmokeCheck() {
    try {
        ResourceInitializer::loadInitialResources();
        ResourceInitializer::loadGameResources();
        GameManager game;
        game.simulateRestartForTesting();
        game.setIntersectionDebugForTesting(true);

        // Run the ambient population forward, then point the camera at
        // whichever pedestrian is actively engaging a crosswalk (not just
        // Wandering) and keep tracking it - this captures the F9 overlay's
        // pedestrian nav-state marker on a pedestrian that reached that
        // state through completely ordinary simulation, the same way it
        // would during real play, rather than a scripted one-off.
        PedestrianManager* pedManager = game.getPedestrianManager();
        sf::Vector2f viewCenter(1750.f, 3990.f); // fallback: near the map's second crosswalk

        constexpr int kSearchSteps = 400; // 20 simulated seconds to let the 500-strong population spread out
        Pedestrian* tracked = nullptr;
        for (int i = 0; i < kSearchSteps && !tracked; ++i) {
            game.advanceSimulationForTesting(0.05f, 1);
            if (pedManager) {
                for (const auto& ped : pedManager->getPedestrians()) {
                    if (ped->getNavState() != PedestrianNavState::Wandering) {
                        tracked = ped.get();
                        break;
                    }
                }
            }
        }

        constexpr int kFrames = 8;
        for (int i = 0; i < kFrames; ++i) {
            game.advanceSimulationForTesting(0.05f, 1);
            if (tracked)
                viewCenter = tracked->getPosition();
            game.setGameViewCenterForTesting(viewCenter); // update() re-centers the view on the player every frame
            game.renderOneFrameForTesting();
        }
        std::cout << "Live visual smoke check completed; tracked pedestrian found: "
            << (tracked ? "yes" : "no") << '\n';

        // Hold the final frame on screen for a bounded, fixed duration so an
        // external screenshot tool has a real window of wall-clock time to
        // capture it, then exit on its own - no external input needed.
        constexpr int kHoldSeconds = 45;
        for (int s = 0; s < kHoldSeconds; ++s) {
            std::this_thread::sleep_for(std::chrono::seconds(1));
            game.renderOneFrameForTesting(); // keep redrawing in case of expose events
        }
        return 0;
    }
    catch (const std::exception& ex) {
        std::cerr << "FAIL: exception during live visual smoke check: " << ex.what() << '\n';
        return 1;
    }
}

// Bounded, headless-friendly live-visual smoke check for Phase 2 (vehicle
// crosswalk yielding): unlike runLiveVisualSmokeCheck above (which waits on
// the ambient population to organically produce a crosswalk interaction),
// this deterministically pins a pedestrian on each of the two real
// crosswalks in turn and spawns a test vehicle approaching it - the same
// spawnVehicleForTesting()/setPosition() combination already exercised in
// testVehicleYieldsForOccupiedCrosswalk - so both crosswalks are guaranteed
// to show a yielding vehicle (red "Yielding" F9 marker) next to the
// pedestrian for an external screenshot tool to capture, rather than
// relying on chance. Exits on its own after a fixed, bounded amount of
// simulated and wall-clock time per crosswalk.
int runVehicleYieldSmokeCheck() {
    try {
        ResourceInitializer::loadInitialResources();
        ResourceInitializer::loadGameResources();
        GameManager game;
        game.simulateRestartForTesting();
        game.setIntersectionDebugForTesting(true);

        const auto& roads = game.getRoads();
        const auto& crosswalks = game.getCrosswalks();
        CarManager* carManager = game.getCarManager();
        PedestrianManager* pedManager = game.getPedestrianManager();
        if (!carManager || !pedManager || crosswalks.size() < 2) {
            std::cerr << "FAIL: vehicle-yield smoke check: missing manager or fewer than 2 real crosswalks\n";
            return 1;
        }

        for (std::size_t cwIndex = 0; cwIndex < 2; ++cwIndex) {
            const Crosswalk& cw = crosswalks[cwIndex];
            if (cw.roadIndex >= roads.size()) {
                std::cerr << "FAIL: vehicle-yield smoke check: crosswalk " << cwIndex << " road index out of range\n";
                continue;
            }
            const RoadSegment& road = roads[cw.roadIndex];

            sf::Vector2f dirVec(0.f, 0.f);
            if (road.direction == "up") dirVec = { 0.f, -1.f };
            else if (road.direction == "down") dirVec = { 0.f, 1.f };
            else if (road.direction == "left") dirVec = { -1.f, 0.f };
            else if (road.direction == "right") dirVec = { 1.f, 0.f };
            if (dirVec.x == 0.f && dirVec.y == 0.f) {
                std::cerr << "FAIL: vehicle-yield smoke check: crosswalk " << cwIndex << " road has no recognized direction\n";
                continue;
            }

            sf::Vector2f cwCenter(cw.bounds.left + cw.bounds.width / 2.f, cw.bounds.top + cw.bounds.height / 2.f);
            sf::Vector2f startPos = cwCenter - dirVec * 150.f;

            pedManager->spawnPedestrian(cwCenter);
            Pedestrian* ped = pedManager->getPedestrians().back().get();
            Vehicle* vehicle = carManager->spawnVehicleForTesting(cw.roadIndex, 0, startPos, road.direction);
            std::cout << "Vehicle-yield smoke check: crosswalk " << cwIndex
                << " test vehicle spawned: " << (vehicle ? "yes" : "no") << '\n';

            bool yieldSeen = false;
            constexpr int kApproachSteps = 100; // 10 simulated seconds - plenty for a 150px approach
            for (int i = 0; i < kApproachSteps; ++i) {
                ped->setPosition(cwCenter); // keep the pedestrian pinned on the crosswalk
                game.advanceSimulationForTesting(0.1f, 1);
                if (vehicle && vehicle->isYieldingForCrosswalk())
                    yieldSeen = true;
            }
            std::cout << "Vehicle-yield smoke check: crosswalk " << cwIndex
                << " vehicle yielded: " << (yieldSeen ? "yes" : "no") << '\n';

            // Hold on this crosswalk, camera centered on it, for a bounded
            // wall-clock window so an external screenshot tool can capture
            // the "Yielding" F9 marker next to the pedestrian.
            constexpr int kHoldSeconds = 15;
            for (int s = 0; s < kHoldSeconds; ++s) {
                ped->setPosition(cwCenter);
                game.setGameViewCenterForTesting(cwCenter);
                std::this_thread::sleep_for(std::chrono::seconds(1));
                game.renderOneFrameForTesting();
            }
        }
        return 0;
    }
    catch (const std::exception& ex) {
        std::cerr << "FAIL: exception during vehicle-yield smoke check: " << ex.what() << '\n';
        return 1;
    }
}

int main(int argc, char** argv) {
    if (argc > 1 && std::string(argv[1]) == "--smoke") {
        return runLiveVisualSmokeCheck();
    }
    if (argc > 1 && std::string(argv[1]) == "--smoke-vehicles") {
        return runVehicleYieldSmokeCheck();
    }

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

        // Test-only: grow the final restart's CarManager vehicle pool well
        // beyond its production default (20 - see CarManager's constructor
        // declaration comment) before any phase test below spawns a single
        // test vehicle. Every phase test below spawns via
        // spawnVehicleForTesting() and most deliberately never return their
        // vehicles to the pool (see parkVehicleFarAway()'s declaration
        // comment below), so cumulative demand across all phases already
        // exceeds the production default; +250 (raised from +100, then
        // +150, for Phase 5's additional test functions and the
        // occasional run where real ambient traffic or pedestrian
        // approach-candidate retries happen to consume more than usual)
        // keeps generous headroom for the current suite plus future
        // growth, same reasoning the production default itself used
        // before this capacity split.
        if (CarManager* carManager = game.getCarManager())
            carManager->expandVehiclePoolForTesting(250);

        // Test-only player-death/implicit-reset protection (see
        // GameManager::advanceSimulationForTesting's declaration
        // comment) now lives centrally in that function itself, called
        // by every test below - no per-test top-up needed here anymore.

        // Phase 1 (pedestrian crosswalk awareness): reuses the final restart's
        // world state (roads/crosswalks/ambient pedestrian population) from
        // the loop above rather than restarting again.
        if (!testCrosswalkApproachAndCrossing(game))
            pass = false;
        if (!testNoWanderingPedestrianIllegallyOnRoad(game))
            pass = false;

        // Phase 2 (vehicle crosswalk yielding): same reused world state as
        // the Phase 1 checks above.
        if (!testVehicleYieldsForOccupiedCrosswalk(game))
            pass = false;
        if (!testCrosswalkOccupancyDetection(game))
            pass = false;

        // Phase 2 finalization: multiple pedestrians, multiple lanes,
        // opposing traffic, and explicit stop/resume speed invariants.
        if (!testMultiplePedestriansOnCrosswalk(game))
            pass = false;
        if (!testOpposingVehiclesBothYield(game))
            pass = false;
        if (!testMultipleLanesAllYield(game))
            pass = false;
        if (!testVehicleSpeedInvariantsAcrossYield(game))
            pass = false;

        // Phase 3 (traffic lights): synthetic pedestrian/light-gating
        // check does not need 'game' at all; the vehicle-obeys-light check
        // reuses the same real map/world as the Phase 1/2 checks above.
        if (!testPedestrianWaitsForLightThenCrosses())
            pass = false;
        if (!testVehicleObeysTrafficLight(game))
            pass = false;
        if (!testTurningVehicleRespectsOccupiedCrosswalk(game))
            pass = false;
        if (!testVehicleYieldsToCrossingPedestrianDespiteGreenLight(game))
            pass = false;
        if (!testTrafficLightsRenderCorrectly(game))
            pass = false;

        // Phase 4 (intersection management).
        if (!testIntersectionPreventsSimultaneousConflictingEntry(game))
            pass = false;
        if (!testIntersectionFairQueueNoStarvation(game))
            pass = false;
        if (!testIntersectionStaleEntriesArePurged(game))
            pass = false;
        if (!testIntersectionDeadlockFreedomFourWay(game))
            pass = false;
        if (!testIntersectionOccupantsClearSafely(game))
            pass = false;
        if (!testIntersectionGrantedButExternallyBlockedDoesNotStarveOthers(game))
            pass = false;
        if (!testIntersectionTurningVehicleConflictsWithSameAxisTraffic(game))
            pass = false;
        if (!testIntersectionDoesNotGrantEntryWhenExitLaneBlocked(game))
            pass = false;
        if (!testIntersectionManagementPerformanceBounded(game))
            pass = false;

        // Phase 5 (intelligent vehicle routing).
        if (!testAmbientVehicleGetsRandomDestination(game))
            pass = false;
        if (!testVehicleFollowsRouteToDestination(game))
            pass = false;
        if (!testRouteRecoversFromInvalidPlannedTurn(game))
            pass = false;
        if (!testRouteFollowingObeysRedLight(game))
            pass = false;
        if (!testVehicleRouteClearedOnPoolRecycle(game))
            pass = false;
        if (!testFastApproachingVehicleStillBrakesForStoppedVehicle(game))
            pass = false;
        if (!testSixPhaseEndToEndSmoke(game))
            pass = false;

        // Must run last: performs a real restart, invalidating every
        // pointer any earlier test above held into the previous world.
        // Also covers Phase 4's IntersectionManager reset (see inside).
        if (!testTrafficLightsResetOnRestart(game))
            pass = false;
    }
    catch (const std::exception& ex) {
        std::cerr << "FAIL: exception during regression test: " << ex.what() << '\n';
        pass = false;
    }

    return pass ? 0 : 1;
}
