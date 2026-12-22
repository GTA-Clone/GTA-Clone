// Unit tests for TrafficLightController - pure logic/time, no SFML window
// or GameManager required (the class itself has no SFML dependency at all).
// Covers phase cycling, the never-both-green invariant, configurable
// timings, reset(), and direction-to-axis mapping.

#include "TrafficLightController.h"
#include <iostream>
#include <string>

namespace {

int g_failures = 0;

void check(bool condition, const std::string& description) {
    if (!condition) {
        std::cerr << "FAIL: " << description << '\n';
        ++g_failures;
    }
    else {
        std::cout << "PASS: " << description << '\n';
    }
}

} // namespace

int main() {
    // --- Case 1: initial state ---
    {
        TrafficLightController tl(8.f, 2.f, 1.f);
        check(tl.getVerticalState() == SignalState::Green, "Case 1: starts with vertical green");
        check(tl.getHorizontalState() == SignalState::Red, "Case 1: starts with horizontal red");
        check(tl.getStateForDirection("up") == SignalState::Green, "Case 1: 'up' maps to the vertical group");
        check(tl.getStateForDirection("down") == SignalState::Green, "Case 1: 'down' maps to the vertical group");
        check(tl.getStateForDirection("left") == SignalState::Red, "Case 1: 'left' maps to the horizontal group");
        check(tl.getStateForDirection("right") == SignalState::Red, "Case 1: 'right' maps to the horizontal group");
        check(tl.getStateForDirection("sideways") == SignalState::Red, "Case 1: an unrecognized direction fails safe to Red");
    }

    // --- Case 2: never lets both axes be green at once, sampled in small
    // steps across more than two full cycles (deliberately not checking an
    // exact cycle-boundary phase here - that's Case 3's job, with exact
    // single-phase jumps instead of ~440 accumulated small-dt additions
    // whose float drift could land arbitrarily close to a boundary) ---
    {
        TrafficLightController tl(8.f, 2.f, 1.f);
        bool everBothGreen = false;
        const float dt = 0.1f;
        for (int i = 0; i < 500; ++i) { // > 2 full 22s cycles
            tl.update(dt);
            if (tl.getVerticalState() == SignalState::Green && tl.getHorizontalState() == SignalState::Green)
                everBothGreen = true;
        }
        check(!everBothGreen, "Case 2: vertical and horizontal are never both green across more than two full cycles");
    }

    // --- Case 3: phase sequence is exactly as documented ---
    {
        TrafficLightController tl(1.f, 1.f, 1.f);
        using Phase = TrafficLightController::Phase;
        check(tl.getPhase() == Phase::VerticalGreen, "Case 3: phase 0 is VerticalGreen");
        tl.update(1.01f);
        check(tl.getPhase() == Phase::VerticalYellow, "Case 3: phase 1 is VerticalYellow");
        tl.update(1.01f);
        check(tl.getPhase() == Phase::AllRed1, "Case 3: phase 2 is AllRed1");
        check(tl.getVerticalState() == SignalState::Red && tl.getHorizontalState() == SignalState::Red,
            "Case 3: both axes are red during the all-red clearance phase");
        tl.update(1.01f);
        check(tl.getPhase() == Phase::HorizontalGreen, "Case 3: phase 3 is HorizontalGreen");
        tl.update(1.01f);
        check(tl.getPhase() == Phase::HorizontalYellow, "Case 3: phase 4 is HorizontalYellow");
        tl.update(1.01f);
        check(tl.getPhase() == Phase::AllRed2, "Case 3: phase 5 is AllRed2");
        tl.update(1.01f);
        check(tl.getPhase() == Phase::VerticalGreen, "Case 3: phase 6 wraps back to VerticalGreen");
    }

    // --- Case 4: a single large dt correctly rolls through multiple
    // phases rather than getting stuck mid-phase ---
    {
        TrafficLightController tl(1.f, 1.f, 1.f);
        tl.update(3.5f); // VerticalGreen(1) + VerticalYellow(1) + AllRed1(1) + 0.5s into HorizontalGreen
        check(tl.getPhase() == TrafficLightController::Phase::HorizontalGreen,
            "Case 4: a single large dt rolls through multiple phases correctly");
    }

    // --- Case 5: reset() restores the initial phase/timer ---
    {
        TrafficLightController tl(1.f, 1.f, 1.f);
        tl.update(3.5f);
        tl.reset();
        check(tl.getPhase() == TrafficLightController::Phase::VerticalGreen, "Case 5: reset() restores VerticalGreen");
        check(tl.getPhaseTimeRemaining() > 0.99f, "Case 5: reset() restores a full phase timer");
    }

    // --- Case 6: setTimings() changes future phase durations ---
    {
        TrafficLightController tl(8.f, 2.f, 1.f);
        tl.setTimings(2.f, 2.f, 2.f);
        tl.update(1.9f);
        check(tl.getPhase() == TrafficLightController::Phase::VerticalGreen,
            "Case 6: still in the (now 2s) green phase just before it elapses");
        tl.update(0.2f);
        check(tl.getPhase() == TrafficLightController::Phase::VerticalYellow,
            "Case 6: new green duration (2s) is honored, not the original 8s");
    }

    // --- Case 7: isSafeToCrossForDirection excludes exactly the all-red
    // phase that immediately precedes that axis's own green, and nothing
    // else - walks the full phase sequence (1s each) checking both axes
    // at every phase. ---
    {
        TrafficLightController tl(1.f, 1.f, 1.f);
        using Phase = TrafficLightController::Phase;

        auto checkPhase = [&](Phase expectedPhase, bool verticalSafe, bool horizontalSafe, const std::string& label) {
            check(tl.getPhase() == expectedPhase, "Case 7: " + label + " - sanity-checking we're in the expected phase");
            check(tl.isSafeToCrossForDirection("up") == verticalSafe, "Case 7: " + label + " - vertical-road crossing safety");
            check(tl.isSafeToCrossForDirection("left") == horizontalSafe, "Case 7: " + label + " - horizontal-road crossing safety");
        };

        checkPhase(Phase::VerticalGreen, false, true, "VerticalGreen (vertical has the green, unsafe; horizontal red and not about to flip)");
        tl.update(1.01f);
        checkPhase(Phase::VerticalYellow, false, true, "VerticalYellow (vertical still has right of way, unsafe for pedestrians)");
        tl.update(1.01f);
        checkPhase(Phase::AllRed1, true, false, "AllRed1 (precedes HorizontalGreen - safe for vertical, unsafe for horizontal)");
        tl.update(1.01f);
        checkPhase(Phase::HorizontalGreen, true, false, "HorizontalGreen (horizontal has the green, unsafe; vertical red and not about to flip)");
        tl.update(1.01f);
        checkPhase(Phase::HorizontalYellow, true, false, "HorizontalYellow (horizontal still has right of way, unsafe for pedestrians)");
        tl.update(1.01f);
        checkPhase(Phase::AllRed2, false, true, "AllRed2 (precedes VerticalGreen - unsafe for vertical, safe for horizontal)");

        check(!tl.isSafeToCrossForDirection("sideways"), "Case 7: an unrecognized direction is never safe to cross (fail safe)");
    }

    if (g_failures == 0) {
        std::cout << "PASS: all TrafficLightController tests passed\n";
        return 0;
    }
    std::cerr << "FAIL: " << g_failures << " TrafficLightController test(s) failed\n";
    return 1;
}
