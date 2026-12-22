#pragma once
#include <string>

// The state a single traffic signal face can show.
enum class SignalState {
    Red,
    Yellow,
    Green
};

// A reusable, self-contained traffic-light phase cycle for one
// intersection. Pure logic/time - no SFML window, no GameManager, no
// knowledge of roads/vehicles/pedestrians - so it is directly unit-testable
// (see tests/TrafficLightControllerTests.cpp), mirroring the same
// "pure geometry/logic in its own class, entity wiring elsewhere" split
// already used for IntersectionBuilder and RoadAwareness.
//
// Models the two directions that can physically meet at a real-map
// intersection (see IntersectionBuilder: intersections are always a
// perpendicular pair) as two conflicting "axis groups" - vertical
// ("up"/"down" roads) and horizontal ("left"/"right" roads) - that are
// never both green at once. The six-phase cycle below guarantees that:
//
//   VerticalGreen -> VerticalYellow -> AllRed -> HorizontalGreen -> HorizontalYellow -> AllRed -> (repeat)
//
// Both axes are Red during every AllRed clearance phase, and outside of
// that, exactly one axis is Green while the other is Red - so conflicting
// directions can never receive Green simultaneously.
class TrafficLightController {
public:
    enum class Phase {
        VerticalGreen,
        VerticalYellow,
        AllRed1,
        HorizontalGreen,
        HorizontalYellow,
        AllRed2
    };

    // Configurable signal timings (seconds). Defaults are reasonable for
    // gameplay pacing, not meant to model real-world intersection timing.
    TrafficLightController(float greenSeconds = 8.f, float yellowSeconds = 2.f, float allRedSeconds = 1.f);

    // Advances the phase cycle by dt seconds, rolling over to the next
    // phase (possibly more than one, if dt is unusually large) as needed.
    void update(float dt);

    // Restores the controller to its initial phase/timer, exactly as a
    // freshly-constructed one would be - used when the world resets so a
    // stale mid-cycle phase never survives into a new game session (see
    // GameManager::startGameFullscreen's traffic-light rebuild).
    void reset();

    // Re-applies configurable timings without otherwise disturbing the
    // controller's current phase/timer.
    void setTimings(float greenSeconds, float yellowSeconds, float allRedSeconds);

    Phase getPhase() const { return phase; }
    float getPhaseTimeRemaining() const;

    // The signal state for whichever axis group "up"/"down"/"left"/"right"
    // belongs to. Unrecognized strings return Red (fail safe - an unknown
    // direction should never be treated as having the right of way).
    SignalState getStateForDirection(const std::string& roadDirection) const;

    SignalState getVerticalState() const;
    SignalState getHorizontalState() const;

    // Phase 3 (traffic lights) pedestrian coordination: true if a
    // pedestrian may safely *start* crossing the road belonging to
    // roadDirection's axis right now. This is deliberately stricter than
    // "getStateForDirection(...) == Red": that axis is also Red during the
    // all-red clearance phase that immediately *precedes its own* green
    // (AllRed2 precedes VerticalGreen; AllRed1 precedes HorizontalGreen -
    // see the phase-sequence comment above), which would otherwise let a
    // pedestrian start crossing just before their own crossed road gets a
    // green light again, with only the brief clearance window left to
    // finish. Safe to start during the *other* all-red phase (the one that
    // precedes the *other* axis's green, where this axis stays red for
    // that entire following green+yellow) and throughout the other axis's
    // green/yellow. Unrecognized strings are never safe (fail safe).
    bool isSafeToCrossForDirection(const std::string& roadDirection) const;

private:
    void advancePhase();

    Phase phase = Phase::VerticalGreen;
    float timer = 0.f; // seconds elapsed in the current phase

    float greenDuration;
    float yellowDuration;
    float allRedDuration;

    float durationOf(Phase p) const;
};
