#include "TrafficLightController.h"
#include <algorithm>

TrafficLightController::TrafficLightController(float greenSeconds, float yellowSeconds, float allRedSeconds)
    : greenDuration(greenSeconds), yellowDuration(yellowSeconds), allRedDuration(allRedSeconds) {
}

void TrafficLightController::reset() {
    phase = Phase::VerticalGreen;
    timer = 0.f;
}

void TrafficLightController::setTimings(float greenSeconds, float yellowSeconds, float allRedSeconds) {
    greenDuration = greenSeconds;
    yellowDuration = yellowSeconds;
    allRedDuration = allRedSeconds;
}

float TrafficLightController::durationOf(Phase p) const {
    switch (p) {
    case Phase::VerticalGreen:
    case Phase::HorizontalGreen:
        return greenDuration;
    case Phase::VerticalYellow:
    case Phase::HorizontalYellow:
        return yellowDuration;
    case Phase::AllRed1:
    case Phase::AllRed2:
        return allRedDuration;
    }
    return greenDuration;
}

void TrafficLightController::advancePhase() {
    switch (phase) {
    case Phase::VerticalGreen:   phase = Phase::VerticalYellow; break;
    case Phase::VerticalYellow:  phase = Phase::AllRed1; break;
    case Phase::AllRed1:         phase = Phase::HorizontalGreen; break;
    case Phase::HorizontalGreen: phase = Phase::HorizontalYellow; break;
    case Phase::HorizontalYellow:phase = Phase::AllRed2; break;
    case Phase::AllRed2:         phase = Phase::VerticalGreen; break;
    }
}

void TrafficLightController::update(float dt) {
    if (dt <= 0.f)
        return;
    timer += dt;
    // A while-loop (not a single if) so an unusually large dt (e.g. a
    // stalled frame) correctly rolls through however many phases it
    // actually covers, rather than getting stuck mid-phase with a timer
    // that already exceeds that phase's own duration.
    while (timer >= durationOf(phase)) {
        timer -= durationOf(phase);
        advancePhase();
    }
}

float TrafficLightController::getPhaseTimeRemaining() const {
    return std::max(0.f, durationOf(phase) - timer);
}

SignalState TrafficLightController::getVerticalState() const {
    switch (phase) {
    case Phase::VerticalGreen:  return SignalState::Green;
    case Phase::VerticalYellow: return SignalState::Yellow;
    default:                    return SignalState::Red;
    }
}

SignalState TrafficLightController::getHorizontalState() const {
    switch (phase) {
    case Phase::HorizontalGreen:  return SignalState::Green;
    case Phase::HorizontalYellow: return SignalState::Yellow;
    default:                      return SignalState::Red;
    }
}

SignalState TrafficLightController::getStateForDirection(const std::string& roadDirection) const {
    if (roadDirection == "up" || roadDirection == "down")
        return getVerticalState();
    if (roadDirection == "left" || roadDirection == "right")
        return getHorizontalState();
    return SignalState::Red;
}

bool TrafficLightController::isSafeToCrossForDirection(const std::string& roadDirection) const {
    if (roadDirection == "up" || roadDirection == "down")
        return getVerticalState() == SignalState::Red && phase != Phase::AllRed2;
    if (roadDirection == "left" || roadDirection == "right")
        return getHorizontalState() == SignalState::Red && phase != Phase::AllRed1;
    return false;
}
