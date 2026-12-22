#include "IntersectionManager.h"
#include "Vehicle.h"
#include <algorithm>
#include <cmath>

void IntersectionManager::reset(std::size_t count) {
    states.assign(count, State{});
}

void IntersectionManager::beginFrame() {
    for (auto& state : states)
        state.occupantsThisFrame.clear();
}

void IntersectionManager::recordOccupant(std::size_t index, Vehicle* v) {
    if (index >= states.size() || !v)
        return;
    State& state = states[index];
    state.occupantsThisFrame.push_back(v);

    // No longer "approaching" once truly inside - it has already been
    // let through (directly or via the queue), so it has nothing further
    // to do with either until it next approaches some intersection fresh.
    state.queue.erase(std::remove(state.queue.begin(), state.queue.end(), v), state.queue.end());
    state.granted.erase(std::remove(state.granted.begin(), state.granted.end(), v), state.granted.end());
}

bool IntersectionManager::isAxisConflicting(const std::string& a, const std::string& b) {
    bool aVertical = (a == "up" || a == "down");
    bool bVertical = (b == "up" || b == "down");
    // Same axis (both vertical or both horizontal) never conflicts here -
    // same simplification TrafficLightController uses for its two signal
    // groups. Different axis (one vertical, one horizontal) conflicts.
    // An unrecognized direction is treated as conflicting with everything
    // (fail safe - never wave an unrecognized direction through).
    bool aKnown = aVertical || a == "left" || a == "right";
    bool bKnown = bVertical || b == "left" || b == "right";
    if (!aKnown || !bKnown)
        return true;
    return aVertical != bVertical;
}

bool IntersectionManager::hasConflictingOccupant(const State& state, const std::string& roadDirection) const {
    // Also checks 'granted' (vehicles already let through but not yet
    // physically inside the box), not just live occupants - without
    // this, several conflicting vehicles that all request entry in the
    // same frame, before any of them has actually reached the box yet,
    // could all see "no occupants" and all get granted simultaneously,
    // defeating the entire point of this check. 'granted' already
    // persists exactly as long as a vehicle is "in flight" between being
    // let through and actually arriving (see requestEntry/recordOccupant),
    // so checking it here closes that gap for free.
    for (const Vehicle* occupant : state.occupantsThisFrame) {
        if (isAxisConflicting(occupant->getDirection(), roadDirection))
            return true;
    }
    for (const Vehicle* grantedVehicle : state.granted) {
        if (isAxisConflicting(grantedVehicle->getDirection(), roadDirection))
            return true;
    }
    return false;
}

void IntersectionManager::purge(State& state, const sf::Vector2f& center) {
    auto isStale = [&](Vehicle* v) {
        if (!v || !v->isActive() || v->isDestroyed())
            return true;
        sf::Vector2f d = v->getPosition() - center;
        float distSq = d.x * d.x + d.y * d.y;
        return distSq > kMaxQueueRelevanceDistance * kMaxQueueRelevanceDistance;
    };
    state.queue.erase(std::remove_if(state.queue.begin(), state.queue.end(), isStale), state.queue.end());
    state.granted.erase(std::remove_if(state.granted.begin(), state.granted.end(), isStale), state.granted.end());
}

bool IntersectionManager::requestEntry(std::size_t index, Vehicle* v, const std::string& roadDirection, const sf::Vector2f& center) {
    if (index >= states.size() || !v)
        return true; // defensive: no managed state to gate against - don't invent a stop

    State& state = states[index];
    purge(state, center);

    if (std::find(state.granted.begin(), state.granted.end(), v) != state.granted.end())
        return true; // already let through earlier this approach - never re-queue it (invariant 3)

    bool inQueue = std::find(state.queue.begin(), state.queue.end(), v) != state.queue.end();
    bool isFront = inQueue && state.queue.front() == v;

    if (!hasConflictingOccupant(state, roadDirection) && (state.queue.empty() || isFront)) {
        if (isFront)
            state.queue.pop_front();
        state.granted.push_back(v);
        return true;
    }

    if (!inQueue)
        state.queue.push_back(v);
    return false;
}

std::size_t IntersectionManager::getOccupantCount(std::size_t index) const {
    if (index >= states.size())
        return 0;
    return states[index].occupantsThisFrame.size();
}

std::size_t IntersectionManager::getQueueLength(std::size_t index, const sf::Vector2f& center) {
    if (index >= states.size())
        return 0;
    purge(states[index], center);
    return states[index].queue.size();
}

std::vector<Vehicle*> IntersectionManager::getQueueSnapshot(std::size_t index, const sf::Vector2f& center) {
    if (index >= states.size())
        return {};
    State& state = states[index];
    purge(state, center);
    return std::vector<Vehicle*>(state.queue.begin(), state.queue.end());
}
