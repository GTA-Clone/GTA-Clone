#pragma once
#include <SFML/Graphics.hpp>
#include <vector>
#include <deque>
#include <cstddef>
#include <string>

class Vehicle;

// Phase 4 (intersection management): per-intersection occupancy tracking
// and a fair FIFO right-of-way queue for AI vehicles. Deliberately kept
// free of RoadSegment/RoadNetworkContext/GameManager knowledge - callers
// (CarManager) resolve "which intersection, if any, is this vehicle
// approaching/inside" and pass just the index + a live Vehicle* + its
// current travel direction, the same geometry-outside/entity-logic-inside
// split already used for TrafficLightController.
//
// Three invariants make this deadlock- and starvation-free by
// construction, deliberately kept this simple rather than modeling real
// right-of-way rules (yield-to-right, turning vs. straight, etc.):
//
//   1. An already-occupying vehicle is NEVER gated - occupancy is
//      recomputed from scratch every frame (beginFrame() + recordOccupant()
//      calls, never carried over), so it can only ever reflect vehicles
//      that are *right now* physically inside the box, each of which is
//      always free to keep driving and clear it. This is what guarantees
//      no deadlock: occupancy is always transient, so a queued vehicle
//      waiting for the box to clear is always waiting on a finite event.
//   2. Entry is granted strictly first-in-first-out once a queue has
//      formed: a vehicle may proceed directly (without queueing) only
//      when the box has no conflicting occupant *and* the queue is
//      currently empty; the instant anyone is queued, every new arrival
//      (even a non-conflicting one) must also queue behind them. This is
//      what guarantees no starvation - a steady stream of non-conflicting
//      traffic can never indefinitely starve a conflicting vehicle that
//      arrived first.
//   3. A vehicle that has been granted entry stays granted (skips the
//      queue entirely on subsequent calls) until it actually becomes an
//      occupant, so a slow approach (e.g. still braking for a red light
//      or a pedestrian elsewhere) can never cause it to be bumped back
//      behind a vehicle that queued after it was already granted.
//
// Two further rules refine the conflict check itself (added after a
// focused pre-merge review of Phase 4):
//
//   - A granted-but-not-yet-occupying vehicle that is *currently*
//     externally blocked (CarManager has it stopped for a red light or a
//     pedestrian - see Vehicle::isStoppedForRedLight()/
//     isYieldingForCrosswalk()) does not count as a conflict source for
//     other requests. Without this, a vehicle granted right-of-way but
//     then stuck for several seconds at a still-red light or behind a
//     crossing pedestrian would indefinitely block every conflicting
//     vehicle, even though it isn't making any progress toward the box.
//     This only ever *relaxes* the check for a vehicle already past the
//     same-frame race invariant 2 exists to prevent (a freshly-granted
//     vehicle cannot itself be externally blocked yet - if it were,
//     tryStopForRedLight/tryYieldForCrosswalk would have already stopped
//     it earlier in the same gate chain, before intersection-entry is
//     even evaluated that frame), so it introduces no new race.
//   - Any vehicle actively turning (Vehicle::isInTurn(), moving along a
//     fixed bezier curve with an unpredictable path through the box)
//     conflicts with every other direction, not just the perpendicular
//     axis - the axis model alone would otherwise, for example, let a
//     vehicle turning left (direction already updated to its
//     destination, e.g. "up" -> "left") be treated as not conflicting
//     with straight-through traffic on its *original* axis (e.g. a
//     "down" vehicle), even though their real paths cross inside the box.
//
// Queue/grant entries are purged of any vehicle that has been destroyed,
// deactivated (returned to CarManager's pool and possibly reused for an
// unrelated vehicle), or simply driven out of relevance (too far from the
// intersection - e.g. it took a different turn and never actually
// entered) every time they're touched, so a reference here is never held
// for longer than one frame past the point it stops being relevant.
class IntersectionManager {
public:
    // (Re)initializes per-intersection state for exactly 'count'
    // intersections, discarding any previous state - used on every world
    // reset so no stale queue/grant from a previous game session can
    // survive into a new one (see GameManager::resetWorldState()).
    void reset(std::size_t count);

    // Clears the live occupancy snapshot for every intersection. Must be
    // called once per frame, before any recordOccupant()/requestEntry()
    // calls for that frame (see GameManager::update()).
    void beginFrame();

    // Marks 'v' as currently, physically inside intersection 'index''s
    // box this frame. Also drops 'v' from that intersection's queue/grant
    // bookkeeping, if present - it has now actually entered, so it no
    // longer needs either.
    void recordOccupant(std::size_t index, Vehicle* v);

    // Returns true if 'v' (approaching intersection 'index', currently
    // traveling in the axis described by 'roadDirection' - "up"/"down"/
    // "left"/"right") may proceed into the intersection this frame; false
    // means it must stop, and 'v' is (if not already) enqueued to wait
    // its turn. 'center' is used only to purge stale entries that have
    // drifted far from this intersection.
    bool requestEntry(std::size_t index, Vehicle* v, const std::string& roadDirection, const sf::Vector2f& center);

    // Debug/F9 and test observability. The queue-related two purge fully
    // (same active/destroyed/too-far check requestEntry uses - 'center'
    // is the intersection's own center, needed for the distance part) so
    // neither ever reports a vehicle that's no longer actually relevant.
    std::size_t getOccupantCount(std::size_t index) const;
    std::size_t getQueueLength(std::size_t index, const sf::Vector2f& center);
    std::vector<Vehicle*> getQueueSnapshot(std::size_t index, const sf::Vector2f& center);

private:
    struct State {
        std::vector<Vehicle*> occupantsThisFrame;
        std::deque<Vehicle*> queue;
        std::vector<Vehicle*> granted;
    };
    std::vector<State> states;

    static constexpr float kMaxQueueRelevanceDistance = 220.f;

    void purge(State& state, const sf::Vector2f& center);
    static bool isAxisConflicting(const std::string& a, const std::string& b);
    // 'requester' is the vehicle asking for entry - needed (in addition
    // to its direction) to check isInTurn() on it too, and to identify it
    // when skipping its own externally-blocked state doesn't apply (a
    // vehicle is never compared against itself; this only matters for
    // the 'granted' list, which cannot contain 'requester' at the point
    // this is called anyway, but documented here to be explicit about
    // what "conflicting" means).
    bool hasConflictingOccupant(const State& state, const Vehicle* requester, const std::string& roadDirection) const;
};
