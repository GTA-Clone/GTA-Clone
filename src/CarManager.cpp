#include "CarManager.h"
#include "ResourceManager.h"
#include "RoadAwareness.h"
#include <nlohmann/json.hpp>
#include <fstream>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <algorithm> // std::shuffle
#include <random>    // std::default_random_engine
#include "PoliceManager.h"
#include <memory>

namespace {
// Matches the direction-vector mapping already used inline in a few places
// in this file (e.g. when computing a turn's forward point) - factored out
// once here rather than duplicated a third time for the crosswalk-yield
// check.
sf::Vector2f dirVecFromString(const std::string& dir) {
    if (dir == "up") return { 0.f, -1.f };
    if (dir == "down") return { 0.f, 1.f };
    if (dir == "left") return { -1.f, 0.f };
    if (dir == "right") return { 1.f, 0.f };
    return { 0.f, 0.f };
}

// How far ahead (in pixels) a vehicle looks for an occupied crosswalk
// before starting to brake. Generous relative to typical AI speeds
// (~70-100px/s) and frame step sizes, so the stop is applied well before
// the vehicle would otherwise reach the crosswalk's near edge.
constexpr float kCrosswalkLookaheadDistance = 90.f;
// Refreshed every frame the hazard persists rather than a fixed duration -
// see tryYieldForCrosswalk's declaration comment.
constexpr float kCrosswalkYieldStopSeconds = 0.3f;

// Phase 3 (traffic lights): same "generous relative to AI speed" reasoning
// as kCrosswalkLookaheadDistance above, but a bit farther out since
// stopping for a red light should look less abrupt than braking for a
// pedestrian who just stepped into the road.
constexpr float kIntersectionLookaheadDistance = 120.f;
constexpr float kRedLightStopSeconds = 0.3f;

// Phase 3 verification: a vehicle mid-turn (Vehicle::isInTurn(), moving
// along a fixed bezier curve) already has its direction string updated to
// the *destination* road's direction (CarManager sets that at the same
// moment it starts the turn - see the turnFound branch below), but its
// *position* can still be physically over the gap between the source and
// destination road rectangles for part of the curve, where
// RoadAwareness::findRoadAt(vehicle.getPosition(), ...) resolves to
// neither. Projecting forward by this distance along the vehicle's
// (already-updated) direction reaches onto the destination road's bounds
// for that part of the turn, so a newly-occupied crosswalk or a red light
// there is still detected rather than silently skipped for however much
// of the turn the exact current position doesn't resolve to any road.
constexpr float kTurnRoadProjectionDistance = 40.f;

// Phase 4 (intersection management): same "generous relative to AI
// speed" reasoning as the lookahead constants above.
constexpr float kIntersectionEntryLookaheadDistance = 100.f;
constexpr float kIntersectionQueueStopSeconds = 0.3f;

// Phase 4 pre-merge review: "don't block the box" - a vehicle below this
// speed is treated as stopped/crawling rather than flowing traffic (which
// the separate nearby-vehicle collision-avoidance check above already
// handles once a vehicle actually closes in on it). kExitLaneCheckMargin
// is how far past the intersection's far edge to look - just past the box
// rather than at it, so a vehicle already most of the way through isn't
// mistaken for blocking its own exit.
constexpr float kExitLaneBlockedSpeedThreshold = 5.f;
constexpr float kExitLaneCheckMargin = 30.f;

// IntersectionManager only arbitrates *who* has right-of-way between
// conflicting approaches - it has no idea whether the lane a vehicle would
// actually drive into past the far side of the box is currently usable.
// Without this, a vehicle could be correctly granted entry, start driving
// into the box, and only then get caught by the nearby-vehicle
// collision-avoidance check once close enough to whatever is stopped just
// past the exit - potentially stopping it partway inside the box, which is
// exactly what "don't block the box" means to prevent. Re-evaluated fresh
// every frame (vehicleTree is rebuilt every frame) against the same
// quadtree the collision-avoidance check already uses, so it never holds a
// stale verdict once the exit actually clears.
bool isExitLaneBlocked(QuadTree<Vehicle*>& vehicleTree, const Vehicle& requester,
    const sf::Vector2f& dir, const Intersection& intersection) {
    float halfExtent = (dir.x != 0.f) ? intersection.bounds.width / 2.f : intersection.bounds.height / 2.f;
    sf::Vector2f exitPoint = intersection.center + dir * (halfExtent + kExitLaneCheckMargin);

    sf::FloatRect area(exitPoint.x - 30.f, exitPoint.y - 30.f, 60.f, 60.f);
    std::vector<Vehicle*> nearby;
    vehicleTree.query(area, nearby);

    for (Vehicle* other : nearby) {
        if (other == &requester || !other->isActive() || other->isDestroyed())
            continue;
        // A vehicle currently waiting its own turn at some intersection's
        // stop line (this one or another nearby one) is stopped behind
        // that line, not stalled out in a downstream lane - without this
        // exclusion, a tightly-spaced intersection (several approaches'
        // queued vehicles sitting close enough together to land in each
        // other's exit-check query box) would see every approach as
        // permanently "exit blocked" by its queued neighbors, which would
        // defeat fairness/no-starvation rather than genuinely protecting
        // against blocking the box. A vehicle stopped for a red light or a
        // pedestrian is deliberately still counted below - that *is* real
        // downstream gridlock the entering vehicle would get stuck in.
        if (other->isWaitingForIntersection())
            continue;
        if (other->getSpeed() < kExitLaneBlockedSpeedThreshold)
            return true;
    }
    return false;
}

// Shared by tryYieldForCrosswalk/tryStopForRedLight: resolves the road a
// vehicle should be evaluated against from its position, with a
// forward-projected fallback for the mid-turn gap case documented on
// kTurnRoadProjectionDistance above.
int resolveVehicleRoadIndex(const Vehicle& vehicle, const sf::Vector2f& dir, const RoadNetworkContext& roadContext) {
    int roadIdx = RoadAwareness::findRoadAt(vehicle.getPosition(), roadContext);
    if (roadIdx >= 0)
        return roadIdx;
    sf::Vector2f projected = vehicle.getPosition() + dir * kTurnRoadProjectionDistance;
    return RoadAwareness::findRoadAt(projected, roadContext);
}
} // namespace
using json = nlohmann::json;

CarManager::CarManager(PoliceManager& policeMgr)
    : vehicleTree(sf::FloatRect(0.f, 0.f, 4640.f, 4672.f)),
    m_policeManager(policeMgr),
    // Kept at the original, conservative production default: real ambient
    // ego traffic only ever needs a handful of vehicles alive at once
    // (off-screen-replaced vehicles return to the pool immediately - see
    // spawnVehicleOffScreen's call site in updateImpl), nowhere near a
    // count that would need headroom beyond this. The much larger demand
    // from the regression-test suite's cumulative, never-returned test
    // vehicles (see parkVehicleFarAway()'s declaration comment in
    // RegressionTests.cpp) is handled separately, via
    // expandVehiclePoolForTesting() called once early in the test
    // binary's main() - see VehiclePool::expandForTesting's declaration
    // comment - rather than inflating every CarManager's production
    // capacity to satisfy test-only demand.
    vehiclePool(20) {
    if (!debugFont.loadFromFile("resources/Miskan.ttf")) {
        std::cerr << "Failed to load debug font for road debug text\n";
    }
    // Seed for random number generation if not already done elsewhere (e.g. main or GameManager)
    // std::srand(static_cast<unsigned int>(std::time(nullptr))); // Example

}


void CarManager::setRoads(const std::vector<RoadSegment>& newRoads) {
    roads = newRoads;
}

void CarManager::addVehicle(Vehicle* vehicle) {
    if (vehicle) {
        vehicles.push_back(vehicle);
    }
}

std::vector<Vehicle*>& CarManager::getVehicles() {
    return vehicles;
}

std::vector<RoadSegment>& CarManager::getRoads() {
    return roads;
}

QuadTree<RoadSegment>& CarManager::getRoadTree() {
    return roadTree;
}

void CarManager::updateImpl(float dt, const std::vector<std::vector<sf::Vector2f>>& blockedPolygons, const sf::View& view,
    const RoadNetworkContext* roadContext, const std::vector<bool>* crosswalkOccupied,
    const TrafficLightContext* trafficLightContext, const IntersectionManagementContext* intersectionContext,
    const RoutingContext* routingContext)
{
    int nextLaneIndex;
    bool turnFound;

    vehicleTree.clear();
    for (auto* vPtr : vehicles) {
        if (!vPtr->isActive())
            continue;
        sf::Vector2f pos = vPtr->getPosition();
        sf::FloatRect area(pos.x - 0.5f, pos.y - 0.5f, 1.f, 1.f);
        vehicleTree.insert(area, vPtr);

        // Phase 4 (intersection management): occupancy must be recorded
        // for every active, non-player vehicle *before* any of them run
        // their own per-vehicle AI decision this frame - a vehicle
        // processed later in 'vehicles' order still needs to see an
        // earlier vehicle's occupancy (and vice versa), which an
        // interleaved single pass couldn't guarantee. Player vehicles are
        // deliberately excluded, matching the pre-existing nearby-vehicle
        // collision-avoidance check below, which also only ever treats
        // AI vehicles as obstacles - see its own "other->hasDriver()"
        // skip - so this never changes how AI reacts to the player.
        if (intersectionContext && !vPtr->hasDriver()) {
            for (std::size_t i = 0; i < intersectionContext->intersections.size(); ++i) {
                if (intersectionContext->intersections[i].bounds.contains(pos))
                    intersectionContext->manager.recordOccupant(i, vPtr);
            }
        }
    }

    for (size_t i = 0; i < vehicles.size(); ++i) {
        Vehicle& vehicle = *vehicles[i];
        if (!vehicle.isActive())
            continue;
        // First, call the vehicle's own update method.
        // This handles player input if present, or basic AI movement (like Bezier curve execution if inTurn is true for AI).
        vehicle.update(dt, blockedPolygons);
        // Yielding/red-light-stopped/intersection-queued vehicles are
        // exempt: they can sit at ~0 speed for several seconds waiting
        // out a pedestrian, a red light, or their turn in a fair queue,
        // which is far longer than the brief stopForSeconds(1.f)
        // nearby-vehicle-collision stop below - without this exemption, a
        // vehicle that happens to scroll off the view mid-stop gets
        // silently recycled/respawned elsewhere instead of resuming once
        // the hazard clears.
        if (!vehicle.hasDriver() && vehicle.getSpeed() < 0.1f
            && !vehicle.isYieldingForCrosswalk() && !vehicle.isStoppedForRedLight()
            && !vehicle.isWaitingForIntersection())
            vehicle.setDestroyed(true);
        // If a player is driving this vehicle, skip all AI decision-making and pathfinding logic.
        if (vehicle.hasDriver()) {
            continue;
        }

        sf::Vector2f pos = vehicle.getPosition();
        sf::FloatRect area(pos.x - 30.f, pos.y - 30.f, 60.f, 60.f);
        std::vector<Vehicle*> nearby;
        vehicleTree.query(area, nearby);

        bool hasCollision = false;
        sf::FloatRect myBounds = vehicle.getSprite().getGlobalBounds();
        for (auto* other : nearby) {
            if (other == &vehicle) continue;
            if (other->hasDriver()) continue;
            // Phase 5 finalization review: narrowed from the original
            // pre-merge-review fix, which exempted 'other' from collision
            // consideration whenever it was stopped for a tracked reason,
            // unconditionally. That version left a real safety gap: a
            // *fast-approaching* vehicle (one that isn't itself governed
            // by the same red light/crosswalk/queue - e.g. a different
            // direction, or simply too close already for its own
            // lookahead check to have caught it) would no longer brake
            // for a legitimately-stopped vehicle ahead at all, risking a
            // rear-end sprite overlap instead of a deadlock.
            //
            // Requiring 'vehicle' itself to already be essentially
            // stationary (well below cruise speed) keeps the fix scoped
            // to exactly the deadlock it was written for - two vehicles
            // that are *both* already stopped, immediately adjacent,
            // endlessly re-triggering this stop on each other and never
            // reaching their own hazard checks again to notice the light
            // has turned green or the queue has cleared. Any vehicle
            // still actually closing the distance (speed at or above this
            // threshold) is never exempted, so it always still brakes via
            // the unconditional check below, exactly as before this fix
            // existed - this is what a rear-end-collision test now
            // verifies directly (see RegressionTests.cpp).
            constexpr float kAlreadyStoppedSpeedThreshold = 5.f;
            if (vehicle.getSpeed() < kAlreadyStoppedSpeedThreshold &&
                (other->isStoppedForRedLight() || other->isYieldingForCrosswalk() || other->isWaitingForIntersection()))
                continue;

            if (myBounds.intersects(other->getSprite().getGlobalBounds())) {
                vehicle.stopForSeconds(1.f);
                hasCollision = true;
                break;
            }

        }
        if (hasCollision) {
            continue;
        }

        // Captured before any check below so all three can run and freely
        // update their own flags without losing track of whether the
        // vehicle was stopped for ANY reason as of last frame - needed so
        // the single resumeCruising() call at the bottom fires exactly
        // once, on the frame none of them apply anymore, rather than each
        // check needing its own copy of that bookkeeping.
        bool wasStoppedForHazard = vehicle.isYieldingForCrosswalk() || vehicle.isStoppedForRedLight()
            || vehicle.isWaitingForIntersection();

        if (roadContext && trafficLightContext) {
            if (tryStopForRedLight(vehicle, *roadContext, *trafficLightContext))
                continue;
        }
        vehicle.setStoppedForRedLight(false);

        if (roadContext && crosswalkOccupied) {
            if (tryYieldForCrosswalk(vehicle, *roadContext, *crosswalkOccupied))
                continue;
        }
        vehicle.setYieldingForCrosswalk(false);

        // Phase 4 (intersection management): checked last among the
        // three "maybe stop" gates - order doesn't change the outcome
        // (any one of them stopping the vehicle has the same effect).
        // Occupancy itself was already recorded for every active,
        // non-player vehicle in the pre-pass above (before this loop, so
        // it reflects *all* vehicles regardless of processing order, not
        // just ones already handled this frame) - this call only ever
        // makes the entry/queue decision for a vehicle that pre-pass
        // found was *not* currently inside any managed intersection.
        if (roadContext && intersectionContext) {
            if (tryEnterIntersection(vehicle, *roadContext, *intersectionContext))
                continue;
        }
        vehicle.setWaitingForIntersection(false);

        // None of the three hazards apply this frame: a vehicle that was
        // actually stopped for one of them has speed pinned at 0 by the
        // repeated stopForSeconds() calls above, with nothing else on the
        // AI path to raise it back up, so it must be explicitly restored
        // here or the vehicle would simply sit frozen in place forever.
        if (wasStoppedForHazard)
            vehicle.resumeCruising();

        // vehicle.update(dt, blockedPolygons);

        if (vehicle.isInTurn()) { // If AI vehicle is executing a Bezier turn set by previous AI logicAdd commentMore actions
            continue; // Let the turn complete (handled by vehicle.update() if AI and inTurn)
        }

        int laneIndex = vehicle.getCurrentLaneIndex();
        sf::Vector2f endPoint = vehicle.getCurrentRoad()->getLaneEdge(laneIndex, false);
        float distanceToEnd = length(vehicle.getPosition(), endPoint);
        if (distanceToEnd > 10.f)
            continue;

        float queryRange = 160.f;
        sf::FloatRect queryArea(pos.x - queryRange / 2, pos.y - queryRange / 2, queryRange, queryRange);
        std::vector<const RoadSegment*> nearbyRoads;
        roadTree.query(queryArea, nearbyRoads);
        std::shuffle(nearbyRoads.begin(), nearbyRoads.end(), std::mt19937{ std::random_device{}() });

        const std::string currentDir = vehicle.getDirection();
        turnFound = false;

        // Phase 5 (intelligent vehicle routing): a vehicle following an
        // active route gets first refusal at picking its next road -
        // specifically the one its route says to take, not a random
        // nearby candidate. tryFollowRoute validates it with the exact
        // same legality/geometry checks as the random loop below (via
        // the shared tryExecuteTurnOnto helper) and handles recalculation/
        // fallback on its own if that planned turn turns out to be
        // invalid - see its declaration comment. Only when a vehicle has
        // no active route at all does control fall through to today's
        // original random selection, unchanged.
        if (routingContext && tryFollowRoute(vehicle, *routingContext)) {
            turnFound = true;
        }

        if (!turnFound) {
            for (const RoadSegment* nextRoad : nearbyRoads) {
                if (nextRoad == vehicle.getCurrentRoad()) {
                    rejectedRoads.emplace_back(nextRoad, "same road");
                    continue;
                }

                int nextLanes = nextRoad->lanes;
                nextLaneIndex = rand() % std::max(1, nextLanes);

                std::string rejectReason;
                if (tryExecuteTurnOnto(vehicle, nextRoad, nextLaneIndex, &rejectReason)) {
                    turnFound = true;
                    break;
                }
                rejectedRoads.emplace_back(nextRoad, rejectReason);
            }
        }

        if (!turnFound) {
            const RoadSegment* currentRoad = vehicle.getCurrentRoad();
            int lanes = currentRoad->lanes;
            int oldLane = vehicle.getCurrentLaneIndex();
            int newLane = lanes - 1 - oldLane;

            std::string currentDir = vehicle.getDirection();
            std::string reverseDir;
            if (currentDir == "up") reverseDir = "down";
            else if (currentDir == "down") reverseDir = "up";
            else if (currentDir == "left") reverseDir = "right";
            else if (currentDir == "right") reverseDir = "left";

            sf::Vector2f dirVec;
            if (currentDir == "up") dirVec = { 0.f, -1.f };
            else if (currentDir == "down") dirVec = { 0.f, 1.f };
            else if (currentDir == "left") dirVec = { -1.f, 0.f };
            else if (currentDir == "right") dirVec = { 1.f, 0.f };

            sf::Vector2f from = vehicle.getPosition();
            sf::Vector2f to = currentRoad->getLaneEdge(newLane, true);
            to = to - dirVec * 50.f;

            sf::Vector2f control = (from + to) * 0.5f + dirVec * 60.f;

            vehicle.startTurn(from, control, to);
            vehicle.setDirectionVec(reverseDir);
            vehicle.setCurrentLaneIndex(newLane);
            vehicle.setPreviousRoad(currentRoad);
            vehicle.setCurrentRoad(currentRoad);
        }
    }
    sf::FloatRect viewRect(view.getCenter() - view.getSize() / 2.f, view.getSize());

    for (size_t i = 0; i < vehicles.size(); ) {
        Vehicle* v = vehicles[i];
        if (v->isDestroyed() && !viewRect.intersects(v->getSprite().getGlobalBounds())) {
            vehiclePool.returnVehicle(v);
            vehicles.erase(vehicles.begin() + i);
            spawnVehicleOffScreen(view);
        }
        else {
            ++i;
        }
    }
}

void CarManager::update(float dt, const std::vector<std::vector<sf::Vector2f>>& blockedPolygons, const sf::View& view) {
    updateImpl(dt, blockedPolygons, view, nullptr, nullptr, nullptr, nullptr);
}

void CarManager::update(float dt, const std::vector<std::vector<sf::Vector2f>>& blockedPolygons, const sf::View& view,
    const RoadNetworkContext& roadContext, const std::vector<bool>& crosswalkOccupied)
{
    updateImpl(dt, blockedPolygons, view, &roadContext, &crosswalkOccupied, nullptr, nullptr);
}

void CarManager::update(float dt, const std::vector<std::vector<sf::Vector2f>>& blockedPolygons, const sf::View& view,
    const RoadNetworkContext& roadContext, const std::vector<bool>& crosswalkOccupied,
    const TrafficLightContext& trafficLightContext)
{
    updateImpl(dt, blockedPolygons, view, &roadContext, &crosswalkOccupied, &trafficLightContext, nullptr);
}

void CarManager::update(float dt, const std::vector<std::vector<sf::Vector2f>>& blockedPolygons, const sf::View& view,
    const RoadNetworkContext& roadContext, const std::vector<bool>& crosswalkOccupied,
    const TrafficLightContext& trafficLightContext, const IntersectionManagementContext& intersectionContext)
{
    updateImpl(dt, blockedPolygons, view, &roadContext, &crosswalkOccupied, &trafficLightContext, &intersectionContext);
}

void CarManager::update(float dt, const std::vector<std::vector<sf::Vector2f>>& blockedPolygons, const sf::View& view,
    const RoadNetworkContext& roadContext, const std::vector<bool>& crosswalkOccupied,
    const TrafficLightContext& trafficLightContext, const IntersectionManagementContext& intersectionContext,
    const RoutingContext& routingContext)
{
    updateImpl(dt, blockedPolygons, view, &roadContext, &crosswalkOccupied, &trafficLightContext, &intersectionContext,
        &routingContext);
}

bool CarManager::tryYieldForCrosswalk(Vehicle& vehicle, const RoadNetworkContext& roadContext,
    const std::vector<bool>& crosswalkOccupied)
{
    const RoadSegment* currentRoad = vehicle.getCurrentRoad();
    if (!currentRoad)
        return false;

    sf::Vector2f dir = dirVecFromString(vehicle.getDirection());
    if (dir.x == 0.f && dir.y == 0.f)
        return false;

    // The vehicle's own currentRoad may point into this CarManager's own
    // roadTree/roads storage (copies, not GameManager::roads - see
    // RoadNetworkContext's declaration comment on why QuadTree<T> query
    // results can't be correlated back to another container's indices) -
    // but roadContext.roads is built from the same source data in the same
    // order, so re-deriving the road index from the vehicle's *position*
    // (with a forward-projected fallback for mid-turn gaps - see
    // resolveVehicleRoadIndex/kTurnRoadProjectionDistance) keeps this fully
    // independent of which specific road-object instance the vehicle
    // happens to be holding.
    int roadIdx = resolveVehicleRoadIndex(vehicle, dir, roadContext);
    if (roadIdx < 0)
        return false;

    float distance = 0.f;
    int cwIdx = RoadAwareness::findOccupiedCrosswalkAhead(vehicle.getPosition(), dir,
        static_cast<std::size_t>(roadIdx), roadContext, crosswalkOccupied, kCrosswalkLookaheadDistance, distance);
    if (cwIdx < 0)
        return false;

    vehicle.setYieldingForCrosswalk(true);
    vehicle.stopForSeconds(kCrosswalkYieldStopSeconds);
    return true;
}

bool CarManager::tryStopForRedLight(Vehicle& vehicle, const RoadNetworkContext& roadContext,
    const TrafficLightContext& trafficLightContext)
{
    const RoadSegment* currentRoad = vehicle.getCurrentRoad();
    if (!currentRoad)
        return false;

    sf::Vector2f dir = dirVecFromString(vehicle.getDirection());
    if (dir.x == 0.f && dir.y == 0.f)
        return false;

    // Same position-based re-derivation (with the same mid-turn
    // forward-projected fallback) as tryYieldForCrosswalk above - see its
    // declaration comment and resolveVehicleRoadIndex for why.
    int roadIdx = resolveVehicleRoadIndex(vehicle, dir, roadContext);
    if (roadIdx < 0)
        return false;

    float distance = 0.f;
    int interIdx = RoadAwareness::findControlledIntersectionAhead(vehicle.getPosition(), dir,
        static_cast<std::size_t>(roadIdx), trafficLightContext.intersections, trafficLightContext.controlled,
        kIntersectionLookaheadDistance, distance);
    if (interIdx < 0)
        return false;

    auto it = trafficLightContext.controllers.find(static_cast<std::size_t>(interIdx));
    if (it == trafficLightContext.controllers.end())
        return false;

    SignalState state = it->second.getStateForDirection(vehicle.getDirection());
    if (state == SignalState::Green)
        return false; // clear to go - yellow is treated like red (don't start crossing on it)

    vehicle.setStoppedForRedLight(true);
    vehicle.stopForSeconds(kRedLightStopSeconds);
    return true;
}

bool CarManager::tryEnterIntersection(Vehicle& vehicle, const RoadNetworkContext& roadContext,
    const IntersectionManagementContext& intersectionContext)
{
    // Occupancy was already recorded for this vehicle (if applicable) in
    // updateImpl's pre-pass, before any per-vehicle AI decision ran this
    // frame - if it's a current occupant of *any* managed intersection,
    // it must never be gated here (IntersectionManager's invariant 1: an
    // occupant is always free to keep driving and clear the box).
    for (std::size_t i = 0; i < intersectionContext.intersections.size(); ++i) {
        if (intersectionContext.intersections[i].bounds.contains(vehicle.getPosition()))
            return false;
    }

    const RoadSegment* currentRoad = vehicle.getCurrentRoad();
    if (!currentRoad)
        return false;

    sf::Vector2f dir = dirVecFromString(vehicle.getDirection());
    if (dir.x == 0.f && dir.y == 0.f)
        return false;

    // Same position-based re-derivation (with the same mid-turn
    // forward-projected fallback) as tryYieldForCrosswalk/
    // tryStopForRedLight above.
    int roadIdx = resolveVehicleRoadIndex(vehicle, dir, roadContext);
    if (roadIdx < 0)
        return false;

    float distance = 0.f;
    int interIdx = RoadAwareness::findControlledIntersectionAhead(vehicle.getPosition(), dir,
        static_cast<std::size_t>(roadIdx), intersectionContext.intersections, intersectionContext.managed,
        kIntersectionEntryLookaheadDistance, distance);
    if (interIdx < 0)
        return false;

    const Intersection& intersection = intersectionContext.intersections[static_cast<std::size_t>(interIdx)];
    bool granted = intersectionContext.manager.requestEntry(static_cast<std::size_t>(interIdx), &vehicle,
        vehicle.getDirection(), intersection.center);

    // Even once granted right-of-way, don't actually let it start driving
    // into the box if it couldn't clear the exit side - see
    // isExitLaneBlocked's declaration comment. IntersectionManager's own
    // granted/queue state is untouched either way: requestEntry already
    // recorded the grant, and invariant 3 (a granted vehicle stays granted
    // until it becomes an occupant) means next frame's requestEntry call
    // just re-confirms it for free, with no re-queueing, once this clears.
    if (granted && isExitLaneBlocked(vehicleTree, vehicle, dir, intersection)) {
        vehicle.setWaitingForIntersection(true);
        vehicle.stopForSeconds(kIntersectionQueueStopSeconds);
        return true;
    }

    if (granted)
        return false; // clear to proceed - not gated

    vehicle.setWaitingForIntersection(true);
    vehicle.stopForSeconds(kIntersectionQueueStopSeconds);
    return true;
}

Vehicle* CarManager::spawnVehicleForTesting(std::size_t roadIndex, int laneIndex,
    const sf::Vector2f& position, const std::string& direction)
{
    if (roadIndex >= roads.size())
        return nullptr;

    Vehicle* car = vehiclePool.getVehicle();
    if (!car)
        return nullptr;

    car->setActive(true);
    car->setDestroyed(false);
    car->setTexture(ResourceManager::getInstance().getTexture("car_sheet"));
    car->setTextureRect(sf::IntRect(0, 0, 600, 600));
    car->setPosition(position);
    car->setScale(0.05f, 0.05f);
    car->setDirectionVec(direction);
    car->setCurrentRoad(&roads[roadIndex]);
    car->setCurrentLaneIndex(laneIndex);
    // Phase 5: explicit, rather than relying on it already being false -
    // see Vehicle::isAmbientTraffic's declaration comment on why test
    // vehicles must never be auto-routed.
    car->setAmbientTraffic(false);

    addVehicle(car);
    vehicleTree.insert(sf::FloatRect(position.x, position.y, 1.f, 1.f), vehicles.back());
    return car;
}

void CarManager::expandVehiclePoolForTesting(size_t additionalSlots) {
    vehiclePool.expandForTesting(additionalSlots);
}

void CarManager::spawnVehicleOffScreen(const sf::View& view) {
    if (roads.empty()) return;

    sf::FloatRect viewRect(view.getCenter() - view.getSize() / 2.f, view.getSize());
    for (int attempt = 0; attempt < 50; ++attempt) {
        int roadIdx = rand() % roads.size();
        const RoadSegment& road = roads[roadIdx];
        if (viewRect.intersects(road.bounds))
            continue;

        int laneIndex = rand() % std::max(1, road.lanes);
        sf::Vector2f laneCenter = road.getLaneCenter(laneIndex);

        float carLength = 50.f;
        float offset = 0.f;

        if (road.direction == "up" || road.direction == "down") {
            float maxOffset = road.bounds.height - carLength;
            offset = static_cast<float>(rand()) / RAND_MAX * std::max(0.f, maxOffset);
            laneCenter.y = (road.direction == "up") ? road.bounds.top + road.bounds.height - offset
                : road.bounds.top + offset;
        }
        else {
            float maxOffset = road.bounds.width - carLength;
            offset = static_cast<float>(rand()) / RAND_MAX * std::max(0.f, maxOffset);
            laneCenter.x = (road.direction == "left") ? road.bounds.left + road.bounds.width - offset
                : road.bounds.left + offset;
        }

        Vehicle* car = vehiclePool.getVehicle();
        if (!car)
            return;
        car->setActive(true);
        car->setDestroyed(false);
        car->setTexture(ResourceManager::getInstance().getTexture("car_sheet"));
        int carIndex = rand() % 7;
        int frameWidth = 600;
        int frameHeight = 600;
        int columns = 3;
        int col = carIndex % columns;
        int row = carIndex / columns;
        car->setTextureRect(sf::IntRect(col * frameWidth, row * frameHeight, frameWidth, frameHeight));

        car->setPosition(laneCenter);
        car->setScale(0.05f, 0.05f);
        std::string actualDir = getActualLaneDirection(road, laneIndex);
        car->setDirectionVec(actualDir);
        car->setCurrentRoad(&road);
        car->setCurrentLaneIndex(laneIndex);
        // Phase 5: only real ambient traffic gets an automatically-
        // assigned destination - see Vehicle::isAmbientTraffic's
        // declaration comment.
        car->setAmbientTraffic(true);

        addVehicle(car);
        vehicleTree.insert(sf::FloatRect(laneCenter.x, laneCenter.y, 1.f, 1.f), vehicles.back());
        return;
    }
}


void CarManager::draw(sf::RenderTarget& window) {
    

    for (auto* vehiclePtr : vehicles) {
        Vehicle& vehicle = *vehiclePtr;
        if (!vehicle.isActive())
            continue;

    }
}

void CarManager::buildRoadTree() {
    roadTree = QuadTree<RoadSegment>(sf::FloatRect(0, 0, 4640, 4672));
    for (const auto& road : roads) {
        roadTree.insert(road.bounds, road);
    }
}

std::vector<RoadSegment> CarManager::findNearbyRoads(const sf::FloatRect& area) {
    return roadTree.query(area);
}

void CarManager::spawnSingleVehicleOnRoad() {
    if (roads.empty()) {
        std::cerr << "No roads loaded to place vehicle.\n";
        return;
    }

    int roadIdx = rand() % roads.size();
    roadIdx = 0;
    const RoadSegment& road = roads[roadIdx];
    int laneIndex = rand() % std::max(1, road.lanes);
    sf::Vector2f laneCenter = road.getLaneCenter(laneIndex);

    float carLength = 50.f;
    float offset = 0.f;

    if (road.direction == "up" || road.direction == "down") {
        float maxOffset = road.bounds.height - carLength;
        offset = static_cast<float>(rand()) / RAND_MAX * std::max(0.f, maxOffset);
        laneCenter.y = (road.direction == "up") ? road.bounds.top + road.bounds.height - offset
            : road.bounds.top + offset;
    }
    else {
        float maxOffset = road.bounds.width - carLength;
        offset = static_cast<float>(rand()) / RAND_MAX * std::max(0.f, maxOffset);
        laneCenter.x = (road.direction == "left") ? road.bounds.left + road.bounds.width - offset
            : road.bounds.left + offset;
    }

    Vehicle* car = vehiclePool.getVehicle();
    if (!car)
        return;
    car->setActive(true);
    car->setDestroyed(false);
    car->setTexture(ResourceManager::getInstance().getTexture("car_sheet"));
    int carIndex = rand() % 7; // 7 car variants in the sprite sheet
    int frameWidth = 600;
    int frameHeight = 600;
    int columns = 3;
    int col = carIndex % columns;
    int row = carIndex / columns;
    car->setTextureRect(sf::IntRect(col * frameWidth, row * frameHeight, frameWidth, frameHeight));

    car->setPosition(laneCenter);
    car->setScale(0.05f, 0.05f);
    std::string actualDir = getActualLaneDirection(road, laneIndex);
    car->setDirectionVec(actualDir);
    car->setCurrentRoad(&road);
    car->setCurrentLaneIndex(laneIndex);
    // Phase 5: only real ambient traffic gets an automatically-assigned
    // destination - see Vehicle::isAmbientTraffic's declaration comment.
    car->setAmbientTraffic(true);
    //addVehicle(car);
    //vehicleTree.insert(sf::FloatRect(laneCenter.x, laneCenter.y, 1.f, 1.f), &vehicles.back());


    //std::cout << "Spawned car at (" << laneCenter.x << ", " << laneCenter.y
    //    << ") on lane " << laneIndex << " direction: " << actualDir
    //    << " (road#" << roadIdx << ")\n";
   // int spawnChoice = rand() % 100; // Random number between 0 and 99Add commentMore actions


    //if (spawnChoice < POLICE_CAR_SPAWN_CHANCE) {
    //    // Spawn an ambient police car via PoliceManager
    //    // The method signature for spawnAmbientPoliceCarOnRoadSegment is defined in plan step 5
    //    // as (const RoadSegment* road, int laneIndex, const std::string& actualDir, const sf::Vector2f& spawnPosition)
    //    m_policeManager.spawnAmbientPoliceCarOnRoadSegment(&road, laneIndex, actualDir, laneCenter);
    //    // std::cout << "Attempted to spawn ambient POLICE car at (" << laneCenter.x << ", " << laneCenter.y
    //    //           << ") on lane " << laneIndex << " direction: " << actualDir
    //    //           << " (road#" << roadIdx << ")\n";
    //}
    //else {
        // Spawn a regular car
    addVehicle(car);
    vehicleTree.insert(sf::FloatRect(laneCenter.x, laneCenter.y, 1.f, 1.f), vehicles.back());
    // std::cout << "Spawned REGULAR car at (" << laneCenter.x << ", " << laneCenter.y
    //           << ") on lane " << laneIndex << " direction: " << actualDir
    //           << " (road#" << roadIdx << ")\n";
//}
}


// Delegate to RoadAwareness's free-function equivalents (see their
// declaration comments) - kept as thin wrappers here, rather than
// changing every existing call site in this file, so Phase 5's RoadGraph
// can share the exact same legal-turn rules without a second copy to
// drift out of sync.
bool CarManager::isRightTurn(const std::string& from, const std::string& to) {
    return RoadAwareness::isLegalRightTurn(from, to);
}

bool CarManager::isLeftTurn(const std::string& from, const std::string& to) {
    return RoadAwareness::isLegalLeftTurn(from, to);
}

bool CarManager::isStraight(const std::string& from, const std::string& to) {
    return RoadAwareness::isLegalStraight(from, to);
}

bool CarManager::isDriveable(const RoadSegment& road, sf::Vector2f from, const std::string& direction, float length) {
    // Recomputed independently of RoadAwareness::isPathDriveable (rather
    // than calling it and then separately recording points) purely to
    // keep recording the same per-step debug points this method has
    // always recorded for the F9 overlay - the pass/fail logic itself is
    // identical to, and must stay identical to, RoadAwareness::isPathDriveable.
    const int steps = 10;
    sf::Vector2f dirVec;
    if (direction == "right")      dirVec = { 1, 0 };
    else if (direction == "left")  dirVec = { -1, 0 };
    else if (direction == "up")    dirVec = { 0, -1 };
    else if (direction == "down")  dirVec = { 0, 1 };
    else {
        return false;
    }

    for (int i = 2; i <= steps; ++i) {
        sf::Vector2f point = from + dirVec * (length * (float(i) / steps));
        bool valid = road.bounds.contains(point);
        driveableDebugPoints.push_back({ point, valid });

        if (!valid) {
            return false;
        }
    }

    return true;
}


float CarManager::length(const sf::Vector2f& a, const sf::Vector2f& b) {
    return std::sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y));
}

sf::Vector2f CarManager::calcSmartControlPoint(const sf::Vector2f& from, const sf::Vector2f& to, const std::string& dirFrom, const std::string& turnType)
{
    if (turnType == "left") {
        if (dirFrom == "right")
            return { std::max(from.x, to.x), std::max(from.y, to.y) };
        if (dirFrom == "left")
            return { std::min(from.x, to.x), std::min(from.y, to.y) };
        if (dirFrom == "down")
            return { std::min(from.x, to.x), std::max(from.y, to.y) };
        if (dirFrom == "up")
            return { std::max(from.x, to.x), std::min(from.y, to.y) };
    }
    if (turnType == "right") {
        if (dirFrom == "right")
            return { std::max(from.x, to.x), std::min(from.y, to.y) };
        if (dirFrom == "left")
            return { std::min(from.x, to.x), std::max(from.y, to.y) };
        if (dirFrom == "down")
            return { std::max(from.x, to.x), std::max(from.y, to.y) };
        if (dirFrom == "up")
            return { std::min(from.x, to.x), std::min(from.y, to.y) };
    }
    return (from + to) * 0.5f;
}


std::string CarManager::getActualLaneDirection(const RoadSegment& road, int laneIndex) {
    return RoadAwareness::actualLaneDirection(road, laneIndex);
}

// Attempts to turn 'vehicle' from its current road/lane onto
// 'nextRoad' at 'nextLaneIndex' - the exact legality (isStraight/
// isLeftTurn/isRightTurn), geometry (the entry-edge selection), and
// driveability (isDriveable) checks the pre-Phase-5 random turn-
// selection loop below has always used, factored out so Phase 5's
// route-following (tryFollowRoute) can share this one implementation
// instead of re-deriving it - and, crucially, so route-following is
// validated against the vehicle's *actual* current lane
// (vehicle.getCurrentLaneIndex()) and the specific candidate lane it
// was given, not just the road-level (roadIndex, direction) pairing
// RoadGraph reasons about. A RoadGraph edge existing is necessary but
// not sufficient for a turn to really be executable here - this is the
// one place that confirms sufficiency too. Returns false, leaving
// 'vehicle' completely untouched, if the turn isn't actually legal and
// driveable; 'outRejectReason', if non-null, receives a short
// human-readable reason (purely for the existing F9 debug trail the
// random loop below already populates - route-following passes
// nullptr, since a single specific candidate failing isn't the same
// kind of "why did every nearby road get skipped" question that debug
// trail exists to answer).
bool CarManager::tryExecuteTurnOnto(Vehicle& vehicle, const RoadSegment* nextRoad, int nextLaneIndex,
    std::string* outRejectReason)
{
    const RoadSegment* currentRoad = vehicle.getCurrentRoad();
    int laneIndex = vehicle.getCurrentLaneIndex();
    const std::string currentDir = vehicle.getDirection();

    std::string actualNextDir = getActualLaneDirection(*nextRoad, nextLaneIndex);
    if (!(isStraight(currentDir, actualNextDir) ||
        isLeftTurn(currentDir, actualNextDir) ||
        isRightTurn(currentDir, actualNextDir))) {
        if (outRejectReason) *outRejectReason = "invalid direction from " + currentDir + " to " + actualNextDir;
        return false;
    }

    sf::Vector2f startEdge = nextRoad->getLaneEdge(nextLaneIndex, true);
    sf::Vector2f endEdge = nextRoad->getLaneEdge(nextLaneIndex, false);
    sf::Vector2f fromEdge = currentRoad->getLaneEdge(laneIndex, false);

    float distToStart = length(fromEdge, startEdge);
    float distToEnd = length(fromEdge, endEdge);
    bool entryAtStart = distToStart < distToEnd;
    sf::Vector2f toEdge = nextRoad->getLaneEdge(nextLaneIndex, entryAtStart);

    sf::Vector2f dirVec;
    if (actualNextDir == "right") dirVec = { 1.f, 0.f };
    else if (actualNextDir == "left") dirVec = { -1.f, 0.f };
    else if (actualNextDir == "up") dirVec = { 0.f, -1.f };
    else if (actualNextDir == "down") dirVec = { 0.f, 1.f };

    forwardPoint = toEdge + dirVec * 30.f;
    if (!nextRoad->bounds.contains(forwardPoint)) {
        if (outRejectReason) *outRejectReason = "turn lands too close to end of road";
        return false;
    }

    if (!isDriveable(*nextRoad, toEdge, actualNextDir, 50.f)) {
        if (outRejectReason) *outRejectReason = "not driveable";
        return false;
    }

    std::string turnType = "straight";
    if (isLeftTurn(currentDir, actualNextDir)) turnType = "left";
    else if (isRightTurn(currentDir, actualNextDir)) turnType = "right";

    sf::Vector2f control = calcSmartControlPoint(fromEdge, toEdge, currentDir, turnType);

    vehicle.startTurn(fromEdge, control, toEdge);
    vehicle.setDirectionVec(actualNextDir);
    vehicle.setPreviousRoad(currentRoad);
    vehicle.setCurrentRoad(nextRoad);
    vehicle.setCurrentLaneIndex(nextLaneIndex);
    return true;
}

std::size_t CarManager::roadIndexOf(const RoadSegment* road) const {
    if (!road || roads.empty())
        return RoadGraph::npos;
    return static_cast<std::size_t>(road - roads.data());
}

int CarManager::pickLaneForDirection(const RoadSegment& road, const std::string& direction) {
    int half = road.is2D ? road.lanes / 2 : 0;
    if (half > 0 && direction != road.direction)
        return rand() % half; // the reverse lane-half - see RoadAwareness::actualLaneDirection
    int forwardCount = road.lanes - half;
    return half + rand() % std::max(1, forwardCount);
}

// Phase 5: picks a fresh, random, *reachable* destination node for
// 'vehicle' - preserving ambient traffic's pre-Phase-5 "always driving
// somewhere" feel, just with a shortest path instead of a fully random
// walk. A handful of retries absorbs an unlucky pick (a destination
// that happens to be unreachable from here) without giving up
// immediately on routing altogether; if every retry fails, 'vehicle' is
// simply left with no destination, and tryFollowRoute's caller falls
// back to the pre-Phase-5 random wandering behavior for that one
// decision - see this class's and Router's declaration comments on why
// that's a graceful, not a broken, outcome.
void CarManager::assignRandomDestination(Vehicle& vehicle, const RoutingContext& routingContext) {
    const RoadGraph& graph = routingContext.graph;
    if (graph.nodeCount() == 0)
        return;

    std::size_t currentNode = graph.findNode(roadIndexOf(vehicle.getCurrentRoad()), vehicle.getDirection());
    if (currentNode == RoadGraph::npos)
        return;

    constexpr int kMaxDestinationAttempts = 5;
    for (int attempt = 0; attempt < kMaxDestinationAttempts; ++attempt) {
        std::size_t candidate = static_cast<std::size_t>(rand()) % graph.nodeCount();
        if (candidate == currentNode)
            continue;
        std::vector<std::size_t> candidateRoute = routingContext.router.findRoute(graph, currentNode, candidate);
        if (!candidateRoute.empty()) {
            vehicle.setDestinationNode(candidate);
            vehicle.setRoute(std::move(candidateRoute));
            return;
        }
    }
}

// Phase 5: the route-following counterpart to the random turnFound loop
// below - consulted first (see its call site), falling through to that
// unchanged random behavior whenever 'vehicle' has no usable route,
// rather than ever leaving it with nothing to do. Never runs ahead of,
// or in place of, the red-light/crosswalk/intersection-management gates
// already checked earlier in updateImpl's per-vehicle loop: by the time
// this is reached, every one of those has already agreed 'vehicle' is
// actually free to move this frame, and it has already been confirmed
// to be at (within 10px of) the end of its current lane - this function
// only ever answers "which road next", never "is it allowed to go".
bool CarManager::tryFollowRoute(Vehicle& vehicle, const RoutingContext& routingContext) {
    const RoadGraph& graph = routingContext.graph;

    if (!vehicle.hasDestination()) {
        // Only real ambient traffic ever gets an *automatic* destination
        // - see Vehicle::isAmbientTraffic's declaration comment. A test
        // vehicle (or any vehicle a caller explicitly assigned a
        // destination to via setDestinationNode) is handled below this
        // check regardless, via the ordinary hasDestination()==true path.
        if (!vehicle.isAmbientTraffic())
            return false;
        assignRandomDestination(vehicle, routingContext);
        if (!vehicle.hasDestination())
            return false;
    }

    std::size_t currentNode = graph.findNode(roadIndexOf(vehicle.getCurrentRoad()), vehicle.getDirection());
    if (currentNode == RoadGraph::npos) {
        // Can't even place the vehicle on the graph (e.g. mid-turn
        // geometry momentarily resolving to an unexpected direction) -
        // nothing a route can help with right now.
        vehicle.clearRoute();
        return false;
    }
    if (currentNode == vehicle.getDestinationNode()) {
        // Arrived. A fresh destination is picked the next time this
        // runs (hasDestination() will be false); let this one decision
        // fall through to the random behavior below rather than
        // chaining a second decision into the same frame.
        vehicle.clearRoute();
        return false;
    }

    auto ensureRoute = [&]() -> bool {
        if (!vehicle.getRoute().empty())
            return true;
        std::vector<std::size_t> newRoute = routingContext.router.findRoute(graph, currentNode, vehicle.getDestinationNode());
        if (newRoute.empty())
            return false;
        vehicle.setRoute(std::move(newRoute));
        return true;
        };

    auto attemptNextStep = [&]() -> bool {
        std::size_t nextNode = vehicle.nextRouteNode();
        const RoadGraph::Node& target = graph.node(nextNode);
        const RoadSegment* nextRoad = &roads[target.roadIndex];
        int nextLaneIndex = pickLaneForDirection(*nextRoad, target.direction);
        return tryExecuteTurnOnto(vehicle, nextRoad, nextLaneIndex, nullptr);
        };

    if (!ensureRoute()) {
        vehicle.clearRoute(); // this destination is unreachable from here - abandon it entirely
        return false;
    }

    if (attemptNextStep()) {
        vehicle.advanceRoute();
        return true;
    }

    // The planned turn was legal and driveable at the graph's
    // (road, direction) granularity, but invalid once checked against
    // the vehicle's actual current lane/geometry (see
    // tryExecuteTurnOnto) - recalculate once, fresh, toward the same
    // destination, rather than immediately giving up on it (the
    // "recalculate... when a planned turn becomes invalid" requirement).
    vehicle.clearPlannedPath();
    if (!ensureRoute() || !attemptNextStep()) {
        // Even a fresh recompute didn't produce an executable next step -
        // fall back to the random behavior below for this one decision
        // (the "fall back safely" requirement) rather than retrying
        // forever.
        vehicle.clearRoute();
        return false;
    }

    vehicle.advanceRoute();
    return true;
}