#pragma once
#include "RoadNetworkContext.h"
#include "Intersection.h"
#include <SFML/Graphics.hpp>
#include <vector>

// Pure geometric queries pedestrians (Phase 1) and, eventually, vehicles
// (Phase 2+) use to reason about roads/crosswalks relative to
// RoadNetworkContext. Kept free of any entity-specific state so it is
// directly unit-testable (see tests/RoadAwarenessTests.cpp) and reusable
// across both.
namespace RoadAwareness {

    // Index into ctx.roads of the road whose bounds contain 'point', or -1
    // if the point isn't on any road. If multiple roads overlap at that
    // point (e.g. right at an intersection), returns the first match found.
    int findRoadAt(const sf::Vector2f& point, const RoadNetworkContext& ctx);

    // Index into ctx.crosswalks of the crosswalk whose bounds contain
    // 'point', or -1 if none. Crosswalk lists are expected to be small
    // (tens, not thousands), so this is a simple linear scan rather than
    // spatially indexed.
    int findCrosswalkCovering(const sf::Vector2f& point, const RoadNetworkContext& ctx);

    // Index into ctx.crosswalks of the nearest crosswalk associated with
    // 'roadIndex' that is within 'searchRadius' of 'from', or -1 if none
    // qualifies. Used when a pedestrian's path is blocked by a road to
    // decide whether to steer toward a nearby legal crossing instead of
    // just treating it like a wall.
    int findNearbyCrosswalkForRoad(const sf::Vector2f& from, std::size_t roadIndex,
        const RoadNetworkContext& ctx, float searchRadius);

    // The two points a pedestrian walks between to use a crosswalk: the
    // edge nearest 'from' (entry) and the opposite edge (exit), measured
    // perpendicular to the associated road's direction (i.e. straight
    // across the road, the natural way to use a crosswalk).
    sf::Vector2f nearEntryPoint(std::size_t crosswalkIndex, const RoadNetworkContext& ctx, const sf::Vector2f& from);
    sf::Vector2f farExitPoint(std::size_t crosswalkIndex, const RoadNetworkContext& ctx, const sf::Vector2f& from);

    // A direction pointing from 'point' toward the nearest edge of
    // ctx.roads[roadIndex]'s bounds - i.e. the shortest way off that road.
    // Used when a pedestrian is found standing on a road outside any
    // crosswalk and needs to leave it directly rather than wander
    // indefinitely.
    sf::Vector2f directionOutOfRoad(const sf::Vector2f& point, std::size_t roadIndex, const RoadNetworkContext& ctx);

    // Phase 2 (vehicle crosswalk yielding): index into ctx.crosswalks of the
    // nearest *occupied* crosswalk ahead of 'from' (traveling in unit
    // direction 'dir') associated with 'roadIndex', within 'lookahead'
    // distance, or -1 if none qualifies. "Ahead" and "occupied" are both
    // required: a crosswalk behind the vehicle (already passed) or one with
    // no pedestrian on/entering it is not a reason to stop. 'occupied' is
    // indexed the same as ctx.crosswalks (see
    // PedestrianManager::getCrosswalkOccupancy). On a match, 'outDistance'
    // receives the distance from 'from' to the crosswalk's near edge along
    // 'dir' (clamped to >= 0), so the caller can decide how close is close
    // enough to actually brake.
    int findOccupiedCrosswalkAhead(const sf::Vector2f& from, const sf::Vector2f& dir, std::size_t roadIndex,
        const RoadNetworkContext& ctx, const std::vector<bool>& occupied, float lookahead, float& outDistance);

    // Phase 3 (traffic lights): index into 'intersections' of the nearest
    // *controlled* intersection ahead of 'from' (traveling in unit
    // direction 'dir') that 'roadIndex' approaches, within 'lookahead'
    // distance, or -1 if none qualifies. Mirrors findOccupiedCrosswalkAhead
    // above - "ahead" and "controlled" are both required, and 'outDistance'
    // receives the distance to the intersection's near edge (its stop
    // line), clamped to >= 0. 'controlled' is indexed the same as
    // 'intersections' (see TrafficLightContext).
    int findControlledIntersectionAhead(const sf::Vector2f& from, const sf::Vector2f& dir, std::size_t roadIndex,
        const std::vector<Intersection>& intersections, const std::vector<bool>& controlled,
        float lookahead, float& outDistance);

} // namespace RoadAwareness
