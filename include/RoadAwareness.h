#pragma once
#include "RoadNetworkContext.h"
#include <SFML/Graphics.hpp>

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

} // namespace RoadAwareness
