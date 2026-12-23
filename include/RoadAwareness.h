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

    // Phase 5 (intelligent vehicle routing): legal-turn predicates between
    // two road directions ("up"/"down"/"left"/"right"), reused identically
    // by CarManager's own turn-selection logic and by RoadGraph's edge
    // construction - kept here as the single source of truth so the two
    // can never drift apart. A 180-degree reversal is deliberately never
    // "legal" here - it's handled entirely separately, as an in-place
    // lane-reversal maneuver on the *same* road (see CarManager's
    // turnFound fallback), never a transition to a different road, so it
    // is not something RoadGraph models as an edge either.
    bool isLegalStraight(const std::string& from, const std::string& to);
    bool isLegalLeftTurn(const std::string& from, const std::string& to);
    bool isLegalRightTurn(const std::string& from, const std::string& to);
    bool isLegalTurn(const std::string& from, const std::string& to); // straight || left || right

    // The lane-group's actual travel direction, accounting for
    // RoadSegment::is2D (a two-way segment's "reverse" lane-half travels
    // opposite to RoadSegment::direction - see RoadSegment::getLaneEdge's
    // equivalent 'reverse' logic, which this mirrors exactly). Returns
    // road.direction unchanged for a one-way segment, or for a two-way
    // segment with fewer than 2 lanes (no reverse half actually exists).
    std::string actualLaneDirection(const RoadSegment& road, int laneIndex);

    // Walks 'length' pixels into 'road' from 'from' along unit direction
    // 'direction', in a fixed number of steps, confirming every step stays
    // within road.bounds - i.e. 'from' is a genuine, well-inside entry
    // point for that road/direction, not one that would immediately run
    // off it. Pure geometric check, with no debug-visualization side
    // effect (contrast CarManager's own isDriveable(), which wraps this
    // and additionally records debug points for its own overlay).
    bool isPathDriveable(const RoadSegment& road, const sf::Vector2f& from, const std::string& direction, float length);

} // namespace RoadAwareness
