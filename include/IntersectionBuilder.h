#pragma once
#include "RoadSegment.h"
#include "Intersection.h"
#include "Crosswalk.h"
#include <vector>

// Pure, GameManager/window-independent derivation of intersections and
// crosswalk associations from already-loaded road/crosswalk data. Kept free
// of SFML windowing or ResourceManager dependencies so it is directly
// unit-testable (see tests/IntersectionBuilderTests.cpp) without needing a
// real GameManager/window instance.
class IntersectionBuilder {
public:
    struct Result {
        std::vector<Intersection> intersections;
        std::vector<Crosswalk> crosswalks;             // validated subset of the input rects
        std::vector<sf::FloatRect> invalidCrosswalks;   // rejected rects (not near any road)
    };

    // Detects intersections as pairs of perpendicular RoadSegments (one
    // horizontal: "left"/"right", one vertical: "up"/"down") whose bounds
    // overlap or nearly adjoin. Two roads sharing an axis (both horizontal or
    // both vertical) are never treated as an intersection - that covers both
    // same-road continuations split across multiple Tiled objects and
    // parallel same-direction carriageways, neither of which is a junction.
    //
    // mergeDistance: how close two candidate junction centers must be to be
    // treated as the same physical intersection (handles more than 2 roads
    // meeting at one point being discovered as several pairwise candidates,
    // and prevents duplicate Intersections for the same junction).
    // junctionMargin: tolerance added around road bounds before testing
    // adjacency, so T-junctions where roads are drawn to meet edge-to-edge
    // (not necessarily overlapping) are still detected.
    static Result build(const std::vector<RoadSegment>& roads,
        const std::vector<sf::FloatRect>& crosswalkRects,
        float mergeDistance = 80.f,
        float junctionMargin = 24.f);
};
