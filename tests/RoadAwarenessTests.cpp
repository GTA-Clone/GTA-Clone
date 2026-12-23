// Unit tests for RoadAwareness - pure geometry/logic, no SFML window or
// GameManager required. Covers the queries Pedestrian's Phase 1 navigation
// state machine depends on: locating a point on a road, locating a point on
// a crosswalk, finding a nearby legal crossing for a specific road, picking
// a crosswalk's near/far crossing endpoints relative to a caller position,
// and picking the nearest edge to leave a road from.

#include "RoadAwareness.h"
#include "RoadNetworkContext.h"
#include <cmath>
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

RoadSegment makeRoad(float x, float y, float w, float h, const std::string& dir) {
    RoadSegment r;
    r.bounds = sf::FloatRect(x, y, w, h);
    r.direction = dir;
    r.lanes = 2;
    r.is2D = true;
    return r;
}

QuadTree<std::size_t> buildTree(const std::vector<RoadSegment>& roads) {
    QuadTree<std::size_t> tree(sf::FloatRect(0.f, 0.f, 4640.f, 4672.f));
    for (std::size_t i = 0; i < roads.size(); ++i)
        tree.insert(roads[i].bounds, i);
    return tree;
}

Intersection makeIntersection(float cx, float cy, float w, float h, std::vector<std::size_t> approaches) {
    Intersection inter;
    inter.id = 0;
    inter.center = { cx, cy };
    inter.bounds = sf::FloatRect(cx - w / 2.f, cy - h / 2.f, w, h);
    inter.approachRoadIndices = std::move(approaches);
    return inter;
}

} // namespace

int main() {
    // --- Case 1: findRoadAt ---
    {
        std::vector<RoadSegment> roads = {
            makeRoad(0.f, 90.f, 300.f, 20.f, "right"), // horizontal, y in [90,110]
        };
        std::vector<Crosswalk> crosswalks;
        QuadTree<std::size_t> tree = buildTree(roads);
        RoadNetworkContext ctx{ roads, crosswalks, tree };

        check(RoadAwareness::findRoadAt({ 50.f, 100.f }, ctx) == 0, "Case 1: point on the road is found");
        check(RoadAwareness::findRoadAt({ 50.f, 500.f }, ctx) == -1, "Case 1: point off any road is not found");
    }

    // --- Case 2: findCrosswalkCovering ---
    {
        std::vector<RoadSegment> roads = {
            makeRoad(0.f, 90.f, 300.f, 20.f, "right"),
        };
        std::vector<Crosswalk> crosswalks = {
            { sf::FloatRect(100.f, 90.f, 20.f, 20.f), 0, -1 },
        };
        QuadTree<std::size_t> tree = buildTree(roads);
        RoadNetworkContext ctx{ roads, crosswalks, tree };

        check(RoadAwareness::findCrosswalkCovering({ 105.f, 95.f }, ctx) == 0,
            "Case 2: point inside the crosswalk rect is covered");
        check(RoadAwareness::findCrosswalkCovering({ 5.f, 95.f }, ctx) == -1,
            "Case 2: point on the road but outside the crosswalk rect is not covered");
    }

    // --- Case 3: findNearbyCrosswalkForRoad respects both road association and search radius ---
    {
        std::vector<RoadSegment> roads = {
            makeRoad(0.f, 90.f, 600.f, 20.f, "right"),  // road 0
            makeRoad(700.f, 0.f, 20.f, 300.f, "up"),    // road 1, unrelated
        };
        std::vector<Crosswalk> crosswalks = {
            { sf::FloatRect(100.f, 90.f, 20.f, 20.f), 0, -1 }, // on road 0, near x=50
            { sf::FloatRect(500.f, 90.f, 20.f, 20.f), 0, -1 }, // on road 0, far from x=50
            { sf::FloatRect(710.f, 90.f, 20.f, 20.f), 1, -1 }, // on road 1, would be nearest by distance alone
        };
        QuadTree<std::size_t> tree = buildTree(roads);
        RoadNetworkContext ctx{ roads, crosswalks, tree };

        int found = RoadAwareness::findNearbyCrosswalkForRoad({ 50.f, 100.f }, 0, ctx, 150.f);
        check(found == 0, "Case 3: nearest in-radius crosswalk for the given road is chosen, ignoring other roads' crosswalks");

        int tooFar = RoadAwareness::findNearbyCrosswalkForRoad({ 50.f, 100.f }, 0, ctx, 10.f);
        check(tooFar == -1, "Case 3: no crosswalk returned when none are within the search radius");
    }

    // --- Case 3b (regression): a crosswalk at a junction must still be
    // found for a road it physically overlaps but isn't "owned" by. A
    // pedestrian stepping onto the other road at that same junction (before
    // its approach lines up with the crosswalk's tagged road) must not read
    // this as a dead end with no legal crossing nearby. ---
    {
        std::vector<RoadSegment> roads = {
            makeRoad(335.f, 600.f, 98.f, 1600.f, "up"),    // road 0: wide vertical road through the junction
            makeRoad(300.f, 1471.f, 90.f, 205.f, "right"), // road 1: the crosswalk's tagged ("owning") road
        };
        std::vector<Crosswalk> crosswalks = {
            // Tagged to road 1, but its bounds also overlap road 0 - exactly
            // the real map.tmj crosswalk at (335,1471) this models.
            { sf::FloatRect(335.f, 1471.f, 30.f, 205.f), 1, -1 },
        };
        QuadTree<std::size_t> tree = buildTree(roads);
        RoadNetworkContext ctx{ roads, crosswalks, tree };

        int foundViaOwningRoad = RoadAwareness::findNearbyCrosswalkForRoad({ 350.f, 1500.f }, 1, ctx, 150.f);
        check(foundViaOwningRoad == 0, "Case 3b: crosswalk found when queried via its own tagged road");

        int foundViaOverlappingRoad = RoadAwareness::findNearbyCrosswalkForRoad({ 350.f, 1500.f }, 0, ctx, 150.f);
        check(foundViaOverlappingRoad == 0,
            "Case 3b: same crosswalk also found when queried via the other road at the junction it physically overlaps");
    }

    // --- Case 4: nearEntryPoint/farExitPoint for a horizontal (left/right) road ---
    {
        std::vector<RoadSegment> roads = {
            makeRoad(0.f, 90.f, 300.f, 20.f, "right"), // horizontal road, y in [90,110]
        };
        std::vector<Crosswalk> crosswalks = {
            { sf::FloatRect(100.f, 90.f, 20.f, 20.f), 0, -1 }, // crosses vertically: (110,90) <-> (110,110)
        };
        QuadTree<std::size_t> tree = buildTree(roads);
        RoadNetworkContext ctx{ roads, crosswalks, tree };

        sf::Vector2f fromAbove{ 110.f, 0.f };
        sf::Vector2f entry = RoadAwareness::nearEntryPoint(0, ctx, fromAbove);
        sf::Vector2f exit = RoadAwareness::farExitPoint(0, ctx, fromAbove);
        check(entry.y < exit.y, "Case 4: approaching from above, the near entry point is the top edge of the crosswalk");
        check(std::abs(entry.x - 110.f) < 0.01f && std::abs(exit.x - 110.f) < 0.01f,
            "Case 4: both crossing endpoints line up with the crosswalk's horizontal center");
    }

    // --- Case 5: nearEntryPoint/farExitPoint for a vertical (up/down) road ---
    {
        std::vector<RoadSegment> roads = {
            makeRoad(140.f, 0.f, 20.f, 300.f, "up"), // vertical road, x in [140,160]
        };
        std::vector<Crosswalk> crosswalks = {
            { sf::FloatRect(140.f, 100.f, 20.f, 20.f), 0, -1 }, // crosses horizontally: (140,110) <-> (160,110)
        };
        QuadTree<std::size_t> tree = buildTree(roads);
        RoadNetworkContext ctx{ roads, crosswalks, tree };

        sf::Vector2f fromLeft{ 0.f, 110.f };
        sf::Vector2f entry = RoadAwareness::nearEntryPoint(0, ctx, fromLeft);
        sf::Vector2f exit = RoadAwareness::farExitPoint(0, ctx, fromLeft);
        check(entry.x < exit.x, "Case 5: approaching from the left, the near entry point is the left edge of the crosswalk");
        check(std::abs(entry.y - 110.f) < 0.01f && std::abs(exit.y - 110.f) < 0.01f,
            "Case 5: both crossing endpoints line up with the crosswalk's vertical center");
    }

    // --- Case 6: directionOutOfRoad points toward the nearest edge ---
    {
        std::vector<RoadSegment> roads = {
            makeRoad(0.f, 0.f, 100.f, 20.f, "right"), // horizontal strip, y in [0,20]
        };
        std::vector<Crosswalk> crosswalks;
        QuadTree<std::size_t> tree = buildTree(roads);
        RoadNetworkContext ctx{ roads, crosswalks, tree };

        // Point near the top edge (y=2, closer to top than bottom/left/right for a wide road).
        sf::Vector2f dir = RoadAwareness::directionOutOfRoad({ 50.f, 2.f }, 0, ctx);
        check(dir.y < 0.f && std::abs(dir.x) < 0.01f, "Case 6: nearest edge from near the top is 'up'");

        sf::Vector2f dir2 = RoadAwareness::directionOutOfRoad({ 50.f, 18.f }, 0, ctx);
        check(dir2.y > 0.f && std::abs(dir2.x) < 0.01f, "Case 6: nearest edge from near the bottom is 'down'");
    }

    // --- Case 7 (Phase 2): findOccupiedCrosswalkAhead ---
    {
        std::vector<RoadSegment> roads = {
            makeRoad(0.f, 90.f, 600.f, 20.f, "right"), // horizontal road, y in [90,110]
        };
        std::vector<Crosswalk> crosswalks = {
            { sf::FloatRect(200.f, 90.f, 20.f, 20.f), 0, -1 }, // unoccupied, ahead
            { sf::FloatRect(300.f, 90.f, 20.f, 20.f), 0, -1 }, // occupied, ahead, nearer than the next one
            { sf::FloatRect(400.f, 90.f, 20.f, 20.f), 0, -1 }, // occupied, ahead, farther
        };
        QuadTree<std::size_t> tree = buildTree(roads);
        RoadNetworkContext ctx{ roads, crosswalks, tree };

        sf::Vector2f from{ 100.f, 100.f };
        sf::Vector2f dir{ 1.f, 0.f }; // driving rightward, toward increasing x

        std::vector<bool> noneOccupied = { false, false, false };
        float dist = -1.f;
        int found = RoadAwareness::findOccupiedCrosswalkAhead(from, dir, 0, ctx, noneOccupied, 1000.f, dist);
        check(found == -1, "Case 7: no crosswalk flagged when none are occupied");

        std::vector<bool> occupied = { false, true, true };
        found = RoadAwareness::findOccupiedCrosswalkAhead(from, dir, 0, ctx, occupied, 1000.f, dist);
        check(found == 1, "Case 7: nearest occupied crosswalk ahead is chosen over a farther occupied one");
        check(dist > 0.f && dist < 210.f, "Case 7: reported distance is to the near edge (200), not the center (210) or the far crosswalk");

        float distShort = -1.f;
        int foundShort = RoadAwareness::findOccupiedCrosswalkAhead(from, dir, 0, ctx, occupied, 50.f, distShort);
        check(foundShort == -1, "Case 7: an occupied crosswalk beyond the lookahead distance is not flagged");

        sf::Vector2f fromPastAll{ 500.f, 100.f };
        float distBehind = -1.f;
        int foundBehind = RoadAwareness::findOccupiedCrosswalkAhead(fromPastAll, dir, 0, ctx, occupied, 1000.f, distBehind);
        check(foundBehind == -1, "Case 7: an occupied crosswalk already behind the vehicle is not flagged");

        sf::Vector2f dirReversed{ -1.f, 0.f };
        float distReversed = -1.f;
        int foundReversed = RoadAwareness::findOccupiedCrosswalkAhead(fromPastAll, dirReversed, 0, ctx, occupied, 1000.f, distReversed);
        check(foundReversed == 2, "Case 7: driving the other way, both crosswalks are now 'ahead' in travel direction and the nearer one (index 2) is chosen");
    }

    // --- Case 8 (Phase 3): findControlledIntersectionAhead ---
    {
        std::vector<Intersection> intersections = {
            makeIntersection(200.f, 100.f, 40.f, 40.f, { 0 }), // controlled, ahead
            makeIntersection(400.f, 100.f, 40.f, 40.f, { 0 }), // controlled, ahead, farther
            makeIntersection(600.f, 100.f, 40.f, 40.f, { 0 }), // NOT controlled
        };

        sf::Vector2f from{ 100.f, 100.f };
        sf::Vector2f dir{ 1.f, 0.f };

        std::vector<bool> noneControlled = { false, false, false };
        float dist = -1.f;
        int found = RoadAwareness::findControlledIntersectionAhead(from, dir, 0, intersections, noneControlled, 1000.f, dist);
        check(found == -1, "Case 8: no intersection flagged when none are controlled");

        std::vector<bool> controlled = { true, true, false };
        found = RoadAwareness::findControlledIntersectionAhead(from, dir, 0, intersections, controlled, 1000.f, dist);
        check(found == 0, "Case 8: nearest controlled intersection ahead is chosen over a farther one");
        check(dist > 0.f && dist < 100.f, "Case 8: reported distance is to the near edge (80), not the center (100)");

        float distShort = -1.f;
        int foundShort = RoadAwareness::findControlledIntersectionAhead(from, dir, 0, intersections, controlled, 50.f, distShort);
        check(foundShort == -1, "Case 8: a controlled intersection beyond the lookahead distance is not flagged");

        sf::Vector2f fromPastAll{ 500.f, 100.f };
        float distBehind = -1.f;
        int foundBehind = RoadAwareness::findControlledIntersectionAhead(fromPastAll, dir, 0, intersections, controlled, 1000.f, distBehind);
        check(foundBehind == -1, "Case 8: a controlled intersection already behind the vehicle is not flagged");

        // Not approached by this road at all (roadIndex 1 isn't in any
        // intersection's approachRoadIndices above).
        float distWrongRoad = -1.f;
        int foundWrongRoad = RoadAwareness::findControlledIntersectionAhead(from, dir, 1, intersections, controlled, 1000.f, distWrongRoad);
        check(foundWrongRoad == -1, "Case 8: an intersection not approached by the given road is not flagged");
    }

    // --- Case 9 (Phase 5): legal-turn predicates, actualLaneDirection, isPathDriveable ---
    {
        check(RoadAwareness::isLegalStraight("up", "up"), "Case 9: same direction is a legal straight");
        check(!RoadAwareness::isLegalStraight("up", "down"), "Case 9: opposite direction is not a legal straight");

        check(RoadAwareness::isLegalLeftTurn("up", "left"), "Case 9: up->left is a legal left turn");
        check(RoadAwareness::isLegalRightTurn("up", "right"), "Case 9: up->right is a legal right turn");
        check(!RoadAwareness::isLegalLeftTurn("up", "right"), "Case 9: up->right is not a legal left turn");
        check(!RoadAwareness::isLegalRightTurn("up", "left"), "Case 9: up->left is not a legal right turn");

        check(!RoadAwareness::isLegalTurn("up", "down"), "Case 9: a 180-degree reversal is never a legal turn (handled separately as an in-place maneuver)");
        check(RoadAwareness::isLegalTurn("up", "up") && RoadAwareness::isLegalTurn("up", "left") && RoadAwareness::isLegalTurn("up", "right"),
            "Case 9: isLegalTurn accepts straight, left, and right");

        RoadSegment oneWay = makeRoad(0.f, 0.f, 100.f, 300.f, "up");
        oneWay.is2D = false;
        oneWay.lanes = 2;
        check(RoadAwareness::actualLaneDirection(oneWay, 0) == "up" && RoadAwareness::actualLaneDirection(oneWay, 1) == "up",
            "Case 9: a one-way road reports the same direction for every lane");

        RoadSegment twoWay = makeRoad(0.f, 0.f, 100.f, 300.f, "up"); // is2D = true, lanes = 2 by default
        check(RoadAwareness::actualLaneDirection(twoWay, 0) == "down",
            "Case 9: a two-way road's first (reverse) lane-half travels opposite to its nominal direction");
        check(RoadAwareness::actualLaneDirection(twoWay, 1) == "up",
            "Case 9: a two-way road's second (forward) lane-half travels its nominal direction");

        RoadSegment twoWaySingleLane = makeRoad(0.f, 0.f, 100.f, 300.f, "up");
        twoWaySingleLane.lanes = 1; // is2D but no actual reverse half (half == 0)
        check(RoadAwareness::actualLaneDirection(twoWaySingleLane, 0) == "up",
            "Case 9: is2D with fewer than 2 lanes has no reverse half - falls back to the nominal direction");

        RoadSegment straightRoad = makeRoad(0.f, 0.f, 100.f, 300.f, "up");
        check(RoadAwareness::isPathDriveable(straightRoad, { 50.f, 290.f }, "up", 50.f),
            "Case 9: walking from well inside a road toward its far end stays driveable");
        check(!RoadAwareness::isPathDriveable(straightRoad, { 50.f, 20.f }, "up", 50.f),
            "Case 9: walking off the near end of a road is not driveable");
        check(!RoadAwareness::isPathDriveable(straightRoad, { 50.f, 150.f }, "sideways", 50.f),
            "Case 9: an unrecognized direction is never driveable (fail safe)");
    }

    if (g_failures == 0) {
        std::cout << "PASS: all RoadAwareness tests passed\n";
        return 0;
    }
    std::cerr << "FAIL: " << g_failures << " RoadAwareness test(s) failed\n";
    return 1;
}
