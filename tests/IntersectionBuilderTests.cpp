// Unit tests for IntersectionBuilder - pure geometry/logic, no SFML window
// or GameManager required. Covers exactly the cases called out when this
// was approved: perpendicular crossings must be detected; same-axis roads
// (continuations of the same street, or parallel carriageways) must never
// be misclassified as intersections; near-touching T-junctions must still
// be detected; more than two roads meeting at one point must merge into a
// single Intersection rather than duplicating; crosswalk-to-road and
// crosswalk-to-intersection associations must be validated.

#include "IntersectionBuilder.h"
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

RoadSegment makeRoad(float x, float y, float w, float h, const std::string& dir, int lanes = 2, bool is2D = true) {
    RoadSegment r;
    r.bounds = sf::FloatRect(x, y, w, h);
    r.direction = dir;
    r.lanes = lanes;
    r.is2D = is2D;
    return r;
}

} // namespace

int main() {
    // --- Case 1: simple perpendicular crossing ---
    {
        std::vector<RoadSegment> roads = {
            makeRoad(0.f, 90.f, 300.f, 20.f, "right"),   // horizontal, y in [90,110]
            makeRoad(140.f, 0.f, 20.f, 300.f, "up"),     // vertical, x in [140,160]
        };
        auto result = IntersectionBuilder::build(roads, {});
        check(result.intersections.size() == 1, "Case 1: perpendicular crossing produces exactly one intersection");
        if (result.intersections.size() == 1) {
            check(result.intersections[0].approachRoadIndices.size() == 2,
                "Case 1: the intersection references both crossing roads");
        }
    }

    // --- Case 2: same-direction adjacent segments (road continuation) are NOT an intersection ---
    {
        std::vector<RoadSegment> roads = {
            makeRoad(0.f, 0.f, 20.f, 300.f, "up"),
            makeRoad(0.f, 300.f, 20.f, 300.f, "up"), // continues directly below the first
        };
        auto result = IntersectionBuilder::build(roads, {});
        check(result.intersections.empty(), "Case 2: same-direction road continuation is not an intersection");
    }

    // --- Case 3: parallel opposite-direction carriageways are NOT an intersection ---
    {
        std::vector<RoadSegment> roads = {
            makeRoad(0.f, 0.f, 20.f, 300.f, "up"),
            makeRoad(20.f, 0.f, 20.f, 300.f, "down"), // adjacent, same axis, opposite direction
        };
        auto result = IntersectionBuilder::build(roads, {});
        check(result.intersections.empty(), "Case 3: parallel same-axis carriageways are not an intersection");
    }

    // --- Case 4: T-junction (roads meet edge-to-edge, no overlap) still detected ---
    {
        std::vector<RoadSegment> roads = {
            makeRoad(0.f, 0.f, 20.f, 100.f, "up"),       // vertical road, bottom edge at y=100
            makeRoad(20.f, 90.f, 300.f, 20.f, "right"),  // horizontal road starting right where the vertical one ends
        };
        auto result = IntersectionBuilder::build(roads, {});
        check(result.intersections.size() == 1, "Case 4: T-junction (near-touching, non-overlapping) is detected");
    }

    // --- Case 5: four separate approach segments at one point merge into a single intersection ---
    {
        std::vector<RoadSegment> roads = {
            makeRoad(0.f, 190.f, 200.f, 20.f, "left"),     // west approach
            makeRoad(200.f, 190.f, 200.f, 20.f, "right"),  // east approach
            makeRoad(190.f, 0.f, 20.f, 200.f, "up"),       // north approach
            makeRoad(190.f, 200.f, 20.f, 200.f, "down"),   // south approach
        };
        auto result = IntersectionBuilder::build(roads, {});
        check(result.intersections.size() == 1,
            "Case 5: four approaches at one junction merge into a single Intersection (no duplicates)");
        if (result.intersections.size() == 1) {
            check(result.intersections[0].approachRoadIndices.size() == 4,
                "Case 5: the merged intersection references all four approaches");
        }
    }

    // --- Case 6: crosswalk validation (on-road vs. not on any road) ---
    {
        std::vector<RoadSegment> roads = {
            makeRoad(0.f, 90.f, 300.f, 20.f, "right"),
            makeRoad(140.f, 0.f, 20.f, 300.f, "up"),
        };
        std::vector<sf::FloatRect> crosswalkRects = {
            sf::FloatRect(100.f, 90.f, 20.f, 20.f),    // squarely on the horizontal road
            sf::FloatRect(1000.f, 1000.f, 20.f, 20.f), // nowhere near any road
        };
        auto result = IntersectionBuilder::build(roads, crosswalkRects);
        check(result.crosswalks.size() == 1, "Case 6: on-road crosswalk is accepted");
        check(result.invalidCrosswalks.size() == 1, "Case 6: off-road crosswalk is rejected, not silently dropped");
        if (result.crosswalks.size() == 1) {
            check(result.crosswalks[0].roadIndex == 0, "Case 6: accepted crosswalk associates with the correct road");
        }
    }

    // --- Case 7: crosswalk-to-intersection association (at a junction vs. mid-block) ---
    {
        std::vector<RoadSegment> roads = {
            makeRoad(0.f, 90.f, 600.f, 20.f, "right"),
            makeRoad(140.f, 0.f, 20.f, 300.f, "up"),
        };
        std::vector<sf::FloatRect> crosswalkRects = {
            sf::FloatRect(135.f, 90.f, 30.f, 20.f),  // right at the junction
            sf::FloatRect(500.f, 90.f, 20.f, 20.f),  // far down the horizontal road, mid-block
        };
        auto result = IntersectionBuilder::build(roads, crosswalkRects);
        check(result.intersections.size() == 1, "Case 7: setup sanity check - one intersection exists");
        check(result.crosswalks.size() == 2, "Case 7: both crosswalks are on a road and accepted");
        if (result.crosswalks.size() == 2) {
            check(result.crosswalks[0].intersectionIndex == 0,
                "Case 7: crosswalk at the junction associates with that intersection");
            check(result.crosswalks[1].intersectionIndex == -1,
                "Case 7: mid-block crosswalk has no intersection association");
        }
    }

    // --- Case 8 (Phase 1 regression): crosswalk at a junction overlapping two
    // roads by near-equal raw area must associate with the road it actually
    // spans the full width of, not just the one with marginally larger
    // overlap area. Modeled on the real map.tmj crosswalk at (335,1471):
    // a 6-lane vertical road only partially overlapped (narrow sliver) vs. a
    // 4-lane horizontal road whose full width the crosswalk spans.
    {
        std::vector<RoadSegment> roads = {
            makeRoad(335.f, 600.f, 98.f, 1600.f, "up", 6),      // wide vertical road, crosswalk only grazes its width
            makeRoad(300.f, 1471.f, 90.f, 205.f, "right", 4),   // narrower horizontal road, crosswalk spans its full height
        };
        std::vector<sf::FloatRect> crosswalkRects = {
            sf::FloatRect(335.f, 1471.f, 30.f, 205.f), // 30 wide (~30% of road 0's width) x 205 tall (~100% of road 1's height)
        };
        auto result = IntersectionBuilder::build(roads, crosswalkRects);
        check(result.crosswalks.size() == 1, "Case 8: setup sanity check - crosswalk accepted");
        if (result.crosswalks.size() == 1) {
            check(result.crosswalks[0].roadIndex == 1,
                "Case 8: crosswalk associates with the road it fully spans, not the one with marginally larger overlap area");
        }
    }

    if (g_failures == 0) {
        std::cout << "PASS: all IntersectionBuilder tests passed\n";
        return 0;
    }
    std::cerr << "FAIL: " << g_failures << " IntersectionBuilder test(s) failed\n";
    return 1;
}
