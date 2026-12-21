// Unit tests for QuadTree<T> - pure data structure logic, no SFML window
// required (SFML's FloatRect/Vector2f are still used for geometry).
//
// Regression coverage for a bug found while testing Phase 1 (pedestrian
// crosswalk awareness): insert() pushed an item into whichever single child
// quadrant's boundary merely *intersected* its bounds, even when the item
// actually straddled multiple quadrants (e.g. a long road segment). Once
// stored in only one child, a query whose range only touched the *other*
// quadrant the item occupies would silently miss it. This made
// RoadAwareness::findRoadAt() return "not on any road" for points that were
// in fact on a large road segment, which in turn let Pedestrian's Wandering
// safety-net check fail to detect that a pedestrian needed to leave the
// road. The fix: only push an item into a child if that child's quadrant
// fully contains the item's bounds; otherwise keep it at the current level.

#include "QuadTree.h"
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

} // namespace

int main() {
    // --- Case 1: an item spanning all four quadrants is found from a point
    // query made in each quadrant in turn (not just the one it happened to
    // land in first). ---
    {
        QuadTree<std::size_t> tree(sf::FloatRect(0.f, 0.f, 100.f, 100.f), 1);
        // Force subdivision with small unrelated items in each quadrant...
        tree.insert(sf::FloatRect(5.f, 5.f, 1.f, 1.f), 100);
        tree.insert(sf::FloatRect(60.f, 5.f, 1.f, 1.f), 101);
        tree.insert(sf::FloatRect(5.f, 60.f, 1.f, 1.f), 102);
        tree.insert(sf::FloatRect(60.f, 60.f, 1.f, 1.f), 103);
        // ...then a large item straddling the center, overlapping all four.
        tree.insert(sf::FloatRect(25.f, 25.f, 50.f, 50.f), 999);

        std::vector<const std::size_t*> hits;
        tree.query(sf::FloatRect(30.f, 30.f, 2.f, 2.f), hits); // top-left quadrant, inside the big item
        bool foundInTopLeft = false;
        for (auto* h : hits) if (*h == 999) foundInTopLeft = true;
        check(foundInTopLeft, "Case 1: item spanning all quadrants is found from a top-left-quadrant query");

        hits.clear();
        tree.query(sf::FloatRect(70.f, 70.f, 2.f, 2.f), hits); // bottom-right quadrant, inside the big item
        bool foundInBottomRight = false;
        for (auto* h : hits) if (*h == 999) foundInBottomRight = true;
        check(foundInBottomRight, "Case 1: same item is also found from a bottom-right-quadrant query");
    }

    // --- Case 2: a long, narrow item (modeling a road segment) spanning
    // many subdivision levels along one axis is found at both ends. ---
    {
        QuadTree<std::size_t> tree(sf::FloatRect(0.f, 0.f, 4640.f, 4672.f), 4);
        // Pad with enough small items to force several levels of subdivision.
        for (int i = 0; i < 50; ++i) {
            float x = static_cast<float>((i * 37) % 4600);
            float y = static_cast<float>((i * 53) % 4600);
            tree.insert(sf::FloatRect(x, y, 2.f, 2.f), static_cast<std::size_t>(i));
        }
        // A tall road segment spanning roughly half the map's height.
        tree.insert(sf::FloatRect(335.f, 622.f, 98.f, 1570.f), 999);

        std::vector<const std::size_t*> hitsTop;
        tree.query(sf::FloatRect(350.f, 700.f, 2.f, 2.f), hitsTop);
        bool foundNearTop = false;
        for (auto* h : hitsTop) if (*h == 999) foundNearTop = true;
        check(foundNearTop, "Case 2: long road-like segment found near the start of its span");

        std::vector<const std::size_t*> hitsBottom;
        tree.query(sf::FloatRect(350.f, 2100.f, 2.f, 2.f), hitsBottom);
        bool foundNearBottom = false;
        for (auto* h : hitsBottom) if (*h == 999) foundNearBottom = true;
        check(foundNearBottom, "Case 2: same segment found near the far end of its span");
    }

    // --- Case 3: a query outside any inserted bounds finds nothing (sanity
    // check that the fix didn't turn queries into "find everything"). ---
    {
        QuadTree<std::size_t> tree(sf::FloatRect(0.f, 0.f, 100.f, 100.f), 1);
        tree.insert(sf::FloatRect(5.f, 5.f, 1.f, 1.f), 1);
        tree.insert(sf::FloatRect(60.f, 60.f, 1.f, 1.f), 2);

        std::vector<const std::size_t*> hits;
        tree.query(sf::FloatRect(90.f, 10.f, 2.f, 2.f), hits);
        check(hits.empty(), "Case 3: query far from any inserted item finds nothing");
    }

    if (g_failures == 0) {
        std::cout << "PASS: all QuadTree tests passed\n";
        return 0;
    }
    std::cerr << "FAIL: " << g_failures << " QuadTree test(s) failed\n";
    return 1;
}
