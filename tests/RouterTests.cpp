// Unit tests for Router - pure logic/geometry, no SFML window or
// GameManager required. Builds small, hand-placed synthetic road
// networks (via RoadGraph, same technique as RoadGraphTests.cpp) and
// checks pathfinding correctness, the A*/Dijkstra equivalence Router's
// declaration comment promises, unreachable-destination handling, and
// the route cache's hit tracking and size cap.

#include "Router.h"
#include <iostream>
#include <string>
#include <cmath>

namespace {

int g_failures = 0;

void check(bool condition, const std::string& description) {
    if (!condition) {
        std::cerr << "FAIL: " << description << '\n';
        ++g_failures;
    } else {
        std::cout << "PASS: " << description << '\n';
    }
}

RoadSegment makeOneWay(float x, float y, float w, float h, const std::string& dir) {
    RoadSegment r;
    r.bounds = sf::FloatRect(x, y, w, h);
    r.direction = dir;
    r.lanes = 1;
    r.is2D = false;
    return r;
}

float edgeWeight(const RoadGraph& graph, std::size_t from, std::size_t to) {
    for (const auto& e : graph.edgesFrom(from)) {
        if (e.toNode == to)
            return e.weight;
    }
    return -1.f; // no such edge
}

float totalRouteWeight(const RoadGraph& graph, std::size_t fromNode, const std::vector<std::size_t>& route) {
    float total = 0.f;
    std::size_t prev = fromNode;
    for (std::size_t node : route) {
        float w = edgeWeight(graph, prev, node);
        if (w < 0.f)
            return -1.f; // route contains a non-edge - a bug, caller should fail loudly
        total += w;
        prev = node;
    }
    return total;
}

} // namespace

int main() {
    // --- Case 1: a single, unavoidable 2-hop path, with a direct
    // reversal (which RoadGraph never models) ruling out any 1-hop
    // shortcut - S("right") -> M("down", a right turn) -> D("left", a
    // right turn from "down") - see isLegalRightTurn's declaration
    // comment on why right->left itself is never a direct edge. Also
    // used as the A*-vs-Dijkstra equivalence check.
    {
        RoadSegment s = makeOneWay(0.f, 0.f, 100.f, 40.f, "right");
        RoadSegment m = makeOneWay(100.f, 0.f, 40.f, 100.f, "down");
        RoadSegment d = makeOneWay(20.f, 100.f, 100.f, 100.f, "left");
        // A costly decoy: also directly reachable from S (right->up is a
        // legal left turn), and can also reach D (up->left is a legal
        // left turn), but placed far away so any route through it is
        // far more expensive than the S->M->D route above.
        RoadSegment decoy = makeOneWay(5000.f, -100.f, 100.f, 100.f, "up");

        std::vector<RoadSegment> roads = { s, m, d, decoy };
        RoadGraph graph;
        graph.build(roads);

        std::size_t sNode = graph.findNode(0, "right");
        std::size_t mNode = graph.findNode(1, "down");
        std::size_t dNode = graph.findNode(2, "left");
        std::size_t decoyNode = graph.findNode(3, "up");
        check(sNode != RoadGraph::npos && mNode != RoadGraph::npos && dNode != RoadGraph::npos
            && decoyNode != RoadGraph::npos, "Case 1: every node in the synthetic network is findable");
        check(edgeWeight(graph, sNode, dNode) < 0.f,
            "Case 1: sanity check - S has no direct edge to D (right->left is the excluded reversal)");

        Router router;
        std::vector<std::size_t> route = router.findRoute(graph, sNode, dNode);
        check(route.size() == 2 && route[0] == mNode && route[1] == dNode,
            "Case 1: the router takes the only real path (via M), not through the costly decoy");

        float cost = totalRouteWeight(graph, sNode, route);
        float expected = edgeWeight(graph, sNode, mNode) + edgeWeight(graph, mNode, dNode);
        check(cost >= 0.f && std::abs(cost - expected) < 0.01f,
            "Case 1: the route's total weight equals the sum of its individual edge weights");
        check(cost < 200.f, "Case 1: the chosen route is cheap - nowhere near the decoy's ~5000-unit detour");

        // A*-vs-Dijkstra equivalence: an admissible heuristic must find
        // the same-cost optimal route whether or not it's used to guide
        // the search - see Router's declaration comment. A fresh Router
        // is used for the Dijkstra-mode call so neither call's cache
        // state can influence the other.
        Router dijkstraRouter;
        std::vector<std::size_t> dijkstraRoute = dijkstraRouter.findRoute(graph, sNode, dNode, /*useHeuristic=*/false);
        float dijkstraCost = totalRouteWeight(graph, sNode, dijkstraRoute);
        check(std::abs(dijkstraCost - cost) < 0.01f,
            "Case 1: A* (with heuristic) and Dijkstra (heuristic forced off) agree on the optimal cost");
    }

    // --- Case 2: a destination with no path at all ---
    {
        RoadSegment s = makeOneWay(0.f, 0.f, 100.f, 40.f, "right");
        // Same direction as 's' but far enough away, and with no other
        // road to turn through, that it's simply a second, disconnected
        // component - 'right' can reach 'right' directly in this model
        // (see RoadGraph's declaration comment: connectivity is local-
        // direction-based, not distance-based), so to build a genuinely
        // unreachable node we instead give it a direction nothing in
        // this tiny network can legally turn into.
        RoadSegment isolated = makeOneWay(1000.f, 1000.f, 100.f, 40.f, "left");

        std::vector<RoadSegment> roads = { s, isolated };
        RoadGraph graph;
        graph.build(roads);

        std::size_t sNode = graph.findNode(0, "right");
        std::size_t isolatedNode = graph.findNode(1, "left");
        Router router;
        std::vector<std::size_t> route = router.findRoute(graph, sNode, isolatedNode);
        check(route.empty(), "Case 2: an unreachable destination returns an empty route, not a crash or a wrong answer");
    }

    // --- Case 3: cache hit tracking and reset() ---
    {
        RoadSegment s = makeOneWay(0.f, 0.f, 100.f, 40.f, "right");
        RoadSegment t = makeOneWay(200.f, 0.f, 100.f, 40.f, "right");
        std::vector<RoadSegment> roads = { s, t };
        RoadGraph graph;
        graph.build(roads);
        std::size_t sNode = graph.findNode(0, "right");
        std::size_t tNode = graph.findNode(1, "right");

        Router router;
        check(router.getCacheSizeForTesting() == 0, "Case 3: a fresh Router's cache starts empty");
        std::vector<std::size_t> first = router.findRoute(graph, sNode, tNode);
        check(router.getCacheHitsForTesting() == 0, "Case 3: the first lookup for a pair is not counted as a cache hit");
        check(router.getCacheSizeForTesting() == 1, "Case 3: the first lookup populates the cache");

        std::vector<std::size_t> second = router.findRoute(graph, sNode, tNode);
        check(router.getCacheHitsForTesting() == 1, "Case 3: an identical repeat lookup is counted as a cache hit");
        check(second == first, "Case 3: a cache hit returns the identical route");

        router.reset();
        check(router.getCacheSizeForTesting() == 0 && router.getCacheHitsForTesting() == 0,
            "Case 3: reset() clears both the cache and the hit counter");
    }

    // --- Case 4: cache size is strictly capped, even under heavy, varied use ---
    {
        constexpr int kRoadCount = 50; // 50*49 = 2450 distinct ordered pairs, > the 2000-entry cap
        std::vector<RoadSegment> roads;
        for (int i = 0; i < kRoadCount; ++i)
            roads.push_back(makeOneWay(static_cast<float>(i) * 1000.f, 0.f, 100.f, 40.f, "right"));

        RoadGraph graph;
        graph.build(roads);

        std::vector<std::size_t> nodeOf(kRoadCount);
        for (int i = 0; i < kRoadCount; ++i)
            nodeOf[i] = graph.findNode(static_cast<std::size_t>(i), "right");

        Router router;
        for (int i = 0; i < kRoadCount; ++i) {
            for (int j = 0; j < kRoadCount; ++j) {
                if (i == j) continue;
                router.findRoute(graph, nodeOf[i], nodeOf[j]);
            }
        }
        check(router.getCacheSizeForTesting() <= 2000,
            "Case 4: issuing far more distinct (from, to) queries than the cap never grows the cache past it");
        check(router.getCacheSizeForTesting() > 0,
            "Case 4: the cache is still populated afterward, not left permanently empty");
    }

    if (g_failures == 0) {
        std::cout << "PASS: all Router tests passed\n";
        return 0;
    }
    std::cerr << "FAIL: " << g_failures << " Router test(s) failed\n";
    return 1;
}
