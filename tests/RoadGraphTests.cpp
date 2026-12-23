// Unit tests for RoadGraph - pure geometry/logic, no SFML window or
// GameManager required. Builds small, hand-placed synthetic road
// networks and checks the exact edges RoadGraph::build() should (and
// should not) produce, independent of the real map.

#include "RoadGraph.h"
#include <iostream>
#include <string>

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

bool hasEdgeTo(const RoadGraph& graph, std::size_t fromNode, std::size_t toNode) {
    for (const auto& e : graph.edgesFrom(fromNode)) {
        if (e.toNode == toNode)
            return true;
    }
    return false;
}

} // namespace

int main() {
    // road0: one-way "right", (0,0)-(200,40). Exit point (lane 0, far
    // edge) sits at (200, 20).
    RoadSegment road0 = makeOneWay(0.f, 0.f, 200.f, 40.f, "right");
    // road1: straight continuation of road0.
    RoadSegment road1 = makeOneWay(200.f, 0.f, 200.f, 40.f, "right");
    // road2: at the same corner as road1, turning "down" - a legal right
    // turn from "right" (see RoadAwareness::isLegalRightTurn).
    RoadSegment road2 = makeOneWay(200.f, 0.f, 40.f, 200.f, "down");
    // road3: at the same corner, but "left" - a 180-degree reversal
    // relative to road0's "right", which must never get an edge (see
    // RoadGraph's declaration comment on why reversals aren't modeled).
    RoadSegment road3 = makeOneWay(200.f, 0.f, 40.f, 200.f, "left");
    // road4: direction-legal from road0 ("down" is a legal right turn),
    // but geometrically disconnected (far away, and too short along its
    // own direction to be driveable from any reasonable entry point) -
    // must not get an edge despite the direction being legal.
    RoadSegment road4 = makeOneWay(5000.f, 5000.f, 40.f, 10.f, "down");

    std::vector<RoadSegment> roads = { road0, road1, road2, road3, road4 };

    RoadGraph graph;
    graph.build(roads);

    check(graph.nodeCount() == 5, "Case 1: one node per one-way road - 5 roads produce 5 nodes");

    std::size_t n0 = graph.findNode(0, "right");
    std::size_t n1 = graph.findNode(1, "right");
    std::size_t n2 = graph.findNode(2, "down");
    std::size_t n3 = graph.findNode(3, "left");
    std::size_t n4 = graph.findNode(4, "down");
    check(n0 != RoadGraph::npos && n1 != RoadGraph::npos && n2 != RoadGraph::npos
        && n3 != RoadGraph::npos && n4 != RoadGraph::npos, "Case 1: every node is findable by (roadIndex, direction)");

    check(graph.findNode(0, "left") == RoadGraph::npos,
        "Case 1: a one-way road has no node for its illegal reverse direction");

    check(hasEdgeTo(graph, n0, n1), "Case 2: a legal, geometrically adjoining straight continuation gets an edge");

    check(hasEdgeTo(graph, n0, n2), "Case 3: a legal, geometrically adjoining right turn gets an edge");
    for (const auto& e : graph.edgesFrom(n0)) {
        if (e.toNode == n2) {
            check(e.weight > 0.f, "Case 3: the right-turn edge has a positive weight");
            break;
        }
    }

    check(!hasEdgeTo(graph, n0, n3),
        "Case 4: a 180-degree reversal (road0 'right' -> road3 'left' at the same corner) never gets an edge");

    check(!hasEdgeTo(graph, n0, n4),
        "Case 5: a direction-legal but geometrically disconnected road gets no edge");

    // Two-way road: produces two nodes with opposite directions, and
    // the pair never has an edge between them (that *is* the reversal
    // this graph deliberately excludes - see RoadGraph's declaration
    // comment).
    RoadSegment twoWay;
    twoWay.bounds = sf::FloatRect(1000.f, 1000.f, 40.f, 200.f);
    twoWay.direction = "up";
    twoWay.lanes = 2;
    twoWay.is2D = true;
    std::vector<RoadSegment> twoWayRoads = { twoWay };
    RoadGraph twoWayGraph;
    twoWayGraph.build(twoWayRoads);

    check(twoWayGraph.nodeCount() == 2, "Case 6: a two-way road with 2 lanes produces exactly 2 nodes");
    std::size_t upNode = twoWayGraph.findNode(0, "up");
    std::size_t downNode = twoWayGraph.findNode(0, "down");
    check(upNode != RoadGraph::npos && downNode != RoadGraph::npos && upNode != downNode,
        "Case 6: both the nominal and reverse directions are findable, as distinct nodes");
    check(twoWayGraph.edgesFrom(upNode).empty() && twoWayGraph.edgesFrom(downNode).empty(),
        "Case 6: a lone two-way road's two direction-nodes have no edge to each other or anywhere else");

    // is2D with fewer than 2 lanes: no actual reverse half exists, so
    // this must behave like a one-way road (a single node).
    RoadSegment twoWaySingleLane;
    twoWaySingleLane.bounds = sf::FloatRect(2000.f, 2000.f, 40.f, 200.f);
    twoWaySingleLane.direction = "up";
    twoWaySingleLane.lanes = 1;
    twoWaySingleLane.is2D = true;
    std::vector<RoadSegment> singleLaneRoads = { twoWaySingleLane };
    RoadGraph singleLaneGraph;
    singleLaneGraph.build(singleLaneRoads);
    check(singleLaneGraph.nodeCount() == 1,
        "Case 7: is2D with only 1 lane has no reverse half - produces a single node, like a one-way road");

    if (g_failures == 0) {
        std::cout << "PASS: all RoadGraph tests passed\n";
        return 0;
    }
    std::cerr << "FAIL: " << g_failures << " RoadGraph test(s) failed\n";
    return 1;
}
