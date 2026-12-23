#pragma once
#include "RoadSegment.h"
#include <SFML/Graphics.hpp>
#include <vector>
#include <string>
#include <unordered_map>
#include <cstddef>

// Phase 5 (intelligent vehicle routing): a directed road-network graph,
// built once per world reset from the real road list - same "derive once,
// consult many times" lifecycle as Intersection/TrafficLightController
// data, and, like those, pure logic/geometry with no entity-specific
// state, so it's safe to share by const-reference across every vehicle's
// route queries.
//
// A node is not just a RoadSegment index - it's a *directed* road segment:
// (roadIndex, direction). This matters because of RoadSegment::is2D: a
// two-way segment carries two lane-groups traveling in *opposite*
// directions (see RoadAwareness::actualLaneDirection), each with an
// entirely different, disjoint set of legal onward turns - so it produces
// two independent nodes sharing the same geometry. A one-way segment (or
// a two-way one with fewer than 2 lanes, so no actual reverse half)
// produces exactly one node.
//
// An edge A -> B exists when a vehicle traveling on A can legally
// (RoadAwareness::isLegalTurn - straight, left, or right; never a
// 180-degree reversal, which stays the existing in-place same-road
// maneuver, not a graph transition) and physically
// (RoadAwareness::isPathDriveable, same check CarManager's own
// turn-selection already performs) continue onto B. Both predicates are
// the exact ones CarManager uses for its own ad hoc turn selection -
// shared, not duplicated, so the two can never drift apart. Lane
// selection within a chosen next road is left to the caller (CarManager
// still picks a specific lane at execution time, same as before Phase 5)
// - this graph operates at the directed-road-segment granularity the rest
// of the AI already uses; no per-lane turn restrictions exist anywhere in
// this codebase, including here.
class RoadGraph {
public:
    struct Node {
        std::size_t roadIndex;
        std::string direction;
        sf::Vector2f exitPoint; // this node's representative lane's far edge - used for edge weights and as the A* heuristic's position
    };

    struct Edge {
        std::size_t toNode;
        float weight;
    };

    static constexpr std::size_t npos = static_cast<std::size_t>(-1);

    // (Re)builds the entire graph from 'roads', discarding any previous
    // state - call on every world reset, same as IntersectionBuilder's
    // equivalent rebuild.
    void build(const std::vector<RoadSegment>& roads);

    std::size_t nodeCount() const { return nodes.size(); }
    const Node& node(std::size_t index) const { return nodes[index]; }
    const std::vector<Edge>& edgesFrom(std::size_t nodeIndex) const { return adjacency[nodeIndex]; }

    // npos if (roadIndex, direction) has no corresponding node - e.g. a
    // one-way road queried with its illegal reverse direction.
    std::size_t findNode(std::size_t roadIndex, const std::string& direction) const;

private:
    std::vector<Node> nodes;
    std::vector<std::vector<Edge>> adjacency;
    // Keyed by "<roadIndex>|<direction>" - built once alongside 'nodes',
    // looked up occasionally (once per vehicle route decision, never per
    // frame), so a simple string key is plenty fast enough and keeps the
    // lookup trivially correct rather than hand-rolling a packed integer
    // key's bit layout.
    std::unordered_map<std::string, std::size_t> nodeLookup;

    // How far past a candidate next road's entry point to walk when
    // confirming it's actually driveable there - same constant and
    // reasoning as the one already inline in CarManager's turnFound logic
    // (kept as a named constant here since this is the one other place
    // that needs it).
    static constexpr float kEdgeDriveableCheckDistance = 50.f;
};
