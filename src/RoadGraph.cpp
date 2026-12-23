#include "RoadGraph.h"
#include "RoadAwareness.h"
#include <cmath>

namespace {

float distance(const sf::Vector2f& a, const sf::Vector2f& b) {
    float dx = a.x - b.x;
    float dy = a.y - b.y;
    return std::sqrt(dx * dx + dy * dy);
}

std::string nodeKey(std::size_t roadIndex, const std::string& direction) {
    return std::to_string(roadIndex) + "|" + direction;
}

} // namespace

void RoadGraph::build(const std::vector<RoadSegment>& roads) {
    nodes.clear();
    adjacency.clear();
    nodeLookup.clear();

    // One pass to create every node (and its representative lane) up
    // front, before any edges are considered - an edge's destination
    // node must already exist by the time we look for it.
    for (std::size_t roadIndex = 0; roadIndex < roads.size(); ++roadIndex) {
        const RoadSegment& road = roads[roadIndex];
        int half = road.is2D ? road.lanes / 2 : 0;

        if (half > 0) {
            // Reverse half: lanes [0, half) - see RoadAwareness::actualLaneDirection.
            std::string reverseDir = RoadAwareness::actualLaneDirection(road, 0);
            Node reverseNode{ roadIndex, reverseDir, road.getLaneEdge(0, false) };
            nodeLookup[nodeKey(roadIndex, reverseDir)] = nodes.size();
            nodes.push_back(reverseNode);

            // Forward half: lanes [half, lanes) - always road.direction.
            Node forwardNode{ roadIndex, road.direction, road.getLaneEdge(half, false) };
            nodeLookup[nodeKey(roadIndex, road.direction)] = nodes.size();
            nodes.push_back(forwardNode);
        }
        else {
            Node onlyNode{ roadIndex, road.direction, road.getLaneEdge(0, false) };
            nodeLookup[nodeKey(roadIndex, road.direction)] = nodes.size();
            nodes.push_back(onlyNode);
        }
    }

    adjacency.assign(nodes.size(), {});

    // Second pass: every node to every *other road's* node(s) - an edge
    // never targets a different direction-node of the *same* road (that
    // would be the 180-degree reversal this graph deliberately doesn't
    // model - see this class's declaration comment).
    for (std::size_t fromIdx = 0; fromIdx < nodes.size(); ++fromIdx) {
        const Node& from = nodes[fromIdx];
        for (std::size_t toIdx = 0; toIdx < nodes.size(); ++toIdx) {
            if (toIdx == fromIdx)
                continue;
            const Node& to = nodes[toIdx];
            if (to.roadIndex == from.roadIndex)
                continue;
            if (!RoadAwareness::isLegalTurn(from.direction, to.direction))
                continue;

            const RoadSegment& toRoad = roads[to.roadIndex];
            // Representative lane for 'to': the same one used to compute
            // its exitPoint when it was created above (lane 0 for a
            // one-way/reverse-half node, 'half' for a forward-half node
            // of a two-way road) - re-derived here since Node doesn't
            // store it separately.
            int toHalf = toRoad.is2D ? toRoad.lanes / 2 : 0;
            int toLane = (toHalf > 0 && to.direction == toRoad.direction) ? toHalf : 0;

            sf::Vector2f startEdge = toRoad.getLaneEdge(toLane, true);
            sf::Vector2f endEdge = toRoad.getLaneEdge(toLane, false);
            bool entryAtStart = distance(from.exitPoint, startEdge) < distance(from.exitPoint, endEdge);
            sf::Vector2f toEdge = toRoad.getLaneEdge(toLane, entryAtStart);

            if (!RoadAwareness::isPathDriveable(toRoad, toEdge, to.direction, kEdgeDriveableCheckDistance))
                continue;

            adjacency[fromIdx].push_back(Edge{ toIdx, distance(from.exitPoint, toEdge) });
        }
    }
}

std::size_t RoadGraph::findNode(std::size_t roadIndex, const std::string& direction) const {
    auto it = nodeLookup.find(nodeKey(roadIndex, direction));
    return (it != nodeLookup.end()) ? it->second : npos;
}
