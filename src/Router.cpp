#include "Router.h"
#include <queue>
#include <cmath>
#include <limits>
#include <algorithm>

namespace {

float distance(const sf::Vector2f& a, const sf::Vector2f& b) {
    float dx = a.x - b.x;
    float dy = a.y - b.y;
    return std::sqrt(dx * dx + dy * dy);
}

struct QueueEntry {
    float fScore;
    std::size_t node;
};

struct QueueEntryGreater {
    bool operator()(const QueueEntry& a, const QueueEntry& b) const {
        return a.fScore > b.fScore; // min-heap: smallest fScore first
    }
};

} // namespace

std::vector<std::size_t> Router::findRoute(const RoadGraph& graph, std::size_t fromNode, std::size_t toNode,
    bool useHeuristic)
{
    if (fromNode == RoadGraph::npos || toNode == RoadGraph::npos)
        return {};
    if (fromNode == toNode)
        return {};

    // Only the real (A*) path is cached - the Dijkstra-equivalence mode
    // exists purely for RouterTests.cpp to independently recompute and
    // compare, so caching it would only risk masking a real divergence
    // between the two modes behind a stale cached A* answer.
    if (useHeuristic) {
        NodePair key{ fromNode, toNode };
        auto it = cache.find(key);
        if (it != cache.end()) {
            ++cacheHits;
            return it->second;
        }
    }

    std::vector<std::size_t> route = computeRoute(graph, fromNode, toNode, useHeuristic);

    if (useHeuristic && !route.empty()) {
        if (cache.size() >= kMaxCacheEntries)
            cache.clear();
        cache.emplace(NodePair{ fromNode, toNode }, route);
    }
    return route;
}

std::vector<std::size_t> Router::computeRoute(const RoadGraph& graph, std::size_t fromNode, std::size_t toNode,
    bool useHeuristic) const
{
    const std::size_t n = graph.nodeCount();
    constexpr float kInf = std::numeric_limits<float>::infinity();
    std::vector<float> gScore(n, kInf);
    std::vector<std::size_t> cameFrom(n, RoadGraph::npos);
    std::vector<bool> closed(n, false);

    const sf::Vector2f destPos = graph.node(toNode).exitPoint;
    auto heuristic = [&](std::size_t node) {
        return useHeuristic ? distance(graph.node(node).exitPoint, destPos) : 0.f;
    };

    std::priority_queue<QueueEntry, std::vector<QueueEntry>, QueueEntryGreater> open;
    gScore[fromNode] = 0.f;
    open.push(QueueEntry{ heuristic(fromNode), fromNode });

    while (!open.empty()) {
        std::size_t current = open.top().node;
        open.pop();

        if (closed[current])
            continue; // stale queue entry superseded by a better one already processed
        closed[current] = true;

        if (current == toNode)
            break;

        for (const RoadGraph::Edge& edge : graph.edgesFrom(current)) {
            if (closed[edge.toNode])
                continue;
            float tentativeG = gScore[current] + edge.weight;
            if (tentativeG < gScore[edge.toNode]) {
                gScore[edge.toNode] = tentativeG;
                cameFrom[edge.toNode] = current;
                open.push(QueueEntry{ tentativeG + heuristic(edge.toNode), edge.toNode });
            }
        }
    }

    if (!closed[toNode] || gScore[toNode] == kInf)
        return {}; // unreachable

    std::vector<std::size_t> route;
    for (std::size_t at = toNode; at != RoadGraph::npos; at = cameFrom[at]) {
        route.push_back(at);
        if (at == fromNode)
            break;
    }
    std::reverse(route.begin(), route.end());
    // route.front() is always fromNode itself; callers only care about
    // the nodes still ahead of the vehicle (fromNode is where it already
    // is), so drop it.
    if (!route.empty())
        route.erase(route.begin());
    return route;
}

void Router::reset() {
    cache.clear();
    cacheHits = 0;
}
