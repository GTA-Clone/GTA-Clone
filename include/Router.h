#pragma once
#include "RoadGraph.h"
#include <vector>
#include <unordered_map>
#include <utility>
#include <cstddef>

// Phase 5 (intelligent vehicle routing): pathfinding over a RoadGraph.
//
// A* with an admissible, straight-line-distance-to-destination
// heuristic. RoadGraph's edge weights are themselves straight-line
// distances between successive lane-edge points, so the true remaining
// cost along any sequence of such edges can only be >= the straight-line
// distance between its endpoints (triangle inequality) - meaning the
// heuristic never overestimates the true remaining cost, which is
// exactly the admissibility condition A* needs to guarantee an optimal
// route. That same fact also makes this mathematically identical to
// plain Dijkstra with the heuristic forced to zero - so there is
// deliberately only one search implementation here to keep correct, not
// two that could quietly drift apart. 'useHeuristic' exists only so
// RouterTests.cpp can run both modes on the same graph and confirm they
// agree on cost; every real caller leaves it at its default (true).
//
// Owns a small route cache, keyed by (fromNode, toNode) - cleared
// wholesale by reset(), which must be called alongside RoadGraph::build()
// on every world reset (a cached route from a previous world's graph is
// meaningless once that graph is gone). Capped at kMaxCacheEntries so a
// long session touching many distinct (from, to) pairs can't grow this
// without bound; once the cap is hit the whole cache is cleared rather
// than evicting one entry at a time (LRU) - routes are cheap enough to
// recompute that this is a fine trade for simplicity, and it still keeps
// memory strictly bounded, which is the actual requirement.
class Router {
public:
    static constexpr std::size_t npos = RoadGraph::npos;

    // Empty result = unreachable (including fromNode/toNode == npos).
    std::vector<std::size_t> findRoute(const RoadGraph& graph, std::size_t fromNode, std::size_t toNode,
        bool useHeuristic = true);

    // Clears the cache. Call on every world reset.
    void reset();

    std::size_t getCacheSizeForTesting() const { return cache.size(); }
    std::size_t getCacheHitsForTesting() const { return cacheHits; }

private:
    static constexpr std::size_t kMaxCacheEntries = 2000;
    using NodePair = std::pair<std::size_t, std::size_t>;
    struct PairHash {
        std::size_t operator()(const NodePair& p) const noexcept {
            return std::hash<std::size_t>()(p.first) ^ (std::hash<std::size_t>()(p.second) << 1);
        }
    };

    std::unordered_map<NodePair, std::vector<std::size_t>, PairHash> cache;
    std::size_t cacheHits = 0;

    std::vector<std::size_t> computeRoute(const RoadGraph& graph, std::size_t fromNode, std::size_t toNode,
        bool useHeuristic) const;
};
