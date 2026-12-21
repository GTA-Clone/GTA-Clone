#pragma once
#include "RoadSegment.h"
#include "Crosswalk.h"
#include "QuadTree.h"
#include <vector>
#include <cstddef>

// Bundles the road-network data pedestrians (Phase 1) and, eventually,
// vehicles (Phase 2+) need to reason about crosswalks/roads into one
// reference to pass down the update() call chain, instead of a growing
// parameter list at every call site.
//
// roadTree stores indices into 'roads' (not RoadSegment copies and not
// pointers into 'roads'), because QuadTree<T> keeps its own internal copies
// of whatever is inserted - a QuadTree<RoadSegment> would hand back
// pointers into the tree's own storage, not into GameManager::roads, which
// would make Crosswalk::roadIndex (an index into GameManager::roads)
// impossible to compare against. Indexing through 'roads' keeps everything
// consistent with the index-based reference-safety approach already used
// for Intersection/Crosswalk.
struct RoadNetworkContext {
    const std::vector<RoadSegment>& roads;
    const std::vector<Crosswalk>& crosswalks;
    const QuadTree<std::size_t>& roadTree;
};
