#pragma once
#include "RoadGraph.h"
#include "Router.h"

// Phase 5 (intelligent vehicle routing): bundles the data CarManager
// needs for destination-based navigation into one reference, the same
// way IntersectionManagementContext/TrafficLightContext bundle their own
// phases' data - kept as its own struct (rather than added to either of
// those) so Phase 5 introduces zero changes to any existing
// RoadNetworkContext{...}/TrafficLightContext{...}/
// IntersectionManagementContext{...} call site.
//
// 'router' is a non-const reference (unlike TrafficLightContext's
// controllers map, but like IntersectionManager's): its route cache is
// mutated every time a vehicle's route is computed or served from cache.
// 'graph' is built once per world reset and never mutated afterward.
struct RoutingContext {
    const RoadGraph& graph;
    Router& router;
};
