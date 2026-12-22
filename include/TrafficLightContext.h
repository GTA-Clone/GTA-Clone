#pragma once
#include "Intersection.h"
#include "TrafficLightController.h"
#include <vector>
#include <unordered_map>
#include <cstddef>

// Bundles the traffic-light data CarManager needs to reason about
// red/yellow/green at a controlled intersection into one reference, the
// same way RoadNetworkContext bundles roads/crosswalks/roadTree for
// Phase 1/2 - kept as its own struct (rather than added as new fields on
// RoadNetworkContext) so Phase 3 introduces zero changes to every existing
// RoadNetworkContext{...} call site.
//
// 'controlled' is indexed the same as 'intersections' (see
// Crosswalk/Intersection's own index-based-safety convention) - true means
// "has an active TrafficLightController", used so callers can cheaply skip
// uncontrolled intersections without a map lookup. 'controllers' holds one
// entry per controlled intersection, keyed by its index into
// 'intersections'.
struct TrafficLightContext {
    const std::vector<Intersection>& intersections;
    const std::vector<bool>& controlled;
    const std::unordered_map<std::size_t, TrafficLightController>& controllers;
};
