#pragma once
#include "Intersection.h"
#include "IntersectionManager.h"
#include <vector>

// Bundles the data CarManager needs to reason about intersection
// occupancy/right-of-way into one reference, the same way
// TrafficLightContext bundles traffic-light data - kept as its own
// struct (rather than added as new fields on RoadNetworkContext or
// TrafficLightContext) so Phase 4 introduces zero changes to any
// existing RoadNetworkContext{...}/TrafficLightContext{...} call site.
//
// 'manager' is a non-const reference (unlike TrafficLightContext's
// controllers map): occupancy/queue state is mutated every frame as
// vehicles are recorded as occupants or granted/denied entry, whereas
// TrafficLightController's own phase advances separately, once per
// frame, before CarManager runs at all.
struct IntersectionManagementContext {
    const std::vector<Intersection>& intersections;
    // Indexed the same as 'intersections' - true means "manage occupancy/
    // right-of-way here". GameManager currently enables this for every
    // real intersection (unlike traffic lights, deliberately scoped to a
    // small number - see buildTrafficLights()'s declaration comment),
    // since fair queueing matters most precisely at the ~327 intersections
    // that have no light to arbitrate right-of-way at all. Kept as an
    // explicit per-intersection flag (rather than assuming "all of them")
    // so scope can be dialed back later with zero further plumbing
    // changes, the same way intersectionHasTrafficLight already works.
    const std::vector<bool>& managed;
    IntersectionManager& manager;
};
