#pragma once
#include <SFML/Graphics.hpp>
#include <cstddef>

// A pedestrian crossing, authored as a rectangle in Tiled's "crosswalks"
// object layer (see GameManager::loadCollisionRectsFromJSON). roadIndex and
// intersectionIndex are indices into GameManager::roads/intersections, not
// pointers, for the same reset-safety reason as Intersection.
struct Crosswalk {
    sf::FloatRect bounds;
    std::size_t roadIndex = 0;     // the road it crosses (required - validated at build time)
    int intersectionIndex = -1;    // nearest intersection, or -1 if a mid-block crossing
};
