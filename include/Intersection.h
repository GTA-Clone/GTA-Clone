#pragma once
#include <SFML/Graphics.hpp>
#include <cstddef>
#include <vector>

// A road junction, derived automatically from overlapping/adjoining
// perpendicular RoadSegments (see IntersectionBuilder) - never hand-authored
// in Tiled. Stores indices into GameManager::roads/crosswalks rather than
// pointers so it stays valid for exactly as long as those vectors do, with
// no risk of dangling across a world reset (see GameManager::resetWorldState()).
struct Intersection {
    int id = -1;
    sf::Vector2f center;
    sf::FloatRect bounds;                          // debug-overlay / future hit-testing box around center
    std::vector<std::size_t> approachRoadIndices;   // indices into GameManager::roads
    std::vector<std::size_t> crosswalkIndices;      // indices into GameManager::crosswalks
};
