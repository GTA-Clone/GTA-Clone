#include "IntersectionBuilder.h"
#include <algorithm>
#include <cmath>

namespace {

bool isHorizontalDir(const std::string& d) { return d == "left" || d == "right"; }
bool isVerticalDir(const std::string& d) { return d == "up" || d == "down"; }

sf::FloatRect expandRect(const sf::FloatRect& r, float margin) {
    return sf::FloatRect(r.left - margin, r.top - margin, r.width + 2.f * margin, r.height + 2.f * margin);
}

float distance(const sf::Vector2f& a, const sf::Vector2f& b) {
    float dx = a.x - b.x;
    float dy = a.y - b.y;
    return std::sqrt(dx * dx + dy * dy);
}

struct Candidate {
    std::size_t a;
    std::size_t b;
    sf::Vector2f center;
};

void addApproach(Intersection& inter, std::size_t idx) {
    if (std::find(inter.approachRoadIndices.begin(), inter.approachRoadIndices.end(), idx)
        == inter.approachRoadIndices.end()) {
        inter.approachRoadIndices.push_back(idx);
    }
}

} // namespace

IntersectionBuilder::Result IntersectionBuilder::build(
    const std::vector<RoadSegment>& roads,
    const std::vector<sf::FloatRect>& crosswalkRects,
    float mergeDistance,
    float junctionMargin)
{
    Result result;

    // --- Phase A: find perpendicular road pairs that cross or adjoin ---
    std::vector<Candidate> candidates;

    for (std::size_t i = 0; i < roads.size(); ++i) {
        const bool iHoriz = isHorizontalDir(roads[i].direction);
        const bool iVert = isVerticalDir(roads[i].direction);
        if (!iHoriz && !iVert)
            continue; // unrecognized direction string - skip defensively

        for (std::size_t j = i + 1; j < roads.size(); ++j) {
            const bool jHoriz = isHorizontalDir(roads[j].direction);
            const bool jVert = isVerticalDir(roads[j].direction);
            if (!jHoriz && !jVert)
                continue;

            // Same axis (both horizontal or both vertical) is never a real
            // junction: it's either the same street split across multiple
            // Tiled objects, or parallel same-direction carriageways.
            if (iHoriz == jHoriz)
                continue;

            const sf::FloatRect& ra = roads[i].bounds;
            const sf::FloatRect& rb = roads[j].bounds;

            sf::FloatRect overlap;
            bool found = ra.intersects(rb, overlap);
            if (!found) {
                // Not overlapping outright - check near-adjacency so
                // T-junctions (roads drawn to meet rather than overlap)
                // are still detected.
                sf::FloatRect ea = expandRect(ra, junctionMargin);
                sf::FloatRect eb = expandRect(rb, junctionMargin);
                if (!ea.intersects(eb, overlap))
                    continue;
            }

            sf::Vector2f center(overlap.left + overlap.width / 2.f, overlap.top + overlap.height / 2.f);
            candidates.push_back({ i, j, center });
        }
    }

    // --- Phase B: cluster candidates into intersections (dedup) ---
    // More than two roads meeting at one physical junction surfaces as
    // several pairwise candidates with near-identical centers; merge them
    // into a single Intersection instead of creating duplicates.
    for (const auto& cand : candidates) {
        Intersection* match = nullptr;
        for (auto& existing : result.intersections) {
            if (distance(existing.center, cand.center) <= mergeDistance) {
                match = &existing;
                break;
            }
        }

        if (match) {
            addApproach(*match, cand.a);
            addApproach(*match, cand.b);
        }
        else {
            Intersection inter;
            inter.id = static_cast<int>(result.intersections.size());
            inter.center = cand.center;
            addApproach(inter, cand.a);
            addApproach(inter, cand.b);
            result.intersections.push_back(std::move(inter));
        }
    }

    // Fixed-size debug/hit-test box around each junction's center. Using the
    // full extent of the (often very long) approach roads would make the
    // box cover most of the map, which isn't useful for an "intersection
    // boundary" - a modest box around the actual crossing point is.
    constexpr float kBoundsHalfSize = 40.f;
    for (auto& inter : result.intersections) {
        inter.bounds = sf::FloatRect(
            inter.center.x - kBoundsHalfSize,
            inter.center.y - kBoundsHalfSize,
            kBoundsHalfSize * 2.f,
            kBoundsHalfSize * 2.f);
    }

    // --- Phase C: validate and associate crosswalks ---
    for (const auto& rect : crosswalkRects) {
        std::size_t bestRoad = 0;
        float bestCoverage = 0.f;
        float bestArea = 0.f;
        bool any = false;

        for (std::size_t i = 0; i < roads.size(); ++i) {
            sf::FloatRect overlap;
            if (!rect.intersects(roads[i].bounds, overlap))
                continue;

            // Prefer the road whose cross-section (the dimension
            // perpendicular to its direction of travel) the crosswalk
            // covers most fully, over raw overlap area. A crosswalk placed
            // right at a junction can overlap two different roads by
            // similar absolute area, but only one of them is the road it's
            // actually meant to let pedestrians cross - that's the one
            // whose full width the crosswalk spans, not necessarily the one
            // with the larger raw intersection area.
            float coverage = isVerticalDir(roads[i].direction)
                ? overlap.width / roads[i].bounds.width
                : overlap.height / roads[i].bounds.height;
            float area = overlap.width * overlap.height;

            if (coverage > bestCoverage || (coverage == bestCoverage && area > bestArea)) {
                bestCoverage = coverage;
                bestArea = area;
                bestRoad = i;
                any = true;
            }
        }

        if (!any) {
            // Not on any road - invalid placement, excluded from gameplay
            // use but reported so it can be diagnosed/fixed in Tiled.
            result.invalidCrosswalks.push_back(rect);
            continue;
        }

        Crosswalk cw;
        cw.bounds = rect;
        cw.roadIndex = bestRoad;
        cw.intersectionIndex = -1;

        sf::Vector2f cwCenter(rect.left + rect.width / 2.f, rect.top + rect.height / 2.f);
        float bestDist = mergeDistance * 2.f; // beyond this, treat as a mid-block crossing
        for (std::size_t k = 0; k < result.intersections.size(); ++k) {
            float d = distance(result.intersections[k].center, cwCenter);
            if (d < bestDist) {
                bestDist = d;
                cw.intersectionIndex = static_cast<int>(k);
            }
        }

        if (cw.intersectionIndex >= 0) {
            result.intersections[static_cast<std::size_t>(cw.intersectionIndex)]
                .crosswalkIndices.push_back(result.crosswalks.size());
        }

        result.crosswalks.push_back(cw);
    }

    return result;
}
