#include "RoadAwareness.h"
#include <algorithm>
#include <cmath>

namespace RoadAwareness {

namespace {

float distanceSquared(const sf::Vector2f& a, const sf::Vector2f& b) {
    float dx = a.x - b.x;
    float dy = a.y - b.y;
    return dx * dx + dy * dy;
}

bool isHorizontalDir(const std::string& d) { return d == "left" || d == "right"; }

} // namespace

int findRoadAt(const sf::Vector2f& point, const RoadNetworkContext& ctx) {
    sf::FloatRect probe(point.x - 1.f, point.y - 1.f, 2.f, 2.f);
    std::vector<const std::size_t*> nearby;
    ctx.roadTree.query(probe, nearby);
    for (const std::size_t* idxPtr : nearby) {
        std::size_t idx = *idxPtr;
        if (idx < ctx.roads.size() && ctx.roads[idx].bounds.contains(point))
            return static_cast<int>(idx);
    }
    return -1;
}

int findCrosswalkCovering(const sf::Vector2f& point, const RoadNetworkContext& ctx) {
    for (std::size_t i = 0; i < ctx.crosswalks.size(); ++i) {
        if (ctx.crosswalks[i].bounds.contains(point))
            return static_cast<int>(i);
    }
    return -1;
}

int findNearbyCrosswalkForRoad(const sf::Vector2f& from, std::size_t roadIndex,
    const RoadNetworkContext& ctx, float searchRadius)
{
    int best = -1;
    float bestDistSq = searchRadius * searchRadius;
    const sf::FloatRect& queriedRoadBounds = (roadIndex < ctx.roads.size())
        ? ctx.roads[roadIndex].bounds : sf::FloatRect();
    for (std::size_t i = 0; i < ctx.crosswalks.size(); ++i) {
        // A crosswalk at a junction physically overlaps every road meeting
        // there, even though IntersectionBuilder tags it with only one
        // "owning" roadIndex (the one it covers most fully - see its
        // coverage-based tie-break). A pedestrian whose blocked step lands
        // on one of the *other* roads at that same junction must still be
        // able to find this crosswalk, or it reads as a dead end with no
        // legal crossing even though one is right there.
        bool ownsRoad = ctx.crosswalks[i].roadIndex == roadIndex;
        bool overlapsRoad = ctx.crosswalks[i].bounds.intersects(queriedRoadBounds);
        if (!ownsRoad && !overlapsRoad)
            continue;
        const sf::FloatRect& b = ctx.crosswalks[i].bounds;
        sf::Vector2f center(b.left + b.width / 2.f, b.top + b.height / 2.f);
        float dSq = distanceSquared(from, center);
        if (dSq < bestDistSq) {
            bestDistSq = dSq;
            best = static_cast<int>(i);
        }
    }
    return best;
}

namespace {

// The crosswalk's two crossing endpoints (near/far resolved by caller).
// Crossing a horizontal road means walking vertically across it (through
// the crosswalk's top/bottom edges); crossing a vertical road means walking
// horizontally (left/right edges).
void crosswalkEndpoints(std::size_t crosswalkIndex, const RoadNetworkContext& ctx,
    sf::Vector2f& outA, sf::Vector2f& outB)
{
    const Crosswalk& cw = ctx.crosswalks[crosswalkIndex];
    const RoadSegment& road = ctx.roads[cw.roadIndex];
    const sf::FloatRect& b = cw.bounds;

    if (isHorizontalDir(road.direction)) {
        float cx = b.left + b.width / 2.f;
        outA = sf::Vector2f(cx, b.top);
        outB = sf::Vector2f(cx, b.top + b.height);
    }
    else {
        float cy = b.top + b.height / 2.f;
        outA = sf::Vector2f(b.left, cy);
        outB = sf::Vector2f(b.left + b.width, cy);
    }
}

} // namespace

sf::Vector2f nearEntryPoint(std::size_t crosswalkIndex, const RoadNetworkContext& ctx, const sf::Vector2f& from) {
    sf::Vector2f a, b;
    crosswalkEndpoints(crosswalkIndex, ctx, a, b);
    return (distanceSquared(from, a) <= distanceSquared(from, b)) ? a : b;
}

sf::Vector2f farExitPoint(std::size_t crosswalkIndex, const RoadNetworkContext& ctx, const sf::Vector2f& from) {
    sf::Vector2f a, b;
    crosswalkEndpoints(crosswalkIndex, ctx, a, b);
    return (distanceSquared(from, a) <= distanceSquared(from, b)) ? b : a;
}

int findOccupiedCrosswalkAhead(const sf::Vector2f& from, const sf::Vector2f& dir, std::size_t roadIndex,
    const RoadNetworkContext& ctx, const std::vector<bool>& occupied, float lookahead, float& outDistance)
{
    int best = -1;
    float bestDist = lookahead;
    const sf::FloatRect& queriedRoadBounds = (roadIndex < ctx.roads.size())
        ? ctx.roads[roadIndex].bounds : sf::FloatRect();

    for (std::size_t i = 0; i < ctx.crosswalks.size() && i < occupied.size(); ++i) {
        if (!occupied[i])
            continue;

        const Crosswalk& cw = ctx.crosswalks[i];
        bool ownsRoad = cw.roadIndex == roadIndex;
        bool overlapsRoad = cw.bounds.intersects(queriedRoadBounds);
        if (!ownsRoad && !overlapsRoad)
            continue;

        sf::Vector2f center(cw.bounds.left + cw.bounds.width / 2.f, cw.bounds.top + cw.bounds.height / 2.f);
        sf::Vector2f toCenter = center - from;
        float alongDist = toCenter.x * dir.x + toCenter.y * dir.y; // projection onto travel direction
        if (alongDist <= 0.f)
            continue; // behind the vehicle, or already overlapping its own position - not something to brake for

        // Approximate the crosswalk's half-extent along the travel axis, so
        // 'outDistance' reflects distance-to-near-edge rather than
        // distance-to-center - a vehicle should start braking as it nears
        // the crosswalk's edge, not have a hundred-pixel-wide crosswalk's
        // center arbitrarily eat into its stopping distance.
        float halfExtentAlongDir = (std::abs(dir.x) > std::abs(dir.y))
            ? cw.bounds.width / 2.f : cw.bounds.height / 2.f;
        float distToNearEdge = std::max(0.f, alongDist - halfExtentAlongDir);

        if (distToNearEdge <= bestDist) {
            bestDist = distToNearEdge;
            best = static_cast<int>(i);
        }
    }

    outDistance = bestDist;
    return best;
}

int findControlledIntersectionAhead(const sf::Vector2f& from, const sf::Vector2f& dir, std::size_t roadIndex,
    const std::vector<Intersection>& intersections, const std::vector<bool>& controlled,
    float lookahead, float& outDistance)
{
    int best = -1;
    float bestDist = lookahead;

    for (std::size_t i = 0; i < intersections.size() && i < controlled.size(); ++i) {
        if (!controlled[i])
            continue;

        const Intersection& inter = intersections[i];
        bool approaches = false;
        for (std::size_t r : inter.approachRoadIndices) {
            if (r == roadIndex) { approaches = true; break; }
        }
        if (!approaches)
            continue;

        sf::Vector2f toCenter = inter.center - from;
        float alongDist = toCenter.x * dir.x + toCenter.y * dir.y;
        if (alongDist <= 0.f)
            continue; // behind the vehicle - not something to brake for

        float halfExtentAlongDir = (std::abs(dir.x) > std::abs(dir.y))
            ? inter.bounds.width / 2.f : inter.bounds.height / 2.f;
        float distToNearEdge = std::max(0.f, alongDist - halfExtentAlongDir);

        if (distToNearEdge <= bestDist) {
            bestDist = distToNearEdge;
            best = static_cast<int>(i);
        }
    }

    outDistance = bestDist;
    return best;
}

bool isLegalStraight(const std::string& from, const std::string& to) {
    return from == to;
}

bool isLegalLeftTurn(const std::string& from, const std::string& to) {
    return (from == "up" && to == "left") ||
        (from == "left" && to == "down") ||
        (from == "down" && to == "right") ||
        (from == "right" && to == "up");
}

bool isLegalRightTurn(const std::string& from, const std::string& to) {
    return (from == "up" && to == "right") ||
        (from == "right" && to == "down") ||
        (from == "down" && to == "left") ||
        (from == "left" && to == "up");
}

bool isLegalTurn(const std::string& from, const std::string& to) {
    return isLegalStraight(from, to) || isLegalLeftTurn(from, to) || isLegalRightTurn(from, to);
}

std::string actualLaneDirection(const RoadSegment& road, int laneIndex) {
    if (!road.is2D)
        return road.direction;
    int half = road.lanes / 2;
    if (half > 0 && laneIndex < half) {
        if (road.direction == "right") return "left";
        if (road.direction == "left") return "right";
        if (road.direction == "up") return "down";
        if (road.direction == "down") return "up";
    }
    return road.direction;
}

bool isPathDriveable(const RoadSegment& road, const sf::Vector2f& from, const std::string& direction, float length) {
    constexpr int steps = 10;
    sf::Vector2f dirVec;
    if (direction == "right")      dirVec = { 1.f, 0.f };
    else if (direction == "left")  dirVec = { -1.f, 0.f };
    else if (direction == "up")    dirVec = { 0.f, -1.f };
    else if (direction == "down")  dirVec = { 0.f, 1.f };
    else return false;

    for (int i = 2; i <= steps; ++i) {
        sf::Vector2f point = from + dirVec * (length * (float(i) / steps));
        if (!road.bounds.contains(point))
            return false;
    }
    return true;
}

sf::Vector2f directionOutOfRoad(const sf::Vector2f& point, std::size_t roadIndex, const RoadNetworkContext& ctx) {
    const sf::FloatRect& b = ctx.roads[roadIndex].bounds;
    float distLeft = point.x - b.left;
    float distRight = (b.left + b.width) - point.x;
    float distTop = point.y - b.top;
    float distBottom = (b.top + b.height) - point.y;

    float m = std::min(std::min(distLeft, distRight), std::min(distTop, distBottom));
    if (m == distLeft)   return sf::Vector2f(-1.f, 0.f);
    if (m == distRight)  return sf::Vector2f(1.f, 0.f);
    if (m == distTop)    return sf::Vector2f(0.f, -1.f);
    return sf::Vector2f(0.f, 1.f);
}

} // namespace RoadAwareness
