#pragma once
#include "Pedestrian.h"
#include "RoadNetworkContext.h"
#include <vector>
#include <memory>
#include "QuadTree.h"
#include "CollisionUtils.h"
#include <algorithm>

class PedestrianManager {
public:
    PedestrianManager() = default;

    void spawnPedestrian(const sf::Vector2f& pos);
    void spawnMultiple(int count, const std::vector<std::vector<sf::Vector2f>>& blockedPolygons, int mapWidth, int mapHeight);
    void update(float dt, const std::vector<std::vector<sf::Vector2f>>& blockedPolygons);

    // Road-aware update used once GameManager has a RoadNetworkContext
    // available (i.e. once buildIntersections() has run). Added as an
    // overload rather than changing the signature above so any other
    // caller of the two-param update() keeps working unchanged.
    void update(float dt, const std::vector<std::vector<sf::Vector2f>>& blockedPolygons,
        const RoadNetworkContext& roadContext);

    void draw(sf::RenderTarget& target) const;
    const std::vector<std::unique_ptr<Pedestrian>>& getPedestrians() const;

private:
    std::vector<std::unique_ptr<Pedestrian>> pedestrians;
    sf::Vector2f generateValidPosition(const std::vector<std::vector<sf::Vector2f>>& blockedPolygons, int mapWidth, int mapHeight, int maxAttempts = 100);
    bool isBlocked(const sf::Vector2f& pos, const std::vector<std::vector<sf::Vector2f>>& blockedPolygons) const;
};
