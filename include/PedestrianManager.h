#pragma once
#include "Pedestrian.h"
#include "RoadNetworkContext.h"
#include "Crosswalk.h"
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

    // Phase 3 (traffic lights): additionally light-aware overload, used
    // once GameManager also has per-crosswalk crossing permission
    // available (see GameManager::update's computation of
    // crosswalkPermitsCrossing). Added as a further overload for the same
    // zero-impact-on-existing-callers reason as the one above.
    // 'crosswalkPermitsCrossing' is indexed the same as 'crosswalks' -
    // true (the default for any uncontrolled crosswalk) means a
    // pedestrian may freely start crossing; false means wait at the curb.
    void update(float dt, const std::vector<std::vector<sf::Vector2f>>& blockedPolygons,
        const RoadNetworkContext& roadContext, const std::vector<bool>& crosswalkPermitsCrossing);

    void draw(sf::RenderTarget& target) const;
    const std::vector<std::unique_ptr<Pedestrian>>& getPedestrians() const;

    // Phase 2 (vehicle crosswalk yielding): for each crosswalk (indexed the
    // same as the 'crosswalks' argument), true if any pedestrian is either
    // standing on its polygon or actively approaching/crossing it - i.e.
    // "a vehicle on the associated road should not drive through here right
    // now". Computed fresh each call rather than cached, since pedestrian
    // positions/states change every frame; cheap relative to the rest of a
    // frame's work (a handful of crosswalks against the ambient population).
    std::vector<bool> getCrosswalkOccupancy(const std::vector<Crosswalk>& crosswalks) const;

private:
    std::vector<std::unique_ptr<Pedestrian>> pedestrians;
    sf::Vector2f generateValidPosition(const std::vector<std::vector<sf::Vector2f>>& blockedPolygons, int mapWidth, int mapHeight, int maxAttempts = 100);
    bool isBlocked(const sf::Vector2f& pos, const std::vector<std::vector<sf::Vector2f>>& blockedPolygons) const;
};
