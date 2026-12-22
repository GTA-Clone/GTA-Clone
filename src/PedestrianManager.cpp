#include "PedestrianManager.h"
#include "CollisionUtils.h"
#include <cstdlib>

void PedestrianManager::spawnPedestrian(const sf::Vector2f& pos) {
    pedestrians.push_back(std::make_unique<Pedestrian>(pos));
}

void PedestrianManager::spawnMultiple(int count, const std::vector<std::vector<sf::Vector2f>>& blockedPolygons, int mapWidth, int mapHeight) {
    for (int i = 0; i < count; ++i) {
        sf::Vector2f pos = generateValidPosition(blockedPolygons, mapWidth, mapHeight);
        spawnPedestrian(pos);
    }
}

void PedestrianManager::update(float dt, const std::vector<std::vector<sf::Vector2f>>& blockedPolygons) {
    for (auto& ped : pedestrians) {
        ped->update(dt, blockedPolygons);
    }

    pedestrians.erase(std::remove_if(pedestrians.begin(), pedestrians.end(),
        [](const std::unique_ptr<Pedestrian>& p) { return p->shouldRemove(); }),
        pedestrians.end());
}


void PedestrianManager::update(float dt, const std::vector<std::vector<sf::Vector2f>>& blockedPolygons,
    const RoadNetworkContext& roadContext)
{
    for (auto& ped : pedestrians) {
        ped->update(dt, blockedPolygons, roadContext);
    }

    pedestrians.erase(std::remove_if(pedestrians.begin(), pedestrians.end(),
        [](const std::unique_ptr<Pedestrian>& p) { return p->shouldRemove(); }),
        pedestrians.end());
}

void PedestrianManager::update(float dt, const std::vector<std::vector<sf::Vector2f>>& blockedPolygons,
    const RoadNetworkContext& roadContext, const std::vector<bool>& crosswalkPermitsCrossing)
{
    for (auto& ped : pedestrians) {
        ped->update(dt, blockedPolygons, roadContext, crosswalkPermitsCrossing);
    }

    pedestrians.erase(std::remove_if(pedestrians.begin(), pedestrians.end(),
        [](const std::unique_ptr<Pedestrian>& p) { return p->shouldRemove(); }),
        pedestrians.end());
}

void PedestrianManager::draw(sf::RenderTarget& target) const {
    for (const auto& ped : pedestrians) {
        ped->draw(target);
    }
}

const std::vector<std::unique_ptr<Pedestrian>>& PedestrianManager::getPedestrians() const {
    return pedestrians;
}

std::vector<bool> PedestrianManager::getCrosswalkOccupancy(const std::vector<Crosswalk>& crosswalks) const {
    std::vector<bool> occupied(crosswalks.size(), false);
    for (const auto& ped : pedestrians) {
        if (ped->isDead())
            continue;

        // Actively approaching/crossing a specific crosswalk counts as
        // occupying it even before the pedestrian's position is literally
        // within its polygon - a vehicle should start slowing as a
        // pedestrian steps off the curb, not only once they're already in
        // the road.
        if (ped->getNavState() == PedestrianNavState::ApproachingCrosswalk
            || ped->getNavState() == PedestrianNavState::Crossing) {
            int idx = ped->getTargetCrosswalkIndex();
            if (idx >= 0 && static_cast<std::size_t>(idx) < occupied.size())
                occupied[static_cast<std::size_t>(idx)] = true;
        }

        // Also check raw position against every crosswalk polygon, so a
        // pedestrian who wandered onto a crosswalk-covered road cell
        // without formally engaging the approach/cross state machine (see
        // Pedestrian::updateWandering's "legal passthrough" case) still
        // counts as occupying it.
        sf::Vector2f pos = ped->getPosition();
        for (std::size_t i = 0; i < crosswalks.size(); ++i) {
            if (!occupied[i] && crosswalks[i].bounds.contains(pos))
                occupied[i] = true;
        }
    }
    return occupied;
}

// Helpers
sf::Vector2f PedestrianManager::generateValidPosition(const std::vector<std::vector<sf::Vector2f>>& blockedPolygons, int mapWidth, int mapHeight, int maxAttempts) {
    for (int attempt = 0; attempt < maxAttempts; ++attempt) {
        float x = static_cast<float>(rand() % mapWidth);
        float y = static_cast<float>(rand() % mapHeight);
        sf::Vector2f pos(x, y);
        if (!isBlocked(pos, blockedPolygons)) {
            return pos;
        }
    }
    return { 100.f, 100.f }; // fallback if none found
}

bool PedestrianManager::isBlocked(const sf::Vector2f& pos, const std::vector<std::vector<sf::Vector2f>>& blockedPolygons) const {
    return CollisionUtils::isInsideBlockedPolygon(pos, blockedPolygons);
}

