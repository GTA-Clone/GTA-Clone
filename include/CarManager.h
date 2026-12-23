#pragma once
#include "Vehicle.h"
#include "RoadSegment.h"
#include "QuadTree.h"
#include "RoadNetworkContext.h"
#include "TrafficLightContext.h"
#include "IntersectionManagementContext.h"
#include "RoutingContext.h"
#include <vector>
#include <SFML/Graphics.hpp>
#include <memory>
#include <iostream>
#include "VehiclePool.h"

class PoliceManager;

class CarManager {
public:

    CarManager(PoliceManager& policeMgr);
    void update(float dt, const std::vector<std::vector<sf::Vector2f>>& blockedPolygons, const sf::View& view);

    // Phase 2 (vehicle crosswalk yielding): road-aware overload used once
    // GameManager has a RoadNetworkContext and per-crosswalk occupancy
    // available. Added as an overload (not a signature change to the one
    // above) for the same reason Phase 1 added PedestrianManager's
    // road-aware update() overload instead of changing its signature -
    // zero impact on any other caller. 'crosswalkOccupied' is indexed the
    // same as roadContext.crosswalks (see
    // PedestrianManager::getCrosswalkOccupancy).
    void update(float dt, const std::vector<std::vector<sf::Vector2f>>& blockedPolygons, const sf::View& view,
        const RoadNetworkContext& roadContext, const std::vector<bool>& crosswalkOccupied);

    // Phase 3 (traffic lights): additionally road-and-light-aware overload,
    // used once GameManager also has a TrafficLightContext available.
    // Added as a further overload for the same zero-impact-on-existing-
    // callers reason as the one above.
    void update(float dt, const std::vector<std::vector<sf::Vector2f>>& blockedPolygons, const sf::View& view,
        const RoadNetworkContext& roadContext, const std::vector<bool>& crosswalkOccupied,
        const TrafficLightContext& trafficLightContext);

    // Phase 4 (intersection management): additionally intersection-
    // occupancy/right-of-way-aware overload, used once GameManager also
    // has an IntersectionManagementContext available. Added as a further
    // overload for the same zero-impact-on-existing-callers reason as the
    // ones above.
    void update(float dt, const std::vector<std::vector<sf::Vector2f>>& blockedPolygons, const sf::View& view,
        const RoadNetworkContext& roadContext, const std::vector<bool>& crosswalkOccupied,
        const TrafficLightContext& trafficLightContext, const IntersectionManagementContext& intersectionContext);

    // Phase 5 (intelligent vehicle routing): additionally routing-aware
    // overload, used once GameManager also has a RoutingContext
    // available. Added as a further overload for the same zero-impact-
    // on-existing-callers reason as the ones above.
    void update(float dt, const std::vector<std::vector<sf::Vector2f>>& blockedPolygons, const sf::View& view,
        const RoadNetworkContext& roadContext, const std::vector<bool>& crosswalkOccupied,
        const TrafficLightContext& trafficLightContext, const IntersectionManagementContext& intersectionContext,
        const RoutingContext& routingContext);

    void draw(sf::RenderTarget& window);

    std::vector<Vehicle*>& getVehicles();
    void addVehicle(Vehicle* vehicle);

    void setRoads(const std::vector<RoadSegment>& newRoads);
    void buildRoadTree();
    std::vector<RoadSegment> findNearbyRoads(const sf::FloatRect& area);
    void spawnSingleVehicleOnRoad();
    void spawnVehicleOffScreen(const sf::View& view);

    std::vector<RoadSegment>& getRoads();
    QuadTree<RoadSegment>& getRoadTree();

    // Test-only hook: places a vehicle at an exact position/direction on
    // roads[roadIndex], bypassing the randomized placement in
    // spawnVehicleOffScreen/spawnSingleVehicleOnRoad, so tests can
    // deterministically position a vehicle approaching a specific
    // crosswalk. 'roadIndex' indexes this CarManager's own roads (see
    // getRoads()) - the returned vehicle's currentRoad points into that
    // vector, valid for as long as it isn't resized afterward, the same
    // index-safety assumption the rest of this class already relies on.
    // Returns nullptr if the pool has no vehicle available or roadIndex is
    // out of range. Does not alter any real gameplay spawn behavior.
    Vehicle* spawnVehicleForTesting(std::size_t roadIndex, int laneIndex,
        const sf::Vector2f& position, const std::string& direction);

    // Test-only hook: grows the underlying VehiclePool beyond its
    // production-sized default - see VehiclePool::expandForTesting's
    // declaration comment. 'vehiclePool' is private to this class, so
    // tests need this thin wrapper rather than reaching in directly.
    void expandVehiclePoolForTesting(size_t additionalSlots);

private:
    // Shared implementation for both update() overloads above - the
    // 3-argument overload simply calls this with roadContext/
    // crosswalkOccupied null, skipping the crosswalk-yield check entirely
    // (so it behaves exactly as it did before Phase 2 for any caller not
    // yet passing road/crosswalk data), rather than duplicating this loop.
    void updateImpl(float dt, const std::vector<std::vector<sf::Vector2f>>& blockedPolygons, const sf::View& view,
        const RoadNetworkContext* roadContext, const std::vector<bool>* crosswalkOccupied,
        const TrafficLightContext* trafficLightContext, const IntersectionManagementContext* intersectionContext,
        const RoutingContext* routingContext = nullptr);

    // Phase 2: if 'vehicle' is on a road with an occupied crosswalk ahead
    // within stopping distance, applies a (repeatedly refreshed, not fixed)
    // stop and returns true. A vehicle already yielding simply keeps
    // getting re-stopped each frame the hazard persists, and resumes on its
    // own the first frame it doesn't - no separate "resume" bookkeeping
    // needed, matching how the existing nearby-vehicle collision avoidance
    // (stopForSeconds(1.f) above) already works.
    bool tryYieldForCrosswalk(Vehicle& vehicle, const RoadNetworkContext& roadContext,
        const std::vector<bool>& crosswalkOccupied);

    // Phase 3: if 'vehicle' is on a road approaching a controlled
    // intersection within stopping distance whose light is currently Red
    // or Yellow for that road's direction, applies a (repeatedly
    // refreshed) stop and returns true - same "self-clearing, no separate
    // resume bookkeeping" shape as tryYieldForCrosswalk above.
    bool tryStopForRedLight(Vehicle& vehicle, const RoadNetworkContext& roadContext,
        const TrafficLightContext& trafficLightContext);

    // Phase 4: records 'vehicle' as an occupant if it's currently
    // physically inside a managed intersection's box (never gated in
    // that case - see IntersectionManager's invariant 1); otherwise, if
    // it's approaching one within stopping distance, asks the
    // IntersectionManager for right-of-way and applies a (repeatedly
    // refreshed) stop - same self-clearing shape as the two functions
    // above - if denied. Returns true exactly when 'vehicle' was stopped
    // this frame.
    bool tryEnterIntersection(Vehicle& vehicle, const RoadNetworkContext& roadContext,
        const IntersectionManagementContext& intersectionContext);

    // Phase 5 (intelligent vehicle routing) - see each one's definition
    // comment in CarManager.cpp for the reasoning; declared together
    // here since they only ever call each other.
    bool tryExecuteTurnOnto(Vehicle& vehicle, const RoadSegment* nextRoad, int nextLaneIndex,
        std::string* outRejectReason = nullptr);
    std::size_t roadIndexOf(const RoadSegment* road) const;
    int pickLaneForDirection(const RoadSegment& road, const std::string& direction);
    void assignRandomDestination(Vehicle& vehicle, const RoutingContext& routingContext);
    bool tryFollowRoute(Vehicle& vehicle, const RoutingContext& routingContext);

    sf::Vector2f forwardPoint; // debug
    struct DebugPoint {
        sf::Vector2f pos;
        bool valid;
    };
    std::vector<DebugPoint> driveableDebugPoints;


    std::vector<std::pair<const RoadSegment*, std::string>> rejectedRoads;  // debug

    std::vector<Vehicle*> vehicles;
    VehiclePool vehiclePool;
    QuadTree<Vehicle*> vehicleTree;

    std::vector<RoadSegment> roads;
    QuadTree<RoadSegment> roadTree{ sf::FloatRect(0, 0, 4640, 4672) };
    sf::Font debugFont;
    PoliceManager& m_policeManager;

    bool isRightTurn(const std::string& from, const std::string& to);
    bool isLeftTurn(const std::string& from, const std::string& to);
    bool isStraight(const std::string& from, const std::string& to);
    bool isDriveable(const RoadSegment& road, sf::Vector2f from, const std::string& direction, float length);
    float length(const sf::Vector2f& a, const sf::Vector2f& b);
    sf::Vector2f calcSmartControlPoint(const sf::Vector2f& from, const sf::Vector2f& to, const std::string& dirFrom, const std::string& turnType);
    std::string getActualLaneDirection(const RoadSegment& road, int laneIndex);
};
