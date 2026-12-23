#pragma once
#include "MovingObject.h"
#include "RoadSegment.h"
#include <vector>
#include <optional>
#include <cstddef>
#include "Constants.h"
class Player;

class Vehicle : public MovingObject {
public:
    Vehicle();
    void update(float dt, const std::vector<std::vector<sf::Vector2f>>& blockedPolygons) override;
    void draw(sf::RenderTarget& target) override;
    void move(const sf::Vector2f& direction, float dt) override;
    void setTexture(const sf::Texture& texture);
    void setDirectionVec(const std::string& dir);
    void setScale(float scaleX, float scaleY);
    void startTurn(sf::Vector2f from, sf::Vector2f control, sf::Vector2f to);
    void setPosition(const sf::Vector2f& pos) override;
    void setCurrentRoad(const RoadSegment* road);
    void setTextureRect(const sf::IntRect& rect);
    void stop();
    void stopForSeconds(float seconds);
    void setCurrentLaneIndex(int idx);
    void setPreviousRoad(const RoadSegment* road);
    void setDestroyed(bool value);
    // Player control methods
    void accelerate(float dt);
    void brake(float dt);
    void steerLeft(float dt);
    void steerRight(float dt);
    void setDriver(Player* driver);
    void setActive(bool value);

    // Phase 2 (vehicle crosswalk yielding) debug/test observability only -
    // CarManager sets this each frame alongside the actual stopForSeconds()
    // call that does the real braking, purely so the F9 overlay (and tests)
    // can tell "stopped because of a pedestrian crosswalk" apart from other
    // reasons a vehicle might be stopped (nearby-vehicle collision
    // avoidance, a scripted stop, etc). Never read by any movement logic.
    void setYieldingForCrosswalk(bool value) { yieldingForCrosswalk = value; }
    bool isYieldingForCrosswalk() const { return yieldingForCrosswalk; }

    // Phase 3 (traffic lights): same debug/test-observability-only purpose
    // as setYieldingForCrosswalk above, but for "stopped because of a red
    // or yellow light" - also never read by any movement logic.
    void setStoppedForRedLight(bool value) { stoppedForRedLight = value; }
    bool isStoppedForRedLight() const { return stoppedForRedLight; }

    // Phase 4 (intersection management): same debug/test-observability-
    // only purpose as the two flags above, but for "waiting in a fair
    // queue for right-of-way at an intersection" - also never read by any
    // movement logic.
    void setWaitingForIntersection(bool value) { waitingForIntersection = value; }
    bool isWaitingForIntersection() const { return waitingForIntersection; }

    // Phase 5 (intelligent vehicle routing): 'destinationNode' and
    // 'route' are indices into the RoadGraph CarManager is working
    // against (see RoutingContext) - meaningless without it, so nothing
    // here validates them against anything; that's entirely CarManager's
    // job. 'route' holds only the remaining nodes still ahead (the one
    // this vehicle is currently on is never included) - route.front()
    // is always "turn onto this next". An empty route with no
    // destination means "no active route" - ambient wandering, exactly
    // like before Phase 5 (see CarManager's turnFound fallback).
    void setDestinationNode(std::size_t node) { destinationNode = node; }
    bool hasDestination() const { return destinationNode.has_value(); }
    std::size_t getDestinationNode() const { return destinationNode.value_or(static_cast<std::size_t>(-1)); }

    // True only for real ambient traffic (set by
    // CarManager::spawnVehicleOffScreen/spawnSingleVehicleOnRoad);
    // false (the default) for every deterministically-placed test
    // vehicle (CarManager::spawnVehicleForTesting never sets this).
    // CarManager::tryFollowRoute consults this to decide whether a
    // vehicle with no destination should be automatically given a
    // random one - see its declaration comment. Without this
    // distinction, every one of this codebase's Phase 1-4 tests (which
    // all rely on a test vehicle behaving exactly as it did before
    // Phase 5 - simple random-turn wandering, nothing destination-
    // driven) would non-deterministically start taking different turns
    // depending on whatever random destination it happened to be
    // auto-assigned.
    void setAmbientTraffic(bool value) { ambientTraffic = value; }
    bool isAmbientTraffic() const { return ambientTraffic; }

    void setRoute(std::vector<std::size_t> newRoute) { route = std::move(newRoute); }
    const std::vector<std::size_t>& getRoute() const { return route; }
    std::size_t nextRouteNode() const { return route.empty() ? static_cast<std::size_t>(-1) : route.front(); }
    void advanceRoute() { if (!route.empty()) route.erase(route.begin()); }

    // Clears both the destination and the remaining route. Called
    // whenever a planned turn turns out to be invalid at execution time
    // (see CarManager's route-following logic) so the vehicle falls back
    // to picking a fresh destination rather than retrying a stale plan
    // forever, and - importantly - by VehiclePool when this Vehicle
    // object is returned to the pool, so a future, unrelated spawn that
    // reuses this same instance never inherits a previous journey's
    // destination or remaining route.
    void clearRoute() { destinationNode.reset(); route.clear(); ambientTraffic = false; }

    // Drops only the remaining planned path, keeping the destination -
    // used when a specific planned turn turns out to be invalid at
    // execution time but the destination itself is still worth
    // recalculating a fresh path toward (see CarManager::tryFollowRoute).
    // Contrast clearRoute() above, which abandons the destination too.
    void clearPlannedPath() { route.clear(); }

    // Phase 2 (vehicle crosswalk yielding): restores normal AI cruising
    // speed. Needed because stop()/stopForSeconds() zero 'speed' and
    // nothing on the AI path ever raises it back up on its own (unlike the
    // player's accelerate()) - previously invisible because a stopped AI
    // vehicle simply gets destroyed and respawned elsewhere once its speed
    // stays near 0 (see the destroy check in CarManager::updateImpl), but
    // crosswalk-yielding vehicles are deliberately exempted from that so
    // they resume in place instead of vanishing, which only works if
    // something restores their speed once the crossing clears.
    //
    // Also clears stopTimer (Phase 4 fix): the various "maybe stop" gates
    // in CarManager::updateImpl refresh stopTimer every single frame a
    // hazard persists (stopForSeconds(0.3f) or similar), so it can still
    // hold a few tenths of a second left over on the exact frame the
    // hazard clears and resumeCruising() is called. Vehicle::update()'s
    // own "stopTimer > 0" branch unconditionally zeroes 'speed' again on
    // every frame while that leftover time decays - and since
    // resumeCruising() only fires once, on that one transition frame,
    // nothing would otherwise re-raise 'speed' for however many frames
    // the leftover stopTimer takes to reach zero, leaving the vehicle
    // permanently frozen even though every gate agrees it should go.
    void resumeCruising() { speed = kDefaultCruiseSpeed; stopTimer = 0.f; }

    float getSpeed() const override;
    int getCurrentLaneIndex() const;
   
   
    bool isInTurn() const;
    bool isActive() const;
    bool isDestroyed() const;
    bool hasDriver() const;

    std::string getDirection() const;
   

    static sf::Vector2f bezier(float t, const sf::Vector2f& P0, const sf::Vector2f& P1, const sf::Vector2f& P2);
   
    const RoadSegment* getCurrentRoad() const;
    const RoadSegment* currentRoad = nullptr;
    const RoadSegment* getPreviousRoad() const;
    const sf::Sprite& getSprite() const; // Accessor for the sprite

   
    sf::Vector2f getPosition() const override;
   


    void onCollision(GameObject& other) {};
    void collideWithPresent(Present& present) {};
    void collideWithPlayer(Player& /*player*/) {} // This might need actual implementation laterAdd commentMore actions

 
    Player* getDriver() const;
   
    sf::Sprite& getSprite();
    std::vector<sf::Vector2f> getHitboxPolygon() const;
  
   
    // Indicates if the derived class handles its own AI rotation, preventing generic Vehicle AI rotation.
    virtual bool handlesOwnAIRotation() const;

protected:
    bool destroyed = false;

private:
    static constexpr float kDefaultCruiseSpeed = 70.f;

    bool parking;
    Player* m_driver;

    std::string currentDirectionStr; 
    sf::Sprite sprite;
    sf::Vector2f position;
    sf::Vector2f directionVec;

    float bezierT ;
    float bezierSpeed ;
    float speed ;
    float angle ; 
    float accelerationRate ;
    float decelerationRate ;
    float maxSpeed ;
    float reverseSpeed ;
    float turnRate ; 
    float stopTimer ;
  
    bool inTurn = false;
    bool active = false;
    bool yieldingForCrosswalk = false;
    bool stoppedForRedLight = false;
    bool waitingForIntersection = false;

    std::optional<std::size_t> destinationNode;
    std::vector<std::size_t> route;
    bool ambientTraffic = false;

    const RoadSegment* previousRoad = nullptr;
    int currentLaneIndex = 0;
    
  
    sf::Vector2f bezierP0, bezierP1, bezierP2;

};
