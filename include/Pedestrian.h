#pragma once
#include "MovingObject.h"
#include "RoadNetworkContext.h"
#include <SFML/Graphics.hpp>
#include "Constants.h"

// Phase 1 (pedestrian crosswalk awareness) navigation state. Wandering is
// the default/normal random walk (unchanged from before Phase 1) for as
// long as the pedestrian isn't interacting with a road. The other three
// states model the lifecycle of using a crosswalk - see Pedestrian.cpp for
// the transition logic.
enum class PedestrianNavState {
    Wandering,
    ApproachingCrosswalk,
    Crossing,
    ExitingRoad
};

class Pedestrian : public MovingObject {
public:
    Pedestrian(sf::Vector2f pos);

    // GameObject's required virtual contract. Nothing in the codebase calls
    // Pedestrian through a GameObject*/MovingObject* pointer (PedestrianManager
    // holds concrete std::unique_ptr<Pedestrian> and calls the road-aware
    // overload below directly) - kept for interface compatibility, unchanged
    // from before Phase 1.
    void update(float dt, const std::vector<std::vector<sf::Vector2f>>& blockedPolygons) override;

    // Road-aware update used by PedestrianManager. Added as an overload
    // (not a signature change to the virtual above) specifically so Phase 1
    // doesn't touch GameObject's shared virtual contract used by Player/
    // Vehicle/Character too.
    void update(float dt, const std::vector<std::vector<sf::Vector2f>>& blockedPolygons,
        const RoadNetworkContext& roadContext);

    // Phase 3 (traffic lights): additionally light-aware overload - see
    // PedestrianManager::update's matching overload declaration comment.
    void update(float dt, const std::vector<std::vector<sf::Vector2f>>& blockedPolygons,
        const RoadNetworkContext& roadContext, const std::vector<bool>& crosswalkPermitsCrossing);

    void draw(sf::RenderTarget& target) override;
    void move(const sf::Vector2f& direction, float dt) override;

    void takeDamage(float amount);
    void startBackingUp();
   
    float getSpeed() const override;
    float getCollisionRadius() const;

    sf::Vector2f getPosition() const override;
    void setPosition(const sf::Vector2f& pos) override;
   
    bool isDead() const;
    bool shouldRemove() const;
    bool getIsBackingUp() const;
    bool getMoneyDropped() const;
    void setMoneyDropped(bool change);
    bool getBloodSpawned() const;
    void setBloodSpawned(bool val);

    // Phase 1 debug/test observability.
    PedestrianNavState getNavState() const { return navState; }
    bool hasUsedCrosswalk() const { return hasUsedCrosswalkEver; }

    // Phase 2 (vehicle crosswalk yielding): which crosswalk this pedestrian
    // is approaching or crossing, valid only alongside those nav states.
    // Lets CarManager determine not just "is a pedestrian on this
    // crosswalk's polygon" but "is one about to step onto it", so vehicles
    // start slowing before a pedestrian is already in the road.
    int getTargetCrosswalkIndex() const { return targetCrosswalkIndex; }

    // Test-only hook: forces the current wander direction instead of the
    // usual randomized one, so automated tests can deterministically drive
    // a pedestrian toward a specific crosswalk instead of waiting on
    // random direction rerolls. Does not otherwise alter behavior.
    void setDirectionForTesting(const sf::Vector2f& dir) {
        direction = dir;
        nextDirection = dir;
        timeSinceLastDirectionChange = 0.f;
    }

    // Test-only hook: directly places the pedestrian into
    // ApproachingCrosswalk, targeting the given crosswalk index, bypassing
    // the randomized Wandering trigger that normally leads there - so
    // tests can deterministically verify Phase 3's light-phase gating in
    // updateApproachingCrosswalk without depending on wander-direction
    // randomness. Does not otherwise alter behavior.
    void setApproachingCrosswalkForTesting(int crosswalkIndex) {
        navState = PedestrianNavState::ApproachingCrosswalk;
        targetCrosswalkIndex = crosswalkIndex;
        navStateTimer = 0.f;
    }

    void onCollision(GameObject&) {};
    void collideWithPresent(Present&) {};
    void collideWithPlayer(Player&) {}
    sf::FloatRect getCollisionBounds() const;

private:
    bool checkCollision(const sf::Vector2f& currentPos, const sf::Vector2f& nextPos,
               const std::vector<std::vector<sf::Vector2f>>& blockedPolygons, float radius);

    // Shared implementation for both road-aware update() overloads above -
    // the 3-argument one simply calls this with an empty permits vector,
    // which updateApproachingCrosswalk treats as "everything permitted"
    // (see its own comment), so it behaves exactly as it did before
    // Phase 3 for any caller not yet passing light-phase data.
    void updateImpl(float dt, const std::vector<std::vector<sf::Vector2f>>& blockedPolygons,
        const RoadNetworkContext& roadContext, const std::vector<bool>& crosswalkPermitsCrossing);

    // Phase 1 state-machine handlers, one per PedestrianNavState, each
    // responsible for its own movement decision and for calling
    // updateAnimationAndRotation() when it moves. Wandering reproduces the
    // original (pre-Phase-1) random-walk logic unchanged, with one added
    // check before committing to a step; the other three implement the
    // approach/cross/exit-a-road-you're-already-on behaviors.
    void updateWandering(float dt, float stepSize,
        const std::vector<std::vector<sf::Vector2f>>& blockedPolygons, const RoadNetworkContext& roadContext);
    // Phase 3: 'crosswalkPermitsCrossing' is indexed like roadContext.crosswalks;
    // an out-of-range/empty vector is treated as "always permitted" (see
    // the definition), preserving Phase 1/2 behavior for uncontrolled crosswalks.
    void updateApproachingCrosswalk(float dt, float stepSize,
        const std::vector<std::vector<sf::Vector2f>>& blockedPolygons, const RoadNetworkContext& roadContext,
        const std::vector<bool>& crosswalkPermitsCrossing);
    void updateCrossing(float dt, float stepSize,
        const std::vector<std::vector<sf::Vector2f>>& blockedPolygons, const RoadNetworkContext& roadContext);
    void updateExitingRoad(float dt, float stepSize,
        const std::vector<std::vector<sf::Vector2f>>& blockedPolygons, const RoadNetworkContext& roadContext);
    void updateAnimationAndRotation(float dt);

    sf::Sprite sprite;
    sf::Vector2f position;

    sf::Vector2f direction;        
    sf::Vector2f nextDirection;   

    float idleTimer;
    float idleDurationMin ;
    float idleDurationMax;
    float idleProbability ;
    float speed ;
    float animationTimer ;
    float timeSinceLastDirectionChange ;
    float backupProgress ;
    float deathTimer ;
    int health ;
    int characterRow ;
    int currentFrame;
   

   
   
    bool bloodSpawned ;
    bool isBackingUp ;
    bool dying ;
    bool remove ;
    bool isIdle ;
    bool moneyDropped;

    // Phase 1 navigation state.
    PedestrianNavState navState = PedestrianNavState::Wandering;
    int targetCrosswalkIndex = -1;  // valid only during Approaching/Crossing
    int currentRoadIndex = -1;      // valid only during ExitingRoad
    float navStateTimer = 0.f;      // safety-valve: abandon a stuck approach/cross/exit after kMaxNavStateSeconds
    bool hasUsedCrosswalkEver = false; // debug/test observability - set once on first successful crossing

    // The far exit point to steer toward during Crossing, captured once
    // when Crossing begins (valid only then). RoadAwareness::farExitPoint
    // picks whichever crosswalk endpoint is farther from a given position -
    // correct when called once, near the entry, at the start of a crossing,
    // but recomputing it every frame from the pedestrian's own (moving)
    // position would flip the target back toward the entry as soon as the
    // pedestrian gets closer to the true exit than to where it started.
    sf::Vector2f crossingTarget;

    static constexpr float kCrosswalkSearchRadius = 150.f; // how far to look for a legal crossing when blocked by a road
    static constexpr float kArrivalDistance = 8.f;         // "close enough" to a steering target
    static constexpr float kMaxNavStateSeconds = 10.f;     // safety valve against getting stuck mid-maneuver
    static constexpr float kTurnSpeed = 3.f;               // matches the original wandering turn rate

    void setRandomDirection();
    void updateSprite();
};
