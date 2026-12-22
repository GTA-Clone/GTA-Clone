#include "Pedestrian.h"
#include "ResourceManager.h"
#include <cstdlib>
#include <cmath>
#include "Constants.h"
#include "CollisionUtils.h"
#include "SoundManager.h"
#include "RoadAwareness.h"

Pedestrian::Pedestrian(sf::Vector2f pos) : position(pos),
idleTimer(0.f), idleDurationMin(1.f), idleDurationMax(3.f), idleProbability(0.15f) , 
speed(50.f), animationTimer(90.f), timeSinceLastDirectionChange(0.f), backupProgress(0.f),
deathTimer(0.f), health(100), characterRow(0), currentFrame(0), isBackingUp(false),
dying(false), remove(false), isIdle(false), moneyDropped(false), bloodSpawned(false)

{
    sprite.setTexture(ResourceManager::getInstance().getTexture("pedestrian"));
    characterRow = rand() % numCharacters;
    currentFrame = 0;
    sprite.setScale(0.5f, 0.5f);
    sprite.setPosition(position);

    setRandomDirection();
    nextDirection = direction;
    updateSprite();
}

void Pedestrian::startBackingUp() {
    isBackingUp = true;
    backupProgress = 0.f;
    // A building blocked whatever we were doing - cleanly abandon any
    // in-progress crosswalk approach/crossing rather than leaving a stale
    // target index around. The backing-up completion logic (below) already
    // calls setRandomDirection(), so this just makes sure we resume as a
    // plain Wandering pedestrian afterward instead of retrying a maneuver
    // from a now-stale position.
    navState = PedestrianNavState::Wandering;
    targetCrosswalkIndex = -1;
}

bool Pedestrian::getIsBackingUp() const {
    return isBackingUp;
}

bool Pedestrian::getMoneyDropped() const
{
    return moneyDropped;
}

void Pedestrian::setMoneyDropped(bool change) 
{
    moneyDropped = change;
}

bool Pedestrian::getBloodSpawned() const
{
    return bloodSpawned;
}

void Pedestrian::setBloodSpawned(bool val)
{
    bloodSpawned = val;
}

void Pedestrian::update(float dt, const std::vector<std::vector<sf::Vector2f>>& blockedPolygons) {

    if (dying) {
        deathTimer += dt;
        if (deathTimer >= deathDuration) {
            remove = true;
        }
        return;
    }

    float stepSize = speed * dt;
    if (isBackingUp) {
        float remaining = backupDistance - backupProgress;
        float moveStep = std::min(stepSize, remaining);
        sf::Vector2f backDir = -direction;

        sf::Vector2f nextPos = position + backDir * moveStep;

        if (checkCollision(position, nextPos, blockedPolygons, getCollisionRadius())) {
            isBackingUp = false;
            backupProgress = 0.f;
            setRandomDirection();
            nextDirection = direction;
        }
        else {
            position = nextPos;
            sprite.setPosition(position);
            backupProgress += moveStep;
            if (backupProgress >= backupDistance) {
                isBackingUp = false;
                backupProgress = 0.f;
                setRandomDirection();
                nextDirection = direction;
            }
        }
        updateSprite();
        return;
    }

    if (isIdle) {
        idleTimer -= dt;
        if (idleTimer <= 0.f) {
            isIdle = false;
            setRandomDirection();
            nextDirection = direction;
        }
        return;
    }

    timeSinceLastDirectionChange += dt;
    if (timeSinceLastDirectionChange >= directionChangeInterval) {
        timeSinceLastDirectionChange = 0.f;

        if ((rand() % 1000) / 1000.f < idleProbability) {
            isIdle = true;
            idleTimer = idleDurationMin + static_cast<float>(rand()) / RAND_MAX * (idleDurationMax - idleDurationMin);
            direction = { 0.f, 0.f };
            updateSprite();
            return;
        }
        sf::Vector2f newDir;
        do {
            newDir = {
                static_cast<float>((rand() % 201 - 100) / 100.f),
                static_cast<float>((rand() % 201 - 100) / 100.f)
            };
            float len = std::sqrt(newDir.x * newDir.x + newDir.y * newDir.y);
            if (len > 0.001f)
                newDir /= len;
        } while (newDir == sf::Vector2f{ 0.f, 0.f });

        nextDirection = newDir;
    }
    float turnSpeed = 3.f;
    direction += (nextDirection - direction) * turnSpeed * dt;

    float len = std::sqrt(direction.x * direction.x + direction.y * direction.y);
    if (len > 0.001f)
        direction /= len;
    else
        setRandomDirection();

    sf::Vector2f nextPos = position + direction * stepSize;

    if (checkCollision(position, nextPos, blockedPolygons, getCollisionRadius())) {
        startBackingUp();
    }
    else {
        position = nextPos;
        sprite.setPosition(position);
    }
    animationTimer += dt;
    if (animationTimer >= animationSpeed) {
        animationTimer = 0.f;
        if (std::abs(direction.x) > 0.01f || std::abs(direction.y) > 0.01f) {
            currentFrame = (currentFrame == 1) ? 2 : 1;
        }
        else {
            currentFrame = 0;
        }
        updateSprite();
    }

    if (std::abs(direction.x) > 0.01f || std::abs(direction.y) > 0.01f) {
        float angle = std::atan2(direction.y, direction.x) * 180.f / M_PI;
        sprite.setRotation(angle + 270.f);
    }
    else {
        sprite.setRotation(90.f);
    }
}

void Pedestrian::update(float dt, const std::vector<std::vector<sf::Vector2f>>& blockedPolygons,
    const RoadNetworkContext& roadContext)
{
    updateImpl(dt, blockedPolygons, roadContext, {});
}

void Pedestrian::update(float dt, const std::vector<std::vector<sf::Vector2f>>& blockedPolygons,
    const RoadNetworkContext& roadContext, const std::vector<bool>& crosswalkPermitsCrossing)
{
    updateImpl(dt, blockedPolygons, roadContext, crosswalkPermitsCrossing);
}

void Pedestrian::updateImpl(float dt, const std::vector<std::vector<sf::Vector2f>>& blockedPolygons,
    const RoadNetworkContext& roadContext, const std::vector<bool>& crosswalkPermitsCrossing)
{
    if (dying) {
        deathTimer += dt;
        if (deathTimer >= deathDuration) {
            remove = true;
        }
        return;
    }

    float stepSize = speed * dt;

    if (isBackingUp) {
        // Unchanged from the original: backing up from a building collision
        // is identical regardless of road-awareness.
        float remaining = backupDistance - backupProgress;
        float moveStep = std::min(stepSize, remaining);
        sf::Vector2f backDir = -direction;

        sf::Vector2f nextPos = position + backDir * moveStep;

        if (checkCollision(position, nextPos, blockedPolygons, getCollisionRadius())) {
            isBackingUp = false;
            backupProgress = 0.f;
            setRandomDirection();
            nextDirection = direction;
        }
        else {
            position = nextPos;
            sprite.setPosition(position);
            backupProgress += moveStep;
            if (backupProgress >= backupDistance) {
                isBackingUp = false;
                backupProgress = 0.f;
                setRandomDirection();
                nextDirection = direction;
            }
        }
        updateSprite();
        return;
    }

    // Safety net: never let the road-avoidance rule trap a pedestrian that's
    // already standing on a road outside any crosswalk. The only way this
    // can happen is the initial spawn position (PedestrianManager/GameFactory
    // only avoid buildings when choosing spawn points, not roads) - once
    // Phase 1's per-step check below is active, no legal step should ever
    // land here otherwise. Checked only from Wandering so it never interrupts
    // an intentional, already-in-progress approach/crossing.
    if (navState == PedestrianNavState::Wandering) {
        int roadIdx = RoadAwareness::findRoadAt(position, roadContext);
        if (roadIdx >= 0 && RoadAwareness::findCrosswalkCovering(position, roadContext) < 0) {
            navState = PedestrianNavState::ExitingRoad;
            currentRoadIndex = roadIdx;
            navStateTimer = 0.f;
        }
    }

    switch (navState) {
    case PedestrianNavState::ExitingRoad:
        updateExitingRoad(dt, stepSize, blockedPolygons, roadContext);
        break;
    case PedestrianNavState::ApproachingCrosswalk:
        updateApproachingCrosswalk(dt, stepSize, blockedPolygons, roadContext, crosswalkPermitsCrossing);
        break;
    case PedestrianNavState::Crossing:
        updateCrossing(dt, stepSize, blockedPolygons, roadContext);
        break;
    case PedestrianNavState::Wandering:
    default:
        updateWandering(dt, stepSize, blockedPolygons, roadContext);
        break;
    }
}

void Pedestrian::updateWandering(float dt, float stepSize,
    const std::vector<std::vector<sf::Vector2f>>& blockedPolygons, const RoadNetworkContext& roadContext)
{
    // Everything down to (and including) the direction-blend is byte-for-byte
    // the original pre-Phase-1 logic.
    if (isIdle) {
        idleTimer -= dt;
        if (idleTimer <= 0.f) {
            isIdle = false;
            setRandomDirection();
            nextDirection = direction;
        }
        return;
    }

    timeSinceLastDirectionChange += dt;
    if (timeSinceLastDirectionChange >= directionChangeInterval) {
        timeSinceLastDirectionChange = 0.f;

        if ((rand() % 1000) / 1000.f < idleProbability) {
            isIdle = true;
            idleTimer = idleDurationMin + static_cast<float>(rand()) / RAND_MAX * (idleDurationMax - idleDurationMin);
            direction = { 0.f, 0.f };
            updateSprite();
            return;
        }
        sf::Vector2f newDir;
        do {
            newDir = {
                static_cast<float>((rand() % 201 - 100) / 100.f),
                static_cast<float>((rand() % 201 - 100) / 100.f)
            };
            float len = std::sqrt(newDir.x * newDir.x + newDir.y * newDir.y);
            if (len > 0.001f)
                newDir /= len;
        } while (newDir == sf::Vector2f{ 0.f, 0.f });

        nextDirection = newDir;
    }

    direction += (nextDirection - direction) * kTurnSpeed * dt;

    float len = std::sqrt(direction.x * direction.x + direction.y * direction.y);
    if (len > 0.001f)
        direction /= len;
    else
        setRandomDirection();

    sf::Vector2f nextPos = position + direction * stepSize;

    bool blocked = checkCollision(position, nextPos, blockedPolygons, getCollisionRadius());
    bool enteredApproach = false;

    if (!blocked) {
        int roadIdx = RoadAwareness::findRoadAt(nextPos, roadContext);
        if (roadIdx >= 0 && RoadAwareness::findCrosswalkCovering(nextPos, roadContext) < 0) {
            // Stepping onto a road outside any crosswalk - not allowed as a
            // plain wander step. Look for a nearby legal crossing for this
            // specific road before treating it like a wall.
            int cwIdx = RoadAwareness::findNearbyCrosswalkForRoad(
                position, static_cast<std::size_t>(roadIdx), roadContext, kCrosswalkSearchRadius);
            if (cwIdx >= 0) {
                navState = PedestrianNavState::ApproachingCrosswalk;
                targetCrosswalkIndex = cwIdx;
                navStateTimer = 0.f;
                enteredApproach = true; // pivot state this frame, don't also move
            }
            else {
                blocked = true; // no crossing nearby - same as hitting a building
            }
        }
    }

    if (blocked) {
        startBackingUp();
    }
    else if (!enteredApproach) {
        position = nextPos;
        sprite.setPosition(position);
    }

    updateAnimationAndRotation(dt);
}

void Pedestrian::updateApproachingCrosswalk(float dt, float stepSize,
    const std::vector<std::vector<sf::Vector2f>>& blockedPolygons, const RoadNetworkContext& roadContext,
    const std::vector<bool>& crosswalkPermitsCrossing)
{
    navStateTimer += dt;
    if (targetCrosswalkIndex < 0 || static_cast<std::size_t>(targetCrosswalkIndex) >= roadContext.crosswalks.size()
        || navStateTimer > kMaxNavStateSeconds) {
        navState = PedestrianNavState::Wandering;
        targetCrosswalkIndex = -1;
        setRandomDirection();
        nextDirection = direction;
        updateAnimationAndRotation(dt);
        return;
    }

    sf::Vector2f target = RoadAwareness::nearEntryPoint(static_cast<std::size_t>(targetCrosswalkIndex), roadContext, position);
    sf::Vector2f toTarget = target - position;
    float dist = std::sqrt(toTarget.x * toTarget.x + toTarget.y * toTarget.y);

    if (dist < kArrivalDistance) {
        // Phase 3 (traffic lights): an out-of-range/empty vector (the
        // common case - most crosswalks aren't at a controlled
        // intersection) means "always permitted", preserving Phase 1/2
        // behavior exactly. Only a crosswalk explicitly flagged false
        // (its vehicle direction currently has the green/yellow) makes
        // this pedestrian wait at the curb instead of stepping out.
        bool permitted = static_cast<std::size_t>(targetCrosswalkIndex) >= crosswalkPermitsCrossing.size()
            || crosswalkPermitsCrossing[targetCrosswalkIndex];
        if (!permitted) {
            // Waiting for a knowable, bounded-duration light phase is not
            // "stuck" - keep resetting the stuck-maneuver safety valve so
            // it doesn't force an abandonment while correctly waiting for
            // a green/yellow phase that may legitimately run longer than
            // kMaxNavStateSeconds.
            navStateTimer = 0.f;
            updateAnimationAndRotation(dt);
            return;
        }

        navState = PedestrianNavState::Crossing;
        navStateTimer = 0.f;
        hasUsedCrosswalkEver = true;
        // Captured once, here, while position is still near the entry -
        // see crossingTarget's declaration comment for why this must not be
        // recomputed from a moving position during updateCrossing.
        crossingTarget = RoadAwareness::farExitPoint(static_cast<std::size_t>(targetCrosswalkIndex), roadContext, position);
        updateAnimationAndRotation(dt);
        return;
    }

    sf::Vector2f desiredDir = toTarget / dist;
    direction += (desiredDir - direction) * kTurnSpeed * dt;
    float len = std::sqrt(direction.x * direction.x + direction.y * direction.y);
    if (len > 0.001f)
        direction /= len;

    sf::Vector2f nextPos = position + direction * stepSize;
    if (checkCollision(position, nextPos, blockedPolygons, getCollisionRadius())) {
        startBackingUp(); // building in the way - abandon the approach (resets navState)
    }
    else {
        position = nextPos;
        sprite.setPosition(position);
    }

    updateAnimationAndRotation(dt);
}

void Pedestrian::updateCrossing(float dt, float stepSize,
    const std::vector<std::vector<sf::Vector2f>>& blockedPolygons, const RoadNetworkContext& roadContext)
{
    navStateTimer += dt;
    if (targetCrosswalkIndex < 0 || static_cast<std::size_t>(targetCrosswalkIndex) >= roadContext.crosswalks.size()
        || navStateTimer > kMaxNavStateSeconds) {
        navState = PedestrianNavState::Wandering;
        targetCrosswalkIndex = -1;
        setRandomDirection();
        nextDirection = direction;
        updateAnimationAndRotation(dt);
        return;
    }

    sf::Vector2f toTarget = crossingTarget - position;
    float dist = std::sqrt(toTarget.x * toTarget.x + toTarget.y * toTarget.y);

    bool arrived = dist < kArrivalDistance;
    bool offRoad = RoadAwareness::findRoadAt(position, roadContext) < 0;

    if (arrived || offRoad) {
        navState = PedestrianNavState::Wandering;
        targetCrosswalkIndex = -1;
        setRandomDirection();
        nextDirection = direction;
        updateAnimationAndRotation(dt);
        return;
    }

    sf::Vector2f desiredDir = toTarget / dist;
    direction += (desiredDir - direction) * kTurnSpeed * dt;
    float len = std::sqrt(direction.x * direction.x + direction.y * direction.y);
    if (len > 0.001f)
        direction /= len;

    sf::Vector2f nextPos = position + direction * stepSize;
    if (checkCollision(position, nextPos, blockedPolygons, getCollisionRadius())) {
        startBackingUp();
    }
    else {
        position = nextPos;
        sprite.setPosition(position);
    }

    updateAnimationAndRotation(dt);
}

void Pedestrian::updateExitingRoad(float dt, float stepSize,
    const std::vector<std::vector<sf::Vector2f>>& blockedPolygons, const RoadNetworkContext& roadContext)
{
    navStateTimer += dt;
    if (currentRoadIndex < 0 || static_cast<std::size_t>(currentRoadIndex) >= roadContext.roads.size()
        || navStateTimer > kMaxNavStateSeconds) {
        // Safety valve: give up steering toward a specific edge and just
        // resume normal wandering from wherever we ended up. The Wandering
        // safety-net check will re-detect "still on a road" next frame if
        // that's still true and re-enter ExitingRoad with a fresh direction,
        // so this can never loop forever - only ever retry from a new
        // position/time budget.
        navState = PedestrianNavState::Wandering;
        setRandomDirection();
        nextDirection = direction;
        updateAnimationAndRotation(dt);
        return;
    }

    sf::Vector2f desiredDir = RoadAwareness::directionOutOfRoad(position, static_cast<std::size_t>(currentRoadIndex), roadContext);
    direction += (desiredDir - direction) * kTurnSpeed * dt;
    float len = std::sqrt(direction.x * direction.x + direction.y * direction.y);
    if (len > 0.001f)
        direction /= len;

    sf::Vector2f nextPos = position + direction * stepSize;
    // Only building collisions are checked here - we are deliberately on the
    // road right now and must be allowed to cross it to leave.
    if (checkCollision(position, nextPos, blockedPolygons, getCollisionRadius())) {
        // A building sits right at the edge we were heading for - try a
        // different direction next frame rather than getting stuck. Bounded
        // by navStateTimer above regardless.
        setRandomDirection();
    }
    else {
        position = nextPos;
        sprite.setPosition(position);
    }

    if (RoadAwareness::findRoadAt(position, roadContext) < 0) {
        navState = PedestrianNavState::Wandering;
        setRandomDirection();
        nextDirection = direction;
    }

    updateAnimationAndRotation(dt);
}

void Pedestrian::updateAnimationAndRotation(float dt) {
    animationTimer += dt;
    if (animationTimer >= animationSpeed) {
        animationTimer = 0.f;
        if (std::abs(direction.x) > 0.01f || std::abs(direction.y) > 0.01f) {
            currentFrame = (currentFrame == 1) ? 2 : 1;
        }
        else {
            currentFrame = 0;
        }
        updateSprite();
    }

    if (std::abs(direction.x) > 0.01f || std::abs(direction.y) > 0.01f) {
        float angle = std::atan2(direction.y, direction.x) * 180.f / M_PI;
        sprite.setRotation(angle + 270.f);
    }
    else {
        sprite.setRotation(90.f);
    }
}

bool Pedestrian::checkCollision(const sf::Vector2f& currentPos, const sf::Vector2f& nextPos, const std::vector<std::vector<sf::Vector2f>>& blockedPolygons, float radius) {
    const int steps = 5;
    for (int i = 1; i <= steps; ++i) {
        float t = i / float(steps);
        sf::Vector2f interpPos = currentPos + (nextPos - currentPos) * t;

        if (CollisionUtils::isInsideBlockedPolygon(interpPos, blockedPolygons)) {
            return true;
        }
    }
    return false;
}

void Pedestrian::draw(sf::RenderTarget& target) {
    target.draw(sprite);
}

sf::Vector2f Pedestrian::getPosition() const {
    return position;
}

void Pedestrian::setPosition(const sf::Vector2f& pos) {
    position = pos;
    sprite.setPosition(pos);
}

void Pedestrian::move(const sf::Vector2f& dir, float dt) {
    position += dir * speed * dt;
}

float Pedestrian::getSpeed() const {
    return speed;
}

float Pedestrian::getCollisionRadius() const {
    return 10.f;
}

void Pedestrian::setRandomDirection() {
    sf::Vector2f newDir;
    do {
        newDir = {
            static_cast<float>((rand() % 3) - 1),
            static_cast<float>((rand() % 3) - 1)
        };
    } while (newDir == sf::Vector2f{ 0.f, 0.f });

    direction = newDir;
    float len = std::sqrt(direction.x * direction.x + direction.y * direction.y);
    if (len > 0.001f) direction /= len;

    updateSprite();
}

void Pedestrian::updateSprite() {
    int left = currentFrame * frameWidth;
    int top = characterRow * frameHeight;
    sprite.setTextureRect(sf::IntRect(left, top, frameWidth, frameHeight));
    sprite.setOrigin(frameWidth / 2.f, frameHeight / 2.f);
    sprite.setPosition(position);
}

sf::FloatRect Pedestrian::getCollisionBounds() const {
    float radius = getCollisionRadius();
    return sf::FloatRect(
        position.x - radius,
        position.y - radius,
        radius * 2.f,
        radius * 2.f
    );
}

void Pedestrian::takeDamage(float amount) {
    if (dying)
        return;
    health -= static_cast<int>(amount);
    if (health < 0)
        health = 0;

    static const std::vector<std::string> hurtSounds = {
        "hurt1", "hurt2", "hurt3", "hurt4"
    };
    SoundManager::getInstance().playRandomSound(hurtSounds, 0.95f, 1.05f);


    if (health == 0) {
        dying = true;
        deathTimer = 0.f;
    }
}

bool Pedestrian::isDead() const {
    return health <= 0;
}

bool Pedestrian::shouldRemove() const
{
    return remove;
}
