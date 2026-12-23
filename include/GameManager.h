#pragma once
#include "Menu.h"
#include <memory>
#include <SFML/Graphics.hpp>
#include <iostream>
#include "Player.h"
#include "HUD.h" 
#include "CarManager.h"
#include "PoliceManager.h"
#include "PedestrianManager.h"
#include "Present.h"
#include "InventoryUI.h"
#include <vector>
#include <string>
#include "BulletPool.h"
#include "PathfindingGrid.h"
#include "Store.h"
#include "QuadTree.h"
#include "PatrolZone.h" 
#include "PauseMenu.h" 
#include "PlayerShooter.h"
#include "Money.h"
#include "Explosion.h"
#include "CarMission.h"
#include "PackageMission.h"
#include <map>
#include "KillMission.h"
#include "SurviveMission.h"
#include "BloodPuddle.h"
#include "Intersection.h"
#include "Crosswalk.h"
#include "RoadNetworkContext.h"
#include "TrafficLightContext.h"
#include "IntersectionManagementContext.h"
#include "RoutingContext.h"
#include <unordered_map>

enum class GameState {
    Menu,
    Playing,
    Inventory,
    Store,
    Paused, 
    Exiting
};


class GameManager {
public:
    GameManager();
    void addBullet(const sf::Vector2f& startPos, const sf::Vector2f& direction,
        BulletType type = BulletType::Default,
        bool fromPlayer = false,
        bool ignoreBlocked = false);

    void createExplosion(const sf::Vector2f& pos, float radius);
    void createBloodPuddle(const sf::Vector2f& pos);
    void run();

    PathfindingGrid* getPathfindingGrid() const;
    CarManager* getCarManager() const { return carManager.get(); }
    BulletPool& getBulletPool() { return bulletPool; }

    const std::vector<PatrolZone>& getPatrolZones() const;
    const std::vector<RoadSegment>& getRoads() const { return roads; }
    const QuadTree<std::vector<sf::Vector2f>>& getBlockedPolyTree() const { return blockedPolyTree; }
    const sf::View& getGameView() const { return gameView; }

    // Phase 0 (traffic system groundwork): intersections and crosswalks are
    // derived/validated data, not yet consulted by any gameplay system -
    // CarManager/PedestrianManager behavior is unchanged. Exposed for the
    // debug overlay (F9) and for later phases to build on.
    const std::vector<Intersection>& getIntersections() const { return intersections; }
    const std::vector<Crosswalk>& getCrosswalks() const { return crosswalks; }
    PedestrianManager* getPedestrianManager() const { return pedestrianManager.get(); }
    Player* getPlayer() const { return player.get(); }

    // Phase 3 (traffic lights): 'intersectionHasTrafficLight' is indexed
    // the same as getIntersections(); 'trafficLights' holds one controller
    // per controlled intersection, keyed by its index. Both are rebuilt
    // fresh in buildTrafficLights() every world reset, same as
    // intersections/crosswalks themselves.
    const std::vector<bool>& getIntersectionHasTrafficLight() const { return intersectionHasTrafficLight; }
    const std::unordered_map<std::size_t, TrafficLightController>& getTrafficLights() const { return trafficLights; }

    // Phase 4 (intersection management): 'intersectionManaged' is
    // indexed the same as getIntersections() - see
    // IntersectionManagementContext's declaration comment on why this is
    // enabled far more broadly than traffic lights. 'intersectionManager'
    // itself is exposed non-const: tests need to drive/inspect its
    // occupancy and queue state directly (e.g. to check queue length or
    // force a conflict), matching how CarManager/GameManager already
    // mutate it every frame via the same reference.
    const std::vector<bool>& getIntersectionManaged() const { return intersectionManaged; }
    IntersectionManager& getIntersectionManager() { return intersectionManager; }

    // Phase 5 (intelligent vehicle routing): 'roadGraph' is built once
    // per world reset (buildRoadGraph(), alongside intersections/traffic
    // lights/IntersectionManager) and never mutated afterward; 'router'
    // is exposed non-const for the same reason intersectionManager is -
    // its route cache is mutated every time a vehicle's route is
    // computed or served from cache, and tests need to inspect/drive it
    // directly (cache size/hits, forcing a specific route).
    const RoadGraph& getRoadGraph() const { return roadGraph; }
    Router& getRouter() { return router; }

    bool isPositionBlocked(const sf::Vector2f& pos) const;

    // Test-only hook: advances the game simulation by 'steps' fixed-size
    // dt increments without touching the window/renderer, so automated
    // tests can deterministically drive pedestrian navigation (crosswalk
    // approach/crossing) without waiting on real time or opening a window.
    void advanceSimulationForTesting(float dt, int steps);

    // Test-only hooks for live visual verification without going through
    // the mouse-driven main menu: simulateRestartForTesting() already
    // reaches a fully populated Playing-state world directly, so a bounded
    // test/smoke-check process can toggle the F9 overlay and render exactly
    // one real frame (same render() the main loop uses) to inspect/capture,
    // then exit - no menu click, no game loop.
    void setIntersectionDebugForTesting(bool show) { m_showIntersectionDebug = show; }
    void renderOneFrameForTesting() { render(); }
    void setGameViewCenterForTesting(const sf::Vector2f& center) { gameView.setCenter(center); }

    // Test-only: widens the game view so a cluster of test-spawned vehicles
    // near a given point all read as "on screen". CarManager::updateImpl's
    // destroy-and-recycle safety net (for any AI vehicle whose speed has
    // dropped near 0 - whether from crosswalk-yielding, which is separately
    // exempted, or from ordinary nearby-vehicle collision-avoidance, which
    // is NOT) only triggers once a vehicle is off-screen; a headless test
    // that never otherwise moves the view would make literally everything
    // "off-screen" and thus eligible for silent destroy-and-respawn
    // elsewhere the instant it stops for any non-crosswalk reason - which
    // would turn a test's held Vehicle* into a dangling reference to
    // whatever unrelated vehicle the pool later reuses that slot for.
    // Pairing this with setGameViewCenterForTesting keeps a test's own
    // vehicles protected exactly as they would be for a real, visible
    // player regardless of why they are momentarily stopped.
    void setGameViewSizeForTesting(const sf::Vector2f& size) { gameView.setSize(size); }

    // Test-only: renders one real frame (same render() the main loop
    // uses - so this exercises the actual, live rendering path, not a
    // reimplementation of it) and reads back the pixel color at the
    // given world-space position, via the same world-to-screen mapping
    // SFML itself uses (sf::RenderWindow::mapCoordsToPixel). Lets a
    // deterministic test assert "this world position rendered as roughly
    // this color" - e.g. a traffic light's lamp - without a human looking
    // at a screenshot. Returns sf::Color::Transparent if the position
    // maps outside the current window (out of view).
    sf::Color capturePixelAtWorldPositionForTesting(const sf::Vector2f& worldPos) {
        render();
        sf::Vector2i pixel = window.mapCoordsToPixel(worldPos, gameView);
        sf::Texture tex;
        tex.create(window.getSize().x, window.getSize().y);
        tex.update(window);
        sf::Image img = tex.copyToImage();
        if (pixel.x < 0 || pixel.y < 0
            || static_cast<unsigned int>(pixel.x) >= img.getSize().x
            || static_cast<unsigned int>(pixel.y) >= img.getSize().y)
            return sf::Color::Transparent;
        return img.getPixel(static_cast<unsigned int>(pixel.x), static_cast<unsigned int>(pixel.y));
    }

    // Diagnostic snapshot of the per-world-instance containers that
    // startGameFullscreen() repopulates on every restart. Used by the
    // regression test (tests/RegressionTests.cpp) to verify repeated
    // deaths/respawns don't duplicate state; safe to call at any time.
    struct WorldStateCounts {
        std::size_t roads = 0;
        std::size_t blockedPolygons = 0;
        std::size_t patrolZones = 0;
        std::size_t missions = 0;
        std::size_t intersections = 0;
        std::size_t crosswalks = 0;
        std::size_t trafficLights = 0;
    };

    // Test-only hook: invokes the same restart path used by the death/respawn
    // flow and the pause menu's "New Game" option, then reports the resulting
    // container sizes so tests can assert they stay bounded across repeated
    // restarts. Does not alter gameplay behavior.
    WorldStateCounts simulateRestartForTesting();

private:
    //function to change the game current position
    void setupPatrolZones();
    // Clears the per-world-instance containers that get fully repopulated by
    // loadCollisionRectsFromJSON/setupPatrolZones/the mission-population loop
    // in startGameFullscreen(). Must run before that repopulation on every
    // restart (death respawn, "New Game"), otherwise each restart appends a
    // fresh copy on top of the previous one instead of replacing it.
    void resetWorldState();
    void processEvents();
    void update(float dt);
    void render();
    void startGameFullscreen();
    void setFullscreen(bool fullscreen);
    void loadCollisionRectsFromJSON(const std::string& filename);
    void buildBlockedPolyTree();
    // Derives intersections from the now-fully-loaded roads list and
    // validates crosswalkRects against it (see IntersectionBuilder). Must
    // run after loadCollisionRectsFromJSON and before anything takes
    // pointers/indices into roads that might outlive this world instance.
    void buildIntersections();
    // Phase 3 (traffic lights): picks a small number of real intersections
    // (ones with both a horizontal and a vertical approach road, i.e. an
    // actual crossing rather than a degenerate one-axis "junction") to
    // control with a TrafficLightController each. Must run after
    // buildIntersections() (needs 'intersections' and 'roads' populated)
    // and is rebuilt fresh on every world reset for the same stale-index
    // reasons as buildIntersections() itself.
    void buildTrafficLights();
    // Phase 4 (intersection management): enables occupancy/right-of-way
    // management at every real intersection (see
    // IntersectionManagementContext's declaration comment on why this is
    // scoped much more broadly than buildTrafficLights() above) and
    // resets the IntersectionManager to a clean slate for this world
    // instance. Must run after buildIntersections() for the same
    // stale-index reasons as buildTrafficLights(), and is rebuilt fresh
    // on every world reset.
    void buildIntersectionManagement();
    void renderIntersectionDebugOverlay(sf::RenderTarget& target);
    void renderTrafficLights(sf::RenderTarget& target);
    void updatePressStartPosition();
    void renderFrozenGame(sf::RenderTarget& target);
    void displayLoadingScreen(const std::string& message, float initialProgress = 0.0f);
    void loadTasks();
    void startNextTask();

   //variables for the view of the game and managing the diferents  
    QuadTree<std::vector<sf::Vector2f>> blockedPolyTree{ sf::FloatRect(0, 0, 4640, 4672) };
    // Phase 1 (pedestrian crosswalk awareness): indices into 'roads', rebuilt
    // in buildIntersections() alongside intersections/crosswalks every world
    // reset. Stores indices (not RoadSegment copies) so query results can be
    // correlated back to Crosswalk::roadIndex - see RoadNetworkContext.h.
    QuadTree<std::size_t> roadQueryTree{ sf::FloatRect(0, 0, 4640, 4672) };
    BulletPool                  bulletPool;
    sf::RenderWindow            window;
    sf::RenderTexture frozenBackgroundTexture;
    sf::View                    gameView;
    sf::View                    m_hudView;
    sf::Sprite mapSprite;
    sf::Sprite frozenBackgroundSprite;
    sf::Texture* mapTexture ;
    GameState                   currentState;
    sf::Clock                   clock;
    sf::Clock missionCompleteClock;
    sf::Clock wastedClock;
    sf::Time                    m_gameTime;
    PauseMenu                   pauseMenu; 
    sf::Text m_pressStartText;
    sf::Text m_taskInstructionText;
    InventoryUI inventoryUI;
    sf::Sound backgroundMusic;
  
    std::map<int, sf::Vector2f> missionDestinations;
   
    //all the main classes mainly opereted 
    std::unique_ptr<Player>     player;
    std::unique_ptr<CarManager> carManager;
    std::unique_ptr<PoliceManager> policeManager;
    std::unique_ptr<PedestrianManager> pedestrianManager;
    std::unique_ptr<PathfindingGrid> pathfindingGrid;
    std::unique_ptr<Menu>       menu;
    std::unique_ptr<HUD>        m_hud;

    //all the storage for all the parts during the running
    std::vector<RoadSegment> roads;
    std::vector<std::vector<sf::Vector2f>> blockedPolygons;
    std::vector<sf::FloatRect> crosswalkRects;   // raw rects parsed from the "crosswalks" Tiled layer
    std::vector<Intersection> intersections;     // derived by buildIntersections()
    std::vector<Crosswalk> crosswalks;           // validated subset of crosswalkRects
    bool m_showIntersectionDebug = false;        // toggled by F9

    // Phase 3 (traffic lights): see getIntersectionHasTrafficLight()/
    // getTrafficLights()'s declaration comments.
    std::vector<bool> intersectionHasTrafficLight;
    std::unordered_map<std::size_t, TrafficLightController> trafficLights;

    // Phase 4 (intersection management): see getIntersectionManaged()/
    // getIntersectionManager()'s declaration comments.
    std::vector<bool> intersectionManaged;
    IntersectionManager intersectionManager;

    // Phase 5 (intelligent vehicle routing): see getRoadGraph()/
    // getRouter()'s declaration comments.
    RoadGraph roadGraph;
    Router router;
    std::vector<std::unique_ptr<Store>> store;
    std::vector<PatrolZone>     m_patrolZones; 
    std::vector<std::unique_ptr<Present>> presents;
    std::vector<std::unique_ptr<Explosion>> explosions;
    std::vector<std::unique_ptr<BloodPuddle>> bloodPuddles;
    std::vector<std::unique_ptr<Mission>> missions;
    std::vector<std::string> m_taskInstructions;
    
    //variables to maintian changes
    bool showWastedScreen;
    bool showMissionComplete;
    bool wasEscapePressedLastFrame ;
    bool isFullscreen;
    bool m_isAwaitingTaskStart;

    int m_playingFrameCount ; 
    int m_prevWantedLevel;
    int freeNpcHits;
    int freeCopHits;
  
    float overSpeedTime ;

    std::size_t m_currentTaskIndex;
   
   
};
