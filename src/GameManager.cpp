#include "GameManager.h"
#include <SFML/Graphics.hpp>
#include <SFML/System/Clock.hpp>
#include <SFML/System/Sleep.hpp>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <iostream>
#include <limits>
#include "CollisionUtils.h"
#include "Constants.h"
#include "GameFactory.h"
#include "InventoryUI.h"
#include "PathfindingGrid.h"
#include "Player.h"
#include "ResourceInitializer.h"
#include "ResourceManager.h"
#include "Slideshow.h"
#include "Vehicle.h"
#include "PoliceCar.h"
#include "SoundManager.h"
#include "Explosion.h"
#include "KillMission.h"
#include "SurviveMission.h"
#include "IntersectionBuilder.h"

using json = nlohmann::json;

//help tool
static float distanceSquared(const sf::Vector2f& p1, const sf::Vector2f& p2)
{
    float dx = p1.x - p2.x;
    float dy = p1.y - p2.y;
    return dx * dx + dy * dy;
}

/*‑‑‑‑‑  ctor  ‑‑‑‑‑*/
GameManager::GameManager()
    : window(sf::VideoMode(WINDOW_WIDTH, WINDOW_HEIGHT), "Top‑Down GTA Clone"),
    m_gameTime(sf::Time::Zero), mapTexture(nullptr), wasEscapePressedLastFrame(false), 
    isFullscreen(false), m_playingFrameCount(0), m_prevWantedLevel(0), showMissionComplete(false),
    showWastedScreen(false), freeNpcHits(0), freeCopHits(0), overSpeedTime(0.f), m_currentTaskIndex(-1), 
    m_isAwaitingTaskStart(false)
{

    frozenBackgroundTexture.create(window.getSize().x, window.getSize().y);
    window.setFramerateLimit(DEFAULT_FPS_LIMIT);

    menu = std::make_unique<Menu>(window);
    currentState = GameState::Menu;

    /* Press‑any‑key overlay */
    try {
        m_pressStartText.setFont(ResourceManager::getInstance().getFont("main"));
        m_pressStartText.setString("Press Enter to start");
        m_pressStartText.setCharacterSize(60);
        m_pressStartText.setFillColor(sf::Color::White);
    }
    catch (const std::exception& e) {
        std::cerr << "Error initializing start text: " << e.what() << '\n';
    }
    updatePressStartPosition();

    // Prepare task instruction text
    try {
        m_taskInstructionText.setFont(ResourceManager::getInstance().getFont("main"));
        m_taskInstructionText.setCharacterSize(40);
        m_taskInstructionText.setFillColor(sf::Color::White);
    }
    catch (const std::exception& e) {
        std::cerr << "Error initializing task text: " << e.what() << '\n';
    }

    loadTasks();

}

/*‑‑‑‑‑  main loop  ‑‑‑‑‑*/
void GameManager::run()
{
    Slideshow slideshow(window, 2.5f);       // לוגו/קרדיטים בהפעלה – אם תרצה

    while (window.isOpen()) {
        float deltaTime = clock.restart().asSeconds();
        processEvents();

        /*‑‑‑ MENU ‑‑‑*/
        if (currentState == GameState::Menu) {
            if (menu->isOptionChosen()) {
                const std::string selected = menu->getSelectedOption();

                /*‑‑‑ Start Game ‑‑‑*/
                if (selected == "Start Game") {
                    sf::Clock loadingClock;
                    slideshow.run();
                    std::cout << "Time to load game resources: "
                        << loadingClock.getElapsedTime().asSeconds() << " s\n";
                    loadingClock.restart();
                    startGameFullscreen();
                    std::cout << "Time for startGameFullscreen setup: "
                        << loadingClock.getElapsedTime().asSeconds() << " s\n";
                    menu->getMenuLoop().stop();
                    SoundManager::getInstance().unregisterExternalSound(&menu->getMenuLoop());

                }
                /*‑‑‑ Exit ‑‑‑*/
                else if (selected == "Exit") {
                    window.close();
                }
            }

            /* ציור התפריט */
            if (currentState == GameState::Menu) {
                window.clear();
                menu->draw();
                window.display();
            }
        }

        /*‑‑‑ PLAYING ‑‑‑*/
        else if (currentState == GameState::Playing) {
            update(deltaTime);
            render();
#ifdef DEBUG_TIMING
            if (m_playingFrameCount < 10) m_playingFrameCount++;
#endif
        }

        /*--- PAUSED ---*/
        else if (currentState == GameState::Paused) {
            // No game world updates. Only pause menu updates (if any) and drawing.
            pauseMenu.update(deltaTime); // For potential animations in menu

            window.clear(); // Clear window or draw the frozen background
            window.setView(window.getDefaultView()); // Use default view for UI
            window.draw(frozenBackgroundSprite); // Draw the captured game screen
            pauseMenu.draw(window); // Draw the pause menu on top
            window.display();
        }

        /*‑‑‑ INVENTORY ‑‑‑*/
        else if (currentState == GameState::Inventory) {
            window.clear();
            window.setView(window.getDefaultView());
            inventoryUI.handleInput(*player, player->getInventory(), window);
            window.draw(frozenBackgroundSprite);
            inventoryUI.draw(window, player->getInventory());
            window.display();
        }

        /*‑‑‑ STORE ‑‑‑*/
        else if (currentState == GameState::Store) {
            window.clear();
            window.setView(window.getDefaultView());

            for (auto& storePtr : store) {
                if (storePtr->getPlayerClose()) storePtr->open(*player);
                storePtr->handleInput(*player, window);
            }
            window.draw(frozenBackgroundSprite);

            for (auto& storePtr : store) storePtr->drawUI(window);
            window.display();
        }
    }
}


void GameManager::processEvents() {
    sf::Event event;
    while (window.pollEvent(event)) {
        if (event.type == sf::Event::Closed)
            window.close();

        if (event.type == sf::Event::Resized) {
            float w = static_cast<float>(event.size.width);
            float h = static_cast<float>(event.size.height);
            window.setView(sf::View(sf::FloatRect(0.f, 0.f, w, h)));

            if (m_hud) m_hud->updateElementPositions(w, h);
            updatePressStartPosition();
        }

        // Escape key release: reset flag
        if (event.type == sf::Event::KeyReleased && event.key.code == sf::Keyboard::Escape) {
            wasEscapePressedLastFrame = false;
        }

        if (event.type == sf::Event::KeyPressed) {
            if (m_isAwaitingTaskStart) {
                if (event.key.code == sf::Keyboard::Enter) {
                    m_isAwaitingTaskStart = false;
                    if (m_currentTaskIndex < missions.size()) {
                        if (player)
                            player->setWantedLevel(static_cast<int>(m_currentTaskIndex + 1));
                        if (player)
                            player->resetMissionKills();
                        missions[m_currentTaskIndex]->start();
                    }
                    else {
                        m_currentTaskIndex++;
                    }
                    continue; // Skip other handling while task screen is active
                }
            }

            if (event.key.code == sf::Keyboard::F11)
                setFullscreen(!isFullscreen);

            // Debug overlay: detected intersections (ID/bounds/connected
            // roads) and crosswalks. Phase 0 groundwork only - purely
            // visual, no effect on gameplay.
            if (event.key.code == sf::Keyboard::F9)
                m_showIntersectionDebug = !m_showIntersectionDebug;

            // ESC - toggle pause menu only on fresh press
            if (event.key.code == sf::Keyboard::Escape && !wasEscapePressedLastFrame) {
                wasEscapePressedLastFrame = true;

                if (currentState == GameState::Playing) {
                    frozenBackgroundTexture.clear();
                    frozenBackgroundTexture.setView(gameView);
                    renderFrozenGame(frozenBackgroundTexture);
                    frozenBackgroundTexture.display();
                    frozenBackgroundSprite.setTexture(frozenBackgroundTexture.getTexture());
                    frozenBackgroundSprite.setPosition(0, 0);
                    frozenBackgroundSprite.setScale(
                        float(window.getSize().x) / frozenBackgroundTexture.getSize().x,
                        float(window.getSize().y) / frozenBackgroundTexture.getSize().y
                    );

                    currentState = GameState::Paused;
                    pauseMenu.open();
                    std::cout << "Game Paused. Opening Pause Menu." << std::endl;
                }
                else if (currentState == GameState::Paused) {
                    // Let pauseMenu handle internal logic (ESC inside)
                }
                else if (currentState == GameState::Inventory || currentState == GameState::Store) {
                    for (auto& s : store) {
                        s->setIsOpen(false);
                        s->setPlayerClose(false);
                    }
                    currentState = GameState::Playing;
                    m_playingFrameCount = 0;
                }
            }

            // Inventory / Store logic
            else if (currentState == GameState::Playing &&
                (event.key.code == sf::Keyboard::I || event.key.code == sf::Keyboard::E)) {

                frozenBackgroundTexture.clear();
                frozenBackgroundTexture.setView(gameView);
                renderFrozenGame(frozenBackgroundTexture);
                frozenBackgroundTexture.display();
                frozenBackgroundSprite.setTexture(frozenBackgroundTexture.getTexture());
                frozenBackgroundSprite.setPosition(0, 0);
                frozenBackgroundSprite.setScale(
                    float(window.getSize().x) / frozenBackgroundTexture.getSize().x,
                    float(window.getSize().y) / frozenBackgroundTexture.getSize().y
                );

                m_playingFrameCount = 0;
                if (event.key.code == sf::Keyboard::I) {
                    currentState = GameState::Inventory;
                }
                else if (event.key.code == sf::Keyboard::E) {
                    for (auto& s : store) {
                        if (s->getPlayerClose()) {
                            currentState = GameState::Store;
                            break;
                        }
                    }
                }
            }
            // Quick Map access
            else if (currentState == GameState::Playing && event.key.code == sf::Keyboard::M) {
                frozenBackgroundTexture.clear();
                frozenBackgroundTexture.setView(gameView);
                renderFrozenGame(frozenBackgroundTexture);
                frozenBackgroundTexture.display();
                frozenBackgroundSprite.setTexture(frozenBackgroundTexture.getTexture());
                frozenBackgroundSprite.setPosition(0, 0);
                frozenBackgroundSprite.setScale(
                    float(window.getSize().x) / frozenBackgroundTexture.getSize().x,
                    float(window.getSize().y) / frozenBackgroundTexture.getSize().y
                );

                currentState = GameState::Paused;
                pauseMenu.open();
                if (player && mapTexture) {
                    pauseMenu.prepareMapScreen(*mapTexture, player->getPosition(), window.getSize(), missionDestinations);
                }
                m_playingFrameCount = 0;
            }
            // Enter / Exit vehicle
            if (currentState == GameState::Playing && event.key.code == sf::Keyboard::F) {
                if (player && carManager) {
                    if (player->isInVehicle()) {
                        Vehicle* currentVehicle = player->getCurrentVehicle();
                        player->exitVehicle();
                        if (currentVehicle) currentVehicle->setDriver(nullptr);
                    }
                    else {
                        Vehicle* closestOverallVehicle = nullptr;
                        float minOverallDistanceSq = std::numeric_limits<float>::max();
                        sf::Vector2f playerPos = player->getPosition();
                        const float enterRadiusSq = 75.f * 75.f;

                        if (carManager) {
                            for (auto& carPtr : carManager->getVehicles()) {
                                Vehicle* car = carPtr;
                                if (car->getDriver() == nullptr) {
                                    float distSq = distanceSquared(playerPos, car->getPosition());
                                    if (distSq < enterRadiusSq && distSq < minOverallDistanceSq) {
                                        minOverallDistanceSq = distSq;
                                        closestOverallVehicle = car;
                                    }
                                }
                            }
                        }

                        if (policeManager) {
                            for (const auto& pc : policeManager->getPoliceCars()) {
                                PoliceCar* policeCar = pc.get();
                                if (policeCar->getDriver() == nullptr && !policeCar->hasOfficerInside()) {
                                    float distSq = distanceSquared(playerPos, policeCar->getPosition());
                                    if (distSq < enterRadiusSq && distSq < minOverallDistanceSq) {
                                        if (player->getWantedLevel() >= 3)
                                            continue;
                                        minOverallDistanceSq = distSq;
                                        closestOverallVehicle = policeCar;
                                    }
                                }
                            }
                        }

                        if (closestOverallVehicle) {
                            PoliceCar* policeCar = dynamic_cast<PoliceCar*>(closestOverallVehicle);
                            if (policeCar && player->getWantedLevel() < 3) {
                                if (!policeCar->getPlyrCausedWantedIncrease()) {
                                    player->setWantedLevel(3);
                                    policeCar->setPlyrCausedWantedIncrease(true);
                                }
                                policeCar->setIsAmbient(false);
                            }
                            player->enterVehicle(closestOverallVehicle);
                            closestOverallVehicle->setDriver(player.get());
                            if (policeCar)
                                policeCar->setIsStatic(false);
                        }
                    }
                }
            }
        }

        // MENU / PAUSED states
        if (currentState == GameState::Menu) {
            menu->update(event);
        }
        else if (currentState == GameState::Paused) {
            backgroundMusic.setVolume(SoundManager::getInstance().isMuted() ? 0.f : SoundManager::getInstance().getVolume());
            pauseMenu.handleEvent(event);
            PauseMenu::MenuAction action = pauseMenu.getAndClearAction();

            if (action == PauseMenu::MenuAction::RequestNewGame) {
                m_currentTaskIndex = -1;
                startGameFullscreen();
            }
            else if (action == PauseMenu::MenuAction::RequestOpenMap) {
                if (player && mapTexture) {
                    pauseMenu.prepareMapScreen(*mapTexture, player->getPosition(), window.getSize(), missionDestinations);
                }
                else {
                    std::cerr << "GameManager: Cannot open map. Player or mapTexture missing." << std::endl;
                }
            }
            else if (action == PauseMenu::MenuAction::RequestOpenStats) {
                if (player) {
                    PauseMenu::PlayerGameStats stats;
                    stats.gameTime = m_gameTime;
                    stats.kills = player->getKills();
                    stats.money = player->getMoney();
                    stats.wantedLevel = player->getWantedLevel();
                    stats.collectedWeapons = player->getInventory().getCollectedWeaponNames();
                    pauseMenu.prepareStatsScreen(stats);
                }
                else {
                    std::cerr << "GameManager: Cannot open stats. Player missing." << std::endl;
                }
            }
            else if (action == PauseMenu::MenuAction::Exit) {
                backgroundMusic.stop();
                SoundManager::getInstance().unregisterExternalSound(&backgroundMusic);

                window.close();
            }
            else {
                if (!pauseMenu.isOpen() && currentState == GameState::Paused) {
                    currentState = GameState::Playing;
                    std::cout << "Resuming Game from Pause Menu." << std::endl;
                    m_playingFrameCount = 0;
                }
            }
        }
    }
}



void GameManager::renderFrozenGame(sf::RenderTarget& target) {
    target.draw(mapSprite);
    for (auto& blood : bloodPuddles)
        blood->draw(target);
    player->draw(target);

   

    if (carManager)
        carManager->draw(target);
    if (policeManager)
        policeManager->draw(target);
    if (pedestrianManager)
        pedestrianManager->draw(target);
    for (auto& present : presents)
        present->draw(target);

    for (auto& s : store)
        s->drawUI(target);
    for (const auto& bullet_ptr : bulletPool.getAllBullets()) { // Draw bullets from pool
        if (bullet_ptr->isActive()) {
            bullet_ptr->draw(target);
        }
    }
    for (auto& exp : explosions)
        exp->draw(target);
}

void GameManager::update(float dt) {
#ifdef DEBUG_TIMING
    sf::Clock frameTimer;
    bool timeThisFrame = (currentState == GameState::Playing && m_playingFrameCount < 10);
#endif

    // --- 1. Update player (always runs to catch first input) ---
    if (!player) return;
    player->update(dt, blockedPolygons);

    // --- 2. If game started, update systems ---
    if (!m_isAwaitingTaskStart) {
        m_gameTime += sf::seconds(dt * GAME_TIME_SCALE);

        // Phase 3 (traffic lights): advance every controlled intersection's
        // phase cycle before anything this frame reads its state, so both
        // carManager and pedestrianManager below see the same, current phase.
        for (auto& [idx, controller] : trafficLights) {
            controller.update(dt);
        }

        // Phase 4 (intersection management): clears the live occupancy
        // snapshot for every intersection before anything this frame
        // records or consults it (see IntersectionManager's declaration
        // comment on why occupancy is always recomputed from scratch
        // rather than carried over between frames).
        intersectionManager.beginFrame();

        // Phase 3: per-crosswalk crossing permission - true (the default,
        // covering every crosswalk not at a controlled intersection) means
        // a pedestrian may freely start crossing; false means either its
        // road's vehicle direction currently has the green/yellow, or
        // (TrafficLightController::isSafeToCrossForDirection) it's the
        // specific all-red clearance phase immediately before that same
        // direction's own green - not safe to step out into even though
        // it reads Red at this exact instant, since there's only the
        // brief clearance window left before vehicles there move again.
        std::vector<bool> crosswalkPermitsCrossing(crosswalks.size(), true);
        for (std::size_t i = 0; i < crosswalks.size(); ++i) {
            int interIdx = crosswalks[i].intersectionIndex;
            if (interIdx < 0 || static_cast<std::size_t>(interIdx) >= intersectionHasTrafficLight.size()
                || !intersectionHasTrafficLight[static_cast<std::size_t>(interIdx)])
                continue;
            if (crosswalks[i].roadIndex >= roads.size())
                continue;
            auto it = trafficLights.find(static_cast<std::size_t>(interIdx));
            if (it == trafficLights.end())
                continue;
            crosswalkPermitsCrossing[i] = it->second.isSafeToCrossForDirection(roads[crosswalks[i].roadIndex].direction);
        }

        if (carManager) {
            // Phase 2 (vehicle crosswalk yielding): occupancy reflects
            // pedestrian positions/states as of the end of the previous
            // frame (pedestrianManager->update() for *this* frame hasn't
            // run yet below) - acceptable staleness for a reactive yield
            // check at pedestrian walking speeds, and avoids reordering
            // carManager/pedestrianManager relative to policeManager's
            // update in between, which already existed before Phase 2.
            if (pedestrianManager) {
                std::vector<bool> crosswalkOccupied = pedestrianManager->getCrosswalkOccupancy(crosswalks);
                carManager->update(dt, blockedPolygons, gameView,
                    RoadNetworkContext{ roads, crosswalks, roadQueryTree }, crosswalkOccupied,
                    TrafficLightContext{ intersections, intersectionHasTrafficLight, trafficLights },
                    IntersectionManagementContext{ intersections, intersectionManaged, intersectionManager },
                    RoutingContext{ roadGraph, router });
            }
            else {
                carManager->update(dt, blockedPolygons, gameView);
            }
        }

        if (policeManager) {
            for (const auto& p : policeManager->getPoliceOfficers()) {
                if (p->isDead() && !p->getBloodSpawned()) {
                    createBloodPuddle(p->getPosition());
                    p->setBloodSpawned(true);
                }
                if (p->isDead() && !p->getMoneyDropped()) {
                    p->setMoneyDropped(true);
                    player->incrementCopKills();
                    auto money = std::make_unique<Money>(
                        ResourceManager::getInstance().getTexture("Money"), p->getPosition());
                    money->setTempMoney(true);
                    presents.push_back(std::move(money));
                }
            }
            policeManager->update(dt, *player, blockedPolygons);
        }



        if (pedestrianManager)
            for (auto& ped : pedestrianManager->getPedestrians()) {
                if (ped->isDead() && !ped->getBloodSpawned()) {
                    createBloodPuddle(ped->getPosition());
                    ped->setBloodSpawned(true);
                }
                if (ped->isDead() && !ped->getMoneyDropped()) {
                    ped->setMoneyDropped(true);
                    player->incrementNpcKills();
                    auto money = std::make_unique<Money>(
                        ResourceManager::getInstance().getTexture("Money"), ped->getPosition());
                    money->setTempMoney(true);
                    presents.push_back(std::move(money));
                }

            }
        pedestrianManager->update(dt, blockedPolygons, RoadNetworkContext{ roads, crosswalks, roadQueryTree },
            crosswalkPermitsCrossing);

        for (size_t i = 0; i < presents.size(); ) {
            presents[i]->update(dt, blockedPolygons);
            if (auto money = dynamic_cast<Money*>(presents[i].get())) {
                if (money->getTempMoney() && money->isExpired()) {
                    presents.erase(presents.begin() + i);
                    continue;
                }
            }
            i++;
        }
        if (m_currentTaskIndex < missions.size()) {
            missions[m_currentTaskIndex]->update(dt, *player);
            if (!showMissionComplete && missions[m_currentTaskIndex]->isCompleted()) {
                std::cout << "compklete";
                showMissionComplete = true;
                missionCompleteClock.restart();
                SoundManager::getInstance().playSound("mission_complete");
            }
        }
        // Hide the "Mission Completed" text after five seconds
        if (showMissionComplete && missionCompleteClock.getElapsedTime().asSeconds() > 5.f) {
            showMissionComplete = false;
        }
        if (!showWastedScreen && player->getHealth() <= 0) {
            showWastedScreen = true;
            wastedClock.restart();
            SoundManager::getInstance().playSound("wasted");
        }
        if (showWastedScreen && wastedClock.getElapsedTime().asSeconds() > 5.f) {
            showWastedScreen = false;
            if (player) {
                bool diedInMission =
                    m_currentTaskIndex < missions.size() &&
                    missions[m_currentTaskIndex]->getState() == MissionState::InProgress;

                player->resetAfterDeath();
                player->setPosition({ 100.f, 100.f });

                if (diedInMission && m_currentTaskIndex > 0) {
                    --m_currentTaskIndex;      // rollback only when death happened during a mission
                }
            }
            startGameFullscreen();             // restart the game view
        }
        if (m_currentTaskIndex < missions.size() && missions[m_currentTaskIndex]->isCompleted() &&
            missionCompleteClock.getElapsedTime().asSeconds() > MISSION_NEXT_TASK_DELAY &&
            !m_isAwaitingTaskStart) {
            startNextTask();
        }



        std::vector<Pedestrian*> npcPtrs;
        if (pedestrianManager) {
            for (const auto& up : pedestrianManager->getPedestrians())
                npcPtrs.push_back(up.get());
        }
        std::vector<Police*> policePtrs;
        if (policeManager) {
            for (const auto& p : policeManager->getPoliceOfficers()) {

                policePtrs.push_back(p.get());
            }
        }

        std::vector<Vehicle*> carPtrs;
        if (carManager) {
            for (auto& vPtr : carManager->getVehicles())
                carPtrs.push_back(vPtr);
        }

        static float meleeCooldown = 0.f;
        if (meleeCooldown > 0.f)
            meleeCooldown -= dt;

        if (!player->isInVehicle() && meleeCooldown <= 0.f &&
            sf::Keyboard::isKeyPressed(sf::Keyboard::Space) &&
            player->getCurrentWeaponName() == "Fists") {

            sf::Vector2f pPos = player->getPosition();

            for (auto* npc : npcPtrs) {
                if (npc && !npc->isDead()) {
                    sf::Vector2f nPos = npc->getPosition();
                    float dx = nPos.x - pPos.x;
                    float dy = nPos.y - pPos.y;
                    if (dx * dx + dy * dy <= BATON_MELEE_RANGE * BATON_MELEE_RANGE) {
                        npc->takeDamage(BATON_DAMAGE);
                        if (m_currentTaskIndex >= missions.size()) {
                            freeNpcHits++;
                        }
                    }
                }
            }

            for (auto* cop : policePtrs) {
                if (cop && !cop->isDead()) {
                    sf::Vector2f cPos = cop->getPosition();
                    float dx = cPos.x - pPos.x;
                    float dy = cPos.y - pPos.y;
                    if (dx * dx + dy * dy <= BATON_MELEE_RANGE * BATON_MELEE_RANGE) {
                        cop->takeDamage(BATON_DAMAGE);
                        if (m_currentTaskIndex >= missions.size()) {
                            freeCopHits++;
                        }
                    }
                }
            }

            meleeCooldown = BATON_MELEE_RATE;
        }

        player->getShooter().update(dt, blockedPolygons, npcPtrs, policePtrs, carPtrs, *player);
        for (auto& blood : bloodPuddles)
            blood->update(dt, blockedPolygons);
        for (auto& exp : explosions)
            exp->update(dt, blockedPolygons);
        explosions.erase(std::remove_if(explosions.begin(), explosions.end(),
            [](const std::unique_ptr<Explosion>& e) { return e->isFinished(); }), explosions.end());

        if (player->isInVehicle()) {
            Vehicle* v = player->getCurrentVehicle();
            if (v && v->getSpeed() >= 100.f) {
                overSpeedTime += dt;
            }
            else {
                overSpeedTime = 0.f;
            }
        }
        else {
            overSpeedTime = 0.f;
        }

        if (m_currentTaskIndex >= missions.size()) {
            if (freeNpcHits > 5) {
                int wl = std::min(5, player->getWantedLevel() + 1);
                player->setWantedLevel(wl);
                freeNpcHits = 0;
            }
            if (freeCopHits > 3) {
                int wl = std::min(5, player->getWantedLevel() + 1);
                player->setWantedLevel(wl);
                freeCopHits = 0;
            }
            if (overSpeedTime >= 20.f) {
                int wl = std::min(5, player->getWantedLevel() + 1);
                player->setWantedLevel(wl);
                overSpeedTime = 0.f;
            }
        }

        // Vehicle-to-Vehicle collision (Player-driven vs AI)
        if (player->isInVehicle() && carManager) {
            Vehicle* playerVehicle = player->getCurrentVehicle();
            if (playerVehicle) {
                sf::FloatRect playerBounds = playerVehicle->getSprite().getGlobalBounds();
                for (auto& aiVehiclePtr : carManager->getVehicles()) {
                    Vehicle& aiVehicle = *aiVehiclePtr;
                    if (&aiVehicle == playerVehicle || aiVehicle.hasDriver())
                        continue;
                    if (playerBounds.intersects(aiVehicle.getSprite().getGlobalBounds())) {
                        playerVehicle->stopForSeconds(1.f);
                        aiVehicle.stopForSeconds(1.f);
                    }
                }
            }
        }
        if (policeManager && pedestrianManager) {
            for (const auto& car : policeManager->getPoliceCars()) {
                for (const auto& ped : pedestrianManager->getPedestrians()) {
                    car->attemptRunOverPedestrian(*ped);
                }
            }
            for (const auto& tank : policeManager->getPoliceTanks()) {
                for (const auto& ped : pedestrianManager->getPedestrians()) {
                    tank->attemptRunOverPedestrian(*ped);
                }
                if (carManager) {
                    for (auto& vPtr : carManager->getVehicles()) {
                        tank->attemptRunOverVehicle(*vPtr);
                    }
                }
                //if (player->isInVehicle()) {
                //    tank->attemptRunOverVehicle(*player->getCurrentVehicle());
                //}
            }
        }


    }

    // --- 3. Camera follow player or vehicle ---
    sf::Vector2f focusPosition = player->isInVehicle() && player->getCurrentVehicle()
        ? player->getCurrentVehicle()->getPosition()
        : player->getPosition();

    sf::Vector2f viewSize = gameView.getSize();
    float halfW = std::min(viewSize.x * 0.5f, MAP_WIDTH * 0.5f);
    float halfH = std::min(viewSize.y * 0.5f, MAP_HEIGHT * 0.5f);

    sf::Vector2f newCenter = focusPosition;
    newCenter.x = std::clamp(newCenter.x, halfW, MAP_WIDTH - halfW);
    newCenter.y = std::clamp(newCenter.y, halfH, MAP_HEIGHT - halfH);
    gameView.setCenter(newCenter);

    // --- 4. Collision with presents ---
    for (auto& present : presents) {
        if (!present->isCollected()) {
            sf::CircleShape playerCircle = player->getCollisionCircle();
            sf::Transform t = present->getSprite().getTransform();
            sf::FloatRect lb = present->getSprite().getLocalBounds();
            std::vector<sf::Vector2f> presentPoly = {
                t.transformPoint({lb.left, lb.top}),
                t.transformPoint({lb.left + lb.width, lb.top}),
                t.transformPoint({lb.left + lb.width, lb.top + lb.height}),
                t.transformPoint({lb.left, lb.top + lb.height})
            };
            if (CollisionUtils::circleIntersectsPolygon(playerCircle.getPosition(), playerCircle.getRadius(), presentPoly)) {
                player->onCollision(*present);  // Double Dispatch
            }
        }
    }


    // --- 5. HUD Update ---
    if (m_hud && currentState == GameState::Playing) {
        PlayerData data;
        data.money = player->getMoney();
        data.health = player->getHealth();
        data.armor = player->getArmor();
        data.weaponName = player->getCurrentWeaponName();
        data.currentAmmo = player->getCurrentAmmo(data.weaponName);
        data.maxAmmo = player->getMaxAmmo();

        m_hud->update(data, player->getWantedLevel(), m_gameTime);
        int wantedLevel = player->getWantedLevel();
        if (wantedLevel > 0) {
            if (wantedLevel >= 1 && m_prevWantedLevel == 0) {
                SoundManager::getInstance().playSound("dispatch");
            }
            //float vol = std::min(100.f, wantedLevel * 20.f);
           // SoundManager::getInstance().playWantedLoop(vol);
        }
        else {
            SoundManager::getInstance().stopWantedLoop();
        }
        m_prevWantedLevel = wantedLevel;
    }

    // --- 6. Store Proximity Check ---
    for (auto& s : store) {
        float distSq = distanceSquared(player->getPosition(), s->getPosition());
        s->setPlayerClose(distSq < STORE_INTERACT_RADIUS * STORE_INTERACT_RADIUS);
    }

    // --- 7. Frame Timing Debug ---
#ifdef DEBUG_TIMING
    if (timeThisFrame) {
        sf::Time updateTime = frameTimer.getElapsedTime();
        std::cout << "Frame " << m_playingFrameCount << " update time: " << updateTime.asSeconds() << "s\n";
    }
#endif
}


void GameManager::render() {
#ifdef DEBUG_TIMING
    sf::Clock frameTimer;
    bool timeThisFrame = (currentState == GameState::Playing && m_playingFrameCount < 10);
#endif

    window.clear(sf::Color::Black);
    window.setView(gameView);
    window.draw(mapSprite);
    for (auto& blood : bloodPuddles)
        blood->draw(window);
    player->draw(window);

   
    

    if (carManager)
        carManager->draw(window);
    renderTrafficLights(window);
    if (policeManager)
        policeManager->draw(window);
    if (pedestrianManager)
        pedestrianManager->draw(window);
    for (auto& present : presents)
        present->draw(window);

    for (const auto& bullet_ptr : bulletPool.getAllBullets()) { // Draw bullets from pool
        if (bullet_ptr->isActive()) {
            bullet_ptr->draw(window);
        }
    }
    for (auto& exp : explosions)
        exp->draw(window);

    for (auto& s : store) {
        s->drawUI(window);

    }




    for (auto& s : store) {
        if (s->getPlayerClose())
            window.draw(*s->getHintTextIfClose());
    }

    if (m_showIntersectionDebug)
        renderIntersectionDebugOverlay(window);

    window.setView(window.getDefaultView());
    if (m_hud)
        m_hud->draw(window);
    if (m_isAwaitingTaskStart) {
        sf::RectangleShape overlay(sf::Vector2f(window.getSize()));
        overlay.setFillColor(sf::Color(0, 0, 0, 150));
        window.draw(overlay);
        window.draw(m_taskInstructionText);
        window.draw(m_pressStartText);
    }

    if (showMissionComplete) {
        sf::RectangleShape overlay(sf::Vector2f(window.getSize()));
        overlay.setFillColor(sf::Color(0, 0, 0, 150));
        window.draw(overlay);
        sf::Text doneText = m_pressStartText;
        doneText.setCharacterSize(100);
        doneText.setString("Mission Completed");
        doneText.setFillColor(sf::Color::Green);
        sf::FloatRect rect = doneText.getLocalBounds();
        doneText.setOrigin(rect.left + rect.width / 2.f, rect.top + rect.height / 2.f);
        doneText.setPosition(window.getSize().x / 2.f, window.getSize().y / 2.f);
        window.draw(doneText);
    }
    if (showWastedScreen) {
        sf::RectangleShape overlay(sf::Vector2f(window.getSize()));
        overlay.setFillColor(sf::Color(0, 0, 0, 150));
        window.draw(overlay);
        sf::Text wastedText = m_pressStartText;
        wastedText.setCharacterSize(100);
        wastedText.setString("WASTED");
        wastedText.setFillColor(sf::Color::Red);
        sf::FloatRect rect = wastedText.getLocalBounds();
        wastedText.setOrigin(rect.left + rect.width / 2.f, rect.top + rect.height / 2.f);
        wastedText.setPosition(window.getSize().x / 2.f, window.getSize().y / 2.f);
        window.draw(wastedText);
    }



    window.display();

#ifdef DEBUG_TIMING
    if (timeThisFrame) {
        sf::Time renderTime = frameTimer.getElapsedTime();
        std::cout << "Frame " << m_playingFrameCount << " render time: " << renderTime.asSeconds() << "s\n";
    }
#endif

}

void GameManager::renderTrafficLights(sf::RenderTarget& target) {
    // Always drawn (not gated behind m_showIntersectionDebug/F9) - these are
    // part of the actual game world, the same as roads or crosswalks,
    // unlike the debug-only overlay below which additionally shows the
    // underlying phase/timer as text.
    auto colorFor = [](SignalState s) {
        switch (s) {
        case SignalState::Green:  return sf::Color(0, 220, 0);
        case SignalState::Yellow: return sf::Color(230, 200, 0);
        default:                 return sf::Color(220, 30, 30);
        }
    };

    for (const auto& [idx, controller] : trafficLights) {
        if (idx >= intersections.size())
            continue;
        sf::Vector2f center = intersections[idx].center;

        // Two lamps per controlled intersection - one per conflicting
        // axis group - offset from center so both are visible at once
        // rather than drawing one on top of the other.
        sf::CircleShape verticalLamp(10.f);
        verticalLamp.setOrigin(10.f, 10.f);
        verticalLamp.setFillColor(colorFor(controller.getVerticalState()));
        verticalLamp.setOutlineColor(sf::Color::Black);
        verticalLamp.setOutlineThickness(2.f);
        verticalLamp.setPosition(center + sf::Vector2f(-20.f, -35.f));
        target.draw(verticalLamp);

        sf::CircleShape horizontalLamp(10.f);
        horizontalLamp.setOrigin(10.f, 10.f);
        horizontalLamp.setFillColor(colorFor(controller.getHorizontalState()));
        horizontalLamp.setOutlineColor(sf::Color::Black);
        horizontalLamp.setOutlineThickness(2.f);
        horizontalLamp.setPosition(center + sf::Vector2f(20.f, -35.f));
        target.draw(horizontalLamp);
    }
}

void GameManager::renderIntersectionDebugOverlay(sf::RenderTarget& target) {
    sf::Font* font = nullptr;
    try {
        font = &ResourceManager::getInstance().getFont("main");
    }
    catch (const std::exception&) {
        font = nullptr; // draw shapes without labels rather than fail the frame
    }

    const sf::Color intersectionColor(255, 0, 255, 200);   // magenta: intersections
    const sf::Color crosswalkColor(255, 255, 0, 220);      // yellow: crosswalks
    const sf::Color linkColor(0, 255, 255, 150);           // cyan: intersection<->road/crosswalk links

    for (const auto& inter : intersections) {
        for (std::size_t roadIdx : inter.approachRoadIndices) {
            if (roadIdx >= roads.size())
                continue; // defensive: should never happen, see buildIntersections()
            sf::Vector2f roadCenter(
                roads[roadIdx].bounds.left + roads[roadIdx].bounds.width / 2.f,
                roads[roadIdx].bounds.top + roads[roadIdx].bounds.height / 2.f);
            sf::Vertex line[] = {
                sf::Vertex(inter.center, linkColor),
                sf::Vertex(roadCenter, linkColor)
            };
            target.draw(line, 2, sf::Lines);
        }

        sf::RectangleShape box(sf::Vector2f(inter.bounds.width, inter.bounds.height));
        box.setPosition(inter.bounds.left, inter.bounds.top);
        box.setFillColor(sf::Color::Transparent);
        box.setOutlineColor(intersectionColor);
        box.setOutlineThickness(2.f);
        target.draw(box);

        sf::CircleShape dot(5.f);
        dot.setOrigin(5.f, 5.f);
        dot.setPosition(inter.center);
        dot.setFillColor(intersectionColor);
        target.draw(dot);

        if (font) {
            sf::Text label("ID:" + std::to_string(inter.id)
                + " roads:" + std::to_string(inter.approachRoadIndices.size())
                + " xwalks:" + std::to_string(inter.crosswalkIndices.size()),
                *font, 14);
            label.setPosition(inter.center.x + 8.f, inter.center.y - 20.f);
            label.setFillColor(sf::Color::White);
            label.setOutlineColor(sf::Color::Black);
            label.setOutlineThickness(1.f);
            target.draw(label);
        }
    }

    for (const auto& cw : crosswalks) {
        sf::RectangleShape box(sf::Vector2f(cw.bounds.width, cw.bounds.height));
        box.setPosition(cw.bounds.left, cw.bounds.top);
        box.setFillColor(sf::Color(255, 255, 0, 60));
        box.setOutlineColor(crosswalkColor);
        box.setOutlineThickness(2.f);
        target.draw(box);

        if (cw.intersectionIndex >= 0 && static_cast<std::size_t>(cw.intersectionIndex) < intersections.size()) {
            sf::Vector2f cwCenter(cw.bounds.left + cw.bounds.width / 2.f, cw.bounds.top + cw.bounds.height / 2.f);
            sf::Vertex line[] = {
                sf::Vertex(cwCenter, linkColor),
                sf::Vertex(intersections[static_cast<std::size_t>(cw.intersectionIndex)].center, linkColor)
            };
            target.draw(line, 2, sf::Lines);
        }
    }

    // Phase 1: pedestrian navigation states. Only non-Wandering pedestrians
    // are marked - with hundreds of pedestrians on the map, labeling every
    // one of them (almost always Wandering) would make the overlay useless
    // clutter; the interesting cases are exactly the ones actively
    // interacting with a crosswalk/road.
    if (pedestrianManager) {
        const sf::Color approachColor(0, 200, 255, 220);  // light blue: approaching a crosswalk
        const sf::Color crossColor(0, 255, 0, 220);       // green: crossing
        const sf::Color exitColor(255, 120, 0, 220);      // orange: exiting a road it was found on

        for (const auto& ped : pedestrianManager->getPedestrians()) {
            PedestrianNavState state = ped->getNavState();
            if (state == PedestrianNavState::Wandering)
                continue;

            sf::Color color = approachColor;
            std::string label = "Approaching";
            if (state == PedestrianNavState::Crossing) { color = crossColor; label = "Crossing"; }
            else if (state == PedestrianNavState::ExitingRoad) { color = exitColor; label = "ExitingRoad"; }

            sf::Vector2f pos = ped->getPosition();
            sf::CircleShape marker(6.f);
            marker.setOrigin(6.f, 6.f);
            marker.setPosition(pos);
            marker.setFillColor(sf::Color::Transparent);
            marker.setOutlineColor(color);
            marker.setOutlineThickness(2.f);
            target.draw(marker);

            if (font) {
                sf::Text text(label, *font, 12);
                text.setPosition(pos.x + 8.f, pos.y - 14.f);
                text.setFillColor(color);
                text.setOutlineColor(sf::Color::Black);
                text.setOutlineThickness(1.f);
                target.draw(text);
            }
        }
    }

    // Phase 2: vehicles currently yielding for an occupied crosswalk. Only
    // yielding vehicles are marked, for the same clutter reason as
    // pedestrians above - most vehicles most of the time are just driving.
    if (carManager) {
        const sf::Color yieldColor(255, 60, 60, 230); // red: stopped for a crosswalk
        for (const auto* vehicle : carManager->getVehicles()) {
            if (!vehicle->isActive() || !vehicle->isYieldingForCrosswalk())
                continue;

            sf::Vector2f pos = vehicle->getPosition();
            sf::CircleShape marker(10.f);
            marker.setOrigin(10.f, 10.f);
            marker.setPosition(pos);
            marker.setFillColor(sf::Color::Transparent);
            marker.setOutlineColor(yieldColor);
            marker.setOutlineThickness(2.f);
            target.draw(marker);

            if (font) {
                sf::Text text("Yielding", *font, 12);
                text.setPosition(pos.x + 12.f, pos.y - 16.f);
                text.setFillColor(yieldColor);
                text.setOutlineColor(sf::Color::Black);
                text.setOutlineThickness(1.f);
                target.draw(text);
            }
        }

        // Phase 3: vehicles currently stopped for a red/yellow light -
        // same marker shape as the crosswalk-yield one above, distinct
        // color, same clutter reasoning.
        const sf::Color redLightColor(60, 120, 255, 230); // blue: stopped for a light
        for (const auto* vehicle : carManager->getVehicles()) {
            if (!vehicle->isActive() || !vehicle->isStoppedForRedLight())
                continue;

            sf::Vector2f pos = vehicle->getPosition();
            sf::CircleShape marker(10.f);
            marker.setOrigin(10.f, 10.f);
            marker.setPosition(pos);
            marker.setFillColor(sf::Color::Transparent);
            marker.setOutlineColor(redLightColor);
            marker.setOutlineThickness(2.f);
            target.draw(marker);

            if (font) {
                sf::Text text("RedLight", *font, 12);
                text.setPosition(pos.x + 12.f, pos.y - 16.f);
                text.setFillColor(redLightColor);
                text.setOutlineColor(sf::Color::Black);
                text.setOutlineThickness(1.f);
                target.draw(text);
            }
        }
    }

    // Phase 3: phase/timer text for each controlled intersection.
    if (font) {
        for (const auto& [idx, controller] : trafficLights) {
            if (idx >= intersections.size())
                continue;
            sf::Vector2f center = intersections[idx].center;

            auto stateName = [](SignalState s) {
                switch (s) {
                case SignalState::Green:  return "Green";
                case SignalState::Yellow: return "Yellow";
                default:                  return "Red";
                }
            };
            std::string info = "V:" + std::string(stateName(controller.getVerticalState()))
                + " H:" + std::string(stateName(controller.getHorizontalState()))
                + " t:" + std::to_string(static_cast<int>(controller.getPhaseTimeRemaining() * 10) / 10.f);
            sf::Text text(info, *font, 14);
            text.setPosition(center.x - 30.f, center.y - 50.f);
            text.setFillColor(sf::Color::White);
            text.setOutlineColor(sf::Color::Black);
            text.setOutlineThickness(1.f);
            target.draw(text);
        }
    }

    // Phase 4: vehicles currently waiting in a fair intersection queue -
    // same marker shape/clutter reasoning as the crosswalk-yield and
    // red-light markers above.
    if (carManager) {
        const sf::Color waitColor(180, 60, 220, 230); // purple: waiting for an intersection
        for (const auto* vehicle : carManager->getVehicles()) {
            if (!vehicle->isActive() || !vehicle->isWaitingForIntersection())
                continue;

            sf::Vector2f pos = vehicle->getPosition();
            sf::CircleShape marker(10.f);
            marker.setOrigin(10.f, 10.f);
            marker.setPosition(pos);
            marker.setFillColor(sf::Color::Transparent);
            marker.setOutlineColor(waitColor);
            marker.setOutlineThickness(2.f);
            target.draw(marker);

            if (font) {
                sf::Text text("Queued", *font, 12);
                text.setPosition(pos.x + 12.f, pos.y - 16.f);
                text.setFillColor(waitColor);
                text.setOutlineColor(sf::Color::Black);
                text.setOutlineThickness(1.f);
                target.draw(text);
            }
        }
    }

    // Phase 5 (intelligent vehicle routing): the planned route for every
    // active vehicle currently following one - a thin polyline from its
    // current position through each remaining waypoint to its
    // destination. Cyan is otherwise unused by this overlay (traffic-
    // light greens/reds/yellows, the yellow crosswalk box, the purple
    // "Queued" marker above).
    if (carManager) {
        const sf::Color routeColor(0, 220, 220, 220);
        const RoadGraph& graph = roadGraph;
        for (const auto* vehicle : carManager->getVehicles()) {
            if (!vehicle->isActive() || !vehicle->hasDestination())
                continue;

            std::vector<sf::Vector2f> waypoints;
            waypoints.push_back(vehicle->getPosition());
            for (std::size_t node : vehicle->getRoute()) {
                if (node < graph.nodeCount())
                    waypoints.push_back(graph.node(node).exitPoint);
            }
            if (waypoints.size() < 2)
                continue;

            sf::VertexArray line(sf::LineStrip, waypoints.size());
            for (std::size_t i = 0; i < waypoints.size(); ++i) {
                line[i].position = waypoints[i];
                line[i].color = routeColor;
            }
            target.draw(line);

            sf::CircleShape destMarker(6.f);
            destMarker.setOrigin(6.f, 6.f);
            destMarker.setPosition(waypoints.back());
            destMarker.setFillColor(sf::Color::Transparent);
            destMarker.setOutlineColor(routeColor);
            destMarker.setOutlineThickness(2.f);
            target.draw(destMarker);
        }
    }

    // Phase 4: occupancy/queue-length text for every intersection that
    // currently has either, so this doesn't clutter the overlay with a
    // "0/0" label at all 329 intersections - only the ones with live
    // activity right now are worth looking at.
    if (font) {
        for (std::size_t i = 0; i < intersections.size() && i < intersectionManaged.size(); ++i) {
            if (!intersectionManaged[i])
                continue;
            sf::Vector2f center = intersections[i].center;
            std::size_t occupants = intersectionManager.getOccupantCount(i);
            std::size_t queueLen = intersectionManager.getQueueLength(i, center);
            if (occupants == 0 && queueLen == 0)
                continue;
            std::string info = "occ:" + std::to_string(occupants) + " queue:" + std::to_string(queueLen);
            sf::Text text(info, *font, 14);
            text.setFillColor(sf::Color(255, 180, 255));
            text.setOutlineColor(sf::Color::Black);
            text.setOutlineThickness(1.f);
            text.setPosition(center.x - 30.f, center.y + 20.f);
            target.draw(text);
        }
    }
}

void GameManager::loadCollisionRectsFromJSON(const std::string& filename) {
    std::ifstream file(filename);
    if (!file.is_open()) {
        std::cerr << "Cannot open " << filename << std::endl;
        return;
    }

    json data;
    file >> data;

    for (const auto& layer : data["layers"]) {
        if (layer["type"] == "objectgroup" && (layer["name"] == "collision" || layer["name"] == "roads")) {
            for (const auto& obj : layer["objects"]) {
                float x = obj["x"];
                float y = obj["y"];

                // Rectangles as polygons
                if (obj.contains("width") && obj.contains("height")) {
                    float w = obj["width"];
                    float h = obj["height"];
                    std::vector<sf::Vector2f> polygon;
                    polygon.emplace_back(x, y);
                    polygon.emplace_back(x + w, y);
                    polygon.emplace_back(x + w, y + h);
                    polygon.emplace_back(x, y + h);
                    if (layer["name"] != "roads")
                        blockedPolygons.push_back(polygon);
                }

                // Polygons
                if (obj.contains("polygon")) {
                    std::vector<sf::Vector2f> polygon;
                    for (const auto& point : obj["polygon"]) {
                        float px = x + point["x"].get<float>();
                        float py = y + point["y"].get<float>();
                        polygon.emplace_back(px, py);
                    }
                    blockedPolygons.push_back(polygon);
                }

                // Road segment detection inside collision layer
                if (obj.contains("properties")) {
                    RoadSegment road;
                    road.bounds.left = obj["x"];
                    road.bounds.top = obj["y"];
                    road.bounds.width = obj["width"];
                    road.bounds.height = obj["height"];

                    for (const auto& prop : obj["properties"]) {
                        std::string name = prop["name"];
                        if (name == "Direction")
                            road.direction = prop["value"];
                        else if (name == "Lanes")
                            road.lanes = prop["value"];
                        else if (name == "2D")
                            road.is2D = prop["value"];
                    }

                    if (!road.direction.empty())
                        roads.push_back(road);
                }
            }
        }
        else if (layer["type"] == "objectgroup" && layer["name"] == "destination") {
            for (const auto& obj : layer["objects"]) {
                float x = obj["x"];
                float y = obj["y"];
                int missionId = 0;
                if (obj.contains("properties")) {
                    for (const auto& prop : obj["properties"]) {
                        if (prop["name"] == "Mission") {
                            missionId = prop["value"];
                            break;
                        }
                    }
                }
                missionDestinations[missionId] = { x, y };
            }
        }
        // Optional layer: absent on maps that predate the traffic-system
        // groundwork, in which case crosswalkRects simply stays empty and
        // buildIntersections() still runs (zero crosswalks, intersections
        // still derived from roads) - no effect on existing maps/gameplay.
        else if (layer["type"] == "objectgroup" && layer["name"] == "crosswalks") {
            for (const auto& obj : layer["objects"]) {
                if (!obj.contains("width") || !obj.contains("height"))
                    continue;
                float x = obj["x"];
                float y = obj["y"];
                float w = obj["width"];
                float h = obj["height"];
                crosswalkRects.emplace_back(x, y, w, h);
            }
        }
    }

   
}


void GameManager::buildBlockedPolyTree() {
    blockedPolyTree = QuadTree<std::vector<sf::Vector2f>>(sf::FloatRect(0, 0, 4640, 4672));
    for (const auto& poly : blockedPolygons) {
        float minX = poly[0].x, minY = poly[0].y, maxX = poly[0].x, maxY = poly[0].y;
        for (const auto& pt : poly) {
            minX = std::min(minX, pt.x);
            minY = std::min(minY, pt.y);
            maxX = std::max(maxX, pt.x);
            maxY = std::max(maxY, pt.y);
        }
        blockedPolyTree.insert(sf::FloatRect(minX, minY, maxX - minX, maxY - minY), poly);
    }
    CollisionUtils::setBlockedPolyTree(&blockedPolyTree);
}




void GameManager::resetWorldState() {
    roads.clear();
    blockedPolygons.clear();
    missionDestinations.clear();
    m_patrolZones.clear();
    missions.clear();
    explosions.clear();
    bloodPuddles.clear();
    crosswalkRects.clear();
    intersections.clear();
    crosswalks.clear();
    intersectionHasTrafficLight.clear();
    trafficLights.clear();
    intersectionManaged.clear();
    intersectionManager.reset(0);
    // Phase 5 (intelligent vehicle routing): a stale cached route (or
    // route built against the previous world's graph) is meaningless
    // once that graph is gone - see Router's declaration comment.
    // roadGraph itself is fully rebuilt from scratch by
    // buildIntersectionManagement() below on the next restart, so
    // nothing further is needed for it here.
    router.reset();
}

void GameManager::buildIntersections() {
    // Must run after loadCollisionRectsFromJSON (roads/crosswalkRects fully
    // populated) and before anything else takes an index into roads that
    // might be assumed to outlive this world instance. roads is not
    // mutated again after this point in startGameFullscreen(), so the
    // indices IntersectionBuilder hands back stay valid for the rest of
    // this world's lifetime; resetWorldState() clears everything together
    // on the next restart rather than leaving stale indices around.
    IntersectionBuilder::Result result = IntersectionBuilder::build(roads, crosswalkRects);
    intersections = std::move(result.intersections);
    crosswalks = std::move(result.crosswalks);

    // Phase 1: rebuild the road spatial index every world reset, storing
    // indices into 'roads' (see roadQueryTree's declaration comment).
    roadQueryTree = QuadTree<std::size_t>(sf::FloatRect(0, 0, 4640, 4672));
    for (std::size_t i = 0; i < roads.size(); ++i) {
        roadQueryTree.insert(roads[i].bounds, i);
    }

    std::cout << "Intersections detected: " << intersections.size()
        << " | crosswalks: " << crosswalks.size();
    if (!result.invalidCrosswalks.empty()) {
        std::cout << " (" << result.invalidCrosswalks.size()
            << " crosswalk rect(s) rejected - not on any road)";
    }
    std::cout << std::endl;

    buildTrafficLights();
    buildIntersectionManagement();
}

void GameManager::buildIntersectionManagement() {
    // Enabled broadly (every real intersection), unlike
    // buildTrafficLights()'s deliberately small set - see
    // IntersectionManagementContext's declaration comment. Kept as an
    // explicit per-intersection vector (not simply "always true") so
    // scope can be dialed back later with no further plumbing changes.
    intersectionManaged.assign(intersections.size(), true);
    intersectionManager.reset(intersections.size());

    // Phase 5 (intelligent vehicle routing): built fresh every world
    // reset, same lifecycle as intersectionManager above - 'roads' is
    // fully finalized by this point (see buildIntersections()'s
    // declaration comment) and never mutated again this world instance.
    roadGraph.build(roads);
    router.reset();
}

void GameManager::buildTrafficLights() {
    intersectionHasTrafficLight.assign(intersections.size(), false);
    trafficLights.clear();

    // "A small number of test intersections" - capped rather than
    // signalizing every qualifying intersection, per the Phase 3 brief.
    // Picked in index order (deterministic across restarts, since
    // IntersectionBuilder always derives intersections in the same order
    // from the same static map data).
    constexpr std::size_t kMaxControlledIntersections = 2;

    for (std::size_t i = 0; i < intersections.size() && trafficLights.size() < kMaxControlledIntersections; ++i) {
        bool hasHorizontal = false;
        bool hasVertical = false;
        for (std::size_t roadIdx : intersections[i].approachRoadIndices) {
            if (roadIdx >= roads.size())
                continue;
            const std::string& dir = roads[roadIdx].direction;
            if (dir == "left" || dir == "right") hasHorizontal = true;
            else if (dir == "up" || dir == "down") hasVertical = true;
        }
        if (hasHorizontal && hasVertical) {
            intersectionHasTrafficLight[i] = true;
            trafficLights.emplace(i, TrafficLightController());
        }
    }

    std::cout << "Traffic lights enabled at " << trafficLights.size() << " intersection(s)" << std::endl;
}

GameManager::WorldStateCounts GameManager::simulateRestartForTesting() {
    startGameFullscreen();
    return { roads.size(), blockedPolygons.size(), m_patrolZones.size(), missions.size(),
        intersections.size(), crosswalks.size(), trafficLights.size() };
}

void GameManager::advanceSimulationForTesting(float dt, int steps) {
    // update() gates carManager/policeManager/pedestrianManager behind
    // m_isAwaitingTaskStart, which is normally cleared by the player
    // pressing Enter (see processEvents()) - bypass that here so tests can
    // drive pedestrian simulation without synthesizing window input events.
    // Test-only: has no effect on real gameplay, which never calls this.
    m_isAwaitingTaskStart = false;
    for (int i = 0; i < steps; ++i) {
        // Test-only: the headless test player never takes any input and
        // has nothing to gain from real health semantics, but ambient
        // hazards (police contact, stray fire, ...) can still occasionally
        // chip away at it exactly as if it were really playing. If health
        // ever reached 0, update() below shows the "wasted" screen and,
        // after a few real-time seconds, silently calls
        // startGameFullscreen() again - destroying and recreating every
        // manager (pedestrianManager, carManager, ...) mid-test. Several
        // regression tests deliberately hold a raw manager/Vehicle/
        // Pedestrian pointer across many calls to this very function (by
        // design - it's the only way to drive deterministic, multi-frame
        // scenarios), so an implicit reset like that turns every such
        // pointer into a dangling one. Topping health up on every single
        // step (not just once per test, or once per long-running test
        // function) is what actually closes this for good, regardless of
        // which test is running or how long its own loop is - no test
        // reads or asserts on player health, so this has no effect on any
        // test's own behavior.
        if (player)
            player->setHealth(MaxHealth);
        update(dt);
    }
}

void GameManager::startGameFullscreen() {

    isFullscreen = false;

    resetWorldState();

    updatePressStartPosition();

    // Display a simple loading screen while heavy resources are initialized
    try {
        // Call the new helper function. Progress is 0 initially for this stage.
        displayLoadingScreen("Loading...", 0.0f);
    }
    catch (const std::exception& e) { // Catch specific sf::RuntimeError or std::exception
        std::cerr << "Error displaying initial loading screen in startGameFullscreen: " << e.what() << std::endl;
        // If resources for loading screen itself are missing, just clear screen
        window.clear(sf::Color::Black); // Clear with a fallback color
        window.display();
    }
   


    loadCollisionRectsFromJSON("resources/map.tmj");
    buildBlockedPolyTree();
    buildIntersections();

    std::cout << "Initializing PathfindingGrid..." << std::endl;
    pathfindingGrid = std::make_unique<PathfindingGrid>(MAP_BOUNDS, PATHFINDING_GRID_SIZE);
    pathfindingGrid->preprocess(blockedPolygons);
    std::cout << "PathfindingGrid preprocessing completed." << std::endl;

    mapTexture = &ResourceManager::getInstance().getTexture("map");
    mapSprite.setTexture(*mapTexture);
    setupPatrolZones(); // Call to define patrol zones
    pedestrianManager = GameFactory::createPedestrianManager(blockedPolygons);
    policeManager = GameFactory::createPoliceManager(*this, blockedPolygons);
    if (policeManager)
        //    policeManager->spawnStaticPoliceUnits(MAP_BOUNDS, STATIC_POLICE_GRID_SIZE, blockedPolygons);
        store = GameFactory::createStores(blockedPolygons);

    carManager = GameFactory::createCarManager(roads, *policeManager);

    for (int i = 0; i < 1; ++i) {
        carManager->spawnSingleVehicleOnRoad();
        //carManager->spawnSingleVehicleOnRoad();
    }
    player = GameFactory::createPlayer(*this, { 100.f, 100.f }); // Pass *this (GameManager instance)
    //presents = GameFactory::createPresents(30, blockedPolygons);
    presents = GameFactory::createPresents(500, blockedPolygons);

    // Initialize HUD View
    m_hudView.setSize(static_cast<float>(window.getSize().x), static_cast<float>(window.getSize().y));
    m_hudView.setCenter(m_hudView.getSize().x / 2.f, m_hudView.getSize().y / 2.f);

    // Create and load HUD
    m_hud = std::make_unique<HUD>();
    std::string fontPath = "resources/Pricedown.otf"; // Make sure this path is correct
    std::string starTexturePath = "resources/star.png";   // Make sure this path is correct

    if (m_hud && !m_hud->loadResources(fontPath, starTexturePath)) {
        std::cerr << "CRITICAL: Failed to load HUD resources!" << std::endl;
        m_hud.reset(); // Disable HUD if loading failed
    }

    // Initial call to set HUD element positions based on the current view size
    if (m_hud) {
        m_hud->updateElementPositions(m_hudView.getSize().x, m_hudView.getSize().y);
    }

    float winW = static_cast<float>(window.getSize().x);
    float winH = static_cast<float>(window.getSize().y);
    gameView.setSize(winW, winH);
    gameView.zoom(0.25f);

    m_hud->updateElementPositions(window.getSize().x, window.getSize().y);
    // Load first mission and initial inventory item
    // Load first mission description from tasks file and destination from map
    for (size_t i = 0; i < m_taskInstructions.size(); ++i) {
        if (i == 0) {
            auto it = missionDestinations.find(static_cast<int>(i + 1));
            if (it != missionDestinations.end())
                missions.push_back(std::make_unique<PackageMission>(m_taskInstructions[i], it->second));
        }
        else if (i == 1) {
            missions.push_back(std::make_unique<CarMission>(m_taskInstructions[i]));
        }
        else if (i == 2) {
            missions.push_back(std::make_unique<KillMission>(m_taskInstructions[i], KillTarget::NPC, 10));
        }
        else if (i == 3) {
            missions.push_back(std::make_unique<KillMission>(m_taskInstructions[i], KillTarget::Cop, 5));
        }
        else if (i == 4) {
            missions.push_back(std::make_unique<SurviveMission>(m_taskInstructions[i], 60.f));
        }
    }
    player->getInventory().addItem("Package", ResourceManager::getInstance().getTexture("Package"));
    player->setWantedLevel(1);
    m_pressStartText.setString("Press Enter key to start");

    updatePressStartPosition();

    currentState = GameState::Playing;
    startNextTask();
    SoundManager::getInstance().playLoopingSound("gameplay", backgroundMusic);
}

void GameManager::setFullscreen(bool fullscreen) {
    if (fullscreen == isFullscreen)
        return;

    isFullscreen = fullscreen;

    sf::Vector2u size;
    sf::Uint32 style;

    if (fullscreen) {
        sf::VideoMode desktop = sf::VideoMode::getDesktopMode();
        size = { desktop.width, desktop.height };
        style = sf::Style::Fullscreen;
    }
    else {
        size = { WINDOW_WIDTH, WINDOW_HEIGHT };
        style = sf::Style::Default;
    }

    window.create(sf::VideoMode(size.x, size.y), "Top-Down GTA Clone", style);
    window.setFramerateLimit(DEFAULT_FPS_LIMIT);
    gameView.setSize(static_cast<float>(WINDOW_WIDTH), static_cast<float>(WINDOW_HEIGHT));
    gameView.setCenter(gameView.getSize().x / 2.f, gameView.getSize().y / 2.f);
    window.setView(gameView);

    float winW = static_cast<float>(window.getSize().x);
    float winH = static_cast<float>(window.getSize().y);
    gameView.setSize(winW, winH);
    gameView.zoom(0.25f);
    // Update HUD view size and center
    m_hudView.setSize(winW, winH);
    m_hudView.setCenter(winW / 2.f, winH / 2.f);

    // Update HUD element positions based on new window size
    if (m_hud)
        m_hud->updateElementPositions(winW, winH);




}

void GameManager::addBullet(const sf::Vector2f& startPos, const sf::Vector2f& direction,
    BulletType type, bool fromPlayer, bool ignoreBlocked) {
    Bullet* bullet = bulletPool.getBullet();
    if (bullet) {
        bullet->init(startPos, direction, type, fromPlayer, ignoreBlocked);
    }
}

void GameManager::createExplosion(const sf::Vector2f& pos, float radius) {
    explosions.push_back(std::make_unique<Explosion>(pos, radius));
}

void GameManager::createBloodPuddle(const sf::Vector2f& pos) {
    bloodPuddles.push_back(std::make_unique<BloodPuddle>(pos));
}

PathfindingGrid* GameManager::getPathfindingGrid() const {
    return pathfindingGrid.get();
}

bool GameManager::isPositionBlocked(const sf::Vector2f& pos) const {
    sf::FloatRect query(pos.x - 1.f, pos.y - 1.f, 2.f, 2.f);
    std::vector<const std::vector<sf::Vector2f>*> possible;
    blockedPolyTree.query(query, possible);
    for (const auto* poly : possible) {
        if (CollisionUtils::pointInPolygon(pos, *poly)) {
            return true;
        }
    }
    return false;
}

const std::vector<PatrolZone>& GameManager::getPatrolZones() const {
    return m_patrolZones;
}

void GameManager::setupPatrolZones() {
    // Placeholder: Define a few patrol zones
    // These coordinates and radii are arbitrary and need to be adjusted for your map.
    // Zone IDs should be unique.
    m_patrolZones.emplace_back(0, sf::Vector2f(500.f, 500.f), 300.f);  // Zone 0
    m_patrolZones.emplace_back(1, sf::Vector2f(1500.f, 800.f), 250.f); // Zone 1
    m_patrolZones.emplace_back(2, sf::Vector2f(800.f, 1500.f), 400.f); // Zone 2
    // ... add more zones to cover the map

    // TODO:
    // For each zone, spawn initial foot police and optionally a patrol car using PoliceManager.
    // This requires PoliceManager to have methods to spawn units and assign them to a zone.
    // Example (conceptual, actual methods might differ):
    // if (policeManager) {
    //     for (PatrolZone& zone : m_patrolZones) {
    //         // Spawn 2 foot officers for this zone
    //         for (int i = 0; i < 2; ++i) {
    //             // Find a valid spawn point within the zone
    //             sf::Vector2f spawnPos = zone.center + sf::Vector2f(rand() % 100 - 50, rand() % 100 - 50);
    //             Police* officer = policeManager->spawnPatrolOfficer(spawnPos, &zone); // spawnPatrolOfficer needs to exist
    //             if (officer) {
    //                 zone.assignedFootPatrols.push_back(officer);
    //             }
    //         }
    //         // Spawn 1 patrol car for this zone (50% chance)
    //         if (rand() % 2 == 0) {
    //             sf::Vector2f carSpawnPos = zone.center + sf::Vector2f(rand() % 50 - 25, rand() % 50 - 25); // Near center
    //             // Find nearest road for carSpawnPos
    //             // PoliceCar* car = policeManager->spawnPatrolCar(carSpawnPos, &zone); // spawnPatrolCar needs to exist
    //             // if (car) {
    //             //     zone.assignedPatrolCar = car;
    //             // }
    //         }
    //     }
    // }
    std::cout << "Patrol zones set up. Count: " << m_patrolZones.size() << std::endl;
}

void GameManager::updatePressStartPosition() {
    // CENTER "Press any key" (תחתון)
    sf::FloatRect textRect = m_pressStartText.getLocalBounds();
    m_pressStartText.setOrigin(textRect.left + textRect.width / 2.f,
        textRect.top + textRect.height / 2.f);
    m_pressStartText.setPosition(window.getSize().x / 2.f,
        window.getSize().y / 2.f + 30.f); // 🔼 מעט נמוך יותר

    // CENTER "Task Instruction" (עליון)
    if (m_taskInstructionText.getFont()) {
        sf::FloatRect taskRect = m_taskInstructionText.getLocalBounds();
        m_taskInstructionText.setOrigin(taskRect.left + taskRect.width / 2.f,
            taskRect.top + taskRect.height / 2.f);
        m_taskInstructionText.setPosition(window.getSize().x / 2.f,
            window.getSize().y / 2.f - 30.f); // 🔽 מעט גבוה יותר
    }
}


void GameManager::displayLoadingScreen(const std::string& message, float initialProgress) {
    window.clear();

    // Background
    sf::Sprite loadingBgSprite;
    try {
        loadingBgSprite.setTexture(ResourceManager::getInstance().getTexture("loading_background"));
        sf::Vector2u texSize = loadingBgSprite.getTexture()->getSize();
        sf::Vector2u winSize = window.getSize();
        loadingBgSprite.setScale(
            static_cast<float>(winSize.x) / texSize.x,
            static_cast<float>(winSize.y) / texSize.y
        );
    }
    catch (const std::runtime_error& e) {
        std::cerr << "Error loading loading_background: " << e.what() << std::endl;
        // Fallback: simple black background if texture fails
    }
    window.draw(loadingBgSprite);

    // Loading Text
    sf::Text loadingText;
    try {
        loadingText.setFont(ResourceManager::getInstance().getFont("main"));
        loadingText.setString(message);
        loadingText.setCharacterSize(50);
        loadingText.setFillColor(sf::Color::White);
        sf::FloatRect textRect = loadingText.getLocalBounds();
        loadingText.setOrigin(textRect.left + textRect.width / 2.0f,
            textRect.top + textRect.height / 2.0f);
        loadingText.setPosition(window.getSize().x / 2.0f, window.getSize().y / 2.0f - 50.f);
    }
    catch (const std::runtime_error& e) {
        std::cerr << "Error loading main font for loading text: " << e.what() << std::endl;
    }
    window.draw(loadingText);

    // Loading Bar
    float barWidth = 400.f;
    float barHeight = 30.f;
    sf::RectangleShape loadingBarBackground(sf::Vector2f(barWidth, barHeight));
    loadingBarBackground.setFillColor(sf::Color(50, 50, 50)); // Dark gray
    loadingBarBackground.setPosition(window.getSize().x / 2.0f - barWidth / 2.0f,
        window.getSize().y / 2.0f + 20.f);

    sf::RectangleShape loadingBarFill(sf::Vector2f(barWidth * initialProgress, barHeight));
    loadingBarFill.setFillColor(sf::Color(100, 200, 50)); // Light green
    loadingBarFill.setPosition(loadingBarBackground.getPosition());

    window.draw(loadingBarBackground);
    window.draw(loadingBarFill);
    window.display();
}

void GameManager::loadTasks() {
    m_taskInstructions.clear();
    std::ifstream file("resources/tasks.txt");
    if (!file.is_open()) {
        std::cerr << "Failed to open resources/tasks.txt" << std::endl;
        return;
    }

    std::string line;
    while (std::getline(file, line)) {
        if (!line.empty())
            m_taskInstructions.push_back(line);
    }
}

void GameManager::startNextTask() {
    m_currentTaskIndex++;
    if (m_currentTaskIndex >= missions.size())
        return;
    m_taskInstructionText.setString(missions[m_currentTaskIndex]->getDescription());
    sf::FloatRect textRect = m_taskInstructionText.getLocalBounds();
    m_taskInstructionText.setOrigin(textRect.left + textRect.width / 2.f,
        textRect.top + textRect.height / 2.f);
    m_taskInstructionText.setPosition(window.getSize().x / 2.f,
        window.getSize().y / 2.f - 50.f);
    updatePressStartPosition();
    m_isAwaitingTaskStart = true;
}
