# GTA-Clone
# GTA – Project README

## Authors
- **Or-Ram Atar**
- **Romi Sinizkey**

---

## Project Overview
This project is a 2D game inspired by the **Grand Theft Auto (GTA)** concept. The player can move freely in an open world, drive vehicles, use multiple weapon types, fight NPCs (and earn money), complete missions, and interact with a dynamic police/wanted system.

The game includes a wide variety of in-game entities: player characters, pedestrians, police units, vehicles, weapons, pickups, missions, and an optimized collision system.

---

## Design & Architecture
The game is built using an **object-oriented architecture**, where each major game component is represented by a dedicated class. The design emphasizes modularity and separation of responsibilities: game loop management, entity logic, AI, resources, collisions, missions, and UI are handled by dedicated modules/managers.

---

## Traffic System (Complete)
Civilian traffic is a six-phase system layered onto the real map, built so that pure logic/geometry is always unit-testable independently of SFML/`GameManager`:

- **Phase 0 - Groundwork**: `IntersectionBuilder` derives `Intersection`s automatically from perpendicular `RoadSegment` pairs, and associates each authored `Crosswalk` with its road (and, if close enough, its intersection) — nothing is hand-authored beyond the Tiled road/crosswalk layers themselves.
- **Phase 1 - Pedestrian road awareness**: `RoadAwareness` gives pedestrians pure geometric queries (which road/crosswalk a point is on, legal crossing points) so ambient pedestrians never wander illegally onto a road.
- **Phase 2 - Vehicle crosswalk yielding**: `CarManager` checks `RoadAwareness` crosswalk occupancy and makes AI vehicles yield to pedestrians already crossing or about to cross, across multiple lanes and opposing traffic.
- **Phase 3 - Traffic lights**: `TrafficLightController` is a self-contained, pure phase-cycle (Red/Yellow/Green per conflicting axis) with no SFML/world knowledge; `GameManager` owns one per controlled intersection and renders it, vehicles and pedestrians both obey it.
- **Phase 4 - Intersection management**: `IntersectionManager` adds per-intersection occupancy tracking and a fair FIFO right-of-way queue on top of the traffic lights, guaranteeing deadlock- and starvation-freedom by construction (occupancy is always recomputed fresh each frame, so a queued vehicle is never waiting on a vehicle that itself can never leave).
- **Phase 5 - Intelligent vehicle routing**: `RoadGraph` (a directed graph over `(roadIndex, direction)` nodes, correctly splitting two-way roads into independent lane-groups) plus `Router` (A* with an admissible straight-line-distance heuristic, mathematically equivalent to Dijkstra, with a capped route cache) give ambient vehicles real destination-based navigation — every planned turn is validated against the vehicle's actual current lane before being executed, so routing can never bypass a red light, a crosswalk yield, or an intersection queue. A route that becomes invalid is recalculated once, then falls back to random wandering rather than getting stuck. Press **F9** in-game to overlay detected intersections/crosswalks and each routed vehicle's current planned path.

All six phases are covered by the deterministic regression suite in `tests/RegressionTests.cpp`, including a bounded six-phase end-to-end smoke test that exercises pedestrian crossing, vehicle yielding, red-light stopping, intersection occupancy, and route-following together in a single real-map run.

### Core Entities (High-Level)
- **GameManager**  
  The central orchestrator of the game. Responsible for the main game loop, event processing, updating all game entities, and rendering. Holds references to managers (e.g., `CarManager`, `PoliceManager`) and the player.

- **GameObject (abstract)**  
  Base class for all game objects. Defines a common interface such as `update`, `draw`, and collision handling.

- **MovingObject (abstract)**  
  Inherits from `GameObject`. Base class for objects that can move (characters and vehicles).

- **Character**  
  Inherits from `MovingObject`. Represents characters such as the player, pedestrians, and police. Manages health, damage, and movement.

- **Player**  
  Inherits from `Character`. Handles user input, inventory, and interactions with the world.

- **Vehicle**  
  Inherits from `MovingObject`. Manages vehicle movement, player driving controls, AI driving behavior, and damage/destruction.

### Managers
- **PoliceManager**  
  Controls all police entities (cops, police cars, helicopters, tanks). Responsible for spawning, updating, and responding to the player’s actions (wanted level escalation).

- **CarManager**  
  Controls civilian traffic: spawning, road movement logic, and interaction with the environment.

- **PedestrianManager**  
  Spawns and updates pedestrians and their random movement behavior.

### Missions
- **Mission (abstract base class)**  
  Base for missions. Multiple mission types inherit from it (e.g., `KillMission`, `CarMission`, `PackageMission`, `SurviveMission`) and define their own completion logic.

### Pickups / Presents
- **Present (abstract)**  
  Base class for pickups/rewards with an effect on the player (health, money, weapons, ammo).

- **WeaponPresent (abstract)**  
  Base class for weapon pickups (e.g., `Pistol`, `Rifle`, `Minigun`, `Bazooka`, `Knife`, `Grenade`).

### Spatial Optimization
- **QuadTree**  
  Used to optimize collision checks by spatial partitioning—querying only nearby entities instead of brute-force checking all pairs.

---

## Main Data Structures
### QuadTree
A spatial partitioning structure used to optimize collision detection. The world is split into regions, and collision checks are performed only among nearby objects. This significantly improves performance compared to checking every pair of entities.

### Object Pools (e.g., `BulletPool`, `VehiclePool`)
Object pools reduce frequent dynamic allocations/deallocations. Instead of creating a new object each time, the system reuses inactive objects from the pool and returns them when no longer needed—improving runtime performance.

---

## Notable Algorithms
### A* Pathfinding
Used for route planning:
- Police officers and police vehicles use A* to chase the player.
- Civilian cars use path planning logic on road segments.

### SAT (Separating Axis Theorem)
Used for polygon-polygon collision detection. SAT tests whether a separating axis exists between two convex shapes; if none exists, they collide.

---

## Known Bugs
No known bugs.

---

## Other Notes
No additional notes.

---

## Files We Implemented / Modified (Selected)
> The project contains many classes. Below is a structured overview of the key modules.

### `include/AmmoRifle.h`, `src/AmmoRifle.cpp`
**AmmoRifle** (inherits `Present`)  
- Responsibility: Represents a rifle ammo pickup.  
- Key method:
  - `applyEffect(Player& player)`: Adds rifle ammo to the player (currently commented in code).  
- Relationships: Inherits `Present`, affects `Player`.

### `include/MovingObject.h`
**MovingObject** (abstract, inherits `GameObject`)  
- Responsibility: Defines the interface for objects that can move.  
- Key methods:
  - `move(...)`
  - `getSpeed() const`  
- Inherited by: `Character`, `Vehicle`.

### `include/PackageMission.h`, `src/PackageMission.cpp`
**PackageMission** (inherits `Mission`)  
- Responsibility: Deliver-a-package mission to a target location.  
- Key methods:
  - `update(float dt, Player& player)`
  - `isCompleted() const`

### `include/Vehicle.h`, `src/Vehicle.cpp`
**Vehicle** (inherits `MovingObject`)  
- Responsibility: Vehicle motion for AI and player control, and vehicle destruction/damage.  
- Key methods:
  - `update(float dt, ...)`
  - `accelerate(float dt)`, `brake(float dt)`, `steerLeft(float dt)`, `steerRight(float dt)`
  - `startTurn(...)` (AI turning)

### `include/VehiclePool.h`, `src/VehiclePool.cpp`
**VehiclePool**  
- Responsibility: Reuse `Vehicle` objects efficiently.  
- Key methods:
  - `getVehicle()`
  - `returnVehicle(Vehicle* vehicle)`
  - `getAllVehicles()`

### `include/WeaponPresent.h`, `src/WeaponPresent.cpp`
**WeaponPresent** (abstract, inherits `Present`)  
- Responsibility: Base class for weapon pickups.  
- Key method:
  - `applyEffect(Player& player)`: Adds the weapon to the player’s inventory.  
- Inherited by: `Pistol`, `Rifle`, `Minigun`, `Bazooka`, `Knife`, `Grenade`.

---

## Additional Modules (Overview)

### UI / Menus
- **Menu** (`include/Menu.h`, `src/Menu.cpp`) – Main menu UI and selection logic.
- **PauseMenu** (`include/PauseMenu.h`, `src/PauseMenu.cpp`) – Pause menu (resume/new game/map/stats/volume).
- **Settings** (`include/Settings.h`, `src/Settings.cpp`) – Settings UI (volume/brightness).
- **HUD** (`include/HUD.h`, `src/HUD.cpp`) – Displays player status (health/armor/money/weapon/ammo/wanted level).
- **Help** (`include/Help.h`, `src/Help.cpp`) – Help screens / instructions menu.
- **InventoryUI** (`include/InventoryUI.h`, `src/InventoryUI.cpp`) – Inventory UI drawing and input handling.

### Pathfinding
- **Pathfinder** (`include/Pathfinder.h`, `src/Pathfinder.cpp`) – A* pathfinding between two points.
- **PathfindingGrid** (`include/PathfindingGrid.h`, `src/PathfindingGrid.cpp`) – World-to-grid conversion and walkability checks.
- **PathPlanner** (`include/PathPlanner.h`) – Placeholder (currently empty).

### Collision / Spatial
- **QuadTree** (`include/QuadTree.h`) – Spatial partitioning for efficient collision queries.
- **CollisionUtils** (`include/CollisionUtils.h`, `src/CollisionUtils.cpp`) – Collision helper methods (point/polygon, circle/polygon, polygon/polygon).

### Managers
- **PoliceManager** (`include/PoliceManager.h`, `src/PoliceManager.cpp`) – Spawns/updates police units based on wanted level.
- **CarManager** (`include/CarManager.h`, `src/CarManager.cpp`) – Manages civilian vehicles spawning and road logic.
- **PedestrianManager** (`include/PedestrianManager.h`, `src/PedestrianManager.cpp`) – Spawns and updates pedestrians.

### Object Pools
- **BulletPool** (`include/BulletPool.h`, `src/BulletPool.cpp`) – Reuses bullets efficiently.
- **VehiclePool** (`include/VehiclePool.h`, `src/VehiclePool.cpp`) – Reuses vehicles efficiently.

### Resources / Audio
- **ResourceManager** (`include/ResourceManager.h`, `src/ResourceManager.cpp`) – Singleton for textures/fonts/sounds.
- **ResourceInitializer** (`include/ResourceInitializer.h`, `src/ResourceInitializer.cpp`) – Loads initial and game resources.
- **SoundManager** (`include/SoundManager.h`, `src/SoundManager.cpp`) – Singleton for sound playback and volume.

### Misc
- **GameFactory** (`include/GameFactory.h`, `src/GameFactory.cpp`) – Creates player, managers, presents, stores.
- **Store** (`include/Store.h`, `src/Store.cpp`) – In-game store for buying items.
- **Constants** (`include/Constants.h`) – Global constants (map size, speeds, damages, etc.).
- **PatrolZone** (`include/PatrolZone.h`) – Patrol zone data used by police logic.
- **RoadSegment** (`include/RoadSegment.h`) – Road representation used by car AI.

---

## Build / Run

**Requirements (Windows)**: CMake 3.26+, a C++ compiler with C++17 support, and [SFML 2.6.1](https://www.sfml-dev.org/download/sfml/2.6.1/) installed at `C:/SFML/SFML-2.6.1` (the path the root `CMakeLists.txt` expects).

```bash
cmake -S . -B build
cmake --build build
./build/oop2_ex04.exe    # or build/Debug/oop2_ex04.exe, depending on your generator
```

The regression test suite builds alongside the game by default (`BUILD_REGRESSION_TESTS` option, `ON`):

```bash
./build/oop2_ex04_tests.exe
```

### In-game controls
- **WASD** - move on foot / drive
- **F9** - toggle the debug overlay (detected intersections, crosswalks, and each routed vehicle's current planned path)
- **F11** - toggle fullscreen
- **Esc** - pause menu

---

## Project Status
Phases 0-5 of the traffic system (groundwork, pedestrian road awareness, vehicle crosswalk yielding, traffic lights, intersection management, and intelligent vehicle routing) are complete, merged into `main`, and covered by a deterministic regression suite plus ASan/UBSan verification. See `phase2_summary.md` for the full consolidated report.
