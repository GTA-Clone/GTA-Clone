# Regression test executable. Shares the game's own sources (minus main.cpp)
# so it exercises the real GameManager/restart code path, not a reimplementation.
# Kept in its own target so the main oop2_ex04 build is never touched by this.

add_executable (oop2_ex04_tests)

target_compile_features (oop2_ex04_tests PRIVATE cxx_std_23)
target_include_directories (oop2_ex04_tests PRIVATE ${CMAKE_SOURCE_DIR}/include)

file (GLOB_RECURSE TEST_GAME_SOURCES CONFIGURE_DEPENDS LIST_DIRECTORIES false RELATIVE ${CMAKE_CURRENT_LIST_DIR} ../src/*.cpp)
list (REMOVE_ITEM TEST_GAME_SOURCES "../src/main.cpp")

target_sources (oop2_ex04_tests PRIVATE ${TEST_GAME_SOURCES} RegressionTests.cpp)

# WSL-local-only patch: sfml-main is a Windows-only SFML target (WinMain
# shim); it does not exist when SFML is provided by the Linux apt
# package (same rationale as the root CMakeLists.txt's identical guard
# for the main oop2_ex04 target).
if (WIN32)
    target_link_libraries (oop2_ex04_tests sfml-graphics sfml-audio sfml-window sfml-system sfml-main)
else ()
    target_link_libraries (oop2_ex04_tests sfml-graphics sfml-audio sfml-window sfml-system)
endif ()

# Run from (and find resources/ in) the same directory as the main executable.
set_target_properties (oop2_ex04_tests PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR})

add_test (NAME WorldStateRegression COMMAND oop2_ex04_tests WORKING_DIRECTORY ${CMAKE_BINARY_DIR})

# Lightweight unit tests for IntersectionBuilder: pure geometry/logic, no
# window/game-loop dependency, so this one needs neither a display nor the
# rest of the game's sources - it links only the SFML modules IntersectionBuilder
# itself actually needs (graphics for sf::FloatRect/Vector2f, system underneath).
add_executable (oop2_ex04_unit_tests
    IntersectionBuilderTests.cpp
    ../src/IntersectionBuilder.cpp
)
target_compile_features (oop2_ex04_unit_tests PRIVATE cxx_std_23)
target_include_directories (oop2_ex04_unit_tests PRIVATE ${CMAKE_SOURCE_DIR}/include)
target_link_libraries (oop2_ex04_unit_tests sfml-graphics sfml-system)
set_target_properties (oop2_ex04_unit_tests PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR})

add_test (NAME IntersectionBuilderUnitTests COMMAND oop2_ex04_unit_tests)

# Lightweight unit tests for RoadAwareness: pure geometry/logic (same
# rationale as oop2_ex04_unit_tests above) - no window/game-loop dependency.
add_executable (oop2_ex04_roadawareness_tests
    RoadAwarenessTests.cpp
    ../src/RoadAwareness.cpp
)
target_compile_features (oop2_ex04_roadawareness_tests PRIVATE cxx_std_23)
target_include_directories (oop2_ex04_roadawareness_tests PRIVATE ${CMAKE_SOURCE_DIR}/include)
target_link_libraries (oop2_ex04_roadawareness_tests sfml-graphics sfml-system)
set_target_properties (oop2_ex04_roadawareness_tests PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR})

add_test (NAME RoadAwarenessUnitTests COMMAND oop2_ex04_roadawareness_tests)

# Lightweight unit tests for QuadTree: pure data-structure logic, header-only,
# no window/game-loop dependency.
add_executable (oop2_ex04_quadtree_tests
    QuadTreeTests.cpp
)
target_compile_features (oop2_ex04_quadtree_tests PRIVATE cxx_std_23)
target_include_directories (oop2_ex04_quadtree_tests PRIVATE ${CMAKE_SOURCE_DIR}/include)
target_link_libraries (oop2_ex04_quadtree_tests sfml-graphics sfml-system)
set_target_properties (oop2_ex04_quadtree_tests PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR})

add_test (NAME QuadTreeUnitTests COMMAND oop2_ex04_quadtree_tests)

# Lightweight unit tests for TrafficLightController: pure logic/time, no
# SFML dependency at all (the class only uses <string>), so this target
# links nothing beyond the standard library.
add_executable (oop2_ex04_trafficlight_tests
    TrafficLightControllerTests.cpp
    ../src/TrafficLightController.cpp
)
target_compile_features (oop2_ex04_trafficlight_tests PRIVATE cxx_std_23)
target_include_directories (oop2_ex04_trafficlight_tests PRIVATE ${CMAKE_SOURCE_DIR}/include)
set_target_properties (oop2_ex04_trafficlight_tests PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR})

add_test (NAME TrafficLightControllerUnitTests COMMAND oop2_ex04_trafficlight_tests)

# Lightweight unit tests for RoadGraph (Phase 5): pure geometry/logic -
# no window/game-loop dependency, same rationale as the other unit-test
# binaries above. Links RoadAwareness.cpp too since RoadGraph's edge
# construction calls into it directly (see RoadGraph's declaration
# comment on sharing, not duplicating, the legal-turn predicates).
add_executable (oop2_ex04_roadgraph_tests
    RoadGraphTests.cpp
    ../src/RoadGraph.cpp
    ../src/RoadAwareness.cpp
)
target_compile_features (oop2_ex04_roadgraph_tests PRIVATE cxx_std_23)
target_include_directories (oop2_ex04_roadgraph_tests PRIVATE ${CMAKE_SOURCE_DIR}/include)
target_link_libraries (oop2_ex04_roadgraph_tests sfml-graphics sfml-system)
set_target_properties (oop2_ex04_roadgraph_tests PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR})

add_test (NAME RoadGraphUnitTests COMMAND oop2_ex04_roadgraph_tests)

# Lightweight unit tests for Router (Phase 5): pure logic/geometry, same
# rationale as the other unit-test binaries above. Links RoadGraph.cpp
# (Router searches over a RoadGraph) and RoadAwareness.cpp (RoadGraph's
# own dependency).
add_executable (oop2_ex04_router_tests
    RouterTests.cpp
    ../src/Router.cpp
    ../src/RoadGraph.cpp
    ../src/RoadAwareness.cpp
)
target_compile_features (oop2_ex04_router_tests PRIVATE cxx_std_23)
target_include_directories (oop2_ex04_router_tests PRIVATE ${CMAKE_SOURCE_DIR}/include)
target_link_libraries (oop2_ex04_router_tests sfml-graphics sfml-system)
set_target_properties (oop2_ex04_router_tests PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR})

add_test (NAME RouterUnitTests COMMAND oop2_ex04_router_tests)
