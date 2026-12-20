# Regression test executable. Shares the game's own sources (minus main.cpp)
# so it exercises the real GameManager/restart code path, not a reimplementation.
# Kept in its own target so the main oop2_ex04 build is never touched by this.

add_executable (oop2_ex04_tests)

target_compile_features (oop2_ex04_tests PRIVATE cxx_std_23)
target_include_directories (oop2_ex04_tests PRIVATE ${CMAKE_SOURCE_DIR}/include)

file (GLOB_RECURSE TEST_GAME_SOURCES CONFIGURE_DEPENDS LIST_DIRECTORIES false RELATIVE ${CMAKE_CURRENT_LIST_DIR} ../src/*.cpp)
list (REMOVE_ITEM TEST_GAME_SOURCES "../src/main.cpp")

target_sources (oop2_ex04_tests PRIVATE ${TEST_GAME_SOURCES} RegressionTests.cpp)

target_link_libraries (oop2_ex04_tests sfml-graphics sfml-audio sfml-window sfml-system sfml-main)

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
