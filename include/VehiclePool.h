#pragma once

#include "Vehicle.h"
#include <vector>
#include <memory>

class VehiclePool {
public:
    explicit VehiclePool(size_t initialSize = 20);

    Vehicle* getVehicle();
    void returnVehicle(Vehicle* vehicle);

    std::vector<std::unique_ptr<Vehicle>>& getAllVehicles();

    // Test-only: appends 'additionalSlots' more inactive vehicles to the
    // pool, growing capacity beyond the production default without
    // changing it. Regression tests spawn test vehicles via
    // CarManager::spawnVehicleForTesting() and deliberately never return
    // most of them (see parkVehicleFarAway()'s declaration comment in
    // RegressionTests.cpp), so cumulative test-vehicle demand grows with
    // every phase added - calling this once, early in the test binary's
    // main(), keeps that demand from ever exhausting a pool sized only for
    // real ambient gameplay.
    void expandForTesting(size_t additionalSlots);

private:
    std::vector<std::unique_ptr<Vehicle>> pool;
    size_t maxSize;
};