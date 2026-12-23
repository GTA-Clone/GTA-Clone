#include "VehiclePool.h"

VehiclePool::VehiclePool(size_t initialSize) : maxSize(initialSize) {
    pool.reserve(initialSize);
    for (size_t i = 0; i < initialSize; ++i) {
        auto vehicle = std::make_unique<Vehicle>();
        vehicle->setActive(false);
        pool.push_back(std::move(vehicle));
    }
}

Vehicle* VehiclePool::getVehicle() {
    for (auto& vptr : pool) {
        if (!vptr->isActive()) {
            return vptr.get();
        }
    }
    return nullptr;
}

void VehiclePool::returnVehicle(Vehicle* vehicle) {
    if (vehicle) {
        vehicle->setActive(false);
        vehicle->setDestroyed(false);
        // Phase 5 (intelligent vehicle routing): this same Vehicle
        // object will be handed back out by a future getVehicle() call
        // for a completely unrelated spawn - without this, that new
        // spawn would inherit whatever destination/route this journey
        // left behind, and could even start "mid-route" against a node
        // that no longer has anything to do with its new position.
        vehicle->clearRoute();
    }
}

std::vector<std::unique_ptr<Vehicle>>& VehiclePool::getAllVehicles() {
    return pool;
}

void VehiclePool::expandForTesting(size_t additionalSlots) {
    maxSize += additionalSlots;
    pool.reserve(pool.size() + additionalSlots);
    for (size_t i = 0; i < additionalSlots; ++i) {
        auto vehicle = std::make_unique<Vehicle>();
        vehicle->setActive(false);
        pool.push_back(std::move(vehicle));
    }
}