package com.dronedelivery.model;

/**
 * Lifecycle states a drone can occupy at any moment in the simulation.
 */
public enum DroneStatus {
    IDLE,           // Parked at base, available for dispatch
    DISPATCHED,     // Assigned to an order, en route to first pickup/drop
    IN_TRANSIT,     // Currently flying between waypoints
    DELIVERING,     // At a drop-off location, unloading package
    RETURNING,      // Heading back to base after completing all drops
    CHARGING,       // Battery critically low, docked at a charging station
    MAINTENANCE     // Offline for system maintenance
}
