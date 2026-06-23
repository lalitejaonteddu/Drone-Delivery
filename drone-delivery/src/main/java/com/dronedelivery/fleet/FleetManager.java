package com.dronedelivery.fleet;

import com.dronedelivery.model.Drone;
import com.dronedelivery.model.DroneStatus;
import com.dronedelivery.model.Location;
import com.dronedelivery.model.Package;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.stream.Collectors;

/**
 * ═══════════════════════════════════════════════════════════════
 * COMPONENT 1: Fleet Management & Real-Time Tracking
 * ═══════════════════════════════════════════════════════════════
 *
 * Manages the entire drone fleet using two complementary structures:
 *
 *  ┌─────────────────────────────────────────────────────────┐
 *  │ HashMap<String, Drone>  droneRegistry                   │
 *  │  • Key   = droneId (e.g. "DRN-001")                     │
 *  │  • Value = Drone object                                 │
 *  │  • O(1) lookup, update, existence check by ID           │
 *  │  • Used by dispatcher: "Is DRN-007 available?"          │
 *  └─────────────────────────────────────────────────────────┘
 *
 *  ┌─────────────────────────────────────────────────────────┐
 *  │ ArrayList<Drone>  activeFleet                           │
 *  │  • Same Drone objects, referenced from the HashMap      │
 *  │  • O(n) sequential scan during the simulation tick      │
 *  │  • Used for: broadcast status updates, battery checks,  │
 *  │    telemetry logging, finding nearest available drone   │
 *  └─────────────────────────────────────────────────────────┘
 *
 * The two structures hold references to the same Drone objects —
 * mutating a drone through either structure mutates the shared object.
 */
public class FleetManager {

    // Primary lookup structure: O(1) access by drone ID
    private final Map<String, Drone> droneRegistry = new HashMap<>();

    // Secondary iteration structure: O(n) full-fleet sweeps
    private final List<Drone> activeFleet = new ArrayList<>();

    // ── Registration ──────────────────────────────────────────────────────────

    /**
     * Registers a new drone in both structures.
     * Both the HashMap and ArrayList point to the same Drone instance.
     */
    public void registerDrone(Drone drone) {
        if (droneRegistry.containsKey(drone.getDroneId())) {
            System.out.println("[FLEET] Warning: Drone " + drone.getDroneId() + " already registered.");
            return;
        }
        droneRegistry.put(drone.getDroneId(), drone);
        activeFleet.add(drone);
        System.out.printf("[FLEET] Registered drone: %s%n", drone);
    }

    /**
     * Removes a drone from the fleet (decommissioned or lost).
     */
    public void deregisterDrone(String droneId) {
        Drone removed = droneRegistry.remove(droneId);
        if (removed != null) {
            activeFleet.remove(removed);
            System.out.println("[FLEET] Deregistered drone: " + droneId);
        }
    }

    // ── O(1) Lookup (HashMap) ─────────────────────────────────────────────────

    /**
     * O(1) — Fetch a specific drone by its unique ID.
     * Used by dispatcher, order assignment, status update handlers.
     */
    public Drone getDroneById(String droneId) {
        return droneRegistry.get(droneId);
    }

    /**
     * O(1) — Check if drone ID exists in registry.
     */
    public boolean isDroneRegistered(String droneId) {
        return droneRegistry.containsKey(droneId);
    }

    // ── O(n) Fleet-Wide Operations (ArrayList) ────────────────────────────────

    /**
     * O(n) — Simulation tick: move every drone one step toward its destination.
     * Called once per simulation cycle. Uses ArrayList for sequential iteration.
     *
     * @param tickDistanceKm how far each drone travels per tick
     */
    public void tickAllDrones(double tickDistanceKm) {
        for (Drone drone : activeFleet) {
            if (drone.getStatus() == DroneStatus.IN_TRANSIT
             || drone.getStatus() == DroneStatus.DISPATCHED
             || drone.getStatus() == DroneStatus.RETURNING) {

                boolean arrived = drone.moveTowardDestination(tickDistanceKm);

                if (arrived) {
                    onDroneArrived(drone);
                }

                // Check battery after movement
                if (drone.needsCharging() && drone.getStatus() != DroneStatus.CHARGING) {
                    System.out.printf("[FLEET] ⚡ Drone %s battery critical (%.1f%%) — rerouting to charge%n",
                            drone.getDroneId(), drone.getBatteryLevel());
                    drone.setStatus(DroneStatus.CHARGING);
                }
            }
        }
    }

    /**
     * Callback fired when a drone reaches its current destination waypoint.
     */
    private void onDroneArrived(Drone drone) {
        switch (drone.getStatus()) {
            case DISPATCHED:
            case IN_TRANSIT:
                if (drone.hasPackages()) {
                    drone.setStatus(DroneStatus.DELIVERING);
                    drone.deliverNextPackage();
                    // If more packages remain, set next destination
                    if (drone.hasPackages()) {
                        Package next = drone.peekNextPackage();
                        drone.setDestination(next.getDropoffLocation());
                        drone.setStatus(DroneStatus.IN_TRANSIT);
                    } else {
                        // All delivered — return to base
                        drone.setStatus(DroneStatus.RETURNING);
                    }
                }
                break;
            case RETURNING:
                drone.setStatus(DroneStatus.IDLE);
                drone.setAssignedOrderId(null);
                drone.setDestination(null);
                System.out.printf("[FLEET] Drone %s returned to base. Total deliveries: %d%n",
                        drone.getDroneId(), drone.getTotalDeliveriesCompleted());
                break;
            case CHARGING:
                drone.setBatteryLevel(100.0);
                drone.setStatus(DroneStatus.IDLE);
                System.out.printf("[FLEET] Drone %s fully charged. Ready for dispatch.%n",
                        drone.getDroneId());
                break;
            default:
                break;
        }
    }

    /**
     * O(n) — Find the closest IDLE drone to a given location.
     * Scans ArrayList; returns null if none available.
     */
    public Drone findNearestAvailableDrone(Location target) {
        Drone nearest = null;
        double minDistance = Double.MAX_VALUE;

        for (Drone drone : activeFleet) {
            if (drone.getStatus() == DroneStatus.IDLE) {
                double dist = drone.getCurrentLocation().distanceTo(target);
                if (dist < minDistance) {
                    minDistance = dist;
                    nearest = drone;
                }
            }
        }

        return nearest;
    }

    /**
     * O(n) — Returns all drones currently in a given status.
     */
    public List<Drone> getDronesByStatus(DroneStatus status) {
        return activeFleet.stream()
                .filter(d -> d.getStatus() == status)
                .collect(Collectors.toList());
    }

    /**
     * O(n) — Print a full fleet status report. Uses ArrayList for iteration.
     */
    public void printFleetStatus() {
        System.out.println("\n╔══════════════════════════════════════════════════════╗");
        System.out.println("║              FLEET STATUS REPORT                    ║");
        System.out.println("╚══════════════════════════════════════════════════════╝");
        System.out.printf("  Total drones registered: %d%n", activeFleet.size());
        System.out.printf("  IDLE:        %d%n", getDronesByStatus(DroneStatus.IDLE).size());
        System.out.printf("  IN_TRANSIT:  %d%n", getDronesByStatus(DroneStatus.IN_TRANSIT).size());
        System.out.printf("  DELIVERING:  %d%n", getDronesByStatus(DroneStatus.DELIVERING).size());
        System.out.printf("  RETURNING:   %d%n", getDronesByStatus(DroneStatus.RETURNING).size());
        System.out.printf("  CHARGING:    %d%n", getDronesByStatus(DroneStatus.CHARGING).size());
        System.out.println("  ──────────────────────────────────────────────────────");
        for (Drone drone : activeFleet) {
            System.out.println("  " + drone);
        }
        System.out.println();
    }

    public int getFleetSize()            { return activeFleet.size(); }
    public List<Drone> getActiveFleet()  { return activeFleet; }
    public Map<String, Drone> getRegistry() { return droneRegistry; }
}
