package com.dronedelivery.model;

import java.util.Stack;

/**
 * Represents a single drone unit in the fleet.
 *
 * Component 1 (Fleet Management) stores drones in:
 *   - HashMap<String, Drone>  → O(1) lookup by droneId
 *   - ArrayList<Drone>        → iteration during simulation ticks
 *
 * Component 4 (Package Loading) uses a Stack<Package> per drone
 * to enforce LIFO drop-off ordering on multi-stop routes.
 */
public class Drone {

    // ── Identity ─────────────────────────────────────────────────────────────
    private final String droneId;
    private final String model;

    // ── Physical state ────────────────────────────────────────────────────────
    private Location currentLocation;
    private DroneStatus status;
    private double batteryLevel;      // 0.0 – 100.0 (percent)
    private double maxPayloadKg;
    private double currentPayloadKg;
    private double speedKmh;

    // ── Active assignment ─────────────────────────────────────────────────────
    private String assignedOrderId;       // null when IDLE
    private Location destination;         // current flight target

    /**
     * LIFO package stack — the last package loaded is the first to be dropped.
     * Models a drone belly-loaded at the warehouse: bottom package = last stop,
     * top package = first stop.
     */
    private final Stack<Package> packageStack;

    // ── Simulation metrics ────────────────────────────────────────────────────
    private int totalDeliveriesCompleted;
    private double totalDistanceFlownKm;

    // ─────────────────────────────────────────────────────────────────────────
    public Drone(String droneId, String model, Location homeBase,
                 double maxPayloadKg, double speedKmh) {
        this.droneId = droneId;
        this.model = model;
        this.currentLocation = homeBase;
        this.maxPayloadKg = maxPayloadKg;
        this.speedKmh = speedKmh;
        this.batteryLevel = 100.0;
        this.status = DroneStatus.IDLE;
        this.packageStack = new Stack<>();
        this.totalDeliveriesCompleted = 0;
        this.totalDistanceFlownKm = 0.0;
    }

    // ── Package stack operations (Component 4) ────────────────────────────────

    /**
     * Loads a package onto this drone (push). Fails if payload limit exceeded.
     * @return true if successfully loaded
     */
    public boolean loadPackage(Package pkg) {
        if (currentPayloadKg + pkg.getWeightKg() > maxPayloadKg) {
            System.out.printf("  [LOAD FAIL] Drone %s cannot carry %.2f kg — at capacity (%.2f/%.2f kg)%n",
                    droneId, pkg.getWeightKg(), currentPayloadKg, maxPayloadKg);
            return false;
        }
        packageStack.push(pkg);
        currentPayloadKg += pkg.getWeightKg();
        System.out.printf("  [LOAD] Drone %s loaded package %s (%.2f kg) — stack depth: %d%n",
                droneId, pkg.getPackageId(), pkg.getWeightKg(), packageStack.size());
        return true;
    }

    /**
     * Unloads the top package (pop — LIFO). Called when arriving at a drop point.
     * @return the delivered package, or null if stack is empty
     */
    public Package deliverNextPackage() {
        if (packageStack.isEmpty()) return null;
        Package pkg = packageStack.pop();
        currentPayloadKg -= pkg.getWeightKg();
        totalDeliveriesCompleted++;
        System.out.printf("  [DELIVER] Drone %s delivered package %s — remaining stack: %d%n",
                droneId, pkg.getPackageId(), packageStack.size());
        return pkg;
    }

    /** Peek at the next package to be delivered without removing it. */
    public Package peekNextPackage() {
        return packageStack.isEmpty() ? null : packageStack.peek();
    }

    public boolean hasPackages() { return !packageStack.isEmpty(); }
    public int packageCount()    { return packageStack.size(); }

    // ── Movement simulation ───────────────────────────────────────────────────

    /**
     * Moves the drone toward its destination by one simulation tick.
     * Returns true when the drone has arrived.
     */
    public boolean moveTowardDestination(double tickDistanceKm) {
        if (destination == null) return false;

        double remaining = currentLocation.distanceTo(destination);

        if (remaining <= tickDistanceKm) {
            // Arrived
            totalDistanceFlownKm += remaining;
            batteryLevel -= remaining * 0.5; // 0.5% battery per km
            currentLocation = destination;
            return true;
        } else {
            // Partial move along straight-line vector
            double ratio = tickDistanceKm / remaining;
            double newX = currentLocation.getX() + ratio * (destination.getX() - currentLocation.getX());
            double newY = currentLocation.getY() + ratio * (destination.getY() - currentLocation.getY());
            currentLocation = new Location(newX, newY,
                    "Drone-" + droneId + "-pos");
            totalDistanceFlownKm += tickDistanceKm;
            batteryLevel -= tickDistanceKm * 0.5;
            return false;
        }
    }

    public boolean needsCharging() { return batteryLevel < 20.0; }

    // ── Getters / Setters ─────────────────────────────────────────────────────

    public String getDroneId()                  { return droneId; }
    public String getModel()                    { return model; }
    public Location getCurrentLocation()        { return currentLocation; }
    public void setCurrentLocation(Location l)  { this.currentLocation = l; }
    public DroneStatus getStatus()              { return status; }
    public void setStatus(DroneStatus status)   { this.status = status; }
    public double getBatteryLevel()             { return batteryLevel; }
    public void setBatteryLevel(double b)       { this.batteryLevel = b; }
    public double getMaxPayloadKg()             { return maxPayloadKg; }
    public double getCurrentPayloadKg()         { return currentPayloadKg; }
    public double getSpeedKmh()                 { return speedKmh; }
    public String getAssignedOrderId()          { return assignedOrderId; }
    public void setAssignedOrderId(String id)   { this.assignedOrderId = id; }
    public Location getDestination()            { return destination; }
    public void setDestination(Location dest)   { this.destination = dest; }
    public int getTotalDeliveriesCompleted()     { return totalDeliveriesCompleted; }
    public double getTotalDistanceFlownKm()      { return totalDistanceFlownKm; }

    @Override
    public String toString() {
        return String.format("Drone[%s | %s | Battery: %.1f%% | Status: %-12s | Pos: %s | Pkgs: %d]",
                droneId, model, batteryLevel, status, currentLocation, packageStack.size());
    }
}
