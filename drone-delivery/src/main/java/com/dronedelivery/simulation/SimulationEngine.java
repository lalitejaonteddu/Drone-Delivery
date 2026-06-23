package com.dronedelivery.simulation;

import com.dronedelivery.airspace.AirspaceGraph;
import com.dronedelivery.airspace.AirspaceGraph.Vertex;
import com.dronedelivery.delivery.DeliveryLogger;
import com.dronedelivery.fleet.FleetManager;
import com.dronedelivery.model.*;
import com.dronedelivery.model.Package;
import com.dronedelivery.model.AssignmentLog.EventType;
import com.dronedelivery.order.DispatchQueue;

import java.util.List;

/**
 * ═══════════════════════════════════════════════════════════════
 * SIMULATION CORE
 * ═══════════════════════════════════════════════════════════════
 *
 * Orchestrates all 5 components in a discrete-time simulation loop.
 * Each "tick" represents one time step:
 *
 *  1. Dispatch: Poll dispatch queue → assign nearest available drone
 *  2. Move:     Advance every drone one step (FleetManager.tick)
 *  3. Spatial:  Rebuild Quadtree with updated drone positions
 *  4. Log:      Append events to the LinkedList delivery log
 *
 *  Component wiring:
 *  ┌──────────────┐     polls      ┌──────────────────┐
 *  │DispatchQueue │ ─────────────► │  FleetManager    │
 *  │PriorityQueue │     assigns    │  HashMap+List    │
 *  └──────────────┘ ◄───────────── └──────────────────┘
 *          │                               │
 *          │ pathfind                      │ moves/delivers
 *          ▼                               ▼
 *  ┌──────────────┐              ┌──────────────────┐
 *  │AirspaceGraph │              │  DeliveryLogger  │
 *  │  HashMap     │              │  LinkedList      │
 *  │  +Dijkstra   │              └──────────────────┘
 *  └──────────────┘
 *          │
 *          │ spatial index
 *          ▼
 *  ┌──────────────┐
 *  │  Quadtree    │
 *  │  (nearest    │
 *  │   drone)     │
 *  └──────────────┘
 */
public class SimulationEngine {

    // ── The 5 Components ──────────────────────────────────────────────────────
    private final FleetManager    fleetManager;
    private final DispatchQueue   dispatchQueue;
    private final AirspaceGraph   airspaceGraph;
    private final DeliveryLogger  deliveryLogger;
    private       Quadtree        spatialIndex;

    // ── Simulation Config ─────────────────────────────────────────────────────
    private final double TICK_DISTANCE_KM = 2.0; // km each drone moves per tick
    private final double MAP_SIZE         = 100.0; // 100 x 100 km airspace
    private int currentTick = 0;

    // ── Home base (drones return here) ────────────────────────────────────────
    private Location homeBase;

    public SimulationEngine() {
        this.fleetManager   = new FleetManager();
        this.dispatchQueue  = new DispatchQueue();
        this.airspaceGraph  = new AirspaceGraph();
        this.deliveryLogger = new DeliveryLogger();
        this.spatialIndex   = new Quadtree(
                new Quadtree.BoundingBox(0, 0, MAP_SIZE, MAP_SIZE));
    }

    // ── Setup API ─────────────────────────────────────────────────────────────

    public void setHomeBase(Location location) {
        this.homeBase = location;
    }

    public void addDrone(Drone drone) {
        fleetManager.registerDrone(drone);
    }

    public void submitOrder(Order order) {
        dispatchQueue.submitOrder(order);
        deliveryLogger.logOrderReceived(order.getOrderId(),
                "Priority=" + order.getPriority() + " Deadline=" + order.getDeadline());
    }

    public void buildAirspaceVertex(Vertex vertex) {
        airspaceGraph.addVertex(vertex);
    }

    public void buildAirspaceCorridor(String fromId, String toId,
                                      double wind, double risk) {
        airspaceGraph.addEdge(fromId, toId, wind, risk);
    }

    public void activateNoFlyZone(String vertexId) {
        airspaceGraph.blockVertex(vertexId);
        deliveryLogger.logAlert("No-fly zone activated at " + vertexId);
    }

    // ── Main Simulation Tick ──────────────────────────────────────────────────

    /**
     * Advances the simulation by one tick.
     * Called in a loop by the runner: for (int i=0; i<maxTicks; i++) engine.tick();
     */
    public void tick() {
        currentTick++;
        System.out.println("\n━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━");
        System.out.printf("  SIMULATION TICK %d%n", currentTick);
        System.out.println("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━");

        // ── Step 1: Dispatch pending orders ──────────────────────────────────
        dispatchPendingOrders();

        // ── Step 2: Advance all drones (Component 1 tick loop) ───────────────
        fleetManager.tickAllDrones(TICK_DISTANCE_KM);

        // ── Step 3: Rebuild spatial index with new drone positions ───────────
        rebuildSpatialIndex();

        // ── Step 4: Print live fleet summary ─────────────────────────────────
        dispatchQueue.printQueueStatus();
    }

    // ── Dispatch Logic ────────────────────────────────────────────────────────

    /**
     * For each pending order (in priority order), find the nearest available
     * drone using the Quadtree spatial index and assign it.
     */
    private void dispatchPendingOrders() {
        while (dispatchQueue.hasPendingOrders()) {

            // Peek first — don't consume if no drone is available
            Order order = dispatchQueue.peekNextOrder();
            Location pickup = order.getPickupLocation();

            // Use Quadtree to find spatially nearest drone (Component 5)
            Drone nearest = spatialIndex.findNearestDrone(pickup);

            // Fallback: linear scan if Quadtree hasn't been built yet
            if (nearest == null || nearest.getStatus() != DroneStatus.IDLE) {
                nearest = fleetManager.findNearestAvailableDrone(pickup);
            }

            if (nearest == null) {
                System.out.println("  [DISPATCH] No available drones. Order " + order.getOrderId() + " waiting.");
                break;
            }

            // Consume the order now that we have a drone
            dispatchQueue.pollNextOrder();

            // Calculate path using Dijkstra (Component 3)
            List<Vertex> path = findPath(nearest.getCurrentLocation(), pickup);
            printPath(path, nearest.getDroneId(), order.getOrderId());

            // Load packages onto the drone's Stack (Component 4 LIFO)
            Package pkg = new Package(
                    "PKG-" + order.getOrderId(),
                    order.getOrderId(),
                    2.5, // kg
                    5.0, // liters
                    order.getDropoffLocation());
            nearest.loadPackage(pkg);

            // Set drone in motion
            nearest.setDestination(order.getDropoffLocation());
            nearest.setStatus(DroneStatus.DISPATCHED);
            nearest.setAssignedOrderId(order.getOrderId());
            order.setAssignedDroneId(nearest.getDroneId());
            order.setStatus(Order.OrderStatus.IN_TRANSIT);

            // Log the assignment events (Component 4 LinkedList)
            deliveryLogger.logDroneAssigned(nearest.getDroneId(), order.getOrderId());
            deliveryLogger.logPackageLoaded(nearest.getDroneId(), pkg.getPackageId());
            deliveryLogger.logDispatched(nearest.getDroneId(), order.getOrderId(),
                    order.getDropoffLocation().toString());
        }
    }

    /**
     * Attempts Dijkstra pathfinding; falls back to direct line if graph
     * doesn't contain the exact endpoints.
     */
    private List<Vertex> findPath(Location from, Location to) {
        // Try to find matching graph vertices by proximity
        String sourceId = findNearestVertex(from);
        String targetId = findNearestVertex(to);

        if (sourceId != null && targetId != null && !sourceId.equals(targetId)) {
            return airspaceGraph.findShortestPath(sourceId, targetId);
        }
        return java.util.Collections.emptyList();
    }

    private String findNearestVertex(Location loc) {
        String nearest = null;
        double minDist = Double.MAX_VALUE;
        for (int i = 1; i <= 6; i++) {
            String id = "V" + i;
            Vertex v = airspaceGraph.getVertex(id);
            if (v != null) {
                double d = v.getLocation().distanceTo(loc);
                if (d < minDist) {
                    minDist = d;
                    nearest = id;
                }
            }
        }
        return nearest;
    }

    private void printPath(List<Vertex> path, String droneId, String orderId) {
        if (path.isEmpty()) {
            System.out.printf("  [PATH] Drone %s → Order %s: Direct line (no graph path found)%n",
                    droneId, orderId);
            return;
        }
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < path.size(); i++) {
            sb.append(path.get(i).getId());
            if (i < path.size() - 1) sb.append(" → ");
        }
        System.out.printf("  [PATH] Drone %s → Order %s: %s (%d waypoints)%n",
                droneId, orderId, sb, path.size());
    }

    // ── Spatial Index Rebuild ─────────────────────────────────────────────────

    /**
     * Clears and rebuilds the Quadtree each tick with current drone positions.
     * This is necessary because drones move every tick.
     *
     * In production this could be optimized to update-in-place,
     * but a full rebuild keeps correctness guarantees simple.
     */
    private void rebuildSpatialIndex() {
        spatialIndex = new Quadtree(new Quadtree.BoundingBox(0, 0, MAP_SIZE, MAP_SIZE));
        for (Drone drone : fleetManager.getActiveFleet()) {
            spatialIndex.insert(drone);
        }
    }

    // ── Accessors ─────────────────────────────────────────────────────────────

    public FleetManager    getFleetManager()   { return fleetManager; }
    public DispatchQueue   getDispatchQueue()  { return dispatchQueue; }
    public AirspaceGraph   getAirspaceGraph()  { return airspaceGraph; }
    public DeliveryLogger  getDeliveryLogger() { return deliveryLogger; }
    public Quadtree        getSpatialIndex()   { return spatialIndex; }
    public int             getCurrentTick()    { return currentTick; }
}
