package com.dronedelivery;

import com.dronedelivery.airspace.AirspaceGraph.Vertex;
import com.dronedelivery.airspace.AirspaceGraph.Vertex.VertexType;
import com.dronedelivery.model.*;
import com.dronedelivery.model.Order.Priority;
import com.dronedelivery.simulation.SimulationEngine;

import java.time.Instant;
import java.time.temporal.ChronoUnit;
import java.util.Scanner;

/**
 * ═══════════════════════════════════════════════════════════════
 * DRONE DELIVERY SYSTEM — Main Entry Point
 * ═══════════════════════════════════════════════════════════════
 *
 * Scenario: Urban delivery grid, 4 drones, 6 orders of varying
 * priority, one mid-simulation no-fly zone event.
 *
 * Run with:
 *   javac -d out $(find src -name "*.java")
 *   java -cp out com.dronedelivery.Main
 */
public class Main {

    public static void main(String[] args) {
        printBanner();

        SimulationEngine engine = new SimulationEngine();

        // ── 1. Build the airspace graph (Component 3) ─────────────────────────
        System.out.println("\n▶ PHASE 1: Building Airspace Graph");
        System.out.println("  ─────────────────────────────────────────────────────");

        engine.buildAirspaceVertex(new Vertex("V1", new Location(10, 10, "Warehouse-Alpha"), VertexType.WAREHOUSE));
        engine.buildAirspaceVertex(new Vertex("V2", new Location(30, 40, "Intersection-B"),  VertexType.INTERSECTION));
        engine.buildAirspaceVertex(new Vertex("V3", new Location(60, 20, "ChargeStation-C"), VertexType.CHARGE_STATION));
        engine.buildAirspaceVertex(new Vertex("V4", new Location(80, 60, "DropZone-Delta"),  VertexType.DROP_ZONE));
        engine.buildAirspaceVertex(new Vertex("V5", new Location(50, 80, "DropZone-Echo"),   VertexType.DROP_ZONE));
        engine.buildAirspaceVertex(new Vertex("V6", new Location(20, 70, "Intersection-F"),  VertexType.INTERSECTION));

        // Connect corridors: (fromId, toId, windPenalty, riskFactor)
        engine.buildAirspaceCorridor("V1", "V2", 0.1, 0.05);
        engine.buildAirspaceCorridor("V1", "V3", 0.0, 0.10);
        engine.buildAirspaceCorridor("V2", "V4", 0.2, 0.00);
        engine.buildAirspaceCorridor("V2", "V6", 0.0, 0.05);
        engine.buildAirspaceCorridor("V3", "V4", 0.1, 0.10);
        engine.buildAirspaceCorridor("V4", "V5", 0.0, 0.00);
        engine.buildAirspaceCorridor("V5", "V6", 0.1, 0.05);
        engine.buildAirspaceCorridor("V6", "V1", 0.2, 0.15);

        // Print graph adjacency list
        engine.getAirspaceGraph().printGraph();

        // Demonstrate Dijkstra pathfinding
        System.out.println("\n  [PATHFIND] Shortest path V1 → V4:");
        engine.getAirspaceGraph().findShortestPath("V1", "V4")
              .forEach(v -> System.out.print("  " + v.getId() + " "));
        System.out.println();

        // ── 2. Register the drone fleet (Component 1) ─────────────────────────
        System.out.println("\n▶ PHASE 2: Registering Fleet");
        System.out.println("  ─────────────────────────────────────────────────────");

        Location base = new Location(10, 10, "Warehouse-Alpha");
        engine.setHomeBase(base);

        engine.addDrone(new Drone("DRN-001", "HeavyLifter-X1", base, 15.0, 60.0));
        engine.addDrone(new Drone("DRN-002", "SwiftWing-S2",   new Location(25, 15, "Base-B"), 8.0, 80.0));
        engine.addDrone(new Drone("DRN-003", "SwiftWing-S2",   new Location(55, 25, "Base-C"), 8.0, 80.0));
        engine.addDrone(new Drone("DRN-004", "MicroDeliver-M3",new Location(70, 70, "Base-D"), 4.0, 100.0));

        engine.getFleetManager().printFleetStatus();

        // ── 3. Submit orders to the PriorityQueue (Component 2) ──────────────
        System.out.println("\n▶ PHASE 3: Submitting Orders to Dispatch Queue");
        System.out.println("  ─────────────────────────────────────────────────────");

        Instant now = Instant.now();

        // CRITICAL order — dispatched first regardless of insertion order
        engine.submitOrder(new Order(
                "ORD-001", "CUST-A",
                new Location(10, 10, "Warehouse-Alpha"),
                new Location(80, 60, "Hospital-Emergency"),
                Priority.CRITICAL, now.plus(30, ChronoUnit.MINUTES)));

        engine.submitOrder(new Order(
                "ORD-002", "CUST-B",
                new Location(10, 10, "Warehouse-Alpha"),
                new Location(50, 80, "Apartment-Echo"),
                Priority.HIGH, now.plus(2, ChronoUnit.HOURS)));

        engine.submitOrder(new Order(
                "ORD-003", "CUST-C",
                new Location(10, 10, "Warehouse-Alpha"),
                new Location(30, 40, "Office-Beta"),
                Priority.STANDARD, now.plus(4, ChronoUnit.HOURS)));

        engine.submitOrder(new Order(
                "ORD-004", "CUST-D",
                new Location(10, 10, "Warehouse-Alpha"),
                new Location(60, 20, "Factory-Gamma"),
                Priority.LOW, now.plus(8, ChronoUnit.HOURS)));

        // Two more orders arrive during tick 2 (added below in the loop)

        engine.getDispatchQueue().printQueueStatus();

        // ── 4. Demonstrate Quadtree (Component 5) ─────────────────────────────
        System.out.println("\n▶ PHASE 4: Spatial Index Demo");
        System.out.println("  ─────────────────────────────────────────────────────");
        engine.getSpatialIndex().printStructure("  ");

        Location queryPoint = new Location(40, 40, "Incident-Point");
        Drone spatialNearest = engine.getSpatialIndex().findNearestDrone(queryPoint);
        System.out.println("  Nearest drone to " + queryPoint + ": "
                + (spatialNearest != null ? spatialNearest.getDroneId() : "none"));

        // ── 4.5 Prompt for Custom Order ──────────────────────────────────────────
        System.out.println("\n▶ PHASE 4.5: Enter Custom Delivery Location");
        System.out.println("  ─────────────────────────────────────────────────────");
        
        Scanner scanner = new Scanner(System.in);
        try {
            System.out.print("  Enter X coordinate: ");
            double x = Double.parseDouble(scanner.nextLine().trim());
            
            System.out.print("  Enter Y coordinate: ");
            double y = Double.parseDouble(scanner.nextLine().trim());
            
            System.out.print("  Enter Location Name: ");
            String locName = scanner.nextLine().trim();
            
            Location customLoc = new Location(x, y, locName);
            Order customOrder = new Order(
                    "ORD-CUSTOM", "CUST-ME",
                    new Location(10, 10, "Warehouse-Alpha"),
                    customLoc,
                    Priority.STANDARD, now.plus(4, ChronoUnit.HOURS));
                    
            engine.submitOrder(customOrder);
            System.out.println("  ✅ Custom order submitted to: " + customLoc);
        } catch (Exception e) {
            System.out.println("  ❌ Invalid input. Skipping custom order.");
        }

        // ── 5. Run simulation ticks ────────────────────────────────────────────
        System.out.println("\n▶ PHASE 5: Running Simulation");

        for (int tick = 1; tick <= 8; tick++) {

            // Mid-simulation events
            if (tick == 3) {
                System.out.println("\n  [EVENT] 🚧 Emergency! Activating no-fly zone at Intersection-B (V2)");
                engine.activateNoFlyZone("V2");
            }

            if (tick == 4) {
                System.out.println("\n  [EVENT] Two new orders arriving...");
                engine.submitOrder(new Order(
                        "ORD-005", "CUST-E",
                        new Location(20, 15, "Depot-South"),
                        new Location(20, 70, "Mall-North"),
                        Priority.HIGH, now.plus(1, ChronoUnit.HOURS)));
                engine.submitOrder(new Order(
                        "ORD-006", "CUST-F",
                        new Location(20, 15, "Depot-South"),
                        new Location(60, 20, "Factory-Gamma"),
                        Priority.STANDARD, now.plus(5, ChronoUnit.HOURS)));
            }

            engine.tick();
        }

        // ── 6. Final Reports ──────────────────────────────────────────────────
        System.out.println("\n\n▶ PHASE 6: Final System Reports");
        engine.getFleetManager().printFleetStatus();

        System.out.println("\n  [QUADTREE] Post-simulation spatial structure:");
        engine.getSpatialIndex().printStructure("  ");

        engine.getDeliveryLogger().printFullLog();

        printFooter(engine);
    }

    // ── Cosmetic helpers ──────────────────────────────────────────────────────

    private static void printBanner() {
        System.out.println("╔══════════════════════════════════════════════════════════╗");
        System.out.println("║     AUTONOMOUS DRONE DELIVERY & ROUTE OPTIMIZATION      ║");
        System.out.println("║              Java Simulation System v1.0                ║");
        System.out.println("╚══════════════════════════════════════════════════════════╝");
        System.out.println();
        System.out.println("  Data Structures in use:");
        System.out.println("  • Component 1 — HashMap<String,Drone> + ArrayList<Drone>");
        System.out.println("  • Component 2 — PriorityQueue<Order>  (min-heap)");
        System.out.println("  • Component 3 — Graph via HashMap<Vertex,List<Edge>> + Dijkstra");
        System.out.println("  • Component 4 — Stack<Package> (LIFO) + LinkedList<Log>");
        System.out.println("  • Component 5 — Quadtree (recursive 2D spatial partition)");
    }

    private static void printFooter(SimulationEngine engine) {
        System.out.println("╔══════════════════════════════════════════════════════════╗");
        System.out.println("║                  SIMULATION COMPLETE                   ║");
        System.out.println("╚══════════════════════════════════════════════════════════╝");
        System.out.printf("  Total ticks run:         %d%n",   engine.getCurrentTick());
        System.out.printf("  Total orders submitted:  %d%n",   engine.getDispatchQueue().getTotalReceived());
        System.out.printf("  Total orders dispatched: %d%n",   engine.getDispatchQueue().getTotalDispatched());
        System.out.printf("  Log entries recorded:    %d%n",   engine.getDeliveryLogger().getLogSize());
        System.out.printf("  Fleet size:              %d%n",   engine.getFleetManager().getFleetSize());

        int totalDeliveries = engine.getFleetManager().getActiveFleet().stream()
                .mapToInt(d -> d.getTotalDeliveriesCompleted()).sum();
        double totalKm = engine.getFleetManager().getActiveFleet().stream()
                .mapToDouble(d -> d.getTotalDistanceFlownKm()).sum();
        System.out.printf("  Packages delivered:      %d%n",   totalDeliveries);
        System.out.printf("  Total km flown:          %.2f%n", totalKm);
        System.out.println();
    }
}
