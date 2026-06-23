package com.dronedelivery.airspace;

import com.dronedelivery.model.Location;

import java.util.*;

/**
 * ═══════════════════════════════════════════════════════════════
 * COMPONENT 3: Airspace & Pathfinding Network
 * ═══════════════════════════════════════════════════════════════
 *
 * Models the delivery grid as a weighted, undirected graph where:
 *   • Vertices = Waypoints (warehouses, charge stations, drop zones)
 *   • Edges    = Flight corridors between waypoints
 *   • Weight   = Composite cost: distance + wind penalty + risk factor
 *
 *  ┌──────────────────────────────────────────────────────────┐
 *  │ HashMap<Vertex, List<Edge>>  adjacencyList               │
 *  │  • Key   = Vertex (a named waypoint with a Location)     │
 *  │  • Value = List of Edges from that vertex                │
 *  │  • Adding vertex:    O(1)                                │
 *  │  • Adding edge:      O(1) amortized                      │
 *  │  • Getting neighbors: O(1)                               │
 *  │  • Dijkstra's algorithm: O((V + E) log V)                │
 *  └──────────────────────────────────────────────────────────┘
 *
 * Why Adjacency List over Adjacency Matrix?
 *   - Delivery grids are SPARSE: most waypoints connect to 3–6 neighbors,
 *     not all N waypoints. A matrix wastes O(V²) space for near-zero cells.
 *   - List uses O(V + E) space — efficient for sparse real-world maps.
 *   - Iterating neighbors (for Dijkstra) is O(degree) not O(V).
 */
public class AirspaceGraph {

    // ── Inner Types ───────────────────────────────────────────────────────────

    /** A named waypoint in the delivery network. */
    public static class Vertex {
        private final String id;
        private final Location location;
        private final VertexType type;
        private boolean noFlyZone; // Dynamically blocked airspace

        public enum VertexType {
            WAREHOUSE, CHARGE_STATION, DROP_ZONE, INTERSECTION, RESTRICTED
        }

        public Vertex(String id, Location location, VertexType type) {
            this.id = id;
            this.location = location;
            this.type = type;
            this.noFlyZone = (type == VertexType.RESTRICTED);
        }

        public String getId()           { return id; }
        public Location getLocation()   { return location; }
        public VertexType getType()     { return type; }
        public boolean isNoFlyZone()    { return noFlyZone; }
        public void setNoFlyZone(boolean b) { noFlyZone = b; }

        @Override
        public boolean equals(Object o) {
            if (this == o) return true;
            if (!(o instanceof Vertex)) return false;
            return id.equals(((Vertex) o).id);
        }

        @Override
        public int hashCode() { return id.hashCode(); }

        @Override
        public String toString() {
            return String.format("Vertex[%s | %s | %s]", id, type, location);
        }
    }

    /** A weighted directed flight corridor between two vertices. */
    public static class Edge {
        private final Vertex from;
        private final Vertex to;
        private final double distanceKm;
        private final double windPenalty;   // Extra cost from headwind (0.0 = no wind)
        private final double riskFactor;    // 0.0 (safe) – 1.0 (dangerous)

        public Edge(Vertex from, Vertex to, double distanceKm,
                    double windPenalty, double riskFactor) {
            this.from = from;
            this.to = to;
            this.distanceKm = distanceKm;
            this.windPenalty = windPenalty;
            this.riskFactor = riskFactor;
        }

        /**
         * Composite travel cost used by Dijkstra.
         * Weights distance, wind resistance, and safety penalty.
         */
        public double getCost() {
            return distanceKm * (1.0 + windPenalty) * (1.0 + riskFactor);
        }

        public Vertex getFrom()         { return from; }
        public Vertex getTo()           { return to; }
        public double getDistanceKm()   { return distanceKm; }

        @Override
        public String toString() {
            return String.format("Edge[%s → %s | %.2f km | cost: %.2f]",
                    from.getId(), to.getId(), distanceKm, getCost());
        }
    }

    // ── Graph Storage ─────────────────────────────────────────────────────────

    /** The adjacency list: maps each vertex to its list of outgoing edges. */
    private final Map<Vertex, List<Edge>> adjacencyList = new HashMap<>();

    /** Quick ID-to-Vertex lookup so callers don't need to hold Vertex refs. */
    private final Map<String, Vertex> vertexIndex = new HashMap<>();

    // ── Graph Construction ────────────────────────────────────────────────────

    public void addVertex(Vertex vertex) {
        adjacencyList.putIfAbsent(vertex, new ArrayList<>());
        vertexIndex.put(vertex.getId(), vertex);
        System.out.printf("[GRAPH] Added vertex: %s%n", vertex);
    }

    /** Adds an undirected edge (bidirectional flight corridor). */
    public void addEdge(String fromId, String toId,
                        double windPenalty, double riskFactor) {
        Vertex from = vertexIndex.get(fromId);
        Vertex to   = vertexIndex.get(toId);
        if (from == null || to == null) {
            System.out.println("[GRAPH] Error: vertex not found for edge " + fromId + " → " + toId);
            return;
        }
        double distance = from.getLocation().distanceTo(to.getLocation());
        Edge forward = new Edge(from, to, distance, windPenalty, riskFactor);
        Edge reverse = new Edge(to, from, distance, windPenalty, riskFactor);
        adjacencyList.get(from).add(forward);
        adjacencyList.get(to).add(reverse);
    }

    public void blockVertex(String id) {
        Vertex v = vertexIndex.get(id);
        if (v != null) {
            v.setNoFlyZone(true);
            System.out.println("[GRAPH] ⛔ No-fly zone activated: " + id);
        }
    }

    public void unblockVertex(String id) {
        Vertex v = vertexIndex.get(id);
        if (v != null) {
            v.setNoFlyZone(false);
            System.out.println("[GRAPH] ✅ No-fly zone lifted: " + id);
        }
    }

    // ── Pathfinding: Dijkstra's Algorithm ────────────────────────────────────

    /**
     * Finds the lowest-cost path from source to target using Dijkstra's.
     * Skips no-fly zones automatically.
     *
     * Time complexity: O((V + E) log V) using a min-heap PriorityQueue.
     *
     * @return ordered list of vertices forming the path, empty if unreachable
     */
    public List<Vertex> findShortestPath(String sourceId, String targetId) {
        Vertex source = vertexIndex.get(sourceId);
        Vertex target = vertexIndex.get(targetId);
        if (source == null || target == null) return Collections.emptyList();

        // dist[] — best known cost to reach each vertex
        Map<Vertex, Double> dist = new HashMap<>();
        // prev[] — previous vertex on the optimal path
        Map<Vertex, Vertex> prev = new HashMap<>();

        // Min-heap: (cost, vertex) — always processes cheapest next
        PriorityQueue<Map.Entry<Double, Vertex>> minHeap =
                new PriorityQueue<>(Comparator.comparingDouble(Map.Entry::getKey));

        // Initialise all distances to infinity
        for (Vertex v : adjacencyList.keySet()) {
            dist.put(v, Double.MAX_VALUE);
        }
        dist.put(source, 0.0);
        minHeap.offer(Map.entry(0.0, source));

        Set<Vertex> visited = new HashSet<>();

        while (!minHeap.isEmpty()) {
            Map.Entry<Double, Vertex> entry = minHeap.poll();
            double currentCost = entry.getKey();
            Vertex current = entry.getValue();

            if (visited.contains(current)) continue;
            visited.add(current);

            if (current.equals(target)) break; // Found optimal path

            List<Edge> neighbors = adjacencyList.getOrDefault(current, Collections.emptyList());
            for (Edge edge : neighbors) {
                Vertex neighbor = edge.getTo();
                if (visited.contains(neighbor) || neighbor.isNoFlyZone()) continue;

                double newCost = currentCost + edge.getCost();
                if (newCost < dist.getOrDefault(neighbor, Double.MAX_VALUE)) {
                    dist.put(neighbor, newCost);
                    prev.put(neighbor, current);
                    minHeap.offer(Map.entry(newCost, neighbor));
                }
            }
        }

        // Reconstruct path by walking back through prev[]
        return reconstructPath(prev, source, target);
    }

    private List<Vertex> reconstructPath(Map<Vertex, Vertex> prev,
                                          Vertex source, Vertex target) {
        LinkedList<Vertex> path = new LinkedList<>();
        Vertex current = target;

        while (current != null && !current.equals(source)) {
            path.addFirst(current);
            current = prev.get(current);
        }

        if (current == null) return Collections.emptyList(); // No path found
        path.addFirst(source);
        return path;
    }

    // ── Utilities ─────────────────────────────────────────────────────────────

    public Vertex getVertex(String id)            { return vertexIndex.get(id); }
    public List<Edge> getEdges(Vertex v)          { return adjacencyList.getOrDefault(v, Collections.emptyList()); }
    public int getVertexCount()                   { return adjacencyList.size(); }

    public void printGraph() {
        System.out.println("\n  [AIRSPACE GRAPH] " + getVertexCount() + " vertices");
        for (Map.Entry<Vertex, List<Edge>> entry : adjacencyList.entrySet()) {
            System.out.println("  " + entry.getKey().getId() + " →");
            for (Edge e : entry.getValue()) {
                System.out.printf("      %s%n", e);
            }
        }
    }
}
