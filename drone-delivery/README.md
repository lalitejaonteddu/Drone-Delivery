# Autonomous Drone Delivery & Route Optimization System

## Quick Start
```bash
chmod +x run.sh
./run.sh
```

## Project Layout
```
src/main/java/com/dronedelivery/
├── model/
│   ├── Location.java         # 2D coordinate with distance utility
│   ├── Drone.java            # Drone entity + Stack<Package> (Component 4)
│   ├── DroneStatus.java      # IDLE / IN_TRANSIT / DELIVERING / CHARGING ...
│   ├── Order.java            # Delivery request + DISPATCH_COMPARATOR
│   ├── Package.java          # Physical parcel loaded on drone stack
│   └── AssignmentLog.java    # Immutable log event (appended to LinkedList)
├── fleet/
│   └── FleetManager.java     # COMPONENT 1 — HashMap + ArrayList
├── order/
│   └── DispatchQueue.java    # COMPONENT 2 — PriorityQueue<Order>
├── airspace/
│   └── AirspaceGraph.java    # COMPONENT 3 — HashMap<Vertex,List<Edge>> + Dijkstra
├── delivery/
│   └── DeliveryLogger.java   # COMPONENT 4 — LinkedList<AssignmentLog>
├── simulation/
│   ├── Quadtree.java         # COMPONENT 5 — Recursive 2D spatial partition
│   └── SimulationEngine.java # Orchestration: wires all 5 components
└── Main.java                 # Entry point: scenario setup + tick loop
```

## Data Structure Map

| Component | Structure | Operation | Complexity |
|-----------|-----------|-----------|------------|
| Fleet Lookup | `HashMap<String, Drone>` | Get drone by ID | O(1) |
| Fleet Iteration | `ArrayList<Drone>` | Tick all drones | O(n) |
| Order Queue | `PriorityQueue<Order>` | Dispatch next | O(log n) |
| Order Queue | `PriorityQueue<Order>` | Insert new order | O(log n) |
| Pathfinding | `HashMap<Vertex, List<Edge>>` | Get neighbors | O(1) |
| Pathfinding | Dijkstra on adjacency list | Shortest path | O((V+E) log V) |
| Package Loading | `Stack<Package>` (per drone) | Load / Deliver | O(1) |
| Event History | `LinkedList<AssignmentLog>` | Append event | O(1) guaranteed |
| Nearest Drone | `Quadtree` (4-way spatial) | Find nearest | O(log n) |
