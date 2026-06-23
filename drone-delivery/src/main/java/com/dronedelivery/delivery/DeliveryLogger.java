package com.dronedelivery.delivery;

import com.dronedelivery.model.AssignmentLog;
import com.dronedelivery.model.AssignmentLog.EventType;

import java.util.LinkedList;
import java.util.List;
import java.util.stream.Collectors;

/**
 * ═══════════════════════════════════════════════════════════════
 * COMPONENT 4: Delivery Logs (LinkedList Chronicle)
 * ═══════════════════════════════════════════════════════════════
 *
 * Maintains a complete, ordered event history for the entire system
 * using a LinkedList<AssignmentLog>.
 *
 *  ┌──────────────────────────────────────────────────────────┐
 *  │ LinkedList<AssignmentLog>  eventLog                      │
 *  │  • addLast(): O(1) append — no memory reallocation       │
 *  │  • Chronological order preserved naturally               │
 *  │  • No random access needed — always read sequentially    │
 *  │  • Unbounded: grows as long as the simulation runs       │
 *  └──────────────────────────────────────────────────────────┘
 *
 * Why LinkedList over ArrayList for logs?
 *   - ArrayList.add() is amortized O(1) but triggers O(n) array copy
 *     when capacity is exceeded — unpredictable latency spikes.
 *   - LinkedList.addLast() is always O(1) — guaranteed constant time
 *     for every append, critical in a real-time simulation tick.
 *   - We never need index-based access (log[500]) — only sequential
 *     reads for audit export or tail-viewing, which LinkedList handles
 *     with its iterator just as efficiently.
 */
public class DeliveryLogger {

    /** The chronological event chronicle. */
    private final LinkedList<AssignmentLog> eventLog = new LinkedList<>();

    // ── Logging API ───────────────────────────────────────────────────────────

    /**
     * O(1) — Appends a new event to the tail of the log.
     */
    public void log(EventType type, String droneId, String orderId, String details) {
        AssignmentLog entry = new AssignmentLog(type, droneId, orderId, details);
        eventLog.addLast(entry);  // O(1) — core advantage of LinkedList
        System.out.println("  [LOG] " + entry);
    }

    // ── Convenience log methods (reduce boilerplate at call sites) ────────────

    public void logOrderReceived(String orderId, String details) {
        log(EventType.ORDER_RECEIVED, null, orderId, details);
    }

    public void logDroneAssigned(String droneId, String orderId) {
        log(EventType.DRONE_ASSIGNED, droneId, orderId,
                "Drone " + droneId + " assigned to order " + orderId);
    }

    public void logPackageLoaded(String droneId, String packageId) {
        log(EventType.PACKAGE_LOADED, droneId, null,
                "Package " + packageId + " loaded onto drone " + droneId);
    }

    public void logDispatched(String droneId, String orderId, String destination) {
        log(EventType.DRONE_DISPATCHED, droneId, orderId,
                "En route to " + destination);
    }

    public void logDelivered(String droneId, String packageId, String location) {
        log(EventType.PACKAGE_DELIVERED, droneId, null,
                "Package " + packageId + " delivered at " + location);
    }

    public void logReturned(String droneId, String baseLocation) {
        log(EventType.DRONE_RETURNED, droneId, null,
                "Returned to base at " + baseLocation);
    }

    public void logAlert(String details) {
        log(EventType.SYSTEM_ALERT, null, null, details);
    }

    // ── Query / Export ────────────────────────────────────────────────────────

    /**
     * Returns the last N log entries (tail view — O(n) where n = count).
     */
    public List<AssignmentLog> getRecentLogs(int count) {
        int size = eventLog.size();
        int from = Math.max(0, size - count);
        return eventLog.stream().skip(from).collect(Collectors.toList());
    }

    /**
     * Returns all log entries for a specific drone (O(n) full scan).
     */
    public List<AssignmentLog> getLogsByDrone(String droneId) {
        return eventLog.stream()
                .filter(e -> droneId.equals(e.getDroneId()))
                .collect(Collectors.toList());
    }

    /**
     * Returns all log entries for a specific order (O(n) full scan).
     */
    public List<AssignmentLog> getLogsByOrder(String orderId) {
        return eventLog.stream()
                .filter(e -> orderId.equals(e.getOrderId()))
                .collect(Collectors.toList());
    }

    /**
     * Prints the complete event history in chronological order.
     * Iterates the LinkedList from head to tail — O(n).
     */
    public void printFullLog() {
        System.out.println("\n╔══════════════════════════════════════════════════════╗");
        System.out.println("║              COMPLETE EVENT LOG                     ║");
        System.out.println("╚══════════════════════════════════════════════════════╝");
        System.out.printf("  Total events recorded: %d%n%n", eventLog.size());
        for (AssignmentLog entry : eventLog) {
            System.out.println("  " + entry);
        }
        System.out.println();
    }

    public int getLogSize()                  { return eventLog.size(); }
    public LinkedList<AssignmentLog> getRawLog() { return eventLog; }
}
