package com.dronedelivery.model;

import java.time.Instant;
import java.util.Comparator;

/**
 * Represents a customer delivery request.
 *
 * Component 2 (Order Intake) places Orders into a PriorityQueue<Order>.
 * The comparator on this class determines dispatch urgency:
 *   - Lower priority number  = dispatched first (highest urgency)
 *   - Earlier deadline       = dispatched first (time-window enforcement)
 */
public class Order {

    public enum Priority {
        CRITICAL(1),    // Medical supplies, emergency shipments
        HIGH(2),        // Same-day express
        STANDARD(3),    // Next-window delivery
        LOW(4);         // Economy / batch shipment

        private final int level;
        Priority(int level) { this.level = level; }
        public int getLevel() { return level; }
    }

    // ── Identity ──────────────────────────────────────────────────────────────
    private final String orderId;
    private final String customerId;

    // ── Logistics ─────────────────────────────────────────────────────────────
    private final Location pickupLocation;
    private final Location dropoffLocation;
    private final Priority priority;
    private final Instant deadline;         // Latest acceptable delivery time
    private final Instant receivedAt;       // When the order entered the system
    private String assignedDroneId;         // null until dispatched

    // ── Status ────────────────────────────────────────────────────────────────
    public enum OrderStatus { PENDING, DISPATCHED, IN_TRANSIT, DELIVERED, FAILED }
    private OrderStatus status;

    // ─────────────────────────────────────────────────────────────────────────
    public Order(String orderId, String customerId,
                 Location pickupLocation, Location dropoffLocation,
                 Priority priority, Instant deadline) {
        this.orderId = orderId;
        this.customerId = customerId;
        this.pickupLocation = pickupLocation;
        this.dropoffLocation = dropoffLocation;
        this.priority = priority;
        this.deadline = deadline;
        this.receivedAt = Instant.now();
        this.status = OrderStatus.PENDING;
    }

    // ── Priority Queue Comparator ─────────────────────────────────────────────

    /**
     * Comparator used by PriorityQueue<Order> in the Dispatch Queue.
     *
     * Sorting logic (ascending = highest urgency first):
     *   1. Priority tier (CRITICAL < HIGH < STANDARD < LOW)
     *   2. Deadline (earlier deadline dispatched first — SLA enforcement)
     *   3. Received time (FIFO tiebreaker for equal priority + deadline)
     */
    public static final Comparator<Order> DISPATCH_COMPARATOR =
            Comparator.comparingInt((Order o) -> o.priority.getLevel())
                      .thenComparing(o -> o.deadline)
                      .thenComparing(o -> o.receivedAt);

    // ── Getters / Setters ─────────────────────────────────────────────────────

    public String getOrderId()              { return orderId; }
    public String getCustomerId()           { return customerId; }
    public Location getPickupLocation()     { return pickupLocation; }
    public Location getDropoffLocation()    { return dropoffLocation; }
    public Priority getPriority()           { return priority; }
    public Instant getDeadline()            { return deadline; }
    public Instant getReceivedAt()          { return receivedAt; }
    public String getAssignedDroneId()      { return assignedDroneId; }
    public void setAssignedDroneId(String id) { this.assignedDroneId = id; }
    public OrderStatus getStatus()          { return status; }
    public void setStatus(OrderStatus s)    { this.status = s; }

    @Override
    public String toString() {
        return String.format("Order[%s | Customer: %s | Priority: %-8s | Deadline: %s | Status: %s]",
                orderId, customerId, priority, deadline, status);
    }
}
