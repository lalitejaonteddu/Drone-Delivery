package com.dronedelivery.model;

import java.time.Instant;

/**
 * A single chronological event record appended to the delivery log.
 *
 * Component 4 uses a LinkedList<AssignmentLog> because:
 *   - Append-only: O(1) tail insertion — no array resizing
 *   - Sequential audit trail: read in order of occurrence
 *   - No random-access needed: we iterate, not index
 */
public class AssignmentLog {

    public enum EventType {
        ORDER_RECEIVED,
        DRONE_ASSIGNED,
        PACKAGE_LOADED,
        DRONE_DISPATCHED,
        WAYPOINT_REACHED,
        PACKAGE_DELIVERED,
        DRONE_RETURNED,
        DRONE_CHARGING,
        SYSTEM_ALERT
    }

    private final Instant timestamp;
    private final EventType eventType;
    private final String droneId;
    private final String orderId;
    private final String details;

    public AssignmentLog(EventType eventType, String droneId,
                         String orderId, String details) {
        this.timestamp = Instant.now();
        this.eventType = eventType;
        this.droneId = droneId;
        this.orderId = orderId;
        this.details = details;
    }

    public Instant getTimestamp()   { return timestamp; }
    public EventType getEventType() { return eventType; }
    public String getDroneId()      { return droneId; }
    public String getOrderId()      { return orderId; }
    public String getDetails()      { return details; }

    @Override
    public String toString() {
        return String.format("[%s] %-20s | Drone: %-6s | Order: %-8s | %s",
                timestamp, eventType, droneId != null ? droneId : "SYSTEM",
                orderId != null ? orderId : "N/A", details);
    }
}
