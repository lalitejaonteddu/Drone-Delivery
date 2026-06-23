package com.dronedelivery.model;

/**
 * Represents a 2D coordinate point in the delivery grid.
 * Used by drones, orders, and graph vertices.
 */
public class Location {
    private final double x;
    private final double y;
    private final String label; // Human-readable name: "Warehouse-A", "Zone-3", etc.

    public Location(double x, double y, String label) {
        this.x = x;
        this.y = y;
        this.label = label;
    }

    public Location(double x, double y) {
        this(x, y, String.format("(%.1f,%.1f)", x, y));
    }

    /** Euclidean distance to another location. */
    public double distanceTo(Location other) {
        double dx = this.x - other.x;
        double dy = this.y - other.y;
        return Math.sqrt(dx * dx + dy * dy);
    }

    public double getX() { return x; }
    public double getY() { return y; }
    public String getLabel() { return label; }

    @Override
    public String toString() {
        return label + " [" + String.format("%.1f", x) + ", " + String.format("%.1f", y) + "]";
    }

    @Override
    public boolean equals(Object o) {
        if (this == o) return true;
        if (!(o instanceof Location)) return false;
        Location that = (Location) o;
        return Double.compare(x, that.x) == 0 && Double.compare(y, that.y) == 0;
    }

    @Override
    public int hashCode() {
        return java.util.Objects.hash(x, y);
    }
}
