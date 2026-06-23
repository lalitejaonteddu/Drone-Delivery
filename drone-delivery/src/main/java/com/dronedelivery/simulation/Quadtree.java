package com.dronedelivery.simulation;

import com.dronedelivery.model.Drone;
import com.dronedelivery.model.Location;

import java.util.ArrayList;
import java.util.List;

/**
 * ═══════════════════════════════════════════════════════════════
 * COMPONENT 5: Spatial Index — Quadtree
 * ═══════════════════════════════════════════════════════════════
 *
 * Partitions 2D airspace into a recursive quadrant tree so that
 * "nearest drone" queries search only a local region — NOT the
 * entire fleet.
 *
 *  ┌──────────────────────────────────────────────────────────┐
 *  │ Quadtree (4-way spatial partition)                       │
 *  │  • Subdivides a bounding box into NW/NE/SW/SE quadrants  │
 *  │  • Each leaf holds up to CAPACITY drones                 │
 *  │  • Insert drone:      O(log n) average                   │
 *  │  • Range query:       O(log n + k) where k = results     │
 *  │  • Nearest-drone:     O(log n) pruned search             │
 *  └──────────────────────────────────────────────────────────┘
 *
 * Without a spatial index:
 *   Finding the nearest drone = O(n) scan of the full fleet.
 *   With 1 000 drones and 10 000 ticks, that's 10M comparisons.
 *
 * With a Quadtree:
 *   Only drones in the local quadrant(s) near the query point
 *   are examined. For uniformly distributed drones, the
 *   expected comparisons drop to O(log n).
 */
public class Quadtree {

    // ── Bounding Box ──────────────────────────────────────────────────────────

    /** Axis-aligned rectangle representing a quadrant's airspace region. */
    public static class BoundingBox {
        final double x, y, width, height;

        public BoundingBox(double x, double y, double width, double height) {
            this.x = x;
            this.y = y;
            this.width = width;
            this.height = height;
        }

        /** True if point (px, py) lies within this bounding box. */
        public boolean contains(double px, double py) {
            return px >= x && px <= x + width && py >= y && py <= y + height;
        }

        /** True if this box overlaps another (for range query pruning). */
        public boolean intersects(BoundingBox other) {
            return !(other.x > x + width
                  || other.x + other.width < x
                  || other.y > y + height
                  || other.y + other.height < y);
        }

        /** Returns the minimum distance from point (px, py) to this box. */
        public double minDistanceTo(double px, double py) {
            double dx = Math.max(0, Math.max(x - px, px - (x + width)));
            double dy = Math.max(0, Math.max(y - py, py - (y + height)));
            return Math.sqrt(dx * dx + dy * dy);
        }

        @Override
        public String toString() {
            return String.format("Box[x=%.1f, y=%.1f, w=%.1f, h=%.1f]", x, y, width, height);
        }
    }

    // ── Quadtree Node ─────────────────────────────────────────────────────────

    private static final int CAPACITY = 4; // Max drones per leaf before subdivision

    private final BoundingBox boundary;
    private final List<Drone> drones = new ArrayList<>();
    private boolean subdivided = false;

    // Children — created lazily on subdivision
    private Quadtree northWest, northEast, southWest, southEast;

    public Quadtree(BoundingBox boundary) {
        this.boundary = boundary;
    }

    // ── Insert ────────────────────────────────────────────────────────────────

    /**
     * Inserts a drone at its current location into the quadtree.
     * Subdivides the current node if at capacity.
     * @return true if successfully inserted
     */
    public boolean insert(Drone drone) {
        Location loc = drone.getCurrentLocation();
        if (!boundary.contains(loc.getX(), loc.getY())) return false;

        if (drones.size() < CAPACITY && !subdivided) {
            drones.add(drone);
            return true;
        }

        // At capacity — subdivide and redistribute
        if (!subdivided) subdivide();

        return northWest.insert(drone) || northEast.insert(drone)
            || southWest.insert(drone) || southEast.insert(drone);
    }

    /** Splits this node into 4 child quadrants and redistributes drones. */
    private void subdivide() {
        double halfW = boundary.width / 2;
        double halfH = boundary.height / 2;
        double mx = boundary.x + halfW;
        double my = boundary.y + halfH;

        northWest = new Quadtree(new BoundingBox(boundary.x, my,     halfW, halfH));
        northEast = new Quadtree(new BoundingBox(mx,         my,     halfW, halfH));
        southWest = new Quadtree(new BoundingBox(boundary.x, boundary.y, halfW, halfH));
        southEast = new Quadtree(new BoundingBox(mx,         boundary.y, halfW, halfH));

        // Re-insert existing drones into children
        for (Drone d : drones) {
            northWest.insert(d);
            northEast.insert(d);
            southWest.insert(d);
            southEast.insert(d);
        }
        drones.clear();
        subdivided = true;
    }

    // ── Range Query ───────────────────────────────────────────────────────────

    /**
     * Returns all drones within a rectangular search region.
     * Prunes branches whose bounding boxes don't intersect the query range.
     * O(log n + k) where k = number of matches.
     */
    public List<Drone> queryRange(BoundingBox range) {
        List<Drone> found = new ArrayList<>();
        if (!boundary.intersects(range)) return found;

        for (Drone d : drones) {
            Location loc = d.getCurrentLocation();
            if (range.contains(loc.getX(), loc.getY())) {
                found.add(d);
            }
        }

        if (subdivided) {
            found.addAll(northWest.queryRange(range));
            found.addAll(northEast.queryRange(range));
            found.addAll(southWest.queryRange(range));
            found.addAll(southEast.queryRange(range));
        }
        return found;
    }

    // ── Nearest Drone Search ──────────────────────────────────────────────────

    /**
     * Finds the drone closest to (targetX, targetY) using branch-and-bound.
     * Skips entire subtrees whose bounding boxes are farther than the
     * current best — same pruning principle as a KD-tree search.
     *
     * @param result mutable holder: result[0] = best Drone, result[1] = best distance
     */
    public void findNearest(double targetX, double targetY,
                            Object[] result, double bestDist) {

        // Prune: if this box is already farther than best known, skip entirely
        if (boundary.minDistanceTo(targetX, targetY) >= bestDist) return;

        for (Drone d : drones) {
            Location loc = d.getCurrentLocation();
            double dist = Math.sqrt(Math.pow(loc.getX() - targetX, 2)
                                  + Math.pow(loc.getY() - targetY, 2));
            if (dist < (double) result[1]) {
                result[0] = d;
                result[1] = dist;
            }
        }

        if (subdivided) {
            northWest.findNearest(targetX, targetY, result, (double) result[1]);
            northEast.findNearest(targetX, targetY, result, (double) result[1]);
            southWest.findNearest(targetX, targetY, result, (double) result[1]);
            southEast.findNearest(targetX, targetY, result, (double) result[1]);
        }
    }

    /**
     * Public entry point: returns the drone nearest to a given location.
     */
    public Drone findNearestDrone(Location target) {
        Object[] result = { null, Double.MAX_VALUE };
        findNearest(target.getX(), target.getY(), result, Double.MAX_VALUE);
        return (Drone) result[0];
    }

    // ── Utilities ─────────────────────────────────────────────────────────────

    public BoundingBox getBoundary() { return boundary; }

    /** Counts total drones indexed (for diagnostics). */
    public int count() {
        int total = drones.size();
        if (subdivided) {
            total += northWest.count() + northEast.count()
                  + southWest.count() + southEast.count();
        }
        return total;
    }

    public void printStructure(String prefix) {
        System.out.println(prefix + "Node: " + boundary + " | drones=" + drones.size()
                + (subdivided ? " [SUBDIVIDED]" : ""));
        if (subdivided) {
            northWest.printStructure(prefix + "  NW-");
            northEast.printStructure(prefix + "  NE-");
            southWest.printStructure(prefix + "  SW-");
            southEast.printStructure(prefix + "  SE-");
        }
    }
}
