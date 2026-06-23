package com.dronedelivery.model;

/**
 * A physical package loaded onto a drone's Stack<Package>.
 * Each Package belongs to exactly one Order and has one drop-off location.
 *
 * When a drone services a multi-stop order, packages are pushed onto the
 * Stack in REVERSE stop order so the first stop's package is on top.
 */
public class Package {

    private final String packageId;
    private final String orderId;
    private final double weightKg;
    private final double volumeLiters;
    private final Location dropoffLocation;
    private boolean delivered;

    public Package(String packageId, String orderId,
                   double weightKg, double volumeLiters,
                   Location dropoffLocation) {
        this.packageId = packageId;
        this.orderId = orderId;
        this.weightKg = weightKg;
        this.volumeLiters = volumeLiters;
        this.dropoffLocation = dropoffLocation;
        this.delivered = false;
    }

    public void markDelivered() { this.delivered = true; }

    public String getPackageId()        { return packageId; }
    public String getOrderId()          { return orderId; }
    public double getWeightKg()         { return weightKg; }
    public double getVolumeLiters()     { return volumeLiters; }
    public Location getDropoffLocation(){ return dropoffLocation; }
    public boolean isDelivered()        { return delivered; }

    @Override
    public String toString() {
        return String.format("Package[%s | Order: %s | %.2f kg | Drop: %s | Delivered: %s]",
                packageId, orderId, weightKg, dropoffLocation, delivered);
    }
}
