package com.dronedelivery.order;

import com.dronedelivery.model.Order;

import java.util.PriorityQueue;
import java.util.ArrayList;
import java.util.List;

/**
 * ═══════════════════════════════════════════════════════════════
 * COMPONENT 2: Order Intake & Dispatch Queue
 * ═══════════════════════════════════════════════════════════════
 *
 * Receives all incoming delivery requests and maintains them in a
 * min-heap (PriorityQueue) that always surfaces the most urgent
 * order for dispatch without requiring manual sorting.
 *
 *  ┌──────────────────────────────────────────────────────────┐
 *  │ PriorityQueue<Order>  orderQueue                         │
 *  │  • Backed by a binary min-heap                           │
 *  │  • Ordering: DISPATCH_COMPARATOR (see Order.java)        │
 *  │    1. Priority tier   (CRITICAL → LOW)                   │
 *  │    2. Deadline        (earliest deadline first)          │
 *  │    3. Received time   (FIFO tiebreaker)                  │
 *  │  • peek()  → O(1) view highest-urgency order            │
 *  │  • poll()  → O(log n) remove + re-heapify               │
 *  │  • offer() → O(log n) insert + re-heapify               │
 *  └──────────────────────────────────────────────────────────┘
 *
 * Why PriorityQueue instead of a sorted list?
 *   - A sorted list requires O(n log n) re-sort after every insert.
 *   - A PriorityQueue gives O(log n) insert AND O(1) min access.
 *   - We never need to iterate over all orders in priority order —
 *     we only ever need the NEXT best one, which the heap provides
 *     instantly at the root.
 */
public class DispatchQueue {

    private final PriorityQueue<Order> orderQueue;
    private int totalOrdersReceived = 0;
    private int totalOrdersDispatched = 0;

    public DispatchQueue() {
        // Min-heap using our custom comparator: most urgent = smallest
        this.orderQueue = new PriorityQueue<>(Order.DISPATCH_COMPARATOR);
    }

    // ── Intake ────────────────────────────────────────────────────────────────

    /**
     * O(log n) — Accept a new order into the priority queue.
     * The heap automatically positions it based on urgency.
     */
    public void submitOrder(Order order) {
        orderQueue.offer(order);
        totalOrdersReceived++;
        System.out.printf("[QUEUE] ▼ Received order %s | Priority: %-8s | Queue depth: %d%n",
                order.getOrderId(), order.getPriority(), orderQueue.size());
    }

    // ── Dispatch ──────────────────────────────────────────────────────────────

    /**
     * O(1) — Peek at the most urgent pending order without removing it.
     * Useful for checking if it's worth dispatching before a drone is confirmed.
     */
    public Order peekNextOrder() {
        return orderQueue.peek();
    }

    /**
     * O(log n) — Remove and return the most urgent order for dispatch.
     * The heap re-heapifies automatically, promoting the next-best order.
     */
    public Order pollNextOrder() {
        Order order = orderQueue.poll();
        if (order != null) {
            totalOrdersDispatched++;
            order.setStatus(Order.OrderStatus.DISPATCHED);
            System.out.printf("[QUEUE] ▲ Dispatching order %s | Priority: %-8s | Queue depth: %d%n",
                    order.getOrderId(), order.getPriority(), orderQueue.size());
        }
        return order;
    }

    /**
     * Drain all currently pending orders into a list (for diagnostics).
     * Note: this empties the queue — use only in reporting contexts.
     */
    public List<Order> drainAllOrders() {
        List<Order> drained = new ArrayList<>();
        while (!orderQueue.isEmpty()) {
            drained.add(orderQueue.poll());
        }
        return drained;
    }

    // ── Status ────────────────────────────────────────────────────────────────

    public boolean hasPendingOrders()   { return !orderQueue.isEmpty(); }
    public int getPendingCount()        { return orderQueue.size(); }
    public int getTotalReceived()       { return totalOrdersReceived; }
    public int getTotalDispatched()     { return totalOrdersDispatched; }

    public void printQueueStatus() {
        System.out.println("\n  [DISPATCH QUEUE]");
        System.out.printf("  Pending: %d | Total received: %d | Total dispatched: %d%n",
                orderQueue.size(), totalOrdersReceived, totalOrdersDispatched);
        if (!orderQueue.isEmpty()) {
            System.out.println("  Next up: " + orderQueue.peek());
        }
    }
}
