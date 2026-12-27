package be.imgn.physics.dynamics;

import java.util.Arrays;

/**
 * Groups dynamic bodies that touch or are joined to each other, directly or through others, into islands. Bodies fall
 * asleep and wake up together with their whole island, because one that moves can disturb all others.
 *
 * <p>Uses a union-find structure that is rebuilt in every step. Static bodies do not connect islands: they cannot pass
 * on any movement.
 */
final class Islands {

    /** How long an island must be almost motionless before it falls asleep, in seconds. */
    private static final float TIME_TO_SLEEP = 0.5f;

    /** The highest speed that counts as motionless, in metres per second. */
    private static final float MAX_SLEEP_SPEED = 0.05f;

    /** The highest angular speed that counts as motionless, in radians per second. */
    private static final float MAX_SLEEP_ANGULAR_SPEED = 0.05f;

    private final Bodies bodies;
    private final Shapes shapes;
    private final Contacts contacts;
    private final Joints joints;

    /** The parent of each body in the union-find forest. The root represents the island. */
    private int[] parent;

    /** For each root, whether any body in the island is awake. */
    private boolean[] awake;

    /** For each root, the shortest time that any body in the island has been motionless. */
    private float[] restTime;

    Islands(Bodies bodies, Shapes shapes, Contacts contacts, Joints joints, int capacity) {
        this.bodies = bodies;
        this.shapes = shapes;
        this.contacts = contacts;
        this.joints = joints;
        parent = new int[capacity];
        awake = new boolean[capacity];
        restTime = new float[capacity];
    }

    /**
     * Finds the islands from the current contacts and joints, and wakes all bodies in islands that are partly awake.
     */
    void update() {
        int end = bodies.handles.slotEnd();
        if (end > parent.length) {
            int capacity = Math.max(end, 2 * parent.length);
            parent = new int[capacity];
            awake = new boolean[capacity];
            restTime = new float[capacity];
        }
        for (int i = 0; i < end; i++) {
            parent[i] = i;
        }
        connectContacts();
        connectJoints();

        Arrays.fill(awake, 0, end, false);
        for (int i = 0; i < end; i++) {
            if (bodies.isAwake(i)) {
                awake[find(i)] = true;
            }
        }
        for (int i = 0; i < end; i++) {
            if (awake[find(i)]) {
                bodies.wakeIfAsleep(i);
            }
        }
    }

    private void connectContacts() {
        for (int i = 0; i < contacts.count; i++) {
            if (contacts.pointCount[i] > 0) {
                int a = shapes.body[HandlePool.slotUnchecked(contacts.shapeA[i])];
                int b = shapes.body[HandlePool.slotUnchecked(contacts.shapeB[i])];
                connect(a, b);
            }
        }
    }

    private void connectJoints() {
        for (int i = 0; i < joints.handles.slotEnd(); i++) {
            if (joints.handles.isUsed(i)) {
                int a = joints.bodyA[i];
                int b = joints.bodyB[i];
                if (bodies.active[a] || bodies.active[b]) {
                    // Also covers a static body that was moved.
                    bodies.wakeIfAsleep(a);
                    bodies.wakeIfAsleep(b);
                }
                connect(a, b);
            }
        }
    }

    /** Puts islands to sleep that have been motionless for long enough, at the end of a step. */
    void sleep(float timestep) {
        int end = bodies.handles.slotEnd();
        Arrays.fill(restTime, 0, end, Float.POSITIVE_INFINITY);
        for (int i = 0; i < end; i++) {
            if (bodies.isAwake(i)) {
                bodies.restTime[i] = isMotionless(i) ? bodies.restTime[i] + timestep : 0f;
                int root = find(i);
                restTime[root] = Math.min(restTime[root], bodies.restTime[i]);
            }
        }
        for (int i = 0; i < end; i++) {
            if (bodies.isAwake(i) && restTime[find(i)] >= TIME_TO_SLEEP) {
                bodies.sleep(i);
            }
        }
    }

    private boolean isMotionless(int body) {
        float vx = bodies.velX[body];
        float vy = bodies.velY[body];
        return vx * vx + vy * vy <= MAX_SLEEP_SPEED * MAX_SLEEP_SPEED
                && Math.abs(bodies.angularVelocity[body]) <= MAX_SLEEP_ANGULAR_SPEED;
    }

    private int find(int body) {
        int node = body;
        while (parent[node] != node) {
            // Path halving: skipping every other node on the way keeps later searches short.
            parent[node] = parent[parent[node]];
            node = parent[node];
        }
        return node;
    }

    /** Puts two bodies in the same island if both are dynamic. */
    private void connect(int a, int b) {
        if (!bodies.dynamic[a] || !bodies.dynamic[b]) {
            return;
        }
        int rootA = find(a);
        int rootB = find(b);
        if (rootA < rootB) {
            parent[rootB] = rootA;
        } else {
            parent[rootA] = rootB;
        }
    }
}
