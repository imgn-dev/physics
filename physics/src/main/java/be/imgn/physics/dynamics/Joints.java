package be.imgn.physics.dynamics;

import be.imgn.physics.math.Vectors;
import java.util.Arrays;

/** The joints between bodies, indexed by slot. */
@SuppressWarnings("checkstyle:VisibilityModifier")
final class Joints {

    static final int NO_JOINT = -1;

    /** The shortest distance, in metres, for which the direction of a distance joint is well-defined. */
    private static final float MIN_LENGTH = 0.005f;

    final HandlePool handles;

    /** Whether each joint is a revolute joint; otherwise it is a distance joint. */
    boolean[] revolute;

    int[] bodyA;
    int[] bodyB;

    /** The anchors in the local coordinates of each body, relative to its origin. */
    float[] localAX;

    float[] localAY;
    float[] localBX;
    float[] localBY;

    /** The distance that a distance joint maintains. */
    float[] length;

    /**
     * The impulse from which the solver starts the next substep. A revolute joint stores a vector, a distance joint
     * only uses the first component, for the impulse along its axis.
     */
    float[] impulseX;

    float[] impulseY;

    private final Bodies bodies;
    private boolean[] collideConnected;

    /**
     * The number of joints that keep each pair of bodies from colliding, by body handles. Pairs without one are absent.
     */
    private final PairMap separated;

    private int separatedCount;

    /** Two list links per joint: 2 * joint for body A, and the next one for body B. */
    private int[] nextLink;

    Joints(Bodies bodies, int capacity) {
        this.bodies = bodies;
        handles = new HandlePool("joint", capacity);
        separated = new PairMap(capacity);
        revolute = new boolean[capacity];
        bodyA = new int[capacity];
        bodyB = new int[capacity];
        localAX = new float[capacity];
        localAY = new float[capacity];
        localBX = new float[capacity];
        localBY = new float[capacity];
        length = new float[capacity];
        impulseX = new float[capacity];
        impulseY = new float[capacity];
        collideConnected = new boolean[capacity];
        nextLink = new int[2 * capacity];
    }

    int create(DistanceJointDef def) {
        checkBodies(def.bodyA(), def.bodyB());
        float distance = Vectors.length(def.anchorBX() - def.anchorAX(), def.anchorBY() - def.anchorAY());
        if (!(distance >= MIN_LENGTH) || !Float.isFinite(distance)) {
            throw new IllegalArgumentException("The anchors of a distance joint must be at least " + MIN_LENGTH
                    + " apart, use a revolute joint instead: " + distance);
        }
        int handle = add(def.bodyA(), def.bodyB(), def.collideConnected());
        int joint = HandlePool.slotUnchecked(handle);
        revolute[joint] = false;
        length[joint] = distance;
        setAnchors(joint, def.anchorAX(), def.anchorAY(), def.anchorBX(), def.anchorBY());
        return handle;
    }

    int create(RevoluteJointDef def) {
        checkBodies(def.bodyA(), def.bodyB());
        int handle = add(def.bodyA(), def.bodyB(), def.collideConnected());
        int joint = HandlePool.slotUnchecked(handle);
        revolute[joint] = true;
        length[joint] = 0f;
        setAnchors(joint, def.anchorX(), def.anchorY(), def.anchorX(), def.anchorY());
        return handle;
    }

    void destroy(int joint) {
        int a = bodyA[joint];
        int b = bodyB[joint];
        unlink(a, 2 * joint);
        unlink(b, 2 * joint + 1);
        if (!collideConnected[joint]) {
            long key = key(bodies.handles.handle(a), bodies.handles.handle(b));
            int remaining = separated.get(key) - 1;
            if (remaining == 0) {
                separated.remove(key);
                separatedCount--;
            } else {
                separated.put(key, remaining);
            }
        }
        handles.release(handles.handle(joint));
        bodies.wake(a);
        bodies.wake(b);
    }

    void destroyAll(int body) {
        while (bodies.firstJoint[body] != NO_JOINT) {
            destroy(bodies.firstJoint[body] >> 1);
        }
    }

    /** Whether a joint exists and has an effect in this step. */
    boolean isAwake(int joint) {
        return handles.isUsed(joint) && (bodies.isAwake(bodyA[joint]) || bodies.isAwake(bodyB[joint]));
    }

    /** Whether a joint keeps two bodies from colliding. */
    boolean areSeparated(int a, int b) {
        return separatedCount > 0
                && separated.get(key(bodies.handles.handle(a), bodies.handles.handle(b))) != PairMap.ABSENT;
    }

    /** The x coordinate of an anchor in the world, on body B if so asked and otherwise on body A. */
    float worldX(int joint, boolean onB) {
        int body = onB ? bodyB[joint] : bodyA[joint];
        float x = onB ? localBX[joint] : localAX[joint];
        float y = onB ? localBY[joint] : localAY[joint];
        return bodies.posX[body] + Vectors.rotateX(bodies.cos[body], bodies.sin[body], x, y);
    }

    /** The y coordinate of an anchor in the world. */
    float worldY(int joint, boolean onB) {
        int body = onB ? bodyB[joint] : bodyA[joint];
        float x = onB ? localBX[joint] : localAX[joint];
        float y = onB ? localBY[joint] : localAY[joint];
        return bodies.posY[body] + Vectors.rotateY(bodies.cos[body], bodies.sin[body], x, y);
    }

    private void checkBodies(int a, int b) {
        if (bodies.handles.slot(a) == bodies.handles.slot(b)) {
            throw new IllegalArgumentException("A joint needs two different bodies");
        }
    }

    private int add(int handleA, int handleB, boolean collide) {
        int handle = handles.acquire();
        int joint = HandlePool.slotUnchecked(handle);
        if (joint >= bodyA.length) {
            grow(2 * bodyA.length);
        }
        int a = HandlePool.slotUnchecked(handleA);
        int b = HandlePool.slotUnchecked(handleB);
        bodyA[joint] = a;
        bodyB[joint] = b;
        impulseX[joint] = 0f;
        impulseY[joint] = 0f;
        collideConnected[joint] = collide;
        if (!collide) {
            long key = key(handleA, handleB);
            int count = separated.get(key);
            if (count == PairMap.ABSENT) {
                count = 0;
                separatedCount++;
            }
            separated.put(key, count + 1);
        }
        nextLink[2 * joint] = bodies.firstJoint[a];
        bodies.firstJoint[a] = 2 * joint;
        nextLink[2 * joint + 1] = bodies.firstJoint[b];
        bodies.firstJoint[b] = 2 * joint + 1;
        bodies.wake(a);
        bodies.wake(b);
        return handle;
    }

    private void setAnchors(int joint, float ax, float ay, float bx, float by) {
        int a = bodyA[joint];
        int b = bodyB[joint];
        float dx = ax - bodies.posX[a];
        float dy = ay - bodies.posY[a];
        localAX[joint] = Vectors.rotateX(bodies.cos[a], -bodies.sin[a], dx, dy);
        localAY[joint] = Vectors.rotateY(bodies.cos[a], -bodies.sin[a], dx, dy);
        dx = bx - bodies.posX[b];
        dy = by - bodies.posY[b];
        localBX[joint] = Vectors.rotateX(bodies.cos[b], -bodies.sin[b], dx, dy);
        localBY[joint] = Vectors.rotateY(bodies.cos[b], -bodies.sin[b], dx, dy);
    }

    private void unlink(int body, int link) {
        if (bodies.firstJoint[body] == link) {
            bodies.firstJoint[body] = nextLink[link];
            return;
        }
        int previous = bodies.firstJoint[body];
        while (nextLink[previous] != link) {
            previous = nextLink[previous];
        }
        nextLink[previous] = nextLink[link];
    }

    private void grow(int capacity) {
        revolute = Arrays.copyOf(revolute, capacity);
        bodyA = Arrays.copyOf(bodyA, capacity);
        bodyB = Arrays.copyOf(bodyB, capacity);
        localAX = Arrays.copyOf(localAX, capacity);
        localAY = Arrays.copyOf(localAY, capacity);
        localBX = Arrays.copyOf(localBX, capacity);
        localBY = Arrays.copyOf(localBY, capacity);
        length = Arrays.copyOf(length, capacity);
        impulseX = Arrays.copyOf(impulseX, capacity);
        impulseY = Arrays.copyOf(impulseY, capacity);
        collideConnected = Arrays.copyOf(collideConnected, capacity);
        nextLink = Arrays.copyOf(nextLink, 2 * capacity);
    }

    private static long key(int handleA, int handleB) {
        return PairMap.key(Math.min(handleA, handleB), Math.max(handleA, handleB));
    }
}
