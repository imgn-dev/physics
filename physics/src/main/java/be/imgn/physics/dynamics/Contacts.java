package be.imgn.physics.dynamics;

import be.imgn.physics.collision.BroadPhase;
import be.imgn.physics.collision.Manifold;
import be.imgn.physics.collision.NarrowPhase;
import java.util.Arrays;

/**
 * The pairs of shapes that are close to each other, with their contact points. A contact lives for as long as the
 * bounding boxes overlap, even while the shapes do not touch.
 */
@SuppressWarnings("checkstyle:VisibilityModifier")
final class Contacts {

    private static final int COLLIDE_BLOCK = 64;
    private static final int SEARCH_BLOCK = 32;

    int count;

    /** Shape handles rather than slots, so that contacts of removed shapes are recognised later. */
    int[] shapeA;

    int[] shapeB;

    /** The contacts that have points. */
    int[] touching;

    int touchingCount;

    /** The bodies of the two shapes. */
    int[] bodyA;

    int[] bodyB;
    int[] pointCount;
    float[] normalX;
    float[] normalY;

    /** Two per contact, relative to the origin of body A at the start of the step. */
    float[] pointX;

    float[] pointY;
    float[] separation;

    /** Identifies each point, to recognise it in the next step. */
    int[] feature;

    /** The impulses that the solver ended with, from which it starts the next step. */
    float[] normalImpulse;

    float[] tangentImpulse;

    private final Bodies bodies;
    private final Shapes shapes;
    private final Joints joints;
    private final WorkerPool pool;

    /** One per worker, because they hold scratch memory. */
    private final NarrowPhase[] narrowPhases;

    private final Manifold[] manifolds;

    /** Whether a contact between bodies of which one is active was or became touching in this step. */
    private boolean[] disturbed;

    private final WorkerPool.Task collide;
    private final WorkerPool.Task search;
    private final PairMap indices;

    Contacts(Bodies bodies, Shapes shapes, Joints joints, WorkerPool pool, int capacity) {
        this.bodies = bodies;
        this.shapes = shapes;
        this.joints = joints;
        this.pool = pool;
        narrowPhases = new NarrowPhase[pool.workers()];
        manifolds = new Manifold[pool.workers()];
        for (int i = 0; i < narrowPhases.length; i++) {
            narrowPhases[i] = new NarrowPhase(shapes.store);
            manifolds[i] = new Manifold();
        }
        collide = this::collideRange;
        search = shapes.broadPhase::search;
        shapes.broadPhase.setWorkers(pool.workers());
        disturbed = new boolean[capacity];
        touching = new int[capacity];
        indices = new PairMap(capacity);
        shapeA = new int[capacity];
        shapeB = new int[capacity];
        bodyA = new int[capacity];
        bodyB = new int[capacity];
        pointCount = new int[capacity];
        normalX = new float[capacity];
        normalY = new float[capacity];
        pointX = new float[2 * capacity];
        pointY = new float[2 * capacity];
        separation = new float[2 * capacity];
        feature = new int[2 * capacity];
        normalImpulse = new float[2 * capacity];
        tangentImpulse = new float[2 * capacity];
    }

    /**
     * Brings the pairs and their points up to date with the positions of the bodies. Contacts between bodies that are
     * asleep or static stay as they are, because nothing about them has changed.
     */
    void update() {
        removeSeparated();
        addNew();
        if (count > disturbed.length) {
            disturbed = new boolean[shapeA.length];
            touching = new int[shapeA.length];
        }
        pool.run(collide, count, COLLIDE_BLOCK);
        touchingCount = 0;
        for (int i = 0; i < count; i++) {
            if (disturbed[i]) {
                // One body can have been placed onto the other, or have been taken away from under it.
                bodies.wakeIfAsleep(bodyA[i]);
                bodies.wakeIfAsleep(bodyB[i]);
            }
            if (pointCount[i] > 0) {
                touching[touchingCount] = i;
                touchingCount++;
            }
        }
    }

    private void collideRange(int from, int to, int worker) {
        for (int i = from; i < to; i++) {
            disturbed[i] = false;
            if (bodies.active[bodyA[i]] || bodies.active[bodyB[i]]) {
                boolean touched = pointCount[i] > 0;
                collide(i, narrowPhases[worker], manifolds[worker]);
                disturbed[i] = touched || pointCount[i] > 0;
            }
        }
    }

    private void removeSeparated() {
        int i = 0;
        while (i < count) {
            if (isCurrent(i)) {
                i++;
            } else {
                wakeTouching(i);
                // The last contact takes its place, and is looked at next.
                remove(i);
            }
        }
    }

    private boolean isCurrent(int contact) {
        int a = shapeA[contact];
        int b = shapeB[contact];
        return shapes.handles.isValid(a)
                && shapes.handles.isValid(b)
                && shapes.broadPhase.overlap(
                        shapes.proxy[HandlePool.slotUnchecked(a)], shapes.proxy[HandlePool.slotUnchecked(b)]);
    }

    /** Wakes the bodies of a contact that disappears, because one may have supported the other. */
    private void wakeTouching(int contact) {
        if (pointCount[contact] > 0) {
            if (shapes.handles.isValid(shapeA[contact])) {
                bodies.wakeIfAsleep(shapes.body[HandlePool.slotUnchecked(shapeA[contact])]);
            }
            if (shapes.handles.isValid(shapeB[contact])) {
                bodies.wakeIfAsleep(shapes.body[HandlePool.slotUnchecked(shapeB[contact])]);
            }
        }
    }

    private void addNew() {
        BroadPhase broadPhase = shapes.broadPhase;
        broadPhase.beginSearch();
        pool.run(search, broadPhase.movedCount(), SEARCH_BLOCK);
        broadPhase.finishSearch();
        for (int i = 0; i < broadPhase.pairCount(); i++) {
            int a = broadPhase.pairA(i);
            int b = broadPhase.pairB(i);
            boolean sameBody = shapes.body[HandlePool.slotUnchecked(a)] == shapes.body[HandlePool.slotUnchecked(b)];
            if (!sameBody && indices.get(PairMap.key(a, b)) == PairMap.ABSENT) {
                add(a, b);
            }
        }
    }

    private void collide(int contact, NarrowPhase narrowPhase, Manifold manifold) {
        int a = HandlePool.slotUnchecked(shapeA[contact]);
        int b = HandlePool.slotUnchecked(shapeB[contact]);
        int ownerA = bodyA[contact];
        int ownerB = bodyB[contact];
        if (!shapes.mayTouch(a, b) || joints.areSeparated(ownerA, ownerB)) {
            // The contact remains, so that the bodies collide as soon as they are closer or the joint is gone.
            pointCount[contact] = 0;
            return;
        }
        narrowPhase.collide(
                shapes.geometry[a],
                bodies.posX[ownerA],
                bodies.posY[ownerA],
                bodies.cos[ownerA],
                bodies.sin[ownerA],
                shapes.geometry[b],
                bodies.posX[ownerB],
                bodies.posY[ownerB],
                bodies.cos[ownerB],
                bodies.sin[ownerB],
                manifold);
        matchImpulses(contact, manifold);
        pointCount[contact] = manifold.pointCount();
        normalX[contact] = manifold.normalX();
        normalY[contact] = manifold.normalY();
        for (int i = 0; i < manifold.pointCount(); i++) {
            pointX[2 * contact + i] = manifold.pointX(i);
            pointY[2 * contact + i] = manifold.pointY(i);
            separation[2 * contact + i] = manifold.separation(i);
            feature[2 * contact + i] = manifold.feature(i);
        }
    }

    /** Gives each new point the impulses of the old point with the same feature, or zero if there is none. */
    private void matchImpulses(int contact, Manifold manifold) {
        int first = 2 * contact;
        int oldCount = pointCount[contact];
        float normal0 = normalImpulse[first];
        float normal1 = normalImpulse[first + 1];
        float tangent0 = tangentImpulse[first];
        float tangent1 = tangentImpulse[first + 1];
        for (int i = 0; i < manifold.pointCount(); i++) {
            int id = manifold.feature(i);
            float normal = 0f;
            float tangent = 0f;
            if (oldCount > 0 && feature[first] == id) {
                normal = normal0;
                tangent = tangent0;
            } else if (oldCount > 1 && feature[first + 1] == id) {
                normal = normal1;
                tangent = tangent1;
            }
            normalImpulse[first + i] = normal;
            tangentImpulse[first + i] = tangent;
        }
    }

    private void add(int a, int b) {
        if (count == shapeA.length) {
            grow(2 * count);
        }
        shapeA[count] = a;
        shapeB[count] = b;
        bodyA[count] = shapes.bodyOf(a);
        bodyB[count] = shapes.bodyOf(b);
        pointCount[count] = 0;
        indices.put(PairMap.key(a, b), count);
        count++;
    }

    private void remove(int contact) {
        indices.remove(PairMap.key(shapeA[contact], shapeB[contact]));
        count--;
        if (contact != count) {
            move(count, contact);
            indices.put(PairMap.key(shapeA[contact], shapeB[contact]), contact);
        }
    }

    private void move(int from, int to) {
        shapeA[to] = shapeA[from];
        shapeB[to] = shapeB[from];
        bodyA[to] = bodyA[from];
        bodyB[to] = bodyB[from];
        pointCount[to] = pointCount[from];
        normalX[to] = normalX[from];
        normalY[to] = normalY[from];
        for (int i = 0; i < 2; i++) {
            pointX[2 * to + i] = pointX[2 * from + i];
            pointY[2 * to + i] = pointY[2 * from + i];
            separation[2 * to + i] = separation[2 * from + i];
            feature[2 * to + i] = feature[2 * from + i];
            normalImpulse[2 * to + i] = normalImpulse[2 * from + i];
            tangentImpulse[2 * to + i] = tangentImpulse[2 * from + i];
        }
    }

    private void grow(int capacity) {
        shapeA = Arrays.copyOf(shapeA, capacity);
        shapeB = Arrays.copyOf(shapeB, capacity);
        bodyA = Arrays.copyOf(bodyA, capacity);
        bodyB = Arrays.copyOf(bodyB, capacity);
        pointCount = Arrays.copyOf(pointCount, capacity);
        normalX = Arrays.copyOf(normalX, capacity);
        normalY = Arrays.copyOf(normalY, capacity);
        pointX = Arrays.copyOf(pointX, 2 * capacity);
        pointY = Arrays.copyOf(pointY, 2 * capacity);
        separation = Arrays.copyOf(separation, 2 * capacity);
        feature = Arrays.copyOf(feature, 2 * capacity);
        normalImpulse = Arrays.copyOf(normalImpulse, 2 * capacity);
        tangentImpulse = Arrays.copyOf(tangentImpulse, 2 * capacity);
    }
}
