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

    int count;
    /** Shape handles rather than slots, so that contacts of removed shapes are recognised later. */
    int[] shapeA;

    int[] shapeB;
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
    private final NarrowPhase narrowPhase;
    private final Manifold manifold = new Manifold();
    private final PairMap indices;

    Contacts(Bodies bodies, Shapes shapes, Joints joints, int capacity) {
        this.bodies = bodies;
        this.shapes = shapes;
        this.joints = joints;
        narrowPhase = new NarrowPhase(shapes.store);
        indices = new PairMap(capacity);
        shapeA = new int[capacity];
        shapeB = new int[capacity];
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
        for (int i = 0; i < count; i++) {
            int a = shapes.body[HandlePool.slotUnchecked(shapeA[i])];
            int b = shapes.body[HandlePool.slotUnchecked(shapeB[i])];
            if (bodies.active[a] || bodies.active[b]) {
                boolean touched = pointCount[i] > 0;
                collide(i);
                if (touched || pointCount[i] > 0) {
                    // One body can have been placed onto the other, or have been taken away from under it.
                    bodies.wakeIfAsleep(a);
                    bodies.wakeIfAsleep(b);
                }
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
        broadPhase.findPairs();
        for (int i = 0; i < broadPhase.pairCount(); i++) {
            int a = broadPhase.pairA(i);
            int b = broadPhase.pairB(i);
            boolean sameBody = shapes.body[HandlePool.slotUnchecked(a)] == shapes.body[HandlePool.slotUnchecked(b)];
            if (!sameBody && indices.get(PairMap.key(a, b)) == PairMap.ABSENT) {
                add(a, b);
            }
        }
    }

    private void collide(int contact) {
        int a = HandlePool.slotUnchecked(shapeA[contact]);
        int b = HandlePool.slotUnchecked(shapeB[contact]);
        int bodyA = shapes.body[a];
        int bodyB = shapes.body[b];
        if (!shapes.mayTouch(a, b) || joints.areSeparated(bodyA, bodyB)) {
            // The contact remains, so that the bodies collide as soon as they are closer or the joint is gone.
            pointCount[contact] = 0;
            return;
        }
        narrowPhase.collide(
                shapes.geometry[a],
                bodies.posX[bodyA],
                bodies.posY[bodyA],
                bodies.cos[bodyA],
                bodies.sin[bodyA],
                shapes.geometry[b],
                bodies.posX[bodyB],
                bodies.posY[bodyB],
                bodies.cos[bodyB],
                bodies.sin[bodyB],
                manifold);
        matchImpulses(contact);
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
    private void matchImpulses(int contact) {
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
