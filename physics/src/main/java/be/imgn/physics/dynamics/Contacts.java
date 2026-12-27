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

    private final Bodies bodies;
    private final Shapes shapes;
    private final NarrowPhase narrowPhase;
    private final Manifold manifold = new Manifold();
    private final PairMap indices;

    Contacts(Bodies bodies, Shapes shapes, int capacity) {
        this.bodies = bodies;
        this.shapes = shapes;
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
    }

    /** Brings the pairs and their points up to date with the positions of the bodies. */
    void update() {
        removeSeparated();
        addNew();
        for (int i = 0; i < count; i++) {
            collide(i);
        }
    }

    private void removeSeparated() {
        int i = 0;
        while (i < count) {
            if (isCurrent(i)) {
                i++;
            } else {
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

    private void addNew() {
        BroadPhase broadPhase = shapes.broadPhase;
        broadPhase.findPairs();
        for (int i = 0; i < broadPhase.pairCount(); i++) {
            int a = broadPhase.pairA(i);
            int b = broadPhase.pairB(i);
            boolean sameBody = shapes.body[HandlePool.slotUnchecked(a)] == shapes.body[HandlePool.slotUnchecked(b)];
            if (!sameBody && indices.get(key(a, b)) == PairMap.ABSENT) {
                add(a, b);
            }
        }
    }

    private void collide(int contact) {
        int a = HandlePool.slotUnchecked(shapeA[contact]);
        int b = HandlePool.slotUnchecked(shapeB[contact]);
        int bodyA = shapes.body[a];
        int bodyB = shapes.body[b];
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
        pointCount[contact] = manifold.pointCount();
        normalX[contact] = manifold.normalX();
        normalY[contact] = manifold.normalY();
        for (int i = 0; i < manifold.pointCount(); i++) {
            pointX[2 * contact + i] = manifold.pointX(i);
            pointY[2 * contact + i] = manifold.pointY(i);
            separation[2 * contact + i] = manifold.separation(i);
        }
    }

    private void add(int a, int b) {
        if (count == shapeA.length) {
            grow(2 * count);
        }
        shapeA[count] = a;
        shapeB[count] = b;
        pointCount[count] = 0;
        indices.put(key(a, b), count);
        count++;
    }

    /** Moves only the identity of the last contact, because all points are computed again right after. */
    private void remove(int contact) {
        indices.remove(key(shapeA[contact], shapeB[contact]));
        count--;
        if (contact != count) {
            shapeA[contact] = shapeA[count];
            shapeB[contact] = shapeB[count];
            indices.put(key(shapeA[contact], shapeB[contact]), contact);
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
    }

    private static long key(int a, int b) {
        return ((long) a << Integer.SIZE) | Integer.toUnsignedLong(b);
    }
}
