package be.imgn.physics.dynamics;

import be.imgn.physics.collision.BroadPhase;
import be.imgn.physics.collision.NarrowPhase;
import be.imgn.physics.collision.ShapeStore;
import be.imgn.physics.geometry.MassProperties;
import be.imgn.physics.geometry.Shape;
import be.imgn.physics.geometry.kernel.Bounds;
import java.util.Arrays;

/** The shapes attached to bodies, indexed by slot. */
@SuppressWarnings("checkstyle:VisibilityModifier")
final class Shapes {

    /**
     * How many steps of movement a bounding box covers in advance. More steps mean fewer updates of the trees, but
     * larger boxes and so more pairs to check. With far more than this, falling piles become slower.
     */
    private static final float PREDICTED_STEPS = 16f;

    private static final int BOX_BLOCK = 256;

    /** The narrow phase already reports contacts between shapes at this distance, so the trees must find them. */
    private static final float CONTACT_MARGIN = NarrowPhase.SPECULATIVE_DISTANCE;

    final HandlePool handles;
    final ShapeStore store;
    final BroadPhase broadPhase;

    /** The index in the {@link ShapeStore}. */
    int[] geometry;

    /** The slot of the body that the shape is attached to. */
    int[] body;

    int[] proxy;
    float[] friction;
    float[] restitution;

    private final Bodies bodies;
    /** The bounding box of each shape, grown by the contact margin. */
    private float[] boxes;

    /** Whether the box of each shape in the broad phase must be replaced. */
    private boolean[] stale;

    private float predictedTime;
    private final WorkerPool pool;
    private final WorkerPool.Task computeBoxes;

    /** The next shape of the same body, or {@link Bodies#NO_SHAPE}. */
    private int[] next;

    /** The mass properties of each shape; zero for shapes of static bodies. */
    private float[] mass;

    private float[] centerX;
    private float[] centerY;
    private float[] inertia;

    Shapes(Bodies bodies, WorkerPool pool, int capacity) {
        this.bodies = bodies;
        this.pool = pool;
        computeBoxes = (from, to, worker) -> computeBoxes(from, to);
        handles = new HandlePool("shape", capacity);
        store = new ShapeStore(capacity);
        broadPhase = new BroadPhase(capacity);
        geometry = new int[capacity];
        body = new int[capacity];
        proxy = new int[capacity];
        friction = new float[capacity];
        boxes = new float[Bounds.STRIDE * capacity];
        stale = new boolean[capacity];
        restitution = new float[capacity];
        next = new int[capacity];
        mass = new float[capacity];
        centerX = new float[capacity];
        centerY = new float[capacity];
        inertia = new float[capacity];
    }

    int add(int owner, Shape shape, Material material) {
        // Comes first, because it may reject the shape. Static bodies need no mass.
        MassProperties properties =
                bodies.dynamic[owner] ? shape.massProperties(material.density()) : new MassProperties(1f, 0f, 0f, 1f);
        int handle = handles.acquire();
        int slot = HandlePool.slotUnchecked(handle);
        if (slot >= body.length) {
            grow(2 * body.length);
        }
        mass[slot] = properties.mass();
        centerX[slot] = properties.centerX();
        centerY[slot] = properties.centerY();
        inertia[slot] = properties.inertia();
        geometry[slot] = store.add(shape);
        body[slot] = owner;
        friction[slot] = material.friction();
        restitution[slot] = material.restitution();
        next[slot] = bodies.firstShape[owner];
        bodies.firstShape[owner] = slot;
        computeBox(slot, CONTACT_MARGIN, boxes, Bounds.STRIDE * slot);
        proxy[slot] = broadPhase.add(boxes, Bounds.STRIDE * slot, !bodies.dynamic[owner], handle);
        updateMass(owner);
        bodies.wake(owner);
        return handle;
    }

    void remove(int slot) {
        int owner = body[slot];
        if (bodies.firstShape[owner] == slot) {
            bodies.firstShape[owner] = next[slot];
        } else {
            int previous = bodies.firstShape[owner];
            while (next[previous] != slot) {
                previous = next[previous];
            }
            next[previous] = next[slot];
        }
        broadPhase.remove(proxy[slot]);
        store.remove(geometry[slot]);
        handles.release(handles.handle(slot));
        updateMass(owner);
        bodies.wake(owner);
    }

    /** Updates the bounding boxes of one body after it was placed elsewhere. */
    void updateBoxes(int owner) {
        for (int slot = bodies.firstShape[owner]; slot != Bodies.NO_SHAPE; slot = next[slot]) {
            computeBox(slot, CONTACT_MARGIN, boxes, Bounds.STRIDE * slot);
            broadPhase.move(proxy[slot], boxes, Bounds.STRIDE * slot, 0f, 0f);
        }
    }

    /** Updates the bounding boxes of all bodies that can have moved during a step. */
    void updateMovingBoxes(float timestep) {
        predictedTime = PREDICTED_STEPS * timestep;
        pool.run(computeBoxes, handles.slotEnd(), BOX_BLOCK);
        // Only one thread at a time can change the trees.
        for (int slot = 0; slot < handles.slotEnd(); slot++) {
            if (stale[slot]) {
                int owner = body[slot];
                broadPhase.move(
                        proxy[slot],
                        boxes,
                        Bounds.STRIDE * slot,
                        predictedTime * bodies.velX[owner],
                        predictedTime * bodies.velY[owner]);
            }
        }
    }

    private void computeBoxes(int from, int to) {
        for (int slot = from; slot < to; slot++) {
            stale[slot] = false;
            if (handles.isUsed(slot) && bodies.isAwake(body[slot])) {
                int box = Bounds.STRIDE * slot;
                computeBox(slot, CONTACT_MARGIN, boxes, box);
                float dx = predictedTime * bodies.velX[body[slot]];
                float dy = predictedTime * bodies.velY[body[slot]];
                stale[slot] = broadPhase.isStale(proxy[slot], boxes, box, dx, dy);
            }
        }
    }

    /** The body of a shape, given by its handle. */
    int bodyOf(int shape) {
        return body[HandlePool.slotUnchecked(shape)];
    }

    /**
     * Whether the bounding boxes of two shapes are close enough for contact. Unlike the enlarged boxes in the broad
     * phase, these follow every movement, so this rules out most pairs that do not touch.
     */
    boolean mayTouch(int slotA, int slotB) {
        return Bounds.overlap(boxes, Bounds.STRIDE * slotA, boxes, Bounds.STRIDE * slotB);
    }

    /** Computes the bounding box of a shape, grown by a margin. */
    void computeBox(int slot, float margin, float[] out, int offset) {
        int owner = body[slot];
        int shape = geometry[slot];
        Bounds.ofPoints(
                store.vertexX(),
                store.vertexY(),
                store.vertexStart(shape),
                store.vertexCount(shape),
                store.radius(shape) + margin,
                bodies.posX[owner],
                bodies.posY[owner],
                bodies.cos[owner],
                bodies.sin[owner],
                out,
                offset);
    }

    void updateMass(int owner) {
        if (!bodies.dynamic[owner]) {
            bodies.inverseMass[owner] = 0f;
            bodies.inverseInertia[owner] = 0f;
            return;
        }
        double totalMass = 0;
        double momentX = 0;
        double momentY = 0;
        for (int slot = bodies.firstShape[owner]; slot != Bodies.NO_SHAPE; slot = next[slot]) {
            totalMass += mass[slot];
            momentX += (double) mass[slot] * centerX[slot];
            momentY += (double) mass[slot] * centerY[slot];
        }
        if (totalMass == 0) {
            // Without shapes: a point of 1 kilogram, on which torque has no effect.
            bodies.inverseMass[owner] = 1f;
            bodies.inverseInertia[owner] = 0f;
            bodies.setLocalCenter(owner, 0f, 0f);
            return;
        }
        double x = momentX / totalMass;
        double y = momentY / totalMass;
        double totalInertia = 0;
        for (int slot = bodies.firstShape[owner]; slot != Bodies.NO_SHAPE; slot = next[slot]) {
            double dx = centerX[slot] - x;
            double dy = centerY[slot] - y;
            // Parallel axis theorem: from the shape's own centre to that of the body.
            totalInertia += inertia[slot] + mass[slot] * (dx * dx + dy * dy);
        }
        // The limits only matter for absurdly light shapes, whose inverse would be infinite.
        bodies.inverseMass[owner] = (float) Math.min(1 / totalMass, Float.MAX_VALUE);
        bodies.inverseInertia[owner] = (float) Math.min(1 / totalInertia, Float.MAX_VALUE);
        bodies.setLocalCenter(owner, (float) x, (float) y);
    }

    private void grow(int capacity) {
        geometry = Arrays.copyOf(geometry, capacity);
        body = Arrays.copyOf(body, capacity);
        proxy = Arrays.copyOf(proxy, capacity);
        friction = Arrays.copyOf(friction, capacity);
        boxes = Arrays.copyOf(boxes, Bounds.STRIDE * capacity);
        stale = new boolean[capacity];
        restitution = Arrays.copyOf(restitution, capacity);
        next = Arrays.copyOf(next, capacity);
        mass = Arrays.copyOf(mass, capacity);
        centerX = Arrays.copyOf(centerX, capacity);
        centerY = Arrays.copyOf(centerY, capacity);
        inertia = Arrays.copyOf(inertia, capacity);
    }
}
