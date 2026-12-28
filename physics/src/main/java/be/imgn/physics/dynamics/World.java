package be.imgn.physics.dynamics;

import be.imgn.physics.geometry.Shape;
import be.imgn.physics.math.Checks;
import be.imgn.physics.math.Vectors;
import be.imgn.physics.simd.ContactKernel;
import be.imgn.physics.simd.Kernels;
import java.util.Objects;

/**
 * A simulated world of rigid bodies.
 *
 * <p>Units are metres, kilograms, seconds and radians. The y axis points up, and positive angles are counter-clockwise.
 * The engine is tuned for moving objects of about 10 centimetres to 10 metres.
 *
 * <p>Bodies and shapes are referred to by int handles. A handle becomes invalid when its object is destroyed, and is
 * never reused; passing it to a method then throws an {@link IllegalArgumentException}. Handles are only meaningful for
 * the world that created them, and handles of bodies, shapes and joints are not interchangeable. No handle is ever 0.
 *
 * <p>The same calls in the same order give bit-identical results on the same machine and JVM, whatever the number of
 * workers. A world can use several threads internally, but only one thread at a time may call its methods.
 *
 * <p>If the JVM is started with {@code --add-modules jdk.incubator.vector}, the engine uses vector instructions to
 * solve large piles faster. The results stay the same, but the first steps take longer, until the JIT compiler is done.
 */
public final class World implements AutoCloseable {

    private final float timestep;
    private final boolean sleeping;

    private final WorkerPool pool;
    private final Bodies bodies;
    private final Shapes shapes;
    private final Joints joints;
    private final Contacts contacts;
    private final Islands islands;
    private final Solver solver;
    private final Queries queries;

    /**
     * Creates an empty world.
     *
     * @param config the settings
     */
    public World(WorldConfig config) {
        timestep = config.timestep();
        sleeping = config.sleeping();
        int capacity = config.initialCapacity();
        pool = new WorkerPool(config.workers());
        bodies = new Bodies(capacity);
        shapes = new Shapes(bodies, pool, capacity);
        joints = new Joints(bodies, capacity);
        contacts = new Contacts(bodies, shapes, joints, pool, 2 * capacity);
        islands = new Islands(bodies, contacts, joints, capacity);
        Schedule schedule = new Schedule(bodies, contacts, joints, islands, capacity);
        SolverBodies state = new SolverBodies(bodies, capacity + 1);
        ContactKernel kernel = config.simd() ? Kernels.contacts() : Kernels.none();
        ContactSolver contactSolver =
                new ContactSolver(bodies, state, shapes, contacts, schedule, kernel, config.workers(), 2 * capacity);
        JointSolver jointSolver = new JointSolver(bodies, state, joints, schedule, capacity);
        solver = new Solver(config, state, schedule, contactSolver, jointSolver, pool);
        queries = new Queries(bodies, shapes);
    }

    /** Advances the simulation by one timestep. */
    public void step() {
        try {
            contacts.update();
            islands.update();
            solver.step();
            bodies.settleStatic();
            shapes.updateMovingBoxes(timestep);
            if (sleeping) {
                islands.sleep(timestep);
            }
        } finally {
            pool.rest();
        }
    }

    /**
     * Stops the worker threads. Only needed with more than one worker, but always allowed. The world remains usable,
     * but from then on, only the calling thread simulates it.
     */
    @Override
    public void close() {
        pool.close();
    }

    /**
     * Creates a body without shapes. Until it gets one, a dynamic body has a mass of 1 kilogram and collides with
     * nothing.
     *
     * @param def the description of the body
     * @return the handle of the body
     */
    public int createBody(BodyDef def) {
        int handle = bodies.create(def);
        shapes.updateMass(HandlePool.slotUnchecked(handle));
        return handle;
    }

    /**
     * Destroys a body, its shapes and its joints.
     *
     * @param body the handle of the body
     */
    public void destroyBody(int body) {
        int slot = bodies.handles.slot(body);
        joints.destroyAll(slot);
        while (bodies.firstShape[slot] != Bodies.NO_SHAPE) {
            shapes.remove(bodies.firstShape[slot]);
        }
        bodies.handles.release(body);
    }

    /**
     * Returns whether a handle refers to an existing body.
     *
     * @param body any value
     * @return whether the body exists
     */
    public boolean isValidBody(int body) {
        return bodies.handles.isValid(body);
    }

    /**
     * Lists the bodies in the world, in no particular order.
     *
     * @param out receives the handles, as many as fit
     * @return the number of bodies, which may be more than fit
     */
    public int bodies(int[] out) {
        int count = 0;
        for (int slot = 0; slot < bodies.handles.slotEnd(); slot++) {
            if (bodies.handles.isUsed(slot)) {
                if (count < out.length) {
                    out[count] = bodies.handles.handle(slot);
                }
                count++;
            }
        }
        return count;
    }

    /**
     * Attaches a shape to a body, and updates the mass of the body. Shapes of the same body do not collide with each
     * other.
     *
     * @param body the handle of the body
     * @param shape the shape, in the local coordinates of the body
     * @param material the physical properties of the shape
     * @return the handle of the shape
     * @throws IllegalArgumentException if the body is dynamic and the mass of the shape does not fit in a float
     */
    public int addShape(int body, Shape shape, Material material) {
        Objects.requireNonNull(shape, "shape");
        Objects.requireNonNull(material, "material");
        return shapes.add(bodies.handles.slot(body), shape, material);
    }

    /**
     * Removes a shape from its body, and updates the mass of the body.
     *
     * @param shape the handle of the shape
     */
    public void removeShape(int shape) {
        shapes.remove(shapes.handles.slot(shape));
    }

    /**
     * Returns whether a handle refers to an existing shape.
     *
     * @param shape any value
     * @return whether the shape exists
     */
    public boolean isValidShape(int shape) {
        return shapes.handles.isValid(shape);
    }

    /**
     * Returns the body that a shape is attached to.
     *
     * @param shape the handle of the shape
     * @return the handle of the body
     */
    public int shapeBody(int shape) {
        return bodies.handles.handle(shapes.body[shapes.handles.slot(shape)]);
    }

    /**
     * Returns the x coordinate of a body's origin.
     *
     * @param body the handle of the body
     * @return the x coordinate
     */
    public float posX(int body) {
        return bodies.posX[bodies.handles.slot(body)];
    }

    /**
     * Returns the y coordinate of a body's origin.
     *
     * @param body the handle of the body
     * @return the y coordinate
     */
    public float posY(int body) {
        return bodies.posY[bodies.handles.slot(body)];
    }

    /**
     * Returns the rotation of a body.
     *
     * @param body the handle of the body
     * @return the angle in radians, from -pi to pi
     */
    public float angle(int body) {
        int slot = bodies.handles.slot(body);
        return (float) Math.atan2(bodies.sin[slot], bodies.cos[slot]);
    }

    /**
     * Returns the x component of the velocity of a body's centre of mass.
     *
     * @param body the handle of the body
     * @return the velocity in metres per second
     */
    public float velX(int body) {
        return bodies.velX[bodies.handles.slot(body)];
    }

    /**
     * Returns the y component of the velocity of a body's centre of mass.
     *
     * @param body the handle of the body
     * @return the velocity in metres per second
     */
    public float velY(int body) {
        return bodies.velY[bodies.handles.slot(body)];
    }

    /**
     * Returns the angular velocity of a body.
     *
     * @param body the handle of the body
     * @return the angular velocity in radians per second
     */
    public float angularVelocity(int body) {
        return bodies.angularVelocity[bodies.handles.slot(body)];
    }

    /**
     * Returns whether a body takes part in the simulation. A body at rest can fall asleep, together with all bodies
     * that it touches. It wakes up by itself when something touches it, when its support disappears, or when its state
     * is changed.
     *
     * @param body the handle of the body
     * @return whether the body is awake; always false for static bodies
     */
    public boolean isAwake(int body) {
        return bodies.isAwake(bodies.handles.slot(body));
    }

    /**
     * Wakes a body, and in the next step everything it touches. Has no effect on static bodies.
     *
     * @param body the handle of the body
     */
    public void wake(int body) {
        bodies.wake(bodies.handles.slot(body));
    }

    /**
     * Places a body elsewhere, without regard for what is in between. Its velocity does not change.
     *
     * @param body the handle of the body
     * @param x the x coordinate of the origin
     * @param y the y coordinate of the origin
     * @param angle the angle in radians
     * @throws IllegalArgumentException if a value is not finite
     */
    public void setTransform(int body, float x, float y, float angle) {
        int slot = bodies.handles.slot(body);
        Checks.finite(x, "x");
        Checks.finite(y, "y");
        Checks.finite(angle, "angle");
        bodies.setTransform(slot, x, y, angle);
        shapes.updateBoxes(slot);
        bodies.wake(slot);
    }

    /**
     * Sets the velocity of a body. Has no effect on static bodies.
     *
     * @param body the handle of the body
     * @param vx the x component of the velocity of the centre of mass, in metres per second
     * @param vy the y component of the velocity of the centre of mass, in metres per second
     * @param angular the angular velocity in radians per second
     * @throws IllegalArgumentException if a value is not finite
     */
    public void setVelocity(int body, float vx, float vy, float angular) {
        int slot = bodies.handles.slot(body);
        Checks.finite(vx, "vx");
        Checks.finite(vy, "vy");
        Checks.finite(angular, "angular");
        if (bodies.dynamic[slot]) {
            bodies.velX[slot] = vx;
            bodies.velY[slot] = vy;
            bodies.angularVelocity[slot] = angular;
            bodies.wake(slot);
        }
    }

    /**
     * Applies a force during the whole next step. Forces applied before the same step add up. Has no effect on static
     * bodies.
     *
     * @param body the handle of the body
     * @param fx the x component of the force, in newtons
     * @param fy the y component of the force, in newtons
     * @param px the x coordinate of the point of application, in world coordinates
     * @param py the y coordinate of the point of application, in world coordinates
     * @throws IllegalArgumentException if a value is not finite
     */
    public void applyForce(int body, float fx, float fy, float px, float py) {
        int slot = bodies.handles.slot(body);
        checkForce(fx, fy, px, py);
        bodies.applyForce(slot, fx, fy, px, py);
        bodies.wake(slot);
    }

    /**
     * Applies an impulse, which changes the velocity of a body immediately. Has no effect on static bodies.
     *
     * @param body the handle of the body
     * @param ix the x component of the impulse, in newton seconds
     * @param iy the y component of the impulse, in newton seconds
     * @param px the x coordinate of the point of application, in world coordinates
     * @param py the y coordinate of the point of application, in world coordinates
     * @throws IllegalArgumentException if a value is not finite
     */
    public void applyImpulse(int body, float ix, float iy, float px, float py) {
        int slot = bodies.handles.slot(body);
        checkForce(ix, iy, px, py);
        bodies.applyImpulse(slot, ix, iy, px, py);
        bodies.wake(slot);
    }

    /**
     * Connects two bodies with a distance joint. A joint between two static bodies does nothing.
     *
     * @param def the description of the joint
     * @return the handle of the joint
     * @throws IllegalArgumentException if the bodies are the same, or if the anchors are less than 5 millimetres apart
     */
    public int createJoint(DistanceJointDef def) {
        return joints.create(def);
    }

    /**
     * Connects two bodies with a revolute joint. A joint between two static bodies does nothing.
     *
     * @param def the description of the joint
     * @return the handle of the joint
     * @throws IllegalArgumentException if the bodies are the same
     */
    public int createJoint(RevoluteJointDef def) {
        return joints.create(def);
    }

    /**
     * Destroys a joint, which sets its bodies free.
     *
     * @param joint the handle of the joint
     */
    public void destroyJoint(int joint) {
        joints.destroy(joints.handles.slot(joint));
    }

    /**
     * Returns whether a handle refers to an existing joint.
     *
     * @param joint any value
     * @return whether the joint exists
     */
    public boolean isValidJoint(int joint) {
        return joints.handles.isValid(joint);
    }

    /**
     * Finds the first shape that a ray enters. A shape that contains the start of the ray does not count.
     *
     * @param x the x coordinate of the start of the ray
     * @param y the y coordinate of the start of the ray
     * @param dx the x component of the vector from the start to the end of the ray
     * @param dy the y component of the vector from the start to the end of the ray
     * @param out receives the result, and does not change if nothing is hit
     * @return whether the ray hits a shape
     * @throws IllegalArgumentException if a value is not finite
     */
    public boolean raycast(float x, float y, float dx, float dy, RaycastHit out) {
        Checks.finite(x, "x");
        Checks.finite(y, "y");
        Checks.finite(dx, "dx");
        Checks.finite(dy, "dy");
        Objects.requireNonNull(out, "out");
        return queries.raycast(x, y, dx, dy, out);
    }

    /**
     * Finds the shapes whose axis-aligned bounding box overlaps a given box, in no particular order. The shapes
     * themselves can lie just outside it.
     *
     * @param minX the lowest x coordinate of the box
     * @param minY the lowest y coordinate of the box
     * @param maxX the highest x coordinate of the box
     * @param maxY the highest y coordinate of the box
     * @param outShapes receives the handles, as many as fit
     * @return the number of shapes found, which may be more than fit
     * @throws IllegalArgumentException if a value is not finite, or if a minimum is above its maximum
     */
    public int overlapAabb(float minX, float minY, float maxX, float maxY, int[] outShapes) {
        Checks.finite(minX, "minX");
        Checks.finite(minY, "minY");
        Checks.finite(maxX, "maxX");
        Checks.finite(maxY, "maxY");
        Objects.requireNonNull(outShapes, "outShapes");
        if (minX > maxX || minY > maxY) {
            throw new IllegalArgumentException("The minimum of the box is above its maximum");
        }
        return queries.overlap(minX, minY, maxX, maxY, outShapes);
    }

    /**
     * Draws all shapes, then all joints, then all contact points.
     *
     * @param draw receives the contents of the world
     */
    public void debugDraw(DebugDraw draw) {
        Objects.requireNonNull(draw, "draw");
        for (int slot = 0; slot < shapes.handles.slotEnd(); slot++) {
            if (shapes.handles.isUsed(slot)) {
                drawShape(draw, slot);
            }
        }
        for (int joint = 0; joint < joints.handles.slotEnd(); joint++) {
            if (joints.handles.isUsed(joint)) {
                draw.joint(
                        joints.worldX(joint, false),
                        joints.worldY(joint, false),
                        joints.worldX(joint, true),
                        joints.worldY(joint, true));
            }
        }
        for (int i = 0; i < contacts.count; i++) {
            if (shapes.handles.isValid(contacts.shapeA[i]) && shapes.handles.isValid(contacts.shapeB[i])) {
                drawContact(draw, i);
            }
        }
    }

    private void drawShape(DebugDraw draw, int slot) {
        int body = shapes.body[slot];
        int geometry = shapes.geometry[slot];
        int start = shapes.store.vertexStart(geometry);
        int count = shapes.store.vertexCount(geometry);
        float radius = shapes.store.radius(geometry);
        BodyType type = bodies.dynamic[body] ? BodyType.DYNAMIC : BodyType.STATIC;
        boolean awake = bodies.isAwake(body);
        float cos = bodies.cos[body];
        float sin = bodies.sin[body];
        float[] xs = new float[count];
        float[] ys = new float[count];
        for (int i = 0; i < count; i++) {
            float x = shapes.store.vertexX()[start + i];
            float y = shapes.store.vertexY()[start + i];
            xs[i] = bodies.posX[body] + Vectors.rotateX(cos, sin, x, y);
            ys[i] = bodies.posY[body] + Vectors.rotateY(cos, sin, x, y);
        }
        switch (count) {
            case 1 -> draw.circle(type, awake, xs[0], ys[0], radius, (float) Math.atan2(sin, cos));
            case 2 -> draw.capsule(type, awake, xs[0], ys[0], xs[1], ys[1], radius);
            default -> draw.polygon(type, awake, xs, ys, count);
        }
    }

    private void drawContact(DebugDraw draw, int contact) {
        // Points are relative to where body A was before the step, so they shift slightly along with it.
        int body = shapes.body[HandlePool.slotUnchecked(contacts.shapeA[contact])];
        for (int i = 2 * contact; i < 2 * contact + contacts.pointCount[contact]; i++) {
            draw.contact(
                    bodies.posX[body] + contacts.pointX[i],
                    bodies.posY[body] + contacts.pointY[i],
                    contacts.normalX[contact],
                    contacts.normalY[contact]);
        }
    }

    private static void checkForce(float x, float y, float px, float py) {
        Checks.finite(x, "x component");
        Checks.finite(y, "y component");
        Checks.finite(px, "px");
        Checks.finite(py, "py");
    }
}
