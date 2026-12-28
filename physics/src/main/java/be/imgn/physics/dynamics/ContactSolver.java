package be.imgn.physics.dynamics;

import be.imgn.physics.math.Vectors;
import be.imgn.physics.simd.BodyPairs;
import be.imgn.physics.simd.ContactArrays;
import be.imgn.physics.simd.ContactKernel;

/**
 * Keeps bodies from passing through each other, by applying impulses at one contact point after another.
 *
 * <p>Penetration is corrected with soft constraints: each contact acts as a stiff, strongly damped spring. The solver
 * runs twice in each substep. The first pass adds velocity to push bodies apart, and the bodies move. The second pass
 * solves again without the push, which takes out the velocity that the first one added. Position correction therefore
 * leaves no visible energy behind.
 *
 * <p>Each substep starts from the impulses of the previous one, and each step from those of the previous step. The
 * impulses that hold up a stack therefore build up over time, instead of having to be found again every time.
 */
final class ContactSolver {

    /** The stiffness of contacts: the frequency of the spring, in hertz. Softer contacts make tall stacks topple. */
    private static final float CONTACT_HERTZ = 45f;

    /**
     * The spring frequency is at most this fraction of the substep frequency. At 0.25, large pyramids never come to
     * rest.
     */
    private static final float MAX_HERTZ_FRACTION = 0.1875f;

    /** Far above 1, so that contacts creep to their target without overshooting. */
    private static final float DAMPING_RATIO = 10f;

    /**
     * The approach speed below which nothing bounces, in metres per second. Without it, resting bodies would jitter.
     */
    private static final float RESTITUTION_THRESHOLD = 1f;

    private final Bodies bodies;
    private final SolverBodies state;
    private final Shapes shapes;
    private final Contacts contacts;
    private final Schedule schedule;
    private final Softness softness = new Softness();

    /** Most of the state, with one element for each contact in the schedule. */
    private final ContactArrays arrays;

    private int[] bodyA;
    private int[] bodyB;

    /** The velocity along the normal before the step, negative when approaching, for each point. */
    private float[] initialSpeed;

    private float[] restitution;

    private final ContactKernel kernel;

    /** Memory for the kernel, for each worker. */
    private final BodyPairs[] pairs;

    @SuppressWarnings("checkstyle:ParameterNumber")
    ContactSolver(
            Bodies bodies,
            SolverBodies state,
            Shapes shapes,
            Contacts contacts,
            Schedule schedule,
            ContactKernel kernel,
            int workers,
            int capacity) {
        this.bodies = bodies;
        this.state = state;
        this.shapes = shapes;
        this.contacts = contacts;
        this.schedule = schedule;
        this.kernel = kernel;
        pairs = new BodyPairs[workers];
        for (int i = 0; i < workers; i++) {
            pairs[i] = new BodyPairs();
        }
        arrays = new ContactArrays(capacity);
        allocate(capacity);
    }

    /** Starts a step that has substeps of h seconds. */
    void begin(float h) {
        softness.set(Math.min(CONTACT_HERTZ, MAX_HERTZ_FRACTION / h), DAMPING_RATIO, h);
        arrays.reserve(schedule.contactCount);
        if (arrays.stride > bodyA.length) {
            allocate(arrays.stride);
        }
    }

    /** Collects what is needed to solve a range of the schedule. */
    void prepare(int from, int to) {
        for (int i = from; i < to; i++) {
            prepareContact(i, schedule.contactList[i]);
        }
    }

    /**
     * Applies impulses to all points of a range of contacts once.
     *
     * @param from the first position in the schedule
     * @param to the position after the last one
     * @param inverseH one divided by the duration of a substep
     * @param push whether to push overlapping bodies apart, or only to stop them from approaching
     */
    void solve(int from, int to, float inverseH, boolean push) {
        float biasRate = push ? softness.biasRate() : 0f;
        float massScale = push ? softness.massScale() : 1f;
        float impulseScale = push ? softness.impulseScale() : 0f;
        for (int i = from; i < to; i++) {
            solveContact(i, inverseH, biasRate, massScale, impulseScale);
        }
    }

    /**
     * Solves the points of one contact one after the other. This is the hottest code of the engine, so it reads the
     * state of both bodies only once, and keeps the velocities in local variables until the end. That is also why it is
     * one long method. The comparisons are faster than {@link Math#max} and {@link Math#min} here, because their
     * outcome is usually the same as in the previous substep, so the processor predicts it.
     */
    @SuppressWarnings("checkstyle:MethodLength")
    private void solveContact(int i, float inverseH, float biasRate, float massScale, float impulseScale) {
        int a = bodyA[i];
        int b = bodyB[i];
        float nx = arrays.normalX[i];
        float ny = arrays.normalY[i];
        float mu = arrays.friction[i];
        float dx = state.deltaX[b] - state.deltaX[a];
        float dy = state.deltaY[b] - state.deltaY[a];
        float cosA = state.deltaCos[a];
        float sinA = state.deltaSin[a];
        float cosB = state.deltaCos[b];
        float sinB = state.deltaSin[b];
        float massA = arrays.inverseMassA[i];
        float massB = arrays.inverseMassB[i];
        float inertiaA = arrays.inverseInertiaA[i];
        float inertiaB = arrays.inverseInertiaB[i];
        float vax = state.velX[a];
        float vay = state.velY[a];
        float wa = state.angularVelocity[a];
        float vbx = state.velX[b];
        float vby = state.velY[b];
        float wb = state.angularVelocity[b];

        int end = i + arrays.pointCount[i] * arrays.stride;
        for (int p = i; p < end; p += arrays.stride) {
            float ax = arrays.anchorAX[p];
            float ay = arrays.anchorAY[p];
            float bx = arrays.anchorBX[p];
            float by = arrays.anchorBY[p];

            // Friction goes first, so that the normal impulse has the last word: penetration is worse than sliding. It
            // stops sliding as far as the current normal impulse allows by Coulomb's law.
            float vx = vbx - wb * by - (vax - wa * ay);
            float vy = vby + wb * bx - (vay + wa * ax);
            float old = arrays.tangentImpulse[p];
            float limit = mu * arrays.impulse[p];
            float change = -arrays.tangentMass[p] * Vectors.dot(vx, vy, -ny, nx);
            float total = clamp(old + change, limit);
            arrays.tangentImpulse[p] = total;
            float px = (total - old) * -ny;
            float py = (total - old) * nx;
            vax -= massA * px;
            vay -= massA * py;
            wa -= inertiaA * Vectors.cross(ax, ay, px, py);
            vbx += massB * px;
            vby += massB * py;
            wb += inertiaB * Vectors.cross(bx, by, px, py);

            // The separation after the movement since the start of the step. The normal is taken as constant.
            float moveX = dx + (Vectors.rotateX(cosB, sinB, bx, by) - Vectors.rotateX(cosA, sinA, ax, ay));
            float moveY = dy + (Vectors.rotateY(cosB, sinB, bx, by) - Vectors.rotateY(cosA, sinA, ax, ay));
            float separation = arrays.baseSeparation[p] + Vectors.dot(moveX, moveY, nx, ny);
            vx = vbx - wb * by - (vax - wa * ay);
            vy = vby + wb * bx - (vay + wa * ax);
            float speed = Vectors.dot(vx, vy, nx, ny);
            old = arrays.impulse[p];
            if (separation > 0f) {
                // Not touching yet: allow exactly the speed that closes the gap in this substep.
                change = -arrays.normalMass[p] * (speed + separation * inverseH);
            } else {
                float push = biasRate * separation;
                float bias = push > -ContactKernel.MAX_PUSH_SPEED ? push : -ContactKernel.MAX_PUSH_SPEED;
                change = -arrays.normalMass[p] * massScale * (speed + bias) - impulseScale * old;
            }
            // The total must not pull the bodies together.
            total = old + change;
            total = total > 0f ? total : 0f;
            arrays.impulse[p] = total;
            if (total > arrays.maxImpulse[p]) {
                arrays.maxImpulse[p] = total;
            }
            px = (total - old) * nx;
            py = (total - old) * ny;
            vax -= massA * px;
            vay -= massA * py;
            wa -= inertiaA * Vectors.cross(ax, ay, px, py);
            vbx += massB * px;
            vby += massB * py;
            wb += inertiaB * Vectors.cross(bx, by, px, py);
        }

        // Different threads can use the position of the static bodies, which must therefore not be written to.
        if (a != SolverBodies.STATIC) {
            state.velX[a] = vax;
            state.velY[a] = vay;
            state.angularVelocity[a] = wa;
        }
        if (b != SolverBodies.STATIC) {
            state.velX[b] = vbx;
            state.velY[b] = vby;
            state.angularVelocity[b] = wb;
        }
    }

    private static float clamp(float value, float limit) {
        if (value > limit) {
            return limit;
        }
        return value < -limit ? -limit : value;
    }

    /** Applies the accumulated impulses again, at the start of a substep. */
    void warmStart(int from, int to) {
        for (int i = from; i < to; i++) {
            float nx = arrays.normalX[i];
            float ny = arrays.normalY[i];
            for (int p = i; p < i + arrays.pointCount[i] * arrays.stride; p += arrays.stride) {
                float px = arrays.impulse[p] * nx - arrays.tangentImpulse[p] * ny;
                float py = arrays.impulse[p] * ny + arrays.tangentImpulse[p] * nx;
                applyToBodies(p, bodyA[i], bodyB[i], px, py);
            }
        }
    }

    /**
     * Does the same as {@link #solve}, but faster, for contacts of which no two share a dynamic body.
     *
     * @param from the first position in the schedule
     * @param to the position after the last one
     * @param worker the number of the thread
     * @param inverseH one divided by the duration of a substep
     * @param push whether to push overlapping bodies apart, or only to stop them from approaching
     */
    void solveIndependent(int from, int to, int worker, float inverseH, boolean push) {
        float biasRate = push ? softness.biasRate() : 0f;
        float massScale = push ? softness.massScale() : 1f;
        float impulseScale = push ? softness.impulseScale() : 0f;
        BodyPairs bodyPairs = pairs[worker];
        int next = from;
        int count = kernelCount(next, to);
        while (count > 0) {
            loadVelocities(bodyPairs, next, count);
            loadMovement(bodyPairs, next, count);
            kernel.solve(arrays, bodyPairs, next, count, inverseH, biasRate, massScale, impulseScale);
            storeVelocities(bodyPairs, next, count);
            next += count;
            count = kernelCount(next, to);
        }
        solve(next, to, inverseH, push);
    }

    /** Does the same as {@link #warmStart}, but faster, for contacts of which no two share a dynamic body. */
    void warmStartIndependent(int from, int to, int worker) {
        BodyPairs bodyPairs = pairs[worker];
        int next = from;
        int count = kernelCount(next, to);
        while (count > 0) {
            loadVelocities(bodyPairs, next, count);
            kernel.warmStart(arrays, bodyPairs, next, count);
            storeVelocities(bodyPairs, next, count);
            next += count;
            count = kernelCount(next, to);
        }
        warmStart(next, to);
    }

    /** The number of contacts to give to the kernel next, or 0 if the rest is too small for it. */
    private int kernelCount(int from, int to) {
        int lanes = kernel.lanes();
        int count = Math.min(to - from, BodyPairs.CAPACITY);
        return lanes > 1 ? count - count % lanes : 0;
    }

    private void loadVelocities(BodyPairs target, int from, int count) {
        for (int k = 0; k < count; k++) {
            int a = bodyA[from + k];
            int b = bodyB[from + k];
            target.velAX[k] = state.velX[a];
            target.velAY[k] = state.velY[a];
            target.angularVelocityA[k] = state.angularVelocity[a];
            target.velBX[k] = state.velX[b];
            target.velBY[k] = state.velY[b];
            target.angularVelocityB[k] = state.angularVelocity[b];
        }
    }

    private void loadMovement(BodyPairs target, int from, int count) {
        for (int k = 0; k < count; k++) {
            int a = bodyA[from + k];
            int b = bodyB[from + k];
            target.deltaX[k] = state.deltaX[b] - state.deltaX[a];
            target.deltaY[k] = state.deltaY[b] - state.deltaY[a];
            target.cosA[k] = state.deltaCos[a];
            target.sinA[k] = state.deltaSin[a];
            target.cosB[k] = state.deltaCos[b];
            target.sinB[k] = state.deltaSin[b];
        }
    }

    private void storeVelocities(BodyPairs source, int from, int count) {
        for (int k = 0; k < count; k++) {
            int a = bodyA[from + k];
            int b = bodyB[from + k];
            if (a != SolverBodies.STATIC) {
                state.velX[a] = source.velAX[k];
                state.velY[a] = source.velAY[k];
                state.angularVelocity[a] = source.angularVelocityA[k];
            }
            if (b != SolverBodies.STATIC) {
                state.velX[b] = source.velBX[k];
                state.velY[b] = source.velBY[k];
                state.angularVelocity[b] = source.angularVelocityB[k];
            }
        }
    }

    /** Keeps the impulses for the next step. */
    void storeImpulses(int from, int to) {
        for (int i = from; i < to; i++) {
            int target = 2 * schedule.contactList[i];
            for (int k = 0; k < arrays.pointCount[i]; k++) {
                contacts.normalImpulse[target + k] = arrays.impulse[i + k * arrays.stride];
                contacts.tangentImpulse[target + k] = arrays.tangentImpulse[i + k * arrays.stride];
            }
        }
    }

    /** Makes points that hit something in this step bounce, after all pushing is done. */
    void applyRestitution(int from, int to) {
        for (int i = from; i < to; i++) {
            for (int p = i; p < i + arrays.pointCount[i] * arrays.stride; p += arrays.stride) {
                if (restitution[p] > 0f && initialSpeed[p] < -RESTITUTION_THRESHOLD && arrays.maxImpulse[p] > 0f) {
                    bounce(i, p);
                }
            }
        }
    }

    private void bounce(int i, int p) {
        int a = bodyA[i];
        int b = bodyB[i];
        float speed = relativeSpeed(p, a, b, arrays.normalX[i], arrays.normalY[i]);
        float change = -arrays.normalMass[p] * (speed + restitution[p] * initialSpeed[p]);
        float total = Math.max(arrays.impulse[p] + change, 0f);
        float applied = total - arrays.impulse[p];
        arrays.impulse[p] = total;
        applyToBodies(p, a, b, applied * arrays.normalX[i], applied * arrays.normalY[i]);
    }

    private void prepareContact(int i, int contact) {
        int slotA = HandlePool.slotUnchecked(contacts.shapeA[contact]);
        int slotB = HandlePool.slotUnchecked(contacts.shapeB[contact]);
        bodyA[i] = schedule.position[contacts.bodyA[contact]];
        bodyB[i] = schedule.position[contacts.bodyB[contact]];
        arrays.pointCount[i] = contacts.pointCount[contact];
        arrays.inverseMassA[i] = state.inverseMass[bodyA[i]];
        arrays.inverseMassB[i] = state.inverseMass[bodyB[i]];
        arrays.inverseInertiaA[i] = state.inverseInertia[bodyA[i]];
        arrays.inverseInertiaB[i] = state.inverseInertia[bodyB[i]];
        arrays.normalX[i] = contacts.normalX[contact];
        arrays.normalY[i] = contacts.normalY[contact];
        // The product can overflow, but its root always fits.
        arrays.friction[i] = (float) Math.sqrt((double) shapes.friction[slotA] * shapes.friction[slotB]);
        float combined = Math.max(shapes.restitution[slotA], shapes.restitution[slotB]);
        for (int k = 0; k < arrays.pointCount[i]; k++) {
            restitution[i + k * arrays.stride] = combined;
            preparePoint(i, i + k * arrays.stride, 2 * contact + k);
        }
    }

    private void preparePoint(int i, int p, int point) {
        int a = bodyA[i];
        int b = bodyB[i];
        float nx = arrays.normalX[i];
        float ny = arrays.normalY[i];
        int ownerA = contacts.bodyA[point >> 1];
        int ownerB = contacts.bodyB[point >> 1];
        // Subtracting nearby positions first keeps the anchors precise far from the world's origin.
        float ax = contacts.pointX[point] - (bodies.centerX[ownerA] - bodies.posX[ownerA]);
        float ay = contacts.pointY[point] - (bodies.centerY[ownerA] - bodies.posY[ownerA]);
        float bx = ax + (bodies.centerX[ownerA] - bodies.centerX[ownerB]);
        float by = ay + (bodies.centerY[ownerA] - bodies.centerY[ownerB]);
        arrays.anchorAX[p] = ax;
        arrays.anchorAY[p] = ay;
        arrays.anchorBX[p] = bx;
        arrays.anchorBY[p] = by;
        arrays.baseSeparation[p] = contacts.separation[point] - Vectors.dot(bx - ax, by - ay, nx, ny);
        arrays.normalMass[p] = effectiveMass(p, a, b, nx, ny);
        arrays.tangentMass[p] = effectiveMass(p, a, b, -ny, nx);
        initialSpeed[p] = relativeSpeed(p, a, b, nx, ny);
        arrays.impulse[p] = contacts.normalImpulse[point];
        arrays.tangentImpulse[p] = contacts.tangentImpulse[point];
        arrays.maxImpulse[p] = 0f;
    }

    /** The mass that a contact point feels in a direction, given by a unit vector. */
    private float effectiveMass(int i, int a, int b, float x, float y) {
        float leverA = Vectors.cross(arrays.anchorAX[i], arrays.anchorAY[i], x, y);
        float leverB = Vectors.cross(arrays.anchorBX[i], arrays.anchorBY[i], x, y);
        float inverse = state.inverseMass[a]
                + state.inverseMass[b]
                + state.inverseInertia[a] * leverA * leverA
                + state.inverseInertia[b] * leverB * leverB;
        // At least one body is dynamic, so this is only zero if its mass is too large for a float.
        return inverse > 0f ? 1f / inverse : 0f;
    }

    /** The speed of body B relative to body A at a contact point, in a direction given by a unit vector. */
    private float relativeSpeed(int i, int a, int b, float x, float y) {
        float wa = state.angularVelocity[a];
        float wb = state.angularVelocity[b];
        float vx = state.velX[b] - wb * arrays.anchorBY[i] - (state.velX[a] - wa * arrays.anchorAY[i]);
        float vy = state.velY[b] + wb * arrays.anchorBX[i] - (state.velY[a] + wa * arrays.anchorAX[i]);
        return Vectors.dot(vx, vy, x, y);
    }

    /** Applies an impulse to body B at a contact point, and its opposite to body A. */
    private void applyToBodies(int i, int a, int b, float px, float py) {
        if (a != SolverBodies.STATIC) {
            state.velX[a] -= state.inverseMass[a] * px;
            state.velY[a] -= state.inverseMass[a] * py;
            state.angularVelocity[a] -=
                    state.inverseInertia[a] * Vectors.cross(arrays.anchorAX[i], arrays.anchorAY[i], px, py);
        }
        if (b != SolverBodies.STATIC) {
            state.velX[b] += state.inverseMass[b] * px;
            state.velY[b] += state.inverseMass[b] * py;
            state.angularVelocity[b] +=
                    state.inverseInertia[b] * Vectors.cross(arrays.anchorBX[i], arrays.anchorBY[i], px, py);
        }
    }

    /** Replaces all arrays. Their contents are only needed within a step, so nothing is copied. */
    private void allocate(int capacity) {
        bodyA = new int[capacity];
        bodyB = new int[capacity];
        initialSpeed = new float[2 * capacity];
        restitution = new float[2 * capacity];
    }
}
