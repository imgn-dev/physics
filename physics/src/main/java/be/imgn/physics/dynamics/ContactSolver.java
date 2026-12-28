package be.imgn.physics.dynamics;

import be.imgn.physics.math.Vectors;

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

    /** The highest speed at which bodies are pushed apart, in metres per second. */
    private static final float MAX_PUSH_SPEED = 3f;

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

    /** The arrays down to the friction have one element for each contact in the schedule. */
    private int[] bodyA;

    private int[] bodyB;

    private int[] pointCount;

    private float[] normalX;
    private float[] normalY;
    private float[] friction;

    /**
     * The contact point relative to each centre of mass, at the start of the step. The arrays from here on have two
     * elements for each contact, of which the second is unused if there is only one point.
     */
    private float[] anchorAX;

    private float[] anchorAY;
    private float[] anchorBX;
    private float[] anchorBY;

    /** The separation at the start of the step, minus the part that follows from the anchors. */
    private float[] baseSeparation;

    /** The mass that the contact feels along the normal. */
    private float[] normalMass;

    private float[] tangentMass;

    /** The velocity along the normal before the step, negative when approaching. */
    private float[] initialSpeed;

    private float[] restitution;

    /** The accumulated impulse along the normal. It is the total that must not pull, not each addition. */
    private float[] impulse;

    /** The accumulated friction, along the normal turned by 90 degrees counter-clockwise. */
    private float[] tangentImpulse;

    private float[] maxImpulse;

    ContactSolver(
            Bodies bodies, SolverBodies state, Shapes shapes, Contacts contacts, Schedule schedule, int capacity) {
        this.bodies = bodies;
        this.state = state;
        this.shapes = shapes;
        this.contacts = contacts;
        this.schedule = schedule;
        allocate(capacity);
    }

    /** Starts a step that has substeps of h seconds. */
    void begin(float h) {
        softness.set(Math.min(CONTACT_HERTZ, MAX_HERTZ_FRACTION / h), DAMPING_RATIO, h);
        if (schedule.contactCount > bodyA.length) {
            allocate(Math.max(schedule.contactCount, 2 * bodyA.length));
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
        float nx = normalX[i];
        float ny = normalY[i];
        float mu = friction[i];
        float dx = state.deltaX[b] - state.deltaX[a];
        float dy = state.deltaY[b] - state.deltaY[a];
        float cosA = state.deltaCos[a];
        float sinA = state.deltaSin[a];
        float cosB = state.deltaCos[b];
        float sinB = state.deltaSin[b];
        float massA = state.inverseMass[a];
        float massB = state.inverseMass[b];
        float inertiaA = state.inverseInertia[a];
        float inertiaB = state.inverseInertia[b];
        float vax = state.velX[a];
        float vay = state.velY[a];
        float wa = state.angularVelocity[a];
        float vbx = state.velX[b];
        float vby = state.velY[b];
        float wb = state.angularVelocity[b];

        int end = 2 * i + pointCount[i];
        for (int p = 2 * i; p < end; p++) {
            float ax = anchorAX[p];
            float ay = anchorAY[p];
            float bx = anchorBX[p];
            float by = anchorBY[p];

            // Friction goes first, so that the normal impulse has the last word: penetration is worse than sliding. It
            // stops sliding as far as the current normal impulse allows by Coulomb's law.
            float vx = vbx - wb * by - (vax - wa * ay);
            float vy = vby + wb * bx - (vay + wa * ax);
            float old = tangentImpulse[p];
            float limit = mu * impulse[p];
            float change = -tangentMass[p] * Vectors.dot(vx, vy, -ny, nx);
            float total = clamp(old + change, limit);
            tangentImpulse[p] = total;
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
            float separation = baseSeparation[p] + Vectors.dot(moveX, moveY, nx, ny);
            vx = vbx - wb * by - (vax - wa * ay);
            vy = vby + wb * bx - (vay + wa * ax);
            float speed = Vectors.dot(vx, vy, nx, ny);
            old = impulse[p];
            if (separation > 0f) {
                // Not touching yet: allow exactly the speed that closes the gap in this substep.
                change = -normalMass[p] * (speed + separation * inverseH);
            } else {
                float push = biasRate * separation;
                float bias = push > -MAX_PUSH_SPEED ? push : -MAX_PUSH_SPEED;
                change = -normalMass[p] * massScale * (speed + bias) - impulseScale * old;
            }
            // The total must not pull the bodies together.
            total = old + change;
            total = total > 0f ? total : 0f;
            impulse[p] = total;
            if (total > maxImpulse[p]) {
                maxImpulse[p] = total;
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
            float nx = normalX[i];
            float ny = normalY[i];
            for (int p = 2 * i; p < 2 * i + pointCount[i]; p++) {
                float px = impulse[p] * nx - tangentImpulse[p] * ny;
                float py = impulse[p] * ny + tangentImpulse[p] * nx;
                applyToBodies(p, bodyA[i], bodyB[i], px, py);
            }
        }
    }

    /** Keeps the impulses for the next step. */
    void storeImpulses(int from, int to) {
        for (int i = from; i < to; i++) {
            int target = 2 * schedule.contactList[i];
            for (int k = 0; k < pointCount[i]; k++) {
                contacts.normalImpulse[target + k] = impulse[2 * i + k];
                contacts.tangentImpulse[target + k] = tangentImpulse[2 * i + k];
            }
        }
    }

    /** Makes points that hit something in this step bounce, after all pushing is done. */
    void applyRestitution(int from, int to) {
        for (int i = from; i < to; i++) {
            for (int p = 2 * i; p < 2 * i + pointCount[i]; p++) {
                if (restitution[p] > 0f && initialSpeed[p] < -RESTITUTION_THRESHOLD && maxImpulse[p] > 0f) {
                    bounce(i, p);
                }
            }
        }
    }

    private void bounce(int i, int p) {
        int a = bodyA[i];
        int b = bodyB[i];
        float speed = relativeSpeed(p, a, b, normalX[i], normalY[i]);
        float change = -normalMass[p] * (speed + restitution[p] * initialSpeed[p]);
        float total = Math.max(impulse[p] + change, 0f);
        float applied = total - impulse[p];
        impulse[p] = total;
        applyToBodies(p, a, b, applied * normalX[i], applied * normalY[i]);
    }

    private void prepareContact(int i, int contact) {
        int slotA = HandlePool.slotUnchecked(contacts.shapeA[contact]);
        int slotB = HandlePool.slotUnchecked(contacts.shapeB[contact]);
        bodyA[i] = schedule.position[contacts.bodyA[contact]];
        bodyB[i] = schedule.position[contacts.bodyB[contact]];
        pointCount[i] = contacts.pointCount[contact];
        normalX[i] = contacts.normalX[contact];
        normalY[i] = contacts.normalY[contact];
        // The product can overflow, but its root always fits.
        friction[i] = (float) Math.sqrt((double) shapes.friction[slotA] * shapes.friction[slotB]);
        float combined = Math.max(shapes.restitution[slotA], shapes.restitution[slotB]);
        for (int k = 0; k < pointCount[i]; k++) {
            restitution[2 * i + k] = combined;
            preparePoint(i, 2 * i + k, 2 * contact + k);
        }
    }

    private void preparePoint(int i, int p, int point) {
        int a = bodyA[i];
        int b = bodyB[i];
        float nx = normalX[i];
        float ny = normalY[i];
        int ownerA = contacts.bodyA[point >> 1];
        int ownerB = contacts.bodyB[point >> 1];
        // Subtracting nearby positions first keeps the anchors precise far from the world's origin.
        float ax = contacts.pointX[point] - (bodies.centerX[ownerA] - bodies.posX[ownerA]);
        float ay = contacts.pointY[point] - (bodies.centerY[ownerA] - bodies.posY[ownerA]);
        float bx = ax + (bodies.centerX[ownerA] - bodies.centerX[ownerB]);
        float by = ay + (bodies.centerY[ownerA] - bodies.centerY[ownerB]);
        anchorAX[p] = ax;
        anchorAY[p] = ay;
        anchorBX[p] = bx;
        anchorBY[p] = by;
        baseSeparation[p] = contacts.separation[point] - Vectors.dot(bx - ax, by - ay, nx, ny);
        normalMass[p] = effectiveMass(p, a, b, nx, ny);
        tangentMass[p] = effectiveMass(p, a, b, -ny, nx);
        initialSpeed[p] = relativeSpeed(p, a, b, nx, ny);
        impulse[p] = contacts.normalImpulse[point];
        tangentImpulse[p] = contacts.tangentImpulse[point];
        maxImpulse[p] = 0f;
    }

    /** The mass that a contact point feels in a direction, given by a unit vector. */
    private float effectiveMass(int i, int a, int b, float x, float y) {
        float leverA = Vectors.cross(anchorAX[i], anchorAY[i], x, y);
        float leverB = Vectors.cross(anchorBX[i], anchorBY[i], x, y);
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
        float vx = state.velX[b] - wb * anchorBY[i] - (state.velX[a] - wa * anchorAY[i]);
        float vy = state.velY[b] + wb * anchorBX[i] - (state.velY[a] + wa * anchorAX[i]);
        return Vectors.dot(vx, vy, x, y);
    }

    /** Applies an impulse to body B at a contact point, and its opposite to body A. */
    private void applyToBodies(int i, int a, int b, float px, float py) {
        if (a != SolverBodies.STATIC) {
            state.velX[a] -= state.inverseMass[a] * px;
            state.velY[a] -= state.inverseMass[a] * py;
            state.angularVelocity[a] -= state.inverseInertia[a] * Vectors.cross(anchorAX[i], anchorAY[i], px, py);
        }
        if (b != SolverBodies.STATIC) {
            state.velX[b] += state.inverseMass[b] * px;
            state.velY[b] += state.inverseMass[b] * py;
            state.angularVelocity[b] += state.inverseInertia[b] * Vectors.cross(anchorBX[i], anchorBY[i], px, py);
        }
    }

    /** Replaces all arrays. Their contents are only needed within a step, so nothing is copied. */
    private void allocate(int capacity) {
        bodyA = new int[capacity];
        bodyB = new int[capacity];
        pointCount = new int[capacity];
        normalX = new float[capacity];
        normalY = new float[capacity];
        friction = new float[capacity];
        anchorAX = new float[2 * capacity];
        anchorAY = new float[2 * capacity];
        anchorBX = new float[2 * capacity];
        anchorBY = new float[2 * capacity];
        baseSeparation = new float[2 * capacity];
        normalMass = new float[2 * capacity];
        tangentMass = new float[2 * capacity];
        initialSpeed = new float[2 * capacity];
        restitution = new float[2 * capacity];
        impulse = new float[2 * capacity];
        tangentImpulse = new float[2 * capacity];
        maxImpulse = new float[2 * capacity];
    }
}
