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
    private final Shapes shapes;
    private final Contacts contacts;
    private final Softness softness = new Softness();

    /** The number of touching contacts. The arrays down to the friction have one element for each of them. */
    private int count;

    private int[] bodyA;
    private int[] bodyB;

    /** The index of the first point of each contact, followed by the total number of points. */
    private int[] firstPoint;

    private float[] normalX;
    private float[] normalY;
    private float[] friction;

    /** The index of each point in {@link Contacts}. The arrays from here on have one element per point. */
    private int[] source;

    /** The contact point relative to each centre of mass, at the start of the step. */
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

    ContactSolver(Bodies bodies, Shapes shapes, Contacts contacts, int capacity) {
        this.bodies = bodies;
        this.shapes = shapes;
        this.contacts = contacts;
        allocate(capacity);
    }

    /** Collects the contact points at the start of a step that has substeps of h seconds. */
    void prepare(float h) {
        softness.set(Math.min(CONTACT_HERTZ, MAX_HERTZ_FRACTION / h), DAMPING_RATIO, h);
        if (contacts.count > bodyA.length) {
            allocate(Math.max(contacts.count, 2 * bodyA.length));
        }
        count = 0;
        firstPoint[0] = 0;
        for (int contact = 0; contact < contacts.count; contact++) {
            int a = shapes.body[HandlePool.slotUnchecked(contacts.shapeA[contact])];
            int b = shapes.body[HandlePool.slotUnchecked(contacts.shapeB[contact])];
            if (contacts.pointCount[contact] > 0 && (bodies.isAwake(a) || bodies.isAwake(b))) {
                prepareContact(contact, a, b);
            }
        }
    }

    /**
     * Applies impulses to all points once.
     *
     * @param inverseH one divided by the duration of a substep
     * @param push whether to push overlapping bodies apart, or only to stop them from approaching
     */
    void solve(float inverseH, boolean push) {
        float biasRate = push ? softness.biasRate() : 0f;
        float massScale = push ? softness.massScale() : 1f;
        float impulseScale = push ? softness.impulseScale() : 0f;
        for (int i = 0; i < count; i++) {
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
        float dx = bodies.deltaX[b] - bodies.deltaX[a];
        float dy = bodies.deltaY[b] - bodies.deltaY[a];
        float cosA = bodies.deltaCos[a];
        float sinA = bodies.deltaSin[a];
        float cosB = bodies.deltaCos[b];
        float sinB = bodies.deltaSin[b];
        float massA = bodies.inverseMass[a];
        float massB = bodies.inverseMass[b];
        float inertiaA = bodies.inverseInertia[a];
        float inertiaB = bodies.inverseInertia[b];
        float vax = bodies.velX[a];
        float vay = bodies.velY[a];
        float wa = bodies.angularVelocity[a];
        float vbx = bodies.velX[b];
        float vby = bodies.velY[b];
        float wb = bodies.angularVelocity[b];

        int end = firstPoint[i + 1];
        for (int p = firstPoint[i]; p < end; p++) {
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

        bodies.velX[a] = vax;
        bodies.velY[a] = vay;
        bodies.angularVelocity[a] = wa;
        bodies.velX[b] = vbx;
        bodies.velY[b] = vby;
        bodies.angularVelocity[b] = wb;
    }

    private static float clamp(float value, float limit) {
        if (value > limit) {
            return limit;
        }
        return value < -limit ? -limit : value;
    }

    /** Applies the accumulated impulses again, at the start of a substep. */
    void warmStart() {
        for (int i = 0; i < count; i++) {
            float nx = normalX[i];
            float ny = normalY[i];
            for (int p = firstPoint[i]; p < firstPoint[i + 1]; p++) {
                float px = impulse[p] * nx - tangentImpulse[p] * ny;
                float py = impulse[p] * ny + tangentImpulse[p] * nx;
                applyToBodies(p, bodyA[i], bodyB[i], px, py);
            }
        }
    }

    /** Keeps the impulses for the next step. */
    void storeImpulses() {
        for (int p = 0; p < firstPoint[count]; p++) {
            contacts.normalImpulse[source[p]] = impulse[p];
            contacts.tangentImpulse[source[p]] = tangentImpulse[p];
        }
    }

    /** Makes points that hit something in this step bounce, after all pushing is done. */
    void applyRestitution() {
        for (int i = 0; i < count; i++) {
            for (int p = firstPoint[i]; p < firstPoint[i + 1]; p++) {
                if (restitution[p] > 0f && initialSpeed[p] < -RESTITUTION_THRESHOLD && maxImpulse[p] > 0f) {
                    applyRestitution(i, p);
                }
            }
        }
    }

    private void applyRestitution(int i, int p) {
        int a = bodyA[i];
        int b = bodyB[i];
        float speed = relativeSpeed(p, a, b, normalX[i], normalY[i]);
        float change = -normalMass[p] * (speed + restitution[p] * initialSpeed[p]);
        float total = Math.max(impulse[p] + change, 0f);
        float applied = total - impulse[p];
        impulse[p] = total;
        applyToBodies(p, a, b, applied * normalX[i], applied * normalY[i]);
    }

    private void prepareContact(int contact, int a, int b) {
        int slotA = HandlePool.slotUnchecked(contacts.shapeA[contact]);
        int slotB = HandlePool.slotUnchecked(contacts.shapeB[contact]);
        int i = count;
        count++;
        bodyA[i] = a;
        bodyB[i] = b;
        normalX[i] = contacts.normalX[contact];
        normalY[i] = contacts.normalY[contact];
        // The product can overflow, but its root always fits.
        friction[i] = (float) Math.sqrt((double) shapes.friction[slotA] * shapes.friction[slotB]);
        float bounce = Math.max(shapes.restitution[slotA], shapes.restitution[slotB]);
        int first = firstPoint[i];
        int points = contacts.pointCount[contact];
        for (int k = 0; k < points; k++) {
            restitution[first + k] = bounce;
            preparePoint(i, first + k, 2 * contact + k);
        }
        firstPoint[i + 1] = first + points;
    }

    private void preparePoint(int i, int p, int point) {
        int a = bodyA[i];
        int b = bodyB[i];
        float nx = normalX[i];
        float ny = normalY[i];
        // Subtracting nearby positions first keeps the anchors precise far from the world's origin.
        float ax = contacts.pointX[point] - (bodies.centerX[a] - bodies.posX[a]);
        float ay = contacts.pointY[point] - (bodies.centerY[a] - bodies.posY[a]);
        float bx = ax + (bodies.centerX[a] - bodies.centerX[b]);
        float by = ay + (bodies.centerY[a] - bodies.centerY[b]);
        source[p] = point;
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
        float inverse = bodies.inverseMass[a]
                + bodies.inverseMass[b]
                + bodies.inverseInertia[a] * leverA * leverA
                + bodies.inverseInertia[b] * leverB * leverB;
        // At least one body is dynamic, so this is only zero if its mass is too large for a float.
        return inverse > 0f ? 1f / inverse : 0f;
    }

    /** The speed of body B relative to body A at a contact point, in a direction given by a unit vector. */
    private float relativeSpeed(int i, int a, int b, float x, float y) {
        float wa = bodies.angularVelocity[a];
        float wb = bodies.angularVelocity[b];
        float vx = bodies.velX[b] - wb * anchorBY[i] - (bodies.velX[a] - wa * anchorAY[i]);
        float vy = bodies.velY[b] + wb * anchorBX[i] - (bodies.velY[a] + wa * anchorAX[i]);
        return Vectors.dot(vx, vy, x, y);
    }

    /** Applies an impulse to body B at a contact point, and its opposite to body A. */
    private void applyToBodies(int i, int a, int b, float px, float py) {
        bodies.velX[a] -= bodies.inverseMass[a] * px;
        bodies.velY[a] -= bodies.inverseMass[a] * py;
        bodies.angularVelocity[a] -= bodies.inverseInertia[a] * Vectors.cross(anchorAX[i], anchorAY[i], px, py);
        bodies.velX[b] += bodies.inverseMass[b] * px;
        bodies.velY[b] += bodies.inverseMass[b] * py;
        bodies.angularVelocity[b] += bodies.inverseInertia[b] * Vectors.cross(anchorBX[i], anchorBY[i], px, py);
    }

    /** Replaces all arrays. Their contents are only needed within a step, so nothing is copied. */
    private void allocate(int capacity) {
        bodyA = new int[capacity];
        bodyB = new int[capacity];
        firstPoint = new int[capacity + 1];
        normalX = new float[capacity];
        normalY = new float[capacity];
        friction = new float[capacity];
        source = new int[2 * capacity];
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
