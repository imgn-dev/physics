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

    /** The number of contact points; all arrays below have one element per point. */
    private int count;

    private int[] bodyA;
    private int[] bodyB;
    /** The index of the point in {@link Contacts}. */
    private int[] source;

    private float[] normalX;
    private float[] normalY;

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
    private float[] friction;

    /** The velocity along the normal before the step, negative when approaching. */
    private float[] initialSpeed;

    private float[] restitution;

    /** The accumulated impulse along the normal. It is the total that must not pull, not each addition. */
    private float[] impulse;

    /** The accumulated friction, along the normal turned by 90 degrees counter-clockwise. */
    private float[] tangentImpulse;

    private float[] maxImpulse;

    /** The coefficients of the spring, for the current substep size. */
    private float biasRate;

    private float massScale;
    private float impulseScale;

    ContactSolver(Bodies bodies, Shapes shapes, Contacts contacts, int capacity) {
        this.bodies = bodies;
        this.shapes = shapes;
        this.contacts = contacts;
        bodyA = new int[capacity];
        bodyB = new int[capacity];
        source = new int[capacity];
        normalX = new float[capacity];
        normalY = new float[capacity];
        anchorAX = new float[capacity];
        anchorAY = new float[capacity];
        anchorBX = new float[capacity];
        anchorBY = new float[capacity];
        baseSeparation = new float[capacity];
        normalMass = new float[capacity];
        tangentMass = new float[capacity];
        friction = new float[capacity];
        initialSpeed = new float[capacity];
        restitution = new float[capacity];
        impulse = new float[capacity];
        tangentImpulse = new float[capacity];
        maxImpulse = new float[capacity];
    }

    /** Collects the contact points at the start of a step that has substeps of h seconds. */
    void prepare(float h) {
        computeSoftness(h);
        if (2 * contacts.count > bodyA.length) {
            grow(Math.max(2 * contacts.count, 2 * bodyA.length));
        }
        count = 0;
        for (int contact = 0; contact < contacts.count; contact++) {
            int a = shapes.body[HandlePool.slotUnchecked(contacts.shapeA[contact])];
            int b = shapes.body[HandlePool.slotUnchecked(contacts.shapeB[contact])];
            if (bodies.isAwake(a) || bodies.isAwake(b)) {
                for (int i = 0; i < contacts.pointCount[contact]; i++) {
                    preparePoint(contact, 2 * contact + i, a, b);
                }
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
        for (int i = 0; i < count; i++) {
            int a = bodyA[i];
            int b = bodyB[i];
            float nx = normalX[i];
            float ny = normalY[i];

            // Friction goes first, so that the normal impulse has the last word: penetration is worse than sliding.
            solveFriction(i, a, b);

            float separation = currentSeparation(i, a, b);
            float bias = 0f;
            float pointMassScale = 1f;
            float pointImpulseScale = 0f;
            if (separation > 0f) {
                // Not touching yet: allow exactly the speed that closes the gap in this substep.
                bias = separation * inverseH;
            } else if (push) {
                bias = Math.max(biasRate * separation, -MAX_PUSH_SPEED);
                pointMassScale = massScale;
                pointImpulseScale = impulseScale;
            }

            float speed = relativeSpeed(i, a, b, normalX[i], normalY[i]);
            float change = -normalMass[i] * pointMassScale * (speed + bias) - pointImpulseScale * impulse[i];
            applyImpulse(i, a, b, nx, ny, change);
        }
    }

    /** Applies the accumulated impulses again, at the start of a substep. */
    void warmStart() {
        for (int i = 0; i < count; i++) {
            float nx = normalX[i];
            float ny = normalY[i];
            float px = impulse[i] * nx - tangentImpulse[i] * ny;
            float py = impulse[i] * ny + tangentImpulse[i] * nx;
            applyToBodies(i, bodyA[i], bodyB[i], px, py);
        }
    }

    /** Keeps the impulses for the next step. */
    void storeImpulses() {
        for (int i = 0; i < count; i++) {
            contacts.normalImpulse[source[i]] = impulse[i];
            contacts.tangentImpulse[source[i]] = tangentImpulse[i];
        }
    }

    /** Makes points that hit something in this step bounce, after all pushing is done. */
    void applyRestitution() {
        for (int i = 0; i < count; i++) {
            if (restitution[i] > 0f && initialSpeed[i] < -RESTITUTION_THRESHOLD && maxImpulse[i] > 0f) {
                int a = bodyA[i];
                int b = bodyB[i];
                float speed = relativeSpeed(i, a, b, normalX[i], normalY[i]);
                float change = -normalMass[i] * (speed + restitution[i] * initialSpeed[i]);
                applyImpulse(i, a, b, normalX[i], normalY[i], change);
            }
        }
    }

    /**
     * Derives the spring coefficients from integrating a damped spring with implicit Euler, which is stable for any
     * stiffness. Expressing them in hertz makes contacts behave the same for any mass.
     */
    private void computeSoftness(float h) {
        float hertz = Math.min(CONTACT_HERTZ, MAX_HERTZ_FRACTION / h);
        float omega = 2f * (float) Math.PI * hertz;
        float a1 = 2f * DAMPING_RATIO + h * omega;
        float a2 = h * omega * a1;
        float a3 = 1f / (1f + a2);
        biasRate = omega / a1;
        massScale = a2 * a3;
        impulseScale = a3;
    }

    private void preparePoint(int contact, int point, int a, int b) {
        int slotA = HandlePool.slotUnchecked(contacts.shapeA[contact]);
        int slotB = HandlePool.slotUnchecked(contacts.shapeB[contact]);
        float nx = contacts.normalX[contact];
        float ny = contacts.normalY[contact];
        // Subtracting nearby positions first keeps the anchors precise far from the world's origin.
        float ax = contacts.pointX[point] - (bodies.centerX[a] - bodies.posX[a]);
        float ay = contacts.pointY[point] - (bodies.centerY[a] - bodies.posY[a]);
        float bx = ax + (bodies.centerX[a] - bodies.centerX[b]);
        float by = ay + (bodies.centerY[a] - bodies.centerY[b]);

        int i = count;
        count++;
        bodyA[i] = a;
        bodyB[i] = b;
        source[i] = point;
        normalX[i] = nx;
        normalY[i] = ny;
        anchorAX[i] = ax;
        anchorAY[i] = ay;
        anchorBX[i] = bx;
        anchorBY[i] = by;
        baseSeparation[i] = contacts.separation[point] - Vectors.dot(bx - ax, by - ay, nx, ny);

        normalMass[i] = effectiveMass(i, a, b, nx, ny);
        tangentMass[i] = effectiveMass(i, a, b, -ny, nx);
        // The product can overflow, but its root always fits.
        friction[i] = (float) Math.sqrt((double) shapes.friction[slotA] * shapes.friction[slotB]);
        restitution[i] = Math.max(shapes.restitution[slotA], shapes.restitution[slotB]);
        initialSpeed[i] = relativeSpeed(i, a, b, nx, ny);
        impulse[i] = contacts.normalImpulse[point];
        tangentImpulse[i] = contacts.tangentImpulse[point];
        maxImpulse[i] = 0f;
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

    /** The separation after the movement since the start of the step. The normal is taken as constant. */
    private float currentSeparation(int i, int a, int b) {
        float ax = Vectors.rotateX(bodies.deltaCos[a], bodies.deltaSin[a], anchorAX[i], anchorAY[i]);
        float ay = Vectors.rotateY(bodies.deltaCos[a], bodies.deltaSin[a], anchorAX[i], anchorAY[i]);
        float bx = Vectors.rotateX(bodies.deltaCos[b], bodies.deltaSin[b], anchorBX[i], anchorBY[i]);
        float by = Vectors.rotateY(bodies.deltaCos[b], bodies.deltaSin[b], anchorBX[i], anchorBY[i]);
        float dx = bodies.deltaX[b] - bodies.deltaX[a] + (bx - ax);
        float dy = bodies.deltaY[b] - bodies.deltaY[a] + (by - ay);
        return baseSeparation[i] + Vectors.dot(dx, dy, normalX[i], normalY[i]);
    }

    /** The speed of body B relative to body A at a contact point, in a direction given by a unit vector. */
    private float relativeSpeed(int i, int a, int b, float x, float y) {
        float wa = bodies.angularVelocity[a];
        float wb = bodies.angularVelocity[b];
        float vx = bodies.velX[b] - wb * anchorBY[i] - (bodies.velX[a] - wa * anchorAY[i]);
        float vy = bodies.velY[b] + wb * anchorBX[i] - (bodies.velY[a] + wa * anchorAX[i]);
        return Vectors.dot(vx, vy, x, y);
    }

    /** Changes the impulse of a point, without letting its total pull the bodies together. */
    private void applyImpulse(int i, int a, int b, float nx, float ny, float change) {
        float total = Math.max(impulse[i] + change, 0f);
        float applied = total - impulse[i];
        impulse[i] = total;
        maxImpulse[i] = Math.max(maxImpulse[i], total);
        applyToBodies(i, a, b, applied * nx, applied * ny);
    }

    /** Stops sliding, as far as the current normal impulse allows by Coulomb's law. */
    private void solveFriction(int i, int a, int b) {
        float tx = -normalY[i];
        float ty = normalX[i];
        float change = -tangentMass[i] * relativeSpeed(i, a, b, tx, ty);
        float limit = friction[i] * impulse[i];
        float total = Math.max(-limit, Math.min(tangentImpulse[i] + change, limit));
        float applied = total - tangentImpulse[i];
        tangentImpulse[i] = total;
        applyToBodies(i, a, b, applied * tx, applied * ty);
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
    private void grow(int capacity) {
        bodyA = new int[capacity];
        bodyB = new int[capacity];
        source = new int[capacity];
        normalX = new float[capacity];
        normalY = new float[capacity];
        anchorAX = new float[capacity];
        anchorAY = new float[capacity];
        anchorBX = new float[capacity];
        anchorBY = new float[capacity];
        baseSeparation = new float[capacity];
        normalMass = new float[capacity];
        tangentMass = new float[capacity];
        friction = new float[capacity];
        initialSpeed = new float[capacity];
        restitution = new float[capacity];
        impulse = new float[capacity];
        tangentImpulse = new float[capacity];
        maxImpulse = new float[capacity];
    }
}
