package be.imgn.physics.dynamics;

import be.imgn.physics.math.Vectors;
import java.util.Arrays;

/**
 * Keeps bodies from passing through each other, by applying impulses at one contact point after another.
 *
 * <p>Penetration is corrected with soft constraints: each contact acts as a stiff, strongly damped spring. The solver
 * runs twice in each substep. The first pass adds velocity to push bodies apart, and the bodies move. The second pass
 * solves again without the push, which takes out the velocity that the first one added. Position correction therefore
 * leaves no visible energy behind.
 */
final class ContactSolver {

    /** The stiffness of contacts: the frequency of the spring, in hertz. */
    private static final float CONTACT_HERTZ = 30f;

    /** The spring frequency is at most this fraction of the substep frequency; anything stiffer would be unstable. */
    private static final float MAX_HERTZ_FRACTION = 0.25f;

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

    /** The velocity along the normal before the step, negative when approaching. */
    private float[] initialSpeed;

    private float[] restitution;

    /** The accumulated impulse of the current substep. It is the total that must not pull, not each addition. */
    private float[] impulse;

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
        normalX = new float[capacity];
        normalY = new float[capacity];
        anchorAX = new float[capacity];
        anchorAY = new float[capacity];
        anchorBX = new float[capacity];
        anchorBY = new float[capacity];
        baseSeparation = new float[capacity];
        normalMass = new float[capacity];
        initialSpeed = new float[capacity];
        restitution = new float[capacity];
        impulse = new float[capacity];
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
            for (int i = 0; i < contacts.pointCount[contact]; i++) {
                preparePoint(contact, 2 * contact + i);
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

            float speed = normalSpeed(i, a, b);
            float change = -normalMass[i] * pointMassScale * (speed + bias) - pointImpulseScale * impulse[i];
            applyImpulse(i, a, b, nx, ny, change);
        }
    }

    /** Forgets the impulses of the previous substep. */
    void startSubstep() {
        Arrays.fill(impulse, 0, count, 0f);
    }

    /** Makes points that hit something in this step bounce, after all pushing is done. */
    void applyRestitution() {
        for (int i = 0; i < count; i++) {
            if (restitution[i] > 0f && initialSpeed[i] < -RESTITUTION_THRESHOLD && maxImpulse[i] > 0f) {
                int a = bodyA[i];
                int b = bodyB[i];
                float speed = normalSpeed(i, a, b);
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

    private void preparePoint(int contact, int point) {
        int slotA = HandlePool.slotUnchecked(contacts.shapeA[contact]);
        int slotB = HandlePool.slotUnchecked(contacts.shapeB[contact]);
        int a = shapes.body[slotA];
        int b = shapes.body[slotB];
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
        normalX[i] = nx;
        normalY[i] = ny;
        anchorAX[i] = ax;
        anchorAY[i] = ay;
        anchorBX[i] = bx;
        anchorBY[i] = by;
        baseSeparation[i] = contacts.separation[point] - Vectors.dot(bx - ax, by - ay, nx, ny);

        float leverA = Vectors.cross(ax, ay, nx, ny);
        float leverB = Vectors.cross(bx, by, nx, ny);
        float inverse = bodies.inverseMass[a]
                + bodies.inverseMass[b]
                + bodies.inverseInertia[a] * leverA * leverA
                + bodies.inverseInertia[b] * leverB * leverB;
        // At least one body is dynamic, so this is only zero if its mass is too large for a float.
        normalMass[i] = inverse > 0f ? 1f / inverse : 0f;
        restitution[i] = Math.max(shapes.restitution[slotA], shapes.restitution[slotB]);
        initialSpeed[i] = normalSpeed(i, a, b);
        impulse[i] = 0f;
        maxImpulse[i] = 0f;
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

    /** The speed at which the bodies move apart at a contact point, along the normal. */
    private float normalSpeed(int i, int a, int b) {
        float wa = bodies.angularVelocity[a];
        float wb = bodies.angularVelocity[b];
        float vx = bodies.velX[b] - wb * anchorBY[i] - (bodies.velX[a] - wa * anchorAY[i]);
        float vy = bodies.velY[b] + wb * anchorBX[i] - (bodies.velY[a] + wa * anchorAX[i]);
        return Vectors.dot(vx, vy, normalX[i], normalY[i]);
    }

    /** Changes the impulse of a point, without letting its total pull the bodies together. */
    private void applyImpulse(int i, int a, int b, float nx, float ny, float change) {
        float total = Math.max(impulse[i] + change, 0f);
        float applied = total - impulse[i];
        impulse[i] = total;
        maxImpulse[i] = Math.max(maxImpulse[i], total);
        float px = applied * nx;
        float py = applied * ny;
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
        normalX = new float[capacity];
        normalY = new float[capacity];
        anchorAX = new float[capacity];
        anchorAY = new float[capacity];
        anchorBX = new float[capacity];
        anchorBY = new float[capacity];
        baseSeparation = new float[capacity];
        normalMass = new float[capacity];
        initialSpeed = new float[capacity];
        restitution = new float[capacity];
        impulse = new float[capacity];
        maxImpulse = new float[capacity];
    }
}
