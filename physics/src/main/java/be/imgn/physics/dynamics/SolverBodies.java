package be.imgn.physics.dynamics;

import be.imgn.physics.math.Vectors;

/**
 * What the solver needs to know about the awake bodies during a step, in the order of the {@link Schedule}.
 *
 * <p>Bodies that are solved together are next to each other here, wherever they are in {@link Bodies}. That makes good
 * use of the cache, and matters even more with several threads, which slow each other down when they write to the same
 * cache line.
 *
 * <p>Position 0 stands for all static bodies: it has no velocity and an infinite mass, and must not be written to.
 */
@SuppressWarnings("checkstyle:VisibilityModifier")
final class SolverBodies {

    /** The position of all static bodies. */
    static final int STATIC = 0;

    /** The third-order coefficient of the Taylor series of the sine. */
    private static final float SINE_CUBIC = 1f / 6f;

    float[] velX;
    float[] velY;
    float[] angularVelocity;

    /**
     * The movement of the centre of mass and the rotation since the start of the step. Accumulating these small numbers
     * separately loses less precision than updating the position in every substep.
     */
    float[] deltaX;

    float[] deltaY;
    float[] deltaCos;
    float[] deltaSin;

    float[] inverseMass;
    float[] inverseInertia;

    private float[] accelerationX;
    private float[] accelerationY;
    private float[] angularAcceleration;

    private final Bodies bodies;

    SolverBodies(Bodies bodies, int capacity) {
        this.bodies = bodies;
        allocate(capacity);
    }

    /** Makes room for a number of positions, including the static one. */
    void reserve(int count) {
        if (count > velX.length) {
            allocate(Math.max(count, 2 * velX.length));
        }
    }

    /** Collects a range of bodies at the start of a step. */
    void load(int[] list, int from, int to, float gravityX, float gravityY) {
        for (int i = from; i < to; i++) {
            int body = list[i];
            velX[i] = bodies.velX[body];
            velY[i] = bodies.velY[body];
            angularVelocity[i] = bodies.angularVelocity[body];
            deltaX[i] = 0f;
            deltaY[i] = 0f;
            deltaCos[i] = 1f;
            deltaSin[i] = 0f;
            inverseMass[i] = bodies.inverseMass[body];
            inverseInertia[i] = bodies.inverseInertia[body];
            accelerationX[i] = gravityX + bodies.inverseMass[body] * bodies.forceX[body];
            accelerationY[i] = gravityY + bodies.inverseMass[body] * bodies.forceY[body];
            angularAcceleration[i] = bodies.inverseInertia[body] * bodies.torque[body];
        }
    }

    /** The first half of semi-implicit Euler: applies gravity and forces. */
    void integrateVelocities(int from, int to, float h) {
        for (int i = from; i < to; i++) {
            velX[i] += h * accelerationX[i];
            velY[i] += h * accelerationY[i];
            angularVelocity[i] += h * angularAcceleration[i];
        }
    }

    /** The second half of semi-implicit Euler: moves bodies with their new velocity. */
    void integratePositions(int from, int to, float h) {
        for (int i = from; i < to; i++) {
            deltaX[i] += h * velX[i];
            deltaY[i] += h * velY[i];

            // The Taylor series of sine and cosine up to the third order. The error is negligible for the small angles
            // in a substep, and normalising the result keeps it a rotation for any angle.
            float angle = h * angularVelocity[i];
            float c = 1f - angle * angle / 2;
            float s = angle - angle * angle * angle * SINE_CUBIC;
            float newCos = deltaCos[i] * c - deltaSin[i] * s;
            float newSin = deltaSin[i] * c + deltaCos[i] * s;
            float length = Vectors.length(newCos, newSin);
            deltaCos[i] = newCos / length;
            deltaSin[i] = newSin / length;
        }
    }

    /** Hands the new velocities and the movement of a range of bodies back at the end of a step. */
    void store(int[] list, int from, int to) {
        for (int i = from; i < to; i++) {
            bodies.finishStep(
                    list[i], velX[i], velY[i], angularVelocity[i], deltaX[i], deltaY[i], deltaCos[i], deltaSin[i]);
        }
    }

    private void allocate(int capacity) {
        velX = new float[capacity];
        velY = new float[capacity];
        angularVelocity = new float[capacity];
        deltaX = new float[capacity];
        deltaY = new float[capacity];
        deltaCos = new float[capacity];
        deltaSin = new float[capacity];
        inverseMass = new float[capacity];
        inverseInertia = new float[capacity];
        accelerationX = new float[capacity];
        accelerationY = new float[capacity];
        angularAcceleration = new float[capacity];
        deltaCos[STATIC] = 1f;
    }
}
