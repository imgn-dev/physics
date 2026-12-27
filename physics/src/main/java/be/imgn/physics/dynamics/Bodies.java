package be.imgn.physics.dynamics;

import be.imgn.physics.math.Vectors;
import java.util.Arrays;

/** The state of all bodies, indexed by slot. */
@SuppressWarnings("checkstyle:VisibilityModifier")
final class Bodies {

    static final int NO_SHAPE = -1;

    private static final float SINE_CUBIC = 1f / 6f;

    final HandlePool handles;

    boolean[] dynamic;

    /**
     * Whether contacts of the body need attention in the next step. For a dynamic body, this means that it is awake.
     * For a static one, that it was created, moved or changed since the last step.
     */
    boolean[] active;

    /** How long the body has been almost motionless, in seconds. */
    float[] restTime;

    /** The position of the origin. Follows from the centre of mass and rotation, which are the actual state. */
    float[] posX;

    float[] posY;
    float[] cos;
    float[] sin;
    float[] centerX;
    float[] centerY;
    /** The velocity of the centre of mass. */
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

    float[] forceX;
    float[] forceY;
    float[] torque;

    /** The centre of mass in local coordinates. */
    float[] localCenterX;

    float[] localCenterY;
    /** Zero for static bodies, which behave as if they were infinitely heavy. */
    float[] inverseMass;

    float[] inverseInertia;

    /** The head of the list of shapes, or {@link #NO_SHAPE}. */
    int[] firstShape;

    /** The head of the list of joints, or {@link Joints#NO_JOINT}. */
    int[] firstJoint;

    Bodies(int capacity) {
        handles = new HandlePool("body", capacity);
        dynamic = new boolean[capacity];
        active = new boolean[capacity];
        restTime = new float[capacity];
        posX = new float[capacity];
        posY = new float[capacity];
        cos = new float[capacity];
        sin = new float[capacity];
        centerX = new float[capacity];
        centerY = new float[capacity];
        velX = new float[capacity];
        velY = new float[capacity];
        angularVelocity = new float[capacity];
        deltaX = new float[capacity];
        deltaY = new float[capacity];
        deltaCos = new float[capacity];
        deltaSin = new float[capacity];
        forceX = new float[capacity];
        forceY = new float[capacity];
        torque = new float[capacity];
        localCenterX = new float[capacity];
        localCenterY = new float[capacity];
        inverseMass = new float[capacity];
        inverseInertia = new float[capacity];
        firstShape = new int[capacity];
        firstJoint = new int[capacity];
    }

    int create(BodyDef def) {
        int handle = handles.acquire();
        int body = HandlePool.slotUnchecked(handle);
        if (body >= posX.length) {
            grow(2 * posX.length);
        }
        boolean isDynamic = def.type() == BodyType.DYNAMIC;
        dynamic[body] = isDynamic;
        velX[body] = isDynamic ? def.velocityX() : 0f;
        velY[body] = isDynamic ? def.velocityY() : 0f;
        angularVelocity[body] = isDynamic ? def.angularVelocity() : 0f;
        deltaX[body] = 0f;
        deltaY[body] = 0f;
        deltaCos[body] = 1f;
        deltaSin[body] = 0f;
        forceX[body] = 0f;
        forceY[body] = 0f;
        torque[body] = 0f;
        localCenterX[body] = 0f;
        localCenterY[body] = 0f;
        firstShape[body] = NO_SHAPE;
        firstJoint[body] = Joints.NO_JOINT;
        wake(body);
        setTransform(body, def.x(), def.y(), def.angle());
        return handle;
    }

    boolean isAwake(int body) {
        return active[body] && dynamic[body] && handles.isUsed(body);
    }

    boolean isAsleep(int body) {
        return !active[body] && dynamic[body] && handles.isUsed(body);
    }

    void wake(int body) {
        active[body] = true;
        restTime[body] = 0f;
    }

    /** Unlike {@link #wake}, leaves static bodies and the rest time of bodies that are awake alone. */
    void wakeIfAsleep(int body) {
        if (isAsleep(body)) {
            wake(body);
        }
    }

    void sleep(int body) {
        active[body] = false;
        velX[body] = 0f;
        velY[body] = 0f;
        angularVelocity[body] = 0f;
    }

    void setTransform(int body, float x, float y, float angle) {
        posX[body] = x;
        posY[body] = y;
        cos[body] = (float) Math.cos(angle);
        sin[body] = (float) Math.sin(angle);
        updateCenter(body);
    }

    /** Changes the centre of mass without moving the body, so the velocity at the new centre can differ. */
    void setLocalCenter(int body, float x, float y) {
        float oldX = centerX[body];
        float oldY = centerY[body];
        localCenterX[body] = x;
        localCenterY[body] = y;
        updateCenter(body);
        velX[body] -= angularVelocity[body] * (centerY[body] - oldY);
        velY[body] += angularVelocity[body] * (centerX[body] - oldX);
    }

    void applyForce(int body, float fx, float fy, float px, float py) {
        if (dynamic[body]) {
            forceX[body] += fx;
            forceY[body] += fy;
            torque[body] += Vectors.cross(px - centerX[body], py - centerY[body], fx, fy);
        }
    }

    void applyImpulse(int body, float ix, float iy, float px, float py) {
        velX[body] += inverseMass[body] * ix;
        velY[body] += inverseMass[body] * iy;
        angularVelocity[body] += inverseInertia[body] * Vectors.cross(px - centerX[body], py - centerY[body], ix, iy);
    }

    /** The first half of semi-implicit Euler: accelerates bodies. */
    void integrateVelocities(float h, float gravityX, float gravityY) {
        for (int i = 0; i < handles.slotEnd(); i++) {
            if (isAwake(i)) {
                velX[i] += h * (gravityX + inverseMass[i] * forceX[i]);
                velY[i] += h * (gravityY + inverseMass[i] * forceY[i]);
                angularVelocity[i] += h * inverseInertia[i] * torque[i];
            }
        }
    }

    /** The second half of semi-implicit Euler: moves bodies with their new velocity. */
    void integratePositions(float h) {
        for (int i = 0; i < handles.slotEnd(); i++) {
            if (isAwake(i)) {
                deltaX[i] += h * velX[i];
                deltaY[i] += h * velY[i];

                // The Taylor series of sine and cosine up to the third order. The error is negligible for the small
                // angles in a substep, and normalising the result keeps it a rotation for any angle.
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
    }

    /** Adds the movement during the step to the positions, and clears the forces. */
    void finishStep() {
        for (int i = 0; i < handles.slotEnd(); i++) {
            if (isAwake(i)) {
                float newCos = Vectors.rotateX(deltaCos[i], deltaSin[i], cos[i], sin[i]);
                float newSin = Vectors.rotateY(deltaCos[i], deltaSin[i], cos[i], sin[i]);
                float length = Vectors.length(newCos, newSin);
                cos[i] = newCos / length;
                sin[i] = newSin / length;
                centerX[i] += deltaX[i];
                centerY[i] += deltaY[i];
                posX[i] = centerX[i] - Vectors.rotateX(cos[i], sin[i], localCenterX[i], localCenterY[i]);
                posY[i] = centerY[i] - Vectors.rotateY(cos[i], sin[i], localCenterX[i], localCenterY[i]);
                deltaX[i] = 0f;
                deltaY[i] = 0f;
                deltaCos[i] = 1f;
                deltaSin[i] = 0f;
                forceX[i] = 0f;
                forceY[i] = 0f;
                torque[i] = 0f;
            } else {
                active[i] = false;
            }
        }
    }

    private void updateCenter(int body) {
        centerX[body] = posX[body] + Vectors.rotateX(cos[body], sin[body], localCenterX[body], localCenterY[body]);
        centerY[body] = posY[body] + Vectors.rotateY(cos[body], sin[body], localCenterX[body], localCenterY[body]);
    }

    private void grow(int capacity) {
        dynamic = Arrays.copyOf(dynamic, capacity);
        active = Arrays.copyOf(active, capacity);
        restTime = Arrays.copyOf(restTime, capacity);
        posX = Arrays.copyOf(posX, capacity);
        posY = Arrays.copyOf(posY, capacity);
        cos = Arrays.copyOf(cos, capacity);
        sin = Arrays.copyOf(sin, capacity);
        centerX = Arrays.copyOf(centerX, capacity);
        centerY = Arrays.copyOf(centerY, capacity);
        velX = Arrays.copyOf(velX, capacity);
        velY = Arrays.copyOf(velY, capacity);
        angularVelocity = Arrays.copyOf(angularVelocity, capacity);
        deltaX = Arrays.copyOf(deltaX, capacity);
        deltaY = Arrays.copyOf(deltaY, capacity);
        deltaCos = Arrays.copyOf(deltaCos, capacity);
        deltaSin = Arrays.copyOf(deltaSin, capacity);
        forceX = Arrays.copyOf(forceX, capacity);
        forceY = Arrays.copyOf(forceY, capacity);
        torque = Arrays.copyOf(torque, capacity);
        localCenterX = Arrays.copyOf(localCenterX, capacity);
        localCenterY = Arrays.copyOf(localCenterY, capacity);
        inverseMass = Arrays.copyOf(inverseMass, capacity);
        inverseInertia = Arrays.copyOf(inverseInertia, capacity);
        firstShape = Arrays.copyOf(firstShape, capacity);
        firstJoint = Arrays.copyOf(firstJoint, capacity);
    }
}
