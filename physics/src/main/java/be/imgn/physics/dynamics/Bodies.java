package be.imgn.physics.dynamics;

import be.imgn.physics.math.Vectors;
import java.util.Arrays;

/** The state of all bodies, indexed by slot. */
@SuppressWarnings("checkstyle:VisibilityModifier")
final class Bodies {

    static final int NO_SHAPE = -1;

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

    /** Applies the new velocity of a body and its movement during a step, and clears its forces. */
    @SuppressWarnings("checkstyle:ParameterNumber")
    void finishStep(
            int body,
            float newVelX,
            float newVelY,
            float newAngularVelocity,
            float deltaX,
            float deltaY,
            float deltaCos,
            float deltaSin) {
        velX[body] = newVelX;
        velY[body] = newVelY;
        angularVelocity[body] = newAngularVelocity;
        float newCos = Vectors.rotateX(deltaCos, deltaSin, cos[body], sin[body]);
        float newSin = Vectors.rotateY(deltaCos, deltaSin, cos[body], sin[body]);
        float length = Vectors.length(newCos, newSin);
        cos[body] = newCos / length;
        sin[body] = newSin / length;
        centerX[body] += deltaX;
        centerY[body] += deltaY;
        posX[body] = centerX[body] - Vectors.rotateX(cos[body], sin[body], localCenterX[body], localCenterY[body]);
        posY[body] = centerY[body] - Vectors.rotateY(cos[body], sin[body], localCenterX[body], localCenterY[body]);
        forceX[body] = 0f;
        forceY[body] = 0f;
        torque[body] = 0f;
    }

    /** Marks that the changes to all static bodies have been dealt with. */
    void settleStatic() {
        for (int i = 0; i < handles.slotEnd(); i++) {
            if (!dynamic[i]) {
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
