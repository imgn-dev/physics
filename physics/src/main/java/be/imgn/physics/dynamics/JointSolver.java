package be.imgn.physics.dynamics;

import be.imgn.physics.math.Vectors;

/**
 * Holds bodies together at their joints. Works like {@link ContactSolver}: soft constraints, solved with and then
 * without a push towards the right position. Unlike contacts, joints can both push and pull, and their anchors turn
 * along with the bodies in every substep, because a joint can make a body swing around quickly.
 */
final class JointSolver {

    private static final float JOINT_HERTZ = 60f;
    private static final float MAX_HERTZ_FRACTION = 0.25f;
    private static final float DAMPING_RATIO = 2f;

    /** Below this distance, in metres, the direction of a distance joint is mostly rounding error. */
    private static final float MIN_DISTANCE = 0.0001f;

    private final Bodies bodies;
    private final Joints joints;
    private final Softness softness = new Softness();

    /** The joints that need solving in this step. The arrays below have one element for each of them. */
    private int[] active;

    private int count;

    /** The anchors relative to each centre of mass, at the start of the step. */
    private float[] anchorAX;

    private float[] anchorAY;
    private float[] anchorBX;
    private float[] anchorBY;

    /** The vector from the centre of mass of A to that of B, at the start of the step. */
    private float[] centersX;

    private float[] centersY;

    /** The anchors of the joint at hand relative to each centre of mass, and the vector from anchor A to B. */
    private float ax;

    private float ay;
    private float bx;
    private float by;
    private float dx;
    private float dy;

    JointSolver(Bodies bodies, Joints joints, int capacity) {
        this.bodies = bodies;
        this.joints = joints;
        allocate(capacity);
    }

    void prepare(float h) {
        softness.set(Math.min(JOINT_HERTZ, MAX_HERTZ_FRACTION / h), DAMPING_RATIO, h);
        int end = joints.handles.slotEnd();
        if (end > active.length) {
            allocate(Math.max(end, 2 * active.length));
        }
        count = 0;
        for (int joint = 0; joint < end; joint++) {
            if (!joints.handles.isUsed(joint)) {
                continue;
            }
            int a = joints.bodyA[joint];
            int b = joints.bodyB[joint];
            if (bodies.isAwake(a) || bodies.isAwake(b)) {
                int i = count;
                count++;
                active[i] = joint;
                float x = joints.localAX[joint] - bodies.localCenterX[a];
                float y = joints.localAY[joint] - bodies.localCenterY[a];
                anchorAX[i] = Vectors.rotateX(bodies.cos[a], bodies.sin[a], x, y);
                anchorAY[i] = Vectors.rotateY(bodies.cos[a], bodies.sin[a], x, y);
                x = joints.localBX[joint] - bodies.localCenterX[b];
                y = joints.localBY[joint] - bodies.localCenterY[b];
                anchorBX[i] = Vectors.rotateX(bodies.cos[b], bodies.sin[b], x, y);
                anchorBY[i] = Vectors.rotateY(bodies.cos[b], bodies.sin[b], x, y);
                centersX[i] = bodies.centerX[b] - bodies.centerX[a];
                centersY[i] = bodies.centerY[b] - bodies.centerY[a];
            }
        }
    }

    /** Applies the accumulated impulses again, at the start of a substep. */
    void warmStart() {
        for (int i = 0; i < count; i++) {
            int joint = active[i];
            loadAnchors(i, joints.bodyA[joint], joints.bodyB[joint]);
            float px = joints.impulseX[joint];
            float py = joints.impulseY[joint];
            if (!joints.revolute[joint]) {
                normalizeAxis();
                py = px * dy;
                px = px * dx;
            }
            apply(joint, px, py);
        }
    }

    /**
     * Applies impulses to all joints once.
     *
     * @param push whether to correct position errors, or only relative velocity
     */
    void solve(boolean push) {
        for (int i = 0; i < count; i++) {
            int joint = active[i];
            loadAnchors(i, joints.bodyA[joint], joints.bodyB[joint]);
            if (joints.revolute[joint]) {
                solveRevolute(joint, push);
            } else {
                solveDistance(joint, push);
            }
        }
    }

    private void solveRevolute(int joint, boolean push) {
        int a = joints.bodyA[joint];
        int b = joints.bodyB[joint];
        float biasRate = push ? softness.biasRate() : 0f;
        float massScale = push ? softness.massScale() : 1f;
        float impulseScale = push ? softness.impulseScale() : 0f;
        float errorX = relativeVelocityX(a, b) + biasRate * dx;
        float errorY = relativeVelocityY(a, b) + biasRate * dy;

        // The matrix K maps an impulse at the joint to the change in relative velocity. Both directions are solved
        // together, because an impulse along one also changes the velocity along the other through rotation.
        float mass = bodies.inverseMass[a] + bodies.inverseMass[b];
        float inertiaA = bodies.inverseInertia[a];
        float inertiaB = bodies.inverseInertia[b];
        float k11 = mass + inertiaA * ay * ay + inertiaB * by * by;
        float k12 = -inertiaA * ax * ay - inertiaB * bx * by;
        float k22 = mass + inertiaA * ax * ax + inertiaB * bx * bx;
        float determinant = k11 * k22 - k12 * k12;
        float inverse = determinant > 0f ? 1f / determinant : 0f;
        float solutionX = inverse * (k22 * errorX - k12 * errorY);
        float solutionY = inverse * (k11 * errorY - k12 * errorX);

        float px = -massScale * solutionX - impulseScale * joints.impulseX[joint];
        float py = -massScale * solutionY - impulseScale * joints.impulseY[joint];
        joints.impulseX[joint] += px;
        joints.impulseY[joint] += py;
        apply(joint, px, py);
    }

    private void solveDistance(int joint, boolean push) {
        int a = joints.bodyA[joint];
        int b = joints.bodyB[joint];
        float error = normalizeAxis() - joints.length[joint];
        float biasRate = push ? softness.biasRate() : 0f;
        float massScale = push ? softness.massScale() : 1f;
        float impulseScale = push ? softness.impulseScale() : 0f;

        float leverA = Vectors.cross(ax, ay, dx, dy);
        float leverB = Vectors.cross(bx, by, dx, dy);
        float inverse = bodies.inverseMass[a]
                + bodies.inverseMass[b]
                + bodies.inverseInertia[a] * leverA * leverA
                + bodies.inverseInertia[b] * leverB * leverB;
        float mass = inverse > 0f ? 1f / inverse : 0f;
        float speed = Vectors.dot(relativeVelocityX(a, b), relativeVelocityY(a, b), dx, dy);
        float impulse = -mass * massScale * (speed + biasRate * error) - impulseScale * joints.impulseX[joint];
        joints.impulseX[joint] += impulse;
        apply(joint, impulse * dx, impulse * dy);
    }

    /** Computes where the anchors are after the movement since the start of the step. */
    private void loadAnchors(int i, int a, int b) {
        ax = Vectors.rotateX(bodies.deltaCos[a], bodies.deltaSin[a], anchorAX[i], anchorAY[i]);
        ay = Vectors.rotateY(bodies.deltaCos[a], bodies.deltaSin[a], anchorAX[i], anchorAY[i]);
        bx = Vectors.rotateX(bodies.deltaCos[b], bodies.deltaSin[b], anchorBX[i], anchorBY[i]);
        by = Vectors.rotateY(bodies.deltaCos[b], bodies.deltaSin[b], anchorBX[i], anchorBY[i]);
        dx = centersX[i] + (bodies.deltaX[b] - bodies.deltaX[a]) + (bx - ax);
        dy = centersY[i] + (bodies.deltaY[b] - bodies.deltaY[a]) + (by - ay);
    }

    /** Turns the vector between the anchors into a unit vector, and returns its original length. */
    private float normalizeAxis() {
        float length = Vectors.length(dx, dy);
        if (length < MIN_DISTANCE) {
            // Any direction will do to push the anchors apart again.
            dx = 1f;
            dy = 0f;
        } else {
            dx /= length;
            dy /= length;
        }
        return length;
    }

    private float relativeVelocityX(int a, int b) {
        return bodies.velX[b] - bodies.angularVelocity[b] * by - (bodies.velX[a] - bodies.angularVelocity[a] * ay);
    }

    private float relativeVelocityY(int a, int b) {
        return bodies.velY[b] + bodies.angularVelocity[b] * bx - (bodies.velY[a] + bodies.angularVelocity[a] * ax);
    }

    /** Applies an impulse to body B at its anchor, and the opposite to body A. */
    private void apply(int joint, float px, float py) {
        int a = joints.bodyA[joint];
        int b = joints.bodyB[joint];
        bodies.velX[a] -= bodies.inverseMass[a] * px;
        bodies.velY[a] -= bodies.inverseMass[a] * py;
        bodies.angularVelocity[a] -= bodies.inverseInertia[a] * Vectors.cross(ax, ay, px, py);
        bodies.velX[b] += bodies.inverseMass[b] * px;
        bodies.velY[b] += bodies.inverseMass[b] * py;
        bodies.angularVelocity[b] += bodies.inverseInertia[b] * Vectors.cross(bx, by, px, py);
    }

    private void allocate(int capacity) {
        active = new int[capacity];
        anchorAX = new float[capacity];
        anchorAY = new float[capacity];
        anchorBX = new float[capacity];
        anchorBY = new float[capacity];
        centersX = new float[capacity];
        centersY = new float[capacity];
    }
}
