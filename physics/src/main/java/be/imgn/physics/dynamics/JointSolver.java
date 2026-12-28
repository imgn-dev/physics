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
    private final SolverBodies state;
    private final Joints joints;
    private final Schedule schedule;
    private final Softness softness = new Softness();

    /**
     * The anchors relative to each centre of mass, at the start of the step. All arrays have one element for each joint
     * in the schedule.
     */
    private float[] anchorAX;

    private float[] anchorAY;
    private float[] anchorBX;
    private float[] anchorBY;

    /** The positions of the bodies in the schedule. */
    private int[] positionA;

    private int[] positionB;

    /** The vector from the centre of mass of A to that of B, at the start of the step. */
    private float[] centersX;

    private float[] centersY;

    /** The current anchors relative to each centre of mass, and the vector from anchor A to B. */
    private float[] currentAX;

    private float[] currentAY;
    private float[] currentBX;
    private float[] currentBY;
    private float[] axisX;
    private float[] axisY;

    JointSolver(Bodies bodies, SolverBodies state, Joints joints, Schedule schedule, int capacity) {
        this.bodies = bodies;
        this.state = state;
        this.joints = joints;
        this.schedule = schedule;
        allocate(capacity);
    }

    /** Starts a step that has substeps of h seconds. */
    void begin(float h) {
        softness.set(Math.min(JOINT_HERTZ, MAX_HERTZ_FRACTION / h), DAMPING_RATIO, h);
        if (schedule.jointCount > anchorAX.length) {
            allocate(Math.max(schedule.jointCount, 2 * anchorAX.length));
        }
    }

    /** Collects what is needed to solve a range of the schedule. */
    void prepare(int from, int to) {
        for (int i = from; i < to; i++) {
            int joint = schedule.jointList[i];
            int a = joints.bodyA[joint];
            int b = joints.bodyB[joint];
            float x = joints.localAX[joint] - bodies.localCenterX[a];
            float y = joints.localAY[joint] - bodies.localCenterY[a];
            anchorAX[i] = Vectors.rotateX(bodies.cos[a], bodies.sin[a], x, y);
            anchorAY[i] = Vectors.rotateY(bodies.cos[a], bodies.sin[a], x, y);
            x = joints.localBX[joint] - bodies.localCenterX[b];
            y = joints.localBY[joint] - bodies.localCenterY[b];
            anchorBX[i] = Vectors.rotateX(bodies.cos[b], bodies.sin[b], x, y);
            anchorBY[i] = Vectors.rotateY(bodies.cos[b], bodies.sin[b], x, y);
            positionA[i] = schedule.position[a];
            positionB[i] = schedule.position[b];
            centersX[i] = bodies.centerX[b] - bodies.centerX[a];
            centersY[i] = bodies.centerY[b] - bodies.centerY[a];
        }
    }

    /** Applies the accumulated impulses again, at the start of a substep. */
    void warmStart(int from, int to) {
        for (int i = from; i < to; i++) {
            int joint = schedule.jointList[i];
            loadAnchors(i, positionA[i], positionB[i]);
            float px = joints.impulseX[joint];
            float py = joints.impulseY[joint];
            if (!joints.revolute[joint]) {
                normalizeAxis(i);
                py = px * axisY[i];
                px = px * axisX[i];
            }
            apply(i, px, py);
        }
    }

    /**
     * Applies impulses to a range of joints once.
     *
     * @param from the first position in the schedule
     * @param to the position after the last one
     * @param push whether to correct position errors, or only relative velocity
     */
    void solve(int from, int to, boolean push) {
        for (int i = from; i < to; i++) {
            int joint = schedule.jointList[i];
            loadAnchors(i, positionA[i], positionB[i]);
            if (joints.revolute[joint]) {
                solveRevolute(i, joint, push);
            } else {
                solveDistance(i, joint, push);
            }
        }
    }

    private void solveRevolute(int i, int joint, boolean push) {
        int a = positionA[i];
        int b = positionB[i];
        float biasRate = push ? softness.biasRate() : 0f;
        float massScale = push ? softness.massScale() : 1f;
        float impulseScale = push ? softness.impulseScale() : 0f;
        float errorX = relativeVelocityX(i, a, b) + biasRate * axisX[i];
        float errorY = relativeVelocityY(i, a, b) + biasRate * axisY[i];

        // The matrix K maps an impulse at the joint to the change in relative velocity. Both directions are solved
        // together, because an impulse along one also changes the velocity along the other through rotation.
        float mass = state.inverseMass[a] + state.inverseMass[b];
        float inertiaA = state.inverseInertia[a];
        float inertiaB = state.inverseInertia[b];
        float k11 = mass + inertiaA * currentAY[i] * currentAY[i] + inertiaB * currentBY[i] * currentBY[i];
        float k12 = -inertiaA * currentAX[i] * currentAY[i] - inertiaB * currentBX[i] * currentBY[i];
        float k22 = mass + inertiaA * currentAX[i] * currentAX[i] + inertiaB * currentBX[i] * currentBX[i];
        float determinant = k11 * k22 - k12 * k12;
        float inverse = determinant > 0f ? 1f / determinant : 0f;
        float solutionX = inverse * (k22 * errorX - k12 * errorY);
        float solutionY = inverse * (k11 * errorY - k12 * errorX);

        float px = -massScale * solutionX - impulseScale * joints.impulseX[joint];
        float py = -massScale * solutionY - impulseScale * joints.impulseY[joint];
        joints.impulseX[joint] += px;
        joints.impulseY[joint] += py;
        apply(i, px, py);
    }

    private void solveDistance(int i, int joint, boolean push) {
        int a = positionA[i];
        int b = positionB[i];
        float error = normalizeAxis(i) - joints.length[joint];
        float biasRate = push ? softness.biasRate() : 0f;
        float massScale = push ? softness.massScale() : 1f;
        float impulseScale = push ? softness.impulseScale() : 0f;

        float leverA = Vectors.cross(currentAX[i], currentAY[i], axisX[i], axisY[i]);
        float leverB = Vectors.cross(currentBX[i], currentBY[i], axisX[i], axisY[i]);
        float inverse = state.inverseMass[a]
                + state.inverseMass[b]
                + state.inverseInertia[a] * leverA * leverA
                + state.inverseInertia[b] * leverB * leverB;
        float mass = inverse > 0f ? 1f / inverse : 0f;
        float speed = Vectors.dot(relativeVelocityX(i, a, b), relativeVelocityY(i, a, b), axisX[i], axisY[i]);
        float impulse = -mass * massScale * (speed + biasRate * error) - impulseScale * joints.impulseX[joint];
        joints.impulseX[joint] += impulse;
        apply(i, impulse * axisX[i], impulse * axisY[i]);
    }

    /** Computes where the anchors are after the movement since the start of the step. */
    private void loadAnchors(int i, int a, int b) {
        currentAX[i] = Vectors.rotateX(state.deltaCos[a], state.deltaSin[a], anchorAX[i], anchorAY[i]);
        currentAY[i] = Vectors.rotateY(state.deltaCos[a], state.deltaSin[a], anchorAX[i], anchorAY[i]);
        currentBX[i] = Vectors.rotateX(state.deltaCos[b], state.deltaSin[b], anchorBX[i], anchorBY[i]);
        currentBY[i] = Vectors.rotateY(state.deltaCos[b], state.deltaSin[b], anchorBX[i], anchorBY[i]);
        axisX[i] = centersX[i] + (state.deltaX[b] - state.deltaX[a]) + (currentBX[i] - currentAX[i]);
        axisY[i] = centersY[i] + (state.deltaY[b] - state.deltaY[a]) + (currentBY[i] - currentAY[i]);
    }

    /** Turns the vector between the anchors into a unit vector, and returns its original length. */
    private float normalizeAxis(int i) {
        float length = Vectors.length(axisX[i], axisY[i]);
        if (length < MIN_DISTANCE) {
            // Any direction will do to push the anchors apart again.
            axisX[i] = 1f;
            axisY[i] = 0f;
        } else {
            axisX[i] /= length;
            axisY[i] /= length;
        }
        return length;
    }

    private float relativeVelocityX(int i, int a, int b) {
        return state.velX[b]
                - state.angularVelocity[b] * currentBY[i]
                - (state.velX[a] - state.angularVelocity[a] * currentAY[i]);
    }

    private float relativeVelocityY(int i, int a, int b) {
        return state.velY[b]
                + state.angularVelocity[b] * currentBX[i]
                - (state.velY[a] + state.angularVelocity[a] * currentAX[i]);
    }

    /** Applies an impulse to body B at its anchor, and the opposite to body A. */
    private void apply(int i, float px, float py) {
        int a = positionA[i];
        int b = positionB[i];
        // Different threads can use the position of the static bodies, which must therefore not be written to.
        if (a != SolverBodies.STATIC) {
            state.velX[a] -= state.inverseMass[a] * px;
            state.velY[a] -= state.inverseMass[a] * py;
            state.angularVelocity[a] -= state.inverseInertia[a] * Vectors.cross(currentAX[i], currentAY[i], px, py);
        }
        if (b != SolverBodies.STATIC) {
            state.velX[b] += state.inverseMass[b] * px;
            state.velY[b] += state.inverseMass[b] * py;
            state.angularVelocity[b] += state.inverseInertia[b] * Vectors.cross(currentBX[i], currentBY[i], px, py);
        }
    }

    private void allocate(int capacity) {
        anchorAX = new float[capacity];
        anchorAY = new float[capacity];
        anchorBX = new float[capacity];
        anchorBY = new float[capacity];
        positionA = new int[capacity];
        positionB = new int[capacity];
        centersX = new float[capacity];
        centersY = new float[capacity];
        currentAX = new float[capacity];
        currentAY = new float[capacity];
        currentBX = new float[capacity];
        currentBY = new float[capacity];
        axisX = new float[capacity];
        axisY = new float[capacity];
    }
}
