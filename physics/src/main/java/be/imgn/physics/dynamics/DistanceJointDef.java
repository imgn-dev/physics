package be.imgn.physics.dynamics;

import be.imgn.physics.math.Checks;

/**
 * Describes a joint that keeps two points at a fixed distance, like a rigid rod with a hinge at both ends. The world
 * copies the values, so an instance can be reused.
 */
public final class DistanceJointDef {

    private int bodyA;
    private int bodyB;
    private float anchorAX;
    private float anchorAY;
    private float anchorBX;
    private float anchorBY;
    private boolean collideConnected;

    /** Creates a definition. The bodies and anchors must still be set. */
    public DistanceJointDef() {}

    /**
     * Sets the two bodies to connect.
     *
     * @param a the handle of the first body
     * @param b the handle of the second body
     * @return this definition
     */
    public DistanceJointDef bodies(int a, int b) {
        bodyA = a;
        bodyB = b;
        return this;
    }

    int bodyA() {
        return bodyA;
    }

    int bodyB() {
        return bodyB;
    }

    /**
     * Sets the point on the first body. The distance between both points when the joint is created is the one that it
     * maintains.
     *
     * @param x the x coordinate, in world coordinates
     * @param y the y coordinate, in world coordinates
     * @return this definition
     * @throws IllegalArgumentException if a value is not finite
     */
    public DistanceJointDef anchorA(float x, float y) {
        anchorAX = Checks.finite(x, "x");
        anchorAY = Checks.finite(y, "y");
        return this;
    }

    float anchorAX() {
        return anchorAX;
    }

    float anchorAY() {
        return anchorAY;
    }

    /**
     * Sets the point on the second body.
     *
     * @param x the x coordinate, in world coordinates
     * @param y the y coordinate, in world coordinates
     * @return this definition
     * @throws IllegalArgumentException if a value is not finite
     */
    public DistanceJointDef anchorB(float x, float y) {
        anchorBX = Checks.finite(x, "x");
        anchorBY = Checks.finite(y, "y");
        return this;
    }

    float anchorBX() {
        return anchorBX;
    }

    float anchorBY() {
        return anchorBY;
    }

    /**
     * Sets whether the two bodies can still collide with each other. By default they cannot.
     *
     * @param enabled whether they can collide
     * @return this definition
     */
    public DistanceJointDef collideConnected(boolean enabled) {
        collideConnected = enabled;
        return this;
    }

    boolean collideConnected() {
        return collideConnected;
    }
}
