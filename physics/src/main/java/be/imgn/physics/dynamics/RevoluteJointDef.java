package be.imgn.physics.dynamics;

import be.imgn.physics.math.Checks;

/**
 * Describes a joint that pins two bodies together at one point, around which they can turn freely. The world copies the
 * values, so an instance can be reused.
 */
public final class RevoluteJointDef {

    private int bodyA;
    private int bodyB;
    private float anchorX;
    private float anchorY;
    private boolean collideConnected;

    /** Creates a definition. The bodies and anchor must still be set. */
    public RevoluteJointDef() {}

    /**
     * Sets the two bodies to connect.
     *
     * @param a the handle of the first body
     * @param b the handle of the second body
     * @return this definition
     */
    public RevoluteJointDef bodies(int a, int b) {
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
     * Sets the point where the bodies are pinned together. It can lie outside their shapes.
     *
     * @param x the x coordinate, in world coordinates
     * @param y the y coordinate, in world coordinates
     * @return this definition
     * @throws IllegalArgumentException if a value is not finite
     */
    public RevoluteJointDef anchor(float x, float y) {
        anchorX = Checks.finite(x, "x");
        anchorY = Checks.finite(y, "y");
        return this;
    }

    float anchorX() {
        return anchorX;
    }

    float anchorY() {
        return anchorY;
    }

    /**
     * Sets whether the two bodies can still collide with each other. By default they cannot.
     *
     * @param enabled whether they can collide
     * @return this definition
     */
    public RevoluteJointDef collideConnected(boolean enabled) {
        collideConnected = enabled;
        return this;
    }

    boolean collideConnected() {
        return collideConnected;
    }
}
