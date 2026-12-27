package be.imgn.physics.dynamics;

import be.imgn.physics.math.Checks;
import java.util.Objects;

/**
 * Describes a body to create: by default a dynamic one, at rest at the origin. The world copies the values, so an
 * instance can be reused.
 */
public final class BodyDef {

    private BodyType type = BodyType.DYNAMIC;
    private float x;
    private float y;
    private float angle;
    private float velocityX;
    private float velocityY;
    private float angularVelocity;

    /** Creates a definition with the default values. */
    public BodyDef() {}

    /**
     * Sets how the body moves.
     *
     * @param value the type
     * @return this definition
     */
    public BodyDef type(BodyType value) {
        type = Objects.requireNonNull(value, "type");
        return this;
    }

    BodyType type() {
        return type;
    }

    /**
     * Sets the position of the body's origin.
     *
     * @param newX the x coordinate, in metres
     * @param newY the y coordinate, in metres
     * @return this definition
     * @throws IllegalArgumentException if a value is not finite
     */
    public BodyDef position(float newX, float newY) {
        x = Checks.finite(newX, "x");
        y = Checks.finite(newY, "y");
        return this;
    }

    float x() {
        return x;
    }

    float y() {
        return y;
    }

    /**
     * Sets the rotation of the body.
     *
     * @param value the angle in radians, counter-clockwise
     * @return this definition
     * @throws IllegalArgumentException if the value is not finite
     */
    public BodyDef angle(float value) {
        angle = Checks.finite(value, "angle");
        return this;
    }

    float angle() {
        return angle;
    }

    /**
     * Sets the initial velocity of the centre of mass. Static bodies ignore it.
     *
     * @param vx the x component, in metres per second
     * @param vy the y component, in metres per second
     * @return this definition
     * @throws IllegalArgumentException if a value is not finite
     */
    public BodyDef velocity(float vx, float vy) {
        velocityX = Checks.finite(vx, "velocity x");
        velocityY = Checks.finite(vy, "velocity y");
        return this;
    }

    float velocityX() {
        return velocityX;
    }

    float velocityY() {
        return velocityY;
    }

    /**
     * Sets the initial angular velocity. Static bodies ignore it.
     *
     * @param value the angular velocity in radians per second, counter-clockwise
     * @return this definition
     * @throws IllegalArgumentException if the value is not finite
     */
    public BodyDef angularVelocity(float value) {
        angularVelocity = Checks.finite(value, "angular velocity");
        return this;
    }

    float angularVelocity() {
        return angularVelocity;
    }
}
