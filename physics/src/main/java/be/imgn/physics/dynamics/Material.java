package be.imgn.physics.dynamics;

import be.imgn.physics.math.Checks;

/**
 * The physical properties of a shape. By default it has a density of 1 kilogram per square metre, a friction of 0.6,
 * and does not bounce. The world copies the values, so an instance can be reused.
 */
public final class Material {

    private static final float DEFAULT_FRICTION = 0.6f;

    private float density = 1f;
    private float friction = DEFAULT_FRICTION;
    private float restitution;

    /** Creates a material with the default values. */
    public Material() {}

    /**
     * Sets the density, which determines the mass of a dynamic body.
     *
     * @param value the density in kilograms per square metre, positive
     * @return this material
     * @throws IllegalArgumentException if the value is not positive and finite
     */
    public Material density(float value) {
        density = Checks.positive(value, "density");
        return this;
    }

    float density() {
        return density;
    }

    /**
     * Sets the coefficient of Coulomb friction. Two shapes that touch use the geometric mean of their values, so a
     * shape without friction slides over everything.
     *
     * @param value the coefficient, 0 or more
     * @return this material
     * @throws IllegalArgumentException if the value is negative or not finite
     */
    public Material friction(float value) {
        if (!(value >= 0f) || !Float.isFinite(value)) {
            throw new IllegalArgumentException("friction must be finite and not negative: " + value);
        }
        friction = value;
        return this;
    }

    float friction() {
        return friction;
    }

    /**
     * Sets how much of the approach speed is kept when bouncing. Of two shapes that collide, the bounciest one counts.
     * Slow impacts, below 1 metre per second, never bounce.
     *
     * @param value the restitution, from 0 (no bounce) to 1 (no loss)
     * @return this material
     * @throws IllegalArgumentException if the value is not between 0 and 1
     */
    public Material restitution(float value) {
        if (!(value >= 0f && value <= 1f)) {
            throw new IllegalArgumentException("restitution must be between 0 and 1: " + value);
        }
        restitution = value;
        return this;
    }

    float restitution() {
        return restitution;
    }
}
