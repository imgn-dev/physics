package be.imgn.physics.dynamics;

import be.imgn.physics.math.Checks;

/**
 * The physical properties of a shape. By default it has a density of 1 kilogram per square metre and does not bounce.
 * The world copies the values, so an instance can be reused.
 */
public final class Material {

    private float density = 1f;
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
