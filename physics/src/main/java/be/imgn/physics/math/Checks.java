package be.imgn.physics.math;

/** Argument checks that keep NaN and infinity out of the simulation. */
public final class Checks {

    private Checks() {}

    /**
     * Requires a finite value.
     *
     * @param value the value to check
     * @param name the argument name used in the error message
     * @return the value
     * @throws IllegalArgumentException if the value is NaN or infinite
     */
    public static float finite(float value, String name) {
        if (!Float.isFinite(value)) {
            throw new IllegalArgumentException(name + " must be finite: " + value);
        }
        return value;
    }

    /**
     * Requires a finite value greater than zero.
     *
     * @param value the value to check
     * @param name the argument name used in the error message
     * @return the value
     * @throws IllegalArgumentException if the value is NaN, infinite, zero or negative
     */
    public static float positive(float value, String name) {
        if (!(value > 0f) || !Float.isFinite(value)) {
            throw new IllegalArgumentException(name + " must be positive and finite: " + value);
        }
        return value;
    }
}
