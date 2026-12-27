package be.imgn.physics.geometry;

import be.imgn.physics.math.Checks;

/**
 * A solid circle.
 *
 * @param centerX the x coordinate of the centre
 * @param centerY the y coordinate of the centre
 * @param radius the radius, positive
 */
public record Circle(float centerX, float centerY, float radius) implements Shape {

    /**
     * Checks the components.
     *
     * @throws IllegalArgumentException if the centre is not finite, or if the radius is not positive and finite
     */
    public Circle {
        Checks.finite(centerX, "centerX");
        Checks.finite(centerY, "centerY");
        Checks.positive(radius, "radius");
    }

    /**
     * Creates a circle centred on the local origin.
     *
     * @param radius the radius, positive
     * @return the circle
     */
    public static Circle of(float radius) {
        return new Circle(0f, 0f, radius);
    }

    /**
     * Creates a circle.
     *
     * @param centerX the x coordinate of the centre
     * @param centerY the y coordinate of the centre
     * @param radius the radius, positive
     * @return the circle
     */
    public static Circle of(float centerX, float centerY, float radius) {
        return new Circle(centerX, centerY, radius);
    }

    @Override
    public MassProperties massProperties(float density) {
        Checks.positive(density, "density");
        double squaredRadius = (double) radius * radius;
        double mass = density * Math.PI * squaredRadius;
        return new MassProperties((float) mass, centerX, centerY, (float) (mass * squaredRadius / 2));
    }
}
