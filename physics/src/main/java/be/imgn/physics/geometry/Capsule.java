package be.imgn.physics.geometry;

import be.imgn.physics.math.Checks;

/**
 * All points within a radius of a segment. The endpoints may coincide, which gives a circle.
 *
 * @param x1 the x coordinate of the first endpoint
 * @param y1 the y coordinate of the first endpoint
 * @param x2 the x coordinate of the second endpoint
 * @param y2 the y coordinate of the second endpoint
 * @param radius the radius, positive
 */
public record Capsule(float x1, float y1, float x2, float y2, float radius) implements Shape {

    private static final double SEMICIRCLE_CENTROID = 4 / (3 * Math.PI);
    private static final double RECTANGLE_INERTIA_DIVISOR = 12;

    /**
     * Checks the components.
     *
     * @throws IllegalArgumentException if an endpoint is not finite, or if the radius is not positive and finite
     */
    public Capsule {
        Checks.finite(x1, "x1");
        Checks.finite(y1, "y1");
        Checks.finite(x2, "x2");
        Checks.finite(y2, "y2");
        Checks.positive(radius, "radius");
    }

    /**
     * Creates a capsule.
     *
     * @param x1 the x coordinate of the first endpoint
     * @param y1 the y coordinate of the first endpoint
     * @param x2 the x coordinate of the second endpoint
     * @param y2 the y coordinate of the second endpoint
     * @param radius the radius, positive
     * @return the capsule
     */
    public static Capsule of(float x1, float y1, float x2, float y2, float radius) {
        return new Capsule(x1, y1, x2, y2, radius);
    }

    @Override
    public MassProperties massProperties(float density) {
        Checks.positive(density, "density");
        double r = radius;
        double length = Math.hypot((double) x2 - x1, (double) y2 - y1);
        double half = length / 2;

        // A rectangle between the endpoints, plus one semicircle at each end.
        double rectangleMass = density * length * 2 * r;
        double circleMass = density * Math.PI * r * r;
        double rectangleInertia = rectangleMass * (length * length + 2 * r * 2 * r) / RECTANGLE_INERTIA_DIVISOR;

        // Parallel axis theorem applied twice: from the centre of the semicircle's flat side to its own centroid at
        // distance d, then to the capsule's centre at distance half + d. The d * d terms cancel out.
        double d = SEMICIRCLE_CENTROID * r;
        double circleInertia = circleMass * (r * r / 2 + half * half + 2 * half * d);

        return new MassProperties(
                (float) (rectangleMass + circleMass),
                (float) (((double) x1 + x2) / 2),
                (float) (((double) y1 + y2) / 2),
                (float) (rectangleInertia + circleInertia));
    }
}
