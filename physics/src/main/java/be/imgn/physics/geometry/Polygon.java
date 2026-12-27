package be.imgn.physics.geometry;

import be.imgn.physics.math.Checks;
import java.util.Arrays;
import java.util.Objects;

/** A solid convex polygon with counter-clockwise vertices. */
public final class Polygon implements Shape {

    private static final double INERTIA_DIVISOR = 12;
    private static final double CENTROID_DIVISOR = 3;

    private final float[] xs;
    private final float[] ys;

    private Polygon(float[] xs, float[] ys) {
        this.xs = xs;
        this.ys = ys;
    }

    /**
     * Creates an axis-aligned box centred on the local origin.
     *
     * @param halfWidth half of the width, positive
     * @param halfHeight half of the height, positive
     * @return the box
     * @throws IllegalArgumentException if a dimension is not positive and finite
     */
    public static Polygon box(float halfWidth, float halfHeight) {
        Checks.positive(halfWidth, "halfWidth");
        Checks.positive(halfHeight, "halfHeight");
        return new Polygon(
                new float[] {-halfWidth, halfWidth, halfWidth, -halfWidth},
                new float[] {-halfHeight, -halfHeight, halfHeight, halfHeight});
    }

    /**
     * Creates the convex hull of a set of points, given in any order.
     *
     * <p>Points that nearly coincide are merged, and points that lie nearly on an edge are dropped. "Nearly" is
     * relative to the size of the polygon: about a hundred-thousandth of its largest dimension.
     *
     * @param xy the points as alternating x and y coordinates
     * @return the hull
     * @throws IllegalArgumentException if the number of coordinates is odd, if a coordinate is not finite, or if the
     *     hull has no area
     */
    public static Polygon convexHull(float... xy) {
        Objects.requireNonNull(xy, "xy");
        if (xy.length % 2 != 0) {
            throw new IllegalArgumentException("Odd number of coordinates: " + xy.length);
        }
        for (float coordinate : xy) {
            Checks.finite(coordinate, "coordinate");
        }
        float[] hull = ConvexHull.compute(xy);
        float[] xs = new float[hull.length / 2];
        float[] ys = new float[hull.length / 2];
        for (int i = 0; i < xs.length; i++) {
            xs[i] = hull[2 * i];
            ys[i] = hull[2 * i + 1];
        }
        return new Polygon(xs, ys);
    }

    /**
     * Returns the number of vertices.
     *
     * @return the number of vertices, at least 3
     */
    public int vertexCount() {
        return xs.length;
    }

    /**
     * Returns the x coordinate of a vertex.
     *
     * @param index the index of the vertex, in counter-clockwise order
     * @return the x coordinate
     */
    public float vertexX(int index) {
        return xs[index];
    }

    /**
     * Returns the y coordinate of a vertex.
     *
     * @param index the index of the vertex, in counter-clockwise order
     * @return the y coordinate
     */
    public float vertexY(int index) {
        return ys[index];
    }

    @Override
    public MassProperties massProperties(float density) {
        Checks.positive(density, "density");
        // Sums over a fan of triangles that share vertex 0. Working relative to that vertex keeps precision when the
        // polygon is far from the local origin.
        double originX = xs[0];
        double originY = ys[0];
        double doubleArea = 0;
        double firstMomentX = 0;
        double firstMomentY = 0;
        double secondMoment = 0;
        for (int i = 1; i < xs.length - 1; i++) {
            double ax = xs[i] - originX;
            double ay = ys[i] - originY;
            double bx = xs[i + 1] - originX;
            double by = ys[i + 1] - originY;
            double cross = ax * by - ay * bx;
            doubleArea += cross;
            firstMomentX += cross * (ax + bx);
            firstMomentY += cross * (ay + by);
            secondMoment += cross * (ax * ax + ax * bx + bx * bx + ay * ay + ay * by + by * by);
        }
        double mass = density * doubleArea / 2;
        double centerX = firstMomentX / (CENTROID_DIVISOR * doubleArea);
        double centerY = firstMomentY / (CENTROID_DIVISOR * doubleArea);
        double inertiaAtOrigin = density * secondMoment / INERTIA_DIVISOR;
        double inertia = inertiaAtOrigin - mass * (centerX * centerX + centerY * centerY);
        return new MassProperties(
                (float) mass, (float) (originX + centerX), (float) (originY + centerY), (float) inertia);
    }

    @Override
    public boolean equals(Object other) {
        return other instanceof Polygon polygon && Arrays.equals(xs, polygon.xs) && Arrays.equals(ys, polygon.ys);
    }

    @Override
    public int hashCode() {
        return 31 * Arrays.hashCode(xs) + Arrays.hashCode(ys);
    }

    @Override
    public String toString() {
        return "Polygon[xs=" + Arrays.toString(xs) + ", ys=" + Arrays.toString(ys) + "]";
    }
}
