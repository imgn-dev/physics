package be.imgn.physics.geometry.kernel;

import be.imgn.physics.math.Vectors;

/**
 * Operations on axis-aligned bounding boxes. A box is four consecutive floats in an array, starting at a given offset:
 * min x, min y, max x, max y.
 */
public final class Bounds {

    /** The number of floats per box. */
    public static final int STRIDE = 4;

    private static final int MIN_X = 0;
    private static final int MIN_Y = 1;
    private static final int MAX_X = 2;
    private static final int MAX_Y = 3;

    private Bounds() {}

    /**
     * Computes the box around a transformed set of points, grown by a radius. One point gives the bounds of a circle,
     * two those of a capsule.
     */
    @SuppressWarnings({"checkstyle:ParameterNumber", "checkstyle:JavadocMethod"})
    public static void ofPoints(
            float[] xs,
            float[] ys,
            int offset,
            int count,
            float radius,
            float posX,
            float posY,
            float cos,
            float sin,
            float[] out,
            int outOffset) {
        float minX = Float.POSITIVE_INFINITY;
        float minY = Float.POSITIVE_INFINITY;
        float maxX = Float.NEGATIVE_INFINITY;
        float maxY = Float.NEGATIVE_INFINITY;
        for (int i = offset; i < offset + count; i++) {
            float x = posX + Vectors.rotateX(cos, sin, xs[i], ys[i]);
            float y = posY + Vectors.rotateY(cos, sin, xs[i], ys[i]);
            minX = Math.min(minX, x);
            minY = Math.min(minY, y);
            maxX = Math.max(maxX, x);
            maxY = Math.max(maxY, y);
        }
        out[outOffset + MIN_X] = minX - radius;
        out[outOffset + MIN_Y] = minY - radius;
        out[outOffset + MAX_X] = maxX + radius;
        out[outOffset + MAX_Y] = maxY + radius;
    }

    public static void set(float[] out, int i, float minX, float minY, float maxX, float maxY) {
        out[i + MIN_X] = minX;
        out[i + MIN_Y] = minY;
        out[i + MAX_X] = maxX;
        out[i + MAX_Y] = maxY;
    }

    /** Whether a box contains a point of the ray from (ox, oy) to (ox + limit * dx, oy + limit * dy). */
    @SuppressWarnings({"checkstyle:ParameterNumber", "checkstyle:JavadocMethod"})
    public static boolean overlapRay(float[] a, int i, float ox, float oy, float dx, float dy, float limit) {
        float ex = ox + limit * dx;
        float ey = oy + limit * dy;
        boolean boundsOverlap = Math.min(ox, ex) <= a[i + MAX_X]
                && a[i + MIN_X] <= Math.max(ox, ex)
                && Math.min(oy, ey) <= a[i + MAX_Y]
                && a[i + MIN_Y] <= Math.max(oy, ey);
        if (!boundsOverlap) {
            return false;
        }
        // The only other axis that can separate a segment from a box is perpendicular to the segment.
        float halfWidth = (a[i + MAX_X] - a[i + MIN_X]) / 2;
        float halfHeight = (a[i + MAX_Y] - a[i + MIN_Y]) / 2;
        float distance = Vectors.cross(dx, dy, a[i + MIN_X] + halfWidth - ox, a[i + MIN_Y] + halfHeight - oy);
        return Math.abs(distance) <= halfWidth * Math.abs(dy) + halfHeight * Math.abs(dx);
    }

    /** Whether two boxes share at least one point; touching boxes overlap. */
    @SuppressWarnings("checkstyle:JavadocMethod")
    public static boolean overlap(float[] a, int i, float[] b, int j) {
        return a[i + MIN_X] <= b[j + MAX_X]
                && b[j + MIN_X] <= a[i + MAX_X]
                && a[i + MIN_Y] <= b[j + MAX_Y]
                && b[j + MIN_Y] <= a[i + MAX_Y];
    }

    /** Whether box a, grown by a margin and stretched like in {@link #fatten}, contains the whole box b. */
    @SuppressWarnings({"checkstyle:ParameterNumber", "checkstyle:JavadocMethod"})
    public static boolean containsWithin(float[] a, int i, float margin, float dx, float dy, float[] b, int j) {
        return a[i + MIN_X] - margin + Math.min(dx, 0f) <= b[j + MIN_X]
                && a[i + MIN_Y] - margin + Math.min(dy, 0f) <= b[j + MIN_Y]
                && b[j + MAX_X] <= a[i + MAX_X] + margin + Math.max(dx, 0f)
                && b[j + MAX_Y] <= a[i + MAX_Y] + margin + Math.max(dy, 0f);
    }

    /** Whether two boxes are exactly the same. */
    @SuppressWarnings("checkstyle:JavadocMethod")
    public static boolean equal(float[] a, int i, float[] b, int j) {
        return a[i + MIN_X] == b[j + MIN_X]
                && a[i + MIN_Y] == b[j + MIN_Y]
                && a[i + MAX_X] == b[j + MAX_X]
                && a[i + MAX_Y] == b[j + MAX_Y];
    }

    /** Whether the outer box contains the whole inner box. */
    @SuppressWarnings("checkstyle:JavadocMethod")
    public static boolean contains(float[] outer, int i, float[] inner, int j) {
        return outer[i + MIN_X] <= inner[j + MIN_X]
                && outer[i + MIN_Y] <= inner[j + MIN_Y]
                && inner[j + MAX_X] <= outer[i + MAX_X]
                && inner[j + MAX_Y] <= outer[i + MAX_Y];
    }

    /** Writes the smallest box around two boxes. The result may overwrite either input. */
    @SuppressWarnings("checkstyle:JavadocMethod")
    public static void union(float[] a, int i, float[] b, int j, float[] out, int k) {
        out[k + MIN_X] = Math.min(a[i + MIN_X], b[j + MIN_X]);
        out[k + MIN_Y] = Math.min(a[i + MIN_Y], b[j + MIN_Y]);
        out[k + MAX_X] = Math.max(a[i + MAX_X], b[j + MAX_X]);
        out[k + MAX_Y] = Math.max(a[i + MAX_Y], b[j + MAX_Y]);
    }

    public static float perimeter(float[] a, int i) {
        return 2 * (a[i + MAX_X] - a[i + MIN_X] + (a[i + MAX_Y] - a[i + MIN_Y]));
    }

    /** The perimeter of the smallest box around two boxes. */
    @SuppressWarnings("checkstyle:JavadocMethod")
    public static float unionPerimeter(float[] a, int i, float[] b, int j) {
        float width = Math.max(a[i + MAX_X], b[j + MAX_X]) - Math.min(a[i + MIN_X], b[j + MIN_X]);
        float height = Math.max(a[i + MAX_Y], b[j + MAX_Y]) - Math.min(a[i + MIN_Y], b[j + MIN_Y]);
        return 2 * (width + height);
    }

    /** Writes a box grown by a margin on all sides, then stretched to also cover its own displacement by (dx, dy). */
    @SuppressWarnings("checkstyle:JavadocMethod")
    public static void fatten(float[] a, int i, float margin, float dx, float dy, float[] out, int k) {
        out[k + MIN_X] = a[i + MIN_X] - margin + Math.min(dx, 0f);
        out[k + MIN_Y] = a[i + MIN_Y] - margin + Math.min(dy, 0f);
        out[k + MAX_X] = a[i + MAX_X] + margin + Math.max(dx, 0f);
        out[k + MAX_Y] = a[i + MAX_Y] + margin + Math.max(dy, 0f);
    }
}
