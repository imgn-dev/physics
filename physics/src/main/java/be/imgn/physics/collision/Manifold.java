package be.imgn.physics.collision;

/**
 * The contact between two shapes: a common normal and at most two points. One instance is reused for many pairs.
 *
 * <p>Points are relative to the origin of shape A's body, but along the world's axes. This keeps them precise far from
 * the world's origin.
 */
public final class Manifold extends PaddedScratch {

    private float normalX;
    private float normalY;
    private int pointCount;
    private final float[] pointX = new float[MIN_ARRAY];
    private final float[] pointY = new float[MIN_ARRAY];
    private final float[] separation = new float[MIN_ARRAY];
    private final int[] feature = new int[MIN_ARRAY];

    public int pointCount() {
        return pointCount;
    }

    /** The x component of the unit normal, which points from shape A to shape B. */
    @SuppressWarnings("checkstyle:JavadocMethod")
    public float normalX() {
        return normalX;
    }

    /** The y component of the unit normal, which points from shape A to shape B. */
    @SuppressWarnings("checkstyle:JavadocMethod")
    public float normalY() {
        return normalY;
    }

    /** The x coordinate of a point, halfway between the two surfaces. */
    @SuppressWarnings("checkstyle:JavadocMethod")
    public float pointX(int index) {
        return pointX[index];
    }

    /** The y coordinate of a point, halfway between the two surfaces. */
    @SuppressWarnings("checkstyle:JavadocMethod")
    public float pointY(int index) {
        return pointY[index];
    }

    /** The distance between the surfaces along the normal, negative when they overlap. */
    @SuppressWarnings("checkstyle:JavadocMethod")
    public float separation(int index) {
        return separation[index];
    }

    /**
     * Identifies the vertices that a point comes from. A point that has the same feature in the next step is the same
     * physical contact.
     */
    @SuppressWarnings("checkstyle:JavadocMethod")
    public int feature(int index) {
        return feature[index];
    }

    void clear() {
        pointCount = 0;
    }

    void setNormal(float x, float y) {
        normalX = x;
        normalY = y;
    }

    void addPoint(float x, float y, float distance, int id) {
        pointX[pointCount] = x;
        pointY[pointCount] = y;
        separation[pointCount] = distance;
        feature[pointCount] = id;
        pointCount++;
    }

    /** Moves the result from shape A's frame to the world's axes. */
    void rotate(float cos, float sin) {
        float x = normalX;
        normalX = cos * x - sin * normalY;
        normalY = sin * x + cos * normalY;
        for (int i = 0; i < pointCount; i++) {
            x = pointX[i];
            pointX[i] = cos * x - sin * pointY[i];
            pointY[i] = sin * x + cos * pointY[i];
        }
    }

    /** Changes the result for the pair (A, B) into that for (B, A), where (dx, dy) is the position of A minus B. */
    void swapShapes(float dx, float dy) {
        normalX = -normalX;
        normalY = -normalY;
        for (int i = 0; i < pointCount; i++) {
            pointX[i] += dx;
            pointY[i] += dy;
        }
    }
}
