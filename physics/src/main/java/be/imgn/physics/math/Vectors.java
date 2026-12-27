package be.imgn.physics.math;

/** 2D vector operations on separate components, so that no vector object is ever needed. */
public final class Vectors {

    private Vectors() {}

    public static float dot(float ax, float ay, float bx, float by) {
        return ax * bx + ay * by;
    }

    /** The z component of the 3D cross product: positive when b is counter-clockwise from a. */
    @SuppressWarnings("checkstyle:JavadocMethod")
    public static float cross(float ax, float ay, float bx, float by) {
        return ax * by - ay * bx;
    }

    public static float length(float x, float y) {
        return (float) Math.sqrt(x * x + y * y);
    }

    /** The x component of (x, y) rotated by the angle with the given cosine and sine. */
    @SuppressWarnings("checkstyle:JavadocMethod")
    public static float rotateX(float cos, float sin, float x, float y) {
        return cos * x - sin * y;
    }

    /** The y component of (x, y) rotated by the angle with the given cosine and sine. */
    @SuppressWarnings("checkstyle:JavadocMethod")
    public static float rotateY(float cos, float sin, float x, float y) {
        return sin * x + cos * y;
    }
}
