package be.imgn.physics.geometry.kernel;

import be.imgn.physics.math.Vectors;

/**
 * Casts a ray against one shape. The ray runs from an origin o along d, and covers the points o + t * d for t in [0,
 * 1].
 *
 * <p>Each method returns whether the ray enters the shape. If so, it writes the fraction t and the outward unit normal
 * at the entry point to {@code out}; otherwise it leaves {@code out} alone. A ray that starts inside a shape, or that
 * has no length, does not hit it.
 */
@SuppressWarnings("checkstyle:ParameterNumber")
public final class Raycasts {

    /** The index of the hit fraction in the result. */
    public static final int FRACTION = 0;

    /** The index of the normal's x component in the result. */
    public static final int NORMAL_X = 1;

    /** The index of the normal's y component in the result. */
    public static final int NORMAL_Y = 2;

    /** The size of the result array. */
    public static final int RESULT_SIZE = 3;

    private Raycasts() {}

    public static boolean circle(
            float cx, float cy, float radius, float ox, float oy, float dx, float dy, float[] out) {
        float length = Vectors.length(dx, dy);
        if (!(length > 0f)) {
            return false;
        }
        float ux = dx / length;
        float uy = dy / length;
        float mx = ox - cx;
        float my = oy - cy;

        // Goes through the point of the line closest to the centre instead of solving the quadratic directly: the
        // discriminant would subtract two huge numbers when the origin is far away.
        float closest = -Vectors.dot(mx, my, ux, uy);
        float qx = mx + closest * ux;
        float qy = my + closest * uy;
        float halfChordSquared = radius * radius - (qx * qx + qy * qy);
        if (halfChordSquared < 0f) {
            return false;
        }
        float halfChord = (float) Math.sqrt(halfChordSquared);
        float distance = closest - halfChord;
        if (!(distance >= 0f && distance <= length)) {
            return false;
        }
        return hit(distance / length, qx - halfChord * ux, qy - halfChord * uy, out);
    }

    public static boolean capsule(
            float ax, float ay, float bx, float by, float radius, float ox, float oy, float dx, float dy, float[] out) {
        float length = Vectors.length(bx - ax, by - ay);
        if (!(length > 0f)) {
            return circle(ax, ay, radius, ox, oy, dx, dy, out);
        }
        float ux = (bx - ax) / length;
        float uy = (by - ay) / length;

        // Work in the capsule's frame: a at the origin, b at (length, 0). The capsule lies in the band |y| <= radius,
        // so where the ray enters that band decides which part it can hit first: a side or one of the two caps.
        float along = Vectors.dot(ox - ax, oy - ay, ux, uy);
        float across = Vectors.cross(ux, uy, ox - ax, oy - ay);
        float side = Math.signum(across);
        float gap = Math.abs(across) - radius;
        if (gap >= 0f) {
            float approach = -side * Vectors.cross(ux, uy, dx, dy);
            if (!(approach > 0f && gap <= approach)) {
                return false;
            }
            float fraction = gap / approach;
            along += fraction * Vectors.dot(dx, dy, ux, uy);
            if (along >= 0f && along <= length) {
                return hit(fraction, -side * uy, side * ux, out);
            }
        }
        // Between the caps here means that the ray started inside.
        return along < 0f
                ? circle(ax, ay, radius, ox, oy, dx, dy, out)
                : along > length && circle(bx, by, radius, ox, oy, dx, dy, out);
    }

    public static boolean polygon(
            float[] xs, float[] ys, int offset, int count, float ox, float oy, float dx, float dy, float[] out) {
        // Clips the ray against each edge's half-plane. Normals need no unit length, as only ratios matter.
        float enter = 0f;
        float exit = 1f;
        float normalX = 0f;
        float normalY = 0f;
        for (int i = 0; i < count; i++) {
            int current = offset + i;
            int next = offset + (i + 1 == count ? 0 : i + 1);
            float nx = ys[next] - ys[current];
            float ny = xs[current] - xs[next];
            float distance = Vectors.dot(nx, ny, xs[current] - ox, ys[current] - oy);
            float speed = Vectors.dot(nx, ny, dx, dy);
            if (speed < 0f && distance <= enter * speed) {
                enter = distance / speed;
                normalX = nx;
                normalY = ny;
            } else if (speed > 0f && distance < exit * speed) {
                exit = distance / speed;
            } else if (speed == 0f && distance < 0f) {
                return false;
            }
        }
        boolean entered = normalX != 0f || normalY != 0f;
        return entered && enter <= exit && hit(enter, normalX, normalY, out);
    }

    private static boolean hit(float fraction, float nx, float ny, float[] out) {
        float length = Vectors.length(nx, ny);
        out[FRACTION] = fraction;
        out[NORMAL_X] = nx / length;
        out[NORMAL_Y] = ny / length;
        return true;
    }
}
