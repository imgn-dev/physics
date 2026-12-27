package be.imgn.physics.geometry.kernel;

import be.imgn.physics.math.Vectors;

/** Closest points between points, segments and polygons. Segments may have zero length. */
public final class ClosestPoints {

    private ClosestPoints() {}

    /**
     * Finds the point of segment ab closest to p.
     *
     * @param px the x coordinate of p
     * @param py the y coordinate of p
     * @param ax the x coordinate of a
     * @param ay the y coordinate of a
     * @param bx the x coordinate of b
     * @param by the y coordinate of b
     * @return its position along the segment, from 0 at a to 1 at b; 0 if the segment has no length
     */
    public static float onSegment(float px, float py, float ax, float ay, float bx, float by) {
        float ex = bx - ax;
        float ey = by - ay;
        float squaredLength = ex * ex + ey * ey;
        // MIN_NORMAL and not 0: a subnormal divisor has lost most of its precision.
        if (squaredLength < Float.MIN_NORMAL) {
            return 0f;
        }
        return Math.clamp(Vectors.dot(px - ax, py - ay, ex, ey) / squaredLength, 0f, 1f);
    }

    /**
     * Finds the closest points of segments ab and cd. Parallel segments can have many such pairs; one of them is
     * chosen.
     *
     * @param out receives the point on ab as x and y, then the point on cd as x and y
     * @return the squared distance between the segments, 0 if they cross
     */
    @SuppressWarnings({"checkstyle:ParameterNumber", "checkstyle:JavadocMethod"})
    public static float betweenSegments(
            float ax, float ay, float bx, float by, float cx, float cy, float dx, float dy, float[] out) {
        float sideA = Vectors.cross(dx - cx, dy - cy, ax - cx, ay - cy);
        float sideB = Vectors.cross(dx - cx, dy - cy, bx - cx, by - cy);
        float sideC = Vectors.cross(bx - ax, by - ay, cx - ax, cy - ay);
        float sideD = Vectors.cross(bx - ax, by - ay, dx - ax, dy - ay);
        if (opposite(sideA, sideB) && opposite(sideC, sideD)) {
            float t = sideA / (sideA - sideB);
            float x = ax + t * (bx - ax);
            float y = ay + t * (by - ay);
            store(x, y, x, y, out);
            return 0f;
        }

        // In 2D, segments that do not cross are always closest at an endpoint of one of them.
        float best = Float.POSITIVE_INFINITY;
        for (int i = 0; i < 2; i++) {
            float px = i == 0 ? ax : bx;
            float py = i == 0 ? ay : by;
            float t = onSegment(px, py, cx, cy, dx, dy);
            float qx = cx + t * (dx - cx);
            float qy = cy + t * (dy - cy);
            float squared = squaredDistance(px, py, qx, qy);
            if (squared < best) {
                best = squared;
                store(px, py, qx, qy, out);
            }
        }
        for (int i = 0; i < 2; i++) {
            float px = i == 0 ? cx : dx;
            float py = i == 0 ? cy : dy;
            float t = onSegment(px, py, ax, ay, bx, by);
            float qx = ax + t * (bx - ax);
            float qy = ay + t * (by - ay);
            float squared = squaredDistance(px, py, qx, qy);
            if (squared < best) {
                best = squared;
                store(qx, qy, px, py, out);
            }
        }
        return best;
    }

    /**
     * Finds the point of a solid polygon closest to p.
     *
     * @param xs the x coordinates of the vertices
     * @param ys the y coordinates of the vertices
     * @param offset the index of the first vertex
     * @param count the number of vertices
     * @param px the x coordinate of p
     * @param py the y coordinate of p
     * @param out receives the closest point as x and y; p itself if the polygon contains it
     * @return the squared distance, 0 if the polygon contains p
     */
    public static float onPolygon(float[] xs, float[] ys, int offset, int count, float px, float py, float[] out) {
        float best = Float.POSITIVE_INFINITY;
        boolean inside = true;
        for (int i = 0; i < count; i++) {
            int current = offset + i;
            int next = offset + (i + 1 == count ? 0 : i + 1);
            float ax = xs[current];
            float ay = ys[current];
            float bx = xs[next];
            float by = ys[next];
            inside &= Vectors.cross(bx - ax, by - ay, px - ax, py - ay) >= 0f;
            float t = onSegment(px, py, ax, ay, bx, by);
            float qx = ax + t * (bx - ax);
            float qy = ay + t * (by - ay);
            float squared = squaredDistance(px, py, qx, qy);
            if (squared < best) {
                best = squared;
                out[0] = qx;
                out[1] = qy;
            }
        }
        if (inside) {
            out[0] = px;
            out[1] = py;
            return 0f;
        }
        return best;
    }

    private static boolean opposite(float a, float b) {
        return (a > 0f && b < 0f) || (a < 0f && b > 0f);
    }

    private static float squaredDistance(float ax, float ay, float bx, float by) {
        float dx = bx - ax;
        float dy = by - ay;
        return dx * dx + dy * dy;
    }

    @SuppressWarnings("checkstyle:MagicNumber")
    private static void store(float px, float py, float qx, float qy, float[] out) {
        out[0] = px;
        out[1] = py;
        out[2] = qx;
        out[3] = qy;
    }
}
