package be.imgn.physics.geometry;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;

/** Builds clean convex polygons from arbitrary points. Runs only when shapes are created, so it favours clarity. */
final class ConvexHull {

    private static final double RELATIVE_TOLERANCE = 1e-5;
    private static final int MIN_VERTICES = 3;
    private static final int TOLERANCE_ULPS = 4;

    private ConvexHull() {}

    /** Returns the hull of finite points in counter-clockwise order; both arrays alternate x and y. */
    static float[] compute(float[] xy) {
        double tolerance = tolerance(xy);
        List<Point> hull = monotoneChain(weld(xy, tolerance));
        dropCollinear(hull, tolerance);
        if (hull.size() < MIN_VERTICES) {
            throw new IllegalArgumentException("The points enclose no area");
        }
        float[] result = new float[2 * hull.size()];
        for (int i = 0; i < hull.size(); i++) {
            result[2 * i] = hull.get(i).x;
            result[2 * i + 1] = hull.get(i).y;
        }
        return result;
    }

    /**
     * The distance below which points count as coincident. It scales with the size of the shape, but never drops below
     * the spacing between floats at the shape's distance from the origin.
     */
    private static double tolerance(float[] xy) {
        double extent = 0;
        float largest = 0;
        for (int axis = 0; axis < 2; axis++) {
            double min = Double.POSITIVE_INFINITY;
            double max = Double.NEGATIVE_INFINITY;
            for (int i = axis; i < xy.length; i += 2) {
                min = Math.min(min, xy[i]);
                max = Math.max(max, xy[i]);
                largest = Math.max(largest, Math.abs(xy[i]));
            }
            extent = Math.max(extent, max - min);
        }
        return Math.max(RELATIVE_TOLERANCE * extent, TOLERANCE_ULPS * (double) Math.ulp(largest));
    }

    private static List<Point> weld(float[] xy, double tolerance) {
        List<Point> kept = new ArrayList<>();
        for (int i = 0; i < xy.length; i += 2) {
            Point candidate = new Point(xy[i], xy[i + 1]);
            if (kept.stream().noneMatch(point -> point.distance(candidate) <= tolerance)) {
                kept.add(candidate);
            }
        }
        return kept;
    }

    /** Andrew's algorithm: the lower hull from left to right, then the upper hull from right to left. */
    private static List<Point> monotoneChain(List<Point> points) {
        points.sort(Comparator.comparingDouble(Point::x).thenComparingDouble(Point::y));
        List<Point> hull = new ArrayList<>(halfHull(points));
        hull.addAll(halfHull(points.reversed()));
        return hull;
    }

    /** Leaves out the last point, because the other half starts with it. */
    private static List<Point> halfHull(List<Point> points) {
        List<Point> half = new ArrayList<>();
        for (Point point : points) {
            while (half.size() >= 2 && cross(half.get(half.size() - 2), half.getLast(), point) <= 0) {
                half.removeLast();
            }
            half.add(point);
        }
        return half.isEmpty() ? half : half.subList(0, half.size() - 1);
    }

    /** Removes vertices that lie within the tolerance of the line through their neighbours, until none is left. */
    private static void dropCollinear(List<Point> hull, double tolerance) {
        int index = 0;
        int unchanged = 0;
        while (hull.size() >= MIN_VERTICES && unchanged < hull.size()) {
            int size = hull.size();
            index %= size;
            Point previous = hull.get((index + size - 1) % size);
            Point next = hull.get((index + 1) % size);
            if (cross(previous, hull.get(index), next) <= tolerance * previous.distance(next)) {
                hull.remove(index);
                unchanged = 0;
            } else {
                index++;
                unchanged++;
            }
        }
    }

    /** Twice the signed area of triangle abc: positive when it turns counter-clockwise. */
    private static double cross(Point a, Point b, Point c) {
        return ((double) b.x - a.x) * ((double) c.y - a.y) - ((double) b.y - a.y) * ((double) c.x - a.x);
    }

    private record Point(float x, float y) {

        double distance(Point other) {
            return Math.hypot((double) x - other.x, (double) y - other.y);
        }
    }
}
