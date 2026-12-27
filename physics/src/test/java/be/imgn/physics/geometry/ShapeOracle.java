package be.imgn.physics.geometry;

/** Slow double-precision geometry, written independently of the production code, to check it against. */
public final class ShapeOracle {

    private ShapeOracle() {}

    /** Distance from a point to a shape's boundary: negative inside, positive outside. */
    public static double signedDistance(Shape shape, double x, double y) {
        return switch (shape) {
            case Circle c -> Math.hypot(x - c.centerX(), y - c.centerY()) - c.radius();
            case Capsule c -> toSegment(x, y, c.x1(), c.y1(), c.x2(), c.y2()) - c.radius();
            case Polygon p -> toPolygon(p, x, y);
        };
    }

    public static double toSegment(double x, double y, double ax, double ay, double bx, double by) {
        double squaredLength = (bx - ax) * (bx - ax) + (by - ay) * (by - ay);
        double t = squaredLength == 0 ? 0 : ((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / squaredLength;
        t = Math.clamp(t, 0.0, 1.0);
        return Math.hypot(x - ax - t * (bx - ax), y - ay - t * (by - ay));
    }

    private static double toPolygon(Polygon polygon, double x, double y) {
        double distance = Double.POSITIVE_INFINITY;
        boolean inside = true;
        for (int i = 0; i < polygon.vertexCount(); i++) {
            int j = (i + 1) % polygon.vertexCount();
            double ax = polygon.vertexX(i);
            double ay = polygon.vertexY(i);
            double bx = polygon.vertexX(j);
            double by = polygon.vertexY(j);
            distance = Math.min(distance, toSegment(x, y, ax, ay, bx, by));
            inside &= (bx - ax) * (y - ay) - (by - ay) * (x - ax) >= 0;
        }
        return inside ? -distance : distance;
    }
}
