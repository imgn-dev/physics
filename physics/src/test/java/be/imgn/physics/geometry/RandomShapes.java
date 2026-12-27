package be.imgn.physics.geometry;

import java.util.random.RandomGenerator;

/** Random shapes of about unit size near the origin. */
public final class RandomShapes {

    private RandomShapes() {}

    public static Shape next(RandomGenerator random) {
        return switch (random.nextInt(3)) {
            case 0 -> Circle.of(coordinate(random), coordinate(random), random.nextFloat(0.1f, 1f));
            case 1 ->
                Capsule.of(
                        coordinate(random),
                        coordinate(random),
                        coordinate(random),
                        coordinate(random),
                        random.nextFloat(0.1f, 1f));
            default -> nextPolygon(random);
        };
    }

    public static Polygon nextPolygon(RandomGenerator random) {
        float[] xy = new float[2 * random.nextInt(4, 12)];
        for (int i = 0; i < xy.length; i++) {
            xy[i] = coordinate(random);
        }
        return Polygon.convexHull(xy);
    }

    private static float coordinate(RandomGenerator random) {
        return random.nextFloat(-1f, 1f);
    }
}
