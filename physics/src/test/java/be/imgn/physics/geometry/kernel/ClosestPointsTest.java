package be.imgn.physics.geometry.kernel;

import static org.assertj.core.api.Assertions.assertThat;
import static org.assertj.core.api.Assertions.within;

import be.imgn.physics.geometry.Polygon;
import be.imgn.physics.geometry.RandomShapes;
import be.imgn.physics.geometry.ShapeOracle;
import java.util.Random;
import org.junit.jupiter.api.Test;

class ClosestPointsTest {

    private final float[] out = new float[4];

    @Test
    void pointOnSegment() {
        assertThat(ClosestPoints.onSegment(1f, 5f, 0f, 0f, 4f, 0f)).isEqualTo(0.25f);
        assertThat(ClosestPoints.onSegment(-1f, 5f, 0f, 0f, 4f, 0f)).isZero();
        assertThat(ClosestPoints.onSegment(9f, 5f, 0f, 0f, 4f, 0f)).isEqualTo(1f);
    }

    @Test
    void segmentsWithoutLength() {
        assertThat(ClosestPoints.onSegment(1f, 1f, 2f, 2f, 2f, 2f)).isZero();
        assertThat(ClosestPoints.onSegment(1f, 1f, 0f, 0f, 1e-30f, 0f)).isZero();

        assertThat(ClosestPoints.betweenSegments(0f, 0f, 0f, 0f, 3f, 4f, 3f, 4f, out))
                .isEqualTo(25f);
        assertThat(out).containsExactly(0f, 0f, 3f, 4f);

        assertThat(ClosestPoints.betweenSegments(1f, 1f, 1f, 1f, 1f, 1f, 1f, 1f, out))
                .isZero();
        assertThat(out).containsExactly(1f, 1f, 1f, 1f);
    }

    @Test
    void crossingSegments() {
        assertThat(ClosestPoints.betweenSegments(-1f, 0f, 3f, 0f, 1f, -2f, 1f, 2f, out))
                .isZero();
        assertThat(out).containsExactly(1f, 0f, 1f, 0f);
    }

    @Test
    void parallelAndCollinearSegments() {
        assertThat(ClosestPoints.betweenSegments(0f, 0f, 4f, 0f, 1f, 2f, 3f, 2f, out))
                .isEqualTo(4f);
        assertThat(ClosestPoints.betweenSegments(0f, 0f, 1f, 0f, 3f, 0f, 5f, 0f, out))
                .isEqualTo(4f);
        assertThat(out).containsExactly(1f, 0f, 3f, 0f);
    }

    /** Compares with the minimum over samples of one segment, each measured exactly against the other. */
    @Test
    void randomSegmentsMatchSampling() {
        Random random = new Random(3);
        for (int run = 0; run < 5000; run++) {
            float[] s = new float[8];
            for (int i = 0; i < s.length; i++) {
                s[i] = random.nextFloat(-1f, 1f);
            }
            double sampled = Double.POSITIVE_INFINITY;
            for (int i = 0; i <= 500; i++) {
                double t = i / 500.0;
                double x = s[0] + t * (s[2] - s[0]);
                double y = s[1] + t * (s[3] - s[1]);
                sampled = Math.min(sampled, ShapeOracle.toSegment(x, y, s[4], s[5], s[6], s[7]));
            }

            double distance =
                    Math.sqrt(ClosestPoints.betweenSegments(s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7], out));

            // The nearest sample is at most half a sampling step, 2 * sqrt(2) / 1000, from the true closest point.
            assertThat(distance).isBetween(sampled - 0.003, sampled + 1e-5);
            assertThat(Math.hypot(out[0] - out[2], out[1] - out[3])).isCloseTo(distance, within(1e-5));
            assertThat(ShapeOracle.toSegment(out[0], out[1], s[0], s[1], s[2], s[3]))
                    .isLessThan(1e-5);
            assertThat(ShapeOracle.toSegment(out[2], out[3], s[4], s[5], s[6], s[7]))
                    .isLessThan(1e-5);
        }
    }

    @Test
    void randomPointsAgainstPolygons() {
        Random random = new Random(4);
        for (int run = 0; run < 20_000; run++) {
            Polygon polygon = RandomShapes.nextPolygon(random);
            float px = random.nextFloat(-2f, 2f);
            float py = random.nextFloat(-2f, 2f);
            double expected = Math.max(0, ShapeOracle.signedDistance(polygon, px, py));

            double distance = Math.sqrt(ClosestPoints.onPolygon(
                    Vertices.xs(polygon), Vertices.ys(polygon), 1, polygon.vertexCount(), px, py, out));

            assertThat(distance).isCloseTo(expected, within(1e-4));
            assertThat(Math.hypot(out[0] - px, out[1] - py)).isCloseTo(distance, within(1e-5));
            assertThat(ShapeOracle.signedDistance(polygon, out[0], out[1])).isLessThan(1e-5);
        }
    }
}
