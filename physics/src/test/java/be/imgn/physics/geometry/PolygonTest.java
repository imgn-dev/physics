package be.imgn.physics.geometry;

import static org.assertj.core.api.Assertions.assertThat;
import static org.assertj.core.api.Assertions.assertThatIllegalArgumentException;

import java.util.Random;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

class PolygonTest {

    private static final Polygon SQUARE = Polygon.box(1f, 1f);

    @Test
    void hullOfClockwiseSquareIsCounterClockwise() {
        assertThat(Polygon.convexHull(-1f, 1f, 1f, 1f, 1f, -1f, -1f, -1f)).isEqualTo(SQUARE);
    }

    @Test
    void hullDropsInteriorPoints() {
        assertThat(Polygon.convexHull(0f, 0f, -1f, 1f, 1f, 1f, 0.5f, 0.2f, 1f, -1f, -1f, -1f))
                .isEqualTo(SQUARE);
    }

    @Test
    void hullMergesNearDuplicates() {
        assertThat(Polygon.convexHull(-1f, -1f, -1f, -1f, 1f, -1f, 1.000001f, -1f, 1f, 1f, -1f, 1f))
                .isEqualTo(SQUARE);
    }

    @Test
    void hullDropsNearlyCollinearPoints() {
        assertThat(Polygon.convexHull(-1f, -1f, 0f, -1.000001f, 1f, -1f, 1f, 0f, 1f, 1f, -1f, 1f))
                .isEqualTo(SQUARE);
    }

    @Test
    void toleranceScalesWithTheShape() {
        assertThat(Polygon.convexHull(0f, 0f, 1e-10f, 0f, 0f, 1e-10f).vertexCount())
                .isEqualTo(3);
        assertThat(Polygon.convexHull(0f, 0f, 1e10f, 0f, 0f, 1e10f).vertexCount())
                .isEqualTo(3);
    }

    @Test
    void randomHullsAreConvexAndContainTheirPoints() {
        Random random = new Random(1);
        for (int run = 0; run < 1000; run++) {
            float[] xy = new float[2 * random.nextInt(4, 40)];
            for (int i = 0; i < xy.length; i++) {
                xy[i] = random.nextFloat(-1f, 1f);
            }
            Polygon hull = Polygon.convexHull(xy);
            assertStrictlyConvex(hull);
            for (int i = 0; i < xy.length; i += 2) {
                assertThat(ShapeOracle.signedDistance(hull, xy[i], xy[i + 1])).isLessThan(1e-4);
            }
        }
    }

    @Test
    void rejectsPointsWithoutArea() {
        assertRejected();
        assertRejected(1f, 1f);
        assertRejected(0f, 0f, 1f, 1f);
        assertRejected(2f, 2f, 2f, 2f, 2f, 2f);
        assertRejected(0f, 0f, 1f, 1f, 2f, 2f, 3f, 3f);
        assertRejected(0f, 0f, 1f, 0f, 0.5f, 1e-7f);
    }

    @ParameterizedTest
    @ValueSource(ints = {1, 5, 7})
    void rejectsOddCoordinateCount(int count) {
        assertRejected(new float[count]);
    }

    @Test
    void doesNotKeepTheCallersArray() {
        float[] xy = {0f, 0f, 1f, 0f, 0f, 1f};
        Polygon polygon = Polygon.convexHull(xy);
        xy[0] = 9f;
        assertThat(polygon).isEqualTo(Polygon.convexHull(0f, 0f, 1f, 0f, 0f, 1f));
        assertThat(polygon).hasSameHashCodeAs(Polygon.convexHull(0f, 0f, 1f, 0f, 0f, 1f));
        assertThat(polygon).isNotEqualTo(SQUARE);
    }

    private static void assertRejected(float... xy) {
        assertThatIllegalArgumentException().isThrownBy(() -> Polygon.convexHull(xy));
    }

    private static void assertStrictlyConvex(Polygon polygon) {
        int count = polygon.vertexCount();
        assertThat(count).isGreaterThanOrEqualTo(3);
        for (int i = 0; i < count; i++) {
            int j = (i + 1) % count;
            int k = (i + 2) % count;
            double abx = (double) polygon.vertexX(j) - polygon.vertexX(i);
            double aby = (double) polygon.vertexY(j) - polygon.vertexY(i);
            double bcx = (double) polygon.vertexX(k) - polygon.vertexX(j);
            double bcy = (double) polygon.vertexY(k) - polygon.vertexY(j);
            assertThat(abx * bcy - aby * bcx).isPositive();
        }
    }
}
