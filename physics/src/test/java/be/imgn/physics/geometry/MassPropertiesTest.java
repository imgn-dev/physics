package be.imgn.physics.geometry;

import static org.assertj.core.api.Assertions.assertThat;
import static org.assertj.core.api.Assertions.assertThatIllegalArgumentException;
import static org.assertj.core.api.Assertions.within;

import java.util.Random;
import org.assertj.core.data.Percentage;
import org.junit.jupiter.api.RepeatedTest;
import org.junit.jupiter.api.RepetitionInfo;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

class MassPropertiesTest {

    private static final Percentage PRECISE = Percentage.withPercentage(0.001);

    @Test
    void circle() {
        MassProperties result = Circle.of(3f, -4f, 2f).massProperties(5f);
        assertThat(result.mass()).isCloseTo((float) (20 * Math.PI), PRECISE);
        assertThat(result.centerX()).isEqualTo(3f);
        assertThat(result.centerY()).isEqualTo(-4f);
        assertThat(result.inertia()).isCloseTo((float) (40 * Math.PI), PRECISE);
    }

    @Test
    void box() {
        MassProperties result = Polygon.box(1f, 2f).massProperties(3f);
        assertThat(result.mass()).isCloseTo(24f, PRECISE);
        assertThat(result.centerX()).isCloseTo(0f, within(1e-6f));
        assertThat(result.centerY()).isCloseTo(0f, within(1e-6f));
        // m (w^2 + h^2) / 12
        assertThat(result.inertia()).isCloseTo(40f, PRECISE);
    }

    @Test
    void zeroLengthCapsuleEqualsCircle() {
        MassProperties capsule = Capsule.of(1f, 2f, 1f, 2f, 0.5f).massProperties(2f);
        assertThat(capsule).isEqualTo(Circle.of(1f, 2f, 0.5f).massProperties(2f));
    }

    @Test
    void inertiaDoesNotDependOnPosition() {
        MassProperties near = Polygon.convexHull(0f, 0f, 1f, 0f, 0f, 1f).massProperties(1f);
        MassProperties far =
                Polygon.convexHull(1000f, 1000f, 1001f, 1000f, 1000f, 1001f).massProperties(1f);
        assertThat(far.mass()).isCloseTo(near.mass(), PRECISE);
        assertThat(far.inertia()).isCloseTo(near.inertia(), PRECISE);
    }

    /** Compares the closed formulas with a sum over a fine grid. */
    @RepeatedTest(20)
    void matchesNumericalIntegration(RepetitionInfo info) {
        Shape shape = RandomShapes.next(new Random(info.getCurrentRepetition()));
        double step = 0.005;
        double area = 0;
        double sumX = 0;
        double sumY = 0;
        double sumSquares = 0;
        for (double x = -2 + step / 2; x < 2; x += step) {
            for (double y = -2 + step / 2; y < 2; y += step) {
                if (ShapeOracle.signedDistance(shape, x, y) <= 0) {
                    area += step * step;
                    sumX += x * step * step;
                    sumY += y * step * step;
                    sumSquares += (x * x + y * y) * step * step;
                }
            }
        }
        double centerX = sumX / area;
        double centerY = sumY / area;
        double inertia = sumSquares - area * (centerX * centerX + centerY * centerY);

        MassProperties result = shape.massProperties(2f);
        assertThat((double) result.mass()).isCloseTo(2 * area, Percentage.withPercentage(1));
        assertThat((double) result.centerX()).isCloseTo(centerX, within(0.005));
        assertThat((double) result.centerY()).isCloseTo(centerY, within(0.005));
        assertThat((double) result.inertia()).isCloseTo(2 * inertia, Percentage.withPercentage(2));
    }

    @ParameterizedTest
    @ValueSource(floats = {0f, -1f, Float.NaN, Float.POSITIVE_INFINITY})
    void rejectsInvalidDensity(float density) {
        assertThatIllegalArgumentException().isThrownBy(() -> Circle.of(1f).massProperties(density));
        assertThatIllegalArgumentException()
                .isThrownBy(() -> Capsule.of(0f, 0f, 1f, 0f, 1f).massProperties(density));
        assertThatIllegalArgumentException()
                .isThrownBy(() -> Polygon.box(1f, 1f).massProperties(density));
    }

    @ParameterizedTest
    @ValueSource(floats = {1e-30f, 1e30f})
    void rejectsShapesWhoseMassDoesNotFit(float size) {
        assertThatIllegalArgumentException().isThrownBy(() -> Circle.of(size).massProperties(1f));
        assertThatIllegalArgumentException()
                .isThrownBy(() -> Polygon.box(size, size).massProperties(1f));
    }
}
