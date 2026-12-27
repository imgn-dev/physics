package be.imgn.physics.geometry;

import static org.assertj.core.api.Assertions.assertThatIllegalArgumentException;

import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

class ShapeTest {

    @ParameterizedTest
    @ValueSource(floats = {0f, -1f, Float.NaN, Float.POSITIVE_INFINITY})
    void rejectsInvalidSizes(float size) {
        assertThatIllegalArgumentException().isThrownBy(() -> Circle.of(size));
        assertThatIllegalArgumentException().isThrownBy(() -> Capsule.of(0f, 0f, 1f, 0f, size));
        assertThatIllegalArgumentException().isThrownBy(() -> Polygon.box(size, 1f));
        assertThatIllegalArgumentException().isThrownBy(() -> Polygon.box(1f, size));
    }

    @ParameterizedTest
    @ValueSource(floats = {Float.NaN, Float.POSITIVE_INFINITY})
    void rejectsNonFinitePositions(float position) {
        assertThatIllegalArgumentException().isThrownBy(() -> Circle.of(position, 0f, 1f));
        assertThatIllegalArgumentException().isThrownBy(() -> Circle.of(0f, position, 1f));
        assertThatIllegalArgumentException().isThrownBy(() -> Capsule.of(position, 0f, 0f, 0f, 1f));
        assertThatIllegalArgumentException().isThrownBy(() -> Capsule.of(0f, position, 0f, 0f, 1f));
        assertThatIllegalArgumentException().isThrownBy(() -> Capsule.of(0f, 0f, position, 0f, 1f));
        assertThatIllegalArgumentException().isThrownBy(() -> Capsule.of(0f, 0f, 0f, position, 1f));
        assertThatIllegalArgumentException().isThrownBy(() -> Polygon.convexHull(0f, 0f, 1f, 0f, 0f, position));
    }
}
