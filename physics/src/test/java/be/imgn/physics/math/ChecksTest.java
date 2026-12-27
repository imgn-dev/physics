package be.imgn.physics.math;

import static org.assertj.core.api.Assertions.assertThat;
import static org.assertj.core.api.Assertions.assertThatIllegalArgumentException;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

class ChecksTest {

    @Test
    void returnsValidValues() {
        assertThat(Checks.finite(-1f, "x")).isEqualTo(-1f);
        assertThat(Checks.positive(Float.MIN_VALUE, "x")).isEqualTo(Float.MIN_VALUE);
    }

    @ParameterizedTest
    @ValueSource(floats = {Float.NaN, Float.POSITIVE_INFINITY, Float.NEGATIVE_INFINITY})
    void rejectsNonFiniteValues(float value) {
        assertThatIllegalArgumentException()
                .isThrownBy(() -> Checks.finite(value, "x"))
                .withMessageContaining("x");
        assertThatIllegalArgumentException().isThrownBy(() -> Checks.positive(value, "x"));
    }

    @ParameterizedTest
    @ValueSource(floats = {0f, -0f, -1f})
    void positiveRejectsZeroAndNegativeValues(float value) {
        assertThatIllegalArgumentException().isThrownBy(() -> Checks.positive(value, "x"));
    }
}
