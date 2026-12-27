package be.imgn.physics.math;

import static org.assertj.core.api.Assertions.assertThat;

import org.junit.jupiter.api.Test;

class VectorsTest {

    @Test
    void dotAndCross() {
        assertThat(Vectors.dot(1f, 2f, 3f, 4f)).isEqualTo(11f);
        assertThat(Vectors.cross(1f, 0f, 0f, 1f)).isEqualTo(1f);
        assertThat(Vectors.cross(0f, 1f, 1f, 0f)).isEqualTo(-1f);
    }

    @Test
    void length() {
        assertThat(Vectors.length(3f, -4f)).isEqualTo(5f);
        assertThat(Vectors.length(0f, 0f)).isZero();
    }

    @Test
    void positiveAnglesRotateCounterClockwise() {
        assertThat(Vectors.rotateX(0f, 1f, 2f, 3f)).isEqualTo(-3f);
        assertThat(Vectors.rotateY(0f, 1f, 2f, 3f)).isEqualTo(2f);
    }
}
