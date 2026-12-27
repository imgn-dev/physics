package be.imgn.physics.geometry.kernel;

import static org.assertj.core.api.Assertions.assertThat;
import static org.assertj.core.api.Assertions.within;

import org.junit.jupiter.api.Test;

class BoundsTest {

    @Test
    void boundsOfRotatedAndTranslatedPoints() {
        // Entry 0 lies outside the given range and must be ignored.
        float[] xs = {99f, -2f, 2f, 2f, -2f};
        float[] ys = {99f, -1f, -1f, 1f, 1f};
        float[] out = new float[6];
        Bounds.ofPoints(xs, ys, 1, 4, 0.5f, 10f, 20f, 0f, 1f, out, 1);
        assertThat(out).containsExactly(new float[] {0f, 8.5f, 17.5f, 11.5f, 22.5f, 0f}, within(1e-6f));
    }

    @Test
    void touchingBoxesOverlap() {
        float[] boxes = {0f, 0f, 1f, 1f, 1f, 1f, 2f, 2f, 1.1f, 0f, 2f, 1f, 0f, 1.1f, 1f, 2f};
        assertThat(Bounds.overlap(boxes, 0, boxes, 4)).isTrue();
        assertThat(Bounds.overlap(boxes, 4, boxes, 0)).isTrue();
        assertThat(Bounds.overlap(boxes, 0, boxes, 8)).isFalse();
        assertThat(Bounds.overlap(boxes, 8, boxes, 0)).isFalse();
        assertThat(Bounds.overlap(boxes, 0, boxes, 12)).isFalse();
        assertThat(Bounds.overlap(boxes, 12, boxes, 0)).isFalse();
    }

    @Test
    void containment() {
        float[] boxes = {0f, 0f, 4f, 4f, 1f, 0f, 4f, 3f, 1f, 1f, 5f, 2f};
        assertThat(Bounds.contains(boxes, 0, boxes, 0)).isTrue();
        assertThat(Bounds.contains(boxes, 0, boxes, 4)).isTrue();
        assertThat(Bounds.contains(boxes, 4, boxes, 0)).isFalse();
        assertThat(Bounds.contains(boxes, 0, boxes, 8)).isFalse();
    }

    @Test
    void unionMayOverwriteItsInput() {
        float[] boxes = {0f, 1f, 2f, 3f, -1f, 2f, 1f, 5f};
        assertThat(Bounds.unionPerimeter(boxes, 0, boxes, 4)).isEqualTo(14f);
        Bounds.union(boxes, 0, boxes, 4, boxes, 0);
        assertThat(boxes).containsExactly(-1f, 1f, 2f, 5f, -1f, 2f, 1f, 5f);
        assertThat(Bounds.perimeter(boxes, 0)).isEqualTo(14f);
    }

    @Test
    void fattenGrowsAllSidesAndStretchesAlongTheDisplacement() {
        float[] boxes = {0f, 0f, 1f, 1f, 0f, 0f, 0f, 0f};
        Bounds.fatten(boxes, 0, 0.5f, 2f, -3f, boxes, 4);
        assertThat(boxes).containsExactly(0f, 0f, 1f, 1f, -0.5f, -3.5f, 3.5f, 1.5f);
    }
}
