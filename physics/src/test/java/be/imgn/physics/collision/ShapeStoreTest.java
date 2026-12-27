package be.imgn.physics.collision;

import static org.assertj.core.api.Assertions.assertThat;
import static org.assertj.core.api.Assertions.within;

import be.imgn.physics.geometry.Capsule;
import be.imgn.physics.geometry.Circle;
import be.imgn.physics.geometry.Polygon;
import be.imgn.physics.geometry.RandomShapes;
import be.imgn.physics.geometry.Shape;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.Random;
import java.util.TreeMap;
import org.junit.jupiter.api.Test;

class ShapeStoreTest {

    private final ShapeStore store = new ShapeStore(1);

    @Test
    void polygonHasOutwardUnitNormals() {
        int box = store.add(Polygon.box(1f, 2f));
        int start = store.vertexStart(box);
        assertThat(store.vertexCount(box)).isEqualTo(4);
        assertThat(store.radius(box)).isZero();
        float[] expected = {0f, -1f, 1f, 0f, 0f, 1f, -1f, 0f};
        for (int i = 0; i < 4; i++) {
            assertThat(store.normalX()[start + i]).isCloseTo(expected[2 * i], within(0f));
            assertThat(store.normalY()[start + i]).isCloseTo(expected[2 * i + 1], within(0f));
        }
    }

    @Test
    void capsuleWithoutLengthBecomesCircle() {
        assertThat(store.vertexCount(store.add(Capsule.of(1f, 1f, 1f, 1f, 1f)))).isEqualTo(1);
        assertThat(store.vertexCount(store.add(Capsule.of(0f, 0f, 1e-30f, 0f, 1f))))
                .isEqualTo(1);
        assertThat(store.vertexCount(store.add(Capsule.of(0f, 0f, 1f, 0f, 1f)))).isEqualTo(2);
    }

    @Test
    void tinyPolygonHasUnitNormals() {
        int shape = store.add(Polygon.box(1e-25f, 1e-25f));
        assertThat(store.normalY()[store.vertexStart(shape)]).isEqualTo(-1f);
    }

    @Test
    void contentsSurviveAdditionsAndRemovals() {
        Random random = new Random(7);
        Map<Integer, Shape> expected = new TreeMap<>();
        for (int i = 0; i < 5000; i++) {
            if (expected.size() < 50 || random.nextBoolean()) {
                Shape shape = RandomShapes.next(random);
                assertThat(expected.put(store.add(shape), shape)).isNull();
            }
            if (expected.size() > 60) {
                List<Integer> indices = new ArrayList<>(expected.keySet());
                int removed = indices.get(random.nextInt(indices.size()));
                expected.remove(removed);
                store.remove(removed);
            }
            if (i % 50 == 0) {
                expected.forEach(this::assertStored);
            }
        }
        // Without compaction, 5000 shapes would need far more.
        assertThat(store.vertexX().length).isLessThan(2000);
    }

    private void assertStored(int index, Shape shape) {
        int start = store.vertexStart(index);
        switch (shape) {
            case Circle c -> {
                assertThat(store.radius(index)).isEqualTo(c.radius());
                assertVertex(start, c.centerX(), c.centerY());
            }
            case Capsule c -> {
                assertThat(store.radius(index)).isEqualTo(c.radius());
                assertVertex(start, c.x1(), c.y1());
                assertVertex(start + 1, c.x2(), c.y2());
            }
            case Polygon p -> {
                assertThat(store.vertexCount(index)).isEqualTo(p.vertexCount());
                for (int i = 0; i < p.vertexCount(); i++) {
                    assertVertex(start + i, p.vertexX(i), p.vertexY(i));
                }
            }
        }
    }

    private void assertVertex(int index, float x, float y) {
        assertThat(store.vertexX()[index]).isEqualTo(x);
        assertThat(store.vertexY()[index]).isEqualTo(y);
    }
}
