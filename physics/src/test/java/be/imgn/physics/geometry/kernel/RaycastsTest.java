package be.imgn.physics.geometry.kernel;

import static org.assertj.core.api.Assertions.assertThat;
import static org.assertj.core.api.Assertions.within;

import be.imgn.physics.geometry.Capsule;
import be.imgn.physics.geometry.Circle;
import be.imgn.physics.geometry.Polygon;
import be.imgn.physics.geometry.RandomShapes;
import be.imgn.physics.geometry.Shape;
import be.imgn.physics.geometry.ShapeOracle;
import java.util.List;
import java.util.Random;
import org.junit.jupiter.api.Test;

class RaycastsTest {

    private static final List<Shape> UNIT_SHAPES = List.of(
            Circle.of(1f), Capsule.of(-1f, 0f, 1f, 0f, 1f), Capsule.of(0f, 0f, 0f, 0f, 1f), Polygon.box(1f, 1f));

    private final float[] out = new float[Raycasts.RESULT_SIZE];

    @Test
    void hitsFromAbove() {
        for (Shape shape : UNIT_SHAPES) {
            assertThat(cast(shape, 0f, 3f, 0f, -4f)).as("%s", shape).isTrue();
            assertThat(out).as("%s", shape).containsExactly(new float[] {0.5f, 0f, 1f}, within(1e-6f));
        }
    }

    @Test
    void hitsCapsuleCap() {
        assertThat(cast(Capsule.of(-1f, 0f, 1f, 0f, 1f), 4f, 0f, -4f, 0f)).isTrue();
        assertThat(out).containsExactly(new float[] {0.5f, 1f, 0f}, within(1e-6f));
    }

    @Test
    void missesWhenTooShortPointingAwayInsideOrWithoutLength() {
        for (Shape shape : UNIT_SHAPES) {
            assertThat(cast(shape, 0f, 3f, 0f, -1.9f)).as("short, %s", shape).isFalse();
            assertThat(cast(shape, 0f, 3f, 0f, 4f)).as("away, %s", shape).isFalse();
            assertThat(cast(shape, 0f, 3f, 4f, 0f)).as("parallel, %s", shape).isFalse();
            assertThat(cast(shape, 0f, 0f, 0f, 4f)).as("inside, %s", shape).isFalse();
            assertThat(cast(shape, 0f, 3f, 0f, 0f))
                    .as("zero length outside, %s", shape)
                    .isFalse();
            assertThat(cast(shape, 0f, 0f, 0f, 0f))
                    .as("zero length inside, %s", shape)
                    .isFalse();
        }
        assertThat(out).containsOnly(0f);
    }

    @Test
    void circleHitStaysPreciseFromFarAway() {
        assertThat(cast(Circle.of(1f), 10_000f, 0.5f, -20_000f, 0f)).isTrue();
        assertThat(out[Raycasts.NORMAL_Y]).isCloseTo(0.5f, within(1e-3f));
    }

    /** Walks along each ray and compares with the first sample inside the shape. */
    @Test
    void randomRaysMatchSampling() {
        Random random = new Random(2);
        int hits = 0;
        for (int run = 0; run < 20_000; run++) {
            Shape shape = RandomShapes.next(random);
            float ox = random.nextFloat(-3f, 3f);
            float oy = random.nextFloat(-3f, 3f);
            float dx = random.nextFloat(-6f, 6f);
            float dy = random.nextFloat(-6f, 6f);
            boolean startsInside = ShapeOracle.signedDistance(shape, ox, oy) < 0;
            boolean hit = cast(shape, ox, oy, dx, dy);
            String description = shape + " from " + ox + "," + oy + " along " + dx + "," + dy;
            if (startsInside) {
                assertThat(hit).as(description).isFalse();
                continue;
            }
            double end = hit ? out[Raycasts.FRACTION] : 1;
            for (int i = 0; i <= 50; i++) {
                double t = end * i / 50;
                assertThat(ShapeOracle.signedDistance(shape, ox + t * dx, oy + t * dy))
                        .as(description)
                        .isGreaterThan(-1e-4);
            }
            if (hit) {
                hits++;
                assertHitOnSurface(shape, ox + end * dx, oy + end * dy, description);
            }
        }
        assertThat(hits).isGreaterThan(2000);
    }

    private void assertHitOnSurface(Shape shape, double x, double y, String description) {
        double nx = out[Raycasts.NORMAL_X];
        double ny = out[Raycasts.NORMAL_Y];
        assertThat(ShapeOracle.signedDistance(shape, x, y)).as(description).isCloseTo(0, within(1e-4));
        assertThat(Math.hypot(nx, ny)).as(description).isCloseTo(1, within(1e-5));
        // Moving along an outward unit normal increases the distance by the same amount.
        assertThat(ShapeOracle.signedDistance(shape, x + 0.1 * nx, y + 0.1 * ny))
                .as(description)
                .isCloseTo(0.1, within(1e-3));
    }

    private boolean cast(Shape shape, float ox, float oy, float dx, float dy) {
        return switch (shape) {
            case Circle c -> Raycasts.circle(c.centerX(), c.centerY(), c.radius(), ox, oy, dx, dy, out);
            case Capsule c -> Raycasts.capsule(c.x1(), c.y1(), c.x2(), c.y2(), c.radius(), ox, oy, dx, dy, out);
            case Polygon p -> Raycasts.polygon(Vertices.xs(p), Vertices.ys(p), 1, p.vertexCount(), ox, oy, dx, dy, out);
        };
    }
}
