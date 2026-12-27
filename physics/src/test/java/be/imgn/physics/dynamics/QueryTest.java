package be.imgn.physics.dynamics;

import static org.assertj.core.api.Assertions.assertThat;
import static org.assertj.core.api.Assertions.assertThatIllegalArgumentException;
import static org.assertj.core.api.Assertions.within;

import be.imgn.physics.geometry.Capsule;
import be.imgn.physics.geometry.Circle;
import be.imgn.physics.geometry.Polygon;
import be.imgn.physics.geometry.RandomShapes;
import be.imgn.physics.geometry.Shape;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Random;
import org.junit.jupiter.api.Test;

class QueryTest {

    private static final Material PLAIN = new Material();

    private final World world = new World(new WorldConfig());
    private final RaycastHit hit = new RaycastHit();

    @Test
    void raycastFindsTheNearestShape() {
        add(world, Circle.of(1f), 0f, 0f, 0f, BodyType.DYNAMIC);
        int near = add(world, Polygon.box(1f, 1f), 0f, 5f, (float) Math.PI / 4, BodyType.STATIC);
        add(world, Circle.of(1f), 0f, -5f, 0f, BodyType.STATIC);
        assertThat(world.raycast(0.5f, 10f, 0f, -20f, hit)).isTrue();
        assertThat(hit.shape()).isEqualTo(near);
        double top = 5 + Math.sqrt(2) - 0.5;
        assertThat(hit.x()).isCloseTo(0.5f, within(1e-5f));
        assertThat((double) hit.y()).isCloseTo(top, within(1e-5));
        assertThat((double) hit.fraction()).isCloseTo((10 - top) / 20, within(1e-6));
        assertThat((double) hit.normalX()).isCloseTo(Math.sqrt(0.5), within(1e-6));
        assertThat((double) hit.normalY()).isCloseTo(Math.sqrt(0.5), within(1e-6));
    }

    @Test
    void raycastWithoutHitLeavesTheResultAlone() {
        add(world, Capsule.of(-1f, 0f, 1f, 0f, 0.5f), 0f, 0f, 0f, BodyType.DYNAMIC);
        assertThat(world.raycast(0f, 5f, 0f, -4f, hit)).isFalse();
        assertThat(world.raycast(0f, 0f, 0f, 5f, hit)).isFalse();
        assertThat(world.raycast(0f, 5f, 0f, 0f, hit)).isFalse();
        assertThat(hit.shape()).isZero();
    }

    @Test
    void queriesSeeChangesWithoutAStep() {
        int shape = add(world, Circle.of(1f), 0f, 0f, 0f, BodyType.DYNAMIC);
        world.setTransform(world.shapeBody(shape), 50f, 0f, 0f);
        assertThat(world.raycast(0f, 5f, 0f, -10f, hit)).isFalse();
        assertThat(world.raycast(50f, 5f, 0f, -10f, hit)).isTrue();
        world.removeShape(shape);
        assertThat(world.raycast(50f, 5f, 0f, -10f, hit)).isFalse();
        assertThat(world.overlapAabb(-100f, -100f, 100f, 100f, new int[1])).isZero();
    }

    @Test
    void overlapUsesTheExactBoundingBox() {
        int[] out = new int[2];
        int shape = add(world, Circle.of(1f), 0f, 0f, 0f, BodyType.DYNAMIC);
        assertThat(world.overlapAabb(1.001f, 0f, 2f, 2f, out)).isZero();
        assertThat(world.overlapAabb(0.999f, 0f, 2f, 2f, out)).isEqualTo(1);
        assertThat(out).containsExactly(shape, 0);
        add(world, Circle.of(1f), 1f, 0f, 0f, BodyType.STATIC);
        assertThat(world.overlapAabb(0f, 0f, 0f, 0f, new int[1])).isEqualTo(2);
    }

    /** Each random query on a full world must match asking worlds that contain just one of the shapes. */
    @Test
    void randomQueriesMatchBruteForce() {
        Random random = new Random(13);
        List<World> singles = new ArrayList<>();
        List<Integer> shapes = new ArrayList<>();
        for (int i = 0; i < 200; i++) {
            Shape shape = RandomShapes.next(random);
            float x = random.nextFloat(-20f, 20f);
            float y = random.nextFloat(-20f, 20f);
            float angle = random.nextFloat(-3f, 3f);
            BodyType type = random.nextBoolean() ? BodyType.STATIC : BodyType.DYNAMIC;
            shapes.add(add(world, shape, x, y, angle, type));
            World single = new World(new WorldConfig().initialCapacity(1));
            add(single, shape, x, y, angle, type);
            singles.add(single);
        }
        int hits = 0;
        int[] found = new int[200];
        for (int run = 0; run < 3000; run++) {
            float x = random.nextFloat(-25f, 25f);
            float y = random.nextFloat(-25f, 25f);
            float dx = random.nextFloat(-30f, 30f);
            float dy = random.nextFloat(-30f, 30f);
            int nearest = 0;
            float fraction = Float.POSITIVE_INFINITY;
            List<Integer> overlapping = new ArrayList<>();
            float right = x + Math.abs(dx) / 5;
            float top = y + Math.abs(dy) / 5;
            for (int i = 0; i < singles.size(); i++) {
                if (singles.get(i).raycast(x, y, dx, dy, hit) && hit.fraction() < fraction) {
                    fraction = hit.fraction();
                    nearest = shapes.get(i);
                }
                if (singles.get(i).overlapAabb(x, y, right, top, found) == 1) {
                    overlapping.add(shapes.get(i));
                }
            }
            assertThat(world.raycast(x, y, dx, dy, hit)).isEqualTo(nearest != 0);
            if (nearest != 0) {
                hits++;
                assertThat(hit.shape()).isEqualTo(nearest);
                assertThat(hit.fraction()).isEqualTo(fraction);
            }
            int count = world.overlapAabb(x, y, right, top, found);
            assertThat(Arrays.stream(found, 0, count).boxed()).containsExactlyInAnyOrderElementsOf(overlapping);
        }
        assertThat(hits).isGreaterThan(1000);
    }

    @Test
    void rejectsInvalidArguments() {
        assertThatIllegalArgumentException().isThrownBy(() -> world.raycast(Float.NaN, 0f, 0f, 0f, hit));
        assertThatIllegalArgumentException().isThrownBy(() -> world.raycast(0f, 0f, Float.POSITIVE_INFINITY, 0f, hit));
        assertThatIllegalArgumentException().isThrownBy(() -> world.overlapAabb(0f, 0f, -1f, 0f, new int[1]));
        assertThatIllegalArgumentException().isThrownBy(() -> world.overlapAabb(0f, Float.NaN, 1f, 0f, new int[1]));
    }

    private static int add(World world, Shape shape, float x, float y, float angle, BodyType type) {
        int body = world.createBody(new BodyDef().type(type).position(x, y).angle(angle));
        return world.addShape(body, shape, PLAIN);
    }
}
