package be.imgn.physics.collision;

import static org.assertj.core.api.Assertions.assertThat;
import static org.assertj.core.api.Assertions.within;

import be.imgn.physics.geometry.Capsule;
import be.imgn.physics.geometry.Circle;
import be.imgn.physics.geometry.Polygon;
import be.imgn.physics.geometry.RandomShapes;
import be.imgn.physics.geometry.Shape;
import be.imgn.physics.geometry.ShapeOracle;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import org.junit.jupiter.api.Test;

class NarrowPhaseTest {

    private static final Shape BOX = Polygon.box(1f, 1f);
    private static final Shape CAPSULE = Capsule.of(-1f, 0f, 1f, 0f, 0.5f);
    private static final Shape CIRCLE = Circle.of(1f);
    private static final double EPSILON = 1e-3;

    private final Manifold manifold = new Manifold();

    @Test
    void circles() {
        collide(CIRCLE, at(10f, 0f, 0f), CIRCLE, at(11.5f, 0f, 0f));
        assertThat(manifold.pointCount()).isEqualTo(1);
        assertNormal(1f, 0f);
        assertPoint(0, 0.75f, 0f, -0.5f);
    }

    @Test
    void boxOnBoxHasTwoPoints() {
        collide(BOX, at(0f, 0f, 0f), BOX, at(0.5f, 1.9f, 0f));
        assertThat(manifold.pointCount()).isEqualTo(2);
        assertNormal(0f, 1f);
        int left = manifold.pointX(0) < manifold.pointX(1) ? 0 : 1;
        assertPoint(left, -0.5f, 0.95f, -0.1f);
        assertPoint(1 - left, 1f, 0.95f, -0.1f);
    }

    @Test
    void capsuleLyingOnBoxHasTwoPoints() {
        collide(BOX, at(0f, 0f, 0f), CAPSULE, at(0.5f, 1.5f, 0f));
        assertThat(manifold.pointCount()).isEqualTo(2);
        assertNormal(0f, 1f);
    }

    @Test
    void alignedCapsulesHaveTwoPoints() {
        collide(CAPSULE, at(0f, 0f, 0f), CAPSULE, at(0f, 1f, 0f));
        assertThat(manifold.pointCount()).isEqualTo(2);
        assertNormal(0f, 1f);
    }

    @Test
    void capsulesOnTheSameLineTouchAtTheirCaps() {
        collide(CAPSULE, at(0f, 0f, 0f), CAPSULE, at(2.9f, 0f, 0f));
        assertThat(manifold.pointCount()).isEqualTo(1);
        assertNormal(1f, 0f);
        assertPoint(0, 1.45f, 0f, -0.1f);
        collide(CAPSULE, at(0f, 0f, 0f), CAPSULE, at(3.1f, 0f, 0f));
        assertThat(manifold.pointCount()).isZero();
    }

    @Test
    void nearbyShapesGetSpeculativePoints() {
        collide(BOX, at(0f, 0f, 0f), BOX, at(0f, 2.01f, 0f));
        assertThat(manifold.pointCount()).isEqualTo(2);
        assertThat(manifold.separation(0)).isCloseTo(0.01f, within(1e-5f));
        collide(BOX, at(0f, 0f, 0f), BOX, at(0f, 2.03f, 0f));
        assertThat(manifold.pointCount()).isZero();
    }

    @Test
    void coincidentShapesHaveFiniteContacts() {
        List<Shape> shapes = List.of(CIRCLE, CAPSULE, BOX, Capsule.of(0f, 0f, 0f, 0f, 1f));
        for (Shape a : shapes) {
            for (Shape b : shapes) {
                collide(a, at(3f, 4f, 1f), b, at(3f, 4f, 1f));
                assertThat(manifold.pointCount()).as("%s, %s", a, b).isPositive();
                assertValidManifold(a, at(3f, 4f, 1f), b, at(3f, 4f, 1f), a + ", " + b);
            }
        }
    }

    @Test
    void contactsStayPreciseFarFromTheOrigin() {
        collide(BOX, at(4096f, 4096f, 0f), BOX, at(4096.5f, 4097.875f, 0f));
        assertThat(manifold.pointCount()).isEqualTo(2);
        assertThat(manifold.separation(0)).isEqualTo(-0.125f);
    }

    /** Rocking and sliding a resting box must not change the features, even when the reference edge changes. */
    @Test
    void featuresPersistWhileABoxRocksAndSlides() {
        collide(BOX, at(0f, 0f, 0f), BOX, at(0.3f, 1.99f, 0f));
        assertThat(manifold.pointCount()).isEqualTo(2);
        List<Integer> expected = features();
        assertThat(expected).doesNotHaveDuplicates();
        for (int i = 0; i <= 100; i++) {
            float angle = 0.004f * (float) Math.sin(i);
            collide(BOX, at(0f, 0f, 0.5f * angle), BOX, at(0.3f + 0.005f * i, 1.99f, -angle));
            assertThat(features()).containsExactlyInAnyOrderElementsOf(expected);
        }
    }

    /** Checks distance, normal and points against an independent computation for all combinations of shapes. */
    @Test
    void randomPairsMatchOracle() {
        Random random = new Random(8);
        int touching = 0;
        for (int run = 0; run < 100_000; run++) {
            Shape a = RandomShapes.next(random);
            Shape b = RandomShapes.next(random);
            Pose poseA = at(random.nextFloat(-1f, 1f), random.nextFloat(-1f, 1f), random.nextFloat(-4f, 4f));
            Pose poseB = at(random.nextFloat(-2f, 2f), random.nextFloat(-2f, 2f), random.nextFloat(-4f, 4f));
            String description = "run " + run + ": " + a + " " + poseA + ", " + b + " " + poseB;
            double expected = signedDistance(a, poseA, b, poseB);

            collide(a, poseA, b, poseB);
            if (expected > NarrowPhase.SPECULATIVE_DISTANCE + EPSILON) {
                assertThat(manifold.pointCount()).as(description).isZero();
                continue;
            }
            if (expected > NarrowPhase.SPECULATIVE_DISTANCE - EPSILON) {
                continue;
            }
            touching++;
            assertThat(manifold.pointCount()).as(description).isPositive();
            assertThat(minSeparation()).as(description).isCloseTo(expected, within(EPSILON));
            assertValidManifold(a, poseA, b, poseB, description);

            double nx = manifold.normalX();
            double ny = manifold.normalY();
            collide(b, poseB, a, poseA);
            assertThat(minSeparation()).as(description).isCloseTo(expected, within(EPSILON));
            // Two directions can be equally good when shapes overlap, so the swapped normal is only checked if apart.
            if (expected > EPSILON) {
                assertThat(nx * manifold.normalX() + ny * manifold.normalY())
                        .as(description)
                        .isLessThan(-0.9);
            }
        }
        assertThat(touching).isGreaterThan(20_000);
    }

    private void assertValidManifold(Shape a, Pose poseA, Shape b, Pose poseB, String description) {
        double nx = manifold.normalX();
        double ny = manifold.normalY();
        assertThat(Math.hypot(nx, ny)).as(description).isCloseTo(1, within(1e-5));
        // Moving B along the normal by the deepest penetration must be what separates the shapes.
        double alongNormal =
                separationAlong(nx, ny, corePoints(a, poseA), corePoints(b, poseB)) - radius(a) - radius(b);
        assertThat(alongNormal).as(description).isCloseTo(signedDistance(a, poseA, b, poseB), within(EPSILON));
        for (int i = 0; i < manifold.pointCount(); i++) {
            double x = (double) poseA.x + manifold.pointX(i);
            double y = (double) poseA.y + manifold.pointY(i);
            // The point is halfway between two surface points, one of each shape, that are this far apart.
            double limit = Math.abs(manifold.separation(i)) / 2 + EPSILON;
            assertThat(distanceTo(a, poseA, x, y)).as(description).isLessThan(limit);
            assertThat(distanceTo(b, poseB, x, y)).as(description).isLessThan(limit);
        }
    }

    private void collide(Shape a, Pose poseA, Shape b, Pose poseB) {
        ShapeStore store = new ShapeStore(2);
        int indexA = store.add(a);
        int indexB = store.add(b);
        new NarrowPhase(store)
                .collide(
                        indexA,
                        poseA.x,
                        poseA.y,
                        poseA.cos(),
                        poseA.sin(),
                        indexB,
                        poseB.x,
                        poseB.y,
                        poseB.cos(),
                        poseB.sin(),
                        manifold);
    }

    private void assertNormal(float x, float y) {
        assertThat(manifold.normalX()).isCloseTo(x, within(1e-5f));
        assertThat(manifold.normalY()).isCloseTo(y, within(1e-5f));
    }

    private void assertPoint(int index, float x, float y, float separation) {
        assertThat(manifold.pointX(index)).isCloseTo(x, within(1e-5f));
        assertThat(manifold.pointY(index)).isCloseTo(y, within(1e-5f));
        assertThat(manifold.separation(index)).isCloseTo(separation, within(1e-5f));
    }

    private double minSeparation() {
        double result = Double.POSITIVE_INFINITY;
        for (int i = 0; i < manifold.pointCount(); i++) {
            result = Math.min(result, manifold.separation(i));
        }
        return result;
    }

    private List<Integer> features() {
        List<Integer> result = new ArrayList<>();
        for (int i = 0; i < manifold.pointCount(); i++) {
            result.add(manifold.feature(i));
        }
        return result;
    }

    /**
     * The distance between two shapes, or minus the penetration depth. That is the largest separation along any
     * direction, and the best direction is either an edge normal or runs between two vertices.
     */
    private static double signedDistance(Shape a, Pose poseA, Shape b, Pose poseB) {
        double[][] pointsA = corePoints(a, poseA);
        double[][] pointsB = corePoints(b, poseB);
        List<double[]> directions = new ArrayList<>();
        // For coincident centres, where no other direction exists.
        directions.add(new double[] {1, 0});
        for (double[][] points : List.of(pointsA, pointsB)) {
            for (int i = 0; i < points.length; i++) {
                double[] p = points[i];
                double[] q = points[(i + 1) % points.length];
                directions.add(new double[] {q[1] - p[1], p[0] - q[0]});
                directions.add(new double[] {p[1] - q[1], q[0] - p[0]});
            }
        }
        for (double[] p : pointsA) {
            for (double[] q : pointsB) {
                directions.add(new double[] {q[0] - p[0], q[1] - p[1]});
            }
        }
        double best = Double.NEGATIVE_INFINITY;
        for (double[] direction : directions) {
            double length = Math.hypot(direction[0], direction[1]);
            if (length > 1e-12) {
                best = Math.max(best, separationAlong(direction[0] / length, direction[1] / length, pointsA, pointsB));
            }
        }
        return best - radius(a) - radius(b);
    }

    private static double separationAlong(double nx, double ny, double[][] pointsA, double[][] pointsB) {
        double maxA = Double.NEGATIVE_INFINITY;
        for (double[] p : pointsA) {
            maxA = Math.max(maxA, p[0] * nx + p[1] * ny);
        }
        double minB = Double.POSITIVE_INFINITY;
        for (double[] p : pointsB) {
            minB = Math.min(minB, p[0] * nx + p[1] * ny);
        }
        return minB - maxA;
    }

    private static double[][] corePoints(Shape shape, Pose pose) {
        return switch (shape) {
            case Circle c -> new double[][] {pose.toWorld(c.centerX(), c.centerY())};
            case Capsule c -> new double[][] {pose.toWorld(c.x1(), c.y1()), pose.toWorld(c.x2(), c.y2())};
            case Polygon p -> {
                double[][] points = new double[p.vertexCount()][];
                for (int i = 0; i < points.length; i++) {
                    points[i] = pose.toWorld(p.vertexX(i), p.vertexY(i));
                }
                yield points;
            }
        };
    }

    private static double radius(Shape shape) {
        return switch (shape) {
            case Circle c -> c.radius();
            case Capsule c -> c.radius();
            case Polygon _ -> 0;
        };
    }

    private static double distanceTo(Shape shape, Pose pose, double x, double y) {
        double dx = x - pose.x;
        double dy = y - pose.y;
        return ShapeOracle.signedDistance(shape, pose.cos() * dx + pose.sin() * dy, -pose.sin() * dx + pose.cos() * dy);
    }

    private static Pose at(float x, float y, float angle) {
        return new Pose(x, y, angle);
    }

    private record Pose(float x, float y, float angle) {

        float cos() {
            return (float) Math.cos(angle);
        }

        float sin() {
            return (float) Math.sin(angle);
        }

        double[] toWorld(double localX, double localY) {
            return new double[] {x + cos() * localX - sin() * localY, y + sin() * localX + cos() * localY};
        }
    }
}
