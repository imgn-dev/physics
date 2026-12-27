package be.imgn.physics.dynamics;

import static org.assertj.core.api.Assertions.assertThat;
import static org.assertj.core.api.Assertions.within;

import be.imgn.physics.geometry.Circle;
import be.imgn.physics.geometry.Polygon;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

/** Tests friction, stacking and sleeping. */
class RestingTest {

    private static final Material PLAIN = new Material();
    private static final float SLOPE = (float) Math.toRadians(20);

    @ParameterizedTest
    @ValueSource(booleans = {true, false})
    void stackOfTenBoxesStaysStandingForTenSeconds(boolean sleeping) {
        World world = worldWithGround(sleeping);
        int[] boxes = stack(world, 10);
        step(world, 600);
        for (int i = 0; i < boxes.length; i++) {
            assertThat(world.posX(boxes[i])).isCloseTo(0f, within(0.01f));
            assertThat(world.posY(boxes[i])).isCloseTo(0.5f + i, within(0.05f));
            assertThat(world.angle(boxes[i])).isCloseTo(0f, within(0.01f));
            assertThat(world.isAwake(boxes[i])).isEqualTo(!sleeping);
        }
    }

    /** Contacts that are too stiff would make a pyramid jitter forever. */
    @Test
    void pyramidComesToRestAndFallsAsleep() {
        World world = worldWithGround(true);
        int rows = 20;
        for (int row = 0; row < rows; row++) {
            for (int i = 0; i < rows - row; i++) {
                int box = world.createBody(new BodyDef().position(1.05f * (i + 0.5f * row), 0.5f + row));
                world.addShape(box, Polygon.box(0.5f, 0.5f), PLAIN);
            }
        }
        step(world, 300);
        int[] bodies = new int[211];
        assertThat(world.bodies(bodies)).isEqualTo(bodies.length);
        float highest = 0f;
        for (int body : bodies) {
            assertThat(world.isAwake(body)).isFalse();
            highest = Math.max(highest, world.posY(body));
        }
        assertThat(highest).isCloseTo(19.5f, within(0.1f));
    }

    @Test
    void boxHoldsOnSlopeWithEnoughFriction() {
        World world = new World(new WorldConfig().sleeping(false));
        int box = boxOnSlope(world, 1.1f * (float) Math.tan(SLOPE));
        step(world, 60);
        float x = world.posX(box);
        float y = world.posY(box);
        step(world, 600);
        assertThat(Math.hypot(world.posX(box) - x, world.posY(box) - y)).isLessThan(0.005);
    }

    @ParameterizedTest
    @ValueSource(floats = {0f, 0.1f, 0.3f})
    void boxSlidesDownSlopeWithTooLittleFriction(float friction) {
        World world = new World(new WorldConfig());
        int box = boxOnSlope(world, friction);
        step(world, 30);
        double before = Math.hypot(world.velX(box), world.velY(box));
        step(world, 60);
        double acceleration = Math.hypot(world.velX(box), world.velY(box)) - before;
        // Gravity along the slope, minus Coulomb friction.
        double expected = 9.81 * (Math.sin(SLOPE) - friction * Math.cos(SLOPE));
        assertThat(acceleration).isCloseTo(expected, within(0.01 * expected));
        assertThat(world.angle(box)).isCloseTo(-SLOPE, within(0.01f));
    }

    @Test
    void frictionMakesABallRoll() {
        World world = worldWithGround(true);
        int ball = world.createBody(new BodyDef().position(0f, 0.5f).velocity(3f, 0f));
        world.addShape(ball, Circle.of(0.5f), PLAIN);
        step(world, 120);
        // A sliding solid disc ends up rolling at 2/3 of its initial speed.
        assertThat(world.velX(ball)).isCloseTo(2f, within(0.02f));
        assertThat(world.angularVelocity(ball)).isCloseTo(-4f, within(0.04f));
    }

    @Test
    void motionlessBodyFallsAsleep() {
        World world = worldWithGround(true);
        int box = stack(world, 1)[0];
        assertThat(world.isAwake(box)).isTrue();
        step(world, 60);
        assertThat(world.isAwake(box)).isFalse();
        float y = world.posY(box);
        step(world, 60);
        assertThat(world.posY(box)).isEqualTo(y);
        assertThat(world.velY(box)).isZero();
    }

    @Test
    void changesWakeABody() {
        World world = worldWithGround(true);
        int box = asleepStack(world, 1)[0];
        world.wake(box);
        assertThat(world.isAwake(box)).isTrue();

        step(world, 60);
        assertThat(world.isAwake(box)).isFalse();
        world.applyImpulse(box, 0f, 5f, 0f, 0.5f);
        assertThat(world.isAwake(box)).isTrue();
        step(world, 5);
        assertThat(world.posY(box)).isGreaterThan(0.6f);
    }

    @Test
    void collisionWakesTheWholeStack() {
        World world = worldWithGround(true);
        int[] boxes = asleepStack(world, 5);
        int ball = world.createBody(new BodyDef().position(-3f, 4.5f).velocity(10f, 0f));
        world.addShape(ball, Circle.of(0.3f), PLAIN);
        step(world, 5);
        assertThat(world.isAwake(boxes[0])).isFalse();
        step(world, 20);
        for (int box : boxes) {
            assertThat(world.isAwake(box)).isTrue();
        }
    }

    @Test
    void separateIslandsSleepSeparately() {
        World world = worldWithGround(true);
        int[] boxes = asleepStack(world, 2);
        int other = world.createBody(new BodyDef().position(10f, 5f));
        world.addShape(other, Circle.of(0.5f), PLAIN);
        step(world, 30);
        assertThat(world.isAwake(other)).isTrue();
        assertThat(world.isAwake(boxes[0])).isFalse();
    }

    @Test
    void removingTheSupportWakesTheStack() {
        World world = worldWithGround(true);
        int[] boxes = asleepStack(world, 4);
        world.destroyBody(boxes[0]);
        step(world, 60);
        assertThat(world.posY(boxes[1])).isCloseTo(0.5f, within(0.02f));
        assertThat(world.posY(boxes[3])).isCloseTo(2.5f, within(0.05f));
    }

    @Test
    void movingAStaticSupportWakesTheStack() {
        World world = new World(new WorldConfig());
        int ground = world.createBody(new BodyDef().type(BodyType.STATIC).position(0f, -5f));
        world.addShape(ground, Polygon.box(50f, 5f), PLAIN);
        int[] boxes = asleepStack(world, 3);
        // Little enough for the bounding boxes to stay in contact.
        world.setTransform(ground, 0f, -5.05f, 0f);
        step(world, 60);
        assertThat(world.posY(boxes[0])).isCloseTo(0.45f, within(0.01f));
        assertThat(world.posY(boxes[2])).isCloseTo(2.45f, within(0.03f));
    }

    @Test
    void newStaticShapeWakesABodyInside() {
        World world = worldWithGround(true);
        int box = asleepStack(world, 1)[0];
        int block = world.createBody(new BodyDef().type(BodyType.STATIC).position(0.9f, 0.5f));
        world.addShape(block, Polygon.box(0.5f, 0.5f), PLAIN);
        step(world, 60);
        assertThat(world.posX(box)).isCloseTo(-0.1f, within(0.02f));
    }

    private static World worldWithGround(boolean sleeping) {
        World world = new World(new WorldConfig().sleeping(sleeping));
        int ground = world.createBody(new BodyDef().type(BodyType.STATIC).position(0f, -5f));
        world.addShape(ground, Polygon.box(50f, 5f), PLAIN);
        return world;
    }

    private static int[] stack(World world, int count) {
        int[] boxes = new int[count];
        for (int i = 0; i < count; i++) {
            boxes[i] = world.createBody(new BodyDef().position(0f, 0.5f + i));
            world.addShape(boxes[i], Polygon.box(0.5f, 0.5f), PLAIN);
        }
        return boxes;
    }

    private static int[] asleepStack(World world, int count) {
        int[] boxes = stack(world, count);
        step(world, 180);
        for (int box : boxes) {
            assertThat(world.isAwake(box)).isFalse();
        }
        return boxes;
    }

    /** A box that lies on a slope which goes down to the right. */
    private static int boxOnSlope(World world, float friction) {
        Material material = new Material().friction(friction);
        int slope = world.createBody(new BodyDef().type(BodyType.STATIC).angle(-SLOPE));
        world.addShape(slope, Polygon.box(100f, 1f), material);
        int box = world.createBody(new BodyDef()
                .position(1.5f * (float) Math.sin(SLOPE), 1.5f * (float) Math.cos(SLOPE))
                .angle(-SLOPE));
        world.addShape(box, Polygon.box(0.5f, 0.5f), material);
        return box;
    }

    private static void step(World world, int count) {
        for (int i = 0; i < count; i++) {
            world.step();
        }
    }
}
