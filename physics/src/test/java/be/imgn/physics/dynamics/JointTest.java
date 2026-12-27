package be.imgn.physics.dynamics;

import static org.assertj.core.api.Assertions.assertThat;
import static org.assertj.core.api.Assertions.assertThatIllegalArgumentException;
import static org.assertj.core.api.Assertions.within;

import be.imgn.physics.geometry.Circle;
import be.imgn.physics.geometry.Polygon;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

class JointTest {

    private static final Material PLAIN = new Material();

    private final World world = new World(new WorldConfig().initialCapacity(1));
    private final int anchor = world.createBody(new BodyDef().type(BodyType.STATIC));

    /** Both kinds of joint, holding a ball on a rod of 2 metres that starts horizontally. */
    @ParameterizedTest
    @ValueSource(booleans = {true, false})
    void pendulumKeepsItsLengthAndEnergy(boolean revolute) {
        int ball = ball(2f, 0f);
        if (revolute) {
            world.createJoint(new RevoluteJointDef().bodies(anchor, ball).anchor(0f, 0f));
        } else {
            world.createJoint(new DistanceJointDef().bodies(anchor, ball).anchorB(2f, 0f));
        }
        float lowest = 0f;
        float highestLate = -2f;
        for (int i = 0; i < 1200; i++) {
            world.step();
            lowest = Math.min(lowest, world.posY(ball));
            if (i > 900) {
                highestLate = Math.max(highestLate, world.posY(ball));
            }
            assertThat(Math.hypot(world.posX(ball), world.posY(ball))).isCloseTo(2, within(0.01));
        }
        assertThat(lowest).isCloseTo(-2f, within(0.02f));
        // After 15 seconds, it still swings back to nearly its initial height.
        assertThat(highestLate).isCloseTo(0f, within(0.1f));
    }

    @Test
    void smallSwingHasTheExpectedPeriod() {
        int rod = world.createBody(new BodyDef().angle(0.05f));
        // A rod of 2 metres that hangs from one end.
        world.addShape(rod, Polygon.convexHull(-0.05f, -2f, 0.05f, -2f, 0.05f, 0f, -0.05f, 0f), PLAIN);
        world.createJoint(new RevoluteJointDef().bodies(anchor, rod).anchor(0f, 0f));
        int crossings = 0;
        int lastCrossing = 0;
        for (int i = 1; i <= 1200; i++) {
            float before = world.angle(rod);
            world.step();
            if (before > 0f != world.angle(rod) > 0f) {
                crossings++;
                lastCrossing = i;
            }
        }
        // The first crossing comes after a quarter of a period, and the others after half a period each.
        double period = lastCrossing / 60.0 / (0.25 + 0.5 * (crossings - 1));
        assertThat(period).isCloseTo(2 * Math.PI * Math.sqrt(2 * 2 / (3 * 9.81)), within(0.02));
    }

    @Test
    void chainHoldsTogetherAndFallsAsleep() {
        int previous = anchor;
        for (int i = 0; i < 20; i++) {
            int link = world.createBody(new BodyDef().position(0f, -0.25f - 0.5f * i));
            world.addShape(link, Polygon.box(0.05f, 0.25f), PLAIN);
            world.createJoint(new RevoluteJointDef().bodies(previous, link).anchor(0f, -0.5f * i));
            previous = link;
        }
        step(300);
        assertThat(world.posY(previous)).isCloseTo(-9.75f, within(0.05f));
        assertThat(world.isAwake(previous)).isFalse();

        // Moving the static end wakes the whole chain.
        world.setTransform(anchor, 0.5f, 0f, 0f);
        world.step();
        assertThat(world.isAwake(previous)).isTrue();
    }

    @Test
    void jointsConserveMomentum() {
        World space = new World(new WorldConfig().gravity(0f, 0f).sleeping(false));
        int a = space.createBody(new BodyDef().position(-1f, 0f).velocity(0f, 3f));
        int b = space.createBody(new BodyDef().position(1f, 0f).velocity(1f, -2f));
        int c = space.createBody(new BodyDef().position(3f, 0f).angularVelocity(5f));
        for (int body : new int[] {a, b, c}) {
            space.addShape(body, Polygon.box(0.5f, 0.5f), PLAIN);
        }
        space.createJoint(new RevoluteJointDef().bodies(a, b).anchor(0f, 0f));
        space.createJoint(
                new DistanceJointDef().bodies(b, c).anchorA(1.5f, 0.5f).anchorB(2.5f, -0.5f));
        double before = angularMomentum(space, a, b, c);
        for (int i = 0; i < 600; i++) {
            space.step();
        }
        assertThat(space.velX(a) + space.velX(b) + space.velX(c)).isCloseTo(1f, within(1e-4f));
        assertThat(space.velY(a) + space.velY(b) + space.velY(c)).isCloseTo(1f, within(1e-4f));
        assertThat(angularMomentum(space, a, b, c)).isCloseTo(before, within(0.02 * Math.abs(before)));
    }

    @Test
    void jointedBodiesCollideOnlyWhenAsked() {
        int left = ball(0f, 0f);
        int right = ball(0.6f, 0f);
        int joint = world.createJoint(new RevoluteJointDef().bodies(left, right).anchor(0.3f, 0f));
        step(30);
        assertThat(distance(left, right)).isCloseTo(0.6, within(0.01));

        world.destroyJoint(joint);
        assertThat(world.isValidJoint(joint)).isFalse();
        step(60);
        assertThat(distance(left, right)).isGreaterThan(0.95);
    }

    @Test
    void collisionsStayOffUntilTheLastJointIsGone() {
        int left = ball(0f, 0f);
        int right = ball(0.6f, 0f);
        int first = world.createJoint(new RevoluteJointDef().bodies(left, right).anchor(0.3f, 0f));
        int second =
                world.createJoint(new RevoluteJointDef().bodies(right, left).anchor(0.3f, 0f));
        world.destroyJoint(first);
        step(30);
        assertThat(distance(left, right)).isCloseTo(0.6, within(0.01));
        world.destroyJoint(second);
        step(60);
        assertThat(distance(left, right)).isGreaterThan(0.95);
    }

    @Test
    void destroyingABodyDestroysItsJoints() {
        int left = ball(-1f, 0f);
        int middle = ball(0f, 0f);
        int right = ball(1f, 0f);
        int first =
                world.createJoint(new RevoluteJointDef().bodies(left, middle).anchor(-0.5f, 0f));
        int second =
                world.createJoint(new RevoluteJointDef().bodies(middle, right).anchor(0.5f, 0f));
        int third = world.createJoint(new RevoluteJointDef().bodies(left, right).anchor(0f, 0f));
        world.destroyBody(middle);
        assertThat(world.isValidJoint(first)).isFalse();
        assertThat(world.isValidJoint(second)).isFalse();
        assertThat(world.isValidJoint(third)).isTrue();
        assertThatIllegalArgumentException().isThrownBy(() -> world.destroyJoint(first));
        step(10);
        world.destroyBody(left);
        world.destroyBody(right);
        assertThat(world.isValidJoint(third)).isFalse();
        step(10);
    }

    @Test
    void rejectsInvalidDefinitions() {
        int ball = ball(0f, 0f);
        assertThatIllegalArgumentException().isThrownBy(() -> world.createJoint(new RevoluteJointDef()));
        assertThatIllegalArgumentException()
                .isThrownBy(() -> world.createJoint(new RevoluteJointDef().bodies(ball, ball)));
        assertThatIllegalArgumentException()
                .isThrownBy(() -> world.createJoint(new DistanceJointDef().bodies(anchor, ball)));
        assertThatIllegalArgumentException().isThrownBy(() -> new RevoluteJointDef().anchor(Float.NaN, 0f));
        assertThatIllegalArgumentException().isThrownBy(() -> new DistanceJointDef().anchorA(0f, Float.NaN));
    }

    private int ball(float x, float y) {
        int body = world.createBody(new BodyDef().position(x, y));
        world.addShape(body, Circle.of(0.5f), PLAIN);
        return body;
    }

    private double distance(int a, int b) {
        return Math.hypot(world.posX(a) - world.posX(b), world.posY(a) - world.posY(b));
    }

    private void step(int count) {
        for (int i = 0; i < count; i++) {
            world.step();
        }
    }

    /** For boxes of 1 kilogram and 1 metre wide. */
    private static double angularMomentum(World world, int... bodies) {
        double total = 0;
        for (int body : bodies) {
            total += (double) world.posX(body) * world.velY(body) - (double) world.posY(body) * world.velX(body);
            total += world.angularVelocity(body) / 6;
        }
        return total;
    }
}
