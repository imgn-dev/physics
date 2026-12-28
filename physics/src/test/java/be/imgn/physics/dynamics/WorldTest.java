package be.imgn.physics.dynamics;

import static org.assertj.core.api.Assertions.assertThat;
import static org.assertj.core.api.Assertions.assertThatIllegalArgumentException;
import static org.assertj.core.api.Assertions.within;

import be.imgn.physics.geometry.Capsule;
import be.imgn.physics.geometry.Circle;
import be.imgn.physics.geometry.Polygon;
import org.junit.jupiter.api.Test;

/** Tests the life cycle and the properties of bodies and shapes. */
class WorldTest {

    private final World world = new World(new WorldConfig().gravity(0f, 0f).initialCapacity(1));

    @Test
    void destroyedBodiesAndTheirShapesBecomeInvalid() {
        int body = world.createBody(new BodyDef());
        int shape = world.addShape(body, Circle.of(1f), new Material());
        assertThat(world.isValidBody(body)).isTrue();
        assertThat(world.isValidShape(shape)).isTrue();
        assertThat(world.shapeBody(shape)).isEqualTo(body);
        world.destroyBody(body);
        assertThat(world.isValidBody(body)).isFalse();
        assertThat(world.isValidShape(shape)).isFalse();

        int replacement = world.createBody(new BodyDef());
        assertThat(replacement).isNotEqualTo(body);
        assertThatIllegalArgumentException().isThrownBy(() -> world.posX(body));
        assertThatIllegalArgumentException().isThrownBy(() -> world.destroyBody(body));
        assertThatIllegalArgumentException().isThrownBy(() -> world.removeShape(shape));
        assertThatIllegalArgumentException().isThrownBy(() -> world.shapeBody(shape));
    }

    @Test
    void listsBodies() {
        int first = world.createBody(new BodyDef());
        int second = world.createBody(new BodyDef());
        int third = world.createBody(new BodyDef());
        world.destroyBody(second);
        int[] out = new int[3];
        assertThat(world.bodies(out)).isEqualTo(2);
        assertThat(out).containsExactly(first, third, 0);
        assertThat(world.bodies(new int[1])).isEqualTo(2);
    }

    @Test
    void impulsesActOnTheCombinedMassOfAllShapes() {
        int body = world.createBody(new BodyDef());
        // Two boxes of 4 kg side by side: 8 kg around (1, 0), with inertia 8 * (4^2 + 2^2) / 12.
        world.addShape(body, Polygon.convexHull(-1f, -1f, 1f, -1f, 1f, 1f, -1f, 1f), new Material());
        int other = world.addShape(body, Polygon.convexHull(1f, -1f, 3f, -1f, 3f, 1f, 1f, 1f), new Material());
        world.applyImpulse(body, 0f, 8f, 1f, 0f);
        assertThat(world.velY(body)).isCloseTo(1f, within(1e-6f));
        assertThat(world.angularVelocity(body)).isCloseTo(0f, within(1e-6f));
        world.applyImpulse(body, 0f, 8f, 2f, 0f);
        assertThat(world.velY(body)).isCloseTo(2f, within(1e-6f));
        assertThat(world.angularVelocity(body)).isCloseTo(0.6f, within(1e-6f));

        // The centre of mass moves back to the origin, which turns around the old centre.
        world.removeShape(other);
        assertThat(world.posX(body)).isZero();
        assertThat(world.velY(body)).isCloseTo(1.4f, within(1e-6f));
    }

    @Test
    void forcesActDuringOneStep() {
        int body = world.createBody(new BodyDef().position(5f, 5f));
        world.addShape(body, Polygon.box(1f, 1f), new Material().density(0.5f));
        world.applyForce(body, 120f, 0f, 5f, 4f);
        world.step();
        assertThat(world.velX(body)).isCloseTo(1f, within(1e-5f));
        // Torque 120 Nm on an inertia of 2 * (2^2 + 2^2) / 12.
        assertThat(world.angularVelocity(body)).isCloseTo(1.5f, within(1e-5f));
        world.step();
        assertThat(world.velX(body)).isCloseTo(1f, within(1e-5f));
    }

    @Test
    void staticBodiesOnlyMoveWhenPlaced() {
        int body = world.createBody(
                new BodyDef().type(BodyType.STATIC).velocity(1f, 1f).angularVelocity(1f));
        world.addShape(body, Circle.of(1f), new Material());
        world.setVelocity(body, 1f, 1f, 1f);
        world.applyForce(body, 100f, 100f, 1f, 0f);
        world.applyImpulse(body, 100f, 100f, 1f, 0f);
        world.step();
        assertThat(world.posX(body)).isZero();
        assertThat(world.velX(body)).isZero();
        assertThat(world.angularVelocity(body)).isZero();
        world.setTransform(body, 3f, 4f, 0.5f);
        world.step();
        assertThat(world.posX(body)).isEqualTo(3f);
        assertThat(world.posY(body)).isEqualTo(4f);
        assertThat(world.angle(body)).isCloseTo(0.5f, within(1e-6f));
    }

    @Test
    void rejectsNonFiniteValues() {
        int body = world.createBody(new BodyDef());
        assertThatIllegalArgumentException().isThrownBy(() -> world.setTransform(body, Float.NaN, 0f, 0f));
        assertThatIllegalArgumentException().isThrownBy(() -> world.setVelocity(body, 0f, Float.NaN, 0f));
        assertThatIllegalArgumentException()
                .isThrownBy(() -> world.applyForce(body, 0f, 0f, Float.POSITIVE_INFINITY, 0f));
        assertThatIllegalArgumentException().isThrownBy(() -> world.applyImpulse(body, 0f, Float.NaN, 0f, 0f));
        assertThatIllegalArgumentException().isThrownBy(() -> new BodyDef().angle(Float.NaN));
        assertThatIllegalArgumentException().isThrownBy(() -> new Material().restitution(1.1f));
        assertThatIllegalArgumentException().isThrownBy(() -> new Material().density(0f));
        assertThatIllegalArgumentException().isThrownBy(() -> new Material().friction(-1f));
        assertThatIllegalArgumentException().isThrownBy(() -> new WorldConfig().timestep(0f));
        assertThatIllegalArgumentException().isThrownBy(() -> new WorldConfig().substeps(0));
        assertThatIllegalArgumentException().isThrownBy(() -> new WorldConfig().workers(0));
    }

    @Test
    void rejectedShapeLeavesTheBodyUnchanged() {
        int body = world.createBody(new BodyDef());
        assertThatIllegalArgumentException().isThrownBy(() -> world.addShape(body, Circle.of(1e-30f), new Material()));
        world.applyImpulse(body, 1f, 0f, 0f, 0f);
        assertThat(world.velX(body)).isEqualTo(1f);
        assertThat(world.addShape(body, Circle.of(1f), new Material())).isNotZero();
    }

    @Test
    void debugDrawShowsShapesAndContacts() {
        int body = world.createBody(new BodyDef().position(1f, 2f).angle((float) Math.PI / 2));
        world.addShape(body, Capsule.of(0f, 0f, 1f, 0f, 0.5f), new Material());
        world.addShape(body, Circle.of(0.25f), new Material());
        int ground = world.createBody(new BodyDef().type(BodyType.STATIC));
        world.addShape(ground, Polygon.box(5f, 1.6f), new Material());
        world.createJoint(
                new RevoluteJointDef().bodies(ground, body).anchor(1f, 2f).collideConnected(true));
        world.step();
        StringBuilder log = new StringBuilder();
        world.debugDraw(new DebugDraw() {
            @Override
            public void circle(BodyType type, boolean awake, float x, float y, float radius, float angle) {
                log.append("circle ").append(type).append(' ').append(radius).append(' ');
            }

            @Override
            public void capsule(BodyType type, boolean awake, float x1, float y1, float x2, float y2, float radius) {
                assertThat(x2).isCloseTo(1f, within(1e-4f));
                assertThat(y2 - y1).isCloseTo(1f, within(1e-4f));
                log.append("capsule ").append(type).append(' ');
            }

            @Override
            public void polygon(BodyType type, boolean awake, float[] xs, float[] ys, int count) {
                log.append("polygon ").append(type).append(' ').append(count).append(' ');
            }

            @Override
            public void joint(float x1, float y1, float x2, float y2) {
                assertThat(x1).isCloseTo(x2, within(1e-4f));
                log.append("joint ");
            }

            @Override
            public void contact(float x, float y, float normalX, float normalY) {
                assertThat(Math.abs(normalY)).isCloseTo(1f, within(1e-4f));
                log.append("contact");
            }
        });
        assertThat(log).hasToString("capsule DYNAMIC circle DYNAMIC 0.25 polygon STATIC 4 joint contact");
    }
}
