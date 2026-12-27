package be.imgn.physics.dynamics;

import static org.assertj.core.api.Assertions.assertThat;
import static org.assertj.core.api.Assertions.within;

import be.imgn.physics.geometry.Capsule;
import be.imgn.physics.geometry.Circle;
import be.imgn.physics.geometry.MassProperties;
import be.imgn.physics.geometry.Polygon;
import be.imgn.physics.geometry.RandomShapes;
import be.imgn.physics.geometry.Shape;
import com.sun.management.ThreadMXBean;
import java.lang.management.ManagementFactory;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

/** Tests the physics of whole simulations. */
class SimulationTest {

    /** The number of static bodies at the start of a pile. */
    private static final int STATIC_BODIES = 3;

    private static final Material PLAIN = new Material();
    private static final Material BOUNCY = new Material().restitution(1f);

    @ParameterizedTest
    @ValueSource(ints = {1, 4})
    void freeFallMatchesSemiImplicitEuler(int substeps) {
        World world = new World(new WorldConfig().gravity(1f, -10f).substeps(substeps));
        int body = world.createBody(new BodyDef().position(0f, 100f).velocity(3f, 0f));
        world.addShape(body, Polygon.box(0.5f, 0.5f), PLAIN);
        step(world, 120);

        // After n substeps, velocity is v + n h g and the sum of all velocities gives x + n h v + n (n + 1) / 2 h^2 g.
        double n = 120 * substeps;
        double h = 1 / (60.0 * substeps);
        double fall = n * (n + 1) / 2 * h * h;
        assertThat((double) world.velX(body)).isCloseTo(5, within(1e-3));
        assertThat((double) world.velY(body)).isCloseTo(-20, within(1e-3));
        assertThat((double) world.posX(body)).isCloseTo(6 + fall, within(1e-3));
        assertThat((double) world.posY(body)).isCloseTo(100 - 10 * fall, within(1e-3));
    }

    @Test
    void freeRotationKeepsItsSpeedAndTheCentreOfMassInPlace() {
        World world = new World(new WorldConfig().gravity(0f, 0f));
        int body = world.createBody(new BodyDef().angularVelocity(5f));
        world.addShape(body, Circle.of(2f, 0f, 1f), PLAIN);
        world.setVelocity(body, 0f, 0f, 5f);
        step(world, 60);
        assertThat(world.angle(body)).isCloseTo((float) (5 - 2 * Math.PI), within(1e-3f));
        assertThat(world.posX(body)).isCloseTo((float) (2 - 2 * Math.cos(5)), within(2e-3f));
        assertThat(world.posY(body)).isCloseTo((float) (-2 * Math.sin(5)), within(2e-3f));
    }

    @Test
    void equalMassesSwapVelocitiesInAnElasticCollision() {
        World world = new World(new WorldConfig().gravity(0f, 0f));
        int a = ball(world, -2f, 0f, 3f, BOUNCY);
        int b = ball(world, 2f, 0f, -1f, BOUNCY);
        step(world, 120);
        assertThat(world.velX(a)).isCloseTo(-1f, within(1e-4f));
        assertThat(world.velX(b)).isCloseTo(3f, within(1e-4f));
    }

    @Test
    void equalMassesMoveOnTogetherAfterAnInelasticCollision() {
        World world = new World(new WorldConfig().gravity(0f, 0f));
        int a = ball(world, -2f, 0f, 3f, PLAIN);
        int b = ball(world, 2f, 0f, -1f, PLAIN);
        step(world, 120);
        assertThat(world.velX(a)).isCloseTo(1f, within(1e-3f));
        assertThat(world.velX(b)).isCloseTo(1f, within(1e-3f));
    }

    /** Random shapes thrown at each other must keep their linear and angular momentum, and gain no energy. */
    @Test
    void collisionsConserveMomentum() {
        World world = new World(new WorldConfig().gravity(0f, 0f));
        Random random = new Random(10);
        List<Integer> bodies = new ArrayList<>();
        List<MassProperties> masses = new ArrayList<>();
        for (int i = 0; i < 60; i++) {
            float x = 3f * (i % 10) - 13.5f;
            int row = i / 10;
            float y = 3f * row - 7.5f;
            int body = world.createBody(new BodyDef()
                    .position(x, y)
                    .velocity(-x + random.nextFloat(-1f, 1f), -y + random.nextFloat(-1f, 1f))
                    .angularVelocity(random.nextFloat(-3f, 3f)));
            Shape shape = RandomShapes.next(random);
            world.addShape(body, shape, new Material().restitution(random.nextFloat()));
            bodies.add(body);
            masses.add(shape.massProperties(1f));
        }
        double[] before = momentumAndEnergy(world, bodies, masses);
        double scale = 0;
        for (int i = 0; i < bodies.size(); i++) {
            scale += masses.get(i).mass() * Math.hypot(world.velX(bodies.get(i)), world.velY(bodies.get(i)));
        }
        step(world, 300);
        double[] after = momentumAndEnergy(world, bodies, masses);
        assertThat(after[0]).isCloseTo(before[0], within(1e-5 * scale));
        assertThat(after[1]).isCloseTo(before[1], within(1e-5 * scale));
        // Angular momentum changes slightly because anchors stay fixed during a step while the bodies move.
        assertThat(after[2]).isCloseTo(before[2], within(1e-2 * scale));
        assertThat(after[3]).isLessThan(0.9 * before[3]);
    }

    @Test
    void droppedBoxComesToRestOnTheGround() {
        World world = worldWithGround(false);
        int box = world.createBody(new BodyDef().position(0f, 3f));
        world.addShape(box, Polygon.box(0.5f, 0.5f), PLAIN);
        step(world, 300);
        assertThat(world.posY(box)).isCloseTo(0.5f, within(0.01f));
        assertThat(world.velY(box)).isCloseTo(0f, within(1e-3f));
        assertThat(world.angle(box)).isCloseTo(0f, within(1e-4f));
        assertThat(world.angularVelocity(box)).isCloseTo(0f, within(1e-3f));
    }

    @Test
    void elasticBallBouncesBackToItsHeight() {
        World world = worldWithGround();
        int ball = ball(world, 0f, 4.5f, 0f, BOUNCY);
        float highest = 0f;
        boolean bounced = false;
        for (int i = 0; i < 150; i++) {
            world.step();
            bounced |= world.velY(ball) > 0f;
            if (bounced) {
                highest = Math.max(highest, world.posY(ball));
            }
        }
        // Collisions are detected once per step, which costs or adds up to a step of movement.
        assertThat(highest).isCloseTo(4.5f, within(0.3f));
    }

    /** A deep overlap must be resolved at a limited speed, without throwing the box into the air. */
    @Test
    void positionCorrectionAddsNoVisibleEnergy() {
        World world = worldWithGround();
        int box = world.createBody(new BodyDef().position(0f, 0.2f));
        world.addShape(box, Polygon.box(0.5f, 0.5f), PLAIN);
        float highest = 0f;
        for (int i = 0; i < 300; i++) {
            world.step();
            highest = Math.max(highest, world.posY(box));
        }
        assertThat(highest).isLessThan(0.51f);
        assertThat(world.posY(box)).isCloseTo(0.5f, within(0.01f));
    }

    @Test
    void coincidentBodiesSeparateWithoutNaN() {
        World world = new World(new WorldConfig());
        List<Shape> shapes = List.of(
                Circle.of(0.5f),
                Capsule.of(0f, 0f, 0f, 0f, 0.5f),
                Capsule.of(-1f, 0f, 1f, 0f, 0.5f),
                Polygon.box(1f, 1f));
        List<Integer> bodies = new ArrayList<>();
        for (int i = 0; i < 40; i++) {
            int body = world.createBody(new BodyDef());
            world.addShape(body, shapes.get(i % shapes.size()), PLAIN);
            bodies.add(body);
        }
        step(world, 300);
        for (int body : bodies) {
            assertFinite(world, body);
        }
    }

    @Test
    void pileStaysInsideItsContainer() {
        World world = pile(200);
        step(world, 600);
        int[] bodies = new int[300];
        int count = world.bodies(bodies);
        // The first bodies are the ground and the walls. A random shape can be up to 1.5 metres from its body's origin.
        for (int i = STATIC_BODIES; i < count; i++) {
            assertFinite(world, bodies[i]);
            assertThat(world.posY(bodies[i])).isGreaterThan(-1.5f);
            assertThat(Math.abs(world.posX(bodies[i]))).isLessThan(11.5f);
        }
    }

    @Test
    void repeatedRunsAreBitIdentical() {
        assertThat(fingerprint()).isEqualTo(fingerprint());
    }

    @Test
    void stepAllocatesNothingAfterWarmUp() {
        // Without sleeping, so that all steps do the full amount of work.
        World world = pile(200, false);
        int[] bodies = new int[300];
        int count = world.bodies(bodies);
        for (int i = STATIC_BODIES; i + 1 < count; i += 10) {
            world.createJoint(new RevoluteJointDef()
                    .bodies(bodies[i], bodies[i + 1])
                    .anchor(world.posX(bodies[i]) + 1f, world.posY(bodies[i])));
        }
        RaycastHit hit = new RaycastHit();
        ThreadMXBean threads = (ThreadMXBean) ManagementFactory.getThreadMXBean();
        long thread = Thread.currentThread().threadId();
        // The first call can allocate by itself.
        threads.getThreadAllocatedBytes(thread);
        step(world, 600);
        world.raycast(-9f, 1f, 18f, 0f, hit);
        long before = threads.getThreadAllocatedBytes(thread);
        for (int i = 0; i < 300; i++) {
            world.step();
            world.raycast(-9f, 1f, 18f, 0.01f * i, hit);
            world.overlapAabb(-5f, 0f, 5f, 5f, bodies);
        }
        assertThat(threads.getThreadAllocatedBytes(thread) - before).isZero();
    }

    private static List<Integer> fingerprint() {
        World world = pile(150);
        List<Integer> bits = new ArrayList<>();
        Random random = new Random(11);
        int[] bodies = new int[300];
        for (int i = 0; i < 300; i++) {
            world.step();
            if (i % 10 == 0) {
                // Replaces a body, to include the reuse of slots.
                int count = world.bodies(bodies);
                world.destroyBody(bodies[STATIC_BODIES + random.nextInt(count - STATIC_BODIES)]);
                int body = world.createBody(new BodyDef().position(random.nextFloat(-5f, 5f), 30f));
                world.addShape(body, RandomShapes.next(random), PLAIN);
            }
        }
        int count = world.bodies(bodies);
        for (int i = 0; i < count; i++) {
            bits.add(Float.floatToRawIntBits(world.posX(bodies[i])));
            bits.add(Float.floatToRawIntBits(world.posY(bodies[i])));
            bits.add(Float.floatToRawIntBits(world.angle(bodies[i])));
            bits.add(Float.floatToRawIntBits(world.velX(bodies[i])));
        }
        return bits;
    }

    private static World pile(int count) {
        return pile(count, true);
    }

    /** Random shapes that fall between two walls. */
    private static World pile(int count, boolean sleeping) {
        World world = worldWithGround(sleeping);
        for (int side = -1; side <= 1; side += 2) {
            int wall = world.createBody(new BodyDef().type(BodyType.STATIC).position(11f * side, 0f));
            world.addShape(wall, Polygon.box(1f, 200f), PLAIN);
        }
        Random random = new Random(12);
        for (int i = 0; i < count; i++) {
            int row = i / 9;
            int body = world.createBody(new BodyDef().position(2f * (i % 9) - 8f, 2f + 2f * row));
            world.addShape(body, RandomShapes.next(random), new Material().restitution(random.nextFloat(0f, 0.5f)));
        }
        return world;
    }

    private static World worldWithGround() {
        return worldWithGround(true);
    }

    private static World worldWithGround(boolean sleeping) {
        World world = new World(new WorldConfig().sleeping(sleeping));
        int ground = world.createBody(new BodyDef().type(BodyType.STATIC).position(0f, -5f));
        world.addShape(ground, Polygon.box(50f, 5f), PLAIN);
        return world;
    }

    private static int ball(World world, float x, float y, float vx, Material material) {
        int body = world.createBody(new BodyDef().position(x, y).velocity(vx, 0f));
        world.addShape(body, Circle.of(0.5f), material);
        return body;
    }

    private static void step(World world, int count) {
        for (int i = 0; i < count; i++) {
            world.step();
        }
    }

    private static void assertFinite(World world, int body) {
        assertThat(world.posX(body)).isFinite();
        assertThat(world.posY(body)).isFinite();
        assertThat(world.angle(body)).isFinite();
        assertThat(world.velX(body)).isFinite();
        assertThat(world.velY(body)).isFinite();
        assertThat(world.angularVelocity(body)).isFinite();
    }

    /** Linear momentum x and y, angular momentum about the origin, and kinetic energy. */
    private static double[] momentumAndEnergy(World world, List<Integer> bodies, List<MassProperties> masses) {
        double[] total = new double[4];
        for (int i = 0; i < bodies.size(); i++) {
            int body = bodies.get(i);
            MassProperties p = masses.get(i);
            double angle = world.angle(body);
            double x = world.posX(body) + Math.cos(angle) * p.centerX() - Math.sin(angle) * p.centerY();
            double y = world.posY(body) + Math.sin(angle) * p.centerX() + Math.cos(angle) * p.centerY();
            double vx = world.velX(body);
            double vy = world.velY(body);
            double w = world.angularVelocity(body);
            total[0] += p.mass() * vx;
            total[1] += p.mass() * vy;
            total[2] += p.mass() * (x * vy - y * vx) + p.inertia() * w;
            total[3] += (p.mass() * (vx * vx + vy * vy) + p.inertia() * w * w) / 2;
        }
        return total;
    }
}
