package be.imgn.physics.dynamics;

import static org.assertj.core.api.Assertions.assertThat;

import be.imgn.physics.geometry.Circle;
import be.imgn.physics.geometry.Polygon;
import be.imgn.physics.geometry.RandomShapes;
import com.sun.management.ThreadMXBean;
import java.lang.management.ManagementFactory;
import java.util.Random;
import java.util.stream.LongStream;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

/** Tests that the number of workers changes nothing but the speed. */
class ThreadingTest {

    private static final Material PLAIN = new Material();
    private static final int STEPS = 400;
    private static final long[] EXPECTED = simulate(new WorldConfig());

    @ParameterizedTest
    @ValueSource(ints = {2, 3, 4, 7})
    void resultsAreBitIdenticalForAnyNumberOfWorkers(int workers) {
        assertThat(simulate(new WorldConfig().workers(workers))).isEqualTo(EXPECTED);
    }

    /** Only makes a difference if the JVM has the Vector API, which the build takes care of. */
    @Test
    void resultsAreBitIdenticalWithoutSimd() {
        assertThat(simulate(new WorldConfig().simd(false))).isEqualTo(EXPECTED);
    }

    @Test
    void worldRemainsUsableAfterClosing() {
        World world = create(new WorldConfig().workers(3));
        world.step();
        world.close();
        world.close();
        world.step();
        World reference = create(new WorldConfig());
        reference.step();
        reference.step();
        assertThat(fingerprint(world)).isEqualTo(fingerprint(reference));
    }

    @Test
    void stepAllocatesNothingOnAnyThread() {
        try (World world = create(new WorldConfig().workers(3))) {
            // Long enough for everything to have fallen down, so that no array still has to grow.
            for (int i = 0; i < 2 * STEPS; i++) {
                world.step();
            }
            ThreadMXBean threads = (ThreadMXBean) ManagementFactory.getThreadMXBean();
            long[] workers = LongStream.concat(
                            LongStream.of(Thread.currentThread().threadId()),
                            Thread.getAllStackTraces().keySet().stream()
                                    .filter(thread -> thread.getName().startsWith("physics-worker"))
                                    .mapToLong(Thread::threadId))
                    .toArray();
            assertThat(workers).hasSizeGreaterThanOrEqualTo(3);
            // The first call can allocate by itself.
            long[] before = new long[workers.length];
            for (int round = 0; round < 2; round++) {
                for (int i = 0; i < workers.length; i++) {
                    before[i] = threads.getThreadAllocatedBytes(workers[i]);
                }
            }
            for (int i = 0; i < 200; i++) {
                world.step();
            }
            for (int i = 0; i < workers.length; i++) {
                assertThat(threads.getThreadAllocatedBytes(workers[i])).isEqualTo(before[i]);
            }
        }
    }

    private static long[] simulate(WorldConfig config) {
        long[] result = new long[STEPS];
        try (World world = create(config)) {
            Random random = new Random(3);
            int[] bodies = new int[2000];
            for (int i = 0; i < STEPS; i++) {
                if (i % 50 == 49) {
                    // Disturbs bodies that may be asleep.
                    int count = world.bodies(bodies);
                    world.destroyBody(bodies[10 + random.nextInt(count - 10)]);
                    int kicked = bodies[count / 2];
                    if (world.isValidBody(kicked)) {
                        world.applyImpulse(kicked, 5f, 5f, world.posX(kicked), world.posY(kicked));
                    }
                }
                world.step();
                result[i] = fingerprint(world);
            }
        }
        return result;
    }

    /** One large pile, several small stacks that fall asleep, a net of joints, and bodies that fly around. */
    private static World create(WorldConfig config) {
        World world = new World(config.initialCapacity(10));
        int ground = world.createBody(new BodyDef().type(BodyType.STATIC).position(0f, -1f));
        world.addShape(ground, Polygon.box(200f, 1f), PLAIN);
        for (int side = -1; side <= 1; side += 2) {
            int wall = world.createBody(new BodyDef().type(BodyType.STATIC).position(16f * side, 0f));
            world.addShape(wall, Polygon.box(1f, 100f), PLAIN);
        }
        Random random = new Random(8);
        for (int i = 0; i < 700; i++) {
            int row = i / 14;
            int body = world.createBody(new BodyDef().position(2f * (i % 14) - 13f, 2f + 2f * row));
            world.addShape(body, RandomShapes.next(random), PLAIN);
        }
        for (int i = 0; i < 150; i++) {
            int level = i / 50;
            int body = world.createBody(new BodyDef().position(20f + 2f * (i % 50), 0.5f + level));
            world.addShape(body, Polygon.box(0.5f, 0.5f), PLAIN);
        }
        for (int i = 0; i < 100; i++) {
            int body = world.createBody(new BodyDef().position(20f + i, 30f).velocity(random.nextFloat(-5f, 5f), 20f));
            world.addShape(body, Circle.of(0.3f), PLAIN);
        }
        addNet(world, ground);
        return world;
    }

    private static void addNet(World world, int ground) {
        int size = 15;
        int[] nodes = new int[size * size];
        for (int i = 0; i < nodes.length; i++) {
            float x = -40f + i % size;
            int row = i / size;
            float y = 40f - row;
            nodes[i] = world.createBody(new BodyDef().position(x, y));
            world.addShape(nodes[i], Circle.of(0.2f), PLAIN);
            if (i % size > 0) {
                world.createJoint(new DistanceJointDef()
                        .bodies(nodes[i - 1], nodes[i])
                        .anchorA(x - 1f, y)
                        .anchorB(x, y));
            }
            if (i >= size) {
                world.createJoint(
                        new RevoluteJointDef().bodies(nodes[i - size], nodes[i]).anchor(x, y + 0.5f));
            }
        }
        world.createJoint(new RevoluteJointDef().bodies(ground, nodes[0]).anchor(-40f, 41f));
        world.createJoint(new RevoluteJointDef().bodies(ground, nodes[size - 1]).anchor(-41f + size, 41f));
    }

    private static long fingerprint(World world) {
        int[] bodies = new int[2000];
        int count = world.bodies(bodies);
        long hash = count;
        for (int i = 0; i < count; i++) {
            int body = bodies[i];
            hash = 31 * hash + Float.floatToIntBits(world.posX(body));
            hash = 31 * hash + Float.floatToIntBits(world.posY(body));
            hash = 31 * hash + Float.floatToIntBits(world.angle(body));
            hash = 31 * hash + Float.floatToIntBits(world.velX(body));
            hash = 31 * hash + Float.floatToIntBits(world.angularVelocity(body));
            hash = 31 * hash + (world.isAwake(body) ? 1 : 0);
        }
        return hash;
    }
}
