package be.imgn.physics.benchmarks;

import be.imgn.physics.dynamics.BodyDef;
import be.imgn.physics.dynamics.BodyType;
import be.imgn.physics.dynamics.Material;
import be.imgn.physics.dynamics.World;
import be.imgn.physics.dynamics.WorldConfig;
import be.imgn.physics.geometry.Capsule;
import be.imgn.physics.geometry.Circle;
import be.imgn.physics.geometry.Polygon;
import be.imgn.physics.geometry.Shape;
import java.util.Random;

/**
 * The scenes to measure. Bodies never fall asleep in them, so that every step does the full amount of work. All random
 * numbers have a fixed seed, so that every run sees the same scene.
 */
@SuppressWarnings("checkstyle:MagicNumber")
public enum Scene {

    /** 5,000 circles, capsules, boxes and hexagons that have come to rest in a container. */
    PILE {
        @Override
        World create(int workers) {
            World world =
                    new World(new WorldConfig().sleeping(false).workers(workers).initialCapacity(5_100));
            Material material = new Material();
            addWall(world, 0f, -1f, 41f, 1f, material);
            addWall(world, -41f, 100f, 1f, 102f, material);
            addWall(world, 41f, 100f, 1f, 102f, material);
            Shape[] shapes = {
                Circle.of(0.5f),
                Capsule.of(-0.4f, 0f, 0.4f, 0f, 0.3f),
                Polygon.box(0.5f, 0.5f),
                Polygon.convexHull(-0.6f, 0f, -0.3f, -0.5f, 0.3f, -0.5f, 0.6f, 0f, 0.3f, 0.5f, -0.3f, 0.5f)
            };
            Random random = new Random(1);
            for (int i = 0; i < 5_000; i++) {
                int row = i / 50;
                float x = 1.5f * (i % 50) - 36.75f + random.nextFloat(-0.1f, 0.1f);
                float y = 1f + 1.5f * row;
                int body = world.createBody(new BodyDef().position(x, y).angle(random.nextFloat(-3f, 3f)));
                world.addShape(body, shapes[i % shapes.length], material);
            }
            step(world, 900);
            return world;
        }
    },

    /** 1,275 boxes, stacked in 50 rows. */
    PYRAMID {
        @Override
        World create(int workers) {
            World world =
                    new World(new WorldConfig().sleeping(false).workers(workers).initialCapacity(1_300));
            Material material = new Material();
            addWall(world, 0f, -1f, 50f, 1f, material);
            Shape box = Polygon.box(0.5f, 0.5f);
            for (int row = 0; row < 50; row++) {
                for (int i = 0; i < 50 - row; i++) {
                    float x = 1.05f * (i + 0.5f * row - 24.5f);
                    int body = world.createBody(new BodyDef().position(x, 0.5f + row));
                    world.addShape(body, box, material);
                }
            }
            step(world, 300);
            return world;
        }
    },

    /**
     * 10,000 balls that fly around without gravity in a space of 400 by 400 metres, and bounce without losing speed.
     */
    SPARSE {
        @Override
        World create(int workers) {
            World world = new World(new WorldConfig()
                    .gravity(0f, 0f)
                    .sleeping(false)
                    .workers(workers)
                    .initialCapacity(10_100));
            Material material = new Material().restitution(1f).friction(0f);
            addWall(world, 0f, -201f, 202f, 1f, material);
            addWall(world, 0f, 201f, 202f, 1f, material);
            addWall(world, -201f, 0f, 1f, 200f, material);
            addWall(world, 201f, 0f, 1f, 200f, material);
            Shape ball = Circle.of(0.5f);
            Random random = new Random(1);
            for (int i = 0; i < 10_000; i++) {
                int row = i / 100;
                int body = world.createBody(new BodyDef()
                        .position(4f * (i % 100) - 198f, 4f * row - 198f)
                        .velocity(random.nextFloat(-5f, 5f), random.nextFloat(-5f, 5f)));
                world.addShape(body, ball, material);
            }
            step(world, 120);
            return world;
        }
    };

    /** Creates the scene, with a number of threads, and brings it into the state to measure. */
    abstract World create(int workers);

    private static void addWall(World world, float x, float y, float halfWidth, float halfHeight, Material material) {
        int wall = world.createBody(new BodyDef().type(BodyType.STATIC).position(x, y));
        world.addShape(wall, Polygon.box(halfWidth, halfHeight), material);
    }

    private static void step(World world, int count) {
        for (int i = 0; i < count; i++) {
            world.step();
        }
    }
}
