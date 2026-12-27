package be.imgn.physics.demo;

import be.imgn.physics.dynamics.BodyDef;
import be.imgn.physics.dynamics.BodyType;
import be.imgn.physics.dynamics.Material;
import be.imgn.physics.dynamics.World;
import be.imgn.physics.dynamics.WorldConfig;
import be.imgn.physics.geometry.Capsule;
import be.imgn.physics.geometry.Circle;
import be.imgn.physics.geometry.Polygon;
import be.imgn.physics.geometry.Shape;
import java.util.List;
import java.util.function.Consumer;

/**
 * A world to look at. All scenes fit in a view from x = -12 to 12 and y = -1 to 15.
 *
 * @param title the title to show
 * @param gravity the vertical acceleration
 * @param builder adds the bodies to a world that already has a floor and two walls
 */
@SuppressWarnings("checkstyle:MagicNumber")
record Scene(String title, float gravity, Consumer<World> builder) {

    private static final float EARTH = -9.81f;

    static final List<Scene> ALL = List.of(
            new Scene("Mixed shapes", EARTH, Scene::mixedShapes),
            new Scene("Stack and pyramid", EARTH, Scene::stacks),
            new Scene("Friction from 0 to 0.8", EARTH, Scene::friction),
            new Scene("Restitution from 0 to 1", EARTH, Scene::bouncing),
            new Scene("Collisions without gravity", 0f, Scene::collisions));

    private static final Material PLAIN = new Material();

    World create() {
        World world = new World(new WorldConfig().gravity(0f, gravity));
        box(world, 0f, -0.5f, 12f, 0.5f);
        box(world, -11.75f, 7.5f, 0.25f, 7.5f);
        box(world, 11.75f, 7.5f, 0.25f, 7.5f);
        builder.accept(world);
        return world;
    }

    /** Adds one of a few different shapes, depending on the index. */
    static void drop(World world, int index, float x, float y) {
        List<Shape> shapes = List.of(
                Polygon.box(0.4f, 0.4f),
                Circle.of(0.45f),
                Capsule.of(-0.4f, 0f, 0.4f, 0f, 0.25f),
                Polygon.convexHull(-0.5f, -0.4f, 0.5f, -0.4f, 0f, 0.5f),
                Polygon.convexHull(-0.25f, -0.45f, 0.25f, -0.45f, 0.5f, 0f, 0.25f, 0.45f, -0.25f, 0.45f, -0.5f, 0f));
        int body = world.createBody(new BodyDef().position(x, y).angle(index));
        world.addShape(body, shapes.get(index % shapes.size()), PLAIN);
    }

    private static void mixedShapes(World world) {
        for (int i = 0; i < 80; i++) {
            int row = i / 10;
            drop(world, i, 1.8f * (i % 10) - 8f + 0.2f * (row % 2), 2f + 1.5f * row);
        }
    }

    private static void stacks(World world) {
        for (int i = 0; i < 10; i++) {
            int body = world.createBody(new BodyDef().position(-8f, 0.5f + i));
            world.addShape(body, Polygon.box(0.5f, 0.5f), PLAIN);
        }
        int rows = 14;
        for (int row = 0; row < rows; row++) {
            for (int i = 0; i < rows - row; i++) {
                int body = world.createBody(new BodyDef().position(i + 0.5f * row - 4f, 0.45f + 0.9f * row));
                world.addShape(body, Polygon.box(0.45f, 0.45f), PLAIN);
            }
        }
    }

    /** Boxes on ramps of 20 degrees, which need a friction of 0.36 to stay in place. */
    private static void friction(World world) {
        for (int i = 0; i < 5; i++) {
            Material material = new Material().friction(0.2f * i);
            float y = 2f + 2.5f * i;
            int ramp = world.createBody(
                    new BodyDef().type(BodyType.STATIC).position(0f, y).angle((float) Math.toRadians(-20)));
            world.addShape(ramp, Polygon.box(4f, 0.1f), material);
            int body = world.createBody(new BodyDef().position(-2.6f, y + 1.45f).angle((float) Math.toRadians(-20)));
            world.addShape(body, Polygon.box(0.4f, 0.4f), material);
        }
    }

    private static void bouncing(World world) {
        for (int i = 0; i <= 10; i++) {
            int body = world.createBody(new BodyDef().position(2f * i - 10f, 10f));
            world.addShape(body, Circle.of(0.5f), new Material().restitution(i / 10f));
        }
    }

    private static void collisions(World world) {
        Material bouncy = new Material().restitution(1f).friction(0f);
        box(world, 0f, 15f, 12f, 0.25f);
        for (int i = 0; i < 40; i++) {
            int row = i / 8;
            BodyDef def = new BodyDef()
                    .position(2.5f * (i % 8) - 8.75f, 2f + 2.5f * row)
                    .velocity(4f * (float) Math.cos(i), 4f * (float) Math.sin(i));
            Shape shape = i % 2 == 0 ? Circle.of(0.4f) : Polygon.box(0.4f, 0.4f);
            world.addShape(world.createBody(def), shape, bouncy);
        }
    }

    private static void box(World world, float x, float y, float halfWidth, float halfHeight) {
        int body = world.createBody(new BodyDef().type(BodyType.STATIC).position(x, y));
        world.addShape(body, Polygon.box(halfWidth, halfHeight), PLAIN);
    }
}
