package be.imgn.physics.dynamics;

import be.imgn.physics.math.Checks;

/**
 * The settings of a world. By default gravity is 9.81 metres per second squared downwards, and a step simulates 1/60
 * second in 4 substeps. Sleeping is on. The world copies the values, so an instance can be reused.
 */
public final class WorldConfig {

    private static final float DEFAULT_GRAVITY = -9.81f;
    private static final float DEFAULT_TIMESTEP = 1f / 60f;
    private static final int DEFAULT_SUBSTEPS = 4;
    private static final int DEFAULT_CAPACITY = 256;

    private float gravityX;
    private float gravityY = DEFAULT_GRAVITY;
    private float timestep = DEFAULT_TIMESTEP;
    private int substeps = DEFAULT_SUBSTEPS;
    private boolean sleeping = true;
    private int workers = 1;
    private boolean simd = true;
    private int initialCapacity = DEFAULT_CAPACITY;

    /** Creates a configuration with the default values. */
    public WorldConfig() {}

    /**
     * Sets the acceleration that applies to all dynamic bodies.
     *
     * @param x the x component, in metres per second squared
     * @param y the y component, in metres per second squared
     * @return this configuration
     * @throws IllegalArgumentException if a value is not finite
     */
    public WorldConfig gravity(float x, float y) {
        gravityX = Checks.finite(x, "gravity x");
        gravityY = Checks.finite(y, "gravity y");
        return this;
    }

    float gravityX() {
        return gravityX;
    }

    float gravityY() {
        return gravityY;
    }

    /**
     * Sets the time that one step simulates.
     *
     * @param seconds the time in seconds, positive
     * @return this configuration
     * @throws IllegalArgumentException if the value is not positive and finite
     */
    public WorldConfig timestep(float seconds) {
        timestep = Checks.positive(seconds, "timestep");
        return this;
    }

    float timestep() {
        return timestep;
    }

    /**
     * Sets the number of parts that a step is divided into. More substeps make stacks and fast collisions more
     * accurate, at a proportional cost. Collisions are detected once per step.
     *
     * @param count the number of substeps, at least 1
     * @return this configuration
     * @throws IllegalArgumentException if the value is less than 1
     */
    public WorldConfig substeps(int count) {
        substeps = atLeastOne(count, "substeps");
        return this;
    }

    int substeps() {
        return substeps;
    }

    /**
     * Sets whether bodies can fall asleep. A group of touching bodies that has been almost motionless for half a second
     * then stops completely and costs hardly any time, until something disturbs it.
     *
     * @param enabled whether bodies can fall asleep
     * @return this configuration
     */
    public WorldConfig sleeping(boolean enabled) {
        sleeping = enabled;
        return this;
    }

    boolean sleeping() {
        return sleeping;
    }

    /**
     * Sets the number of threads that simulate the world, including the one that calls {@link World#step}. By default,
     * everything runs on the calling thread. The number of threads never affects the result. More threads than
     * processor cores make a step slower.
     *
     * <p>A world with more than one worker must be closed after use, or its threads remain.
     *
     * @param count the number of threads, at least 1
     * @return this configuration
     * @throws IllegalArgumentException if the value is less than 1
     */
    public WorldConfig workers(int count) {
        workers = atLeastOne(count, "workers");
        return this;
    }

    int workers() {
        return workers;
    }

    /** Sets whether to use the Vector API if it is available. Only for tests, because it never affects the result. */
    WorldConfig simd(boolean value) {
        simd = value;
        return this;
    }

    boolean simd() {
        return simd;
    }

    /**
     * Sets the number of bodies to reserve space for. The world grows beyond it when needed.
     *
     * @param bodies the number of bodies, at least 1
     * @return this configuration
     * @throws IllegalArgumentException if the value is less than 1
     */
    public WorldConfig initialCapacity(int bodies) {
        initialCapacity = atLeastOne(bodies, "initial capacity");
        return this;
    }

    int initialCapacity() {
        return initialCapacity;
    }

    private static int atLeastOne(int value, String name) {
        if (value < 1) {
            throw new IllegalArgumentException(name + " must be at least 1: " + value);
        }
        return value;
    }
}
