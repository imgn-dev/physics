package be.imgn.physics.simd;

/**
 * A copy of the state of both bodies of some successive contacts. Each thread needs its own.
 *
 * <p>Bodies are scattered over memory. Processors have instructions to read and write such elements, but not all have
 * both, and where the JVM has to imitate them, that costs far more than the rest of a kernel gains. Copying them one by
 * one before and after is about as fast as the best of those instructions, and works well everywhere.
 */
@SuppressWarnings("checkstyle:VisibilityModifier")
public final class BodyPairs {

    /** The maximum number of contacts, which is a multiple of the length of any vector. */
    public static final int CAPACITY = 64;

    public final float[] velAX = new float[CAPACITY];
    public final float[] velAY = new float[CAPACITY];
    public final float[] angularVelocityA = new float[CAPACITY];
    public final float[] velBX = new float[CAPACITY];
    public final float[] velBY = new float[CAPACITY];
    public final float[] angularVelocityB = new float[CAPACITY];

    /** How far body B has moved relative to body A since the start of the step. */
    public final float[] deltaX = new float[CAPACITY];

    public final float[] deltaY = new float[CAPACITY];

    /** The rotation of each body since the start of the step. */
    public final float[] cosA = new float[CAPACITY];

    public final float[] sinA = new float[CAPACITY];
    public final float[] cosB = new float[CAPACITY];
    public final float[] sinB = new float[CAPACITY];
}
