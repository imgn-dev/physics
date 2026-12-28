package be.imgn.physics.simd;

/**
 * Solves several contacts at the same time. This is only possible if no two of them share a dynamic body. The result is
 * then bit-identical to solving them one by one.
 */
public interface ContactKernel {

    /** The highest speed at which bodies are pushed apart, in metres per second. */
    float MAX_PUSH_SPEED = 3f;

    /**
     * Returns how many contacts are solved at a time.
     *
     * @return the number of contacts, or 1 if this kernel cannot be used
     */
    int lanes();

    /**
     * Applies the accumulated impulses again.
     *
     * @param contacts the contacts
     * @param bodies the velocities of the bodies, which this changes
     * @param first the index of the first contact, which belongs to index 0 of the bodies
     * @param count the number of contacts, a multiple of {@link #lanes}
     */
    void warmStart(ContactArrays contacts, BodyPairs bodies, int first, int count);

    /**
     * Applies impulses to all points once.
     *
     * @param contacts the contacts, of which this changes the impulses
     * @param bodies the state of the bodies, of which this changes the velocities
     * @param first the index of the first contact, which belongs to index 0 of the bodies
     * @param count the number of contacts, a multiple of {@link #lanes}
     * @param inverseH one divided by the duration of a substep
     * @param biasRate the speed at which to correct each metre of overlap
     * @param massScale the factor by which overlapping contacts are weaker than rigid ones
     * @param impulseScale the part of the accumulated impulse that overlapping contacts give back
     */
    @SuppressWarnings("checkstyle:ParameterNumber")
    void solve(
            ContactArrays contacts,
            BodyPairs bodies,
            int first,
            int count,
            float inverseH,
            float biasRate,
            float massScale,
            float impulseScale);
}
