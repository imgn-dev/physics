package be.imgn.physics.simd;

/**
 * What the solver needs to know about the contacts of a step. The first arrays have one element for each contact. The
 * others have two parts of {@link #stride} elements: one for the first point of each contact, and one for the second.
 * That way, the same values of successive contacts are next to each other, as vectors need them.
 */
@SuppressWarnings("checkstyle:VisibilityModifier")
public final class ContactArrays {

    /** The distance between the two points of a contact in the arrays, which is also the maximum number of contacts. */
    public int stride;

    public int[] pointCount;

    public float[] normalX;
    public float[] normalY;
    public float[] friction;

    public float[] inverseMassA;
    public float[] inverseMassB;
    public float[] inverseInertiaA;
    public float[] inverseInertiaB;

    /** The contact point relative to each centre of mass, at the start of the step. */
    public float[] anchorAX;

    public float[] anchorAY;
    public float[] anchorBX;
    public float[] anchorBY;

    /** The separation at the start of the step, minus the part that follows from the anchors. */
    public float[] baseSeparation;

    /** The mass that the contact feels along the normal. */
    public float[] normalMass;

    public float[] tangentMass;

    /** The accumulated impulse along the normal. It is the total that must not pull, not each addition. */
    public float[] impulse;

    /** The accumulated friction, along the normal turned by 90 degrees counter-clockwise. */
    public float[] tangentImpulse;

    public float[] maxImpulse;

    /**
     * Creates arrays without contents.
     *
     * @param capacity the maximum number of contacts
     */
    public ContactArrays(int capacity) {
        allocate(capacity);
    }

    /**
     * Makes room for a number of contacts. This can lose the contents, which are only needed within a step.
     *
     * @param count the number of contacts
     */
    public void reserve(int count) {
        if (count > stride) {
            allocate(Math.max(count, 2 * stride));
        }
    }

    private void allocate(int capacity) {
        stride = capacity;
        pointCount = new int[capacity];
        normalX = new float[capacity];
        normalY = new float[capacity];
        friction = new float[capacity];
        inverseMassA = new float[capacity];
        inverseMassB = new float[capacity];
        inverseInertiaA = new float[capacity];
        inverseInertiaB = new float[capacity];
        anchorAX = new float[2 * capacity];
        anchorAY = new float[2 * capacity];
        anchorBX = new float[2 * capacity];
        anchorBY = new float[2 * capacity];
        baseSeparation = new float[2 * capacity];
        normalMass = new float[2 * capacity];
        tangentMass = new float[2 * capacity];
        impulse = new float[2 * capacity];
        tangentImpulse = new float[2 * capacity];
        maxImpulse = new float[2 * capacity];
    }
}
