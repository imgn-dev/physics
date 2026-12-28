package be.imgn.physics.dynamics;

import java.util.Arrays;

/**
 * Decides in which order to solve everything that is awake, so that parts of it can run in parallel.
 *
 * <p>Small islands come first. Each is solved as a whole by one thread, and several of them together form a block, to
 * have enough work to be worth handing out. The large islands follow. Their constraints are sorted by colour, and all
 * threads work on one colour at a time.
 *
 * <p>The order affects the result of the solver, so it must only depend on the state of the world, and never on the
 * number of threads.
 */
@SuppressWarnings("checkstyle:VisibilityModifier")
final class Schedule {

    /** Islands with at least this many contacts and joints are large. */
    private static final int LARGE_ISLAND = 256;

    /** The least amount of work in a block, counting a body as 1. */
    private static final int BLOCK_WORK = 512;

    /** How much more work a contact or joint is than a body. */
    private static final int CONSTRAINT_WORK = 4;

    /** The number of strips into which the space of the large islands is divided, to sort the bodies. */
    private static final int STRIPS = 1024;

    private static final int NONE = -1;

    /** The awake dynamic bodies, from position 1. Position 0 stands for all static bodies. */
    int[] bodyList;

    /** The position after the last body. */
    int bodyEnd;

    /** For each awake body, its position, and 0 for static bodies. */
    int[] position;

    /** The contacts that need solving. */
    int[] contactList;

    int contactCount;

    /** The joints that need solving. */
    int[] jointList;

    int jointCount;

    /** The number of blocks. Block i covers the elements of each list from start i up to start i + 1. */
    int blockCount;

    int[] blockBodies;
    int[] blockContacts;
    int[] blockJoints;

    final Colouring contactColours;
    final Colouring jointColours;

    private final Bodies bodies;
    private final Contacts contacts;
    private final Joints joints;
    private final Islands islands;

    /** For each root, the number of bodies in its island, and then the position of the next one. */
    private int[] islandBodies;

    /** For each root, the number of contacts and joints in its island. */
    private int[] islandConstraints;

    /** For each body, the head of a list of contacts, and for each contact, the next one in the list. */
    private int[] firstContact;

    private int[] nextContact;

    /** The same for joints. */
    private int[] firstJoint;

    private int[] nextJoint;

    private final int[] stripStarts = new int[STRIPS + 1];
    private int[] strips;
    private int[] unsorted;

    Schedule(Bodies bodies, Contacts contacts, Joints joints, Islands islands, int capacity) {
        this.bodies = bodies;
        this.contacts = contacts;
        this.joints = joints;
        this.islands = islands;
        contactColours = new Colouring(capacity);
        jointColours = new Colouring(capacity);
        contactList = new int[capacity];
        nextContact = new int[capacity];
        jointList = new int[capacity];
        nextJoint = new int[capacity];
        allocateBodies(capacity);
    }

    /** Makes the schedule for the current islands. */
    void build() {
        reserve();
        listConstraints();
        placeBodies();
        placeConstraints();
    }

    /** The position after the bodies of small islands, which is where those of large islands start. */
    int smallBodyEnd() {
        return blockBodies[blockCount];
    }

    private void reserve() {
        int end = bodies.handles.slotEnd();
        if (end > position.length) {
            allocateBodies(Math.max(end, 2 * position.length));
        }
        Arrays.fill(islandBodies, 0, end, 0);
        Arrays.fill(islandConstraints, 0, end, 0);
        Arrays.fill(position, 0, end, SolverBodies.STATIC);
        Arrays.fill(firstContact, 0, end, NONE);
        Arrays.fill(firstJoint, 0, end, NONE);
        if (contacts.count > contactList.length) {
            contactList = new int[Math.max(contacts.count, 2 * contactList.length)];
            nextContact = new int[contactList.length];
        }
        if (joints.handles.slotEnd() > jointList.length) {
            jointList = new int[Math.max(joints.handles.slotEnd(), 2 * jointList.length)];
            nextJoint = new int[jointList.length];
        }
    }

    /** Lists the contacts and joints of each awake body. If both bodies are dynamic, only the first one lists it. */
    private void listConstraints() {
        // Going backwards leaves each list in ascending order.
        for (int i = contacts.touchingCount - 1; i >= 0; i--) {
            int contact = contacts.touching[i];
            int a = contacts.bodyA[contact];
            int body = bodies.dynamic[a] ? a : contacts.bodyB[contact];
            if (bodies.active[body]) {
                nextContact[contact] = firstContact[body];
                firstContact[body] = contact;
                islandConstraints[islands.root[body]]++;
            }
        }
        for (int joint = joints.handles.slotEnd() - 1; joint >= 0; joint--) {
            if (joints.isAwake(joint)) {
                int a = joints.bodyA[joint];
                int body = bodies.dynamic[a] ? a : joints.bodyB[joint];
                nextJoint[joint] = firstJoint[body];
                firstJoint[body] = joint;
                islandConstraints[islands.root[body]]++;
            }
        }
    }

    /** Puts the bodies of each island next to each other, and divides the small islands into blocks. */
    private void placeBodies() {
        int end = bodies.handles.slotEnd();
        for (int i = 0; i < end; i++) {
            if (bodies.isAwake(i)) {
                islandBodies[islands.root[i]]++;
            }
        }
        int next = SolverBodies.STATIC + 1;
        int work = 0;
        blockCount = 0;
        for (int root = 0; root < end; root++) {
            int size = islandBodies[root];
            if (size > 0 && !isLarge(root)) {
                if (work == 0) {
                    blockBodies[blockCount] = next;
                    blockCount++;
                }
                work += size + CONSTRAINT_WORK * islandConstraints[root];
                if (work >= BLOCK_WORK) {
                    work = 0;
                }
                islandBodies[root] = next;
                next += size;
            }
        }
        blockBodies[blockCount] = next;

        bodyEnd = next;
        for (int i = 0; i < end; i++) {
            if (bodies.isAwake(i)) {
                int root = islands.root[i];
                if (isLarge(root)) {
                    bodyList[bodyEnd] = i;
                    bodyEnd++;
                } else {
                    bodyList[islandBodies[root]] = i;
                    islandBodies[root]++;
                }
            }
        }
        sortLargeBodies(next);
        for (int i = SolverBodies.STATIC + 1; i < bodyEnd; i++) {
            position[bodyList[i]] = i;
        }
    }

    private boolean isLarge(int root) {
        return islandConstraints[root] >= LARGE_ISLAND;
    }

    /**
     * Sorts the bodies of large islands along the longest side of the space that they take up. When each thread handles
     * one part of the list, only the bodies at the borders between those parts are used by two threads.
     */
    private void sortLargeBodies(int first) {
        float minX = Float.POSITIVE_INFINITY;
        float minY = Float.POSITIVE_INFINITY;
        float maxX = Float.NEGATIVE_INFINITY;
        float maxY = Float.NEGATIVE_INFINITY;
        for (int i = first; i < bodyEnd; i++) {
            int body = bodyList[i];
            minX = Math.min(minX, bodies.centerX[body]);
            minY = Math.min(minY, bodies.centerY[body]);
            maxX = Math.max(maxX, bodies.centerX[body]);
            maxY = Math.max(maxY, bodies.centerY[body]);
        }
        boolean alongX = maxX - minX >= maxY - minY;
        float[] coordinates = alongX ? bodies.centerX : bodies.centerY;
        float min = alongX ? minX : minY;
        float scale = STRIPS / Math.max(maxX - minX, maxY - minY);

        Arrays.fill(stripStarts, 0);
        for (int i = first; i < bodyEnd; i++) {
            int body = bodyList[i];
            // Converting to an int turns NaN into 0, so this works for any input.
            int strip = Math.clamp((int) ((coordinates[body] - min) * scale), 0, STRIPS - 1);
            strips[i] = strip;
            unsorted[i] = body;
            stripStarts[strip + 1]++;
        }
        stripStarts[0] = first;
        for (int strip = 0; strip < STRIPS; strip++) {
            stripStarts[strip + 1] += stripStarts[strip];
        }
        for (int i = first; i < bodyEnd; i++) {
            bodyList[stripStarts[strips[i]]] = unsorted[i];
            stripStarts[strips[i]]++;
        }
    }

    /** Lists the constraints in the order of the bodies, and then sorts those of large islands by colour. */
    private void placeConstraints() {
        contactCount = 0;
        jointCount = 0;
        for (int block = 0; block < blockCount; block++) {
            blockContacts[block] = contactCount;
            blockJoints[block] = jointCount;
            for (int i = blockBodies[block]; i < blockBodies[block + 1]; i++) {
                addConstraints(bodyList[i]);
            }
        }
        blockContacts[blockCount] = contactCount;
        blockJoints[blockCount] = jointCount;
        for (int i = smallBodyEnd(); i < bodyEnd; i++) {
            addConstraints(bodyList[i]);
        }

        int firstLarge = blockContacts[blockCount];
        contactColours.clear(bodyEnd);
        for (int i = firstLarge; i < contactCount; i++) {
            int contact = contactList[i];
            contactColours.choose(i - firstLarge, position[contacts.bodyA[contact]], position[contacts.bodyB[contact]]);
        }
        contactColours.sort(contactList, firstLarge, contactCount - firstLarge);

        firstLarge = blockJoints[blockCount];
        jointColours.clear(bodyEnd);
        for (int i = firstLarge; i < jointCount; i++) {
            int joint = jointList[i];
            jointColours.choose(i - firstLarge, position[joints.bodyA[joint]], position[joints.bodyB[joint]]);
        }
        jointColours.sort(jointList, firstLarge, jointCount - firstLarge);
    }

    private void addConstraints(int body) {
        for (int contact = firstContact[body]; contact != NONE; contact = nextContact[contact]) {
            contactList[contactCount] = contact;
            contactCount++;
        }
        for (int joint = firstJoint[body]; joint != NONE; joint = nextJoint[joint]) {
            jointList[jointCount] = joint;
            jointCount++;
        }
    }

    private void allocateBodies(int capacity) {
        // One more, for the position of the static bodies.
        bodyList = new int[capacity + 1];
        strips = new int[capacity + 1];
        unsorted = new int[capacity + 1];
        position = new int[capacity];
        islandBodies = new int[capacity];
        islandConstraints = new int[capacity];
        firstContact = new int[capacity];
        firstJoint = new int[capacity];
        blockBodies = new int[capacity + 1];
        blockContacts = new int[capacity + 1];
        blockJoints = new int[capacity + 1];
    }
}
