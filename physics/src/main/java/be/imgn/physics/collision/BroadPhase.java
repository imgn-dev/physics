package be.imgn.physics.collision;

import be.imgn.physics.geometry.kernel.Bounds;
import java.util.Arrays;

/**
 * Finds pairs of objects whose bounding boxes overlap, looking only at objects that moved.
 *
 * <p>Static objects have a tree of their own. They never pair with each other, and moving objects do not disturb their
 * tree.
 */
public final class BroadPhase {

    private static final float MARGIN = 0.1f;
    private static final int NOT_MOVED = -1;

    /** Indexed by the lowest bit of a proxy; the other bits are the proxy in that tree. */
    private final DynamicTree[] trees;

    /** The proxies whose stored box changed since the last search, in no particular order. */
    private int[] moved;

    private int movedCount;
    /** For each proxy, its position in {@link #moved}. */
    private int[] movedIndex;

    private int[] pairs;
    private int pairCount;

    /**
     * Creates an empty broad phase.
     *
     * @param initialCapacity the number of objects to reserve space for, at least 1
     */
    public BroadPhase(int initialCapacity) {
        // Static objects hardly ever move, so a margin would only add false pairs.
        trees = new DynamicTree[] {new DynamicTree(MARGIN, initialCapacity), new DynamicTree(0f, initialCapacity)};
        moved = new int[initialCapacity];
        movedIndex = new int[2 * initialCapacity];
        Arrays.fill(movedIndex, NOT_MOVED);
        pairs = new int[2 * initialCapacity];
    }

    /**
     * Adds an object.
     *
     * @param box an array holding the object's bounding box
     * @param offset the position of the box in the array
     * @param isStatic whether the object is static
     * @param data the value that represents the object in pairs, unique to it
     * @return the object's proxy
     */
    public int add(float[] box, int offset, boolean isStatic, int data) {
        int kind = isStatic ? 1 : 0;
        int proxy = 2 * trees[kind].insert(box, offset, data) + kind;
        if (proxy >= movedIndex.length) {
            int oldLength = movedIndex.length;
            movedIndex = Arrays.copyOf(movedIndex, Math.max(2 * oldLength, proxy + 1));
            Arrays.fill(movedIndex, oldLength, movedIndex.length, NOT_MOVED);
        }
        markMoved(proxy);
        return proxy;
    }

    /**
     * Removes an object. Its proxy may be reused by a later addition.
     *
     * @param proxy the object's proxy
     */
    public void remove(int proxy) {
        int index = movedIndex[proxy];
        if (index != NOT_MOVED) {
            movedCount--;
            int last = moved[movedCount];
            moved[index] = last;
            movedIndex[last] = index;
            movedIndex[proxy] = NOT_MOVED;
        }
        tree(proxy).remove(proxy >> 1);
    }

    /**
     * Updates the bounding box of an object.
     *
     * @param proxy the object's proxy
     * @param box an array holding the new bounding box
     * @param offset the position of the box in the array
     * @param dx the expected movement along x until the next update
     * @param dy the expected movement along y until the next update
     */
    public void move(int proxy, float[] box, int offset, float dx, float dy) {
        if (tree(proxy).move(proxy >> 1, box, offset, dx, dy)) {
            markMoved(proxy);
        }
    }

    /**
     * Whether the stored boxes of two objects overlap. A pair stays relevant for as long as they do.
     *
     * @param proxyA the first object's proxy
     * @param proxyB the second object's proxy
     * @return whether the boxes overlap
     */
    public boolean overlap(int proxyA, int proxyB) {
        return Bounds.overlap(
                tree(proxyA).boxes(), boxOffset(proxyA), tree(proxyB).boxes(), boxOffset(proxyB));
    }

    /**
     * Finds all overlapping pairs with at least one object that was added or moved since the last call, each pair once.
     * This includes pairs that already overlapped before.
     */
    public void findPairs() {
        pairCount = 0;
        for (int i = 0; i < movedCount; i++) {
            int proxy = moved[i];
            collectPairs(proxy, 0);
            if ((proxy & 1) == 0) {
                collectPairs(proxy, 1);
            }
        }
        for (int i = 0; i < movedCount; i++) {
            movedIndex[moved[i]] = NOT_MOVED;
        }
        movedCount = 0;
    }

    /** The tree of all objects that are not static, for queries. Its user data is that of the objects. */
    @SuppressWarnings("checkstyle:JavadocMethod")
    public DynamicTree movingTree() {
        return trees[0];
    }

    /** The tree of all static objects, for queries. */
    @SuppressWarnings("checkstyle:JavadocMethod")
    public DynamicTree staticTree() {
        return trees[1];
    }

    public int pairCount() {
        return pairCount;
    }

    /**
     * Returns the object of a pair with the lowest data.
     *
     * @param pair the index of the pair
     * @return the object's data
     */
    public int pairA(int pair) {
        return pairs[2 * pair];
    }

    /**
     * Returns the object of a pair with the highest data.
     *
     * @param pair the index of the pair
     * @return the object's data
     */
    public int pairB(int pair) {
        return pairs[2 * pair + 1];
    }

    private void collectPairs(int proxy, int kind) {
        DynamicTree tree = trees[kind];
        float[] boxes = tree(proxy).boxes();
        int box = boxOffset(proxy);
        int data = tree(proxy).userData(proxy >> 1);
        for (int leaf = tree.firstOverlap(boxes, box);
                leaf != DynamicTree.NULL;
                leaf = tree.nextOverlap(leaf, boxes, box)) {
            int other = 2 * leaf + kind;
            // When both moved, each finds the other: only the lowest proxy reports the pair.
            boolean reportedByOther = other < proxy && movedIndex[other] != NOT_MOVED;
            if (other != proxy && !reportedByOther) {
                addPair(data, tree.userData(leaf));
            }
        }
    }

    private void addPair(int a, int b) {
        if (2 * pairCount == pairs.length) {
            pairs = Arrays.copyOf(pairs, 2 * pairs.length);
        }
        pairs[2 * pairCount] = Math.min(a, b);
        pairs[2 * pairCount + 1] = Math.max(a, b);
        pairCount++;
    }

    private void markMoved(int proxy) {
        if (movedIndex[proxy] != NOT_MOVED) {
            return;
        }
        if (movedCount == moved.length) {
            moved = Arrays.copyOf(moved, 2 * moved.length);
        }
        moved[movedCount] = proxy;
        movedIndex[proxy] = movedCount;
        movedCount++;
    }

    private DynamicTree tree(int proxy) {
        return trees[proxy & 1];
    }

    private static int boxOffset(int proxy) {
        return Bounds.STRIDE * (proxy >> 1);
    }
}
