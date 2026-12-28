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

    /** One per worker. */
    private SearchBuffer[] buffers = {new SearchBuffer()};

    /** For each element of {@link #moved}, which worker handled it, and where its pairs start and end. */
    private int[] searchWorker;

    private int[] searchStart;
    private int[] searchEnd;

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
        searchWorker = new int[initialCapacity];
        searchStart = new int[initialCapacity];
        searchEnd = new int[initialCapacity];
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
     * Returns whether {@link #move} would change anything. This is safe to call from several threads at once.
     *
     * @param proxy the object's proxy
     * @param box an array holding the new bounding box
     * @param offset the position of the box in the array
     * @param dx the expected movement along x until the next update
     * @param dy the expected movement along y until the next update
     * @return whether the stored box must be replaced
     */
    public boolean isStale(int proxy, float[] box, int offset, float dx, float dy) {
        return tree(proxy).isStale(proxy >> 1, box, offset, dx, dy);
    }

    /**
     * Sets how many threads can search at the same time.
     *
     * @param workers the number of threads
     */
    public void setWorkers(int workers) {
        buffers = new SearchBuffer[workers];
        for (int i = 0; i < workers; i++) {
            buffers[i] = new SearchBuffer();
        }
    }

    /**
     * Finds all overlapping pairs with at least one object that was added or moved since the last call, each pair once.
     * This includes pairs that already overlapped before.
     */
    public void findPairs() {
        beginSearch();
        search(0, movedCount, 0);
        finishSearch();
    }

    /**
     * Starts the same search as {@link #findPairs}, but for several threads. They must then together call
     * {@link #search} for all objects that moved, and one of them {@link #finishSearch} at the end.
     */
    public void beginSearch() {
        if (movedCount > searchWorker.length) {
            searchWorker = new int[moved.length];
            searchStart = new int[moved.length];
            searchEnd = new int[moved.length];
        }
        int maxProxies = 0;
        for (SearchBuffer buffer : buffers) {
            maxProxies = Math.max(maxProxies, buffer.proxies.length);
        }
        for (SearchBuffer buffer : buffers) {
            // Which thread finds which pairs differs from step to step. Making room for the largest result so far in
            // all
            // buffers prevents that one of them still has to grow long after the start.
            buffer.begin(maxProxies, pairs.length);
        }
    }

    /**
     * Returns the number of objects that were added or moved since the last search.
     *
     * @return the number of objects
     */
    public int movedCount() {
        return movedCount;
    }

    /**
     * Searches pairs for some of the objects that moved.
     *
     * @param from the index of the first object
     * @param to the index after the last object
     * @param worker the number of the thread, from 0
     */
    public void search(int from, int to, int worker) {
        SearchBuffer buffer = buffers[worker];
        for (int i = from; i < to; i++) {
            int proxy = moved[i];
            searchWorker[i] = worker;
            searchStart[i] = buffer.pairsLength;
            collectPairs(proxy, 0, buffer);
            if ((proxy & 1) == 0) {
                collectPairs(proxy, 1, buffer);
            }
            searchEnd[i] = buffer.pairsLength;
        }
    }

    /** Collects the pairs of all threads, in an order that does not depend on which thread found them. */
    public void finishSearch() {
        int length = 0;
        for (int i = 0; i < movedCount; i++) {
            int size = searchEnd[i] - searchStart[i];
            if (length + size > pairs.length) {
                pairs = Arrays.copyOf(pairs, Math.max(length + size, 2 * pairs.length));
            }
            System.arraycopy(buffers[searchWorker[i]].pairs, searchStart[i], pairs, length, size);
            length += size;
            movedIndex[moved[i]] = NOT_MOVED;
        }
        pairCount = length / 2;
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

    private void collectPairs(int proxy, int kind, SearchBuffer buffer) {
        DynamicTree tree = trees[kind];
        int data = tree(proxy).userData(proxy >> 1);
        tree.findOverlaps(tree(proxy).boxes(), boxOffset(proxy), buffer);
        for (int i = 0; i < buffer.count; i++) {
            int leaf = buffer.proxies[i];
            int other = 2 * leaf + kind;
            // When both moved, each finds the other: only the lowest proxy reports the pair.
            boolean reportedByOther = other < proxy && movedIndex[other] != NOT_MOVED;
            if (other != proxy && !reportedByOther) {
                buffer.addPair(data, tree.userData(leaf));
            }
        }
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
