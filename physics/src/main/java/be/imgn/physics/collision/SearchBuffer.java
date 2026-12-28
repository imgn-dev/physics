package be.imgn.physics.collision;

import java.util.Arrays;

/** Memory for one thread to search the trees, and for the pairs that it finds. */
@SuppressWarnings("checkstyle:VisibilityModifier")
final class SearchBuffer extends PaddedScratch {

    /** More than the height of a balanced tree with as many nodes as fit in an array. */
    private static final int MAX_HEIGHT = 64;

    private static final int INITIAL_CAPACITY = 256;

    /** The nodes that are still to be visited: at most one per level of the tree. */
    final int[] stack = new int[MAX_HEIGHT];

    /** The proxies that were found. */
    int[] proxies = new int[INITIAL_CAPACITY];

    int count;

    /** The pairs of all searches in this step, in two elements each. */
    int[] pairs = new int[INITIAL_CAPACITY];

    int pairsLength;

    /** Forgets all pairs, and makes sure that the arrays have at least the given lengths. */
    void begin(int minProxies, int minPairs) {
        pairsLength = 0;
        if (proxies.length < minProxies) {
            proxies = new int[minProxies];
        }
        if (pairs.length < minPairs) {
            pairs = new int[minPairs];
        }
    }

    void add(int proxy) {
        if (count == proxies.length) {
            proxies = Arrays.copyOf(proxies, 2 * count);
        }
        proxies[count] = proxy;
        count++;
    }

    void addPair(int a, int b) {
        if (pairsLength == pairs.length) {
            pairs = Arrays.copyOf(pairs, 2 * pairsLength);
        }
        pairs[pairsLength] = Math.min(a, b);
        pairs[pairsLength + 1] = Math.max(a, b);
        pairsLength += 2;
    }
}
