package be.imgn.physics.collision;

import be.imgn.physics.geometry.kernel.Bounds;
import java.util.Arrays;

/**
 * A binary tree of bounding boxes that supports moving objects. Each leaf is a proxy for one object, and each inner
 * node has two children and a box around both.
 *
 * <p>Leaves store a fattened box, larger than the object, so that small movements leave the tree unchanged. Nodes live
 * in flat arrays; a proxy is the index of its leaf and stays the same until it is removed.
 *
 * <p>Reading from several threads at once is safe as long as no thread modifies the tree, except with
 * {@link #findOverlaps}, which stores its result in the tree.
 */
public final class DynamicTree {

    /** Marks the absence of a node. */
    public static final int NULL = -1;

    /** More than the height of a balanced tree with as many nodes as fit in an array. */
    private static final int MAX_HEIGHT = 64;

    /** How many margins larger than a fresh box a stored one may be, on each side, before it is replaced. */
    private static final float SHRINK_MARGINS = 4f;

    private final float margin;

    /** The nodes that {@link #findOverlaps} still has to visit: at most one per level, and the tree is balanced. */
    private final int[] stack = new int[MAX_HEIGHT];

    /** The result of {@link #findOverlaps}. */
    private int[] overlaps = new int[MAX_HEIGHT];

    private final float[] combined = new float[Bounds.STRIDE];
    private final float[] scratch = new float[Bounds.STRIDE];

    private float[] boxes;
    /** The parent of a node in use, or the next free node of an unused one. */
    private int[] parent;

    private int[] child1;
    private int[] child2;
    /** Zero for leaves. */
    private int[] height;

    private int[] userData;
    private int root = NULL;
    private int freeList;

    /**
     * Creates an empty tree.
     *
     * @param margin how far a leaf's box extends beyond its object on each side
     * @param initialCapacity the number of objects to reserve space for, at least 1
     */
    public DynamicTree(float margin, int initialCapacity) {
        this.margin = margin;
        int nodes = 2 * initialCapacity;
        boxes = new float[Bounds.STRIDE * nodes];
        parent = new int[nodes];
        child1 = new int[nodes];
        child2 = new int[nodes];
        height = new int[nodes];
        userData = new int[nodes];
        linkFreeNodes(0);
    }

    /**
     * Adds an object.
     *
     * @param box an array holding the object's bounding box
     * @param offset the position of the box in the array
     * @param data a value to associate with the object
     * @return the object's proxy
     */
    public int insert(float[] box, int offset, int data) {
        int leaf = allocateNode();
        child1[leaf] = NULL;
        child2[leaf] = NULL;
        height[leaf] = 0;
        userData[leaf] = data;
        Bounds.fatten(box, offset, margin, 0f, 0f, boxes, Bounds.STRIDE * leaf);
        insertLeaf(leaf);
        return leaf;
    }

    /**
     * Removes an object. Its proxy may be reused by a later insertion.
     *
     * @param proxy the object's proxy
     */
    public void remove(int proxy) {
        removeLeaf(proxy);
        freeNode(proxy);
    }

    /**
     * Updates the bounding box of an object.
     *
     * @param proxy the object's proxy
     * @param box an array holding the new bounding box
     * @param offset the position of the box in the array
     * @param dx the expected movement along x until the next update, to reduce how often the tree changes
     * @param dy the expected movement along y until the next update
     * @return whether the stored box changed
     */
    public boolean move(int proxy, float[] box, int offset, float dx, float dy) {
        int stored = Bounds.STRIDE * proxy;
        Bounds.fatten(box, offset, margin, dx, dy, scratch, 0);
        if (Bounds.contains(boxes, stored, box, offset)) {
            // Still covered. Replace the box only if it has become needlessly large, such as after a sudden stop. The
            // expected movement counts as slack, or a fast object's box would be replaced on almost every update.
            float slack = SHRINK_MARGINS * margin + Math.max(Math.abs(dx), Math.abs(dy));
            Bounds.fatten(scratch, 0, slack, 0f, 0f, scratch, 0);
            if (Bounds.contains(scratch, 0, boxes, stored)) {
                return false;
            }
            Bounds.fatten(box, offset, margin, dx, dy, scratch, 0);
        }
        removeLeaf(proxy);
        System.arraycopy(scratch, 0, boxes, stored, Bounds.STRIDE);
        insertLeaf(proxy);
        return true;
    }

    /**
     * Finds the first object whose stored box overlaps a box. To visit all of them:
     *
     * <pre>{@code
     * for (int proxy = tree.firstOverlap(box, 0);
     *         proxy != DynamicTree.NULL;
     *         proxy = tree.nextOverlap(proxy, box, 0)) {
     *     ...
     * }
     * }</pre>
     *
     * <p>The tree must not change during the loop.
     *
     * @param box an array holding the box
     * @param offset the position of the box in the array
     * @return the proxy, or {@link #NULL} if there is none
     */
    public int firstOverlap(float[] box, int offset) {
        return findOverlap(root, box, offset);
    }

    /**
     * Finds the object that follows another one in an overlap query.
     *
     * @param proxy the proxy returned by the previous call
     * @param box an array holding the box
     * @param offset the position of the box in the array
     * @return the proxy, or {@link #NULL} if there are no more
     */
    public int nextOverlap(int proxy, float[] box, int offset) {
        return findOverlap(skipSubtree(proxy), box, offset);
    }

    /**
     * Finds the first object whose stored box is touched by a ray. Works like {@link #firstOverlap}, except that the
     * ray may be shortened during the loop, to skip everything beyond a hit.
     *
     * @param ox the x coordinate of the start of the ray
     * @param oy the y coordinate of the start of the ray
     * @param dx the x component of the ray
     * @param dy the y component of the ray
     * @param limit the fraction of the ray to consider
     * @return the proxy, or {@link #NULL} if there is none
     */
    public int firstOnRay(float ox, float oy, float dx, float dy, float limit) {
        return findOnRay(root, ox, oy, dx, dy, limit);
    }

    /**
     * Finds the object that follows another one in a ray query. Objects are not ordered by distance.
     *
     * @param proxy the proxy returned by the previous call
     * @param ox the x coordinate of the start of the ray
     * @param oy the y coordinate of the start of the ray
     * @param dx the x component of the ray
     * @param dy the y component of the ray
     * @param limit the fraction of the ray to consider
     * @return the proxy, or {@link #NULL} if there are no more
     */
    public int nextOnRay(int proxy, float ox, float oy, float dx, float dy, float limit) {
        return findOnRay(skipSubtree(proxy), ox, oy, dx, dy, limit);
    }

    public int userData(int proxy) {
        return userData[proxy];
    }

    /** The array holding all stored boxes; the box of a proxy starts at {@code Bounds.STRIDE * proxy}. */
    @SuppressWarnings("checkstyle:JavadocMethod")
    float[] boxes() {
        return boxes;
    }

    int root() {
        return root;
    }

    int parent(int node) {
        return parent[node];
    }

    int child1(int node) {
        return child1[node];
    }

    int child2(int node) {
        return child2[node];
    }

    int height(int node) {
        return height[node];
    }

    /**
     * Finds all objects whose stored box overlaps a box, in the same order as {@link #firstOverlap}. This is faster,
     * but needs memory for the result.
     *
     * @param box an array holding the box
     * @param offset the position of the box in the array
     * @return the number of objects; {@link #overlap} returns each of them, until the next call
     */
    int findOverlaps(float[] box, int offset) {
        int count = 0;
        int depth = 0;
        int node = root;
        while (node != NULL) {
            if (Bounds.overlap(boxes, Bounds.STRIDE * node, box, offset)) {
                int first = child1[node];
                if (first != NULL) {
                    stack[depth] = child2[node];
                    depth++;
                    node = first;
                    continue;
                }
                if (count == overlaps.length) {
                    overlaps = Arrays.copyOf(overlaps, 2 * count);
                }
                overlaps[count] = node;
                count++;
            }
            depth--;
            node = depth < 0 ? NULL : stack[depth];
        }
        return count;
    }

    int overlap(int i) {
        return overlaps[i];
    }

    /** Walks the tree in depth-first order. Following parent links makes a stack unnecessary. */
    private int findOverlap(int start, float[] box, int offset) {
        int node = start;
        while (node != NULL) {
            if (!Bounds.overlap(boxes, Bounds.STRIDE * node, box, offset)) {
                node = skipSubtree(node);
            } else if (child1[node] == NULL) {
                return node;
            } else {
                node = child1[node];
            }
        }
        return NULL;
    }

    private int findOnRay(int start, float ox, float oy, float dx, float dy, float limit) {
        int node = start;
        while (node != NULL) {
            if (!Bounds.overlapRay(boxes, Bounds.STRIDE * node, ox, oy, dx, dy, limit)) {
                node = skipSubtree(node);
            } else if (child1[node] == NULL) {
                return node;
            } else {
                node = child1[node];
            }
        }
        return NULL;
    }

    /** The node that follows a whole subtree in depth-first order. */
    private int skipSubtree(int start) {
        int node = start;
        int up = parent[node];
        while (up != NULL && child2[up] == node) {
            node = up;
            up = parent[node];
        }
        return up == NULL ? NULL : child2[up];
    }

    private void insertLeaf(int leaf) {
        if (root == NULL) {
            root = leaf;
            parent[leaf] = NULL;
            return;
        }
        int sibling = findSibling(leaf);
        int oldParent = parent[sibling];
        int newParent = allocateNode();
        parent[newParent] = oldParent;
        child1[newParent] = sibling;
        child2[newParent] = leaf;
        parent[sibling] = newParent;
        parent[leaf] = newParent;
        // A reused node still has its old values, which could be mistaken for being up to date.
        height[newParent] = 0;
        replaceChild(oldParent, sibling, newParent);
        refitUpwards(newParent);
    }

    /**
     * Picks the node to pair a new leaf with. A query visits a node with a probability proportional to its perimeter,
     * so this descends towards the smallest increase in total perimeter.
     */
    private int findSibling(int leaf) {
        int box = Bounds.STRIDE * leaf;
        int node = root;
        while (child1[node] != NULL) {
            float combined = Bounds.unionPerimeter(boxes, Bounds.STRIDE * node, boxes, box);
            float growth = combined - Bounds.perimeter(boxes, Bounds.STRIDE * node);

            // Stopping here creates a parent with the combined box. Going down makes this node grow instead.
            float costHere = combined;
            float cost1 = growth + descentCost(child1[node], box);
            float cost2 = growth + descentCost(child2[node], box);
            if (costHere < cost1 && costHere < cost2) {
                break;
            }
            node = cost1 < cost2 ? child1[node] : child2[node];
        }
        return node;
    }

    /** A lower bound of the perimeter added by inserting a box somewhere below a node. */
    private float descentCost(int node, int box) {
        float combined = Bounds.unionPerimeter(boxes, Bounds.STRIDE * node, boxes, box);
        return child1[node] == NULL ? combined : combined - Bounds.perimeter(boxes, Bounds.STRIDE * node);
    }

    private void removeLeaf(int leaf) {
        int oldParent = parent[leaf];
        if (oldParent == NULL) {
            root = NULL;
            return;
        }
        int sibling = child1[oldParent] == leaf ? child2[oldParent] : child1[oldParent];
        int grandParent = parent[oldParent];
        parent[sibling] = grandParent;
        replaceChild(grandParent, oldParent, sibling);
        freeNode(oldParent);
        refitUpwards(grandParent);
    }

    /** Updates a node and its ancestors after a change below it, up to the first one that stays the same. */
    private void refitUpwards(int start) {
        int node = start;
        while (node != NULL) {
            boolean changed = refit(node);
            int top = balance(node);
            if (!changed && top == node) {
                return;
            }
            node = parent[top];
        }
    }

    /** Updates the box and height of a node from its children, and returns whether they changed. */
    private boolean refit(int node) {
        int box = Bounds.STRIDE * node;
        int left = child1[node];
        int right = child2[node];
        Bounds.union(boxes, Bounds.STRIDE * left, boxes, Bounds.STRIDE * right, combined, 0);
        int newHeight = 1 + Math.max(height[left], height[right]);
        if (newHeight == height[node] && Bounds.equal(combined, 0, boxes, box)) {
            return false;
        }
        System.arraycopy(combined, 0, boxes, box, Bounds.STRIDE);
        height[node] = newHeight;
        return true;
    }

    /**
     * Restores the AVL property, that the heights of siblings differ by at most one, which keeps the tree shallow for
     * any insertion order. Both subtrees of the node must already have it.
     *
     * @return the node that is now at the top of the subtree
     */
    private int balance(int node) {
        int top = node;
        int difference = height[child2[top]] - height[child1[top]];
        while (Math.abs(difference) > 1) {
            int lowered = top;
            top = rotateUp(lowered, difference > 0 ? child2[lowered] : child1[lowered]);
            // A new leaf can end up next to a subtree of any height. One rotation then only moves the problem down.
            balance(lowered);
            refit(top);
            difference = height[child2[top]] - height[child1[top]];
        }
        return top;
    }

    /** Puts a child in the place of its parent. The parent becomes its child, and adopts its shorter subtree. */
    private int rotateUp(int node, int child) {
        boolean firstIsTaller = height[child1[child]] > height[child2[child]];
        int taller = firstIsTaller ? child1[child] : child2[child];
        int shorter = firstIsTaller ? child2[child] : child1[child];

        int up = parent[node];
        parent[child] = up;
        replaceChild(up, node, child);
        child1[child] = node;
        child2[child] = taller;
        parent[node] = child;
        replaceChild(node, child, shorter);
        parent[shorter] = node;

        refit(node);
        refit(child);
        return child;
    }

    /** Replaces a child of a node, or the root if the node is {@link #NULL}. */
    private void replaceChild(int node, int oldChild, int newChild) {
        if (node == NULL) {
            root = newChild;
        } else if (child1[node] == oldChild) {
            child1[node] = newChild;
        } else {
            child2[node] = newChild;
        }
    }

    private int allocateNode() {
        if (freeList == NULL) {
            int oldCapacity = parent.length;
            int newCapacity = 2 * oldCapacity;
            boxes = Arrays.copyOf(boxes, Bounds.STRIDE * newCapacity);
            parent = Arrays.copyOf(parent, newCapacity);
            child1 = Arrays.copyOf(child1, newCapacity);
            child2 = Arrays.copyOf(child2, newCapacity);
            height = Arrays.copyOf(height, newCapacity);
            userData = Arrays.copyOf(userData, newCapacity);
            linkFreeNodes(oldCapacity);
        }
        int node = freeList;
        freeList = parent[node];
        return node;
    }

    private void freeNode(int node) {
        parent[node] = freeList;
        freeList = node;
    }

    private void linkFreeNodes(int from) {
        for (int i = from; i < parent.length - 1; i++) {
            parent[i] = i + 1;
        }
        parent[parent.length - 1] = NULL;
        freeList = from;
    }
}
