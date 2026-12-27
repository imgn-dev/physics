package be.imgn.physics.collision;

import static org.assertj.core.api.Assertions.assertThat;

import be.imgn.physics.geometry.kernel.Bounds;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.Random;
import java.util.TreeMap;
import org.junit.jupiter.api.Test;

class DynamicTreeTest {

    private static final float MARGIN = 0.1f;

    private final DynamicTree tree = new DynamicTree(MARGIN, 1);

    @Test
    void emptyTreeHasNoOverlaps() {
        assertThat(query(box(0f, 0f, 100f))).isEmpty();
    }

    @Test
    void lastRemovalEmptiesTheTree() {
        int proxy = tree.insert(box(0f, 0f, 1f), 0, 7);
        assertThat(query(box(0f, 0f, 1f))).containsExactly(proxy);
        assertThat(tree.userData(proxy)).isEqualTo(7);
        tree.remove(proxy);
        assertThat(tree.root()).isEqualTo(DynamicTree.NULL);
        assertThat(query(box(0f, 0f, 1f))).isEmpty();
    }

    @Test
    void smallMovesKeepTheStoredBox() {
        int proxy = tree.insert(box(0f, 0f, 1f), 0, 0);
        assertThat(tree.move(proxy, box(0.05f, 0f, 1f), 0, 0f, 0f)).isFalse();
        assertThat(tree.move(proxy, box(0.2f, 0f, 1f), 0, 0f, 0f)).isTrue();
        assertThat(tree.move(proxy, box(0.2f, 0f, 1f), 0, 0f, 0f)).isFalse();
    }

    @Test
    void storedBoxCoversTheExpectedMovementAndShrinksAfterwards() {
        int proxy = tree.insert(box(0f, 0f, 1f), 0, 0);
        assertThat(tree.move(proxy, box(1f, 0f, 1f), 0, 5f, 0f)).isTrue();
        assertThat(tree.move(proxy, box(2f, 0f, 1f), 0, 5f, 0f)).isFalse();
        assertThat(query(box(7f, 0f, 0.5f))).containsExactly(proxy);
        // The object stopped, so the stretched box is far too large.
        assertThat(tree.move(proxy, box(2f, 0f, 1f), 0, 0f, 0f)).isTrue();
        assertThat(query(box(7f, 0f, 0.5f))).isEmpty();
    }

    @Test
    void sortedAndIdenticalInsertionsKeepTheTreeShallow() {
        int count = 4096;
        for (int i = 0; i < count; i++) {
            tree.insert(box(i, 0f, 0.5f), 0, i);
        }
        assertValid(count);
        for (int i = 0; i < count; i++) {
            tree.insert(box(0f, 0f, 0.5f), 0, i);
        }
        assertValid(2 * count);
        // The height of an AVL tree is below 1.45 log2(leaves + 2).
        assertThat(tree.height(tree.root())).isLessThan(19);
    }

    /** The new leaf is paired with the root, next to a subtree that is much taller. */
    @Test
    void insertingFarFromAClusterKeepsTheTreeBalanced() {
        for (int i = 0; i < 64; i++) {
            tree.insert(box(i % 8, i >> 3, 0.4f), 0, i);
        }
        tree.insert(box(1000f, 1000f, 0.4f), 0, 64);
        assertValid(65);
    }

    @Test
    void randomOperationsMatchBruteForce() {
        Random random = new Random(5);
        Map<Integer, float[]> objects = new TreeMap<>();
        for (int operation = 0; operation < 20_000; operation++) {
            // Alternates between phases that mostly grow and mostly shrink the tree.
            boolean growing = operation / 2000 % 2 == 0;
            int choice = random.nextInt(10);
            if (objects.isEmpty() || choice < (growing ? 4 : 1)) {
                float[] box = randomBox(random);
                int proxy = tree.insert(box, 0, operation);
                assertThat(objects.put(proxy, box)).isNull();
            } else {
                List<Map.Entry<Integer, float[]>> entries = new ArrayList<>(objects.entrySet());
                Map.Entry<Integer, float[]> entry = entries.get(random.nextInt(entries.size()));
                int proxy = entry.getKey();
                if (choice < 5) {
                    tree.remove(proxy);
                    objects.remove(proxy);
                } else {
                    float[] box = random.nextBoolean() ? randomBox(random) : nudge(entry.getValue(), random);
                    tree.move(proxy, box, 0, random.nextFloat(-1f, 1f), random.nextFloat(-1f, 1f));
                    objects.put(proxy, box);
                }
            }
            if (operation % 20 == 0) {
                assertValid(objects.size());
                assertQueryMatchesBruteForce(objects, randomBox(random));
            }
        }
    }

    private void assertQueryMatchesBruteForce(Map<Integer, float[]> objects, float[] box) {
        List<Integer> expected = new ArrayList<>();
        objects.forEach((proxy, tight) -> {
            assertThat(Bounds.contains(tree.boxes(), Bounds.STRIDE * proxy, tight, 0))
                    .isTrue();
            if (Bounds.overlap(tree.boxes(), Bounds.STRIDE * proxy, box, 0)) {
                expected.add(proxy);
            }
        });
        assertThat(query(box)).containsExactlyInAnyOrderElementsOf(expected);
    }

    private List<Integer> query(float[] box) {
        List<Integer> result = new ArrayList<>();
        for (int proxy = tree.firstOverlap(box, 0);
                proxy != DynamicTree.NULL;
                proxy = tree.nextOverlap(proxy, box, 0)) {
            result.add(proxy);
        }
        return result;
    }

    private void assertValid(int expectedLeaves) {
        int root = tree.root();
        if (root == DynamicTree.NULL) {
            assertThat(expectedLeaves).isZero();
            return;
        }
        assertThat(tree.parent(root)).isEqualTo(DynamicTree.NULL);
        assertThat(countLeaves(root)).isEqualTo(expectedLeaves);
    }

    private int countLeaves(int node) {
        int left = tree.child1(node);
        int right = tree.child2(node);
        if (left == DynamicTree.NULL) {
            assertThat(right).isEqualTo(DynamicTree.NULL);
            assertThat(tree.height(node)).isZero();
            return 1;
        }
        assertThat(tree.parent(left)).isEqualTo(node);
        assertThat(tree.parent(right)).isEqualTo(node);
        assertThat(tree.height(node)).isEqualTo(1 + Math.max(tree.height(left), tree.height(right)));
        assertThat(Math.abs(tree.height(left) - tree.height(right))).isLessThanOrEqualTo(1);
        float[] union = new float[Bounds.STRIDE];
        Bounds.union(tree.boxes(), Bounds.STRIDE * left, tree.boxes(), Bounds.STRIDE * right, union, 0);
        for (int i = 0; i < Bounds.STRIDE; i++) {
            assertThat(tree.boxes()[Bounds.STRIDE * node + i]).isEqualTo(union[i]);
        }
        return countLeaves(left) + countLeaves(right);
    }

    private static float[] box(float x, float y, float halfSize) {
        return new float[] {x - halfSize, y - halfSize, x + halfSize, y + halfSize};
    }

    private static float[] randomBox(Random random) {
        return box(random.nextFloat(-20f, 20f), random.nextFloat(-20f, 20f), random.nextFloat(0f, 2f));
    }

    private static float[] nudge(float[] box, Random random) {
        float dx = random.nextFloat(-0.1f, 0.1f);
        float dy = random.nextFloat(-0.1f, 0.1f);
        return new float[] {box[0] + dx, box[1] + dy, box[2] + dx, box[3] + dy};
    }
}
