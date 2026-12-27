package be.imgn.physics.collision;

import static org.assertj.core.api.Assertions.assertThat;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Random;
import java.util.Set;
import org.junit.jupiter.api.Test;

class BroadPhaseTest {

    private final BroadPhase broadPhase = new BroadPhase(1);

    @Test
    void reportsEachPairOnceWithTheLowestDataFirst() {
        add(0f, false, 9);
        add(0.5f, false, 4);
        broadPhase.findPairs();
        assertThat(pairs()).containsExactly(new Pair(4, 9));
    }

    @Test
    void reportsNothingWhenNothingMoved() {
        add(0f, false, 1);
        add(0.5f, false, 2);
        broadPhase.findPairs();
        broadPhase.findPairs();
        assertThat(pairs()).isEmpty();
    }

    @Test
    void staticObjectsDoNotPairWithEachOther() {
        add(0f, true, 1);
        add(0.5f, true, 2);
        broadPhase.findPairs();
        assertThat(pairs()).isEmpty();
    }

    @Test
    void newStaticObjectPairsWithRestingObject() {
        add(0f, false, 1);
        broadPhase.findPairs();
        add(0.5f, true, 2);
        broadPhase.findPairs();
        assertThat(pairs()).containsExactly(new Pair(1, 2));
    }

    @Test
    void removedObjectsDoNotPair() {
        add(0f, false, 1);
        int removed = add(0.5f, false, 2);
        broadPhase.remove(removed);
        int reused = add(0.5f, false, 3);
        assertThat(reused).isEqualTo(removed);
        broadPhase.findPairs();
        assertThat(pairs()).containsExactly(new Pair(1, 3));
    }

    /**
     * Keeps the set of overlapping pairs up to date the way the world will: drop pairs that no longer overlap, then add
     * the reported ones. The result must match testing all pairs.
     */
    @Test
    void incrementalPairsMatchBruteForce() {
        Random random = new Random(6);
        List<Body> bodies = new ArrayList<>();
        for (int i = 0; i < 300; i++) {
            bodies.add(new Body(random, i));
        }
        int nextData = bodies.size();
        Set<Pair> tracked = new HashSet<>();
        int largest = 0;
        for (int step = 0; step < 300; step++) {
            for (Body body : bodies) {
                body.advance(random);
            }
            for (int i = 0; i < 3; i++) {
                Body removed = bodies.remove(random.nextInt(bodies.size()));
                broadPhase.remove(removed.proxy);
                tracked.removeIf(pair -> pair.a == removed.data || pair.b == removed.data);
                bodies.add(new Body(random, nextData));
                nextData++;
            }

            Set<Pair> expected = new HashSet<>();
            for (int i = 0; i < bodies.size(); i++) {
                for (int j = 0; j < i; j++) {
                    Body a = bodies.get(i);
                    Body b = bodies.get(j);
                    boolean overlap = broadPhase.overlap(a.proxy, b.proxy);
                    if (overlap && !(a.isStatic && b.isStatic)) {
                        expected.add(Pair.of(a.data, b.data));
                    }
                    // Fattened boxes may add pairs, but must never hide an overlap of the real ones.
                    assertThat(overlap || !a.overlaps(b)).isTrue();
                }
            }

            broadPhase.findPairs();
            List<Pair> reported = pairs();
            assertThat(reported).doesNotHaveDuplicates();
            tracked.retainAll(expected);
            tracked.addAll(reported);
            assertThat(tracked).isEqualTo(expected);
            largest = Math.max(largest, expected.size());
        }
        assertThat(largest).isGreaterThan(100);
    }

    private int add(float x, boolean isStatic, int data) {
        return broadPhase.add(new float[] {x, 0f, x + 1f, 1f}, 0, isStatic, data);
    }

    private List<Pair> pairs() {
        List<Pair> result = new ArrayList<>();
        for (int i = 0; i < broadPhase.pairCount(); i++) {
            result.add(new Pair(broadPhase.pairA(i), broadPhase.pairB(i)));
        }
        return result;
    }

    private record Pair(int a, int b) {

        static Pair of(int a, int b) {
            return new Pair(Math.min(a, b), Math.max(a, b));
        }
    }

    private final class Body {

        private final int data;
        private final boolean isStatic;
        private final float halfSize;
        private final int proxy;
        private float x;
        private float y;
        private float dx;
        private float dy;

        Body(Random random, int data) {
            this.data = data;
            isStatic = random.nextInt(4) == 0;
            halfSize = random.nextFloat(0.2f, 1f);
            x = random.nextFloat(-15f, 15f);
            y = random.nextFloat(-15f, 15f);
            dx = random.nextFloat(-0.2f, 0.2f);
            dy = random.nextFloat(-0.2f, 0.2f);
            proxy = broadPhase.add(box(), 0, isStatic, data);
        }

        void advance(Random random) {
            // Statics are occasionally teleported; some moving bodies turn around, so predictions can be wrong.
            if (isStatic) {
                if (random.nextInt(100) == 0) {
                    x = random.nextFloat(-15f, 15f);
                    broadPhase.move(proxy, box(), 0, 0f, 0f);
                }
                return;
            }
            x += dx;
            y += dy;
            if (Math.abs(x) > 15f || random.nextInt(50) == 0) {
                dx = -dx;
            }
            if (Math.abs(y) > 15f || random.nextInt(50) == 0) {
                dy = -dy;
            }
            broadPhase.move(proxy, box(), 0, 2 * dx, 2 * dy);
        }

        boolean overlaps(Body other) {
            return Math.abs(x - other.x) < halfSize + other.halfSize - 1e-4f
                    && Math.abs(y - other.y) < halfSize + other.halfSize - 1e-4f;
        }

        private float[] box() {
            return new float[] {x - halfSize, y - halfSize, x + halfSize, y + halfSize};
        }
    }
}
