package be.imgn.physics.dynamics;

/** A hash map from non-zero long keys to ints, with linear probing. Allocates only when it grows. */
final class PairMap {

    static final int ABSENT = -1;

    private static final long HASH_FACTOR = 0x9E3779B97F4A7C15L;

    /** The length is a power of two; 0 marks an empty place. */
    private long[] keys;

    private int[] values;
    private int size;
    private int shift;

    PairMap(int initialCapacity) {
        // At most half full, which keeps probe sequences short.
        allocate(Integer.highestOneBit(initialCapacity) << 2);
    }

    /** Combines two ints, not both zero, into a key. */
    static long key(int a, int b) {
        return ((long) a << Integer.SIZE) | Integer.toUnsignedLong(b);
    }

    int get(long key) {
        int place = find(key);
        return keys[place] == 0 ? ABSENT : values[place];
    }

    void put(long key, int value) {
        int place = find(key);
        if (keys[place] == 0) {
            size++;
            if (2 * size > keys.length) {
                grow();
                place = find(key);
            }
            keys[place] = key;
        }
        values[place] = value;
    }

    void remove(long key) {
        int gap = find(key);
        if (keys[gap] == 0) {
            return;
        }
        size--;
        // Moves later entries back into the gap when a search for them would otherwise stop there.
        int mask = keys.length - 1;
        int place = (gap + 1) & mask;
        while (keys[place] != 0) {
            int distanceFromHome = (place - home(keys[place])) & mask;
            int distanceFromGap = (place - gap) & mask;
            if (distanceFromHome >= distanceFromGap) {
                keys[gap] = keys[place];
                values[gap] = values[place];
                gap = place;
            }
            place = (place + 1) & mask;
        }
        keys[gap] = 0;
    }

    /** The place of a key, or the empty place where it belongs. */
    private int find(long key) {
        int mask = keys.length - 1;
        int place = home(key);
        while (keys[place] != 0 && keys[place] != key) {
            place = (place + 1) & mask;
        }
        return place;
    }

    private int home(long key) {
        // Folding first lets both halves of the key reach the top bits, which are the best mixed ones.
        return (int) (((key ^ (key >>> Integer.SIZE)) * HASH_FACTOR) >>> shift);
    }

    private void grow() {
        long[] oldKeys = keys;
        int[] oldValues = values;
        allocate(2 * oldKeys.length);
        for (int i = 0; i < oldKeys.length; i++) {
            if (oldKeys[i] != 0) {
                int place = find(oldKeys[i]);
                keys[place] = oldKeys[i];
                values[place] = oldValues[i];
            }
        }
    }

    private void allocate(int length) {
        keys = new long[length];
        values = new int[length];
        shift = Long.numberOfLeadingZeros(length) + 1;
    }
}
