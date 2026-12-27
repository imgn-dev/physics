package be.imgn.physics.dynamics;

import java.util.Arrays;

/**
 * Hands out int handles that combine a slot index with a generation. Releasing a handle raises the generation of its
 * slot, so the old handle no longer matches.
 *
 * <p>A slot whose generations run out is never used again. That wastes one slot in every 4095 releases of the same
 * slot, but an old handle can never appear valid again. Handles are never 0.
 */
final class HandlePool {

    /** The number of slots that a pool can ever have. */
    static final int MAX_SLOTS = 1 << 20;

    private static final int INDEX_BITS = 20;
    private static final int INDEX_MASK = MAX_SLOTS - 1;
    private static final int MAX_GENERATION = (1 << (Integer.SIZE - INDEX_BITS)) - 1;

    private final String name;
    /** The handle that is or will be valid for each slot; 0 if the slot is retired. */
    private int[] handles;

    private boolean[] used;
    private int[] free;
    private int freeCount;
    private int slotEnd;

    /** Creates a pool; the name of what handles refer to is used in error messages. */
    HandlePool(String name, int initialCapacity) {
        this.name = name;
        handles = new int[initialCapacity];
        used = new boolean[initialCapacity];
        free = new int[initialCapacity];
    }

    int acquire() {
        int slot;
        if (freeCount > 0) {
            freeCount--;
            slot = free[freeCount];
        } else {
            if (slotEnd == MAX_SLOTS) {
                throw new IllegalStateException("Too many objects of type " + name);
            }
            if (slotEnd == handles.length) {
                handles = Arrays.copyOf(handles, 2 * slotEnd);
                used = Arrays.copyOf(used, 2 * slotEnd);
                free = Arrays.copyOf(free, 2 * slotEnd);
            }
            slot = slotEnd;
            slotEnd++;
            handles[slot] = (1 << INDEX_BITS) | slot;
        }
        used[slot] = true;
        return handles[slot];
    }

    void release(int handle) {
        int slot = slot(handle);
        used[slot] = false;
        int generation = handle >>> INDEX_BITS;
        if (generation == MAX_GENERATION) {
            handles[slot] = 0;
        } else {
            handles[slot] = ((generation + 1) << INDEX_BITS) | slot;
            free[freeCount] = slot;
            freeCount++;
        }
    }

    boolean isValid(int handle) {
        int slot = handle & INDEX_MASK;
        return slot < slotEnd && used[slot] && handles[slot] == handle;
    }

    /** Returns the slot of a handle after checking that it is valid. */
    int slot(int handle) {
        if (!isValid(handle)) {
            throw new IllegalArgumentException("Unknown or destroyed " + name + ": " + handle);
        }
        return handle & INDEX_MASK;
    }

    /** Returns the slot of a handle that is known to be valid. */
    static int slotUnchecked(int handle) {
        return handle & INDEX_MASK;
    }

    /** One more than the highest slot ever used. */
    int slotEnd() {
        return slotEnd;
    }

    boolean isUsed(int slot) {
        return used[slot];
    }

    int handle(int slot) {
        return handles[slot];
    }
}
