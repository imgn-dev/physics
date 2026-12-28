package be.imgn.physics.dynamics;

import java.util.Arrays;

/**
 * Divides constraints into groups, called colours, in which no two constraints share a dynamic body. The constraints of
 * one colour can then be solved in parallel, with the same result as one after the other.
 *
 * <p>Each constraint gets the first colour that is still free for both bodies. Static bodies do not matter, because
 * solving never changes them.
 */
final class Colouring {

    /** Holds the constraints for which no colour was free. They can share bodies, so they cannot run in parallel. */
    static final int OVERFLOW = Long.SIZE - 1;

    private static final int COLOURS = Long.SIZE;

    /** For each body, by its position in the schedule, a bit for every colour that it is already part of. */
    private long[] used;

    private int[] colours;
    private int[] unsorted;

    /** The index of the first constraint of each colour, followed by the end of the last one. */
    private final int[] starts = new int[COLOURS + 1];

    Colouring(int capacity) {
        used = new long[capacity];
        colours = new int[capacity];
        unsorted = new int[capacity];
    }

    /** Forgets the previous result, and prepares for bodies at positions up to the given end. */
    void clear(int end) {
        if (end > used.length) {
            used = new long[Math.max(end, 2 * used.length)];
        } else {
            Arrays.fill(used, 0, end, 0L);
        }
        Arrays.fill(starts, 0);
    }

    /**
     * Chooses the colour of a constraint.
     *
     * @param position the position of the constraint in the list
     * @param a the position of the first body in the schedule
     * @param b the position of the second body in the schedule
     */
    void choose(int position, int a, int b) {
        if (position >= colours.length) {
            colours = Arrays.copyOf(colours, 2 * position);
        }
        used[SolverBodies.STATIC] = 0L;
        long taken = used[a] | used[b];
        int colour = Math.min(Long.numberOfTrailingZeros(~taken), OVERFLOW);
        if (colour != OVERFLOW) {
            used[a] |= 1L << colour;
            used[b] |= 1L << colour;
        }
        colours[position] = colour;
        starts[colour + 1]++;
    }

    /**
     * Sorts a list by the chosen colours. Constraints of the same colour keep their order.
     *
     * @param list the constraints, for which the colours were chosen by position from 0
     * @param offset the index of the first one
     * @param count the number of constraints
     */
    void sort(int[] list, int offset, int count) {
        if (count > unsorted.length) {
            unsorted = new int[Math.max(count, 2 * unsorted.length)];
        }
        System.arraycopy(list, offset, unsorted, 0, count);
        starts[0] = offset;
        for (int colour = 0; colour < COLOURS; colour++) {
            starts[colour + 1] += starts[colour];
        }
        // Filling a colour moves its start to its end, which is the start of the next colour.
        for (int i = 0; i < count; i++) {
            list[starts[colours[i]]] = unsorted[i];
            starts[colours[i]]++;
        }
        System.arraycopy(starts, 0, starts, 1, COLOURS);
        starts[0] = offset;
    }

    /** The index of the first constraint of a colour. */
    int start(int colour) {
        return starts[colour];
    }

    /** The index after the last constraint of a colour. */
    int end(int colour) {
        return starts[colour + 1];
    }
}
