package be.imgn.physics.dynamics;

import java.util.Queue;
import java.util.concurrent.ConcurrentLinkedQueue;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicLongArray;
import java.util.concurrent.locks.LockSupport;

/**
 * Divides loops over several threads: the calling thread and a fixed number of extra ones.
 *
 * <p>A step consists of many short parallel loops, so the threads stay awake between them until {@link #rest}. Handing
 * out work takes no locks and allocates nothing. The caller only waits for blocks that a thread has started on, never
 * for a thread that has yet to wake up, so having more threads than processors is slow but not disastrous.
 */
final class WorkerPool implements AutoCloseable {

    /** How often to check for work before letting other threads use the processor. */
    private static final int MAX_SPINS = 2000;

    /**
     * The space between the elements of {@link #cursors}. It keeps them on different cache lines, because threads that
     * write to the same line slow each other down.
     */
    private static final int PADDING = 16;

    /** The number of bits of a cursor for the end, and for the next block. The other bits number the loop. */
    private static final int BLOCK_BITS = 20;

    private static final int MAX_BLOCKS = (1 << BLOCK_BITS) - 1;

    private final Thread[] threads;

    /**
     * For each worker, which blocks of its part of the loop are still to be handed out: the number of the loop, the
     * next block, and the end of the part, packed into one value.
     *
     * <p>A thread first reads a cursor, then the fields that describe the loop, and then claims a block by replacing
     * the cursor. While a block is unclaimed, its loop cannot finish, so those fields cannot change. If the cursor has
     * changed in between, claiming fails. A thread that comes late can therefore never run a block of the wrong loop.
     */
    private final AtomicLongArray cursors;

    private Task task = (from, to, worker) -> {};
    private int count;
    private int blockSize;

    /**
     * The number of the current loop. Threads without work only look at this, because looking at the cursors all the
     * time would slow down the threads that use them.
     */
    private volatile long loop;

    /** The number of blocks that were completed in the current loop. */
    private final AtomicInteger completed = new AtomicInteger();

    /** Whether the threads should look for work. */
    private volatile boolean active;

    private volatile boolean closed;

    /** What went wrong in the current loop. */
    private final Queue<Throwable> failures = new ConcurrentLinkedQueue<>();

    WorkerPool(int workers) {
        cursors = new AtomicLongArray(workers * PADDING);
        threads = new Thread[workers - 1];
        for (int i = 0; i < threads.length; i++) {
            int worker = i + 1;
            threads[i] = Thread.ofPlatform()
                    .daemon()
                    .name("physics-worker-" + worker)
                    .unstarted(() -> work(worker));
        }
        for (Thread thread : threads) {
            thread.start();
        }
    }

    /** The number of threads, including the caller. */
    int workers() {
        return threads.length + 1;
    }

    /**
     * Runs a loop and returns when all of it is done. Everything the caller wrote before is visible to the task, and
     * everything the task wrote is visible to the caller afterwards.
     *
     * @param newTask the loop body
     * @param newCount the number of items
     * @param newBlockSize the number of items to hand out at a time; a loop that fits in one block runs on the caller
     */
    void run(Task newTask, int newCount, int newBlockSize) {
        if (threads.length == 0 || newCount <= newBlockSize || closed) {
            if (newCount > 0) {
                newTask.run(0, newCount, 0);
            }
            return;
        }
        if (!active) {
            active = true;
            for (Thread thread : threads) {
                LockSupport.unpark(thread);
            }
        }
        task = newTask;
        count = newCount;
        blockSize = Math.max(newBlockSize, newCount / MAX_BLOCKS + 1);
        int blocks = (newCount + blockSize - 1) / blockSize;
        completed.set(0);
        long newLoop = loop + 1;
        int workers = workers();
        // The other threads start as soon as they see their part, so the caller's own comes last.
        for (int i = workers - 1; i >= 0; i--) {
            long start = (long) blocks * i / workers;
            long end = (long) blocks * (i + 1) / workers;
            cursors.set(i * PADDING, (newLoop << (2 * BLOCK_BITS)) | (start << BLOCK_BITS) | end);
        }
        loop = newLoop;

        runBlocks(0);
        int spins = 0;
        while (completed.get() != blocks) {
            spins = pause(spins);
        }
        Throwable failure = failures.poll();
        if (failure != null) {
            failures.clear();
            throw new IllegalStateException("A worker thread failed", failure);
        }
    }

    /** Lets the threads sleep until the next loop. */
    void rest() {
        active = false;
    }

    /** Stops the threads. Later loops run on the caller only. */
    @Override
    public void close() {
        closed = true;
        for (Thread thread : threads) {
            LockSupport.unpark(thread);
        }
        for (Thread thread : threads) {
            try {
                thread.join();
            } catch (InterruptedException e) {
                // They stop anyway, so there is no need to insist on waiting.
                Thread.currentThread().interrupt();
                return;
            }
        }
    }

    private void work(int worker) {
        long finished = 0;
        int spins = 0;
        while (!closed) {
            long current = loop;
            if (current != finished) {
                runBlocks(worker);
                finished = current;
                spins = 0;
            } else if (active) {
                spins = pause(spins);
            } else {
                LockSupport.park(this);
            }
        }
    }

    /**
     * Runs all blocks in the worker's own part, and then helps the others.
     *
     * <p>Successive loops mostly go over the same data. Starting with the same part every time means that a thread
     * finds most of it in its own cache.
     */
    private void runBlocks(int worker) {
        int done = 0;
        int workers = workers();
        for (int i = 0; i < workers; i++) {
            done += runPart((worker + i) % workers, worker);
        }
        if (done > 0) {
            completed.addAndGet(done);
        }
    }

    private int runPart(int part, int worker) {
        int done = 0;
        while (true) {
            long cursor = cursors.get(part * PADDING);
            int block = (int) (cursor >>> BLOCK_BITS) & MAX_BLOCKS;
            int end = (int) cursor & MAX_BLOCKS;
            if (block >= end) {
                return done;
            }
            Task currentTask = task;
            int from = block * blockSize;
            int to = Math.min(from + blockSize, count);
            if (cursors.compareAndSet(part * PADDING, cursor, cursor + (1L << BLOCK_BITS))) {
                runBlock(currentTask, from, to, worker);
                done++;
            }
        }
    }

    /** Remembers any failure for the caller, who would otherwise wait forever. */
    @SuppressWarnings("checkstyle:IllegalCatch")
    private void runBlock(Task currentTask, int from, int to, int worker) {
        try {
            currentTask.run(from, to, worker);
        } catch (Throwable e) {
            failures.add(e);
        }
    }

    /**
     * Waits a moment. Yielding matters if there are more threads than processors: others may need this one to go on.
     */
    @SuppressWarnings("ThreadPriorityCheck")
    private static int pause(int spins) {
        if (spins < MAX_SPINS) {
            Thread.onSpinWait();
            return spins + 1;
        }
        Thread.yield();
        return spins;
    }

    /** A loop body that can run in blocks, in any order and on any thread. */
    @FunctionalInterface
    interface Task {

        /**
         * Handles the items from one index up to, but not including, another.
         *
         * @param worker the number of the thread, from 0, to select scratch memory
         */
        void run(int from, int to, int worker);
    }
}
