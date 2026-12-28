package be.imgn.physics.dynamics;

import static org.assertj.core.api.Assertions.assertThat;
import static org.assertj.core.api.Assertions.assertThatIllegalStateException;

import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicIntegerArray;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.Timeout;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

@Timeout(60)
class WorkerPoolTest {

    /** Many short loops of changing size, where a late thread could easily run part of the wrong one. */
    @ParameterizedTest
    @ValueSource(ints = {1, 2, 4, 16})
    void everyItemOfEveryLoopIsHandledOnce(int workers) {
        try (WorkerPool pool = new WorkerPool(workers)) {
            AtomicIntegerArray handled = new AtomicIntegerArray(100);
            int[] loop = new int[1];
            WorkerPool.Task[] tasks = new WorkerPool.Task[2];
            for (int kind = 0; kind < 2; kind++) {
                int expected = kind;
                tasks[kind] = (from, to, worker) -> {
                    assertThat(worker).isBetween(0, workers - 1);
                    assertThat(loop[0] % 2).isEqualTo(expected);
                    for (int i = from; i < to; i++) {
                        handled.incrementAndGet(i);
                    }
                };
            }
            int[] total = new int[100];
            for (int i = 0; i < 20_000; i++) {
                loop[0] = i;
                int count = i * 7 % 101;
                pool.run(tasks[i % 2], count, 1 + i % 5);
                for (int item = 0; item < count; item++) {
                    total[item]++;
                }
                if (i % 1000 == 0) {
                    pool.rest();
                }
            }
            for (int item = 0; item < total.length; item++) {
                assertThat(handled.get(item)).isEqualTo(total[item]);
            }
        }
    }

    @Test
    void threadsWorkAtTheSameTime() {
        try (WorkerPool pool = new WorkerPool(3)) {
            CountDownLatch allArrived = new CountDownLatch(3);
            pool.run(
                    (from, to, worker) -> {
                        allArrived.countDown();
                        try {
                            assertThat(allArrived.await(30, TimeUnit.SECONDS)).isTrue();
                        } catch (InterruptedException e) {
                            throw new AssertionError(e);
                        }
                    },
                    3,
                    1);
        }
    }

    @Test
    void failuresReachTheCaller() {
        try (WorkerPool pool = new WorkerPool(3)) {
            WorkerPool.Task failing = (from, to, worker) -> {
                if (from == 5) {
                    throw new UnsupportedOperationException("item 5");
                }
            };
            assertThatIllegalStateException()
                    .isThrownBy(() -> pool.run(failing, 10, 1))
                    .withCauseInstanceOf(UnsupportedOperationException.class);
            // The pool still works afterwards.
            int[] handled = new int[10];
            pool.run((from, to, worker) -> handled[from]++, 10, 1);
            assertThat(handled).containsOnly(1);
        }
    }

    @Test
    void closingStopsTheThreads() {
        WorkerPool pool = new WorkerPool(3);
        Thread[] seen = new Thread[3];
        CountDownLatch allArrived = new CountDownLatch(3);
        pool.run(
                (from, to, worker) -> {
                    seen[worker] = Thread.currentThread();
                    allArrived.countDown();
                    try {
                        allArrived.await();
                    } catch (InterruptedException e) {
                        throw new AssertionError(e);
                    }
                },
                3,
                1);
        assertThat(seen[0]).isSameAs(Thread.currentThread());
        pool.close();
        pool.close();
        assertThat(seen[1].isAlive()).isFalse();
        assertThat(seen[2].isAlive()).isFalse();
        int[] handled = new int[10];
        pool.run((from, to, worker) -> handled[from]++, 10, 1);
        assertThat(handled[0]).isEqualTo(1);
    }
}
