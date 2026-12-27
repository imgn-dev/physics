package be.imgn.physics.dynamics;

import static org.assertj.core.api.Assertions.assertThat;
import static org.assertj.core.api.Assertions.assertThatIllegalArgumentException;

import java.util.HashSet;
import java.util.Set;
import org.junit.jupiter.api.Test;

class HandlePoolTest {

    private final HandlePool pool = new HandlePool("thing", 1);

    @Test
    void releasedHandlesBecomeInvalid() {
        int first = pool.acquire();
        int second = pool.acquire();
        assertThat(pool.slot(second)).isEqualTo(1);
        pool.release(first);
        assertThat(pool.isValid(first)).isFalse();
        assertThat(pool.isValid(second)).isTrue();
        int reused = pool.acquire();
        assertThat(pool.slot(reused)).isZero();
        assertThat(reused).isNotEqualTo(first);
        assertThatIllegalArgumentException().isThrownBy(() -> pool.slot(first)).withMessageContaining("thing");
        assertThatIllegalArgumentException().isThrownBy(() -> pool.release(first));
    }

    @Test
    void handlesNeverRepeatEvenWhenGenerationsRunOut() {
        Set<Integer> seen = new HashSet<>();
        for (int i = 0; i < 10_000; i++) {
            int handle = pool.acquire();
            assertThat(seen.add(handle)).isTrue();
            assertThat(pool.isValid(handle)).isTrue();
            pool.release(handle);
        }
        assertThat(seen).doesNotContain(0).noneMatch(pool::isValid);
        assertThat(pool.slotEnd()).isEqualTo(3);
    }

    @Test
    void arbitraryValuesAreInvalid() {
        pool.acquire();
        for (int handle : new int[] {0, 1, -1, Integer.MIN_VALUE, Integer.MAX_VALUE}) {
            assertThat(pool.isValid(handle)).isFalse();
        }
    }
}
