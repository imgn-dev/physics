package be.imgn.physics.dynamics;

import static org.assertj.core.api.Assertions.assertThat;

import java.util.HashMap;
import java.util.Map;
import java.util.Random;
import org.junit.jupiter.api.Test;

class PairMapTest {

    @Test
    void randomOperationsMatchHashMap() {
        PairMap map = new PairMap(1);
        Map<Long, Integer> expected = new HashMap<>();
        Random random = new Random(9);
        for (int i = 0; i < 200_000; i++) {
            long key = random.nextLong(1, 2001);
            // Alternates between mostly adding and mostly removing.
            if (random.nextInt(10) < (i / 20_000 % 2 == 0 ? 7 : 3)) {
                map.put(key, i);
                expected.put(key, i);
            } else {
                map.remove(key);
                expected.remove(key);
            }
            long other = random.nextLong(1, 2001);
            assertThat(map.get(other)).isEqualTo(expected.getOrDefault(other, PairMap.ABSENT));
        }
    }
}
