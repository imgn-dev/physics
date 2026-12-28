package be.imgn.physics.simd;

import static org.assertj.core.api.Assertions.assertThat;

import org.junit.jupiter.api.Test;

/** Tests the choice of kernels. The build runs this both with and without the Vector API. */
class KernelsTest {

    @Test
    void usesVectorsExactlyIfTheJvmHasThem() {
        boolean available =
                ModuleLayer.boot().findModule("jdk.incubator.vector").isPresent();
        assertThat(Kernels.contacts().lanes() > 1).isEqualTo(available);
    }

    @Test
    void noKernelHasASingleLane() {
        assertThat(Kernels.none().lanes()).isEqualTo(1);
    }

    @Test
    void blocksAreDivisibleByTheNumberOfLanes() {
        assertThat(BodyPairs.CAPACITY % Kernels.contacts().lanes()).isZero();
    }
}
