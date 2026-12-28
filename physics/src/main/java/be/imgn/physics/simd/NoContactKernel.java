package be.imgn.physics.simd;

/** Stands for the absence of a kernel. */
final class NoContactKernel implements ContactKernel {

    @Override
    public int lanes() {
        return 1;
    }

    @Override
    public void warmStart(ContactArrays contacts, BodyPairs bodies, int first, int count) {
        throw new UnsupportedOperationException();
    }

    @Override
    @SuppressWarnings("checkstyle:ParameterNumber")
    public void solve(
            ContactArrays contacts,
            BodyPairs bodies,
            int first,
            int count,
            float inverseH,
            float biasRate,
            float massScale,
            float impulseScale) {
        throw new UnsupportedOperationException();
    }
}
