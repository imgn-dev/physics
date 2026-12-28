package be.imgn.physics.simd;

/** Selects the kernels that this JVM supports. */
public final class Kernels {

    private static final String VECTOR_MODULE = "jdk.incubator.vector";

    private Kernels() {}

    /**
     * Returns a kernel to solve contacts.
     *
     * @return the kernel, which has a single lane if the JVM does not support any
     */
    public static ContactKernel contacts() {
        // The class must not be loaded without the module, because it refers to it.
        return ModuleLayer.boot().findModule(VECTOR_MODULE).isPresent() ? new VectorContactKernel() : none();
    }

    /**
     * Returns a kernel that must not be used, because it has a single lane.
     *
     * @return the kernel
     */
    public static ContactKernel none() {
        return new NoContactKernel();
    }
}
