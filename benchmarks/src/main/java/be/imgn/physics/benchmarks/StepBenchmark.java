package be.imgn.physics.benchmarks;

import be.imgn.physics.dynamics.World;
import be.imgn.physics.dynamics.WorldConfig;
import java.util.concurrent.TimeUnit;
import org.openjdk.jmh.annotations.Benchmark;
import org.openjdk.jmh.annotations.BenchmarkMode;
import org.openjdk.jmh.annotations.Fork;
import org.openjdk.jmh.annotations.Measurement;
import org.openjdk.jmh.annotations.Mode;
import org.openjdk.jmh.annotations.OutputTimeUnit;
import org.openjdk.jmh.annotations.Param;
import org.openjdk.jmh.annotations.Scope;
import org.openjdk.jmh.annotations.Setup;
import org.openjdk.jmh.annotations.State;
import org.openjdk.jmh.annotations.TearDown;
import org.openjdk.jmh.annotations.Warmup;

/**
 * Measures the time of one step. The sampling mode reports percentiles besides the mean. Run it with {@code -prof gc}
 * to also see the allocation rate.
 */
@State(Scope.Benchmark)
@BenchmarkMode(Mode.SampleTime)
@OutputTimeUnit(TimeUnit.MILLISECONDS)
@Fork(2)
@Warmup(iterations = 3, time = 3)
@Measurement(iterations = 5, time = 3)
public class StepBenchmark {

    /** The scene to measure. */
    @Param
    private Scene scene = Scene.PILE;

    /** The number of threads. */
    @Param("1")
    private int workers = 1;

    private World world = new World(new WorldConfig().initialCapacity(1));

    /** Creates the scene. */
    @Setup
    public void createWorld() {
        world = scene.create(workers);
    }

    /** Stops the threads. */
    @TearDown
    public void closeWorld() {
        world.close();
    }

    /** Runs one step. */
    @Benchmark
    public void step() {
        world.step();
    }
}
