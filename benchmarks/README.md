# Benchmarks

Measures the time of one `World.step()` in three scenes, with sleeping off and the default 4 substeps:

- `PILE`: 5,000 mixed shapes at rest in a container
- `PYRAMID`: 1,275 boxes in 50 rows
- `SPARSE`: 10,000 balls that fly around and bounce

```
./mvnw package
java -jar benchmarks/target/benchmarks.jar -prof gc
```

The score of `step` is the mean. Look for `p0.99` for the 99th percentile. Add `-p scene=PILE` to run one scene,
and `-p workers=1,2,4` to compare numbers of threads.

The allocation rate is never exactly zero, because it includes JMH and the JVM. `SimulationTest` checks that a step
itself allocates nothing.

## Results

In milliseconds per step, single-threaded, on JDK 25 and a virtual machine with a 2.1 GHz Intel Xeon. Both versions
were measured right after each other. Compare only numbers from the same machine and session: here, single runs of
the same code differed by 10% or more.

| Scene     | Mean before | Mean after | p99 before | p99 after |
|-----------|------------:|-----------:|-----------:|----------:|
| `PILE`    |        9.38 |       8.65 |      14.35 |     14.01 |
| `PYRAMID` |        2.97 |       2.48 |       4.53 |      3.76 |
| `SPARSE`  |        4.00 |       1.87 |       6.22 |      2.89 |

"Before" is the first version with benchmarks, and "after" the one with the first round of optimisations: solving all
points of a contact at once, a faster bounding box tree, a check of exact boxes before the narrow phase, and boxes
that cover more steps of movement.

### Threads

The same machine, with 4 virtual processors, in a later session. "Before" is the last version without threads, and the
other columns are the number of workers.

| Scene     |        | Before |    1 |    2 |    4 |
|-----------|--------|-------:|-----:|-----:|-----:|
| `PILE`    | Mean   |   6.61 | 7.05 | 5.73 | 3.84 |
|           | p99    |   7.80 | 8.22 | 7.03 | 4.78 |
| `PYRAMID` | Mean   |   1.78 | 1.73 | 1.68 | 1.31 |
|           | p99    |   2.15 | 2.28 | 2.27 | 1.54 |
| `SPARSE`  | Mean   |   1.63 | 1.66 | 1.48 | 1.16 |
|           | p99    |   2.10 | 2.42 | 1.86 | 1.43 |

Scheduling, finding islands and changing the bounding box trees still take place on one thread. In `SPARSE`, updating
the boxes and trees takes the largest part of a step.

### Vector API

The engine solves large piles faster if the JVM has the Vector API. To measure that:

```
java -jar benchmarks/target/benchmarks.jar -prof gc -p workers=1,4 \
    -jvmArgsAppend "--add-modules jdk.incubator.vector"
```

Results of the same version without and with it, in another session in which the machine was slower:

| Scene     |        | 1 worker | with SIMD | 4 workers | with SIMD |
|-----------|--------|---------:|----------:|----------:|----------:|
| `PILE`    | Mean   |     9.96 |      6.74 |      4.12 |      3.38 |
|           | p99    |    15.63 |     10.49 |      5.77 |      4.43 |
| `PYRAMID` | Mean   |     2.29 |      1.26 |      1.15 |      0.87 |
|           | p99    |     3.60 |      1.47 |      1.38 |      1.20 |
| `SPARSE`  | Mean   |     2.00 |      1.91 |      1.20 |      1.13 |
|           | p99    |     3.11 |      2.98 |      1.86 |      1.50 |

`SPARSE` has no large islands, so it hardly uses the kernel, and the difference there is noise.

The first steps take longer with the Vector API, until the JIT compiler is done. In a new JVM, the first step of a
pyramid took about 150 ms instead of 25, and the next nine about 27 ms each instead of 7. After 30 steps, it was faster.

On x86 processors without AVX, the JVM has no vector instructions for comparisons, and the kernel is slower than the
scalar solver. It has not been measured on ARM.
