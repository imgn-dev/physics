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
