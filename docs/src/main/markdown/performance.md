# Performance

## Threads

A world runs on the thread that calls `step`. To divide large scenes over several threads:

```java
try (World world = new World(new WorldConfig().workers(4))) {
    world.step();
}
```

The number includes the calling thread. Close a world with more than one worker, or its threads remain. More workers
than processor cores make a step slower.

Only one thread at a time may call the methods of a world, whatever the number of workers.

## Vector instructions

With the JVM's Vector API, the engine solves several contacts at a time. Start the JVM with:

```
java --add-modules jdk.incubator.vector ...
```

This helps in large piles, where at least 256 contacts and joints are connected to each other. The first steps take
longer than without it, until the JIT compiler is done, so run some steps before showing anything. Leave it out on x86
processors without AVX, where it makes the engine slower.

## Reproducible results

The same calls in the same order give the same results, bit for bit, on the same machine and JVM. Neither the number of
workers nor the Vector API changes them.

## Memory

A step allocates nothing, unless there are more bodies or contacts than ever before. `WorldConfig.initialCapacity`
reserves space for a number of bodies in advance.

## Benchmarks

The repository has [JMH benchmarks and their results](https://github.com/imgn-dev/physics/tree/main/benchmarks).
