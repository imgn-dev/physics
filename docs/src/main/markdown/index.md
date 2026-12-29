# Physics

Physics is a 2D real-time rigid-body physics engine for Java. It simulates circles, capsules and convex polygons that
collide, slide, bounce, stack and hang from joints. It has no dependencies, and a step allocates no memory once
everything has settled, so the garbage collector has nothing to do.

The library requires Java 25 or later. Every class is documented in the
[API documentation](https://imgn.dev/physics/api/latest/).

## Setting up

```xml
<dependency>
  <groupId>be.imgn.physics</groupId>
  <artifactId>physics</artifactId>
  <version>${physics.version}</version>
</dependency>
```

On the module path, add `requires be.imgn.physics;`.

## A first simulation

This drops a box onto the ground, and prints how high it is during the first two seconds:

```java
World world = new World(new WorldConfig());

int ground = world.createBody(new BodyDef().type(BodyType.STATIC).position(0f, -1f));
world.addShape(ground, Polygon.box(50f, 1f), new Material());

int box = world.createBody(new BodyDef().position(0f, 10f));
world.addShape(box, Polygon.box(0.5f, 0.5f), new Material().friction(0.4f));

for (int i = 0; i < 120; i++) {
    world.step();
    System.out.println(world.posY(box));
}
```

A step simulates 1/60 second by default. Call it as often as real time asks for, instead of once per frame, so that the
simulation runs at the same speed on every screen.

## The guide

- [Worlds, bodies and shapes](worlds.md): the building blocks of a simulation.
- [Joints](joints.md): connecting bodies.
- [Queries and debug drawing](queries.md): finding out what is where.
- [Performance](performance.md): threads, vector instructions and memory.

## What it doesn't do yet

- Fast objects are only checked where they are at each step, so a small one can pass through a thin wall.
- Every shape collides with every other shape, except for those of the same body and of bodies that a joint connects.
- Nothing reports that two shapes begin or stop touching.
- A body is either static or moved by the simulation. There are no platforms that follow a path of their own.
