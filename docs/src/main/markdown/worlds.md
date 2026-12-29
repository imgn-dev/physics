# Worlds, bodies and shapes

A [`World`](api:be.imgn.physics.dynamics.World) holds bodies. A body has a position, a rotation and a velocity, and
consists of one or more shapes.

## Units

Everything is in metres, kilograms, seconds and radians. The y axis points up, and positive angles are
counter-clockwise. The engine is tuned for moving objects of about 10 centimetres to 10 metres, so convert pixels to
metres instead of using them as they are.

## Handles

The world refers to bodies, shapes and joints by `int` handles. A handle becomes invalid when its object is destroyed,
and passing it to a method then throws an `IllegalArgumentException`. Use `isValidBody`, `isValidShape` and
`isValidJoint` to check. No handle is ever 0, so 0 can stand for the absence of an object.

## The world

[`WorldConfig`](api:be.imgn.physics.dynamics.WorldConfig) has the settings:

```java
World world = new World(new WorldConfig()
        .gravity(0f, -9.81f)
        .timestep(1f / 60f)
        .substeps(4));
```

These are the defaults. More substeps make tall stacks steadier, at a proportional cost. The step has a fixed length:
varying it makes the simulation less stable, and gives different results on every run.

## Bodies

A body is dynamic unless its [`BodyDef`](api:be.imgn.physics.dynamics.BodyDef) says otherwise. A static body never
moves by itself, and nothing can push it.

```java
int ball = world.createBody(new BodyDef().position(0f, 5f).velocity(3f, 0f));
world.addShape(ball, Circle.of(0.5f), new Material().restitution(0.6f));

world.applyImpulse(ball, 0f, 2f, world.posX(ball), world.posY(ball));
world.setVelocity(ball, 0f, 0f, 1f);
world.destroyBody(ball);
```

A force acts during the next step only, so call `applyForce` before every step for as long as it lasts. An impulse
changes the velocity at once. Both take the point where they act, in world coordinates: away from the centre of mass,
they also make the body turn.

## Shapes

- [`Circle`](api:be.imgn.physics.geometry.Circle): `Circle.of(radius)`
- [`Capsule`](api:be.imgn.physics.geometry.Capsule): a line with a radius, which slides over small edges and suits
  characters
- [`Polygon`](api:be.imgn.physics.geometry.Polygon): `Polygon.box(halfWidth, halfHeight)`, or the convex hull of some
  points with `Polygon.convexHull(x1, y1, x2, y2, ...)`

Shapes are immutable, so many bodies can share one. Their coordinates are relative to the position of the body. For
anything that isn't convex, add several shapes to the same body.

## Materials

A [`Material`](api:be.imgn.physics.dynamics.Material) gives a shape its density, friction and restitution. The defaults
are 1, 0.6 and 0. A restitution of 1 bounces back as fast as it came. When two shapes touch, the square root of the
product of their frictions counts, and the higher of their restitutions.

## Sleeping

Bodies that have hardly moved for half a second fall asleep, together with everything they touch. They then cost
almost no time until something disturbs them. Turn this off with `WorldConfig.sleeping(false)`.
