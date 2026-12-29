# Joints

A joint connects two bodies, of which at least one is dynamic. It disappears with either of them.

## Revolute joints

A [`RevoluteJointDef`](api:be.imgn.physics.dynamics.RevoluteJointDef) pins two bodies together at one point, around
which they turn freely, such as a hinge or a wheel on its axle:

```java
int ceiling = world.createBody(new BodyDef().type(BodyType.STATIC).position(0f, 10f));
int pendulum = world.createBody(new BodyDef().position(2f, 10f));
world.addShape(pendulum, Circle.of(0.3f), new Material());
world.createJoint(new RevoluteJointDef().bodies(ceiling, pendulum).anchor(0f, 10f));
```

## Distance joints

A [`DistanceJointDef`](api:be.imgn.physics.dynamics.DistanceJointDef) keeps a point on one body at a fixed distance
from a point on the other, like a stiff rod. The distance is that between the two anchors when the joint is created:

```java
int joint = world.createJoint(new DistanceJointDef()
        .bodies(ceiling, pendulum)
        .anchorA(0f, 10f)
        .anchorB(2f, 10f));
world.destroyJoint(joint);
```

All anchors are in world coordinates.

## Limits

Connected bodies don't collide with each other, unless the definition says `collideConnected(true)`. Joints are solved
step by step, so a long chain that carries something much heavier than its links stretches. Make the links heavier, or
the load lighter.
