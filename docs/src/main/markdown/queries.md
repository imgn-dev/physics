# Queries and debug drawing

## Raycasts

`raycast` finds the first shape that a line enters. It takes the start of the line and the vector to its end, and fills
in a [`RaycastHit`](api:be.imgn.physics.dynamics.RaycastHit), which you can reuse to avoid allocating:

```java
RaycastHit hit = new RaycastHit();
if (world.raycast(0f, 10f, 0f, -20f, hit)) {
    int body = world.shapeBody(hit.shape());
    System.out.println("Hit " + body + " at " + hit.x() + ", " + hit.y());
}
```

A shape that contains the start of the line doesn't count.

## Overlaps

`overlapAabb` finds the shapes near a region. It compares bounding boxes, so a shape in the result can lie just outside:

```java
int[] shapes = new int[64];
int count = world.overlapAabb(-5f, 0f, 5f, 3f, shapes);
for (int i = 0; i < Math.min(count, shapes.length); i++) {
    world.wake(world.shapeBody(shapes[i]));
}
```

The result is the number of shapes found, even if the array is too small for all of them.

## Debug drawing

Implement [`DebugDraw`](api:be.imgn.physics.dynamics.DebugDraw) and pass it to `World.debugDraw` to see what the engine
sees: shapes, joints and contact points, in world coordinates. The repository has a Java2D viewer in `demo` that does
this.
