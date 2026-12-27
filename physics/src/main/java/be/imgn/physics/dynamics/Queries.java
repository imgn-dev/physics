package be.imgn.physics.dynamics;

import be.imgn.physics.collision.DynamicTree;
import be.imgn.physics.collision.ShapeStore;
import be.imgn.physics.geometry.kernel.Bounds;
import be.imgn.physics.geometry.kernel.Raycasts;
import be.imgn.physics.math.Vectors;

/** Finds shapes by position, using the bounding box trees of the broad phase. */
final class Queries {

    private final Bodies bodies;
    private final Shapes shapes;
    private final float[] result = new float[Raycasts.RESULT_SIZE];
    private final float[] query = new float[Bounds.STRIDE];
    private final float[] box = new float[Bounds.STRIDE];

    Queries(Bodies bodies, Shapes shapes) {
        this.bodies = bodies;
        this.shapes = shapes;
    }

    /** Finds the first shape that a ray enters. Leaves the result alone if there is none. */
    boolean raycast(float x, float y, float dx, float dy, RaycastHit out) {
        boolean hitMoving = raycast(shapes.broadPhase.movingTree(), x, y, dx, dy, 1f, out);
        // A hit shortens the ray for the second tree.
        float limit = hitMoving ? out.fraction() : 1f;
        boolean hitStatic = raycast(shapes.broadPhase.staticTree(), x, y, dx, dy, limit, out);
        return hitMoving || hitStatic;
    }

    private boolean raycast(DynamicTree tree, float x, float y, float dx, float dy, float limit, RaycastHit out) {
        float nearest = limit;
        boolean found = false;
        for (int proxy = tree.firstOnRay(x, y, dx, dy, nearest);
                proxy != DynamicTree.NULL;
                proxy = tree.nextOnRay(proxy, x, y, dx, dy, nearest)) {
            int shape = tree.userData(proxy);
            int slot = HandlePool.slotUnchecked(shape);
            if (raycastShape(slot, x, y, dx, dy) && result[Raycasts.FRACTION] <= nearest) {
                nearest = result[Raycasts.FRACTION];
                found = true;
                int body = shapes.body[slot];
                float nx = result[Raycasts.NORMAL_X];
                float ny = result[Raycasts.NORMAL_Y];
                out.set(
                        shape,
                        x + nearest * dx,
                        y + nearest * dy,
                        Vectors.rotateX(bodies.cos[body], bodies.sin[body], nx, ny),
                        Vectors.rotateY(bodies.cos[body], bodies.sin[body], nx, ny),
                        nearest);
            }
        }
        return found;
    }

    /** Casts a ray against one shape, in the local coordinates of its body. */
    private boolean raycastShape(int slot, float x, float y, float dx, float dy) {
        int body = shapes.body[slot];
        float cos = bodies.cos[body];
        float sin = bodies.sin[body];
        float relativeX = x - bodies.posX[body];
        float relativeY = y - bodies.posY[body];
        float ox = Vectors.rotateX(cos, -sin, relativeX, relativeY);
        float oy = Vectors.rotateY(cos, -sin, relativeX, relativeY);
        float localX = Vectors.rotateX(cos, -sin, dx, dy);
        float localY = Vectors.rotateY(cos, -sin, dx, dy);

        ShapeStore store = shapes.store;
        int geometry = shapes.geometry[slot];
        int start = store.vertexStart(geometry);
        int count = store.vertexCount(geometry);
        float radius = store.radius(geometry);
        float[] xs = store.vertexX();
        float[] ys = store.vertexY();
        return switch (count) {
            case 1 -> Raycasts.circle(xs[start], ys[start], radius, ox, oy, localX, localY, result);
            case 2 -> {
                int end = start + 1;
                yield Raycasts.capsule(xs[start], ys[start], xs[end], ys[end], radius, ox, oy, localX, localY, result);
            }
            default -> Raycasts.polygon(xs, ys, start, count, ox, oy, localX, localY, result);
        };
    }

    /** Lists the shapes whose bounding boxes overlap a box, as many as fit, and returns their number. */
    int overlap(float minX, float minY, float maxX, float maxY, int[] out) {
        Bounds.set(query, 0, minX, minY, maxX, maxY);
        int count = overlap(shapes.broadPhase.movingTree(), out, 0);
        return overlap(shapes.broadPhase.staticTree(), out, count);
    }

    private int overlap(DynamicTree tree, int[] out, int found) {
        int count = found;
        for (int proxy = tree.firstOverlap(query, 0);
                proxy != DynamicTree.NULL;
                proxy = tree.nextOverlap(proxy, query, 0)) {
            int shape = tree.userData(proxy);
            // The tree stores enlarged boxes, so check the real one.
            shapes.computeBox(HandlePool.slotUnchecked(shape), 0f, box, 0);
            if (Bounds.overlap(box, 0, query, 0)) {
                if (count < out.length) {
                    out[count] = shape;
                }
                count++;
            }
        }
        return count;
    }
}
