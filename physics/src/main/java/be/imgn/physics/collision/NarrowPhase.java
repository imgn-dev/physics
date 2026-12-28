package be.imgn.physics.collision;

import be.imgn.physics.geometry.kernel.ClosestPoints;
import be.imgn.physics.math.Vectors;

/**
 * Computes the exact contact between two shapes.
 *
 * <p>Works in the frame of the shape with the most vertices, called A here, so that results do not lose precision far
 * from the world's origin. Shape B is transformed into that frame first. "Separation" and "distance" are between the
 * cores until the radii are subtracted at the very end.
 *
 * <p>An instance holds scratch memory, so each thread needs its own.
 */
public final class NarrowPhase extends PaddedScratch {

    /**
     * Shapes this close, in metres, already get contact points, with a positive separation. The solver uses them to
     * stop a body right at the surface instead of after it has penetrated.
     */
    public static final float SPECULATIVE_DISTANCE = 0.02f;

    /** Differences in distance that are too small to matter, in metres. */
    private static final float TOLERANCE = 0.0005f;

    /** Below this distance, in metres, the direction between two points is mostly rounding error. */
    private static final float MIN_DISTANCE = 0.0001f;

    /** Edges that face each other are parallel if the dot product of their normals is below this: within 2 degrees. */
    private static final float PARALLEL = -0.9995f;

    private static final int FEATURE_BITS = 16;

    private static final int INITIAL_VERTICES = MIN_ARRAY;

    private final ShapeStore shapes;

    private float[] vertexXA;
    private float[] vertexYA;
    private float[] normalXA;
    private float[] normalYA;
    private int startA;
    private int countA;
    private float radiusA;

    /** Shape B's vertices and normals, in A's frame. */
    private float[] vertexXB = new float[INITIAL_VERTICES];

    private float[] vertexYB = new float[INITIAL_VERTICES];
    private float[] normalXB = new float[INITIAL_VERTICES];
    private float[] normalYB = new float[INITIAL_VERTICES];
    private int countB;
    private float radiusB;

    /** The edge found by the last search for the axis of maximum separation. */
    private int bestEdge;

    /**
     * Creates a narrow phase.
     *
     * @param shapes the geometry of all shapes
     */
    public NarrowPhase(ShapeStore shapes) {
        this.shapes = shapes;
        vertexXA = shapes.vertexX();
        vertexYA = shapes.vertexY();
        normalXA = shapes.normalX();
        normalYA = shapes.normalY();
    }

    /**
     * Computes the contact between two shapes, each given by its index and the transform of its body.
     *
     * @param out receives the contact; it has no points if the shapes are further apart than
     *     {@link #SPECULATIVE_DISTANCE}
     */
    @SuppressWarnings({"checkstyle:ParameterNumber", "checkstyle:JavadocMethod"})
    public void collide(
            int shapeA,
            float posXA,
            float posYA,
            float cosA,
            float sinA,
            int shapeB,
            float posXB,
            float posYB,
            float cosB,
            float sinB,
            Manifold out) {
        out.clear();
        float dx = posXB - posXA;
        float dy = posYB - posYA;
        if (shapes.vertexCount(shapeA) >= shapes.vertexCount(shapeB)) {
            loadShapes(shapeA, cosA, sinA, shapeB, dx, dy, cosB, sinB);
            collideLoaded(out);
            out.rotate(cosA, sinA);
        } else {
            loadShapes(shapeB, cosB, sinB, shapeA, -dx, -dy, cosA, sinA);
            collideLoaded(out);
            out.rotate(cosB, sinB);
            out.swapShapes(dx, dy);
        }
    }

    @SuppressWarnings("checkstyle:ParameterNumber")
    private void loadShapes(
            int shapeA, float cosA, float sinA, int shapeB, float dx, float dy, float cosB, float sinB) {
        vertexXA = shapes.vertexX();
        vertexYA = shapes.vertexY();
        normalXA = shapes.normalX();
        normalYA = shapes.normalY();
        startA = shapes.vertexStart(shapeA);
        countA = shapes.vertexCount(shapeA);
        radiusA = shapes.radius(shapeA);
        countB = shapes.vertexCount(shapeB);
        radiusB = shapes.radius(shapeB);
        if (countB > vertexXB.length) {
            int capacity = Math.max(countB, 2 * vertexXB.length);
            vertexXB = new float[capacity];
            vertexYB = new float[capacity];
            normalXB = new float[capacity];
            normalYB = new float[capacity];
        }

        // The transform from B's frame to A's: rotate by B's angle minus A's, then translate.
        float cos = Vectors.dot(cosA, sinA, cosB, sinB);
        float sin = Vectors.cross(cosA, sinA, cosB, sinB);
        float x = Vectors.rotateX(cosA, -sinA, dx, dy);
        float y = Vectors.rotateY(cosA, -sinA, dx, dy);
        int startB = shapes.vertexStart(shapeB);
        for (int i = 0; i < countB; i++) {
            int source = startB + i;
            vertexXB[i] = x + Vectors.rotateX(cos, sin, vertexXA[source], vertexYA[source]);
            vertexYB[i] = y + Vectors.rotateY(cos, sin, vertexXA[source], vertexYA[source]);
            normalXB[i] = Vectors.rotateX(cos, sin, normalXA[source], normalYA[source]);
            normalYB[i] = Vectors.rotateY(cos, sin, normalXA[source], normalYA[source]);
        }
    }

    private void collideLoaded(Manifold out) {
        if (countB > 1) {
            collideEdges(out);
        } else if (countA > 2) {
            collidePolygonAndCircle(out);
        } else if (countA == 2) {
            collideCapsuleAndCircle(out);
        } else {
            addPoint(vertexXA[startA], vertexYA[startA], vertexXB[0], vertexYB[0], 0f, 1f, 0, out);
        }
    }

    private void collideCapsuleAndCircle(Manifold out) {
        float ax = vertexXA[startA];
        float ay = vertexYA[startA];
        float bx = vertexXA[startA + 1];
        float by = vertexYA[startA + 1];
        float t = ClosestPoints.onSegment(vertexXB[0], vertexYB[0], ax, ay, bx, by);
        float x = ax + t * (bx - ax);
        float y = ay + t * (by - ay);
        addPoint(x, y, vertexXB[0], vertexYB[0], normalXA[startA], normalYA[startA], 0, out);
    }

    private void collidePolygonAndCircle(Manifold out) {
        float separation = maxSeparationA();
        if (separation > radiusB + SPECULATIVE_DISTANCE) {
            return;
        }
        int edge = startA + bestEdge;
        float nx = normalXA[edge];
        float ny = normalYA[edge];
        float cx = vertexXB[0];
        float cy = vertexYB[0];
        if (separation <= MIN_DISTANCE) {
            // The centre is inside or on the edge: push it out through the nearest edge.
            float middle = (radiusB + separation) / 2;
            out.setNormal(nx, ny);
            out.addPoint(cx - middle * nx, cy - middle * ny, separation - radiusB, 0);
            return;
        }
        // For a point outside, the edge of maximum separation always contains the closest point.
        int next = startA + next(bestEdge, countA);
        float t = ClosestPoints.onSegment(cx, cy, vertexXA[edge], vertexYA[edge], vertexXA[next], vertexYA[next]);
        float x = vertexXA[edge] + t * (vertexXA[next] - vertexXA[edge]);
        float y = vertexYA[edge] + t * (vertexYA[next] - vertexYA[edge]);
        addPoint(x, y, cx, cy, nx, ny, 0, out);
    }

    /**
     * Handles polygons and capsules. By the separating axis theorem, the axis of least penetration is the normal of an
     * edge of either shape. Clipping the opposite edge against the reference edge gives up to two points.
     */
    private void collideEdges(Manifold out) {
        float limit = radiusA + radiusB + SPECULATIVE_DISTANCE;
        float separationA = maxSeparationA();
        int edgeA = bestEdge;
        if (separationA > limit) {
            return;
        }
        float separationB = maxSeparationB();
        int edgeB = bestEdge;
        if (separationB > limit) {
            return;
        }

        // Prefers A when parallel edges are about equal, so that the reference edge of a resting shape does not
        // alternate
        // between steps. With any other edges, using the second best one could clip the deepest point away.
        int opposedToA = mostOpposed(normalXB, normalYB, 0, countB, normalXA[startA + edgeA], normalYA[startA + edgeA]);
        boolean referenceIsA = separationB <= separationA + tolerance(edgeA, opposedToA);
        if (referenceIsA) {
            edgeB = opposedToA;
        } else {
            edgeA = mostOpposed(normalXA, normalYA, startA, countA, normalXB[edgeB], normalYB[edgeB]);
        }
        float separation = referenceIsA ? separationA : separationB;

        // The cores of two capsules on the same line have no separating edge normal, however far apart they are.
        boolean mayTouchAtVertices = separation > TOLERANCE || countA == 2;
        if (!mayTouchAtVertices || !collideVertices(separation, tolerance(edgeA, edgeB), out)) {
            clip(edgeA, edgeB, referenceIsA, out);
        }
    }

    /**
     * Handles cores that are closest at two vertices, where the true normal runs between those vertices and not along
     * an edge normal.
     *
     * @return whether that is the case, even if the shapes turn out to be too far apart for contact
     */
    private boolean collideVertices(float separation, float slack, Manifold out) {
        int a = 0;
        int b = 0;
        float best = Float.POSITIVE_INFINITY;
        for (int i = 0; i < countA; i++) {
            for (int j = 0; j < countB; j++) {
                float dx = vertexXB[j] - vertexXA[startA + i];
                float dy = vertexYB[j] - vertexYA[startA + i];
                float squared = dx * dx + dy * dy;
                if (squared < best) {
                    best = squared;
                    a = i;
                    b = j;
                }
            }
        }
        float distance = (float) Math.sqrt(best);
        // Without slack, the test below decides alone. Comparing distances would be far less precise: moving a vertex
        // sideways barely changes its distance.
        if (distance <= TOLERANCE || (slack > 0f && distance <= separation + slack)) {
            return false;
        }
        float ax = vertexXA[startA + a];
        float ay = vertexYA[startA + a];
        float bx = vertexXB[b];
        float by = vertexYB[b];
        // The nearest vertices are the closest points of the cores exactly when each core lies entirely behind its
        // vertex, seen from the other one. For a convex core, checking the neighbours of the vertex is enough.
        boolean closest = isSupport(vertexXA, vertexYA, startA, countA, a, bx - ax, by - ay)
                && isSupport(vertexXB, vertexYB, 0, countB, b, ax - bx, ay - by);
        if (closest) {
            addPoint(ax, ay, bx, by, 0f, 1f, feature(a, b), out);
        }
        return closest;
    }

    /**
     * How much worse an edge normal may be than the best axis and still be used. Only parallel edges that lie over each
     * other get any slack, as these are the ones that can rest on one another.
     */
    private float tolerance(int edgeA, int edgeB) {
        int a1 = startA + edgeA;
        int a2 = startA + next(edgeA, countA);
        int b2 = next(edgeB, countB);
        float nx = normalXA[a1];
        float ny = normalYA[a1];
        float length = Vectors.dot(vertexXA[a2] - vertexXA[a1], vertexYA[a2] - vertexYA[a1], -ny, nx);
        float from = Vectors.dot(vertexXB[b2] - vertexXA[a1], vertexYB[b2] - vertexYA[a1], -ny, nx);
        float to = Vectors.dot(vertexXB[edgeB] - vertexXA[a1], vertexYB[edgeB] - vertexYA[a1], -ny, nx);
        boolean parallel = Vectors.dot(nx, ny, normalXB[edgeB], normalYB[edgeB]) < PARALLEL;
        return parallel && from < length && to > 0f ? TOLERANCE : 0f;
    }

    /** Whether no vertex of a convex core is further along the direction (dx, dy) than the given one. */
    private static boolean isSupport(float[] xs, float[] ys, int start, int count, int vertex, float dx, float dy) {
        int current = start + vertex;
        int next = start + next(vertex, count);
        int previous = start + (vertex == 0 ? count : vertex) - 1;
        return Vectors.dot(xs[next] - xs[current], ys[next] - ys[current], dx, dy) <= 0f
                && Vectors.dot(xs[previous] - xs[current], ys[previous] - ys[current], dx, dy) <= 0f;
    }

    /** Adds the contact between two points of the cores, if it is close enough. */
    @SuppressWarnings("checkstyle:ParameterNumber")
    private void addPoint(
            float ax, float ay, float bx, float by, float fallbackX, float fallbackY, int feature, Manifold out) {
        float nx = bx - ax;
        float ny = by - ay;
        float distance = Vectors.length(nx, ny);
        float separation = distance - radiusA - radiusB;
        if (separation > SPECULATIVE_DISTANCE) {
            return;
        }
        if (distance > MIN_DISTANCE) {
            nx /= distance;
            ny /= distance;
        } else {
            // Coincident points have no direction between them, so any reasonable normal will do.
            nx = fallbackX;
            ny = fallbackY;
        }
        float middle = (radiusA + distance - radiusB) / 2;
        out.setNormal(nx, ny);
        out.addPoint(ax + middle * nx, ay + middle * ny, separation, feature);
    }

    /** Clips the incident edge to the extent of the reference edge, and adds the ends that are close enough. */
    private void clip(int edgeA, int edgeB, boolean referenceIsA, Manifold out) {
        int a1 = startA + edgeA;
        int a2 = startA + next(edgeA, countA);
        int b2 = next(edgeB, countB);

        // Both shapes are counter-clockwise, so the edges run in opposite directions: the start of one faces the end
        // of the other. That makes the features the same whichever edge is the reference.
        int startFeature = feature(edgeA, b2);
        int endFeature = feature(a2 - startA, edgeB);
        if (referenceIsA) {
            out.setNormal(normalXA[a1], normalYA[a1]);
            clip(
                    vertexXA,
                    vertexYA,
                    a1,
                    a2,
                    normalXA[a1],
                    normalYA[a1],
                    radiusA,
                    vertexXB,
                    vertexYB,
                    edgeB,
                    b2,
                    radiusB,
                    startFeature,
                    endFeature,
                    out);
        } else {
            out.setNormal(-normalXB[edgeB], -normalYB[edgeB]);
            clip(
                    vertexXB,
                    vertexYB,
                    edgeB,
                    b2,
                    normalXB[edgeB],
                    normalYB[edgeB],
                    radiusB,
                    vertexXA,
                    vertexYA,
                    a1,
                    a2,
                    radiusA,
                    endFeature,
                    startFeature,
                    out);
        }
    }

    /** Clips the edge from i1 to i2 against the reference edge from r1 to r2, which has the outward normal n. */
    @SuppressWarnings("checkstyle:ParameterNumber")
    private static void clip(
            float[] refX,
            float[] refY,
            int r1,
            int r2,
            float nx,
            float ny,
            float refRadius,
            float[] incX,
            float[] incY,
            int i1,
            int i2,
            float incRadius,
            int startFeature,
            int endFeature,
            Manifold out) {
        // Positions along the reference edge. The incident edge runs backwards, so it starts at i2.
        float tx = -ny;
        float ty = nx;
        float length = Vectors.dot(refX[r2] - refX[r1], refY[r2] - refY[r1], tx, ty);
        float incStart = Vectors.dot(incX[i2] - refX[r1], incY[i2] - refY[r1], tx, ty);
        float incEnd = Vectors.dot(incX[i1] - refX[r1], incY[i1] - refY[r1], tx, ty);
        float incLength = incEnd - incStart;

        // An incident edge perpendicular to the reference edge has no extent along it, and needs no clipping.
        float from = 0f;
        float to = 1f;
        if (incLength > MIN_DISTANCE) {
            from = Math.clamp(-incStart / incLength, 0f, 1f);
            to = Math.clamp((length - incStart) / incLength, 0f, 1f);
        }
        addClipped(from, startFeature, refX[r1], refY[r1], nx, ny, refRadius, incX, incY, i1, i2, incRadius, out);
        // Both ends coincide when the edges only meet at a corner.
        if (to > from) {
            addClipped(to, endFeature, refX[r1], refY[r1], nx, ny, refRadius, incX, incY, i1, i2, incRadius, out);
        }
    }

    /** Adds the point at a fraction along the incident edge, from i2 to i1, if it is close enough. */
    @SuppressWarnings("checkstyle:ParameterNumber")
    private static void addClipped(
            float fraction,
            int feature,
            float refX,
            float refY,
            float nx,
            float ny,
            float refRadius,
            float[] incX,
            float[] incY,
            int i1,
            int i2,
            float incRadius,
            Manifold out) {
        float x = incX[i2] + fraction * (incX[i1] - incX[i2]);
        float y = incY[i2] + fraction * (incY[i1] - incY[i2]);
        float distance = Vectors.dot(x - refX, y - refY, nx, ny);
        float separation = distance - refRadius - incRadius;
        if (separation <= SPECULATIVE_DISTANCE) {
            float toMiddle = (refRadius - incRadius - distance) / 2;
            out.addPoint(x + toMiddle * nx, y + toMiddle * ny, separation, feature);
        }
    }

    /** Finds the edge of A that B is furthest in front of, and returns that distance. */
    private float maxSeparationA() {
        return maxSeparation(vertexXA, vertexYA, normalXA, normalYA, startA, countA, vertexXB, vertexYB, 0, countB);
    }

    private float maxSeparationB() {
        return maxSeparation(vertexXB, vertexYB, normalXB, normalYB, 0, countB, vertexXA, vertexYA, startA, countA);
    }

    @SuppressWarnings("checkstyle:ParameterNumber")
    private float maxSeparation(
            float[] xs,
            float[] ys,
            float[] normalXs,
            float[] normalYs,
            int start,
            int count,
            float[] otherXs,
            float[] otherYs,
            int otherStart,
            int otherCount) {
        float best = Float.NEGATIVE_INFINITY;
        for (int i = 0; i < count; i++) {
            int edge = start + i;
            float nearest = Float.POSITIVE_INFINITY;
            for (int j = otherStart; j < otherStart + otherCount; j++) {
                float distance =
                        Vectors.dot(normalXs[edge], normalYs[edge], otherXs[j] - xs[edge], otherYs[j] - ys[edge]);
                nearest = Math.min(nearest, distance);
            }
            if (nearest > best) {
                best = nearest;
                bestEdge = i;
            }
        }
        return best;
    }

    /** The edge whose normal points most in the opposite direction of (nx, ny). */
    private static int mostOpposed(float[] normalXs, float[] normalYs, int start, int count, float nx, float ny) {
        int best = 0;
        float bestDot = Float.POSITIVE_INFINITY;
        for (int i = 0; i < count; i++) {
            float dot = Vectors.dot(normalXs[start + i], normalYs[start + i], nx, ny);
            if (dot < bestDot) {
                bestDot = dot;
                best = i;
            }
        }
        return best;
    }

    private static int feature(int vertexA, int vertexB) {
        return (vertexA << FEATURE_BITS) | vertexB;
    }

    private static int next(int index, int count) {
        return index + 1 == count ? 0 : index + 1;
    }
}
