package be.imgn.physics.collision;

import be.imgn.physics.geometry.Capsule;
import be.imgn.physics.geometry.Circle;
import be.imgn.physics.geometry.Polygon;
import be.imgn.physics.geometry.Shape;
import java.util.Arrays;

/**
 * The geometry of all shapes, in flat arrays and local coordinates.
 *
 * <p>Every shape is a core of one or more vertices and a radius around it: a circle has one vertex, a capsule two, and
 * a polygon has at least three and no radius. Edge i runs from vertex i to the next one, and has the outward unit
 * normal i. A capsule counts as a polygon with two edges that run in opposite directions.
 */
public final class ShapeStore {

    /** A capsule shorter than this fraction of its radius is stored as a circle, so that every edge has a direction. */
    private static final double MIN_RELATIVE_LENGTH = 1e-4;

    private static final int INITIAL_VERTICES_PER_SHAPE = 4;

    private int[] vertexStart;
    private int[] vertexCount;
    private float[] radius;
    /** One more than the highest shape index ever used. */
    private int shapeEnd;

    /** The indices of removed shapes. */
    private int[] freeShapes;

    private int freeShapeCount;

    private float[] vertexX;
    private float[] vertexY;
    private float[] normalX;
    private float[] normalY;
    /** One more than the last vertex in use. */
    private int vertexEnd;

    /** The number of vertices before {@link #vertexEnd} that belong to removed shapes. */
    private int unusedVertices;

    /**
     * Creates an empty store.
     *
     * @param initialCapacity the number of shapes to reserve space for, at least 1
     */
    public ShapeStore(int initialCapacity) {
        vertexStart = new int[initialCapacity];
        vertexCount = new int[initialCapacity];
        radius = new float[initialCapacity];
        freeShapes = new int[initialCapacity];
        int vertices = INITIAL_VERTICES_PER_SHAPE * initialCapacity;
        vertexX = new float[vertices];
        vertexY = new float[vertices];
        normalX = new float[vertices];
        normalY = new float[vertices];
    }

    /**
     * Copies a shape into the store.
     *
     * @param shape the shape
     * @return its index, which stays the same until the shape is removed
     */
    public int add(Shape shape) {
        int index = allocateShape();
        switch (shape) {
            case Circle circle -> {
                reserveVertices(index, 1);
                radius[index] = circle.radius();
                setVertex(index, 0, circle.centerX(), circle.centerY());
            }
            case Capsule capsule -> addCapsule(index, capsule);
            case Polygon polygon -> {
                reserveVertices(index, polygon.vertexCount());
                radius[index] = 0f;
                for (int i = 0; i < polygon.vertexCount(); i++) {
                    setVertex(index, i, polygon.vertexX(i), polygon.vertexY(i));
                }
            }
        }
        computeNormals(index);
        return index;
    }

    /**
     * Removes a shape. Its index may be reused by a later addition.
     *
     * @param shape the index of the shape
     */
    public void remove(int shape) {
        unusedVertices += vertexCount[shape];
        vertexCount[shape] = 0;
        freeShapes[freeShapeCount] = shape;
        freeShapeCount++;
    }

    public int vertexStart(int shape) {
        return vertexStart[shape];
    }

    public int vertexCount(int shape) {
        return vertexCount[shape];
    }

    public float radius(int shape) {
        return radius[shape];
    }

    /** The array of vertex x coordinates. Adding a shape may replace it, like the other arrays. */
    @SuppressWarnings("checkstyle:JavadocMethod")
    public float[] vertexX() {
        return vertexX;
    }

    public float[] vertexY() {
        return vertexY;
    }

    public float[] normalX() {
        return normalX;
    }

    public float[] normalY() {
        return normalY;
    }

    private void addCapsule(int index, Capsule capsule) {
        double length = Math.hypot((double) capsule.x2() - capsule.x1(), (double) capsule.y2() - capsule.y1());
        radius[index] = capsule.radius();
        if (length < MIN_RELATIVE_LENGTH * capsule.radius()) {
            reserveVertices(index, 1);
            setVertex(index, 0, capsule.x1(), capsule.y1());
        } else {
            reserveVertices(index, 2);
            setVertex(index, 0, capsule.x1(), capsule.y1());
            setVertex(index, 1, capsule.x2(), capsule.y2());
        }
    }

    private void setVertex(int shape, int index, float x, float y) {
        vertexX[vertexStart[shape] + index] = x;
        vertexY[vertexStart[shape] + index] = y;
    }

    private void computeNormals(int shape) {
        int start = vertexStart[shape];
        int count = vertexCount[shape];
        if (count == 1) {
            normalX[start] = 0f;
            normalY[start] = 0f;
            return;
        }
        for (int i = 0; i < count; i++) {
            int current = start + i;
            int next = start + (i + 1) % count;
            // Doubles, because the squared length of a tiny edge would underflow in a float.
            double ex = (double) vertexX[next] - vertexX[current];
            double ey = (double) vertexY[next] - vertexY[current];
            double length = Math.hypot(ex, ey);
            normalX[current] = (float) (ey / length);
            normalY[current] = (float) (-ex / length);
        }
    }

    private int allocateShape() {
        if (freeShapeCount > 0) {
            freeShapeCount--;
            return freeShapes[freeShapeCount];
        }
        if (shapeEnd == vertexStart.length) {
            int capacity = 2 * shapeEnd;
            vertexStart = Arrays.copyOf(vertexStart, capacity);
            vertexCount = Arrays.copyOf(vertexCount, capacity);
            radius = Arrays.copyOf(radius, capacity);
            freeShapes = Arrays.copyOf(freeShapes, capacity);
        }
        int index = shapeEnd;
        shapeEnd++;
        return index;
    }

    private void reserveVertices(int shape, int count) {
        if (vertexEnd + count > vertexX.length) {
            // Moves the vertices to fresh arrays without the gaps left by removed shapes, so memory use stays
            // proportional to the live vertices however often shapes come and go.
            compactVertices(2 * (vertexEnd - unusedVertices + count));
        }
        vertexStart[shape] = vertexEnd;
        vertexCount[shape] = count;
        vertexEnd += count;
    }

    private void compactVertices(int capacity) {
        float[] newVertexX = new float[capacity];
        float[] newVertexY = new float[capacity];
        float[] newNormalX = new float[capacity];
        float[] newNormalY = new float[capacity];
        int end = 0;
        for (int shape = 0; shape < shapeEnd; shape++) {
            int start = vertexStart[shape];
            int count = vertexCount[shape];
            System.arraycopy(vertexX, start, newVertexX, end, count);
            System.arraycopy(vertexY, start, newVertexY, end, count);
            System.arraycopy(normalX, start, newNormalX, end, count);
            System.arraycopy(normalY, start, newNormalY, end, count);
            vertexStart[shape] = end;
            end += count;
        }
        vertexX = newVertexX;
        vertexY = newVertexY;
        normalX = newNormalX;
        normalY = newNormalY;
        vertexEnd = end;
        unusedVertices = 0;
    }
}
