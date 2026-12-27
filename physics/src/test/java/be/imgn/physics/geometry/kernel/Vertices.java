package be.imgn.physics.geometry.kernel;

import be.imgn.physics.geometry.Polygon;
import java.util.Arrays;

/** Copies polygons to flat arrays with one NaN on each side, so that reading out of range shows up in results. */
final class Vertices {

    private Vertices() {}

    static float[] xs(Polygon polygon) {
        float[] xs = padding(polygon);
        for (int i = 0; i < polygon.vertexCount(); i++) {
            xs[i + 1] = polygon.vertexX(i);
        }
        return xs;
    }

    static float[] ys(Polygon polygon) {
        float[] ys = padding(polygon);
        for (int i = 0; i < polygon.vertexCount(); i++) {
            ys[i + 1] = polygon.vertexY(i);
        }
        return ys;
    }

    private static float[] padding(Polygon polygon) {
        float[] values = new float[polygon.vertexCount() + 2];
        Arrays.fill(values, Float.NaN);
        return values;
    }
}
