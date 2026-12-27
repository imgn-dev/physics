package be.imgn.physics.dynamics;

/** Receives the result of a raycast. Reusing one instance avoids allocation. */
public final class RaycastHit {

    private int shape;
    private float x;
    private float y;
    private float normalX;
    private float normalY;
    private float fraction;

    /** Creates an instance without a result. */
    public RaycastHit() {}

    /**
     * Returns the shape that was hit.
     *
     * @return the handle of the shape, or 0 if there was no hit yet
     */
    public int shape() {
        return shape;
    }

    /**
     * Returns the x coordinate of the point where the ray enters the shape.
     *
     * @return the x coordinate
     */
    public float x() {
        return x;
    }

    /**
     * Returns the y coordinate of the point where the ray enters the shape.
     *
     * @return the y coordinate
     */
    public float y() {
        return y;
    }

    /**
     * Returns the x component of the surface normal at that point.
     *
     * @return the x component of the outward unit normal
     */
    public float normalX() {
        return normalX;
    }

    /**
     * Returns the y component of the surface normal at that point.
     *
     * @return the y component of the outward unit normal
     */
    public float normalY() {
        return normalY;
    }

    /**
     * Returns how far along the ray that point is.
     *
     * @return the fraction, from 0 at the start of the ray to 1 at its end
     */
    public float fraction() {
        return fraction;
    }

    void set(int newShape, float newX, float newY, float newNormalX, float newNormalY, float newFraction) {
        shape = newShape;
        x = newX;
        y = newY;
        normalX = newNormalX;
        normalY = newNormalY;
        fraction = newFraction;
    }
}
