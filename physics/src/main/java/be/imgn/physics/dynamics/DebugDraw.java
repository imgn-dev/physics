package be.imgn.physics.dynamics;

/** Receives the contents of a world in world coordinates, to visualise what the engine sees. */
public interface DebugDraw {

    /**
     * Draws a solid circle.
     *
     * @param type the type of the body that the circle belongs to
     * @param awake whether that body is awake; always false for static bodies
     * @param x the x coordinate of the centre
     * @param y the y coordinate of the centre
     * @param radius the radius
     * @param angle the rotation of the body in radians
     */
    void circle(BodyType type, boolean awake, float x, float y, float radius, float angle);

    /**
     * Draws a solid capsule.
     *
     * @param type the type of the body that the capsule belongs to
     * @param awake whether that body is awake; always false for static bodies
     * @param x1 the x coordinate of the first endpoint
     * @param y1 the y coordinate of the first endpoint
     * @param x2 the x coordinate of the second endpoint
     * @param y2 the y coordinate of the second endpoint
     * @param radius the radius
     */
    void capsule(BodyType type, boolean awake, float x1, float y1, float x2, float y2, float radius);

    /**
     * Draws a solid convex polygon. The arrays are only valid during the call and may be longer than needed.
     *
     * @param type the type of the body that the polygon belongs to
     * @param awake whether that body is awake; always false for static bodies
     * @param xs the x coordinates of the vertices, in counter-clockwise order
     * @param ys the y coordinates of the vertices
     * @param count the number of vertices
     */
    void polygon(BodyType type, boolean awake, float[] xs, float[] ys, int count);

    /**
     * Draws a joint. For a revolute joint, both points are the same.
     *
     * @param x1 the x coordinate of the anchor on the first body
     * @param y1 the y coordinate of the anchor on the first body
     * @param x2 the x coordinate of the anchor on the second body
     * @param y2 the y coordinate of the anchor on the second body
     */
    void joint(float x1, float y1, float x2, float y2);

    /**
     * Draws a contact point of the last step.
     *
     * @param x the x coordinate of the point
     * @param y the y coordinate of the point
     * @param normalX the x component of the unit normal
     * @param normalY the y component of the unit normal
     */
    void contact(float x, float y, float normalX, float normalY);
}
