package be.imgn.physics.geometry;

/** An immutable convex shape, in the local coordinates of the body it is attached to. */
public sealed interface Shape permits Circle, Capsule, Polygon {

    /**
     * Computes the mass properties of this shape when filled uniformly.
     *
     * @param density the mass per unit of area, positive and finite
     * @return the mass, centre of mass and rotational inertia
     * @throws IllegalArgumentException if the density is not positive and finite, or if the shape is so small or so
     *     large that its mass or inertia does not fit in a float
     */
    MassProperties massProperties(float density);
}
