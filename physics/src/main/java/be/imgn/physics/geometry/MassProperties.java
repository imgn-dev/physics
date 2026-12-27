package be.imgn.physics.geometry;

import be.imgn.physics.math.Checks;

/**
 * The mass distribution of a shape.
 *
 * @param mass the total mass
 * @param centerX the x coordinate of the centre of mass
 * @param centerY the y coordinate of the centre of mass
 * @param inertia the rotational inertia about the centre of mass
 */
public record MassProperties(float mass, float centerX, float centerY, float inertia) {

    /**
     * Checks the components.
     *
     * @throws IllegalArgumentException if the mass or inertia is not positive and finite, or if the centre is not
     *     finite
     */
    public MassProperties {
        Checks.positive(mass, "mass");
        Checks.finite(centerX, "centerX");
        Checks.finite(centerY, "centerY");
        Checks.positive(inertia, "inertia");
    }
}
