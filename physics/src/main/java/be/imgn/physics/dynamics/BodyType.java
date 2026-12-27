package be.imgn.physics.dynamics;

/** How a body moves. */
public enum BodyType {
    /** Never moves, except when placed elsewhere explicitly. Suits ground and walls. */
    STATIC,

    /** Moves under the influence of forces and collisions. */
    DYNAMIC
}
