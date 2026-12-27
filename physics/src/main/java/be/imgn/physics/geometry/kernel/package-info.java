/**
 * Allocation-free geometry routines on primitives and flat arrays, for the engine's hot loops.
 *
 * <p>Polygon vertices are passed as parallel x and y arrays with an offset and a count, and are convex and
 * counter-clockwise. Routines with several results write them to a caller-owned array.
 */
package be.imgn.physics.geometry.kernel;
