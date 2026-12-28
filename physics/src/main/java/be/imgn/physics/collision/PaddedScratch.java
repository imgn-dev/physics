package be.imgn.physics.collision;

/**
 * The base of objects that hold scratch memory for one thread. Its unused fields take up two cache lines, which come
 * before the fields of the subclass in memory.
 *
 * <p>Such objects are created one after the other, for one thread after the other. Without the space in between, some
 * would share a cache line, and each write by one thread would then make another one wait. This is no small effect: it
 * made the narrow phase slower on two threads than on one.
 */
@SuppressWarnings("checkstyle:VisibilityModifier")
abstract class PaddedScratch {

    /** The least number of ints or floats in an array for one thread, for the same reason. */
    static final int MIN_ARRAY = 64;

    long padding01;
    long padding02;
    long padding03;
    long padding04;
    long padding05;
    long padding06;
    long padding07;
    long padding08;
    long padding09;
    long padding10;
    long padding11;
    long padding12;
    long padding13;
    long padding14;
    long padding15;
    long padding16;
}
