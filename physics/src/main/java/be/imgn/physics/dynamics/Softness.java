package be.imgn.physics.dynamics;

/**
 * The coefficients of a soft constraint, which corrects position errors like a damped spring.
 *
 * <p>They follow from integrating the spring with implicit Euler, which is stable for any stiffness. Expressing the
 * stiffness as a frequency makes constraints behave the same for any mass.
 */
final class Softness {

    private float biasRate;
    private float massScale;
    private float impulseScale;

    /**
     * Computes the coefficients.
     *
     * @param hertz the frequency of the spring
     * @param dampingRatio the damping; the spring does not overshoot from 1 up
     * @param h the duration of a substep
     */
    void set(float hertz, float dampingRatio, float h) {
        float omega = 2f * (float) Math.PI * hertz;
        float a1 = 2f * dampingRatio + h * omega;
        float a2 = h * omega * a1;
        float a3 = 1f / (1f + a2);
        biasRate = omega / a1;
        massScale = a2 * a3;
        impulseScale = a3;
    }

    /** The speed at which to correct each metre of error. */
    float biasRate() {
        return biasRate;
    }

    /** The factor by which the constraint is weaker than a rigid one. */
    float massScale() {
        return massScale;
    }

    /** The part of the accumulated impulse that is given back, which makes the spring yield. */
    float impulseScale() {
        return impulseScale;
    }
}
