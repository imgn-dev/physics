package be.imgn.physics.simd;

import jdk.incubator.vector.FloatVector;
import jdk.incubator.vector.IntVector;
import jdk.incubator.vector.VectorMask;
import jdk.incubator.vector.VectorOperators;
import jdk.incubator.vector.VectorSpecies;

/**
 * Solves contacts with the Vector API. It takes the same steps in the same order as the scalar version in
 * {@code ContactSolver}, which explains them, so that every bit of the result is the same.
 *
 * <p>Vectors only cost nothing if the JIT compiler keeps them in registers. It gives up inlining in methods as large as
 * these, except for the Vector API itself, and any vector that a helper method returns then becomes an object. That is
 * why there are no helper methods here.
 */
final class VectorContactKernel implements ContactKernel {

    /** Vectors of 512 bits are no faster here, and leave more contacts for the scalar version. */
    private static final int MAX_BITS = 256;

    private static final VectorSpecies<Float> FLOATS = FloatVector.SPECIES_PREFERRED.vectorBitSize() > MAX_BITS
            ? FloatVector.SPECIES_256
            : FloatVector.SPECIES_PREFERRED;

    private static final VectorSpecies<Integer> INTS = FLOATS.withLanes(int.class);

    @Override
    public int lanes() {
        return FLOATS.length();
    }

    @Override
    public void warmStart(ContactArrays contacts, BodyPairs bodies, int first, int count) {
        for (int j = 0; j < count; j += FLOATS.length()) {
            int i = first + j;
            FloatVector nx = FloatVector.fromArray(FLOATS, contacts.normalX, i);
            FloatVector ny = FloatVector.fromArray(FLOATS, contacts.normalY, i);
            FloatVector massA = FloatVector.fromArray(FLOATS, contacts.inverseMassA, i);
            FloatVector massB = FloatVector.fromArray(FLOATS, contacts.inverseMassB, i);
            FloatVector inertiaA = FloatVector.fromArray(FLOATS, contacts.inverseInertiaA, i);
            FloatVector inertiaB = FloatVector.fromArray(FLOATS, contacts.inverseInertiaB, i);
            FloatVector vax = FloatVector.fromArray(FLOATS, bodies.velAX, j);
            FloatVector vay = FloatVector.fromArray(FLOATS, bodies.velAY, j);
            FloatVector wa = FloatVector.fromArray(FLOATS, bodies.angularVelocityA, j);
            FloatVector vbx = FloatVector.fromArray(FLOATS, bodies.velBX, j);
            FloatVector vby = FloatVector.fromArray(FLOATS, bodies.velBY, j);
            FloatVector wb = FloatVector.fromArray(FLOATS, bodies.angularVelocityB, j);
            IntVector points = IntVector.fromArray(INTS, contacts.pointCount, i);
            for (int k = 0; k < 2; k++) {
                // Contacts without this point go through the same motions, but keep their old state.
                VectorMask<Float> exists = points.compare(VectorOperators.GT, k).cast(FLOATS);
                int p = i + k * contacts.stride;
                FloatVector ax = FloatVector.fromArray(FLOATS, contacts.anchorAX, p);
                FloatVector ay = FloatVector.fromArray(FLOATS, contacts.anchorAY, p);
                FloatVector bx = FloatVector.fromArray(FLOATS, contacts.anchorBX, p);
                FloatVector by = FloatVector.fromArray(FLOATS, contacts.anchorBY, p);
                FloatVector normal = FloatVector.fromArray(FLOATS, contacts.impulse, p);
                FloatVector tangent = FloatVector.fromArray(FLOATS, contacts.tangentImpulse, p);
                FloatVector px = normal.mul(nx).sub(tangent.mul(ny));
                FloatVector py = normal.mul(ny).add(tangent.mul(nx));
                vax = vax.blend(vax.sub(massA.mul(px)), exists);
                vay = vay.blend(vay.sub(massA.mul(py)), exists);
                wa = wa.blend(wa.sub(inertiaA.mul(ax.mul(py).sub(ay.mul(px)))), exists);
                vbx = vbx.blend(vbx.add(massB.mul(px)), exists);
                vby = vby.blend(vby.add(massB.mul(py)), exists);
                wb = wb.blend(wb.add(inertiaB.mul(bx.mul(py).sub(by.mul(px)))), exists);
            }
            vax.intoArray(bodies.velAX, j);
            vay.intoArray(bodies.velAY, j);
            wa.intoArray(bodies.angularVelocityA, j);
            vbx.intoArray(bodies.velBX, j);
            vby.intoArray(bodies.velBY, j);
            wb.intoArray(bodies.angularVelocityB, j);
        }
    }

    @Override
    @SuppressWarnings({"checkstyle:MethodLength", "checkstyle:ParameterNumber"})
    public void solve(
            ContactArrays contacts,
            BodyPairs bodies,
            int first,
            int count,
            float inverseH,
            float biasRate,
            float massScale,
            float impulseScale) {
        for (int j = 0; j < count; j += FLOATS.length()) {
            int i = first + j;
            FloatVector nx = FloatVector.fromArray(FLOATS, contacts.normalX, i);
            FloatVector ny = FloatVector.fromArray(FLOATS, contacts.normalY, i);
            FloatVector tx = ny.neg();
            FloatVector mu = FloatVector.fromArray(FLOATS, contacts.friction, i);
            FloatVector massA = FloatVector.fromArray(FLOATS, contacts.inverseMassA, i);
            FloatVector massB = FloatVector.fromArray(FLOATS, contacts.inverseMassB, i);
            FloatVector inertiaA = FloatVector.fromArray(FLOATS, contacts.inverseInertiaA, i);
            FloatVector inertiaB = FloatVector.fromArray(FLOATS, contacts.inverseInertiaB, i);
            FloatVector dx = FloatVector.fromArray(FLOATS, bodies.deltaX, j);
            FloatVector dy = FloatVector.fromArray(FLOATS, bodies.deltaY, j);
            FloatVector cosA = FloatVector.fromArray(FLOATS, bodies.cosA, j);
            FloatVector sinA = FloatVector.fromArray(FLOATS, bodies.sinA, j);
            FloatVector cosB = FloatVector.fromArray(FLOATS, bodies.cosB, j);
            FloatVector sinB = FloatVector.fromArray(FLOATS, bodies.sinB, j);
            FloatVector vax = FloatVector.fromArray(FLOATS, bodies.velAX, j);
            FloatVector vay = FloatVector.fromArray(FLOATS, bodies.velAY, j);
            FloatVector wa = FloatVector.fromArray(FLOATS, bodies.angularVelocityA, j);
            FloatVector vbx = FloatVector.fromArray(FLOATS, bodies.velBX, j);
            FloatVector vby = FloatVector.fromArray(FLOATS, bodies.velBY, j);
            FloatVector wb = FloatVector.fromArray(FLOATS, bodies.angularVelocityB, j);
            IntVector points = IntVector.fromArray(INTS, contacts.pointCount, i);
            for (int k = 0; k < 2; k++) {
                // Contacts without this point go through the same motions, but keep their old state.
                VectorMask<Float> exists = points.compare(VectorOperators.GT, k).cast(FLOATS);
                int p = i + k * contacts.stride;
                FloatVector ax = FloatVector.fromArray(FLOATS, contacts.anchorAX, p);
                FloatVector ay = FloatVector.fromArray(FLOATS, contacts.anchorAY, p);
                FloatVector bx = FloatVector.fromArray(FLOATS, contacts.anchorBX, p);
                FloatVector by = FloatVector.fromArray(FLOATS, contacts.anchorBY, p);
                FloatVector oldNormal = FloatVector.fromArray(FLOATS, contacts.impulse, p);
                FloatVector oldTangent = FloatVector.fromArray(FLOATS, contacts.tangentImpulse, p);

                // Friction.
                FloatVector vx = vbx.sub(wb.mul(by)).sub(vax.sub(wa.mul(ay)));
                FloatVector vy = vby.add(wb.mul(bx)).sub(vay.add(wa.mul(ax)));
                FloatVector limit = mu.mul(oldNormal);
                FloatVector tangentMass = FloatVector.fromArray(FLOATS, contacts.tangentMass, p);
                FloatVector sum =
                        oldTangent.add(tangentMass.neg().mul(vx.mul(tx).add(vy.mul(nx))));
                FloatVector total = sum.blend(limit.neg(), sum.compare(VectorOperators.LT, limit.neg()))
                        .blend(limit, sum.compare(VectorOperators.GT, limit));
                oldTangent.blend(total, exists).intoArray(contacts.tangentImpulse, p);
                FloatVector applied = total.sub(oldTangent);
                FloatVector px = applied.mul(tx);
                FloatVector py = applied.mul(nx);
                vax = vax.blend(vax.sub(massA.mul(px)), exists);
                vay = vay.blend(vay.sub(massA.mul(py)), exists);
                wa = wa.blend(wa.sub(inertiaA.mul(ax.mul(py).sub(ay.mul(px)))), exists);
                vbx = vbx.blend(vbx.add(massB.mul(px)), exists);
                vby = vby.blend(vby.add(massB.mul(py)), exists);
                wb = wb.blend(wb.add(inertiaB.mul(bx.mul(py).sub(by.mul(px)))), exists);

                // The separation after the movement since the start of the step.
                FloatVector moveX =
                        dx.add(cosB.mul(bx).sub(sinB.mul(by)).sub(cosA.mul(ax).sub(sinA.mul(ay))));
                FloatVector moveY =
                        dy.add(sinB.mul(bx).add(cosB.mul(by)).sub(sinA.mul(ax).add(cosA.mul(ay))));
                FloatVector separation = FloatVector.fromArray(FLOATS, contacts.baseSeparation, p)
                        .add(moveX.mul(nx).add(moveY.mul(ny)));

                // The impulse along the normal, for contacts with a gap and for those that overlap.
                vx = vbx.sub(wb.mul(by)).sub(vax.sub(wa.mul(ay)));
                vy = vby.add(wb.mul(bx)).sub(vay.add(wa.mul(ax)));
                FloatVector speed = vx.mul(nx).add(vy.mul(ny));
                FloatVector negatedMass =
                        FloatVector.fromArray(FLOATS, contacts.normalMass, p).neg();
                FloatVector gapChange = negatedMass.mul(speed.add(separation.mul(inverseH)));
                FloatVector push = separation.mul(biasRate);
                FloatVector minBias = FloatVector.broadcast(FLOATS, -ContactKernel.MAX_PUSH_SPEED);
                FloatVector bias = minBias.blend(push, push.compare(VectorOperators.GT, minBias));
                FloatVector overlapChange =
                        negatedMass.mul(massScale).mul(speed.add(bias)).sub(oldNormal.mul(impulseScale));
                sum = oldNormal.add(overlapChange.blend(gapChange, separation.compare(VectorOperators.GT, 0f)));
                total = FloatVector.zero(FLOATS).blend(sum, sum.compare(VectorOperators.GT, 0f));
                oldNormal.blend(total, exists).intoArray(contacts.impulse, p);
                FloatVector max = FloatVector.fromArray(FLOATS, contacts.maxImpulse, p);
                max.blend(total, total.compare(VectorOperators.GT, max).and(exists))
                        .intoArray(contacts.maxImpulse, p);
                applied = total.sub(oldNormal);
                px = applied.mul(nx);
                py = applied.mul(ny);
                vax = vax.blend(vax.sub(massA.mul(px)), exists);
                vay = vay.blend(vay.sub(massA.mul(py)), exists);
                wa = wa.blend(wa.sub(inertiaA.mul(ax.mul(py).sub(ay.mul(px)))), exists);
                vbx = vbx.blend(vbx.add(massB.mul(px)), exists);
                vby = vby.blend(vby.add(massB.mul(py)), exists);
                wb = wb.blend(wb.add(inertiaB.mul(bx.mul(py).sub(by.mul(px)))), exists);
            }
            vax.intoArray(bodies.velAX, j);
            vay.intoArray(bodies.velAY, j);
            wa.intoArray(bodies.angularVelocityA, j);
            vbx.intoArray(bodies.velBX, j);
            vby.intoArray(bodies.velBY, j);
            wb.intoArray(bodies.angularVelocityB, j);
        }
    }
}
