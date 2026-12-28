package be.imgn.physics.dynamics;

/** Moves all awake bodies by one step, divided into substeps, while respecting contacts and joints. */
final class Solver {

    /** Block sizes that take long enough, in the order of microseconds, to be worth handing to another thread. */
    private static final int BODY_BLOCK = 512;

    private static final int CONSTRAINT_BLOCK = 64;

    private final SolverBodies state;
    private final Schedule schedule;
    private final ContactSolver contactSolver;
    private final JointSolver jointSolver;
    private final WorkerPool pool;

    private final float gravityX;
    private final float gravityY;
    private final int substeps;

    /** The duration of a substep, and its inverse. */
    private final float h;

    private final float inverseH;

    /** Where the items of the current task start in the lists of the schedule. */
    private int offset;

    /** Whether the current task must push overlapping bodies apart. */
    private boolean push;

    /** Whether no two constraints in the current task share a dynamic body. */
    private boolean independent;

    private final WorkerPool.Task prepareContacts;
    private final WorkerPool.Task prepareJoints;
    private final WorkerPool.Task solveBlocks;
    private final WorkerPool.Task integrateVelocities;
    private final WorkerPool.Task integratePositions;
    private final WorkerPool.Task warmStartJoints;
    private final WorkerPool.Task warmStartContacts;
    private final WorkerPool.Task solveJoints;
    private final WorkerPool.Task solveContacts;
    private final WorkerPool.Task applyRestitution;
    private final WorkerPool.Task storeImpulses;
    private final WorkerPool.Task loadBodies;
    private final WorkerPool.Task storeBodies;

    Solver(
            WorldConfig config,
            SolverBodies state,
            Schedule schedule,
            ContactSolver contactSolver,
            JointSolver jointSolver,
            WorkerPool pool) {
        this.state = state;
        this.schedule = schedule;
        this.contactSolver = contactSolver;
        this.jointSolver = jointSolver;
        this.pool = pool;
        gravityX = config.gravityX();
        gravityY = config.gravityY();
        substeps = config.substeps();
        h = config.timestep() / substeps;
        inverseH = substeps / config.timestep();

        // Created once, because creating them for every loop would allocate.
        prepareContacts = (from, to, worker) -> contactSolver.prepare(from, to);
        prepareJoints = (from, to, worker) -> jointSolver.prepare(from, to);
        solveBlocks = (from, to, worker) -> {
            for (int block = from; block < to; block++) {
                solveBlock(block);
            }
        };
        integrateVelocities = (from, to, worker) -> state.integrateVelocities(offset + from, offset + to, h);
        integratePositions = (from, to, worker) -> state.integratePositions(offset + from, offset + to, h);
        warmStartJoints = (from, to, worker) -> jointSolver.warmStart(offset + from, offset + to);
        warmStartContacts = this::warmStartContacts;
        solveJoints = (from, to, worker) -> jointSolver.solve(offset + from, offset + to, push);
        solveContacts = this::solveContacts;
        applyRestitution = (from, to, worker) -> contactSolver.applyRestitution(offset + from, offset + to);
        storeImpulses = (from, to, worker) -> contactSolver.storeImpulses(offset + from, offset + to);
        storeBodies = (from, to, worker) -> state.store(schedule.bodyList, offset + from, offset + to);
        loadBodies =
                (from, to, worker) -> state.load(schedule.bodyList, offset + from, offset + to, gravityX, gravityY);
    }

    void step() {
        schedule.build();
        state.reserve(schedule.bodyEnd);
        jointSolver.begin(h);
        contactSolver.begin(h);
        offset = SolverBodies.STATIC + 1;
        pool.run(loadBodies, schedule.bodyEnd - offset, BODY_BLOCK);
        pool.run(prepareJoints, schedule.jointCount, CONSTRAINT_BLOCK);
        pool.run(prepareContacts, schedule.contactCount, CONSTRAINT_BLOCK);
        pool.run(solveBlocks, schedule.blockCount, 1);
        if (schedule.bodyEnd > schedule.smallBodyEnd()) {
            solveLargeIslands();
        }
    }

    /** Solves a group of small islands. Must do the same as {@link #solveLargeIslands}. */
    private void solveBlock(int block) {
        int firstBody = schedule.blockBodies[block];
        int endBody = schedule.blockBodies[block + 1];
        int firstContact = schedule.blockContacts[block];
        int endContact = schedule.blockContacts[block + 1];
        int firstJoint = schedule.blockJoints[block];
        int endJoint = schedule.blockJoints[block + 1];
        for (int i = 0; i < substeps; i++) {
            state.integrateVelocities(firstBody, endBody, h);
            jointSolver.warmStart(firstJoint, endJoint);
            contactSolver.warmStart(firstContact, endContact);
            // Contacts go last, because bodies that overlap look worse than a joint that gives way a little.
            jointSolver.solve(firstJoint, endJoint, true);
            contactSolver.solve(firstContact, endContact, inverseH, true);
            state.integratePositions(firstBody, endBody, h);
            jointSolver.solve(firstJoint, endJoint, false);
            contactSolver.solve(firstContact, endContact, inverseH, false);
        }
        contactSolver.applyRestitution(firstContact, endContact);
        contactSolver.storeImpulses(firstContact, endContact);
        state.store(schedule.bodyList, firstBody, endBody);
    }

    private void solveLargeIslands() {
        for (int i = 0; i < substeps; i++) {
            forLargeBodies(integrateVelocities);
            forEachColour(schedule.jointColours, warmStartJoints);
            forEachColour(schedule.contactColours, warmStartContacts);
            push = true;
            forEachColour(schedule.jointColours, solveJoints);
            forEachColour(schedule.contactColours, solveContacts);
            forLargeBodies(integratePositions);
            push = false;
            forEachColour(schedule.jointColours, solveJoints);
            forEachColour(schedule.contactColours, solveContacts);
        }
        forEachColour(schedule.contactColours, applyRestitution);
        offset = schedule.contactColours.start(0);
        pool.run(storeImpulses, schedule.contactCount - offset, BODY_BLOCK);
        forLargeBodies(storeBodies);
    }

    private void warmStartContacts(int from, int to, int worker) {
        if (independent) {
            contactSolver.warmStartIndependent(offset + from, offset + to, worker);
        } else {
            contactSolver.warmStart(offset + from, offset + to);
        }
    }

    private void solveContacts(int from, int to, int worker) {
        if (independent) {
            contactSolver.solveIndependent(offset + from, offset + to, worker, inverseH, push);
        } else {
            contactSolver.solve(offset + from, offset + to, inverseH, push);
        }
    }

    private void forLargeBodies(WorkerPool.Task task) {
        offset = schedule.smallBodyEnd();
        pool.run(task, schedule.bodyEnd - offset, BODY_BLOCK);
    }

    private void forEachColour(Colouring colouring, WorkerPool.Task task) {
        independent = true;
        for (int colour = 0; colour < Colouring.OVERFLOW; colour++) {
            offset = colouring.start(colour);
            int count = colouring.end(colour) - offset;
            pool.run(task, count, CONSTRAINT_BLOCK);
        }
        independent = false;
        offset = colouring.start(Colouring.OVERFLOW);
        task.run(0, colouring.end(Colouring.OVERFLOW) - offset, 0);
    }
}
