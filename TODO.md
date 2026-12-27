# TODO

Features deliberately left out of the initial milestones.

- [ ] **Kinematic bodies**: bodies moved by their velocity and unaffected by
      forces or collisions, for example moving platforms. Until then, bodies
      are either static or dynamic.
- [ ] **Collision filtering**: category and mask bits on shapes, to choose
      which shapes collide with each other.
- [ ] **Contact events**: report when two shapes begin and stop touching,
      without allocating in `World.step()`.
