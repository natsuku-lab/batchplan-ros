# Changelog

## [Unreleased]

- **Breaking:** With batchplan 0.19, use `planning.max_samples`, `planning.clearance` and `planning.rng_seed` for search and remove obsolete parameters as listed in the [configuration guide](docs/configuration.md#search-settings).
- The node refits collision models cached by 0.18 or built with different robot collision meshes, and checks joint states used as IK seeds against the robot’s position limits.
