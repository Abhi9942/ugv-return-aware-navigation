# Return-Aware UGV Navigation

**Planning the journey out with a path home in mind.**

A research project on round-trip planning and evidence-aware verification for unmanned ground vehicles navigating partially observed, direction-sensitive terrain under visibility and battery constraints.

## Approach

The two-layer planner considers the outbound and return legs together. **Return Guard** checks before each step that a return remains feasible under perfect sensing. **Shared Check** selects unsensed cells to validate or reject candidate trips, reducing redundant map checks. A margin is evaluated to account for height noise.

## Results at a glance

In 200 simulated terrains with limited visibility and battery, the reported return-home rates were:

| Method | Returned home |
| :--- | ---: |
| Go-and-return | 79.0% |
| Replanned battery reserve | 94.0% |
| Both round-trip methods | 100.0% |

With 10 mm height noise, adding a margin raised the round-trip planner's return rate from 75.5% to 99.0%, and Return Guard's from 76.0% to 100.0%.

On 900 tasks derived from one real indoor LiDAR scan, geometry-dependent shared checking reduced average map checks for unsuccessful trips from 25.96 to 10.39. With randomized tie-breaking, the corresponding figures were 18.84 and 10.32.

## Scope and status

The driving evaluations above are simulations. The LiDAR-based tasks use a real indoor scan, not field-driving trials. These results summarize the research and do not imply that this repository currently reproduces them.

This repository currently contains the project overview. Implementation and demonstration material have not yet been added.
