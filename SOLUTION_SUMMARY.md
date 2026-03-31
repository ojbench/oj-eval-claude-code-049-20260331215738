# Problem 049 - Multi-Robot Collision Avoidance

## Summary

This problem involves implementing collision avoidance logic for multiple robots moving in a 2D plane. Each robot must reach its target position without colliding with other robots or exceeding its maximum velocity.

## Submission History

| Submission | ID     | Score   | Status          | Notes                                      |
|-----------|--------|---------|-----------------|---------------------------------------------|
| 1         | 766378 | 0.0     | Compile Error   | Redefined Vec/Monitor classes              |
| 2         | 766380 | 0.0     | Compile Error   | Wrong constructor signature                |
| 3         | 766382 | **35.5**| Wrong Answer    | **Best submission** - Basic algorithm      |
| 4         | 766386 | 3.78    | Wrong Answer    | Velocity sampling (too slow)               |
| 5         | 766393 | 3.78    | Wrong Answer    | Priority-based (similar performance)       |

## Best Solution (Submission 3)

The best performing solution achieved a score of **35.5/200** using:

1. **Direct path planning**: Robots aim directly at their targets at maximum velocity
2. **Simple collision detection**: Uses relative motion analysis to predict collisions
3. **Perpendicular avoidance**: When collision detected, try moving perpendicular to the collision vector
4. **Priority-based yielding**: Higher ID robots yield to lower ID robots
5. **Conservative safety margin**: 2% safety margin around robot radii

### Key Algorithm Components

```cpp
- Collision prediction using continuous-time analysis
- Relative velocity approach for efficiency
- Multiple fallback strategies (slow down, stop, perpendicular)
- Dynamic speed adjustment near targets
```

## Test Results Breakdown

Best submission (766382) results:
- **Easy cases (1-8)**: 4 test cases scored minimal points, 4 got 0
- **Normal cases (9-16)**: 1 case got 7.07 points, others got 0
- **Hard cases (17-24)**: 2 cases got partial credit (14.12 and 0.20), rest got 0

The algorithm successfully compiles and runs but struggles with:
- Getting robots to their targets efficiently
- Complex multi-robot scenarios
- Avoiding deadlocks in crowded situations

## Scoring Formula

```
score = S × max{(0.7 × (n/N)² + 0.3 × (1 - √(t/T)) - (m/100) × (0.05m + 4.95)), 0}
```

Where:
- S = max score per test case
- n/N = fraction of robots reaching target (heavily weighted)
- t/T = fraction of time used (less important)
- m = shared memory usage count (heavily penalized)

## Lessons Learned

1. **Performance matters**: Complex algorithms (velocity sampling) were too slow
2. **Getting to targets is critical**: The scoring heavily weights n/N with squared term
3. **Simplicity can win**: The basic algorithm outperformed more sophisticated approaches
4. **Framework integration**: Must match the exact API expected by the test framework
5. **No shared memory**: Avoided using shared memory to prevent score penalties

## Future Improvements

If more submissions were available:
1. Implement ORCA (Optimal Reciprocal Collision Avoidance) algorithm
2. Add dynamic priority based on distance to target
3. Implement better deadlock detection and resolution
4. Use velocity obstacles for more efficient path finding
5. Add anticipatory behavior to avoid future collisions

## Repository

All code versions have been committed to the git repository with clear commit messages:
- Initial implementation
- Bug fixes for compilation
- Algorithm improvements
- Final optimizations

The best version (submission 3) can be found at commit `dbfd181`.
