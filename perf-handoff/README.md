# JoltPhysics performance patches: hand-off for benchmarking (fork: MercylinPreethi/JoltPhysics)

Prepared by fiona-gladwin. Baseline: upstream JoltPhysics master `a307256c94` (2026-12-03). Every branch below is ONE commit on top of that baseline (the radix branch is stacked on the sort-keys branch), authored and committed as fiona-gladwin. The branches are pushed to this fork only (not to upstream, no pull request); nothing has been timed. All gain figures are estimates (share of the profile x plausible local speedup), NOT measurements.

## Where things are
- Branches: one per optimisation, in this fork (`perf/*`), each cut from upstream master `a307256c94`. The table below links each one.
- Plain patch files (apply with `git am` on top of `a307256c94`): `perf-handoff/patches/<branch-dir>/*.patch` on the `perf-handoff` branch.
- Per-branch notes (what it does, why it is bit-exact, compile command, equivalence test, how to benchmark): `perf-handoff/notes/partA.md` (sort, pair queue, pair cache), `partB.md` (EPA), `partC.md` (solver memory, quadtree). Test sources: `notes/partA_tests`, `partB_tests`, `partC_tests`.

## Baseline profile these were chosen from (Arrow Lake 245, Game Physics workload, VTune user-mode hotspots, master a307256c94, 32 iterations, 25.3 s CPU)
contact solver 27.8%, ReduceSum/Dot/RSqrt 9.9%, EPA triangle ctor + FindEdge + builder 9.3%, body-pair cache/hash 5.6%, sort (QuickSort/InsertionSort/SortContacts) 4.3%, QuadTree pair finding 3.1%, splitter/island wait 3.0%, inertia/rotation 2.6%.

## Branches (14)
| branch | commit | files | change | est. gain (% of CPU, estimate) | results |
|---|---|---|---|---|---|
| [perf/jc1-sortcontacts-keys](https://github.com/MercylinPreethi/JoltPhysics/tree/perf/jc1-sortcontacts-keys) | e63d48a | ContactConstraintManager.cpp (+37/-1) | SortContacts sorts precomputed (key, offset) entries instead of a lambda with two random loads per compare | 1.5-2.8 (with radix) | bit-exact; 6,528 sort cases match the old comparator |
| [perf/jc1-sortcontacts-radix](https://github.com/MercylinPreethi/JoltPhysics/tree/perf/jc1-sortcontacts-radix) | b4129d1 | same file (+59/-3 on top of keys) | radix on the high 32 key bits for >256 contacts, tie fix-up with the full comparator | included above | identical only because the comparator is a strict total order; uses ~24 KB stack |
| [perf/jc9-paircache-prefetch](https://github.com/MercylinPreethi/JoltPhysics/tree/perf/jc9-paircache-prefetch) | 2aa5480 | LockFreeHashMap.h/.inl, ContactConstraintManager.cpp/.h, PhysicsSystem.cpp (+30) | prefetch the body-pair cache bucket when the pair is queued | 0.3-0.5 | cannot change results |
| [perf/jc8-25-37-pairqueue-publish](https://github.com/MercylinPreethi/JoltPhysics/tree/perf/jc8-25-37-pairqueue-publish) | dd9098a | PhysicsSystem.cpp/.h, PhysicsUpdateContext.h (+38/-13) | local write index, release store every 8 pairs, power-of-two mask | about 0.3 | same pairs processed; queue capacity rounded down to a power of two (default 16384 unchanged for 1/2/4/8/16/32 threads); only a model of the protocol was tested |
| [perf/jc2-epa-triangle-earlyout](https://github.com/MercylinPreethi/JoltPhysics/tree/perf/jc2-epa-triangle-earlyout) | 9498df9 | EPAConvexHullBuilder.h (+16/-7) | skip barycentric work for triangles that will not be queued | 0.6-1.2 | bit-exact (200,000 hull traces and 200,000 full penetration-depth results match) |
| [perf/jc3-epa-no-idiv](https://github.com/MercylinPreethi/JoltPhysics/tree/perf/jc3-epa-no-idiv) | be3d2fd | EPAConvexHullBuilder.h (+9/-3) | integer modulo replaced by conditional subtract | about 0.2 | bit-exact |
| [perf/jc4-epa-heap-cached-keys](https://github.com/MercylinPreethi/JoltPhysics/tree/perf/jc4-epa-heap-cached-keys) | 456d19a | EPAConvexHullBuilder.h (+18/-8) | queue entries hold {key, Triangle*} | 0.2-0.3 | bit-exact (alternative to jc39) |
| [perf/jc39-epa-heap-hole-sift](https://github.com/MercylinPreethi/JoltPhysics/tree/perf/jc39-epa-heap-hole-sift) | 5123fe8 | Core/BinaryHeap.h (+25/-17) | hole-based sift instead of swaps | 0.2-0.3 | bit-exact (50,000 heap sequences with ties) (alternative to jc4) |
| [perf/jc5-epa-batched-dots](https://github.com/MercylinPreethi/JoltPhysics/tree/perf/jc5-epa-batched-dots) | 115aaf6 | EPAConvexHullBuilder.h (+45/-13) | four triangle dots through one transposed reduction (SSE4.1 only, same (x+y)+z order) | 0.5 | bit-exact on the x86-64 path; other configurations fall back to the old code |
| [perf/jc31-epa-triangle-layout](https://github.com/MercylinPreethi/JoltPhysics/tree/perf/jc31-epa-triangle-layout) | afd49f4 | EPAConvexHullBuilder.h, EPAPenetrationDepth.h (+100/-60) | triangle 96 -> 64 bytes (16-bit neighbour indices) | about 0.3 | bit-exact; needs 64-byte aligned builder; not built on non-x86 |
| [perf/js10-mp-pointers-prefetch](https://github.com/MercylinPreethi/JoltPhysics/tree/perf/js10-mp-pointers-prefetch) | 697a0c6 | ContactConstraintManager.cpp/.h (+62/-33) | cache MotionProperties pointers and motion type in the constraint head, prefetch ahead | 0.5-1.0 | cannot change results; constraint head grows 88 -> 104 bytes (mNumContactPoints is now 16-bit); prefetch distances untuned |
| [perf/js17-jm8-inverse-inertia-cache](https://github.com/MercylinPreethi/JoltPhysics/tree/perf/js17-jm8-inverse-inertia-cache) | 7aa3d49 | MotionProperties.cpp/.h/.inl, ContactConstraintManager.cpp, PhysicsSystem.cpp (+42/-6) | compute world inverse inertia once per body per step and cache it | 0.5-0.9 | bitwise identical on 2M random inputs; MotionProperties grows by 144 bytes; setters assert quaternion normalisation earlier |
| [perf/js12-split-address-order](https://github.com/MercylinPreethi/JoltPhysics/tree/perf/js12-split-address-order) | 6620e20 | LargeIslandSplitter.cpp (+10) | order contacts of each parallel split by constraint address | 0.3-0.6 | exact by the no-shared-dynamic-body argument (verified against master's AssignSplit); tested on a model of the splitter only |
| [perf/jc10-quadtree-pairs](https://github.com/MercylinPreethi/JoltPhysics/tree/perf/jc10-quadtree-pairs) | c0d9b46 | FixedSizeFreeList.h, QuadTree.cpp (+53/-20) | test bodies while finding colliding pairs, hoisted page table | 0.3-0.5 | the set of pairs is identical, the ORDER per body can differ (13 of 75,844 random queries); simulation results argued unaffected, not run on the real simulation; listener callback order and pair-buffer overflow drops can change |

Alternatives, not to be combined: jc4 vs jc39. Textual merge conflicts (git merge-tree): jc9 with jc8; jc2 with jc3; jc2 with jc5; jc31 with jc3, jc4 and jc5. All other pairs checked merge cleanly (checked: sort/cache/solver-memory group pairwise, EPA group pairwise); a clean merge does not prove the combination compiles or gives the same results, so build and compare after combining.

## How to benchmark a branch (private build only; do not change the Jetstream repo)
1. Reference build: the Game Physics workload with its Jolt FetchContent pin (`external/cmake/jolt.cmake`) pointing at master `a307256c94`, in a private copy of the tree. This compiled with no source changes. Note master has its own results (new friction model): use master, not the March pin, as the reference and record its own checksum.
2. Variant build: the same tree with the pin replaced by the branch (or `git am` the patch onto `a307256c94`), same compiler and flags (clang-cl, /O2 /arch:AVX2, JPH_PROFILE_ENABLED as in the workload CMake).
3. Time with alternating blocks (A B B A, at least 2 rounds), 60 s cool-down before every block, compare medians. Noise on the Arrow Lake 245 is about 1-2%; a gain below that is a function-level result, not a workload result.
4. Bit-exact branches must produce the same final-state checksum as the reference build. For jc10 also compare the full simulation state and check that no contact is dropped.
5. Run Jolt's own unit tests and PerformanceTest on each branch (not run here).
6. Profile before and after (hotspots) to see which rows moved; the row names to watch are in the baseline list above.

## What is NOT done yet
- Not timed: no number in this file is a measurement.
- Not built into a binary: each branch was only compile-checked (every touched translation unit, plus JPH_CROSS_PLATFORM_DETERMINISTIC and asserts where relevant) and equivalence-tested standalone where possible.
- Not branched yet: the large solver ideas (SoA / AVX2 across constraints, interleaved constraints: est. up to several percent, XL effort), about 40 small bit-exact records, and the result-changing ideas (box SAT bypass, fewer solver steps, converged-constraint skip, cache thresholds, FMA). They are documented in the review files for the team to choose from.
- Not sent upstream: no pull request exists; the branches live only in this fork.
