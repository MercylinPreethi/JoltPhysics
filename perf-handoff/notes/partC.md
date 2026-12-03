# Part C: Jolt optimisation patch branches (local only)

Base: upstream master a307256c94. Repo: `12_jolt_patches\jolt_master`, one worktree per branch under `12_jolt_patches\wt\<branch-dir>`. Nothing was pushed (push URL disabled). Each branch is one commit, author and committer fiona-gladwin, one-line message, cut from a307256c94 (independent, not stacked). Patches: `12_jolt_patches\patches\<branch-dir>\0001-*.patch`.

Compile flags (all branches): `C:\LLVM-23.1.5\bin\clang-cl.exe /nologo /O2 /arch:AVX2 /c /EHsc /std:c++17 /I<worktree> /DJPH_DEBUG_RENDERER /DJPH_OBJECT_STREAM /DJPH_PROFILE_ENABLED <file>.cpp /Fo<scratch>\x.obj` (compile only, no link). Test sources were kept outside the Jolt tree and are copied to `notes\partC_tests\` (files `s12_test.cpp`, `s17_test.cpp`, `c10_test.cpp`).

All expected gains below are the master-adjusted estimates from jolt_master_rerank_and_bundle1.md, i.e. estimates, not measurements. Nothing was timed and no full build or simulation was run.

## Summary

| branch | commit | compiles | equivalence test |
|---|---|---|---|
| perf/js10-mp-pointers-prefetch | 697a0c6 | Y | n/a (cannot change results); layout reasoning only, no runtime run |
| perf/js17-jm8-inverse-inertia-cache | 7aa3d49 | Y | Y (4.0 M random matrices, bitwise) |
| perf/js12-split-address-order | 6620e20 | Y | Y (model of the splitter, bitwise) |
| perf/jc10-quadtree-pairs | c0d9b46 | Y | Y (hit set identical; order differs, see caveats) |

J-C23 is included in the jc10 branch (hoisted page table view). J-C30 is not included: it is an alternative to J-C10's inline leaf handling touching the same lines and is recorded as not additive with it.

---

## 1. perf/js10-mp-pointers-prefetch (J-S10 = J-M17, plus J-S11)

Files: `Jolt/Physics/Constraints/ContactConstraintManager.cpp`, `ContactConstraintManager.h`. Diffstat: 2 files, +62 / -33.

What it does. `ContactConstraintBase` now stores `mMotionProperties1/2` and `mMotionType1/2` (filled in `CreateConstraint` from the body and the template parameters). The warm start, velocity solve and store-impulses loops use these instead of dereferencing `mBody1/mBody2` (the Body line and then the MotionProperties pointer) per constraint. The warm start and solve loops use a new `PrefetchConstraints` helper: first cache line of the constraint 3 ahead, the following three cache lines of the constraint 2 ahead, and the MotionProperties of the constraint 1 ahead (skipped on the first iteration, which instead prefetches the heads of constraints 1 and 2). The position loop is unchanged (it needs the Body anyway). To keep the head at 104 bytes (88 before), `mNumContactPoints` became `uint16` (the cache manifold already uses `uint16`); the two types fit in the remaining padding.

Why bit-exact. Same functions called with the same arguments in the same order: the cached pointers equal `body->GetMotionPropertiesUnchecked()` (set once per body, static bodies give nullptr as before) and the cached types equal the template parameters used to create the constraint (which are `body->GetMotionType()` at dispatch in `ProcessBodyPair`; motion types cannot change during `PhysicsSystem::Update`). `body.IsDynamic()` in the warm start callback is replaced by `mMotionType == Dynamic`, which is the same predicate. Prefetch instructions never change architectural state and never fault (nullptr for a static body is harmless). `mNumContactPoints` is at most `MaxContactPoints` (4), so `uint16` cannot truncate.

Compile check (command above) on: ContactConstraintManager.cpp, LargeIslandSplitter.cpp, PhysicsSystem.cpp, ManifoldBetweenTwoFaces.cpp: all exit 0. No `JPH_CROSS_PLATFORM_DETERMINISTIC` guard in the changed code.

Equivalence test: none can exist for prefetch; the pointer/type caching is covered by the argument above. A peer should run the project's determinism/regression checks and compare the final body state checksum of the Game Physics workload against master a307256c94 (must be identical).

Expected gain: 0.5-1.0 % (J-S10/M17 about 0.8 % plus J-S11 about 0.7 %, combined estimate).

How to benchmark: build master and this branch with the same flags, run the Game Physics workload with identical settings and thread count, interleave runs A/B, compare median time and the output checksum. VTune microarchitecture view: L1/L2 miss counts in `sSolveVelocityConstraint` and `WarmStartVelocityConstraints`.

Caveats. Constraint head grows 88 to 104 bytes (+16), so every constraint is 16 B larger; this may eat part of the gain (the 4-point constraint is roughly 500 B). The prefetch distances (3/2/1) and the +64/+128/+192 lines are taken from the record and are untuned; too many prefetches can cost load-port slots. The second cache line of MotionProperties (`mAllowedDOFs`, `mNumVelocityStepsOverride`) is not prefetched. The store-impulses loop keeps the original distance-1 head prefetch. I did not run the code and did not check `sizeof` at runtime (reasoned: 80 B of fields + 4 handle + 2 + 1 + 1 + 16 B pointers = 104).

---

## 2. perf/js17-jm8-inverse-inertia-cache (J-S17 + J-M8)

Files: `Jolt/Physics/Body/MotionProperties.h/.inl/.cpp`, `Jolt/Physics/Constraints/ContactConstraintManager.cpp`, `Jolt/Physics/PhysicsSystem.cpp`. Diffstat: 5 files, +42 / -6.

What it does. J-M8: `MotionProperties` stores `mInertiaRotationMatrix = Mat44::sRotation(mInertiaRotation)`, refreshed in `SetInverseInertia` and `SetMassProperties`, and `GetInverseInertiaForRotation` multiplies with it instead of rebuilding the matrix on every call (this also helps the position solver, which calls it per constraint per position step). J-S17: `JobApplyGravity` (already visits each dynamic active body once, before collision detection) calls `CacheInverseInertiaInternal(rotation)`, which stores the world space inverse inertia together with the body rotation it was computed for. The four contact-constraint setup sites (cached-manifold path with `rotation1/2`, new-manifold path with `inverse_transform_bodyN.Transposed3x3()`) call `GetInverseInertiaForBodyRotationInternal(body.GetRotation(), matrix)`, which returns the cached matrix if the body rotation has exactly the same bits, otherwise computes as before.

Why bit-exact. (a) J-M8 caches the output of the same pure function on the same input. (b) J-S17: the cache is used only when the four lanes of the quaternion are bitwise equal to the quaternion used to fill it, so the result is `GetInverseInertiaForRotation(sRotation(q))`, which is exactly what the cached-manifold path computes (`rotation1 = Mat44::sRotation(inBody1.GetRotation())`). (c) The new-manifold path passes `sInverseRotationTranslation(q, t).Transposed3x3()`; `sInverseRotationTranslation` is `sRotation(q.Conjugated())` plus a translation. The SSE4.1 `sRotation` is built from products and sums of the quaternion components; conjugating negates x, y, z, and every entry of the conjugate matrix is computed from exactly negated operands, so the transpose equals `sRotation(q)` in all four columns including signed zeros (a+(-b) equals a-b in IEEE). The test confirms this bitwise on 2 M quaternions including axis-aligned ones with +0/-0 components. (d) Staleness: the cache is invalidated (rotation key set to NaN) in `SetInverseInertia`, `SetMassProperties` and `ScaleToMass`, the only writers of the inertia inputs (`mInvInertiaDiagonal`, `mInertiaRotation`, `mAllowedDOFs`). Bodies activated mid-step, or bodies whose rotation changed since the fill, fail the key comparison and fall back to the old computation. Writes happen only in `JobApplyGravity` (one writer per body); readers run in `JobFindCollisions`, which depends on all apply-gravity jobs.

Compile check: ContactConstraintManager.cpp, PhysicsSystem.cpp, MotionProperties.cpp, Body.cpp, BodyManager.cpp, SoftBodyMotionProperties.cpp: exit 0. Also MotionProperties.cpp with `/DJPH_CROSS_PLATFORM_DETERMINISTIC` and ContactConstraintManager.cpp with `/DJPH_ENABLE_ASSERTS`: exit 0.

Equivalence test: `partC_tests/s17_test.cpp`, built with the same flags and also with `/DJPH_CROSS_PLATFORM_DETERMINISTIC`, using Jolt's real `Mat44`/`Quat` code (header only; the MotionProperties logic is reproduced in the test, not linked). For 2,000,000 random inputs each (random unit quaternions with special values, random inertia diagonal and rotation, random DOF mask): old vs new `GetInverseInertiaForRotation` for both argument forms, the conjugate-transpose identity, cache hit, stale-key fallback and invalidated-cache fallback. Result: 0 mismatches in both builds.

Expected gain: 0.5-0.9 %.

How to benchmark: as above. Compare checksums of final body state; also run once with `JPH_ENABLE_ASSERTS` to exercise the new `sRotation` call sites.

Caveats. `MotionProperties` grows by 144 bytes (two `Mat44` plus a `Quat`), in the third cache line; this also affects `SoftBodyMotionProperties`. A dynamic body that never touches anything now pays one inverse-inertia computation per step in `JobApplyGravity` (a loss for free-falling bodies, a win for bodies with several contacts). `SetInverseInertia` and `SetMassProperties` now call `Mat44::sRotation`, which asserts that the quaternion is normalised (previously it asserted at first use). Direct writes to the private inertia members by code outside these three setters would break the cache; I found none in Jolt/. Not run end to end.

---

## 3. perf/js12-split-address-order (J-S12)

Files: `Jolt/Physics/LargeIslandSplitter.cpp`. Diffstat: 1 file, +10.

What it does. After `SplitIsland` scatters the contacts into the splits, the contact range of each parallel split (not the non-parallel split) is sorted ascending with `QuickSort`. The values are byte offsets into the contact constraint buffer (they were converted by `ConstraintIdxToConstraintOffset` and sorted by `SortContacts` before `SplitIsland` runs), so the solver walks each split in memory order.

Why bit-exact (claim re-verified against master). `AssignSplit` gives a contact to the lowest split whose mask bit is free in the masks of every dynamic body of the contact (static and kinematic bodies are not tracked), and sets that bit; `BuildIslandSplits` of the other constraints uses the same masks. So within a parallel split no two items share a dynamic body. The solver (warm start, velocity, position) writes only dynamic bodies, and a contact reads and writes only its two bodies and its own cached manifold, so the result of a split does not depend on the order of its items; this is also what already allows several threads to process batches of the same split concurrently. The non-parallel split (and splits merged into it below `cSplitCombineTreshold`) keeps the original order. The assignment itself runs before the sort and is unchanged. The claim holds in master; I found no counter-example. Between splits the order is unchanged.

Compile check: LargeIslandSplitter.cpp, with and without `/DJPH_CROSS_PLATFORM_DETERMINISTIC`: exit 0.

Equivalence test: `partC_tests/s12_test.cpp` (model of the greedy mask assignment, scatter, remap and per-split sort, with a non-commutative float solve over 6-DOF body states and static bodies shared between constraints). 300 random islands (about 449 k parallel-split contacts, 56 k in the non-parallel split): the contacts of every parallel split are body-disjoint, and the final body states after 6 iterations are bit-identical with and without the sort. 0 failures. This tests the argument, not the real solver.

Expected gain: 0.3-0.6 %.

How to benchmark: Game Physics workload (needs large islands to be exercised, i.e. the splitter active), A/B against master, compare checksum.

Caveats. Cost is one sort of a few thousand `uint32` per large island per step. The gain depends on the constraint buffer being far larger than L2 and on the hash-sorted order being memory-random; both are untested. Joint constraints in the splits are not reordered.

---

## 4. perf/jc10-quadtree-pairs (J-C10 + J-C23)

Files: `Jolt/Physics/Collision/BroadPhase/QuadTree.cpp`, `Jolt/Core/FixedSizeFreeList.h`. Diffstat: 2 files, +53 / -20.

What it does. J-C23: `FixedSizeFreeList` gets a small `View` (page table pointer, shift, mask) so that `FindCollidingPairs` reads those three values once instead of after every store to the node stack (which may alias them). J-C10 (re-cut onto the `LoadChildBounds` form): after the overlap test and `sSort4True`, the overlapping child ids are stored to a local array; body children are checked immediately (a lambda holds the body check, also used for a body root) and only node children are pushed on the stack. J-C30 was not added (alternative to the same lines, not additive).

Why bit-exact. The set of (body1, body2) hits is unchanged (same tests per pair, same bounds, nothing skipped or added); only the order in which `AddHit` is called for one body1 changes. The final solve order does not depend on discovery order: constraints are sorted by `SortContacts` (strict total order on sort key, then body ids), and pair discovery order across threads already varies from run to run in master (pairs are queued by concurrent jobs), which Jolt's determinism guarantee already has to tolerate. The page-table view is read-only state fixed at `Init`; the per-page pointers are still loaded on each access.

Compile check: QuadTree.cpp, BroadPhaseQuadTree.cpp, PhysicsSystem.cpp, JobSystemThreadPool.cpp, JobSystemSingleThreaded.cpp, ContactConstraintManager.cpp: exit 0. QuadTree.cpp also with `/DJPH_ENABLE_ASSERTS` and with `/DJPH_CROSS_PLATFORM_DETERMINISTIC`: exit 0.

Equivalence test: `partC_tests/c10_test.cpp` (model of old and new traversal using Jolt's real `AABox4VsBox`, `UVec4::sSort4True`, `CountTrues`, on random 4-ary trees with invalid children, bodies and nodes mixed, and a single-body tree). 75,844 queries, 29,470 hits: hit multisets identical in all queries. The hit order differs in 13 of the queries (as expected; the test reports it). Order does matter for contact listener callback order seen by users and for which pairs are dropped if the pair buffer overflows; it does not matter for simulation results per the argument above, which is an argument, not a run of the full simulation.

Expected gain: 0.3-0.5 %.

How to benchmark: Game Physics workload A/B against master, compare checksum (should be identical) and the broadphase `FindCollidingPairs` time.

Caveats. The listener-callback order and overflow behaviour change (see above). The compiler may already have kept the allocator members in registers in some builds, in which case the view gains nothing and the benefit comes only from the leaf handling. The stack growth path is kept as before (conservative check before pushing). Not run end to end.

---

## General notes

- No full build, link or timing was done. "Compiles" means the listed translation units compile with the given flags.
- The line numbers in the source-review records referred to the old pin; all hunks were re-located in master.
- Master's friction model, register-held velocities and cached tangents did not interfere with any of the four changes.
