# Part A: Jolt optimisation patch branches (local only)

Base: upstream JoltPhysics master `a307256c94`. Repo `12_jolt_patches\jolt_master`, one worktree per branch under `12_jolt_patches\wt\<branch with / replaced by _>`. Patches under `12_jolt_patches\patches\<branch-dir>`. Nothing pushed, no remote added.

Compile command (all branches; `<w>` = worktree, `<f>` = touched TU, `<scratch>` = a scratch folder):

    C:\LLVM-23.1.5\bin\clang-cl.exe /nologo /O2 /arch:AVX2 /c /EHsc /std:c++17 /I<w> /DJPH_DEBUG_RENDERER /DJPH_OBJECT_STREAM /DJPH_PROFILE_ENABLED <w>\Jolt\<f> /Fo<scratch>\x.obj

Extra compiles with `/Od ... /DJPH_ENABLE_ASSERTS` were also done on every touched TU (all exit 0). `JPH_CROSS_PLATFORM_DETERMINISTIC` was compiled only for the pair-queue branch's PhysicsSystem.cpp (exit 0); none of the other changed code has that guard.

Estimates below are from jolt_master_rerank_and_bundle1.md, not measurements.

## 1. perf/jc1-sortcontacts-keys  (J-C1 stage 1)

- Commit: `e63d48a` "SortContacts: Sort precomputed (key, offset) entries instead of dereferencing constraints"
- Files: `Jolt/Physics/Constraints/ContactConstraintManager.cpp` (+37 -1)
- What it does: `SortContacts` copies `(mSortKey, offset)` of every constraint into a local `Array<SortEntry>` (16 bytes), runs the existing `QuickSort` on those entries and writes the offsets back. The comparator compares the cached key first and only on equal keys falls back to the original full comparison (body IDs), which is kept unchanged as `compare_constraints`. Islands with 64 or fewer contacts use the original path directly (no allocation).
- Bit-exact: the entry comparator returns exactly the same boolean as the old lambda for every pair of constraints (same key compare, same fallback). The same QuickSort template is run with the same comparison results and the same element moves, so the output permutation is identical, even in the degenerate case where the old comparator is not a strict order. The key is read once from the same memory.
- Compile: command above on `Physics\Constraints\ContactConstraintManager.cpp`: OK.
- Equivalence test: `partA_tests\sorttest_keys.cpp` (built by extracting the real function text from the patched source into a mock; compare with the old lambda and with `std::sort`): 6528 cases (n from 0 to 100000, random keys, many full-key ties, many high-word ties, all-equal high word, all-equal keys, sorted, reversed, few distinct; body pointers vs ID order decorrelated). Result: PASS, 0 failures.
- Expected gain: J-C1 sort 1.5-2.8 % CPU (stage 1 is the lower half of that range, about 1.45 % in the original record); larger in wall time because the sort is on the serial path of a big island.
- Benchmark: a scene with one big island (thousands of contacts, e.g. a large box pile / PerformanceTest ragdoll or large stack scenes) single and multi-threaded; compare to master a307256c94, look at `SortContacts` self time and total step time. Results are deterministic so a state/hash comparison should be identical.
- Caveats: allocates a temporary `Array` (heap) per sort of an island above 64 contacts instead of the thread_local buffer of the original record; a temp-allocator or thread_local buffer could be a follow-up if allocation shows up. Not run in a full build or the Jolt UnitTests.

## 2. perf/jc1-sortcontacts-radix  (J-C1 stage 2, stacked on the previous branch)

- Commit: `b4129d1` "SortContacts: Radix sort the upper 32 bits of the sort key and fix up ties" (patch series: 2 patches in `patches\perf_jc1-sortcontacts-radix`)
- Files: `ContactConstraintManager.cpp` (+59 -3 on top of branch 1; +94 -2 vs master)
- What it does: for more than 256 contacts, entries are sorted with a 3-pass (11 bits each) stable LSD radix sort on the upper 32 bits of `mSortKey` (a hash, so uniformly distributed), ping-ponging between `entries` and a `temp` array. Runs of entries that share the same upper 32 bits (rare) are then sorted with the full entry comparator. Up to 256 contacts it keeps the stage 1 quicksort.
- Bit-exact: after the radix pass entries are ordered by the upper word; the fix-up sorts each equal-upper-word run with the full comparator (low key bits, then body IDs). The result is therefore the sorted order under the old comparator. The old comparator is a strict total order over distinct constraints (it asserts on a full tie), so the sorted permutation is unique and identical to master. Caveat: if two distinct constraints ever compared fully equal (assert in master, a 64-bit hash collision on identical body pair), the order of those two would be algorithm dependent, so stage 2 is only guaranteed identical when the order is strict.
- Compile: OK (command above, plus asserts build).
- Equivalence test: `partA_tests\sorttest_radix.cpp`, same harness: 6528 cases, PASS. Mutation check: disabling the fix-up makes the test fail (1482 failures), so the tie cases are really exercised.
- Expected gain: about 2.5 % CPU for the whole J-C1 (stage 2), within the 1.5-2.8 % master-adjusted range; wall gain larger.
- Benchmark: as branch 1; compare radix vs keys vs master. The radix branch uses about 24 KB of stack for histograms.
- Caveats: allocates two heap arrays for islands above 256 contacts; the 256 and 64 thresholds are not tuned.

## 3. perf/jc9-paircache-prefetch  (J-C9)

- Commit: `2aa5480` "ContactConstraintManager: Prefetch the body pair cache bucket when a body pair is queued"
- Files: `Jolt/Core/LockFreeHashMap.h` (+4), `LockFreeHashMap.inl` (+6), `Jolt/Physics/Constraints/ContactConstraintManager.h` (+5), `ContactConstraintManager.cpp` (+12), `Jolt/Physics/PhysicsSystem.cpp` (+3); 30 insertions.
- What it does: adds `LockFreeHashMap::PrefetchBucket(hash)`, `ManifoldCache::PrefetchBodyPair` and `ContactConstraintManager::PrefetchBodyPairFromCache(BodyPair)`. `AddHit` calls the latter when a pair is stored in the queue, so the bucket of the read cache that `GetContactsFromCache` will touch is in cache by the time the pair is processed. The key is built exactly like `GetContactsFromCache` (ordered by body ID); no body access needed. Only the bucket head is prefetched, not the `KeyValue`.
- Result impact: none by construction (a prefetch has no architectural effect; no state read or written other than a pointer computation on the read cache, which is read-only during the narrow phase).
- Compile: OK for PhysicsSystem.cpp and ContactConstraintManager.cpp (also asserts builds).
- Equivalence test: not applicable (cannot change results). A peer should run the existing Jolt UnitTests and PerformanceTest (not built here) and compare simulation state hash/determinism output against master.
- Expected gain: 0.3-0.5 % CPU (low confidence; the table may already sit in L2).
- Benchmark: scenes with many body pairs and a warm contact cache (stacking / piles), compare `LockFreeHashMap::Find` and `GetContactsFromCache` self time vs master a307256c94.
- Caveats: costs a hash computation per queued pair even when `mUseBodyPairContactCache` is false; `PrefetchBodyPairFromCache` requires `mReadCache` to be set (true during stepping).

## 4. perf/jc8-25-37-pairqueue-publish  (J-C8 + J-C25 + J-C37)

- Commit: `dd9098a` "PhysicsSystem: Publish body pairs in batches with a release store and index the pair queue with a mask"
- Files: `Jolt/Physics/PhysicsSystem.cpp`, `PhysicsSystem.h` (+3), `PhysicsUpdateContext.h` (comments); total +38 -13.
- What it does: (J-C8/J-C25) the `MyBodyPairCallback` keeps a local write index; pairs are stored without touching the atomic, and `mWriteIdx` is published with a single release store every 8 pairs (`cBodyPairPublishBatchSize`), when the queue is full (before processing inline), and after `FindCollidingPairs` returns. The full check uses the local index and the consumer-visible `mReadIdx`. (J-C37) `mMaxBodyPairsPerQueue` is rounded down to a power of two (0 stays 0) and both producer and consumer use `& (max - 1)` instead of `% max`.
- Why results are unchanged: the set of pairs passed to `ProcessBodyPair` is the same; only which job processes which pair (and when) changes, which already varies with thread scheduling in master. Contact constraints are sorted afterwards and the cache is looked up by key. There is exactly one writer per queue, so a relaxed load of the own index plus a release store is sufficient; consumers see slots before the index. A pair that is unpublished is always flushed before the producer waits or leaves the batch, and each job drains the queues itself, so no pair is lost. Caveat (not strictly bit-identical in behaviour): per-queue capacity shrinks by up to 2x when `mMaxInFlightBodyPairs / max_concurrency` is not a power of two (default 16384 with 1, 2, 4, 8, 16 or 32 threads is unchanged), which changes when the "queue full, process now" branch fires. Pair counts and results do not change.
- Compile: OK for PhysicsSystem.cpp (plain, asserts, and `JPH_CROSS_PLATFORM_DETERMINISTIC`).
- Equivalence test: `partA_tests\queuetest.cpp`, a multi-threaded model of the queue protocol (master vs new; 1-16 threads, capacities 0, 1, 2, 8, 64, 1024, random batch sizes): every pair processed exactly once in all 1375 runs, PASS. This is a model of the algorithm, not the Jolt code; peers should also run UnitTests and PerformanceTest with determinism/state-hash comparison against master (not built here).
- Expected gain: about 0.3 % CPU for the bundle (J-C8 0.12 %, J-C25 about 0.2 %, J-C37 0.13 %, overlapping).
- Benchmark: broadphase-heavy scenes with several worker threads, compare `JobFindCollisions` / `AddHit` time and total step time against master a307256c94; try several thread counts (including non powers of two, e.g. 6 or 12).
- Caveats: pairs become visible to other jobs up to 7 pairs later (slightly different load balance); the TSAN comment was adjusted but TSAN was not run.

## Summary

| branch | compiles | equivalence test | commit sha |
|---|---|---|---|
| perf/jc1-sortcontacts-keys | Y | Y (permutation equality, 6528 cases) | e63d48a |
| perf/jc1-sortcontacts-radix | Y | Y (permutation equality, 6528 cases + mutation check) | b4129d1 |
| perf/jc9-paircache-prefetch | Y | N/A (prefetch only; peers run UnitTests/PerformanceTest) | 2aa5480 |
| perf/jc8-25-37-pairqueue-publish | Y | Y (threaded protocol model, 1375 runs) | dd9098a |

Nothing was built or linked as a full library, and nothing was timed. All commits have author and committer fiona-gladwin, one-line messages.
