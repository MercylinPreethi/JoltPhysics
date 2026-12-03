# Part B: EPA patch branches (J-C2, J-C3, J-C4, J-C39, J-C5, J-C31)

Base: upstream JoltPhysics master `a307256c94` (2026-12-03). Repo: `12_jolt_patches\jolt_master`, one worktree per branch under `12_jolt_patches\wt\<branch-dir>`. Nothing was pushed, no remote was added.
Every branch is one commit on top of `a307256c94`, author and committer `fiona-gladwin <fionagladwin@multicorewareinc.com>`, one-line message, no body. Patches: `12_jolt_patches\patches\<branch-dir>\0001-*.patch`.

All numbers in "expected gain" are estimates copied from `jolt_master_rerank_and_bundle1.md` / the candidate records, not measurements. The EPA group estimate is 1.0-2.0 % together (not additive).

## Summary

| branch | commit | compiles | equivalence test | files changed |
|---|---|---|---|---|
| perf/jc2-epa-triangle-earlyout | 9498df9 | Y | Y (200000 hull + 200000 EPA cases) | EPAConvexHullBuilder.h |
| perf/jc3-epa-no-idiv | be3d2fd | Y | Y | EPAConvexHullBuilder.h |
| perf/jc4-epa-heap-cached-keys | 456d19a | Y | Y | EPAConvexHullBuilder.h |
| perf/jc39-epa-heap-hole-sift | 5123fe8 | Y | Y | Core/BinaryHeap.h |
| perf/jc5-epa-batched-dots | 115aaf6 | Y | Y | EPAConvexHullBuilder.h |
| perf/jc31-epa-triangle-layout | afd49f4 | Y | Y | EPAConvexHullBuilder.h, EPAPenetrationDepth.h |

All six are independent branches cut from master. No branch was left out.

### Interactions (checked with `git merge-tree` between every pair)

- J-C4 and J-C39 are alternatives for the same heap (they merge textually without conflict, but pick one for a benchmark; J-C4 changes the element to 16 bytes, J-C39 keeps pointers and removes the swaps).
- J-C2 + J-C3 conflict textually (both touch the `CreateTriangle(...)` line in `AddPoint`); a manual merge is a one-line change.
- J-C2 + J-C5 conflict textually (both touch the Triangle constructor). J-C5 was cut from master, not from J-C2. Semantic note for a combined build: J-C5 computes the four `y0`/`y1` dots eagerly in its second batch, before the point where J-C2 returns early, so combined the J-C2 saving on those dots is lost unless the second batch is split. The combined gain therefore needs measuring, the 0.9 % combined figure is an estimate.
- J-C31 conflicts textually with J-C3, J-C4 and J-C5 (it rewrites `AddPoint`/FindEdge neighbour access, the queue type is untouched but `FindFacingTriangle` is, and the constructor `mNormal`/`mCentroid` handling). It merges cleanly with J-C2 and J-C39 textually (not compiled in combination).
- J-C3, J-C4, J-C5 and J-C39 merge pairwise cleanly in every combination checked.

## Common facts

Compile-check command (run for each branch, per translation unit; `<wt>` is the worktree, `<scratch>` a scratch folder):

```
C:\LLVM-23.1.5\bin\clang-cl.exe /nologo /O2 /arch:AVX2 /c /EHsc /std:c++17 /I<wt> /DJPH_DEBUG_RENDERER /DJPH_OBJECT_STREAM /DJPH_PROFILE_ENABLED <wt>\<TU> /Fo<scratch>\x.obj
```

TUs that include the EPA headers: `Jolt\Physics\Collision\Shape\ConvexShape.cpp`, `Jolt\Physics\Collision\CollideConvexVsTriangles.cpp`, `Jolt\Physics\Collision\CastConvexVsTriangles.cpp` (compiled for every branch, all exit code 0, no diagnostics). `Core\BinaryHeap.h` is also used by `Jolt\Physics\SoftBody\SoftBodySharedSettings.cpp`, which was additionally compiled for J-C39 (exit 0). Script: `partB_tests\compile_check.ps1`.
J-C31 was additionally compiled with `/DJPH_EPA_CONVEX_BUILDER_VALIDATE /DJPH_ENABLE_ASSERTS` and with `/DJPH_EPA_CONVEX_BUILDER_DRAW` (ConvexShape.cpp, exit 0) because it touches the debug-only code.

Equivalence test: `partB_tests\epa_equiv_test.cpp` (standalone, not in the Jolt tree), driven by `partB_tests\build_and_run.ps1`. It compares master against the branch side by side in one executable:
- The master headers `EPAConvexHullBuilder.h`, `EPAPenetrationDepth.h`, `BinaryHeap.h` are copied from `a307256c94` with the class/function names suffixed `Old` (done with a text replace, the copies are not part of the Jolt tree, `old\Jolt\...`), the new code comes from the worktree via `/I<wt>`. Built with `/O2 /arch:AVX2 /EHsc /std:c++17 /DJPH_DEBUG_RENDERER /DJPH_OBJECT_STREAM` (without `JPH_PROFILE_ENABLED` so that no Jolt library is needed to link). The constructor stays in the `JPH_PRECISE_MATH_ON` region because the headers are used as is.
- Test 1 (hull level): random point clouds (random in cube, lattice {-1,0,1}^3 subsets, box corners including cubes, sphere shell, sparse lattice {-2..2}^3, axis points, half-integer lattice; half of the non-lattice cases are shifted so the origin can be outside). Both builders get identical `Initialize` / `FindFacingTriangle` / `AddPoint` / `PopClosest` / `FreeTriangle` call sequences (an EPA-like main loop with a shrinking `closest_dist_sq` cut-off). Every created triangle is traced: vertex indices, `mClosestLenSq`, normal and centroid bit patterns, `mInQueue`, and for queued triangles also `mClosestPointInterior` and (if interior) `mLambda[2]`, `mLambdaRelativeTo0`; plus every popped triangle, the queue front after every pop, FindFacingTriangle distances and AddPoint results. Traces must be bit identical.
- Test 2 (full EPA): `GetPenetrationDepth` (GJK then EPA) on random pairs of point-cloud shapes with random or lattice offsets, various tolerances; `return value`, `ioV`, `outPointA`, `outPointB` compared by bit pattern.
- Test 3 (heap): old versus new `BinaryHeapPush/Pop` on `{key, id}` elements with 1-10 distinct keys (many equal keys), both `<` and `<=` predicates, whole array compared after every operation.
- Sensitivity check: four deliberately broken variants (J-C2 cut-off scaled by 0.9; J-C39 child comparison inverted; J-C5 sum order changed to x+(y+z); J-C4 `>` changed to `>=`) were run and all were detected (hundreds to thousands of mismatching cases each), so the test is able to see tie-order and last-bit differences.
- Result per branch, final run (`epa_equiv_test.exe 200000 200000 50000`): hull-level 200000 / 200000 identical (127,011,578 trace words; 8,845,592 triangles created of which 5,220,462 queued, i.e. about 41 % never queued; 265,503 pops, 40,527 of which had a key bit-identical to the previous pop, i.e. equal-key cases are exercised; 67,118 main-loop AddPoint iterations), full EPA 200000 / 200000 identical (186,774 returned colliding, 186,965 went through the EPA stage), heap 50000 / 50000 sequences identical (10,004,228 operations compared). Same numbers for all six branches (identical inputs). A baseline run of master against its own renamed copy passes too (harness sanity).
- The heap test only has meaning for J-C39 (the other branches use the unchanged `BinaryHeap.h`); the queue ordering of J-C4 is covered by test 1/2 (pop order and equal keys).
- The tests run on x86-64 with `/arch:AVX2` only (SSE4.1 code path). No NEON/other ISA was built.

How a peer benchmarks any of these: build master `a307256c94` and the branch with the same toolchain and flags as the Game Physics workload runs, run the Game Physics workload several times alternating master / branch (A/B), compare total step time and, if a profiler is available, the rows `EPAConvexHullBuilder::Triangle::Triangle`, `AddPoint`, `FindEdge`, `BinaryHeapPush/Pop`, `sTriangleSorter`. The gains are small (0.2-0.7 % each by estimate) so a single run will not resolve them; use many repetitions. Also check that simulation output (e.g. the workload's checksum / final body positions) is bit identical to master; it must be.

---

## perf/jc2-epa-triangle-earlyout (J-C2)

- Commit 9498df9, `EPA: Skip barycentric calculation for triangles that will not be queued`
- Files: `Jolt/Geometry/EPAConvexHullBuilder.h`, 1 file, 16 insertions, 7 deletions.
- What it does: `Triangle`'s constructor, `TriangleFactory::CreateTriangle` and `EPAConvexHullBuilder::CreateTriangle` get an extra parameter `inClosestDistSq` (default `FLT_MAX`). `AddPoint` passes the cut-off it uses for the queue test. In both branches of the constructor, right after `mClosestLenSq` is computed (master lines 758 and 806), the constructor returns when `mClosestLenSq >= inClosestDistSq && mClosestLenSq >= 0.0f`, skipping the determinant, the 2 dots, 2 `DifferenceOfProducts`-divisions and the interior test.
- Why bit-exact: `AddPoint` queues a triangle iff `(mClosestPointInterior && mClosestLenSq < cut-off) || mClosestLenSq < 0`. For the early-out condition (`lenSq >= cut-off`, `lenSq >= 0`) that expression is false whatever `mClosestPointInterior` is, so queue membership is unchanged. `mClosestLenSq`, `mNormal`, `mCentroid` are computed before the return, identical. The skipped fields (`mLambda`, `mLambdaRelativeTo0`, `mClosestPointInterior`) are read only for queued triangles: `mClosestPointInterior` only in the queue test, `mLambda`/`mLambdaRelativeTo0` only in `EPAPenetrationDepth.h` for `last`, which is always a popped queue triangle (grep over `Jolt`, `UnitTests`; no other reader). NaN compares false and takes the original path. Edge case: triangles from `Initialize` use the default cut-off `FLT_MAX` and are queued unconditionally; they could be skipped only when `lenSq >= FLT_MAX` (overflow), and such a triangle can never become `last` because the main loop breaks on `mClosestLenSq >= closest_dist_sq (= FLT_MAX)` before `last` is assigned. `mClosestPointInterior` stays at its default `false` in a skipped triangle (the same value it would have for a non-interior one). The constructor remains inside the `JPH_PRECISE_MATH_ON` region.
- Compile check: command above, 3 TUs, all exit 0.
- Equivalence test: 200000 / 200000 hull cases and 200000 / 200000 EPA cases identical (see common section); sensitivity variant detected.
- Expected gain (estimate): 0.7 % alone (master ctor is a little dearer than the pin); combined with J-C5 about 0.9 %.
- Benchmark: as above. A counter of skipped triangles in a Game Physics run would tell the actual skip fraction (the test corpus has about 41 % of created triangles not queued, the workload may differ).
- Caveats: any future reader of `mLambda` / `mClosestPointInterior` of a non-queued triangle would see unset data. Not measured. Does not touch the numerics of master's ctor.

## perf/jc3-epa-no-idiv (J-C3)

- Commit be3d2fd, `EPA: Remove integer modulo from AddPoint and FindEdge`
- Files: `Jolt/Geometry/EPAConvexHullBuilder.h`, 9 insertions, 3 deletions.
- What it does: `(i + 1) % num_edges` in the two loops of `AddPoint` (master lines 331, 346) becomes `i + 1 < num_edges? i + 1 : 0`, and `(mEdge + mIter) % 3` in `FindEdge` (master line 504) becomes a conditional subtract of 3. `GetNextEdge` (`% 3`) is left alone: it is only used in asserts / validation code.
- Why bit-exact: pure index arithmetic. `0 <= i < num_edges` so `i + 1 < num_edges? i + 1 : 0 == (i + 1) % num_edges`. In `FindEdge`'s else branch `mIter` is 0..2 (a value >= 3 takes the other branch) and `mEdge` is 0..2 (it is 0 or an edge index from a link), so the sum is in 0..4 and a single subtract of 3 equals `% 3`.
- Compile check: 3 TUs, exit 0.
- Equivalence test: 200000 + 200000 cases identical.
- Expected gain (estimate): about 0.2 %.
- Benchmark: as above.
- Caveats: none known; tiny gain, may be below noise.

## perf/jc4-epa-heap-cached-keys (J-C4)

- Commit 456d19a, `EPA: Cache the sort key in the triangle queue entries`
- Files: `Jolt/Geometry/EPAConvexHullBuilder.h`, 18 insertions, 8 deletions.
- What it does: the `TriangleQueue` stores `QueueEntry { float mClosestLenSq; Triangle *mTriangle; }` (16 bytes) instead of `Triangle *`. `sTriangleSorter` compares the cached keys, so a heap comparison no longer dereferences two triangles. `push_back` copies `mClosestLenSq` into the entry, `PeekClosest`/`PopClosest` return `.mTriangle`, `FindFacingTriangle` iterates the entries. The heap algorithm (`BinaryHeap.h`) is untouched.
- Why bit-exact: `mClosestLenSq` is written only in the Triangle constructor and never modified afterwards (grep), and a triangle is queued after construction, so the cached key equals the live key at every comparison. The comparison (`>`) and the heap routines are the same, so the sequence of comparisons and swaps, the resulting array permutation and tie behaviour are the same. `FindFacingTriangle` visits entries in the same array order.
- Compile check: 3 TUs, exit 0.
- Equivalence test: 200000 + 200000 identical, equal keys exercised (40,527 equal consecutive pops); sensitivity variant (`>=`) detected.
- Expected gain (estimate): about 0.17 %.
- Benchmark: as above. Alternative to J-C39, do not benchmark both stacked as one number.
- Caveats: queue array doubles to 4 KB per builder on the stack; moving a 16-byte entry instead of 8 in each swap partly offsets the saved loads. Gain uncertain.

## perf/jc39-epa-heap-hole-sift (J-C39)

- Commit 5123fe8, `BinaryHeap: Use hole based sifting instead of swapping`
- Files: `Jolt/Core/BinaryHeap.h`, 25 insertions, 17 deletions.
- What it does: `BinaryHeapPush` keeps the new element in a local and moves parents down into the hole; `BinaryHeapPop` saves the last element, moves the root to the end, and sifts the saved element down by moving the larger child up, writing the element once at the end. One store per level instead of a swap.
- Why bit-exact: in the swap version the element being sifted is always the one that gets swapped, so every predicate call compares it (by value) with a parent/child. The hole version calls the predicate with the same values in the same order (first child versus the sifted element, second child versus the larger of the sifted element and first child) and produces the same final arrangement, including the popped root at `inEnd - 1`. Tie behaviour is unchanged because the decision is `pred(...)` with identical arguments. Also affects the other user of this header (soft body `to_visit`, same semantics).
- Compile check: ConvexShape.cpp, CollideConvexVsTriangles.cpp, CastConvexVsTriangles.cpp and SoftBodySharedSettings.cpp, all exit 0.
- Equivalence test: heap-level 50000 / 50000 sequences identical with 10,004,228 operations compared after every operation (many equal keys, `<` and `<=` predicates), plus the hull and EPA tests (200000 each) identical; sensitivity variant detected.
- Expected gain (estimate): about 0.16 %.
- Benchmark: as above; alternative to J-C4.
- Caveats: requires `elem_t` to be move constructible/assignable (true for all current users). `UnitTests\Core\BinaryHeapTest.cpp` was not built or run (no unit test build was done); the standalone heap test above stands in for it, a peer may run the Jolt unit tests.

## perf/jc5-epa-batched-dots (J-C5)

- Commit 115aaf6, `EPA: Calculate the dot products of the triangle constructor in batches`
- Files: `Jolt/Geometry/EPAConvexHullBuilder.h`, 45 insertions, 13 deletions.
- What it does: adds `Triangle::sDot4`, which computes four `Vec3` dot products with one transposed reduction (4 multiplies, 4 unpack/shuffles for the transpose, 2 adds). The constructor uses it twice: batch 1 `[y20.y20, y21.y21, y10.y10, y10.y20]` before the shortest-edge test (in branch B the 4th lane is unused and `y10.y21` is computed with a scalar `Dot`), batch 2 `[n.n, c.n, y0.y10, y0.y20]` (branch B: `y1.y10`, `y1.y21`) after the normal is known. It is guarded by `JPH_USE_SSE4_1 && !JPH_CROSS_PLATFORM_DETERMINISTIC`; every other configuration falls back to four `Vec3::Dot` calls.
- Why bit-exact: master's SSE4.1 `Vec3::Dot` is `(a*b).ReduceSum()`, which on the non-deterministic path is `(x + y) + z` of the component products (lane 0 of `[x+y, ..] + [z, ..]`, W is ignored). `sDot4` forms the same four component products with `_mm_mul_ps` and sums `(x + y) + z` per lane, same association, no FMA (separate intrinsics, inside `JPH_PRECISE_MATH_ON`). Multiplication is commutative so operand order does not matter. With `JPH_CROSS_PLATFORM_DETERMINISTIC` master computes `(x + y) + (z + 0)`, which differs in the sign of a zero in rare cases, so the batched path is disabled there. The second-batch dots are evaluated before the `normal_len_sq > cMinTriangleArea` and `determinant > 0` checks (they have no side effects, results are only used inside those checks).
- Compile check: 3 TUs, exit 0.
- Equivalence test: 200000 + 200000 identical; sensitivity variant (different sum order) detected.
- Expected gain (estimate): 0.55 % alone, about 0.9 % together with J-C2 (not additive).
- Benchmark: as above.
- Caveats: the out-of-order core may already overlap the independent dots, so the real gain may be smaller; the lane extraction (`GetX()...GetW()`) costs shuffles. Speculative evaluation of the batch-2 dots for degenerate triangles is wasted work. See the interaction note with J-C2 above.

## perf/jc31-epa-triangle-layout (J-C31)

- Commit afd49f4, `EPA: Shrink the triangle to one cache line using 16 bit neighbour indices`
- Files: `Jolt/Geometry/EPAConvexHullBuilder.h`, `Jolt/Geometry/EPAPenetrationDepth.h`; 2 files, 100 insertions, 60 deletions.
- What it does: `Edge` becomes `{ uint16 mNeighbourTriangle; uint8 mNeighbourEdge; uint8 mStartIdx; }` (4 bytes, neighbour is an index into the `TriangleFactory` block array, `cNoNeighbour = 0xffff` for none). `mNormal` and `mCentroid` become `Float3` (stored with `StoreFloat3`, read with `GetNormal()` / `GetCentroid()` using the `Vec3(const Float3 &)` constructor, which also keeps W equal to Z). The `Triangle` is `alignas(JPH_CACHE_LINE_SIZE)` and `static_assert`s to exactly 64 bytes (it was 96). The factory gets `GetTriangle(index)` / `GetIndex(ptr)`; `sLinkTriangle` became the non-static `LinkTriangle` because it needs the factory; `UnlinkTriangle`, `FindEdge`, `AddPoint` linking and the debug-only validate/draw code use the indices. `EPAPenetrationDepth.h` uses the accessors (the debug trace uses the `Float3` members directly).
- Why bit-exact: only the storage of already computed floats changes. The normal and centroid are computed by the same Vec3 expressions and stored/reloaded float for float (x, y, z are exact; W is not used by any of the operations applied to them). Neighbour links, free list, queue and heap are untouched, so triangle allocation order, removal order and queue ties are the same (queue order depends on keys only). Vertex indices fit in 8 bits (`cMaxPoints = 128`, `static_assert`), triangle indices fit in 16 bits (`cMaxTriangles = 256`, `static_assert`). `EPAPenetrationDepth` uses the normal/centroid loaded once into locals, same values.
- Compile check: 3 TUs exit 0; ConvexShape.cpp also with `/DJPH_EPA_CONVEX_BUILDER_VALIDATE /DJPH_ENABLE_ASSERTS` (exit 0) and with `/DJPH_EPA_CONVEX_BUILDER_DRAW` (exit 0).
- Equivalence test: 200000 + 200000 identical (the test accesses the triangle through `GetNormal()` when it exists). In addition a run of 20000 + 20000 + 5000 cases was done with `/DJPH_EPA_CONVEX_BUILDER_VALIDATE /DJPH_ENABLE_ASSERTS`: the neighbour-link validation after every `AddPoint` (and all other asserts, including the old/new neighbour asserts in link/unlink) triggered 0 times and the results were identical. A baseline run with these defines on unmodified master also gave 0 asserts.
- Expected gain (estimate): about 0.3 % (record bound 0.4 %).
- Benchmark: as above. This is the most invasive patch; if the gain does not show in the profiler row for `FindEdge`, drop it.
- Caveats: needs a 64-byte aligned `EPAConvexHullBuilder` on the stack (over-aligned stack object; fine with clang/MSVC/gcc, not checked on other platforms). `GetNormal()` builds a Vec3 from three scalar loads rather than one 16-byte load (slightly more instructions per use, deliberately safe with respect to the W lane). Does not compile-merge with J-C3/J-C4/J-C5 without manual resolution. Not built on non-x86 targets. Not measured.

---

## Things that could not be verified

- No timing was done anywhere (compile and equivalence only), all gains are estimates.
- Only the x86-64 SSE4.1/AVX2 path was compiled and tested; the NEON/scalar fallbacks (e.g. the `#else` of `sDot4`) were not compiled.
- The Jolt unit tests (`UnitTests`) and the Samples were not built or run; the standalone test replaces them. A peer should run the unit tests (`EPATests`, `BinaryHeapTest`, `CollideShapeTests`) on each branch.
- Combined builds (several branches stacked) were not compiled; only textual conflicts were checked with `git merge-tree`.
- The random-shape test uses point-cloud shapes without convex radius (radius 0) and `GetPenetrationDepth` directly, not full `CollideShape` runs on box/hull/mesh shapes.
