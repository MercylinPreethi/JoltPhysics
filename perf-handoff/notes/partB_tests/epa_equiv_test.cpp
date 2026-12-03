// Equivalence test: master EPA (copied and renamed to *Old) versus the code in the worktree (-I<worktree>), bit exact comparison.
#include <Jolt/Jolt.h>
#include <Jolt/Geometry/EPAPenetrationDepth.h>
#include <Jolt/Geometry/EPAPenetrationDepthOld.h>
#include <Jolt/Core/BinaryHeapOld.h>
#include <vector>
#include <cstdio>
#include <cstring>
#include <cstdint>
#include <cstdlib>

JPH_SUPPRESS_WARNINGS
using namespace JPH;

#ifdef JPH_ENABLE_ASSERTS
static int gAsserts = 0;
static bool TestAssertFailed(const char *inExpression, const char *inMessage, const char *inFile, uint inLine)
{
	if (++gAsserts <= 5) printf("ASSERT: %s (%s:%u)\n", inExpression, inFile, inLine);
	return false;
}
AssertFailedFunction JPH::AssertFailed = TestAssertFailed;
#endif
using std::vector;

// Triangle accessors: the worktree may either have Vec3 members or GetNormal / GetCentroid accessors
template <class T> static auto NormalOf(const T *t, int) -> decltype(t->GetNormal()) { return t->GetNormal(); }
template <class T> static Vec3 NormalOf(const T *t, long) { return t->mNormal; }
template <class T> static auto CentroidOf(const T *t, int) -> decltype(t->GetCentroid()) { return t->GetCentroid(); }
template <class T> static Vec3 CentroidOf(const T *t, long) { return t->mCentroid; }
#define T_NORMAL(t)		NormalOf(t, 0)
#define T_CENTROID(t)	CentroidOf(t, 0)

struct Rng
{
	uint64_t s;
	explicit Rng(uint64_t inSeed) : s(inSeed * 0x9E3779B97F4A7C15ull + 0x1234567ull) { for (int i = 0; i < 4; ++i) Next(); }
	uint32_t Next() { s ^= s >> 12; s ^= s << 25; s ^= s >> 27; return uint32_t((s * 0x2545F4914F6CDD1Dull) >> 32); }
	float F() { return float(Next() >> 8) * (1.0f / 16777216.0f); }
	float R(float a, float b) { return a + (b - a) * F(); }
	int I(int n) { return int(Next() % uint32_t(n)); }
};

static uint32_t Bits(float f) { uint32_t u; memcpy(&u, &f, 4); return u; }

static void Shuffle(Rng &r, vector<Vec3> &v) { for (int i = int(v.size()) - 1; i > 0; --i) std::swap(v[i], v[r.I(i + 1)]); }

// Generate a point cloud (Minkowski-difference-like convex set). Lattice / box types are tie heavy.
static bool gIntegerType;
static void GenCloud(Rng &r, int type, vector<Vec3> &out)
{
	out.clear();
	gIntegerType = false;
	switch (type)
	{
	case 0: // random in cube
		for (int i = 0, n = 4 + r.I(24); i < n; ++i) out.push_back(Vec3(r.R(-1, 1), r.R(-1, 1), r.R(-1, 1)));
		break;
	case 1: // lattice {-1,0,1}^3 subset
		gIntegerType = true;
		for (int x = -1; x <= 1; ++x) for (int y = -1; y <= 1; ++y) for (int z = -1; z <= 1; ++z) if (r.I(3) != 0) out.push_back(Vec3(float(x), float(y), float(z)));
		break;
	case 2: // box corners (equal or random extents)
		{
			bool cube = r.I(2) == 0;
			float hx = r.R(0.2f, 2), hy = cube? hx : r.R(0.2f, 2), hz = cube? hx : r.R(0.2f, 2);
			if (r.I(4) == 0) { hx = 1; hy = 1; hz = 1; gIntegerType = true; }
			for (int i = 0; i < 8; ++i) out.push_back(Vec3((i & 1)? hx : -hx, (i & 2)? hy : -hy, (i & 4)? hz : -hz));
		}
		break;
	case 3: // sphere surface
		for (int i = 0, n = 8 + r.I(60); i < n; ++i)
		{
			Vec3 v(r.R(-1, 1), r.R(-1, 1), r.R(-1, 1));
			if (v.LengthSq() < 1.0e-3f) v = Vec3(1, 0, 0);
			out.push_back(v.Normalized() * r.R(0.5f, 1.5f));
		}
		break;
	case 4: // lattice {-2..2}^3 sparse
		gIntegerType = true;
		for (int x = -2; x <= 2; ++x) for (int y = -2; y <= 2; ++y) for (int z = -2; z <= 2; ++z) if (r.I(6) == 0) out.push_back(Vec3(float(x), float(y), float(z)));
		break;
	case 5: // octahedron / axis points (many equal distances)
		gIntegerType = true;
		for (int a = 0; a < 3; ++a) for (int s = -1; s <= 1; s += 2) { Vec3 v = Vec3::sZero(); v.SetComponent(a, float(s) * (1.0f + float(r.I(2)))); out.push_back(v); }
		break;
	default: // random points at half-integers
		gIntegerType = true;
		for (int i = 0, n = 5 + r.I(20); i < n; ++i) out.push_back(Vec3(0.5f * float(r.I(9) - 4), 0.5f * float(r.I(9) - 4), 0.5f * float(r.I(9) - 4)));
		break;
	}
	// Remove duplicates (keeps hull builder inputs distinct)
	vector<Vec3> u;
	for (Vec3 p : out)
	{
		bool dup = false;
		for (Vec3 q : u) if (p == q) { dup = true; break; }
		if (!dup) u.push_back(p);
	}
	out = u;
	Shuffle(r, out);
}

static Vec3 SupportOf(const vector<Vec3> &c, Vec3Arg d)
{
	Vec3 best = c[0];
	float bd = c[0].Dot(d);
	for (size_t i = 1; i < c.size(); ++i)
	{
		float v = c[i].Dot(d);
		if (v > bd) { bd = v; best = c[i]; }
	}
	return best;
}

struct TraceStats { uint64_t mTies = 0, mPops = 0, mTriangles = 0, mQueued = 0, mSkippedCandidates = 0, mAddFail = 0, mIters = 0; };

template <class Tri>
static void EmitTri(vector<uint32_t> &tr, const Tri *t, TraceStats &st)
{
	tr.push_back(uint32_t(t->mEdge[0].mStartIdx));
	tr.push_back(uint32_t(t->mEdge[1].mStartIdx));
	tr.push_back(uint32_t(t->mEdge[2].mStartIdx));
	tr.push_back(Bits(t->mClosestLenSq));
	Vec3 n = T_NORMAL(t), c = T_CENTROID(t);
	tr.push_back(Bits(n.GetX())); tr.push_back(Bits(n.GetY())); tr.push_back(Bits(n.GetZ()));
	tr.push_back(Bits(c.GetX())); tr.push_back(Bits(c.GetY())); tr.push_back(Bits(c.GetZ()));
	tr.push_back(t->mInQueue? 1u : 0u);
	++st.mTriangles;
	if (t->mInQueue)
	{
		++st.mQueued;
		// Only queued triangles have their interior flag / lambda read by the algorithm
		tr.push_back(t->mClosestPointInterior? 1u : 0u);
		if (t->mClosestPointInterior)
		{
			tr.push_back(Bits(t->mLambda[0]));
			tr.push_back(Bits(t->mLambda[1]));
			tr.push_back(t->mLambdaRelativeTo0? 1u : 0u);
		}
	}
}

template <class B>
static void RunHull(const vector<Vec3> &cloud, float inTolerance, vector<uint32_t> &tr, TraceStats &st)
{
	typename B::Points pts;
	for (size_t i = 0; i < cloud.size() && i < 100; ++i) pts.push_back(cloud[i]);
	int n = int(pts.size());
	if (n < 4) return;
	B hull(pts);
	hull.Initialize(0, 1, 2);
	for (int i = 3; i < n; ++i)
	{
		float d;
		typename B::Triangle *t = hull.FindFacingTriangle(pts[i], d);
		tr.push_back(Bits(d));
		if (t == nullptr) { tr.push_back(0xA0u); continue; }
		tr.push_back(0xA1u);
		typename B::NewTriangles nt;
		bool ok = hull.AddPoint(t, i, FLT_MAX, nt);
		tr.push_back(ok? 1u : 0u);
		for (auto *x : nt) EmitTri(tr, x, st);
		if (!ok) { ++st.mAddFail; return; }
	}

	float closest_dist_sq = FLT_MAX;
	typename B::Triangle *last = nullptr;
	uint32_t prev_key = 0;
	bool have_prev = false;
	int iter = 0;
	while (hull.HasNextTriangle() && pts.size() < 120 && iter++ < 200)
	{
		typename B::Triangle *t = hull.PopClosestTriangleFromQueue();
		if (t->mRemoved) { hull.FreeTriangle(t); tr.push_back(0xB0u); continue; }
		EmitTri(tr, t, st);
		++st.mPops;
		if (have_prev && Bits(t->mClosestLenSq) == prev_key) ++st.mTies;
		prev_key = Bits(t->mClosestLenSq); have_prev = true;
		if (hull.HasNextTriangle()) { tr.push_back(Bits(hull.PeekClosestTriangleInQueue()->mClosestLenSq)); }
		if (t->mClosestLenSq >= closest_dist_sq) break;
		if (last != nullptr) hull.FreeTriangle(last);
		last = t;
		Vec3 w = SupportOf(cloud, T_NORMAL(t));
		float dot = T_NORMAL(t).Dot(w);
		if (dot < 0.0f) break;
		float dist_sq = dot * dot / T_NORMAL(t).LengthSq();
		if (dist_sq - t->mClosestLenSq < t->mClosestLenSq * inTolerance) break;
		closest_dist_sq = min(closest_dist_sq, dist_sq);
		if (!t->IsFacing(w)) break;
		int idx = int(pts.size());
		pts.push_back(w);
		typename B::NewTriangles nt;
		bool ok = hull.AddPoint(t, idx, closest_dist_sq, nt);
		tr.push_back(ok? 1u : 0u);
		if (!ok) { ++st.mAddFail; break; }
		bool defect = false;
		for (auto *x : nt)
		{
			EmitTri(tr, x, st);
			if (x->IsFacingOrigin()) defect = true;
		}
		++st.mIters;
		if (defect) break;
	}
	if (last != nullptr) EmitTri(tr, last, st);
}

struct PointSupport
{
	const vector<Vec3> &mPts;
	Vec3 mOffset;
	Vec3 GetSupport(Vec3Arg d) const { return SupportOf(mPts, d) + mOffset; }
};

struct EpaOut { bool mRes; uint32_t mBits[10]; };

template <class E>
static EpaOut RunEpa(const vector<Vec3> &a, const vector<Vec3> &b, Vec3 off, Vec3 init, float tol_sq, float pen_tol)
{
	E epa;
	PointSupport A { a, Vec3::sZero() }, B { b, off };
	Vec3 v = init, pa = Vec3::sZero(), pb = Vec3::sZero();
	EpaOut o;
	o.mRes = epa.GetPenetrationDepth(A, A, 0.0f, B, B, 0.0f, tol_sq, pen_tol, v, pa, pb);
	memset(o.mBits, 0, sizeof(o.mBits));
	if (o.mRes)
	{
		o.mBits[0] = Bits(v.GetX()); o.mBits[1] = Bits(v.GetY()); o.mBits[2] = Bits(v.GetZ());
		o.mBits[3] = Bits(pa.GetX()); o.mBits[4] = Bits(pa.GetY()); o.mBits[5] = Bits(pa.GetZ());
		o.mBits[6] = Bits(pb.GetX()); o.mBits[7] = Bits(pb.GetY()); o.mBits[8] = Bits(pb.GetZ());
	}
	return o;
}

// Direct test of the binary heap (old copy versus the one in the worktree)
struct HE { int mKey; int mId; };
template <bool Le>
static bool HeapTest(Rng &r, uint64_t &ops)
{
	auto pred = [](const HE &a, const HE &b) { return Le? a.mKey <= b.mKey : a.mKey < b.mKey; };
	vector<HE> h1, h2;
	int range = 1 + r.I(10), id = 0;
	for (int op = 0, n = 50 + r.I(300); op < n; ++op)
	{
		if (h1.empty() || r.I(5) < 3)
		{
			HE e { r.I(range), id++ };
			h1.push_back(e); h2.push_back(e);
			BinaryHeapOldPush(h1.begin(), h1.end(), pred);
			BinaryHeapPush(h2.begin(), h2.end(), pred);
		}
		else
		{
			BinaryHeapOldPop(h1.begin(), h1.end(), pred);
			BinaryHeapPop(h2.begin(), h2.end(), pred);
			h1.pop_back(); h2.pop_back();
		}
		++ops;
		if (h1.size() != h2.size()) return false;
		for (size_t i = 0; i < h1.size(); ++i) if (h1[i].mKey != h2[i].mKey || h1[i].mId != h2[i].mId) return false;
	}
	return true;
}

int main(int argc, char **argv)
{
	int hull_cases = argc > 1? atoi(argv[1]) : 20000;
	int epa_cases = argc > 2? atoi(argv[2]) : 20000;
	int heap_cases = argc > 3? atoi(argv[3]) : 5000;
	int fails = 0;

	// 1. Hull builder level trace
	{
		TraceStats so, sn;
		uint64_t pass = 0, trace_words = 0;
		for (int c = 0; c < hull_cases; ++c)
		{
			Rng r(1000 + c);
			vector<Vec3> cloud;
			GenCloud(r, c % 7, cloud);
			if (cloud.size() < 4) continue;
			if (!gIntegerType && r.I(2) == 0) { Vec3 o(r.R(-1, 1), r.R(-1, 1), r.R(-1, 1)); for (Vec3 &p : cloud) p += o; }
			float tol = (c % 3 == 0)? 1.0e-4f : (c % 3 == 1)? 1.0e-2f : 1.0e-6f;
			vector<uint32_t> t1, t2;
			RunHull<EPAConvexHullBuilderOld>(cloud, tol, t1, so);
			RunHull<EPAConvexHullBuilder>(cloud, tol, t2, sn);
			if (t1 == t2) { ++pass; trace_words += t1.size(); }
			else { ++fails; if (fails < 10) printf("HULL MISMATCH case %d (sizes %zu vs %zu)\n", c, t1.size(), t2.size()); }
		}
		printf("hull-level: %llu / %d cases identical, %llu trace words; old: tri=%llu queued=%llu pops=%llu ties=%llu addfail=%llu; new: tri=%llu queued=%llu pops=%llu ties=%llu\n",
			(unsigned long long)pass, hull_cases, (unsigned long long)trace_words, (unsigned long long)so.mTriangles, (unsigned long long)so.mQueued, (unsigned long long)so.mPops, (unsigned long long)so.mTies, (unsigned long long)so.mAddFail,
			(unsigned long long)sn.mTriangles, (unsigned long long)sn.mQueued, (unsigned long long)sn.mPops, (unsigned long long)sn.mTies);
		printf("hull-level iterations of main loop: old %llu new %llu\n", (unsigned long long)so.mIters, (unsigned long long)sn.mIters);
	}

	// 2. Full EPA
	{
		uint64_t pass = 0, colliding = 0, epa_stage = 0;
		for (int c = 0; c < epa_cases; ++c)
		{
			Rng r(500000 + c);
			vector<Vec3> a, b;
			GenCloud(r, r.I(7), a);
			bool ia = gIntegerType;
			GenCloud(r, r.I(7), b);
			bool ib = gIntegerType;
			if (a.size() < 4 || b.size() < 4) continue;
			Vec3 off;
			if (ia && ib) off = Vec3(0.5f * float(r.I(9) - 4), 0.5f * float(r.I(9) - 4), 0.5f * float(r.I(9) - 4)) * 0.5f;
			else off = Vec3(r.R(-1.5f, 1.5f), r.R(-1.5f, 1.5f), r.R(-1.5f, 1.5f));
			Vec3 init = (r.I(3) == 0)? Vec3(1, 0, 0) : (off.LengthSq() > 1.0e-6f? off : Vec3(0, 1, 0));
			float tol_sq = (c & 1)? 1.0e-8f : 1.0e-4f;
			float pen_tol = (c % 3 == 0)? 1.0e-4f : (c % 3 == 1)? 1.0e-2f : 1.0e-6f;
			{
				EPAPenetrationDepth g; PointSupport A { a, Vec3::sZero() }, B { b, off }; Vec3 v = init, pa, pb;
				if (g.GetPenetrationDepthStepGJK(A, 0.0f, B, 0.0f, tol_sq, v, pa, pb) == EPAPenetrationDepth::EStatus::Indeterminate) ++epa_stage;
			}
			EpaOut o1 = RunEpa<EPAPenetrationDepthOld>(a, b, off, init, tol_sq, pen_tol);
			EpaOut o2 = RunEpa<EPAPenetrationDepth>(a, b, off, init, tol_sq, pen_tol);
			if (o1.mRes == o2.mRes && memcmp(o1.mBits, o2.mBits, sizeof(o1.mBits)) == 0) { ++pass; colliding += o1.mRes; }
			else { ++fails; if (fails < 10) printf("EPA MISMATCH case %d\n", c); }
		}
		printf("full EPA: %llu / %d cases identical (%llu returned colliding, %llu went through the EPA stage)\n", (unsigned long long)pass, epa_cases, (unsigned long long)colliding, (unsigned long long)epa_stage);
	}

	// 3. Heap
	{
		uint64_t ops = 0, pass = 0;
		for (int c = 0; c < heap_cases; ++c)
		{
			Rng r(9000000 + c);
			bool ok = (c & 1)? HeapTest<true>(r, ops) : HeapTest<false>(r, ops);
			if (ok) ++pass; else { ++fails; if (fails < 10) printf("HEAP MISMATCH case %d\n", c); }
		}
		printf("heap: %llu / %d sequences identical (%llu push/pop ops compared after every op)\n", (unsigned long long)pass, heap_cases, (unsigned long long)ops);
	}

#ifdef JPH_ENABLE_ASSERTS
	printf("asserts triggered (old + new code together): %d\n", gAsserts);
#endif
	printf(fails == 0? "RESULT: PASS\n" : "RESULT: FAIL (%d)\n", fails);
	return fails == 0? 0 : 1;
}
