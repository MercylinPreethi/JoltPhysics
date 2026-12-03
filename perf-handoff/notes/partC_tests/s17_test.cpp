// Bit-exact equivalence test for J-S17 + J-M8 using Jolt's real Mat44/Quat/Vec4 code (header only).
// OLD = master MotionProperties::GetInverseInertiaForRotation (sRotation(mInertiaRotation) every call).
// NEW = cached inertia rotation matrix (J-M8) + per-body cache keyed on the bits of the body rotation (J-S17),
//       including the new-manifold path where the argument is sInverseRotationTranslation(q, t).Transposed3x3().
#include <Jolt/Jolt.h>
#include <Jolt/Math/Mat44.h>
#include <Jolt/Math/Quat.h>
#include <random>
#include <cstdio>
#include <cstring>
using namespace JPH;

struct MP
{
	Vec3 mInvInertiaDiagonal; Quat mInertiaRotation; uint32 mDofs = 0x3f;
	Mat44 mInertiaRotationMatrix, mCachedInverseInertia; Quat mCachedKey = Quat(Vec4::sNaN());

	UVec4 AngMask() const
	{
		UVec4 mask(0b001000, 0b010000, 0b100000, 0);
		return UVec4::sEquals(UVec4::sAnd(UVec4::sReplicate(mDofs), mask), mask);
	}
	Mat44 Finish(Mat44 rotation) const
	{
		Mat44 rmst(mInvInertiaDiagonal.SplatX() * rotation.GetColumn4(0), mInvInertiaDiagonal.SplatY() * rotation.GetColumn4(1), mInvInertiaDiagonal.SplatZ() * rotation.GetColumn4(2), Vec4(0, 0, 0, 1));
		Mat44 inv = rotation.Multiply3x3RightTransposed(rmst);
		Vec4 m = AngMask().ReinterpretAsFloat();
		inv.SetColumn4(0, Vec4::sAnd(inv.GetColumn4(0), Vec4::sAnd(m, m.SplatX())));
		inv.SetColumn4(1, Vec4::sAnd(inv.GetColumn4(1), Vec4::sAnd(m, m.SplatY())));
		inv.SetColumn4(2, Vec4::sAnd(inv.GetColumn4(2), Vec4::sAnd(m, m.SplatZ())));
		return inv;
	}
	Mat44 Old(Mat44Arg inRotation) const { return Finish(inRotation.Multiply3x3(Mat44::sRotation(mInertiaRotation))); }
	Mat44 NewDirect(Mat44Arg inRotation) const { return Finish(inRotation.Multiply3x3(mInertiaRotationMatrix)); }
	void Set() { mInertiaRotationMatrix = Mat44::sRotation(mInertiaRotation); mCachedKey = Quat(Vec4::sNaN()); }
	void Cache(QuatArg q) { mCachedInverseInertia = NewDirect(Mat44::sRotation(q)); mCachedKey = q; }
	Mat44 NewCached(QuatArg q, Mat44Arg R) const
	{
		if (UVec4::sEquals(q.GetXYZW().ReinterpretAsInt(), mCachedKey.GetXYZW().ReinterpretAsInt()).TestAllTrue())
			return mCachedInverseInertia;
		return NewDirect(R);
	}
};

static bool Same(Mat44Arg a, Mat44Arg b) { return memcmp(&a, &b, sizeof(Mat44)) == 0; }

int main()
{
	std::mt19937 rng(42);
	auto rf = [&]() { return (float)((int)(rng() % 2000001) - 1000000) / 1000000.0f; };
	auto randq = [&]() -> Quat
	{
		switch (rng() % 6)
		{
		case 0: // axis aligned / special quaternions with exact zeros of both signs
		{
			float c[4] = { 0, 0, 0, 0 }; c[rng() % 4] = (rng() & 1) ? 1.0f : -1.0f;
			if (rng() & 1) { int i = rng() % 4, j = rng() % 4; if (i != j) { c[i] = c[j] = (rng() & 1) ? 0.70710678f : -0.70710678f; for (int k = 0; k < 4; ++k) if (k != i && k != j) c[k] = (rng() & 1) ? 0.0f : -0.0f; } }
			return Quat(c[0], c[1], c[2], c[3]).Normalized();
		}
		case 1: return Quat::sRotation(Vec3(rf(), rf(), rf()).NormalizedOr(Vec3::sAxisY()), rf() * 3.14159f);
		default: return Quat(rf(), rf(), rf(), rf()).Normalized();
		}
	};
	long n_conj = 0, n_old_new = 0, n_cache = 0, bad = 0;
	for (int i = 0; i < 2000000; ++i)
	{
		Quat q = randq();
		if (!(q.Length() > 0.99f)) continue;
		Mat44 R = Mat44::sRotation(q);
		// (a) transposed inverse == forward rotation, all 4 columns, bitwise
		Mat44 RT = Mat44::sInverseRotationTranslation(q, Vec3(rf(), rf(), rf())).Transposed3x3();
		++n_conj; if (!Same(R, RT)) { if (bad < 5) printf("conj mismatch\n"); ++bad; }

		MP mp;
		mp.mInvInertiaDiagonal = (rng() % 5 == 0) ? Vec3(rf() * 0.f, 1.f, 2.f) : Vec3(fabsf(rf()) * 10, fabsf(rf()) * 10, fabsf(rf()) * 10);
		mp.mInertiaRotation = (rng() % 3 == 0) ? Quat::sIdentity() : randq();
		mp.mDofs = rng() & 0x3f;
		mp.Set();
		Mat44 o = mp.Old(R);
		++n_old_new; if (!Same(o, mp.NewDirect(R)) || !Same(o, mp.NewDirect(RT))) { if (bad < 5) printf("direct mismatch\n"); ++bad; }

		// Cache: stale key (different body) -> fallback; same key -> cached value
		Quat other = randq();
		mp.Cache(other);
		++n_cache;
		if (!Same(o, mp.NewCached(q, R)) || !Same(o, mp.NewCached(q, RT))) { if (bad < 5) printf("fallback mismatch\n"); ++bad; }
		mp.Cache(q);
		if (!Same(o, mp.NewCached(q, R)) || !Same(o, mp.NewCached(q, RT))) { if (bad < 5) printf("cached mismatch\n"); ++bad; }
		// invalidated cache must fall back
		mp.mCachedKey = Quat(Vec4::sNaN());
		if (!Same(o, mp.NewCached(q, R))) { if (bad < 5) printf("invalid mismatch\n"); ++bad; }
	}
	printf("conj-transpose checks %ld, old-vs-new %ld, cache checks %ld, mismatches %ld\n", n_conj, n_old_new, n_cache, bad);
	return bad != 0;
}
