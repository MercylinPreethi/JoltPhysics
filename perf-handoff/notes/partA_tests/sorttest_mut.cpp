// Equivalence test: new SortContacts (extracted verbatim from the patched source) vs. the old lambda comparator on master
#include <Jolt/Jolt.h>
#include <Jolt/Core/QuickSort.h>
#include <Jolt/Core/Array.h>
#include <random>
#include <algorithm>
#include <cstdio>
#include <cstring>

using namespace JPH;
#define JPH_PROFILE_FUNCTION() (void)0

struct BodyID { uint32 v; bool operator < (const BodyID &o) const { return v < o.v; } };
struct Body { BodyID mID; BodyID GetID() const { return mID; } };

struct ContactConstraintBase
{
	Body *					mBody1;
	Body *					mBody2;
	uint64					mSortKey;
};

struct Mock
{
	uint8 *					mConstraints;

	// Old implementation on master (verbatim lambda)
	void SortContactsOld(uint32 *ioConstraintOffsetBegin, uint32 *inConstraintOffsetEnd) const
	{
		QuickSort(ioConstraintOffsetBegin, inConstraintOffsetEnd, [this](uint32 inLHS, uint32 inRHS) {
			const ContactConstraintBase &lhs = *reinterpret_cast<const ContactConstraintBase *>(mConstraints + inLHS);
			const ContactConstraintBase &rhs = *reinterpret_cast<const ContactConstraintBase *>(mConstraints + inRHS);

			// Most of the time the sort key will be different so we sort on that
			if (lhs.mSortKey != rhs.mSortKey)
				return lhs.mSortKey < rhs.mSortKey;

			// If they're equal we use the IDs of body 1 to order
			if (lhs.mBody1 != rhs.mBody1)
				return lhs.mBody1->GetID() < rhs.mBody1->GetID();

			// If they're still equal we use the IDs of body 2 to order
			if (lhs.mBody2 != rhs.mBody2)
				return lhs.mBody2->GetID() < rhs.mBody2->GetID();

			JPH_ASSERT(inLHS == inRHS, "Hash collision, ordering will be inconsistent");
			return false;
		});
	}

void SortContactsImpl(uint32 *ioConstraintOffsetBegin, uint32 *inConstraintOffsetEnd) const
{
	JPH_PROFILE_FUNCTION();

	// Comparator that looks up the constraints
	auto compare_constraints = [this](uint32 inLHS, uint32 inRHS) {
		const ContactConstraintBase &lhs = *reinterpret_cast<const ContactConstraintBase *>(mConstraints + inLHS);
		const ContactConstraintBase &rhs = *reinterpret_cast<const ContactConstraintBase *>(mConstraints + inRHS);

		// Most of the time the sort key will be different so we sort on that
		if (lhs.mSortKey != rhs.mSortKey)
			return lhs.mSortKey < rhs.mSortKey;

		// If they're equal we use the IDs of body 1 to order
		if (lhs.mBody1 != rhs.mBody1)
			return lhs.mBody1->GetID() < rhs.mBody1->GetID();

		// If they're still equal we use the IDs of body 2 to order
		if (lhs.mBody2 != rhs.mBody2)
			return lhs.mBody2->GetID() < rhs.mBody2->GetID();

		JPH_ASSERT(inLHS == inRHS, "Hash collision, ordering will be inconsistent");
		return false;
	};

	// For small arrays it is not worth copying the keys
	size_t num_constraints = size_t(inConstraintOffsetEnd - ioConstraintOffsetBegin);
	if (num_constraints <= 64)
	{
		QuickSort(ioConstraintOffsetBegin, inConstraintOffsetEnd, compare_constraints);
		return;
	}

	// Copy the sort key next to the offset so that the sort doesn't need to dereference the constraint for every comparison
	struct SortEntry
	{
		uint64					mSortKey;
		uint32					mOffset;
	};
	Array<SortEntry> entries;
	entries.resize(num_constraints);
	for (size_t i = 0; i < num_constraints; ++i)
	{
		uint32 offset = ioConstraintOffsetBegin[i];
		entries[i].mSortKey = reinterpret_cast<const ContactConstraintBase *>(mConstraints + offset)->mSortKey;
		entries[i].mOffset = offset;
	}

	auto compare_entries = [&compare_constraints](const SortEntry &inLHS, const SortEntry &inRHS) {
		// Most of the time the sort key will be different so we sort on that
		if (inLHS.mSortKey != inRHS.mSortKey)
			return inLHS.mSortKey < inRHS.mSortKey;

		// Fall back to the full comparison
		return compare_constraints(inLHS.mOffset, inRHS.mOffset);
	};

	Array<SortEntry> temp; // Only used by the radix sort, needs to outlive it because 'sorted' can point into it
	const SortEntry *sorted = entries.data();
	if (num_constraints <= 256)
	{
		QuickSort(entries.begin(), entries.end(), compare_entries);
	}
	else
	{
		// The sort key is a hash so the upper 32 bits are uniformly distributed, sort on those using a least significant digit radix sort (3 passes of 11 bits)
		constexpr uint cBitsPerPass = 11;
		constexpr uint cNumBuckets = 1 << cBitsPerPass;
		constexpr uint cNumPasses = 3;
		uint32 offsets[cNumPasses][cNumBuckets] = {};
		for (const SortEntry &e : entries)
		{
			uint32 key = uint32(e.mSortKey >> 32);
			for (uint pass = 0; pass < cNumPasses; ++pass)
				++offsets[pass][(key >> (pass * cBitsPerPass)) & (cNumBuckets - 1)];
		}

		// Convert the histograms to start offsets
		for (uint pass = 0; pass < cNumPasses; ++pass)
		{
			uint32 sum = 0;
			for (uint32 &o : offsets[pass])
			{
				uint32 count = o;
				o = sum;
				sum += count;
			}
		}

		// Scatter. Note that the radix sort is stable and that the number of passes is odd so the sorted result ends up in the temporary array.
		temp.resize(num_constraints);
		SortEntry *src = entries.data();
		SortEntry *dst = temp.data();
		for (uint pass = 0; pass < cNumPasses; ++pass)
		{
			for (const SortEntry *e = src, *e_end = src + num_constraints; e < e_end; ++e)
				dst[offsets[pass][((e->mSortKey >> 32) >> (pass * cBitsPerPass)) & (cNumBuckets - 1)]++] = *e;
			std::swap(src, dst);
		}

		// Entries that have the same upper 32 bits are still in arbitrary order, sort those runs using the full comparison (this is very rare)
		sorted = src;
		for (size_t i = 0; i < num_constraints; )
		{
			size_t j = i + 1;
			while (j < num_constraints && (sorted[j].mSortKey >> 32) == (sorted[i].mSortKey >> 32))
				++j;
			if (false && j - i > 1)
				QuickSort(src + i, src + j, compare_entries);
			i = j;
		}
	}

	for (size_t i = 0; i < num_constraints; ++i)
		ioConstraintOffsetBegin[i] = sorted[i].mOffset;
}

};

static std::mt19937_64 sRng(12345);

enum Mode { RandomKeys, ManyFullTies, ManyHighTies, AllSameHigh, AllSameKey, Sorted, Reversed, FewDistinct, NumModes };
static const char *sModeNames[] = { "random", "many-full-key-ties", "many-high-word-ties", "all-same-high", "all-same-key", "sorted", "reversed", "few-distinct" };

static bool RunCase(size_t n, Mode mode, uint32 stride)
{
	// Bodies: IDs are a random permutation so pointer order != ID order
	size_t num_bodies = std::max<size_t>(8, n / 2 + 8);
	std::vector<Body> bodies(num_bodies);
	std::vector<uint32> ids(num_bodies);
	for (size_t i = 0; i < num_bodies; ++i) ids[i] = uint32(i);
	std::shuffle(ids.begin(), ids.end(), sRng);
	for (size_t i = 0; i < num_bodies; ++i) bodies[i].mID.v = ids[i];

	// Constraints: unique (body1, body2) pairs so the full comparator is a strict total order (as in Jolt)
	std::vector<uint8> buffer(n * stride + 64);
	Mock mock;
	mock.mConstraints = buffer.data();
	std::vector<uint32> offsets(n);
	std::vector<uint64> keys(n);
	uint64 common_hi = sRng() & 0xffffffff00000000ULL;
	for (size_t i = 0; i < n; ++i)
	{
		uint64 k = sRng();
		switch (mode)
		{
		case RandomKeys: break;
		case ManyFullTies: k = sRng() % 7; break;
		case ManyHighTies: k = (uint64(sRng() % 5) << 32) | (sRng() & 0xffffffffULL); break;
		case AllSameHigh: k = common_hi | (sRng() & 0xffffffffULL); break;
		case AllSameKey: k = 0x1234567890abcdefULL; break;
		case Sorted: k = i * 0x100000001ULL; break;
		case Reversed: k = (n - i) * 0x100000001ULL; break;
		case FewDistinct: k = (sRng() % 3) * 0x8000000080000000ULL; break;
		default: break;
		}
		keys[i] = k;
	}
	// Unique pair assignment: pair index i -> (b1, b2) with b1 = i % nb, b2 = (i / nb + 1 + i % nb) % nb; shuffle pairs among constraints
	std::vector<size_t> perm(n);
	for (size_t i = 0; i < n; ++i) perm[i] = i;
	std::shuffle(perm.begin(), perm.end(), sRng);
	for (size_t i = 0; i < n; ++i)
	{
		size_t p = perm[i];
		size_t b1 = p % num_bodies, b2 = (b1 + 1 + p / num_bodies) % num_bodies; // p/num_bodies < 2 so b2 != b1 and pair unique
		ContactConstraintBase *c = reinterpret_cast<ContactConstraintBase *>(buffer.data() + i * stride);
		c->mBody1 = &bodies[b1];
		c->mBody2 = &bodies[b2];
		c->mSortKey = keys[i];
		offsets[i] = uint32(i * stride);
	}
	// Shuffle the input order of the offsets
	std::shuffle(offsets.begin(), offsets.end(), sRng);

	std::vector<uint32> a = offsets, b = offsets, c = offsets;
	mock.SortContactsOld(a.data(), a.data() + n);
	mock.SortContactsImpl(b.data(), b.data() + n);

	// Independent reference: std::sort with the same strict total order
	std::sort(c.begin(), c.end(), [&](uint32 l, uint32 r) {
		const ContactConstraintBase &L = *reinterpret_cast<const ContactConstraintBase *>(buffer.data() + l);
		const ContactConstraintBase &R = *reinterpret_cast<const ContactConstraintBase *>(buffer.data() + r);
		if (L.mSortKey != R.mSortKey) return L.mSortKey < R.mSortKey;
		if (L.mBody1 != R.mBody1) return L.mBody1->GetID() < R.mBody1->GetID();
		if (L.mBody2 != R.mBody2) return L.mBody2->GetID() < R.mBody2->GetID();
		return false;
	});

	bool ok = (a == b) && (a == c);
	if (!ok)
		printf("MISMATCH n=%zu mode=%s old==new:%d old==stdsort:%d\n", n, sModeNames[mode], int(a == b), int(a == c));
	return ok;
}

int main()
{
	RegisterDefaultAllocator();
	size_t sizes[] = { 0, 1, 2, 3, 31, 32, 33, 63, 64, 65, 100, 255, 256, 257, 258, 511, 1000, 2047, 2048, 2049, 5000, 8000, 20000, 100000 };
	size_t cases = 0, fails = 0;
	for (size_t n : sizes)
		for (int m = 0; m < NumModes; ++m)
			for (uint32 stride : { 32u, 64u }) // second case also varies offsets magnitude
				for (int rep = 0; rep < (n < 5000? 20 : 2); ++rep)
				{
					++cases;
					if (!RunCase(n, Mode(m), stride))
						++fails;
				}
	printf("cases=%zu failures=%zu\n", cases, fails);
	printf(fails == 0? "PASS\n" : "FAIL\n");
	return fails == 0? 0 : 1;
}

