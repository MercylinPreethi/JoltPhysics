// Standalone model of LargeIslandSplitter::SplitIsland split assignment + per-split sort (J-S12).
// Mirrors AssignSplit (greedy lowest free bit over the masks of the dynamic bodies), scatter, remap of small
// splits into the non-parallel split, and then runs a Gauss-Seidel-like float solve in (a) master order and
// (b) sorted order for the parallel splits. Checks body state is bit-identical.
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <vector>
#include <algorithm>
#include <random>
#include <bit>

static const unsigned cNumSplits = 32, cNonPar = 31, cCombine = 32;

struct C { int b1, b2; bool dyn1, dyn2; uint32_t offset; };

struct Body { float v[6]; };

static void Solve(const C &c, std::vector<Body> &bodies, const std::vector<Body> &statics)
{
	// Touches dynamic bodies only; reads static (never written). Nonlinear + order dependent per body.
	Body &a = bodies[c.b1], &b = bodies[c.b2];
	float la = 0, lb = 0;
	for (int i = 0; i < 6; ++i) { la += a.v[i] * 0.37f; lb += b.v[i] * 0.21f; }
	float l = (la - lb) * 0.5f + statics[c.b1].v[0] * 1e-3f;
	for (int i = 0; i < 6; ++i)
	{
		if (c.dyn1) a.v[i] -= l * (0.1f + i * 0.013f);
		if (c.dyn2) b.v[i] += l * (0.17f - i * 0.011f);
	}
}

int main()
{
	std::mt19937 rng(1234);
	int fails = 0, total_nonpar = 0, total_par = 0;
	for (int iter = 0; iter < 300; ++iter)
	{
		int nb = 50 + rng() % 400, nc = 200 + rng() % 3000;
		std::vector<C> cs(nc);
		uint32_t off = 0; std::vector<char> bdyn(nb); std::vector<int> dynlist; for (int i = 0; i < nb; ++i) { bdyn[i] = rng() % 6 != 0; if (bdyn[i]) dynlist.push_back(i); }
		for (auto &c : cs)
		{
			c.b1 = rng() % nb; c.b2 = rng() % nb; if (c.b2 == c.b1) c.b2 = (c.b1 + 1) % nb;
			c.dyn1 = bdyn[c.b1]; c.dyn2 = bdyn[c.b2]; if (!c.dyn1 && !c.dyn2) { c.b1 = dynlist[rng() % dynlist.size()]; c.dyn1 = true; if (c.b2 == c.b1) c.b2 = (c.b1 + 1) % nb, c.dyn2 = bdyn[c.b2]; }
			c.offset = off; off += 200 + (rng() % 4) * 64;
		}
		// Sorted order = random permutation (stands in for SortContacts by hash)
		std::vector<int> perm(nc); for (int i = 0; i < nc; ++i) perm[i] = i; std::shuffle(perm.begin(), perm.end(), rng);
		std::vector<uint32_t> mask(nb, 0);
		std::vector<unsigned> split_idx(nc);
		std::vector<unsigned> count(cNumSplits, 0);
		for (int k = 0; k < nc; ++k)
		{
			const C &c = cs[perm[k]];
			unsigned sp;
			// A static/kinematic body (!dyn) is not tracked, same as AssignSplit
			uint32_t m = 0; if (c.dyn1) m |= mask[c.b1]; if (c.dyn2) m |= mask[c.b2];
			sp = std::min<unsigned>(std::countr_zero(~m), cNonPar);
			if (c.dyn1) mask[c.b1] |= 1u << sp;
			if (c.dyn2) mask[c.b2] |= 1u << sp;
			split_idx[k] = sp; count[sp]++;
		}
		// Remap small splits into non-parallel split
		std::vector<unsigned> remap(cNumSplits); std::vector<unsigned> cnt2 = count; unsigned nsplits = 0;
		std::vector<std::vector<uint32_t>> buf(cNumSplits); std::vector<bool> is_par(cNumSplits, false);
		for (unsigned s = 0; s < cNumSplits; ++s)
		{
			if (cnt2[s] < cCombine && s < cNonPar) { remap[s] = cNonPar; cnt2[cNonPar] += cnt2[s]; }
			else { remap[s] = s < cNonPar ? nsplits++ : cNonPar; }
		}
		for (int k = 0; k < nc; ++k) buf[remap[split_idx[k]]].push_back(perm[k]);
		std::vector<std::vector<uint32_t>> sorted = buf;
		for (unsigned s = 0; s < nsplits; ++s)
			std::sort(sorted[s].begin(), sorted[s].end(), [&](uint32_t x, uint32_t y) { return cs[x].offset < cs[y].offset; });

		// Disjointness check within parallel splits
		for (unsigned s = 0; s < nsplits; ++s)
		{
			std::vector<char> used(nb, 0);
			for (uint32_t i : buf[s]) { const C &c = cs[i];
				if (c.dyn1) { if (used[c.b1]) ++fails; used[c.b1] = 1; }
				if (c.dyn2) { if (used[c.b2]) ++fails; used[c.b2] = 1; } }
			total_par += (int)buf[s].size();
		}
		total_nonpar += (int)buf[cNonPar].size();

		std::vector<Body> init(nb); for (auto &b : init) for (float &f : b.v) f = (float)(rng() % 20000) / 1000.0f - 10.0f;
		std::vector<Body> st = init;
		auto run = [&](const std::vector<std::vector<uint32_t>> &layout)
		{
			std::vector<Body> bodies = init;
			for (int it = 0; it < 6; ++it)
			{
				for (unsigned s = 0; s < nsplits; ++s) for (uint32_t i : layout[s]) Solve(cs[i], bodies, st);
				for (uint32_t i : layout[cNonPar]) Solve(cs[i], bodies, st);
			}
			return bodies;
		};
		auto r1 = run(buf), r2 = run(sorted);
		if (memcmp(r1.data(), r2.data(), nb * sizeof(Body)) != 0) ++fails;
	}
	printf("parallel-split contacts: %d, non-parallel: %d, failures: %d\n", total_par, total_nonpar, fails);
	return fails != 0;
}

