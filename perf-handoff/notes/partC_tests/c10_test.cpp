// Model of QuadTree::FindCollidingPairs (master) vs the J-C10 version, using Jolt's real AABox4VsBox / UVec4::sSort4True /
// CountTrues on a random 4-ary tree with the same node layout idea (4 child ids + SoA bounds, invalid children never overlap).
// Checks: (1) the set of hits (b1,b2) is identical, (2) multiplicity identical, (3) reports whether the order differs.
#include <Jolt/Jolt.h>
#include <Jolt/Math/Vec4.h>
#include <Jolt/Math/UVec4.h>
#include <Jolt/Geometry/AABox.h>
#include <Jolt/Geometry/AABox4.h>
#include <random>
#include <vector>
#include <set>
#include <map>
#include <cstdio>
#include <algorithm>
using namespace JPH;

static const uint32 cIsNode = 0x80000000u, cInvalid = 0xffffffffu;
struct alignas(16) Node { uint32 id[4]; float minx[4], miny[4], minz[4], maxx[4], maxy[4], maxz[4]; };

struct Tree
{
	std::vector<Node> nodes; std::vector<AABox> bodies; uint32 root;
	AABox Build(uint32 &out_id, std::vector<uint32> &items, std::mt19937 &rng)
	{
		if (items.size() == 1 && (rng() % 4)) { out_id = items[0]; return bodies[items[0]]; }
		uint32 idx = (uint32)nodes.size(); nodes.emplace_back(); out_id = idx | cIsNode;
		std::shuffle(items.begin(), items.end(), rng);
		size_t n = items.size(), per = std::max<size_t>(1, (n + 3) / 4);
		AABox total; total.SetEmpty();
		for (int c = 0; c < 4; ++c)
		{
			size_t b = c * per, e = std::min(n, b + per);
			Node &nd = nodes[idx];
			if (b >= e) { nd.id[c] = cInvalid; nd.minx[c] = nd.miny[c] = nd.minz[c] = FLT_MAX; nd.maxx[c] = nd.maxy[c] = nd.maxz[c] = -FLT_MAX; continue; }
			std::vector<uint32> sub(items.begin() + b, items.begin() + e);
			uint32 cid; AABox bb = Build(cid, sub, rng);
			Node &nd2 = nodes[idx]; // vector may have grown
			nd2.id[c] = cid; nd2.minx[c] = bb.mMin.GetX(); nd2.miny[c] = bb.mMin.GetY(); nd2.minz[c] = bb.mMin.GetZ(); nd2.maxx[c] = bb.mMax.GetX(); nd2.maxy[c] = bb.mMax.GetY(); nd2.maxz[c] = bb.mMax.GetZ();
			total.Encapsulate(bb);
		}
		return total;
	}
};

using Hit = std::pair<uint32, uint32>;

static void Old(const Tree &t, uint32 b1, const AABox &bounds1, std::vector<Hit> &hits)
{
	std::vector<uint32> stack(64); uint32 *ns = stack.data(); ns[0] = t.root; int top = 0;
	do
	{
		uint32 id = ns[top];
		if ((id & cIsNode) == 0) { if (id != b1 && bounds1.Overlaps(t.bodies[id])) hits.push_back({ b1, id }); }
		else if (id != cInvalid)
		{
			const Node &n = t.nodes[id & ~cIsNode];
			UVec4 ov = AABox4VsBox(bounds1, Vec4::sLoadFloat4Aligned((const Float4 *)n.minx), Vec4::sLoadFloat4Aligned((const Float4 *)n.miny), Vec4::sLoadFloat4Aligned((const Float4 *)n.minz), Vec4::sLoadFloat4Aligned((const Float4 *)n.maxx), Vec4::sLoadFloat4Aligned((const Float4 *)n.maxy), Vec4::sLoadFloat4Aligned((const Float4 *)n.maxz));
			int nr = ov.CountTrues();
			if (nr > 0)
			{
				UVec4 ids = UVec4::sSort4True(ov, UVec4::sLoadInt4Aligned(n.id));
				if (top + 4 >= (int)stack.size()) { stack.resize(stack.size() << 1); ns = stack.data(); }
				ids.StoreInt4(&ns[top]); top += nr;
			}
		}
		--top;
	} while (top >= 0);
}

static void New(const Tree &t, uint32 b1, const AABox &bounds1, std::vector<Hit> &hits)
{
	std::vector<uint32> stack(64); uint32 *ns = stack.data(); ns[0] = t.root; int top = 0;
	auto check = [&](uint32 id) { if (id != b1 && bounds1.Overlaps(t.bodies[id])) hits.push_back({ b1, id }); };
	do
	{
		uint32 id = ns[top];
		if ((id & cIsNode) == 0) check(id);
		else if (id != cInvalid)
		{
			const Node &n = t.nodes[id & ~cIsNode];
			UVec4 ov = AABox4VsBox(bounds1, Vec4::sLoadFloat4Aligned((const Float4 *)n.minx), Vec4::sLoadFloat4Aligned((const Float4 *)n.miny), Vec4::sLoadFloat4Aligned((const Float4 *)n.minz), Vec4::sLoadFloat4Aligned((const Float4 *)n.maxx), Vec4::sLoadFloat4Aligned((const Float4 *)n.maxy), Vec4::sLoadFloat4Aligned((const Float4 *)n.maxz));
			int nr = ov.CountTrues();
			if (nr > 0)
			{
				UVec4 ids = UVec4::sSort4True(ov, UVec4::sLoadInt4Aligned(n.id));
				if (top + 4 >= (int)stack.size()) { stack.resize(stack.size() << 1); ns = stack.data(); }
				alignas(16) uint32 oid[4]; ids.StoreInt4(oid);
				int nt = top;
				for (int i = 0; i < nr; ++i) { if ((oid[i] & cIsNode) == 0) check(oid[i]); else ns[nt++] = oid[i]; }
				top = nt;
			}
		}
		--top;
	} while (top >= 0);
}

int main()
{
	std::mt19937 rng(7);
	long bad = 0, hits_total = 0, order_diff = 0, queries = 0, single_body_trees = 0;
	for (int iter = 0; iter < 300; ++iter)
	{
		Tree t; int nb = 1 + (iter % 7 == 0 ? 0 : rng() % 600);
		if (iter % 50 == 1) nb = 1;
		for (int i = 0; i < nb; ++i)
		{
			float x = (rng() % 10000) / 100.f, y = (rng() % 10000) / 100.f, z = (rng() % 10000) / 100.f, s = 0.5f + (rng() % 800) / 100.f;
			t.bodies.push_back(AABox(Vec3(x, y, z), Vec3(x + s, y + s, z + s)));
		}
		std::vector<uint32> items(nb); for (int i = 0; i < nb; ++i) items[i] = i;
		if (nb == 1) ++single_body_trees;
		t.Build(t.root, items, rng);
		for (int b1 = 0; b1 < nb; ++b1)
		{
			AABox bb = t.bodies[b1]; bb.ExpandBy(Vec3::sReplicate(0.05f));
			std::vector<Hit> a, b; Old(t, b1, bb, a); New(t, b1, bb, b);
			++queries; hits_total += a.size();
			if (a != b) ++order_diff;
			std::sort(a.begin(), a.end()); std::sort(b.begin(), b.end());
			if (a != b) ++bad;
		}
	}
	printf("queries %ld, hits %ld, set/multiset mismatches %ld, queries where hit ORDER differs %ld, single-body trees %ld\n", queries, hits_total, bad, order_diff, single_body_trees);
	return bad != 0;
}
