// SPDX-License-Identifier: Apache-2.0
// Reproducer and BVH SAH-quality benchmark for Gu::SAH_Buffers::split
// (physx/source/geomutils/src/GuSAH.cpp).
//
// Compiles directly against unmodified or patched libPhysXCommon_static.a +
// libPhysXFoundation_static.a and measures:
//   1. Red-on-upstream deterministic split-choice test (concrete counterexample).
//   2. Exact double-precision reference comparison across synthetic scenes.
//   3. Real AABB tree SAH cost (sum of node/leaf weighted surface areas) and
//      ray-AABB traversal node visits on deterministic ray batches.

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <vector>
#include <algorithm>
#include <time.h>

#include "foundation/PxAllocator.h"
#include "foundation/PxAllocatorCallback.h"
#include "foundation/PxBounds3.h"
#include "foundation/PxErrorCallback.h"
#include "foundation/PxFoundation.h"
#include "foundation/PxVec3.h"
#include "foundation/PxPhysicsVersion.h"
#include "GuSAH.h"

struct SimpleAllocator : physx::PxAllocatorCallback
{
	void* allocate(size_t size, const char*, const char*, int) override
	{
		void* p = nullptr;
		if (posix_memalign(&p, 16, size) != 0) return nullptr;
		return p;
	}
	void deallocate(void* ptr) override { std::free(ptr); }
};

struct SimpleErrorCallback : physx::PxErrorCallback
{
	void reportError(physx::PxErrorCode::Enum, const char* message, const char* file, int line) override
	{
		std::fprintf(stderr, "PhysX error (%s:%d): %s\n", file, line, message);
	}
};

using namespace physx;
using namespace Gu;

static double surfaceArea(const PxBounds3& b)
{
	const double ex = double(b.maximum.x) - double(b.minimum.x);
	const double ey = double(b.maximum.y) - double(b.minimum.y);
	const double ez = double(b.maximum.z) - double(b.minimum.z);
	return 2.0 * (ex * ey + ex * ez + ey * ez);
}

static PxBounds3 computeBounds(const PxU32* prims, PxU32 nb, const PxBounds3* boxes)
{
	PxBounds3 b = PxBounds3::empty();
	for (PxU32 i = 0; i < nb; ++i)
		b.include(boxes[prims[i]]);
	return b;
}

static PxU32 refSplitSAH(PxU32 nb, const PxU32* prims, const PxBounds3* boxes, const PxVec3* centers, double& outBestCost)
{
	double bestCost = std::numeric_limits<double>::max();
	PxU32 bestLeftCount = 1;
	std::vector<PxU32> order(nb);
	std::vector<double> lo(nb), hi(nb);

	for (PxU32 axis = 0; axis < 3; ++axis)
	{
		for (PxU32 i = 0; i < nb; ++i) order[i] = i;
		std::stable_sort(order.begin(), order.end(), [&](PxU32 a, PxU32 b) {
			return centers[prims[a]][axis] < centers[prims[b]][axis];
		});
		PxBounds3 bl = PxBounds3::empty();
		PxBounds3 bh = PxBounds3::empty();
		for (PxU32 i = 0; i < nb; ++i)
		{
			bl.include(boxes[prims[order[i]]]);
			bh.include(boxes[prims[order[nb - 1 - i]]]);
			lo[i] = surfaceArea(bl);
			hi[nb - 1 - i] = surfaceArea(bh);
		}
		for (PxU32 i = 0; i < nb - 1; ++i)
		{
			const double cost = lo[i] * double(i + 1) + hi[i + 1] * double(nb - i - 1);
			if (cost <= bestCost)
			{
				bestCost = cost;
				bestLeftCount = i + 1;
			}
		}
	}
	outBestCost = bestCost;
	return bestLeftCount;
}

// Evaluate actual SAH cost of the split returned by SAH_Buffers::split
static double actualSplitCost(PxU32 leftCount, PxU32 nb, const PxU32* primsAfter, const PxBounds3* boxes)
{
	const PxBounds3 bl = computeBounds(primsAfter, leftCount, boxes);
	const PxBounds3 br = computeBounds(primsAfter + leftCount, nb - leftCount, boxes);
	return surfaceArea(bl) * double(leftCount) + surfaceArea(br) * double(nb - leftCount);
}

// Minimal recursive BVH builder using Gu::SAH_Buffers::split to measure full-tree SAH cost & ray visits
struct Node
{
	PxBounds3 bounds;
	int left = -1;
	int right = -1;
	PxU32 start = 0;
	PxU32 count = 0;
};

static int buildTree(
	std::vector<Node>& nodes,
	SAH_Buffers& sah,
	PxU32* prims,
	PxU32 start,
	PxU32 count,
	const PxBounds3* boxes,
	const PxVec3* centers,
	PxU32 leafLimit)
{
	const int idx = int(nodes.size());
	nodes.emplace_back();
	nodes[idx].bounds = computeBounds(prims + start, count, boxes);
	nodes[idx].start = start;
	nodes[idx].count = count;

	if (count <= leafLimit)
		return idx;

	PxU32 leftCount = 0;
	if (!sah.split(leftCount, count, prims + start, boxes, centers))
	{
		// Fallback median split on longest axis (mirrors GuAABBTree::subdivide fallback intent)
		const PxVec3 e = nodes[idx].bounds.maximum - nodes[idx].bounds.minimum;
		int axis = (e.y > e.x) ? 1 : 0;
		if (e.z > e[axis]) axis = 2;
		std::sort(prims + start, prims + start + count, [&](PxU32 a, PxU32 b) {
			return centers[a][axis] < centers[b][axis];
		});
		leftCount = count / 2;
	}

	const int l = buildTree(nodes, sah, prims, start, leftCount, boxes, centers, leafLimit);
	const int r = buildTree(nodes, sah, prims, start + leftCount, count - leftCount, boxes, centers, leafLimit);
	nodes[idx].left = l;
	nodes[idx].right = r;
	return idx;
}

static bool rayBoxIntersect(const PxVec3& ro, const PxVec3& invDir, const PxBounds3& b, float tMax)
{
	float t0 = 0.0f, t1 = tMax;
	for (int a = 0; a < 3; ++a)
	{
		float d0 = (b.minimum[a] - ro[a]) * invDir[a];
		float d1 = (b.maximum[a] - ro[a]) * invDir[a];
		if (d0 > d1) std::swap(d0, d1);
		if (d0 > t0) t0 = d0;
		if (d1 < t1) t1 = d1;
		if (t0 > t1) return false;
	}
	return true;
}

static uint64_t countRayVisits(const std::vector<Node>& nodes, int root, const PxVec3& ro, const PxVec3& invDir)
{
	int stack[128];
	int sp = 0;
	stack[sp++] = root;
	uint64_t visits = 0;
	while (sp > 0)
	{
		const Node& n = nodes[stack[--sp]];
		++visits;
		if (!rayBoxIntersect(ro, invDir, n.bounds, 1e6f))
			continue;
		if (n.left >= 0)
		{
			stack[sp++] = n.left;
			stack[sp++] = n.right;
		}
	}
	return visits;
}

static double treeSAH(const std::vector<Node>& nodes, int idx, double rootSA)
{
	const Node& n = nodes[idx];
	if (n.left < 0)
		return (surfaceArea(n.bounds) / rootSA) * double(n.count);
	return (surfaceArea(n.bounds) / rootSA)
		+ treeSAH(nodes, n.left, rootSA)
		+ treeSAH(nodes, n.right, rootSA);
}

static uint64_t xorshift64(uint64_t& s)
{
	s ^= s << 13;
	s ^= s >> 7;
	s ^= s << 17;
	return s;
}

static float rand01(uint64_t& s)
{
	return float(xorshift64(s) & 0xFFFFFF) / float(0x1000000);
}

static double nowNs()
{
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return double(ts.tv_sec) * 1e9 + double(ts.tv_nsec);
}

static int runRedTest()
{
	// Construct 9 boxes with strictly optimal split leftCount = 3 along X:
	//   Prims 0, 1: tiny boxes at x = 0.0, 0.1, centered at y = -0.01, z = -0.01 (not separable from prim 2)
	//   Prim 2: huge box spanning x = 0.45..0.55, y = -10..10, z = -10..10 (center x=0.5, y=0, z=0)
	//   Prims 3..8: 6 tiny boxes at x = 1.0..1.5, centered at y = +0.01, z = +0.01
	//   WAIT: give prims 0..1 y = -10..10? No — make prim 2 a thin-in-X tall wall (area ~808)
	//   and add a tiny box at y = -0.01, z = -0.01, plus make another box at (0.5, 0, 0) tiny!
	//   With prims {0,1} at x = 0.0..0.1, prim 2 huge at x = 0.2, prim 3 tiny at x = 0.2,
	//   prims {4..9} tiny at x = 0.3..0.8 — even simpler: use 2 huge boxes? No, we specifically
	//   want to hit the double-count at i = 2 where left=[0..2] (3 prims incl huge) vs right=[3..8] (6 tiny)
	//   beats left=[0..1] (2 tiny) vs right=[2..8] (7 prims incl huge)!
	//   By putting prim 0 at y=-0.01, prim 1 at y=+0.01, prim 2 (huge) at y=0.0, and prims 3..8 at
	//   y = [-0.01, +0.01] symmetrically, Y/Z sorts always put prim 2 in the middle (index 4).
	//   So the unique global SAH optimum over all 3 axes is X with leftCount = 3 (i = 2)!
	//   On unmodified upstream/main:
	//     At i = 2, cost reads cumulativeLower[2]*2 + cumulativeUpper[2]*7 = 9 * area(huge),
	//     double-counting prim 2 on both sides and losing to i = 1 (cost ~ 8 * area(huge))!
	const PxU32 nb = 9;
	std::vector<PxBounds3> boxes(nb);
	std::vector<PxVec3> centers(nb);
	std::vector<PxU32> prims(nb);

	// Cluster A (prims 0, 1): tiny at x = -2.0, -1.9
	boxes[0] = PxBounds3(PxVec3(-2.01f, -0.02f, -0.02f), PxVec3(-1.99f, 0.0f, 0.0f));
	boxes[1] = PxBounds3(PxVec3(-1.91f, 0.0f, 0.0f), PxVec3(-1.89f, 0.02f, 0.02f));
	// Prim 2: huge slab centered at (0, 0, 0), spanning y = [-10, 10], z = [-10, 10]
	boxes[2] = PxBounds3(PxVec3(-0.05f, -10.0f, -10.0f), PxVec3(0.05f, 10.0f, 10.0f));
	// Cluster B (prims 3..8): 6 tiny boxes at x = 1.0..1.5, symmetric around y = 0, z = 0
	for (PxU32 i = 3; i < nb; ++i)
	{
		const float x = 1.0f + float(i - 3) * 0.1f;
		const float sgn = (i % 2 == 0) ? 1.0f : -1.0f;
		const float cy = sgn * 0.01f * float(i - 2);
		const float cz = -sgn * 0.01f * float(i - 2);
		boxes[i] = PxBounds3(PxVec3(x - 0.01f, cy - 0.01f, cz - 0.01f), PxVec3(x + 0.01f, cy + 0.01f, cz + 0.01f));
	}
	// Shift cluster A symmetric centers so prim 2 sits at median index 4 on Y and Z
	// Wait: cluster B has 3 negative and 3 positive Y; cluster A has 1 negative and 1 positive Y.
	// So on Y and Z: 4 boxes < 0, prim 2 == 0, 4 boxes > 0 -> leftCount = 4 or 5 (both ~4*huge + 5*tiny > 3*huge + 6*tiny)!
	// Therefore X split at leftCount = 3 is the UNIQUE global minimum across all 3 axes!

	for (PxU32 i = 0; i < nb; ++i)
	{
		centers[i] = boxes[i].getCenter();
		prims[i] = i;
	}

	double refCost = 0.0;
	const PxU32 refLeft = refSplitSAH(nb, prims.data(), boxes.data(), centers.data(), refCost);

	SAH_Buffers sah(nb);
	PxU32 gotLeft = 0;
	const bool ok = sah.split(gotLeft, nb, prims.data(), boxes.data(), centers.data());
	const double gotCost = ok ? actualSplitCost(gotLeft, nb, prims.data(), boxes.data()) : -1.0;

	std::printf("[TEST 1] Skewed huge-box SAH split (nb=%u):\n", nb);
	std::printf("  reference optimal: leftCount=%u, actualSAH=%.2f\n", refLeft, refCost);
	std::printf("  Gu::SAH_Buffers::split: ok=%d, leftCount=%u, actualSAH=%.2f (ratio=%.4fx)\n",
		ok ? 1 : 0, gotLeft, gotCost, gotCost / refCost);

	// Check 1: must return exact optimal split leftCount == 3
	if (!ok || gotLeft != refLeft)
	{
		std::printf("  FAIL: expected leftCount=%u (actualSAH=%.2f), got leftCount=%u (actualSAH=%.2f)\n",
			refLeft, refCost, gotLeft, gotCost);
		return 1;
	}
	std::printf("  PASS\n");
	return 0;
}

static int runRandomSplitParityTest()
{
	uint64_t rng = 0x123456789ABCDEFULL;
	int mismatches = 0;
	double maxRatio = 1.0;
	int total = 0;

	for (int trial = 0; trial < 500; ++trial)
	{
		const PxU32 nb = 4 + (xorshift64(rng) % 60);
		std::vector<PxBounds3> boxes(nb);
		std::vector<PxVec3> centers(nb);
		std::vector<PxU32> prims(nb);
		for (PxU32 i = 0; i < nb; ++i)
		{
			const float cx = (rand01(rng) - 0.5f) * 100.0f;
			const float cy = (rand01(rng) - 0.5f) * 100.0f;
			const float cz = (rand01(rng) - 0.5f) * 100.0f;
			// Mix of small and large primitives
			const float s = (xorshift64(rng) % 8 == 0) ? (2.0f + rand01(rng) * 15.0f) : (0.1f + rand01(rng) * 1.5f);
			boxes[i] = PxBounds3(PxVec3(cx - s, cy - s, cz - s), PxVec3(cx + s, cy + s, cz + s));
			centers[i] = boxes[i].getCenter();
			prims[i] = i;
		}
		double refCost = 0.0;
		const PxU32 refLeft = refSplitSAH(nb, prims.data(), boxes.data(), centers.data(), refCost);
		if (refLeft == 1) continue; // upstream intentionally rejects leftCount == 1
		SAH_Buffers sah(nb);
		PxU32 gotLeft = 0;
		const bool ok = sah.split(gotLeft, nb, prims.data(), boxes.data(), centers.data());
		++total;
		if (!ok)
		{
			++mismatches;
			continue;
		}
		const double gotCost = actualSplitCost(gotLeft, nb, prims.data(), boxes.data());
		const double ratio = (refCost > 0.0) ? (gotCost / refCost) : 1.0;
		if (ratio > maxRatio) maxRatio = ratio;
		if (ratio > 1.0001) ++mismatches;
	}

	std::printf("[TEST 2] 500 random multi-scale scenes: checked=%d, suboptimal_or_failed=%d, max_cost_ratio=%.4fx\n",
		total, mismatches, maxRatio);
	return (mismatches == 0) ? 0 : 1;
}

static void runBVHQualityBenchmark()
{
	const PxU32 N = 4096;
	const PxU32 RAYS = 20000;
	uint64_t rng = 0xDEADBEEFCAFEBABEULL;

	std::vector<PxBounds3> boxes(N);
	std::vector<PxVec3> centers(N);
	for (PxU32 i = 0; i < N; ++i)
	{
		// Clustered multi-scale scene (buildings + props, representative of game/robotics scenes)
		const float clusterX = float((i % 16) / 4) * 40.0f;
		const float clusterZ = float(i % 4) * 40.0f;
		const float cx = clusterX + (rand01(rng) - 0.5f) * 20.0f;
		const float cy = (rand01(rng) - 0.5f) * 15.0f;
		const float cz = clusterZ + (rand01(rng) - 0.5f) * 20.0f;
		const float s = (xorshift64(rng) % 10 == 0) ? (3.0f + rand01(rng) * 8.0f) : (0.15f + rand01(rng) * 0.8f);
		boxes[i] = PxBounds3(PxVec3(cx - s, cy - s, cz - s), PxVec3(cx + s, cy + s, cz + s));
		centers[i] = boxes[i].getCenter();
	}

	std::vector<PxU32> prims(N);
	for (PxU32 i = 0; i < N; ++i) prims[i] = i;

	std::vector<Node> nodes;
	nodes.reserve(2 * N);
	SAH_Buffers sah(N);
	const double t0 = nowNs();
	const int root = buildTree(nodes, sah, prims.data(), 0, N, boxes.data(), centers.data(), 4);
	const double buildMs = (nowNs() - t0) * 1e-6;
	const double rootSA = surfaceArea(nodes[root].bounds);
	const double sahCost = treeSAH(nodes, root, rootSA);

	std::vector<PxVec3> rayO(RAYS), rayInvD(RAYS);
	for (PxU32 r = 0; r < RAYS; ++r)
	{
		rayO[r] = PxVec3(rand01(rng) * 160.0f - 20.0f, (rand01(rng) - 0.5f) * 40.0f, rand01(rng) * 160.0f - 20.0f);
		PxVec3 d(rand01(rng) - 0.5f, (rand01(rng) - 0.5f) * 0.3f, rand01(rng) - 0.5f);
		const float len = d.magnitude();
		if (len > 1e-6f) d *= (1.0f / len);
		else d = PxVec3(1.0f, 0.0f, 0.0f);
		rayInvD[r] = PxVec3(
			std::fabs(d.x) > 1e-6f ? 1.0f / d.x : 1e6f,
			std::fabs(d.y) > 1e-6f ? 1.0f / d.y : 1e6f,
			std::fabs(d.z) > 1e-6f ? 1.0f / d.z : 1e6f);
	}

	uint64_t totalVisits = 0;
	const double rt0 = nowNs();
	for (PxU32 r = 0; r < RAYS; ++r)
		totalVisits += countRayVisits(nodes, root, rayO[r], rayInvD[r]);
	const double rayMs = (nowNs() - rt0) * 1e-6;

	std::printf("[BENCH] N=%u multi-scale scene (leafLimit=4, %u rays):\n", N, RAYS);
	std::printf("  nodes=%zu, build_ms=%.3f, tree_SAH=%.4f, ray_visits=%llu (%.2f/ray), ray_ms=%.3f\n",
		nodes.size(), buildMs, sahCost, (unsigned long long)totalVisits, double(totalVisits) / double(RAYS), rayMs);
}

int main()
{
	SimpleAllocator alloc;
	SimpleErrorCallback err;
	PxFoundation* foundation = PxCreateFoundation(PX_PHYSICS_VERSION, alloc, err);
	if (!foundation)
	{
		std::fprintf(stderr, "PxCreateFoundation failed\n");
		return 2;
	}

	int rc = 0;
	rc |= runRedTest();
	rc |= runRandomSplitParityTest();
	runBVHQualityBenchmark();

	foundation->release();
	return rc;
}
