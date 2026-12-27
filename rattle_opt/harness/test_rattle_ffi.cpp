// SPDX-License-Identifier: Apache-2.0
// Direct C++ FFI parity harness calling libphysx_rattle.so alongside C++ reference
// implementations matching GuSAH.cpp (`-ffp-contract=off`, exact IEEE-754 binary32).

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>
#include <time.h>

#include "physx_rattle.h"

static uint64_t xorshift64(uint64_t& s)
{
	s ^= s << 13;
	s ^= s >> 7;
	s ^= s << 17;
	return s;
}

static float randF(uint64_t& s)
{
	return (float(xorshift64(s) & 0xFFFFFF) / float(0x1000000)) * 20.0f - 10.0f;
}

static bool sameBits(float a, float b)
{
	if (std::isnan(a) && std::isnan(b)) return true;
	uint32_t ua, ub;
	std::memcpy(&ua, &a, 4);
	std::memcpy(&ub, &b, 4);
	return ua == ub;
}

static double nowNs()
{
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return double(ts.tv_sec) * 1e9 + double(ts.tv_nsec);
}

int main()
{
	const size_t sizes[] = {2, 3, 7, 8, 9, 15, 16, 17, 255, 1025};
	uint64_t rng = 0x9E3779B97F4A7C15ULL;

	for (size_t n : sizes)
	{
		std::vector<float> minx(n), miny(n), minz(n), maxx(n), maxy(n), maxz(n);
		std::vector<float> pb(n), pa(n), nl(n), nr(n);
		std::vector<float> ha_b(n), ha_o(n), ha_c(n);
		std::vector<float> sc_b(n), sc_o(n), sc_c(n);
		std::vector<float> sf_b(n - 1), sf_c(n - 1);

		for (size_t i = 0; i < n; ++i)
		{
			minx[i] = randF(rng); miny[i] = randF(rng); minz[i] = randF(rng);
			maxx[i] = minx[i] + std::fabs(randF(rng)) + 0.01f;
			maxy[i] = miny[i] + std::fabs(randF(rng)) + 0.01f;
			maxz[i] = minz[i] + std::fabs(randF(rng)) + 0.01f;
			pb[i] = std::fabs(randF(rng)) * 10.0f;
			pa[i] = std::fabs(randF(rng)) * 10.0f;
			nl[i] = float(i + 1);
			nr[i] = float(n - i);
		}

		// C++ reference (-ffp-contract=off)
		for (size_t i = 0; i < n; ++i)
		{
			const float ex = maxx[i] - minx[i];
			const float ey = maxy[i] - miny[i];
			const float ez = maxz[i] - minz[i];
			ha_c[i] = ((ex * ey) + (ex * ez)) + (ey * ez);
			sc_c[i] = (pb[i] * nl[i]) + (pa[i] * nr[i]);
		}
		for (size_t i = 0; i + 1 < n; ++i)
			sf_c[i] = (pb[i] * float(i + 1)) + (pa[i + 1] * float(n - i - 1));

		physx_rattle_sah_half_area_base(
			minx.data(), n, miny.data(), n, minz.data(), n,
			maxx.data(), n, maxy.data(), n, maxz.data(), n,
			ha_b.data(), n);
		physx_rattle_sah_half_area_opt(
			minx.data(), n, miny.data(), n, minz.data(), n,
			maxx.data(), n, maxy.data(), n, maxz.data(), n,
			ha_o.data(), n);
		physx_rattle_sah_cost_eval_base(
			pb.data(), n, pa.data(), n, nl.data(), n, nr.data(), n, sc_b.data(), n);
		physx_rattle_sah_cost_eval_opt(
			pb.data(), n, pa.data(), n, nl.data(), n, nr.data(), n, sc_o.data(), n);
		physx_rattle_sah_split_costs_fixed_base(
			pb.data(), n, pa.data(), n, n, sf_b.data(), n - 1);

		for (size_t i = 0; i < n; ++i)
		{
			if (!sameBits(ha_b[i], ha_c[i]) || !sameBits(ha_o[i], ha_c[i]))
			{
				std::fprintf(stderr, "HALF_AREA mismatch n=%zu i=%zu\n", n, i);
				return 1;
			}
			if (!sameBits(sc_b[i], sc_c[i]) || !sameBits(sc_o[i], sc_c[i]))
			{
				std::fprintf(stderr, "COST_EVAL mismatch n=%zu i=%zu\n", n, i);
				return 1;
			}
		}
		for (size_t i = 0; i + 1 < n; ++i)
		{
			if (!sameBits(sf_b[i], sf_c[i]))
			{
				std::fprintf(stderr, "SPLIT_FIXED mismatch n=%zu i=%zu\n", n, i);
				return 1;
			}
		}
	}

	// Quick pinned benchmark: Rattle scalar vs Rattle AVX2 f32x8 on N=4096 split costs
	const size_t N = 4096;
	std::vector<float> pb(N, 3.5f), pa(N, 4.25f), nl(N), nr(N), out_b(N), out_o(N);
	for (size_t i = 0; i < N; ++i) { nl[i] = float(i + 1); nr[i] = float(N - i); }
	for (int w = 0; w < 50; ++w) {
		physx_rattle_sah_cost_eval_base(pb.data(), N, pa.data(), N, nl.data(), N, nr.data(), N, out_b.data(), N);
		physx_rattle_sah_cost_eval_opt(pb.data(), N, pa.data(), N, nl.data(), N, nr.data(), N, out_o.data(), N);
	}
	const int ROUNDS = 200;
	double t_base = 0.0, t_opt = 0.0;
	for (int r = 0; r < ROUNDS; ++r) {
		double t0 = nowNs();
		physx_rattle_sah_cost_eval_base(pb.data(), N, pa.data(), N, nl.data(), N, nr.data(), N, out_b.data(), N);
		double t1 = nowNs();
		physx_rattle_sah_cost_eval_opt(pb.data(), N, pa.data(), N, nl.data(), N, nr.data(), N, out_o.data(), N);
		double t2 = nowNs();
		t_base += (t1 - t0);
		t_opt += (t2 - t1);
	}
	std::printf("FFI parity PASS (0 ULP, 10 sizes from 2 to 1025, -ffp-contract=off)\n");
	std::printf("Rattle cost_eval N=4096 (200 rounds): base=%.1f ns, opt_avx2=%.1f ns (%.2fx)\n",
		t_base / ROUNDS, t_opt / ROUNDS, t_base / t_opt);
	return 0;
}
