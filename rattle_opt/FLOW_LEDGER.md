# Flow Ledger: NVIDIA-Omniverse/PhysX (`Gu::SAH_Buffers::split`)

## Policy & Integration Gate
- **Upstream:** `NVIDIA-Omniverse/PhysX`, base branch `main`, baseline commit `f87feb8a` (`ovphysx-0.8.1`).
- **Effective license:** Root `LICENSE.md` is BSD-3-Clause; `physx/LICENSE.md`, `GuSAH.cpp`, and `GuSAH.h` are SPDX `Apache-2.0`. Permissive (`rattle-opt` may be published).
- **AI policy:** No AI ban; repo ships `AGENTS.md` describing AI-agent usage.
- **DCO:** `CONTRIBUTING.md` requires `Signed-off-by:` on every commit (`git commit -s`).
- **Issue-first note:** `.github/PULL_REQUEST_TEMPLATE.md` requests linking a bug-report Issue if applicable; `CONTRIBUTING.md` allows opening a bug-fix PR directly with a bug description.
- **Open PRs/issues touching `SAH`:** None.

## Rattle Proof Verdict (`rattle-opt`)
- **Crates:** `//base:physx_base`, `//opt:physx_opt`, `//:physx_bridge`, `//:libphysx_rattle.so` (`#![targets("x86_64-linux")]`, `#![total]`, `proved = True`, 0 axioms, 0 `unsafe`).
- **Reuse:** Depends on `@rattle_dsp_proofs//dsp_core` (`add32`, `mul32`, `sub32`, `load_f32x8`, `store_f32x8`, `Lanes`, `Geom`, `Canon`, `SimdLanes`) and `@rattle_dsp_proofs//spatial_hpc/arborx:arborx_kernels`. `dup_scan.py --min 2` reports 0 duplicates.
- **Proved properties:**
  - `fixed_partition_sum`: `(i + 1) + (nb - (i + 1)) == nb` for `i + 1 < nb`.
  - `fixed_partition_nonempty`: `0 < i + 1` and `0 < nb - (i + 1)`.
  - `fixed_indices_in_bounds`: `i < nb` and `i + 1 < nb`.
  - `buggy_partition_double_counts`: `(i + 1) + (nb - i) == nb + 1`.
  - `buggy_left_weight_zero_at_0`: `0 != 1`.
  - `sah_area_q_eq_twice_half_area`: exact rational identity linking `GuSAH.cpp::getSurfaceArea` to `dsp_core`'s `bbox_half_area_q`.
  - `sah_half_area_batch_base` / `sah_half_area_batch_opt`: 0-ULP IEEE-754 binary32 equivalence (`24` `ymm` instructions, `0` `ud2`).
  - `sah_cost_eval_batch_base` / `sah_cost_eval_batch_opt`: 0-ULP IEEE-754 binary32 equivalence (`36` `ymm` instructions, `0` `ud2`).
  - `sah_split_costs_fixed_base`: fixed split-cost loop matching `cumulativeLower[i] * float(i + 1) + cumulativeUpper[i + 1] * float(nb - i - 1)` for `2 <= nb <= 16777216`.
- **Rattle test verdict:** `bazel test //base/... //opt/...` PASSED (2/2 tests); `bazel build //:physx_bridge //:libphysx_rattle.so` succeeded.
- **Rattle planted-bug check:** Replacing `cum_upper[left_cnt]` with `cum_upper[i]` failed proof checking (`sf_base-preserved`, exit 1); restored cleanly.
- **Direct C++ FFI parity (`-O3 -ffp-contract=off`):** PASS (0 ULP across 10 sizes from 2 to 1025).
- **Rattle FFI benchmark (`cost_eval`, N=4096, 200 rounds, CPU 0):** `base = 918.5 ns`, `opt_avx2 = 779.0 ns` (`1.18x`).

## Native Fix Verification (`fix/gusah-split-off-by-one`, commit `faddfdb0`)
- **Patch:** `physx/source/geomutils/src/GuSAH.cpp` lines 126-129 (3 insertions, 3 deletions).
- **Red-on-upstream test 1 (skewed 9-box scene, unique optimum `leftCount = 3`):**
  - Unmodified `upstream/main`: `leftCount = 4`, `actualSAH = 4167.66` (`1.4390x` worse). FAIL.
  - Fixed: `leftCount = 3`, `actualSAH = 2896.23` (`1.0000x`). PASS.
- **Red-on-upstream test 2 (500 random multi-scale scenes):**
  - Unmodified `upstream/main`: `386 / 500` suboptimal or failed (`77.2%`), max cost ratio `6.6986x`. FAIL.
  - Fixed: `0 / 500` suboptimal or failed (`0.0%`), max cost ratio `1.0000x`. PASS.
- **20-round interleaved pinned CPU-0 benchmark (N=4096 clustered multi-scale scene, leafLimit=4, 20000 rays, AMD Ryzen 9 7900X3D, x86-64 Linux, GCC 16.2.1 `-O3`):**
  - Nodes: `2879` -> `2799` (`-2.78%`)
  - Tree SAH cost: `46.9061` -> `43.2230` (`-7.85%`)
  - Ray-AABB node visits: `1224638` (`61.23/ray`) -> `1151056` (`57.55/ray`, `-6.01%`)
  - Build time (median): `4.609 ms` -> `4.752 ms` (`+3.10%`)
  - Ray time (median, minimal box-visit loop): `16.105 ms` -> `16.252 ms` (`+0.91%`)
- **Native planted-bug checks:**
  - `cumulativeUpper[i + 1]` -> `cumulativeUpper[i]`: exit `1` (`350 / 500` suboptimal, max `1.7817x`).
  - `float(i + 1)` -> `i`: exit `1` (`59 / 500` suboptimal, max `1.2303x`).
  - `float(nb - i - 1)` -> `float(nb - i)`: exit `1` (`50 / 500` suboptimal, max `1.1421x`).
- **Build & sanitizers:**
  - `PhysXFoundation` + `PhysXCommon` (202/202 TUs): clean with GCC 16.2.1 `-Wno-error=free-nonheap-object` (for unrelated `GuBVH.cpp:214`).
  - `GuSAH.cpp.o`: clean with `-O3 -Wall -Werror`.
  - ASan + UBSan (`-fno-sanitize=vptr`): exit `0`, zero findings.
  - Object size (`size`): `2076` -> `2089` text bytes (`+13`), `8` data, `0` bss.
  - Static stack (`-fstack-usage`): `128` -> `128` bytes in `SAH_Buffers::split` (`0` increase).
