# Target Sheet: NVIDIA-Omniverse/PhysX (`Gu::SAH_Buffers::split`)

## Integration & Policy Rules
- **Repository:** `NVIDIA-Omniverse/PhysX` (base branch: `main`, HEAD: `f87feb8a` / `ovphysx-0.8.1`).
- **Root license:** BSD-3-Clause (`LICENSE.md`).
- **Subtree / target file license:** Apache-2.0 (`physx/LICENSE.md`, `physx/source/geomutils/src/GuSAH.cpp`, `physx/source/geomutils/src/GuSAH.h`). Permissive; `rattle-opt` may be published on the fork.
- **AI policy:** No AI ban. Repository ships `AGENTS.md` (lines 1-27) describing AI-agent use cases (`ovphysx`, `physx/`, `blast/`, `flow/`).
- **DCO / signing:** Mandatory per `CONTRIBUTING.md` ("Any contribution which contains commits that are not Signed-Off will not be accepted"). Use `git commit -s` on every commit.
- **Issue-first guidance:** `.github/PULL_REQUEST_TEMPLATE.md` suggests opening a bug report Issue and linking it. `CONTRIBUTING.md` allows opening a bug-fix PR directly with a clear bug description. No issue is opened unasked; we flag the PR template note in handoff.
- **Open PRs / issues touching SAH:** None (`gh pr list --search SAH` and `gh issue list --search SAH` returned empty).
- **Formatting / warning gates:** PhysX compiles with `-Wall -Wextra -Werror` under CMake Release. Under GCC 16.2.1, `GuSAH.cpp.o` compiles cleanly with `-O3 -Wall -Werror`; full `PhysXCommon` requires `-Wno-error=free-nonheap-object` for an unrelated warning in `GuBVH.cpp:214`.

## Target & Callers
- **File:** `physx/source/geomutils/src/GuSAH.cpp:35-169`
- **Symbol:** `physx::Gu::SAH_Buffers::split`
- **Shipped callers:**
  - `Gu::AABBTreeBuildNode::subdivideSAH` (`physx/source/geomutils/src/GuAABBTree.cpp:269`, used when `params.mBuildStrategy == BVH_SAH`, wired via `GuCookingBVH.cpp:26`).
  - `local_Subdivide_SAH` (`physx/source/geomutils/src/mesh/GuBV4Build.cpp:230`, used when `strategy == BV4_SAH`, wired via `GuCookingTriangleMesh.cpp:1086` and `GuBV32Build.cpp:642`).
- **Scope:** Correctness fix strictly limited to `GuSAH.cpp:125-129` (no speculative perf rewrites mixed into this PR).
- **Numerical contract:** Regime B (exact IEEE-754 binary32 op order on `x86_64-linux`, `-ffp-contract=off` for parity) + Regime A exact partition counts `(i + 1) + (nb - i - 1) == nb`, `0 < i + 1`, `0 < nb - i - 1`.

## Defect Analysis (`GuSAH.cpp:116-136`)
- `cumulativeLower[i]` holds the surface area of the union of `sorted[0..i]` (`i + 1` primitives).
- `cumulativeUpper[nb - i - 1]` holds the surface area of the union of `sorted[nb - i - 1 .. nb - 1]`, so `cumulativeUpper[j]` holds the union of `sorted[j .. nb - 1]` (`nb - j` primitives).
- At lines 123-129, upstream computes:
  ```cpp
  const float pBelow = cumulativeLower[i];
  const float pAbove = cumulativeUpper[i];
  const float cost = (pBelow * i + pAbove * float(nb - i));
  ```
  - This double-counts primitive `i` in both `lower` and `upper` (sum of weights `i + (nb - i) = nb`, while actual covered primitive counts sum to `(i + 1) + (nb - i) = nb + 1`).
  - Left side `cumulativeLower[i]` (covering `i + 1` primitives) is multiplied by `i` instead of `float(i + 1)` — weighting `cumulativeLower[0]` by `0` instead of `1`.
  - Right side reads `cumulativeUpper[i]` (covering `nb - i` primitives, including `i`) instead of `cumulativeUpper[i + 1]` (covering `nb - i - 1` primitives) with weight `float(nb - i - 1)`.
- Compare the commented-out reference directly above at `GuSAH.cpp:71-81`:
  `auto cost = bbox.half_area() * (i + 1 - begin) + costs[axis][i + 1];`
- Fix (loop runs `0 <= i < nb - 1`, so `i + 1 < nb` is always in bounds):
  ```cpp
  const float pBelow = cumulativeLower[i];
  const float pAbove = cumulativeUpper[i + 1];
  const float cost = (pBelow * float(i + 1) + pAbove * float(nb - i - 1));
  ```
- Unchanged fallback: `leftCount = bestIndex + 1; if (leftCount == 1 || leftCount == nb) return false;` is left untouched to keep the PR strictly minimal.

## Verification Environment
- **Host:** AMD Ryzen 9 7900X3D, x86-64 Linux
- **Compiler:** GCC 16.2.1 (`g++`), CMake 4.5.1, Ninja 1.13.2
- **Bazel:** 9.4.0 (`RATTLE_BAZEL_DISK_CACHE=$HOME/.cache/rattle-bazel-disk-cache`, `--jobs=2`)
- **Cross-arch / hardware:** Not tested on ARM64 / Windows / macOS.
