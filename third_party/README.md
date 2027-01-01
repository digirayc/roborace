# Third-party code

This directory holds vendored libraries. Each library keeps its upstream licence file.

## openlibm

- Name: openlibm
- Upstream: https://github.com/JuliaMath/openlibm
- Commit: `3984588f05a9b3e4248872a1850a04617f3caf03`
- Licence: mixed MIT, ISC, FreeBSD BSD-2-Clause, and Sun public notice. See `openlibm/LICENSE.md`.
- Files taken:
  - `LICENSE.md`
  - `include/openlibm_complex.h`
  - `include/openlibm_defs.h`
  - `include/openlibm_math.h`
  - `src/cdefs-compat.h`
  - `src/fpmath.h`
  - `src/math_private.h`
  - `src/math_private_openbsd.h`
  - `src/types-compat.h`
  - `src/amd64_fpmath.h`
  - `src/aarch64_fpmath.h`
  - `src/e_atan2.c`
  - `src/e_rem_pio2.c`
  - `src/e_sqrt.c`
  - `src/k_cos.c`
  - `src/k_rem_pio2.c`
  - `src/k_sin.c`
  - `src/k_tan.c`
  - `src/s_atan.c`
  - `src/s_copysign.c`
  - `src/s_cos.c`
  - `src/s_expm1.c`
  - `src/s_fabs.c`
  - `src/s_floor.c`
  - `src/s_scalbn.c`
  - `src/s_sin.c`
  - `src/s_tan.c`
  - `src/s_tanh.c`
- Not taken: assembly sources, architecture directories other than the two fpmath headers above, long-double sources, `test/` (two files there are LGPL), and `s_fma.c`.
- Changes:
  - Every vendored math function and kernel is renamed with the prefix `rcm_`.
  - Long-double weak aliases were removed so the objects export only the double `rcm_` symbols.
  - Left shifts of possibly negative signed exponents were rewritten as unsigned shifts, then converted back. The numeric result is the two's-complement value the original code relied on, without undefined behaviour under UndefinedBehaviorSanitizer.
  - The `ldexp` alias of `rcm_scalbn` in `src/s_scalbn.c` was removed so the archive exports no unprefixed math name.
  - `src/e_exp.c` is not vendored. `tanh` uses `expm1`.
  - `include/rcm_math.h` was added as the declaration header used by the core.
  - The unused umbrella header `include/openlibm.h` was not kept, because it includes fenv headers that this subset does not vendor.

## yyjson

- Name: yyjson
- Upstream: https://github.com/ibireme/yyjson
- Commit: `6447536015f3d600f3d65323b10976103b337ca7`
- Licence: MIT. See `yyjson/LICENSE`.
- Files taken:
  - `LICENSE`
  - `src/yyjson.c`
  - `src/yyjson.h`
- Not taken: documentation, tests, and the writer. The library is built with `YYJSON_DISABLE_WRITER` and `YYJSON_DISABLE_NON_STANDARD`.
- Changes: none. `YYJSON_DISABLE_FAST_FP_CONV` is not defined, so number parsing stays correctly rounded and independent of the locale.
