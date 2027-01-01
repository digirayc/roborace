# Determinism

The same inputs must produce bit-identical outputs on every supported machine.

## Rules and enforcement

1. All simulation arithmetic is `double`. The core static-asserts `FLT_EVAL_METHOD == 0` and IEEE-754 binary64 (`sizeof(double) == 8`, 53-bit mantissa).
2. The library and the vendored math library are built with `-ffp-contract=off -fno-fast-math`. The build never uses `-Ofast`, `-ffast-math`, `fma()` or SIMD intrinsics.
3. The core never calls the system math library. The needed double generic C sources of openlibm are vendored and every math function is renamed with the prefix `rcm_`. CI checks with `nm` that the finished library has no undefined math symbol.
4. CI disassembles the library on x86_64 and aarch64 and fails if it finds a fused multiply-add (`fmadd`, `fmsub`, `fnmadd`, `fnmsub`, `fmla`, `fmls`, `vfmadd*`, `vfmsub*`, `vfnmadd*`, `vfnmsub*`).
5. `rc_selftest()` recomputes committed bit patterns: one expression that changes if multiply and add are fused, the default rounding of `1 + 2^-53`, and one value of each vendored math function. `rc_race_init()` runs the self-test and refuses to start with `RC_ERR_SELFTEST` if it fails.
6. The core is single-threaded. It reads no clock, environment, locale or file. It allocates no memory and has no mutable global state.
7. This task uses no random generator. Tests that need random inputs keep their own seeded generator and print the seed on failure.
8. Contact is not part of this revision. When contact is added, resolution order will be canonical: sorted by car index, then by wall segment index.
9. Non-finite or out-of-range commands are rejected with a status. The core never clamps NaN. A failed call leaves outputs unchanged.
10. Any future hash is computed over explicitly serialised fields, never over raw structs.

## Compiler flags

Our sources compile as C11 with `-std=c11 -Wpedantic` and the warning set required by the task, with warnings as errors. Vendored math sources use the same floating-point flags and `-fno-builtin`, without `-Werror`.

## Golden trajectories

Each preset has one committed trajectory. The test starts at `vx = 3` m/s, runs 2500 physics steps with a square-wave steer of `±0.12` rad and a switch from `+2` to `-1` m/s² at step 800, then compares the seven final state fields as raw IEEE bits. CI repeats that check on GCC and Clang, Linux x86_64 and Linux aarch64, `-O0` and `-O3`.
