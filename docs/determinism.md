# Determinism

The same inputs must produce bit-identical outputs on every supported machine.

## Rules and enforcement

1. All simulation arithmetic is `double`. The core static-asserts `FLT_EVAL_METHOD == 0` and IEEE-754 binary64 (`sizeof(double) == 8`, 53-bit mantissa).
2. The library and the vendored math library are built with `-ffp-contract=off -fno-fast-math`. The build never uses `-Ofast`, `-ffast-math`, `fma()` or SIMD intrinsics.
3. The core never calls the system math library. The needed double generic C sources of openlibm are vendored and every math function is renamed with the prefix `rcm_`. CI checks with `nm` that every exported name starts with `rc_` or `rcm_`, and that every undefined name is `rc_`, `rcm_`, or one of `memcpy`, `memset`, `__stack_chk_fail` and `__stack_chk_guard`.
4. CI disassembles the library on x86_64 and aarch64 and fails if it finds a fused multiply-add (`fmadd`, `fmsub`, `fnmadd`, `fnmsub`, `fmla`, `fmls`, `vfmadd*`, `vfmsub*`, `vfnmadd*`, `vfnmsub*`).
5. `rc_selftest()` recomputes committed bit patterns: `(1 + 2^-27) * (1 - 2^-27) + (-1)` with volatile operands, which is `+0` when rounded separately and `-2^-54` when fused; the default rounding of `1 + 2^-53` from volatile operands; and one value of each vendored math function used by the core. `rc_race_init()` runs the self-test and refuses to start with `RC_ERR_SELFTEST` if it fails.
6. A separate CI build on GCC 13 and Clang 18, Linux x86_64 and Linux aarch64, compiles the library with `-ffp-contract=fast` and, on x86_64, `-mfma`. That build passes only if `rc_selftest()` and `rc_race_init()` both return `RC_ERR_SELFTEST`.
7. The core is single-threaded. It reads no clock, environment, locale or file. It allocates no memory and has no mutable global state.
8. This task uses no random generator. Tests that need random inputs keep their own seeded generator and print the seed on failure.
9. Contact resolution is canonical. Each velocity round takes the contact with the highest approach speed. Approach speeds closer than `1e-12` m/s count as equal. A tie goes to car pairs before walls, then to the lower car numbers. All approaching contacts of the same pair, or of the same car with the walls, are treated together. Position correction walks car pairs in order of their numbers, then cars against walls.
10. Non-finite or out-of-range commands are rejected with a status. The core never clamps NaN. A failed call leaves outputs unchanged.
11. Any future hash is computed over explicitly serialised fields, never over raw structs.

## Compiler flags

Our sources compile as C11 with `-std=c11 -Wpedantic` and the warning set required by the task, with warnings as errors. Vendored math sources use the same floating-point flags and `-fno-builtin`, without `-Werror`.

## Golden trajectories

Each preset has one committed trajectory. The test starts from rest, applies full drive until speed exceeds `v_switch`, steers at the limit, brakes through zero, then reverses, and compares the seven final state fields as raw IEEE bits. CI repeats that check on GCC and Clang, Linux x86_64 and Linux aarch64, `-O0` and `-O3`.

## Golden race

One committed race runs 500 driver steps on `course.json` with default, touring, sprint and default. The test compares the seven final state fields of each car as raw IEEE bits, the total event count, and a 64-bit FNV-1a hash of every event. The hash writes each event field in this order, little-endian: `type`, `tick`, `fraction`, `car_a`, `car_b`, `wall_side`, `wall_seg`, `line`, `direction`, `impulse`, `x`, `y`. CI repeats that check in the same eight configurations as the trajectories.
