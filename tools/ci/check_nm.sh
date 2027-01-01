#!/bin/sh
# SPDX-License-Identifier: MIT
set -eu
lib="$1"
# Undefined symbols of the static library must not include system math.
if nm -u "$lib" | grep -E '[[:space:]](sin|cos|tan|asin|acos|atan|atan2|sinh|cosh|tanh|exp|exp2|expm1|log|log2|log10|pow|sqrt|cbrt|hypot|fabs|floor|ceil|trunc|round|rint|fmod|remainder|copysign|fmin|fmax|fma|erf|erfc|tgamma|lgamma|j0|j1|jn|y0|y1|yn|sinl|cosl|tanl|sqrtf|sinf|cosf)(@|$| )'; then
    echo "library needs a system math symbol" >&2
    exit 1
fi
echo "nm: no system math symbols"
nm -u "$lib"
