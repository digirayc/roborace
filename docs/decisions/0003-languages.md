# Implementation languages

## Context

A race must be repeatable down to the last bit. Computers of different makes can round numbers differently, and tiny differences can grow until another car wins. The race core and the on-car controller must run in many places. Training must connect to the race core and stay fast on an ordinary computer. Authors still need freedom to experiment.

## Decision

The race core, the brain runtime and the on-car controller are written in C. Training is written in C++. Bit-identical results are secured by a bundled math library and fixed compiler flags.

Authors may experiment in any language. A candidate is judged only when run by the official C runtime. A method enters a release after its training is ported to C++ and the gain is reproduced. The author may do that port, or leave it to someone else; the credit stays with the author either way.

## Alternatives

- One language for every part of the project.
- Training and judging in the author’s own language and runtime.
- Relying on each platform’s default math library and compiler flags.

## Consequences

Official runs stay comparable across machines. Experimentation stays open, but only the official C runtime decides a candidate. A training idea is not released until the C++ port reproduces the gain. C requires automatic checks and human review against memory mistakes. Training is the least settled choice: most camera-driving research is in Python, and the question will be looked at again before the camera version begins.
