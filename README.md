# Roborace

Roborace is an open racing series in which every car is driven by the same AI. There is **one shared brain** and **different cars**. Nobody brings a secret driver. What differs is the car, and the life each copy of the AI has lived in it.

The brain is the shared driving software. It is open source, everyone develops it together, and installing the official release is the ticket to the grid. A pilot is one copy of the brain plus its own memory. The car is the pilot’s body; teams design it.

This project is not affiliated with the former Roborace company or the RoboRacer (F1TENTH) series.

The full design, the first experiments, and the open questions are in the [project whitepaper](WHITEPAPER.md).

## Status

Phase 0, nothing to run yet. No race software has been released.

## Build and test

The race core is a C11 library. Configure and run the tests with CMake and Ninja:

```
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
```

`ctest` checks the self-test bits, the public API, the vehicle properties, the reference comparison, the committed per-preset trajectories, tracks, contact and the committed race bits. Rebuild with `-DCMAKE_BUILD_TYPE=Debug` to repeat the trajectory and race-bit checks at `-O0`. The core can load a closed track, resolve car and wall contact, and report contact and line-crossing events.

## How to help

- If you build cars, say what would make you enter and what would stop you.
- If you work on AI or robotics, help shape the brain, try to break the published results, or point to open work this project should build on.
- If you run a track, a club or a university lab, you could host one of the first events.
- If you love racing, watch the first test races and say honestly whether you were bored.

Conversation belongs on GitHub. The working rules for changes are in [CONTRIBUTING.md](CONTRIBUTING.md). Please follow the [code of conduct](CODE_OF_CONDUCT.md).

Code and trained brains are under the [MIT licence](LICENSE). Race logs and data are CC0. The code is not for public roads.
