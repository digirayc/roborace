# Tracks

These track files are original to this project and are dedicated to the public domain under [CC0 1.0](https://creativecommons.org/publicdomain/zero/1.0/).

Both tracks start at `(0, 0)` heading along `+x`. Each centreline element is divided into the smallest number of equal parts that are at most 0.25 m long. Widths are constant on each side.

## oval

A stadium: 10 m straight, left 180° of radius 3 m, 10 m straight, left 180° of radius 3 m. Width 1.25 m on each side. Timing lines at points 20 and 78. The first line is the start and finish.

## course

A closed lap with a hairpin and a chicane: 16 m, left 180° of radius 1.6 m, 5 m, right 90° of radius 2 m, 3 m, left 90° of radius 2 m, then a chicane of right 40°, left 80° and right 40°, each of radius 2 m, then `7 - 8 * sin(40°)` m, left 90° of radius 2.5 m, 5.2 m, left 90° of radius 2.5 m. Width 1.1 m on each side. Timing lines at points 40, 85 and 167. The first line is the start and finish.

`tools/tracks/generate_tracks.c` writes both files. A test regenerates them and compares the bytes with the committed files.
