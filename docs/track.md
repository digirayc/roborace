# Track

A track is a closed centreline. Each point has `x`, `y`, a width to the left and a width to the right, seen in the direction of travel.

The direction at a point is the normalised sum of the unit directions of its two neighbouring segments. The left normal is that direction rotated a quarter turn counter-clockwise. The left and right wall points lie on that normal at the given widths. Joining wall points in order gives the left and the right wall. Everything beyond a wall is solid.

Cross-section `i` is the straight line from right wall point `i` to left wall point `i`. Timing lines are cross-sections, given as strictly increasing point indices. The first one is the start and finish line.

## Storage

The core allocates nothing. `rc_track_build` validates the input and writes a caller-owned `rc_track`. A race only reads the track. The track must outlive every race that uses it and must not change while those races run.

On error, `rc_track_build` may change the storage and then sets `point_count` to 0, so that `rc_race_init` and `rc_track_locate` reject it. `rc_track_locate` leaves its outputs unchanged.

## Validation

`rc_track_build` returns `RC_ERR_TRACK` unless all of this holds:

- 8 to 4096 points, 1 to 16 lines
- every number finite, `|x|` and `|y|` at most 10,000 m, widths above 0 and at most 100 m
- centreline segments at least 0.05 m long, wall segments at least 0.001 m. The closing segment counts. A repeated first point is an error
- both wall points `i+1` lie ahead of cross-section `i`, and both wall points `i` lie behind cross-section `i+1`
- no wall segment crosses any other wall segment, left or right, except for neighbours sharing a point
- the solid is at least 0.2 m thick: from each wall point, a 0.2 m line straight away from the track along the mean normal touches no wall segment except the two that share this point

A non-finite coordinate returns `RC_ERR_NONFINITE`.

## Position

`rc_track_locate` returns the segment, the distance along the centreline and the signed lateral offset. Left is positive.

The point belongs to segment `i` if it lies on or ahead of cross-section `i`, behind cross-section `i+1`, and between the walls. The search does not use the nearest centreline point: where two parts of a track run side by side, that can pick the wrong segment.

With `d0` and `d1` the distances from the point to cross-sections `i` and `i+1`, `u = d0 / (d0 + d1)`. The distance is `s_i + u * length_i`. The lateral offset is the signed distance from the query point to the centreline point at `u`. Left is positive. A point outside the walls returns `RC_ERR_RANGE`.

## File format

A track file is JSON with exactly these keys: `format` (`"race-track"`), `version` (1), `name`, `points` (arrays of four numbers: x, y, left, right), `lines` (array of integers). A missing, unknown or repeated key, a wrong type, or extra content after the object is an error. Keys and the format string are compared by length as well as by bytes. A line index that does not fit in an `int` is an error. Trailing white space after the object is allowed. Anything else after the object is an error.

`cli/track_json.c` reads a buffer of at most 1 MiB, fills arrays given by the caller, and returns a status. It opens no files. Number parsing uses yyjson with fast floating-point conversion, so the result does not depend on the locale. The core library does not depend on yyjson or on the reader.
