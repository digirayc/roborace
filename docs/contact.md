# Contact

## Detection

Each car is a rectangle of `length` by `width`. The rectangle centre is `(lf - lr) / 2` ahead of the centre of gravity.

Car to car uses the separating axis theorem on the four face normals. The axis of least overlap gives the normal. The contact has one or two points, found by clipping the facing edge of one car against the face of the other.

Car to wall has two kinds of contact.

1. Car corner. The nearest point over all wall segments is found. If the corner is on the solid side of that point, it is a contact. The normal runs from the wall point to the corner, and the depth is the distance. If the nearest point is shared by two segments, the sum of the two wall-segment normals decides the side.
2. Wall point inside the car. Only car faces whose outward normal is opposed to the inward wall normal by a cosine of at least 0.5 are considered. Of these, the face of least depth is taken. Only the deepest such point per car and wall side is kept.

Neighbouring wall segments are grouped by sixteens, and each group has a precomputed axis-aligned box. Distant groups are skipped with that box test. The result is the same as checking every segment.

## Response

Contact parameters belong to the race: restitution from 0 to 1 and Coulomb friction of 0 or more, separately for car to car and car to wall. The defaults are 0.2 and 0.3 for both. These are assumptions, not measurements.

Velocities are solved in the world frame and written back with the final yaw. A car with no contact in a tick keeps the bits of `rc_vehicle_step` and is not converted.

Contacts are detected once for the velocity stage, because the positions do not change during that stage.

For one contact point with approach speed `un < 0` along the normal:

1. The impulse that brings the relative velocity at the point to zero is found from the full 2×2 matrix, including the coupling between the normal and the tangent.
2. If the normal part is not positive, or the tangential part exceeds friction times the normal part, the sliding solution is used: normal velocity zero, tangential part exactly at the friction limit, with the sign from step 1.

The velocity stage then has four steps.

1. **Stop.** The rounds run with restitution 0. Each impulse of a group is divided by the number of all points in the group. The impulse that each contact point receives is added up.
2. **Give back.** For every point that approached faster than 0.1 m/s before the stop, its whole added-up impulse is applied once more, multiplied by its restitution. All of those impulses are applied together.
3. **Energy limit.** If kinetic energy is now above its value before the stop, all impulses of the give-back are scaled by one common factor between 0 and 1, so that energy equals that earlier value. After the stop the velocities are known, and each give-back impulse changes velocity in proportion to the factor, so energy is a quadratic function of the factor and the factor has a closed form. The stop cannot raise energy, and the scaled give-back is chosen so that energy cannot pass the value before the stop.
4. **Stop again.** The stop rounds run once more, because in a pile the give-back can push a car into another one.

The limit of 1024 rounds applies to each stop. Events report the total of all impulses.

Each stop round takes the contact with the highest approach speed. Approach speeds closer than `1e-12` m/s count as equal. A tie goes to car pairs before walls, then to the lower car numbers. All approaching contacts of the same pair, or of the same car with the walls, are treated together. The same order is stated in `docs/determinism.md`.

After the velocities, overlap is removed. Cars move and turn along the contact normal in proportion to inverse mass and inverse inertia, leaving 0.5 mm or less. A remaining overlap within 1e-12 m of that 0.5 mm counts as reached, so a remainder of a few ulps does not keep the solver running. Velocity solving does not move the cars, so the contacts already found are checked first. If none is deeper than that slop, the poses stay as they are. Otherwise contacts are detected again on every pass. The correction is shared equally between the points of one pair. From the ninth pass on, the correction is multiplied by 1.5. Position passes change no world-frame velocity, so they cannot add kinetic energy. There are at most 1024 passes.

## Limits

At the end of a tick no car is more than 10 mm inside a wall or another car.

Tunnelling is impossible while no point of a car body moves faster than 50 m/s. The smallest car is 0.15 m, the solid is at least 0.2 m thick, a tick may leave 10 mm of overlap, and the step is 1 ms. In 1 ms a point at 50 m/s moves 50 mm. A body that starts at most 10 mm inside the near side of a wall or another car cannot reach the far side of a 0.15 m body or a 0.2 m solid in that step.

## Events

A driver step writes events into a caller buffer. The capacity must be at least `RC_MAX_EVENTS_PER_DRIVER_STEP` (4080). That bound is 20 ticks times 28 car pairs, 8 cars times 6 wall contacts, and 8 cars times 16 lines. A smaller buffer returns `RC_ERR_BUFFER` before the race changes. The events are written into the caller buffer directly. On error the race and the event count stay unchanged, and the buffer may change.

`CarContact` names both cars, lower number first, the size of the total impulse, and the contact point. `WallContact` names the car, the wall side (0 left, 1 right), the segment, the impulse size and the point. Contact fraction is 1. A contact event is written only when the impulse is above zero. The point is the mean of the contact points, weighted by normal impulse.

`LineCrossed` uses the front middle of the car body, from the end of one tick to the end of the next. Exactly on the line counts as past it. The fraction comes from linear interpolation. The crossing must lie between the walls, with 10 mm allowed at each end. Direction is +1 along the track and -1 against it.

Events in a step are ordered by tick, then type (`CarContact`, `WallContact`, `LineCrossed`), then car numbers, side and segment, or line. Unused fields are zero.

## Known weaknesses

In a pile of three or more cars, near-equal impacts can still make the result depend slightly on car numbers.
