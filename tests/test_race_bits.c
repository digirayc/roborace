/* SPDX-License-Identifier: MIT */
#include "harness.h"
#include "race_core.h"
#include "track_fixture.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

static uint64_t rc_fnv_byte(uint64_t hash, unsigned char byte)
{
    hash ^= (uint64_t)byte;
    hash *= 1099511628211ULL;
    return hash;
}

static uint64_t rc_fnv_u32(uint64_t hash, uint32_t value)
{
    hash = rc_fnv_byte(hash, (unsigned char)(value & 0xffu));
    hash = rc_fnv_byte(hash, (unsigned char)((value >> 8) & 0xffu));
    hash = rc_fnv_byte(hash, (unsigned char)((value >> 16) & 0xffu));
    hash = rc_fnv_byte(hash, (unsigned char)((value >> 24) & 0xffu));
    return hash;
}

static uint64_t rc_fnv_i32(uint64_t hash, int value)
{
    return rc_fnv_u32(hash, (uint32_t)value);
}

static uint64_t rc_fnv_f64(uint64_t hash, double value)
{
    uint64_t bits = 0;
    memcpy(&bits, &value, sizeof(bits));
    return rc_fnv_u32(rc_fnv_u32(hash, (uint32_t)(bits & 0xffffffffu)),
                      (uint32_t)(bits >> 32));
}

static uint64_t rc_double_bits(double value)
{
    uint64_t bits = 0;
    memcpy(&bits, &value, sizeof(bits));
    return bits;
}

int main(void)
{
    static rc_track track;
    static rc_event events[RC_MAX_EVENTS_PER_DRIVER_STEP];
    rc_vehicle_params params[4];
    rc_vehicle_state states[4];
    rc_command commands[4];
    rc_contact_params contact;
    rc_race race;
    int event_count = 0;
    int step;
    int i;
    int car_ticks = 0;
    int wall_ticks = 0;
    int line_crossings = 0;
    int total_events = 0;
    uint64_t hash = 14695981039346656037ULL;
    FILE *golden;
    uint64_t expect_bits[4][7];
    int expect_events = 0;
    uint64_t expect_hash = 0;

    RC_CHECK(rc_fixture_load_track("tracks/course.json", &track));
    RC_CHECK_STATUS(rc_preset_default(&params[0]), RC_OK);
    RC_CHECK_STATUS(rc_preset_touring(&params[1]), RC_OK);
    RC_CHECK_STATUS(rc_preset_sprint(&params[2]), RC_OK);
    RC_CHECK_STATUS(rc_preset_default(&params[3]), RC_OK);
    RC_CHECK_STATUS(rc_contact_defaults(&contact), RC_OK);
    for (i = 0; i < 4; ++i) {
        states[i] = rc_fixture_pose(2.0 + 1.3 * (double)i, (i % 2 == 0) ? 0.12 : -0.12, 0.0);
        states[i].vx = 3.0 + 0.4 * (double)i;
    }
    RC_CHECK_STATUS(rc_race_init(&race, params, 4, states, 4, &track, &contact), RC_OK);

    for (step = 0; step < 500; ++step) {
        int car_hit = 0;
        int wall_hit = 0;
        int e;
        for (i = 0; i < 4; ++i) {
            commands[i].target_steering_angle = 0.18 * (double)(((step / 25) + i) % 3 - 1);
            commands[i].target_acceleration = (step % 40 < 30) ? 4.0 : -2.0;
        }
        RC_CHECK_STATUS(rc_race_set_commands(&race, commands, 4), RC_OK);
        RC_CHECK_STATUS(rc_race_step(&race, events, RC_MAX_EVENTS_PER_DRIVER_STEP, &event_count),
                        RC_OK);
        for (e = 0; e < event_count; ++e) {
            if (events[e].type == RC_EVENT_CAR_CONTACT) {
                car_hit = 1;
            } else if (events[e].type == RC_EVENT_WALL_CONTACT) {
                wall_hit = 1;
            } else if (events[e].type == RC_EVENT_LINE_CROSSED) {
                line_crossings += 1;
            }
            hash = rc_fnv_i32(hash, events[e].type);
            hash = rc_fnv_i32(hash, events[e].tick);
            hash = rc_fnv_f64(hash, events[e].fraction);
            hash = rc_fnv_i32(hash, events[e].car_a);
            hash = rc_fnv_i32(hash, events[e].car_b);
            hash = rc_fnv_i32(hash, events[e].wall_side);
            hash = rc_fnv_i32(hash, events[e].wall_seg);
            hash = rc_fnv_i32(hash, events[e].line);
            hash = rc_fnv_i32(hash, events[e].direction);
            hash = rc_fnv_f64(hash, events[e].impulse);
            hash = rc_fnv_f64(hash, events[e].x);
            hash = rc_fnv_f64(hash, events[e].y);
        }
        car_ticks += car_hit;
        wall_ticks += wall_hit;
        total_events += event_count;
    }

    RC_CHECK(car_ticks >= 50);
    RC_CHECK(wall_ticks >= 50);
    RC_CHECK(line_crossings >= 1);

    golden = fopen("tests/goldens/race.bits", "r");
    if (golden == NULL) {
        fprintf(stderr, "missing tests/goldens/race.bits\n");
        for (i = 0; i < 4; ++i) {
            printf("%016llx %016llx %016llx %016llx %016llx %016llx %016llx\n",
                   (unsigned long long)rc_double_bits(race.state[i].x),
                   (unsigned long long)rc_double_bits(race.state[i].y),
                   (unsigned long long)rc_double_bits(race.state[i].yaw),
                   (unsigned long long)rc_double_bits(race.state[i].vx),
                   (unsigned long long)rc_double_bits(race.state[i].vy),
                   (unsigned long long)rc_double_bits(race.state[i].yaw_rate),
                   (unsigned long long)rc_double_bits(race.state[i].steering_angle));
        }
        printf("%d\n%016llx\n", total_events, (unsigned long long)hash);
        return 1;
    }
    for (i = 0; i < 4; ++i) {
        int f;
        for (f = 0; f < 7; ++f) {
            if (fscanf(golden, "%llx", (unsigned long long *)&expect_bits[i][f]) != 1) {
                fclose(golden);
                RC_CHECK(0);
                return rc_test_end();
            }
        }
    }
    if (fscanf(golden, "%d %llx", &expect_events, (unsigned long long *)&expect_hash) != 2) {
        fclose(golden);
        RC_CHECK(0);
        return rc_test_end();
    }
    fclose(golden);

    for (i = 0; i < 4; ++i) {
        RC_CHECK(rc_double_bits(race.state[i].x) == expect_bits[i][0]);
        RC_CHECK(rc_double_bits(race.state[i].y) == expect_bits[i][1]);
        RC_CHECK(rc_double_bits(race.state[i].yaw) == expect_bits[i][2]);
        RC_CHECK(rc_double_bits(race.state[i].vx) == expect_bits[i][3]);
        RC_CHECK(rc_double_bits(race.state[i].vy) == expect_bits[i][4]);
        RC_CHECK(rc_double_bits(race.state[i].yaw_rate) == expect_bits[i][5]);
        RC_CHECK(rc_double_bits(race.state[i].steering_angle) == expect_bits[i][6]);
    }
    RC_CHECK(total_events == expect_events);
    RC_CHECK(hash == expect_hash);
    printf("race car_ticks %d wall_ticks %d lines %d events %d hash %016llx\n", car_ticks, wall_ticks,
           line_crossings, total_events, (unsigned long long)hash);
    return rc_test_end();
}
