#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    double start_east, start_north, goal_east, goal_north;
    double speed, max_speed, reach_radius;
    double wind_east, wind_north, gps_noise, response_seconds;
    uint32_t seed;
} SimulationConfig;

typedef struct {
    double time_s, east, north, measured_east, measured_north;
    double velocity_east, velocity_north, target_east, target_north;
    double distance_to_goal, cross_track, max_cross_track;
    uint32_t steps, outputs;
    int status;  /* 0=ready, 1=moving, 2=correcting, 3=arrived, 4=error */
} SimulationState;

void* simulation_create(const SimulationConfig* config);
void simulation_destroy(void* simulation);
int simulation_step(void* simulation, SimulationState* state);
int simulation_state(void* simulation, SimulationState* state);
int simulation_set_wind(void* simulation, double east, double north);
int simulation_gust(void* simulation, double east, double north);

#ifdef __cplusplus
}
#endif
