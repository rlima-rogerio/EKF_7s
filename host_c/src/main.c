#include "ekf_host.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int parse_sample(const char *line, EkfSensorSample *sample)
{
    return sscanf(line, " %lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf",
                  &sample->t,
                  &sample->ax, &sample->ay, &sample->az,
                  &sample->gx, &sample->gy, &sample->gz,
                  &sample->mx, &sample->my, &sample->mz,
                  &sample->gps_vn, &sample->gps_ve, &sample->gps_vd) == 13;
}

int main(int argc, char **argv)
{
    FILE *input;
    FILE *output;
    char line[512];
    EkfHostState state;

    if (argc != 3) {
        fprintf(stderr, "usage: %s input_sensors.csv output_states.csv\n", argv[0]);
        return 2;
    }

    input = fopen(argv[1], "r");
    if (!input) {
        fprintf(stderr, "error opening %s: %s\n", argv[1], strerror(errno));
        return 1;
    }

    output = fopen(argv[2], "w");
    if (!output) {
        fprintf(stderr, "error opening %s: %s\n", argv[2], strerror(errno));
        fclose(input);
        return 1;
    }

    ekf_host_init(&state);
    fprintf(output, "t,q0,q1,q2,q3,roll_rad,pitch_rad,yaw_rad,bgx,bgy,bgz\n");

    while (fgets(line, sizeof(line), input)) {
        EkfSensorSample sample;

        if (line[0] == 't' || line[0] == '#' || line[0] == '\n') {
            continue;
        }

        if (!parse_sample(line, &sample)) {
            fprintf(stderr, "warning: ignored malformed line: %s", line);
            continue;
        }

        ekf_host_step(&state, &sample);
        fprintf(output, "%.9f,%.12f,%.12f,%.12f,%.12f,%.12f,%.12f,%.12f,%.12f,%.12f,%.12f\n",
                sample.t,
                state.q[0], state.q[1], state.q[2], state.q[3],
                state.roll, state.pitch, state.yaw,
                state.gyro_bias[0], state.gyro_bias[1], state.gyro_bias[2]);
    }

    fclose(output);
    fclose(input);
    return 0;
}
