#include "log_utils.h"
#include <string>
#include <vector>
#include <sstream>
#include <iomanip>
#include <time.h>
#include <stdio.h>
#include <iostream>

// data containers (as in original)
static std::vector<std::string> timestamps;
static std::vector<int> pos;
static std::vector<int> vel;
static std::vector<int> tor;
static std::vector<double> exp_ang;
static std::vector<double> act_ang;
static std::vector<double> err;
static std::vector<double> gain;

// file pointers (preserved original paths)
FILE *fp = fopen("/home/erl/NSK/motor_control/data.txt", "w");
FILE *log_fp = fopen("/home/erl/NSK/motor_control/csp_log_data.txt", "w");

std::string getTimestamp() {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts); // monotonic, high precision

    long seconds = ts.tv_sec;
    long nanoseconds  = ts.tv_nsec;

    std::ostringstream oss;
    oss << std::setfill('0')
        << std::setw(5) << seconds << ":" //total seconds after boot
        << std::setw(9) << nanoseconds;   //total nano seconds after boot

    return oss.str();
}

void log_data(int position, int velocity, int torque,
              double expected_angle, double actual_angle,
              double error_val, double gain_value)
{
    std::string ts = getTimestamp();

    timestamps.push_back(ts);
    pos.push_back(position);
    vel.push_back(velocity);
    tor.push_back(torque);
    exp_ang.push_back(expected_angle);
    act_ang.push_back(actual_angle);
    err.push_back(error_val);
    gain.push_back(gain_value);
}

void write_logs_and_close()
{
    if (log_fp == NULL) {
        printf("Error: could not open file!\n");
        return;
    }
    for (int i = 0; i < (int)pos.size(); i++) {
        fprintf(log_fp, "timestamp:%s,Position:%d,velocity:%d,torque:%d,expected angle:%f,actual angle:%f,error:%f,gain:%f\n",
                timestamps[i].c_str(), pos[i], vel[i], tor[i], exp_ang[i], act_ang[i], err[i], gain[i]);
    }
    fclose(log_fp);

    if (fp) fclose(fp);
}
