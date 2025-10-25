#ifndef LOG_UTILS_H
#define LOG_UTILS_H

#include <string>

// Logging and timestamp functions
std::string getTimestamp();
void log_data(int position, int velocity, int torque,
              double expected_angle, double actual_angle,
              double error, double gain_value);

// write logs to file and close
void write_logs_and_close();

#endif // LOG_UTILS_H
