#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H
#include <algorithm>
#include <ctime>

// struct PIDController {
//     double Kp = 0.0;
//     double Ki = 0.0;
//     double Kd = 0.0;

//     double integrator = 0.0;
//     double prev_error = 0.0;
//     double prev_derivative = 0.0;

//     double out_min = -100.0;
//     double out_max = 100.0;

//     double deriv_alpha = 0.7;

//     PIDController() {}

//     double update(double error, double dt) {
//         if (dt <= 0.0) return 0.0;

//         double P = Kp * error;

//         integrator += error * dt;
//         double max_integrator = (out_max != 0.0 && Ki != 0.0) ? std::abs(out_max / std::max(1e-12, Ki)) : 1e6;
//         integrator = std::clamp(integrator, -max_integrator, max_integrator);
//         double I = Ki * integrator;

//         double derivative = (error - prev_error) / dt;
//         derivative = deriv_alpha * prev_derivative + (1.0 - deriv_alpha) * derivative;
//         double D = Kd * derivative;

//         prev_error = error;
//         prev_derivative = derivative;

//         double output = P + I + D;
//         output = std::clamp(output, out_min, out_max);
//         return output;
//     }

//     void reset() {
//         integrator = 0.0;
//         prev_error = 0.0;
//         prev_derivative = 0.0;
//     }
// };

// extern PIDController posPID;

// initialize/generate sine wave samples
void generate_sine_wave();

// accessors for main loop
int get_total_samples();
double get_sine_sample(int idx);

// run the control function for one expected_angle sample
void run_func(double expected_angle);

// PID compute (returns torque/gain)
double PID_Control_position_torque(int Home_Pos,int Current_Pos,double expected_pos);
double get_expected_torque(int idx);
double get_expected_rpm(int idx);

#endif // PID_CONTROLLER_H

