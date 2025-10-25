#include "pid_controller.h"
#include "ethercat_interface.h"
#include "log_utils.h"
#include "servo_control.h"
#include <vector>
#include <math.h>
#include <stdio.h>
#include <unistd.h>

//PIDController posPID;

// constants
const double PI = 3.14159265358979323846;
double amplitude = 70.0;
double frequency = 0.2;
double sampleRate = 2000.0;
double duration = 1.0 / frequency;
int Homing_Position = 0;

int totalSamples = static_cast<int>(duration * sampleRate);
static std::vector<double> sineWave;

// local first-time flag (as in original)
bool FirstTime = true;
bool MOTOR_ON = false;
void generate_sine_wave()
{
    sineWave.resize(totalSamples);
    for (int i = 0; i < totalSamples; i++) {
        double t = i / sampleRate;  // time in seconds
        sineWave[i] = amplitude * sin(2 * PI * frequency * t);
    }
}

int get_total_samples()
{
    return totalSamples;
}

double get_sine_sample(int idx)
{
    if (idx < 0 || idx >= (int)sineWave.size()) return 0.0;
    return sineWave[idx];
}

const double Kp_pos = 3.67; // proportional gain
const double Kp_torque = -0.15; // proportional gain for torque
const double Kp_velocity = 0.8; // proportional gain for velocity


// PID function for CSP mode 
double PID_CSP_func(double expected_angle,double current_angle,int current_pos_cnt)
{
    // Compute proportional control
    double error = expected_angle - current_angle;
    double gain = Kp_pos * error;
    // Clamp gain to avoid overshoot
    if (gain > 40.0) gain = 40.0;
    if (gain < -40.0) gain = -40.0;
    // Convert gain (deg) to encoder counts
    int gain_counts = (int)((gain * 8388608.0) / 360.0);
    // Compute new target position in counts
    int new_target_counts = current_pos_cnt - gain_counts;

    printf("Expected Angle: %f | Current Angle: %f | Error: %f | Gain(deg): %f | actualposition: %d\n",
           expected_angle, current_angle, error, gain, new_target_counts);

    extern FILE *fp; // from log_utils.cpp
    if (fp != NULL) {
        fprintf(fp, "Expected Angle :: %f ||Current Angle ::%f ||Error :: %f ||Gain :: %f\n",
                expected_angle, current_angle, error, gain);
    }
    return new_target_counts;
}


//PID function for CST mode 
double PID_torque_func(double expected_angle,double current_angle)
{
    // Compute proportional control
    double error = expected_angle - current_angle;
    double gain = Kp_torque * error;
    //convert the gain unit from Newton meter into milli newton meter(1000) and then convert into motor units(47.8)
    double torque = (gain * 1000) / 47.8;
	printf("Expected Angle :: %f ||Current Angle ::%f ||Error :: %f ||Gain :: %f\n",expected_angle,current_angle,error,gain);
	extern FILE *fp;
    if (fp == NULL) {
        	printf("Error: could not open file!\n");
        	return 1;
	}
	fprintf(fp,"Expected Angle :: %f ||Current Angle ::%f ||Error :: %f ||Gain :: %f\n",expected_angle,current_angle,error,gain);
	return torque;
}

//PID function for CSV mode
double PID_velocity_func(double expected_angle, double current_angle)
{
    // Compute proportional control
    double error = expected_angle - current_angle;
    double gain = Kp_velocity * error; // gain in RPM

    // Clamp gain to safe RPM range
    if (gain > 3000.0) gain = 3000.0;
    if (gain < -3000.0) gain = -3000.0;

    //converting degree per sec to rpm
    double velocity = (int)((gain * 8388608.0) / 360.0);
    velocity = velocity /6.0;

    printf("Expected Angle :: %f ||Current Angle :: %f ||Error :: %f ||Gain(RPM) :: %f\n",
           expected_angle, current_angle, error, gain);

    extern FILE *fp;
    if (fp == NULL) {
        printf("Error: could not open file!\n");
        return 1;
    }
    fprintf(fp, "Expected Angle :: %f ||Current Angle :: %f ||Error :: %f ||Gain :: %f\n",
            expected_angle, current_angle, error, gain);

    return velocity; // RPM command
}

void run_func(double expected_angle)
{
    ecrt_master_receive(master);
    ecrt_domain_process(domain);

    if (!MOTOR_ON) {
        MOTOR_ON = true;
        servo_on();
    }

    if (FirstTime) {
        FirstTime = false;
        Homing_Position = EC_READ_S32(domain_pd + Position_actual_value);
    }

    int current_pos_cnt = EC_READ_S32(domain_pd + Position_actual_value);
    int current_vel_rpm = EC_READ_S32(domain_pd + Velocity_actual_value);
    int current_torque  = EC_READ_S16(domain_pd + Torque_actual_value);

    double current_angle = ((double)(Homing_Position - current_pos_cnt) * (double)360.0) / 8388608.0;

    // EtherCAT configuration
    EC_WRITE_U16(domain_pd + Max_torque, 500);
    EC_WRITE_U16(domain_pd + Max_motor_speed, 1500);
    EC_WRITE_U8(domain_pd + Modes_of_operation, 9);

    //csp mode
    // int pos=PID_CSP_func(expected_angle,current_angle,current_pos_cnt);
    // EC_WRITE_S32(domain_pd + Target_Position, pos);  
    
    //cst mode
    // int torque = PID_torque_func(expected_angle, current_angle);
    // EC_WRITE_S16(domain_pd + Target_Torque, torque);

    //csv mode 
    int velocity = PID_velocity_func(expected_angle, current_angle);
    EC_WRITE_S32(domain_pd + Target_Velocity, velocity);
    
    ecrt_domain_queue(domain);
    ecrt_master_send(master);

    usleep(500);
}
