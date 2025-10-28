// csp_xenomai.cpp
// Converted to Xenomai native (alchemy) real-time task
// Build: see notes below

#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <signal.h>
#include <stdbool.h>
#include <time.h>
#include <math.h>
#include <string>
#include <vector>
#include <sstream>
#include <iomanip>
#include <iostream>

#include <native/task.h>
#include <native/timer.h>
#include <rtdk.h>
#include <sys/mman.h>    // mlockall

// IgH EtherCAT user-space
#include "ecrt.h"

std::string getTimestamp() {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts); // monotonic, high precision

    long seconds = ts.tv_sec;
    long nanoseconds  = ts.tv_nsec;

    std::ostringstream oss;
    oss << std::setfill('0')
        << std::setw(5) << seconds << ":" // total seconds after boot
        << std::setw(9) << nanoseconds;   // total nano seconds after boot

    return oss.str();
}

const double PI = 3.14159265358979323846;

#define SLAVE_POS       0           // Slave position
#define VENDOR_ID   0x0000066f  // Panasonic
#define PRODUCT_CODE 0x613c000e // MINAS A6B

double amplitude = 70.0;      // Peak value
double frequency = 0.8;       // Frequency in Hz
double sampleRate = 2000.0;   // Samples per second
double duration = 1.0 / frequency; // Duration in seconds
int Homing_Position = 0;

int totalSamples = static_cast<int>(duration * sampleRate);
// Vector to hold sine wave samples
std::vector<double> sineWave;

std::vector<std::string> timestamps;
std::vector<int> pos;
std::vector<int> vel;
std::vector<int> tor;
std::vector<double> exp_ang;
std::vector<double> act_ang;
std::vector<double> err;
std::vector<double> gain;

FILE *fp = nullptr;
FILE *log_fp = nullptr;

typedef enum
{
    NOT_READY,
    SWITCH_DISABLED,
    READY_SWITCH,
    SWITCHED_ON,
    OPERATION_ENABLED,
    QUICK_STOP,
    FAULT_REACTION,
    FAULT,
    UNKNOWN
} PDS_STATUS;

typedef enum
{
    NO_MODE_CHANGE,
    PROFILE_POSITION_MODE,
    VELOCITY_MODE,
    PROFILE_VELOCITY_MODE,
    TORQUE_PROFILE_MODE,
    HOMING_MODE,
    INTERPOLATED_POSITION_MODE,
    CYCLIC_SYNCHRONOUS_POSITION_MODE,
    CYCLIC_SYNCHRONOUS_VELOCITY_MODE,
    CYCLIC_SYNCHRONOUS_TORQUE_MODE
} PDS_OPERATION;

typedef struct{
    uint8_t switch_on:1;
    uint8_t enable_voltage:1;
    uint8_t quick_stop:1;
    uint8_t enable_operation:1;
    uint8_t bit4:1;
    uint8_t bit5:1;
    uint8_t bit6:1;
    uint8_t fault_reset:1;
    uint8_t halt:1;
    uint8_t bit9:1;
    uint8_t bit10:1;
    uint8_t bit11:1;
    uint8_t bit12:1;
    uint8_t bit13:1;
    uint8_t bit14:1;
    uint8_t bit15:1;
} CONTROLWORD_t;

typedef struct{
    uint8_t ready_switch_on:1;
    uint8_t switched_on:1;
    uint8_t operation_enabled:1;
    uint8_t fault:1;
    uint8_t voltage_enabled:1;
    uint8_t quick_stop:1;
    uint8_t switch_on_disabled:1;
    uint8_t warning:1;
    uint8_t reserved:1;
    uint8_t remote:1;
    uint8_t target_reached:1;
    uint8_t internal_limit_active:1;
    uint8_t op_mode_spec_one:1;
    uint8_t op_mode_spec_two:1;
    uint8_t res_one:1;
    uint8_t res_two:1;
} STATUSWORD_t;

typedef union{
    CONTROLWORD_t byte;
    uint16_t value;
} controlword_t;

typedef union{
    STATUSWORD_t byte;
    uint16_t value;
} statusword_t;

// error_map left unchanged from original (omitted here for brevity) ...
// If you want the same mapping, paste it here as in your original file.

static unsigned int Controlword;
static unsigned int Modes_of_operation;
static unsigned int Target_Torque;
static unsigned int Max_torque;
static unsigned int Target_Position;
static unsigned int Max_motor_speed;
static unsigned int Touch_probe_function;
static unsigned int Target_Velocity;
static unsigned int Position_offset;

static unsigned int Error_code;
static unsigned int Statusword;
static unsigned int Modes_operation_display;
static unsigned int Position_actual_value;
static unsigned int Velocity_actual_value;
static unsigned int Torque_actual_value;
static unsigned int Touch_probe_status;
static unsigned int Touch_probe_pos1_pos;
static unsigned int Digital_inputs;
static unsigned int Following_error_actual_value;

static ec_master_t *master = NULL;
static ec_domain_t *domain = NULL;
static ec_slave_config_t *sc = NULL;
static uint8_t *domain_pd = NULL;

static volatile bool run_flag = true;
static bool MOTOR_ON  = false;
static bool FirstTime = true;

void signal_handler(int signum)
{
    rt_printf("Signal %d received, stopping...\n", signum);
    run_flag = false;
}

// domain_regs same as original
const static ec_pdo_entry_reg_t domain_regs[] = {
    /* RxPDO */
    {0, 0, VENDOR_ID, PRODUCT_CODE, 0x6040, 0x00, &Controlword},
    {0, 0, VENDOR_ID, PRODUCT_CODE, 0x6060, 0x00, &Modes_of_operation},
    {0, 0, VENDOR_ID, PRODUCT_CODE, 0x6071, 0x00, &Target_Torque},
    {0, 0, VENDOR_ID, PRODUCT_CODE, 0x6072, 0x00, &Max_torque},
    {0, 0, VENDOR_ID, PRODUCT_CODE, 0x607a, 0x00, &Target_Position},
    {0, 0, VENDOR_ID, PRODUCT_CODE, 0x6080, 0x00, &Max_motor_speed},
    {0, 0, VENDOR_ID, PRODUCT_CODE, 0x60b8, 0x00, &Touch_probe_function},
    {0, 0, VENDOR_ID, PRODUCT_CODE, 0x60ff, 0x00, &Target_Velocity},
    {0, 0, VENDOR_ID, PRODUCT_CODE, 0x60b0, 0x00, &Position_offset},

    /* TxPDO */
    {0, 0, VENDOR_ID, PRODUCT_CODE, 0x603f, 0x00, &Error_code},
    {0, 0, VENDOR_ID, PRODUCT_CODE, 0x6041, 0x00, &Statusword},
    {0, 0, VENDOR_ID, PRODUCT_CODE, 0x6061, 0x00, &Modes_operation_display},
    {0, 0, VENDOR_ID, PRODUCT_CODE, 0x6064, 0x00, &Position_actual_value},
    {0, 0, VENDOR_ID, PRODUCT_CODE, 0x606c, 0x00, &Velocity_actual_value},
    {0, 0, VENDOR_ID, PRODUCT_CODE, 0x6077, 0x00, &Torque_actual_value},
    {0, 0, VENDOR_ID, PRODUCT_CODE, 0x60b9, 0x00, &Touch_probe_status},
    {0, 0, VENDOR_ID, PRODUCT_CODE, 0x60f4, 0x00, &Following_error_actual_value},
    {0, 0, VENDOR_ID, PRODUCT_CODE, 0x60fd, 0x00, &Digital_inputs},
    {}
};

PDS_STATUS getPDSStatus(int values)
{
    uint16_t statusword = values;
    if (((statusword)&0x004f) == 0x0000) return NOT_READY;
    else if (((statusword)&0x004f) == 0x0040) return SWITCH_DISABLED;
    else if (((statusword)&0x006f) == 0x0021) return READY_SWITCH;
    else if (((statusword)&0x006f) == 0x0023) return SWITCHED_ON;
    else if (((statusword)&0x006f) == 0x0027) return OPERATION_ENABLED;
    else if (((statusword)&0x006f) == 0x0007) return QUICK_STOP;
    else if (((statusword)&0x004f) == 0x000f) { rt_printf("FAULT REACTION\n"); return FAULT_REACTION; }
    else if (((statusword)&0x004f) == 0x0008) { rt_printf("FAULT\n"); return FAULT; }
    else { rt_printf("UNKNOWN\n"); return UNKNOWN; }
}

controlword_t controlwrd;
statusword_t statuswrd;

void fault_clear()
{
    // Read current values
    uint16_t ctrl_wrd = EC_READ_U16(domain_pd + Statusword);
    uint16_t stat_wrd = EC_READ_U16(domain_pd + Controlword);
    controlwrd.value = ctrl_wrd;
    statuswrd.value = stat_wrd;

    controlwrd.byte.switch_on = 0;
    controlwrd.byte.enable_voltage = 1;
    controlwrd.byte.quick_stop = 1;
    controlwrd.byte.enable_operation = 0;
    controlwrd.byte.fault_reset = 1;
    controlwrd.byte.halt = 1;

    ecrt_master_receive(master);
    ecrt_domain_process(domain);

    // Write control word to clear fault
    EC_WRITE_U16(domain_pd + Controlword, controlwrd.value);
    ecrt_domain_queue(domain);
    ecrt_master_send(master);

    // small RT-friendly delay
    rt_task_sleep(100 * 1000); // 100ms

    controlwrd.byte.fault_reset = 0;
    controlwrd.byte.halt = 0;

    EC_WRITE_U16(domain_pd + Controlword, controlwrd.value);
    ecrt_domain_queue(domain);
    ecrt_master_send(master);

    rt_task_sleep(100 * 1000);
}

void servo_on()
{
    int values = EC_READ_U16(domain_pd + Statusword);
    uint16_t ctrl_val = EC_READ_U16(domain_pd + Controlword);
    int loop = 0;
    getPDSStatus(values);
    while (getPDSStatus(values) != OPERATION_ENABLED && run_flag) {
        ecrt_master_receive(master);
        ecrt_domain_process(domain);
        values = EC_READ_U16(domain_pd + Statusword);
        ctrl_val = EC_READ_U16(domain_pd + Controlword);
        statuswrd.value = values;

        if (statuswrd.byte.fault) {
            rt_printf("FAULT OCCURED\n");
            fault_clear();
        }

        switch (getPDSStatus(values)) {
            case NOT_READY:
                rt_printf("Not Ready\n");
                ctrl_val = 0x0040;
                break;
            case SWITCH_DISABLED:
                rt_printf("SW DISABLED\n");
                ctrl_val = 0x0006;
                break;
            case READY_SWITCH:
                rt_printf("RDY SW\n");
                ctrl_val = 0x0007;
                break;
            case SWITCHED_ON:
                rt_printf("SW ON\n");
                ctrl_val = 0x000f;
                break;
            case OPERATION_ENABLED:
                rt_printf("OP EN\n");
                break;
            default:
                ctrl_val = 0x0006;
                rt_printf("DEFAULT\n");
                break;
        }

        EC_WRITE_U16(domain_pd + Controlword, ctrl_val);
        ecrt_domain_queue(domain);
        ecrt_master_send(master);

        // smaller sleep in RT safe manner
        rt_task_sleep(1 * 1000); // 1ms

        if (loop++ % 100 == 1) {
            rt_printf("ControlWord :: %d StatusWord :: %d \n", ctrl_val, values);
            rt_printf("State is  %d \n", getPDSStatus(values));
        }
    }
    rt_printf("servo_on done\n");
}

void servo_off()
{
    int values = EC_READ_U16(domain_pd + Statusword);
    uint16_t ctrl_val = EC_READ_U16(domain_pd + Controlword);
    int loop = 0;

    while (getPDSStatus(values) != SWITCH_DISABLED && run_flag) {
        ecrt_master_receive(master);
        ecrt_domain_process(domain);
        values = EC_READ_U16(domain_pd + Statusword);
        ctrl_val = EC_READ_U16(domain_pd + Controlword);
        switch (getPDSStatus(values)) {
            case READY_SWITCH:
                ctrl_val = 0x0000;
                break;
            case SWITCHED_ON:
                ctrl_val = 0x0006;
                break;
            case OPERATION_ENABLED:
                ctrl_val = 0x0007;
                break;
            default:
                rt_printf("unknown status\n");
                ctrl_val = 0x0000;
                return;
        }
        EC_WRITE_U16(domain_pd + Controlword, ctrl_val);
        ecrt_domain_queue(domain);
        ecrt_master_send(master);
        rt_task_sleep(100 * 1000); // 100ms
        if (loop++ % 100 == 1) rt_printf("100 ITERATIONS DONE\n");
    }
    rt_printf("servo_off done\n");
}

int read_all_sdos() {
    int ret;
    size_t result_size;
    uint32_t abort_code;
    uint16_t position=0;

    uint8_t mode_of_op;
    ret = ecrt_master_sdo_upload(master, position, 0x6060, 0x00,
            &mode_of_op, sizeof(mode_of_op),
            &result_size, &abort_code);
    if (ret < 0) {
        fprintf(stderr, "Failed to read 0x6060:00, abort=0x%08X\n", abort_code);
        return ret;
    }
    printf("0x6060:00 = %u\n", mode_of_op);

    uint32_t profile_velocity;
    ret = ecrt_master_sdo_upload(master, position, 0x6081, 0x00,
            (uint8_t*)&profile_velocity, sizeof(profile_velocity),
            &result_size, &abort_code);
    if (ret < 0) {
        fprintf(stderr, "Failed to read 0x6080:00, abort=0x%08X\n", abort_code);
        return ret;
    }
    printf("0x6081:00 = %u\n", profile_velocity);

    uint32_t profile_acc;
    ret = ecrt_master_sdo_upload(master, position, 0x6083, 0x00,
            (uint8_t*)&profile_acc, sizeof(profile_acc),
            &result_size, &abort_code);
    if (ret < 0) {
        fprintf(stderr, "Failed to read 0x6083:00, abort=0x%08X\n", abort_code);
        return ret;
    }
    printf("0x6083:00 = %u\n", profile_acc);

    uint32_t profile_dec;
    ret = ecrt_master_sdo_upload(master, position, 0x6084, 0x00,
            (uint8_t*)&profile_dec, sizeof(profile_dec),
            &result_size, &abort_code);
    if (ret < 0) {
        fprintf(stderr, "Failed to read 0x6084:00, abort=0x%08X\n", abort_code);
        return ret;
    }
    printf("0x6084:00 = %u\n", profile_dec);

    printf("✅ All SDOs read successfully.\n");
    return 0;
}

double PID_Control_position_torque(int Home_Pos,int Current_Pos,double expected_pos)
{
    double current_angle = ((double)(Home_Pos - Current_Pos)*(double)360)/8388608.0;
    double err_val = expected_pos - current_angle;
    double gain_val = -0.15 * err_val;
    // Do NOT use fprintf in RT context. Use rt_printf for debug only.
    rt_printf("Expected Angle :: %f ||Current Angle ::%f ||Error :: %f ||Gain :: %f\n",
              expected_pos, current_angle, err_val, gain_val);
    return gain_val;
}

void log_data(int position, int velocity, int torque,
              double expected_angle, double actual_angle,
              double error, double gain_value)
{
    std::string ts = getTimestamp();
    timestamps.push_back(ts);
    pos.push_back(position);
    vel.push_back(velocity);
    tor.push_back(torque);
    exp_ang.push_back(expected_angle);
    act_ang.push_back(actual_angle);
    err.push_back(error);
    gain.push_back(gain_value);
}

void run_func(double expected_angle)
{
    ecrt_master_receive(master);
    ecrt_domain_process(domain);

    if(!MOTOR_ON)
    {
        MOTOR_ON = true;
        servo_on();
    }
    if(FirstTime)
    {
        FirstTime = false;
        Homing_Position = EC_READ_S32(domain_pd + Position_actual_value);
    }
    int current_pos_cnt = EC_READ_S32(domain_pd + Position_actual_value);
    int current_vel_rpm = EC_READ_S32(domain_pd + Velocity_actual_value);
    int current_torque  = EC_READ_S16(domain_pd + Torque_actual_value);
    double current_angle = ((double)(Homing_Position - current_pos_cnt) * 360.0) / 8388608.0;

    EC_WRITE_U16(domain_pd+Max_torque,500);
    EC_WRITE_U16(domain_pd+Max_motor_speed,1500);
    EC_WRITE_U8(domain_pd+Modes_of_operation,8);
    EC_WRITE_S32(domain_pd+Target_Position,Homing_Position);
    EC_WRITE_S32(domain_pd+Position_offset,(int)((expected_angle * -8388608.0)/360.0));

    double Ttorque = PID_Control_position_torque(Homing_Position, EC_READ_S32(domain_pd + Position_actual_value), expected_angle);

    log_data(current_pos_cnt, current_vel_rpm, current_torque,
             expected_angle, current_angle,
             expected_angle - current_angle, Ttorque);

    ecrt_domain_queue(domain);
    ecrt_master_send(master);
}

// Writes many SDOs - same as your original
int write_all_sdos(){
    int ret;
    uint16_t position = 0;
    uint32_t abort_code;

    uint8_t mode_of_op = 8;
    ret = ecrt_master_sdo_download(master, position, 0x6060, 0x00,&mode_of_op, sizeof(mode_of_op),&abort_code);
    if (ret < 0) return ret;

    uint32_t profile_velocity = 8388608 * 1;
    ret = ecrt_master_sdo_download(master, position, 0x6081, 0x00,(uint8_t*)&profile_velocity, sizeof(profile_velocity),&abort_code);
    if (ret < 0) return ret;

    uint32_t profile_acc = 8388608 * 1;
    ret = ecrt_master_sdo_download(master, position, 0x6083, 0x00,(uint8_t*)&profile_acc, sizeof(profile_acc),&abort_code);
    if (ret < 0) return ret;

    uint32_t profile_dec = 8388608 * 1;
    ret = ecrt_master_sdo_download(master, position, 0x6084, 0x00,(uint8_t*)&profile_dec, sizeof(profile_dec),&abort_code);
    if (ret < 0) return ret;

    uint32_t smpdo = 500000;
    ret = ecrt_master_sdo_download(master, position, 0x1C32, 0x02,(uint8_t*)&smpdo, sizeof(smpdo),&abort_code);
    if (ret < 0) return ret;

    uint8_t interp_time = 5;
    ret = ecrt_master_sdo_download(master, position, 0x60C2, 0x01,&interp_time, sizeof(interp_time),&abort_code);
    if (ret < 0) return ret;

    uint8_t torque = 100;
    ret = ecrt_master_sdo_download(master, position, 0x3511, 0x00,&torque, sizeof(torque),&abort_code);
    if (ret < 0) return ret;

    uint16_t overload = 50;
    ret = ecrt_master_sdo_download(master, position, 0x3512, 0x00,(uint8_t*)&overload, sizeof(overload),&abort_code);
    if (ret < 0) return ret;

    uint16_t speed_limit = 1500;
    ret = ecrt_master_sdo_download(master, position, 0x3513, 0x00,(uint8_t*)&speed_limit, sizeof(speed_limit),&abort_code);
    if (ret < 0) return ret;

    uint16_t working_range = 100;
    ret = ecrt_master_sdo_download(master, position, 0x3514, 0x00,(uint8_t*)&working_range, sizeof(working_range),&abort_code);
    if (ret < 0) return ret;

    uint32_t target_pos = 0;
    ret = ecrt_master_sdo_download(master, position, 0x607A, 0x00,(uint8_t*)&target_pos, sizeof(target_pos),&abort_code);
    if (ret < 0) return ret;

    printf("✅ All SDOs written successfully.\n");
    return 0;
}

// Xenomai task function
void xeno_task_func(void *arg)
{
    // period in ns from sampleRate
    double period_ns_d = (1.0 / sampleRate) * 1e9;
    RTIME period = (RTIME) period_ns_d;

    // Set task periodic now
    rt_task_set_periodic(NULL, TM_NOW, period);

    size_t idx = 0;
    while (run_flag) {
        double expected_angle = sineWave[idx];

        run_func(expected_angle);

        // advance index
        idx++;
        if (idx >= sineWave.size()) idx = 0;

        // wait for next period
        rt_task_wait_period(NULL);
    }

    rt_printf("RT task exiting\n");
}

int main(int argc, char *argv[])
{
    signal(SIGINT, signal_handler);
    signal(SIGTERM, signal_handler);

    // Pre-allocate memory to avoid page faults in RT
    if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
        perror("mlockall");
        // not fatal, but recommended
    }

    // init RT printing (rt_printf)
    rt_print_auto_init(1);

    // Prepare sine wave
    sineWave.resize(totalSamples);
    for (int i = 0; i < totalSamples; i++) {
        double t = i / sampleRate;
        sineWave[i] = amplitude * sin(2 * PI * frequency * t);
    }

    // Open files later (non-RT). We'll only write at the end.
    fp = fopen("/home/erl/NSK/csp/data.txt", "w");
    log_fp = fopen("/home/erl/NSK/csp/csp_log_data.txt", "w");
    if (!fp || !log_fp) {
        perror("Opening log files");
        // Not fatal for testing, but log will be in-memory
    }

    // EtherCAT master setup
    master = ecrt_request_master(0);
    if (!master) {
        fprintf(stderr, "Failed to request master!\n");
        return -1;
    }

    domain = ecrt_master_create_domain(master);
    if (!domain) {
        fprintf(stderr, "Failed to create domain!\n");
        return -1;
    }

    sc = ecrt_master_slave_config(master, 0, SLAVE_POS, VENDOR_ID, PRODUCT_CODE);
    if (!sc) {
        fprintf(stderr, "Failed to get slave config!\n");
        return -1;
    }

    if (ecrt_domain_reg_pdo_entry_list(domain, domain_regs)) {
        fprintf(stderr, "Domain PDO entry registration failed!\n");
        return -1;
    }

    if (write_all_sdos() < 0) {
        fprintf(stderr, "write_all_sdos failed\n");
    }

    if (ecrt_master_activate(master)) {
        fprintf(stderr, "Failed to activate master!\n");
        return -1;
    }

    domain_pd = ecrt_domain_data(domain);
    if (!domain_pd) {
        fprintf(stderr, "Failed to get domain data pointer!\n");
        return -1;
    }

    rt_printf("Starting EtherCAT communication (Xenomai RT task)...\n");

    // Create and start Xenomai task
    RT_TASK rt_task;
    int rt_priority = 50; // tune as needed (50 is moderate high)
    if (rt_task_create(&rt_task, "csp_rt_task", 0, rt_priority, 0) != 0) {
        fprintf(stderr, "rt_task_create failed\n");
        return -1;
    }
    if (rt_task_start(&rt_task, &xeno_task_func, NULL) != 0) {
        fprintf(stderr, "rt_task_start failed\n");
        rt_task_delete(&rt_task);
        return -1;
    }

    // Wait until run_flag cleared by signal
    while (run_flag) {
        // Sleep in userland small amount; not RT-critical
        sleep(1);
    }

    // Stop RT task and cleanup
    rt_task_delete(&rt_task);

    // Write logs to disk (non-RT)
    if (log_fp) {
        for (size_t i = 0; i < pos.size(); ++i) {
            fprintf(log_fp, "timestamp:%s,Position:%d,velocity:%d,torque:%d,expected angle:%f,actual angle:%f,error:%f,gain:%f\n",
                    timestamps[i].c_str(), pos[i], vel[i], tor[i], exp_ang[i], act_ang[i], err[i], gain[i]);
        }
        fclose(log_fp);
    }
    if (fp) fclose(fp);

    rt_printf("Turning off servo\n");
    servo_off();

    ecrt_release_master(master);

    rt_printf("Exiting main\n");
    return 0;
}
