#include "ethercat_interface.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ecrt.h"
#include <unistd.h>
#include <iostream>

// Definitions of extern variables
ec_master_t *master = NULL;
ec_domain_t *domain = NULL;
ec_slave_config_t *sc = NULL;
uint8_t *domain_pd = NULL;
volatile bool run = true;

// PDO mapped offsets (these are used as indices into domain_pd)
unsigned int Controlword;
unsigned int Modes_of_operation;
unsigned int Target_Torque;
unsigned int Max_torque;
unsigned int Target_Position;
unsigned int Max_motor_speed;
unsigned int Touch_probe_function;
unsigned int Target_Velocity;
unsigned int Position_offset;

unsigned int Error_code;
unsigned int Statusword;
unsigned int Modes_operation_display;
unsigned int Position_actual_value;
unsigned int Velocity_actual_value;
unsigned int Torque_actual_value;
unsigned int Touch_probe_status;
unsigned int Touch_probe_pos1_pos;
unsigned int Digital_inputs;
unsigned int Following_error_actual_value;

// Domain PDO registration
static const ec_pdo_entry_reg_t domain_regs[] = {
    /* RxPDO */
    {0, 0, 0x0000066f, 0x613c000e, 0x6040, 0x00, &Controlword},
    {0, 0, 0x0000066f, 0x613c000e, 0x6060, 0x00, &Modes_of_operation},
    {0, 0, 0x0000066f, 0x613c000e, 0x6071, 0x00, &Target_Torque},
    {0, 0, 0x0000066f, 0x613c000e, 0x6072, 0x00, &Max_torque},
    {0, 0, 0x0000066f, 0x613c000e, 0x607a, 0x00, &Target_Position},
    {0, 0, 0x0000066f, 0x613c000e, 0x6080, 0x00, &Max_motor_speed},
    {0, 0, 0x0000066f, 0x613c000e, 0x60b8, 0x00, &Touch_probe_function},
    {0, 0, 0x0000066f, 0x613c000e, 0x60ff, 0x00, &Target_Velocity},
    {0, 0, 0x0000066f, 0x613c000e, 0x60b0, 0x00, &Position_offset},

    /* TxPDO */
    {0, 0, 0x0000066f, 0x613c000e, 0x603f, 0x00, &Error_code},
    {0, 0, 0x0000066f, 0x613c000e, 0x6041, 0x00, &Statusword},
    {0, 0, 0x0000066f, 0x613c000e, 0x6061, 0x00, &Modes_operation_display},
    {0, 0, 0x0000066f, 0x613c000e, 0x6064, 0x00, &Position_actual_value},
    {0, 0, 0x0000066f, 0x613c000e, 0x606c, 0x00, &Velocity_actual_value},
    {0, 0, 0x0000066f, 0x613c000e, 0x6077, 0x00, &Torque_actual_value},
    {0, 0, 0x0000066f, 0x613c000e, 0x60b9, 0x00, &Touch_probe_status},
    {0, 0, 0x0000066f, 0x613c000e, 0x60f4, 0x00, &Following_error_actual_value},
    {0, 0, 0x0000066f, 0x613c000e, 0x60fd, 0x00, &Digital_inputs},
    {}
};

bool init_ethercat()
{
    master = ecrt_request_master(0);
    if (!master) {
        fprintf(stderr, "Failed to request master!\n");
        return false;
    }

    domain = ecrt_master_create_domain(master);
    if (!domain) {
        fprintf(stderr, "Failed to create domain!\n");
        return false;
    }

    sc = ecrt_master_slave_config(master, 0, 0, 0x0000066f, 0x613c000e);
    if (!sc) {
        // try using SLAVE_POS 0 like original code did (fallback)
        sc = ecrt_master_slave_config(master, 0, 0, 0x0000066f, 0x613c000e);
        if (!sc) {
            fprintf(stderr, "Failed to get slave config!\n");
            return false;
        }
    }

    if (ecrt_domain_reg_pdo_entry_list(domain, domain_regs)) {
        fprintf(stderr, "Domain PDO entry registration failed!\n");
        return false;
    }

    return true;
}

int write_all_sdos()
{
    int ret;
    uint16_t position = 0;
    uint32_t abort_code;

    // Mode of operation
    uint8_t mode_of_op = 10;
    ret = ecrt_master_sdo_download(master, position, 0x6060, 0x00,&mode_of_op, sizeof(mode_of_op),&abort_code);
    if (ret < 0) return ret;

    // Profile velocity
    uint32_t profile_velocity = 8388608 * 1;
    ret = ecrt_master_sdo_download(master, position, 0x6081, 0x00,(uint8_t*)&profile_velocity, sizeof(profile_velocity),&abort_code);
    if (ret < 0) return ret;

    // Profile acceleration
    uint32_t profile_acc = 8388608 * 1;
    ret = ecrt_master_sdo_download(master, position, 0x6083, 0x00,
            (uint8_t*)&profile_acc, sizeof(profile_acc) ,&abort_code);
    if (ret < 0) return ret;

    // Profile deceleration
    uint32_t profile_dec = 8388608 * 1;
    ret = ecrt_master_sdo_download(master, position, 0x6084, 0x00,
            (uint8_t*)&profile_dec, sizeof(profile_dec),&abort_code );
    if (ret < 0) return ret;

    // Sync manager PDO assignment
    uint32_t smpdo = 500000;
    ret = ecrt_master_sdo_download(master, position, 0x1C32, 0x02,
            (uint8_t*)&smpdo, sizeof(smpdo),&abort_code);
    if (ret < 0) return ret;

    // Interpolation time index
    uint8_t interp_time = 5;
    ret = ecrt_master_sdo_download(master, position, 0x60C2, 0x01,
            &interp_time, sizeof(interp_time),&abort_code);
    if (ret < 0) return ret;

    // Torque for emergency stop
    uint8_t torque = 100;
    ret = ecrt_master_sdo_download(master, position, 0x3511, 0x00,
            &torque, sizeof(torque),&abort_code);
    if (ret < 0) return ret;

    // Overload level
    uint16_t overload = 50;
    ret = ecrt_master_sdo_download(master, position, 0x3512, 0x00,
            (uint8_t*)&overload, sizeof(overload),&abort_code);
    if (ret < 0) return ret;

    // Motor speed limit
    uint16_t speed_limit = 1500;
    ret = ecrt_master_sdo_download(master, position, 0x3513, 0x00,
            (uint8_t*)&speed_limit, sizeof(speed_limit),&abort_code);
    if (ret < 0) return ret;

    // Motor working range
    uint16_t working_range = 100;
    ret = ecrt_master_sdo_download(master, position, 0x3514, 0x00,
            (uint8_t*)&working_range, sizeof(working_range),&abort_code);
    if (ret < 0) return ret;

    // Target position
    uint32_t target_pos = 0;
    ret = ecrt_master_sdo_download(master, position, 0x607A, 0x00,
            (uint8_t*)&target_pos, sizeof(target_pos),&abort_code);
    if (ret < 0) return ret;

    printf("✅ All SDOs written successfully.\n");
    return 0;
}

int read_all_sdos()
{
    int ret;
    size_t result_size;
    uint32_t abort_code;
    uint16_t position=0;

    // Mode of operation (0x6060:00)
    uint8_t mode_of_op;
    ret = ecrt_master_sdo_upload(master, position, 0x6060, 0x00,
            &mode_of_op, sizeof(mode_of_op),
            &result_size, &abort_code);
    if (ret < 0) {
        fprintf(stderr, "Failed to read 0x6060:00, abort=0x%08X\n", abort_code);
        return ret;
    }
    printf("0x6060:00 = %u\n", mode_of_op);

    // Profile velocity (0x6081:00)
    uint32_t profile_velocity;
    ret = ecrt_master_sdo_upload(master, position, 0x6081, 0x00,
            (uint8_t*)&profile_velocity, sizeof(profile_velocity),
            &result_size, &abort_code);
    if (ret < 0) {
        fprintf(stderr, "Failed to read 0x6081:00, abort=0x%08X\n", abort_code);
        return ret;
    }
    printf("0x6081:00 = %u\n", profile_velocity);

    // Profile acceleration (0x6083:00)
    uint32_t profile_acc;
    ret = ecrt_master_sdo_upload(master, position, 0x6083, 0x00,
            (uint8_t*)&profile_acc, sizeof(profile_acc),
            &result_size, &abort_code);
    if (ret < 0) {
        fprintf(stderr, "Failed to read 0x6083:00, abort=0x%08X\n", abort_code);
        return ret;
    }
    printf("0x6083:00 = %u\n", profile_acc);

    // Profile deceleration (0x6084:00)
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

void activate_master()
{
    if (ecrt_master_activate(master)) {
        fprintf(stderr, "Failed to activate master!\n");
        exit(-1);
    }
    domain_pd = ecrt_domain_data(domain);
    if (!domain_pd) {
        fprintf(stderr, "Failed to get domain data pointer!\n");
        exit(-1);
    }
}

void release_master()
{
    ecrt_release_master(master);
}
