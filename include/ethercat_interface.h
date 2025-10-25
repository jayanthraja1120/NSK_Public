#ifndef ETHERCAT_INTERFACE_H
#define ETHERCAT_INTERFACE_H

#include "ecrt.h"
#include <stdint.h>

// EtherCAT master/domain/slave pointers (defined in ethercat_interface.cpp)
extern ec_master_t *master;
extern ec_domain_t *domain;
extern ec_slave_config_t *sc;
extern uint8_t *domain_pd;
extern volatile bool run;

// PDO mapped variable offsets (defined in ethercat_interface.cpp)
extern unsigned int Controlword;
extern unsigned int Modes_of_operation;
extern unsigned int Target_Torque;
extern unsigned int Max_torque;
extern unsigned int Target_Position;
extern unsigned int Max_motor_speed;
extern unsigned int Touch_probe_function;
extern unsigned int Target_Velocity;
extern unsigned int Position_offset;

extern unsigned int Error_code;
extern unsigned int Statusword;
extern unsigned int Modes_operation_display;
extern unsigned int Position_actual_value;
extern unsigned int Velocity_actual_value;
extern unsigned int Torque_actual_value;
extern unsigned int Touch_probe_status;
extern unsigned int Touch_probe_pos1_pos;
extern unsigned int Digital_inputs;
extern unsigned int Following_error_actual_value;

// Functions
bool init_ethercat();
int write_all_sdos();
int read_all_sdos();
void activate_master();
void release_master();

#endif // ETHERCAT_INTERFACE_H
