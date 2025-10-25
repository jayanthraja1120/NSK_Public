#ifndef SERVO_CONTROL_H
#define SERVO_CONTROL_H

#include <stdint.h>

// PDS_STATUS (Status state enum)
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

// Controlword / Statusword structs & unions (used to compose control values)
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

// Servo functions
PDS_STATUS getPDSStatus(int values);
void fault_clear();
void servo_on();
void servo_off();

#endif // SERVO_CONTROL_H
