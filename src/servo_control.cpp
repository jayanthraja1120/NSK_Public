#include "servo_control.h"
#include "ethercat_interface.h"
#include "log_utils.h"
#include <stdio.h>
#include <unistd.h>
#include <iostream>

// local controlword/statusword instances
controlword_t controlwrd;
statusword_t statuswrd;

PDS_STATUS getPDSStatus(int values)
{
    uint16_t statusword = values;
    if (((statusword)&0x004f) == 0x0000) return NOT_READY;
    else if (((statusword)&0x004f) == 0x0040) return SWITCH_DISABLED;
    else if (((statusword)&0x006f) == 0x0021) return READY_SWITCH;
    else if (((statusword)&0x006f) == 0x0023) return SWITCHED_ON;
    else if (((statusword)&0x006f) == 0x0027) return OPERATION_ENABLED;
    else if (((statusword)&0x006f) == 0x0007) return QUICK_STOP;
    else if (((statusword)&0x004f) == 0x000f) { printf("FAULT REACTION\n"); return FAULT_REACTION; }
    else if (((statusword)&0x004f) == 0x0008) { printf("FAULT\n"); return FAULT; }
    else { printf("UNKNOWN\n"); return UNKNOWN; }
}

void fault_clear(){
    uint16_t ctrl_wrd = EC_READ_U16(domain_pd+Statusword);
    uint16_t stat_wrd = EC_READ_U16(domain_pd+Controlword);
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
    ctrl_wrd = EC_READ_U16(domain_pd+Statusword);
    stat_wrd = EC_READ_U16(domain_pd+Controlword);
    EC_WRITE_U16(domain_pd+Controlword,controlwrd.value);
    EC_WRITE_U16(domain_pd+Statusword,statuswrd.value);
    ecrt_domain_queue(domain);
    ecrt_master_send(master);
    usleep(500);

    controlwrd.byte.switch_on = 0;
    controlwrd.byte.enable_voltage = 1;
    controlwrd.byte.quick_stop = 1;
    controlwrd.byte.enable_operation = 0;
    controlwrd.byte.fault_reset = 0;
    controlwrd.byte.halt = 0;

    EC_WRITE_U16(domain_pd+Controlword,controlwrd.value);
    EC_WRITE_U16(domain_pd+Statusword,statuswrd.value);
    ecrt_master_receive(master);
    ecrt_domain_process(domain);
    ctrl_wrd  = EC_READ_U16(domain_pd+Statusword);
    stat_wrd  = EC_READ_U16(domain_pd+Controlword);
    EC_WRITE_U16(domain_pd+Controlword,controlwrd.value);
    EC_WRITE_U16(domain_pd+Statusword,statuswrd.value);
    ecrt_domain_queue(domain);
    ecrt_master_send(master);
    usleep(500);
}


void servo_on()
{
    int values = EC_READ_U16(domain_pd+Statusword);
    uint16_t ctrl_val = EC_READ_U16(domain_pd+Controlword);
    int loop = 0;
    getPDSStatus(values);
    while (getPDSStatus(values) != OPERATION_ENABLED && run){
        ecrt_master_receive(master);
        ecrt_domain_process(domain);
        values = EC_READ_U16(domain_pd+Statusword);
        ctrl_val = EC_READ_U16(domain_pd+Controlword);
        statuswrd.value = values;
        printf("ControlWord :: %d StatusWord :: %d Target Position :: %d\n",ctrl_val,values,EC_READ_U32(domain_pd+Target_Position));
        if(statuswrd.byte.fault){
            printf("FAULT OCCURED\n");
            fault_clear();
        }
        switch (getPDSStatus(values))
        {
            case NOT_READY:
                printf("Not Ready \n");
                ctrl_val= 0x0040; //move to disabled
            case SWITCH_DISABLED:
                printf("SW DISABLED\n");
                ctrl_val= 0x0006; // move to ready to switch on
                break;
            case READY_SWITCH:
                printf("RDY SW\n");
                ctrl_val= 0x0007; // move to switched on
                break;
            case SWITCHED_ON:
                printf("SW ON\n");
                ctrl_val= 0x000f; // move to operation enabled
                break;
            case OPERATION_ENABLED:
                printf("OP EN\n");
                break;
            default:
                ctrl_val= 0x0006; // move to ready to switch on
                printf("DEFAULT\n");
                break;
        }
        EC_WRITE_U16(domain_pd+Controlword,ctrl_val);
        usleep(1000);
        if (loop++ % 100 == 1){
            printf("ControlWord :: %d StatusWord :: %d \n",ctrl_val,values);
            printf("State is  %d \n",getPDSStatus(values));
        }
        if(getPDSStatus(values) == OPERATION_ENABLED)
        {
            printf("Motor is in operation enabled\n");
        }

        ecrt_domain_queue(domain);
        ecrt_master_send(master);
    }
}

void servo_off()
{
    int values = EC_READ_U16(domain_pd+Statusword);
    uint16_t ctrl_val = EC_READ_U16(domain_pd+Controlword);
    int loop = 0;

    while (getPDSStatus(values) != SWITCH_DISABLED && run){
        ecrt_master_receive(master);
        ecrt_domain_process(domain);
        values = EC_READ_U16(domain_pd+Statusword);
        ctrl_val = EC_READ_U16(domain_pd+Controlword);
        switch (getPDSStatus(values))
        {
            case READY_SWITCH:
                ctrl_val= 0x0000; // move to ready to switch on
                break;
            case SWITCHED_ON:
                ctrl_val= 0x0006; // move to switched on
                break;
            case OPERATION_ENABLED:
                ctrl_val= 0x0007; // move to switched on
                break;
            default:
                printf("unknown status\n");
                ctrl_val= 0x0000; // move to ready to switch on
                return;
        }
        usleep(100);
        if (loop++ % 100 == 1) printf("100 ITERATIONS DONE T_T\n");
        ecrt_domain_queue(domain);
        ecrt_master_send(master);
    }
}
