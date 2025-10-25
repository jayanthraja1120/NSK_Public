#include <signal.h>
#include <stdio.h>
#include <time.h>
#include <iostream>
#include "ethercat_interface.h"
#include "servo_control.h"
#include "pid_controller.h"
#include "log_utils.h"

void signal_handler(int signum) {
    run = false;
}


int main() {
    signal(SIGINT, signal_handler);

    // generate sine wave
    generate_sine_wave();

    if (!init_ethercat()) {
        fprintf(stderr, "Failed to initialize EtherCAT!\n");
        return -1;
    }

    // write SDOs
    if (write_all_sdos() < 0) {
        fprintf(stderr, "Failed to write SDOs!\n");
        // continue but warn
    }

    // activate master and fetch domain_pd inside activate_master
    activate_master();

    printf("Starting EtherCAT communication...\n");
    printf("Turning On servo\n");


    while (run) {
        int total = get_total_samples();
        for (int i = 0; i < total; ++i) {
            double sample = get_sine_sample(i);
            run_func(sample);
            if (!run) break;
        }
    }

    // write logs & close files
    write_logs_and_close();

    printf("Turning off servo\n");
    servo_off();
    release_master();

    return 0;
}
