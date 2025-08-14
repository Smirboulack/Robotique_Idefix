#pragma once
#include <ev3dev.h>
using namespace ev3dev;


#ifdef NO_ROBOT

struct robot_motor { 
    robot_motor(const char*){}
    robot_motor& set_position_sp(int) { return *this; }
    robot_motor& set_speed_sp(int) { return *this; }
    robot_motor& run_forever() { return *this; }
    robot_motor& run_to_rel_pos() { return *this; }
    robot_motor& run_to_abs_pos() { return *this; }
    int count_per_rot() { return 1; }
    mode_set state() { return mode_set(); }

    void stop() {};
};

#else
    using robot_motor = motor; 
#endif