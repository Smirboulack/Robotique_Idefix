#pragma once

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <mutex>
#include <robot/shared.hpp>
#include "utils.hpp"
#include "motor.hpp"

using namespace ev3dev;
using namespace glm;

float calc_delta_angle(vec2 a, vec2 b)
{
    return atan2(
        (a.x * b.y) - (b.x * a.y),
        a.x * b.x + a.y * b.y);
}

float calc_delta_angle_2(vec2 a, vec2 b)
{
    vec2 dir2;
    float rad = -(atan2(a.y, a.x));
    dir2.x = b.x * cos(rad) - b.y * sin(rad);
    dir2.y = b.x * sin(rad) + b.y * cos(rad);
    dir2 = normalize(dir2);

    return atan2(dir2.y, dir2.x);
}

using Action = std::function<void(const std::any &)>;
using ActionMap = std::unordered_map<std::type_index, Action>;

struct Robot
{
public:
    enum MoveAction
    {
        Iddle,
        Precise,
        Smooth
    };

    struct ExternalState
    {
        std::vector<Entity> balls, cubes, robots;
    };

    Robot(float h_wheels_dist, float cm_per_1000_tick, float speed)
        : h_wheels_dist(h_wheels_dist), cm_per_1000_tick(cm_per_1000_tick), speed(speed) {}

    void loop(float delta_time);
    virtual void stop(bool left = true, bool right = true, bool cage = true) = 0;

    void process_move_cmd(const MoveCmd &cmd);
    void process_stop_cmd(const StopCmd &cmd);
    void process_remote_state(const RemoteStateMsg &ext);
    virtual void process_calibrate_defender_position(const CalibrateDefenderPositionCmd &cmd) = 0;

    RobotStateMsg get_update_msg();
    virtual ActionMap get_actions_map();

protected:
    virtual void logic() = 0;
    virtual void move_to_target_smooth(float delta_time);
    virtual void move_to_target_precise(float x = 0, float y = 0, float delta_time = 0) = 0;
    virtual robot_motor &get_motor_left() = 0;
    virtual robot_motor &get_motor_right() = 0;

    void update_motors(float delta_time, float speedl, float speedr);
    void calibrate_logic(float delta_time);

    ExternalState ext;

    float h_wheels_dist = 20.3f / 2;
    float cm_per_1000_tick = 31.5f;
    float speed = 500;

    MoveAction mvAction = Smooth;
    vec2 position = {};
    vec2 target = {};
    float orientation = 90;
    bool lift_cage_state = false;
    bool motors_reverse = false;
    int calibrate_stage = -1;
    float calibrate_orientation1 = {}, calibrate_orientation2 = {};
    vec2 calibrate_position1 = {}, calibrate_position2 = {};

    std::mutex rw_robot, rw_ext; // To prevent read in invalid states
};

void Robot::calibrate_logic(float delta_time)
{
    std::unique_lock lock(rw_ext);

    if (calibrate_stage == 0)
    {
        for (Entity &ent : ext.robots)
        {
            if (ent.id == 0)
            {
                std::unique_lock l2(rw_robot);
                position = {0, 0};
                calibrate_position1 = {ent.x, ent.y};
                calibrate_stage++;
            }
        }
    }

    if (calibrate_stage == 1)
    {
        std::unique_lock l2(rw_robot);
        target = {0, 10};
        if (distance(position, target) < 0.08)
        {
            calibrate_stage++;
        }
    }

    if (calibrate_stage == 2)
    {
        std::this_thread::sleep_for(20ms);
        for (Entity &ent : ext.robots)
        {
            if (ent.id == 0)
            {
                std::unique_lock l2(rw_robot);
                vec2 dir = vec2(ent.x, ent.y) - calibrate_position1;
                calibrate_orientation1 = atan2(dir.y, dir.x);
                calibrate_position2 = {ent.x, ent.y};
                calibrate_stage++;
            }
        }
    }

    if (calibrate_stage == 3)
    {
        std::unique_lock l2(rw_robot);
        target = {0, 0};
        motors_reverse = true;
        if (distance(position, target) < 0.08)
        {
            calibrate_stage++;
        }
    }

    if (calibrate_stage == 4)
    {
        std::this_thread::sleep_for(20ms);
        for (Entity &ent : ext.robots)
        {
            if (ent.id == 0)
            {
                std::unique_lock l2(rw_robot);
                // vec2 dir = {ent.x, ent.y} - calibrate_first_position;
                // calibrate_orientation = atan2(dir.y, dir.x);
                // calibrate_stage++;

                vec2 pos = {ent.x, ent.y};
                vec2 dir = calibrate_position2 - pos;
                float angle = atan2(dir.y, dir.x);
                std::cout << "Orientation error (deg) : " << calibrate_orientation1 - angle << std::endl;
                std::cout << "Position error (cm) : " << distance(calibrate_position1, pos) << std::endl;

                position = pos;
                orientation = angle;

                motors_reverse = false;
                calibrate_stage++;
            }
        }
    }
}

// void Robot::move_to_target_precise(float delta_time)
// {
//     rw_robot.lock();
//     vec2 dir = target - position;
//     float orientation = this->orientation;
//     if (motors_reverse)
//         orientation - 180;
//     rw_robot.unlock();

//     if (length(dir) < 0.08)
//     {
//         stop(true, true, false);
//         return;
//     };

//     const float deltaError = 1;
//     float r = radians(orientation);

//     float angle = -calc_delta_angle({cos(r), sin(r)}, dir);

//     if (abs(degrees(angle)) > deltaError)
//     {
//         float right = angle > 0 ? -1 : 1;
//         float magnitude = abs(degrees(angle)) > 2 ? 1 : 0.25f;
//         update_motors(delta_time, right * magnitude * -speed, right * magnitude * speed);
//         return;
//     }

//     update_motors(delta_time, speed, speed);
// }

ActionMap Robot::get_actions_map()
{
    return {
        {typeid(MoveCmd), [&](const std::any &msg)
         {
             const MoveCmd &cmd = std::any_cast<MoveCmd>(msg);
             std::cout << "received move command " << cmd.move_x << " " << cmd.move_y;
             process_move_cmd(cmd);
         }},
        {typeid(StopCmd), [&](const std::any &msg)
         {
             const StopCmd &cmd = std::any_cast<StopCmd>(msg);
             process_stop_cmd(cmd);
         }},
        {typeid(RemoteStateMsg), [&](const std::any &gmsg)
         {
             const RemoteStateMsg &msg = std::any_cast<RemoteStateMsg>(gmsg);
             process_remote_state(msg);
         }},
        {typeid(CalibrateMsg), [&](const std::any &msg)
         {
             this->calibrate_stage = 0;
         }},
        {typeid(CalibrateDefenderPositionCmd), [&](const std::any &msg)
         {
             const CalibrateDefenderPositionCmd &cmd = std::any_cast<CalibrateDefenderPositionCmd>(msg);
             std::cout << "received calibrate command " << cmd.x << " " << cmd.y;
             process_calibrate_defender_position(cmd);
         }},
    };
}

void Robot::move_to_target_smooth(float delta_time)
{
    rw_robot.lock();
    vec2 dir = target - position;
    float orientation = this->orientation;
    rw_robot.unlock();

    if (length(dir) < 3)
    {
        stop(true, true, false);
        return;
    };

    // rotate
    vec2 dir2;
    float rad = -radians(orientation);
    dir2.x = dir.x * cos(rad) - dir.y * sin(rad);
    dir2.y = dir.x * sin(rad) + dir.y * cos(rad);
    dir2 = normalize(dir2);

    float rot = atan2(dir2.y, dir2.x);

    float p = abs(degrees(rot)) / 90;
    if (p > 1)
        p = 1;
    if (p < 0)
        p = 0;
    float speedl = sin(rot) < 0 ? speed : 2 * speed - 1000 * p; // L -> Rn capper à 1 si la target est à droite
    float speedr = sin(rot) > 0 ? speed : 2 * speed - 1000 * p; // R -> G capper à G si la target est à gauche

    update_motors(delta_time, speedl, speedr);
}

void Robot::update_motors(float delta_time, float speedl, float speedr)
{
    clear_screen();

    float r = radians(orientation);
    vec2 front = {cos(r), sin(r)};
    vec2 frontPerp = {-front.y, front.x};
    vec2 newLeft = -h_wheels_dist * frontPerp + ((speedl / 1000) * cm_per_1000_tick) * delta_time * front;
    vec2 newRight = +h_wheels_dist * frontPerp + ((speedr / 1000) * cm_per_1000_tick) * delta_time * front;
    vec2 newPos = 0.5f * (newLeft + newRight);
    vec2 newFront = normalize(newRight - newLeft);
    newFront = -vec2(-newFront.y, newFront.x);
    float deltaAngle = atan2(
        (front.x * newFront.y) - (newFront.x * front.y),
        front.x * newFront.x + front.y * newFront.y);

    std::unique_lock lock(rw_robot);
    if (mvAction == Iddle)
        return;

    this->orientation += -degrees(deltaAngle);
    this->position += newPos;

    // std::cout << "ROT: " << degrees(rot) << std::endl;
    std::cout << "Position: " << position.x << " " << position.y << std::endl;
    std::cout << "Orientation: " << orientation << std::endl;
    std::cout << "deltaAngle " << deltaAngle << std::endl;
    std::cout << "speedl: " << speedl << std::endl;
    std::cout << "speedr: " << speedr << std::endl;
    std::cout << "front: " << front.x << " " << front.y << std::endl;
    std::cout << "frontnew: " << newFront.x << " " << newFront.y << std::endl;

    this->get_motor_left().set_speed_sp(-speedl).run_forever();
    this->get_motor_right().set_speed_sp(-speedr).run_forever();
}

void Robot::loop(float delta_time)
{
    if (calibrate_stage <= 4)
        calibrate_logic(delta_time);

    logic();

    switch (mvAction)
    {
    case Precise:
        move_to_target_precise(target.x, target.y, delta_time);
        stop(true, true, true);
        break;
    case Smooth:
        move_to_target_smooth(delta_time);
        break;
    }

    // target = {0, 10};
    // move_to_target_precise(delta_time);
    // std::this_thread::sleep_for(std::chrono::milliseconds(1 * 1000));
    // stop(true, true, false);
    // exit(0);
}

// void Robot::stop(bool left, bool right, bool cage)
// {
//     target = position;

//     if (left) get_motor_left().stop();
//     if (right) get_motor_right().stop();
//     // if (cage) cage_lift.stop();
// }

void Robot::process_move_cmd(const MoveCmd &cmd)
{
    std::unique_lock<std::mutex> lock(rw_robot);
    std::cout << "MoveCmd: " << cmd.move_x << " " << cmd.move_y << " " << std::endl;

    target = {cmd.move_x, cmd.move_y};
    mvAction = Precise;
}

void Robot::process_stop_cmd(const StopCmd &cmd)
{
    std::unique_lock<std::mutex> lock(rw_robot);
    std::cout << "StopCmd received " << std::endl;

    stop(true, true, true);
    mvAction = Iddle;
}

void Robot::process_remote_state(const RemoteStateMsg &ext)
{
    std::unique_lock lock(rw_ext);

    this->ext.robots = decodeList<Entity>(ext.robots);
    this->ext.balls = decodeList<Entity>(ext.balls);
    this->ext.cubes = decodeList<Entity>(ext.cubes);
}

RobotStateMsg Robot::get_update_msg()
{
    std::unique_lock<std::mutex> lock(rw_robot);

    RobotStateMsg msg;
    msg.angle = orientation;
    msg.x = position.x;
    msg.y = position.y;
    return msg;
}
