#pragma once
#include "robot.hpp"

class RobotCatcher : public Robot
{
public:
  // 32
  RobotCatcher() : Robot(20.3f / 2, 35 * 2, 500) {}

protected:
  robot_motor &get_motor_left() override { return motor_left; }
  robot_motor &get_motor_right() override { return motor_right; }
  robot_motor motor_left = robot_motor(OUTPUT_C);
  robot_motor motor_right = robot_motor(OUTPUT_B);
  robot_motor cage_lift = robot_motor(OUTPUT_A);

  void logic() override;
  ActionMap get_actions_map() override;
  void lift_cage(bool state);
  void stop(bool left, bool right, bool cage) override;
  void move_to_target_precise(float x, float y, float delta_time) override;
  void process_calibrate_defender_position(const CalibrateDefenderPositionCmd &cmd) override;

  const vec2 GOAL = {10, 10};

  bool hasItem;
};

void RobotCatcher::lift_cage(bool state)
{
  int position = state ? 180 : -10;
  int speed = state ? 300 : -300;

  cage_lift.set_position_sp(position).set_speed_sp(speed).run_to_abs_pos();

  std::this_thread::sleep_for(std::chrono::milliseconds(2 * 1000));
}

void RobotCatcher::logic()
{
  return;
  std::unique_lock lock(rw_ext);

  auto position = this->position;

  if (hasItem)
  {
    mvAction = Precise;
    target = GOAL;

    if (glm::distance(position, GOAL) < 5)
    {
      mvAction = Iddle;
      lift_cage(true);
      hasItem = false;
    }

    return;
  }

  // Get closest ball
  if (ext.balls.size() == 0)
  {
    mvAction = Iddle;
    return;
  }

  vec2 minTarget;
  float distance = std::numeric_limits<float>::infinity();
  for (Entity &ent : ext.balls)
  {
    vec2 t = vec2(ent.x, ent.y);
    std::cout << "found " << t.x << " " << t.y << std::endl;
    float d = glm::distance(position, t);
    if (d < distance)
    {
      distance = d;
      minTarget = t;
    }
  }

  if (distance < 3)
  {
    mvAction = Iddle;
    lift_cage(false);
    hasItem = true;

    return;
  }

  // Move to target
  const float deltaFront = 5;
  target = minTarget;
  mvAction = distance < 15 ? Precise : Precise;
}

ActionMap RobotCatcher::get_actions_map()
{
  auto map = Robot::get_actions_map();
  // map.merge({});
  return map;
}

void RobotCatcher::stop(bool left, bool right, bool cage)
{
  cout << "Je m'arrête, car j'ai reçu le message RobotCatcher" << endl;
  if (left)
    motor_left.stop();
  if (right)
    motor_right.stop();
  if (cage)
    cage_lift.stop();
}

inline void RobotCatcher::move_to_target_precise(float x, float y, float delta_time)
{
  rw_robot.lock();
  vec2 dir = target - position;
  float orientation = this->orientation;
  if (motors_reverse)
    orientation - 180;
  rw_robot.unlock();

  if (length(dir) < 0.08)
  {
    stop(true, true, false);
    return;
  };

  const float deltaError = 1;
  float r = radians(orientation);

  float angle = -calc_delta_angle({cos(r), sin(r)}, dir);

  if (abs(degrees(angle)) > deltaError)
  {
    float right = angle > 0 ? -1 : 1;
    float magnitude = abs(degrees(angle)) > 2 ? 1 : 0.25f;
    update_motors(delta_time, right * magnitude * -speed, right * magnitude * speed);
    return;
  }

  update_motors(delta_time, speed, speed);
}

inline void RobotCatcher::process_calibrate_defender_position(const CalibrateDefenderPositionCmd &cmd)
{
  cout << "Tu es au mauvais endroit au mauvais moment get back soldier !" << endl;
}
