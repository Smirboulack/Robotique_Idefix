#pragma once
#include "robot.hpp"
#include <ev3dev.h>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <mutex>
#include <iostream>
#include <cmath>
#include <limits>
#include <chrono>
#include <utility>
#include <robot/shared.hpp>

using namespace ev3dev;
using namespace glm;
using namespace std;

class RobotDefender : public Robot
{
private:
  float x, y;
  float vitesse;
  large_motor motor_left1;
  large_motor motor_left2;
  large_motor motor_right1;
  large_motor motor_right2;
  gyro_sensor gyroscope;

public:
  // RobotDefender() : Robot(20.3f / 2, (18.7) / 2, 500) {}
  RobotDefender();
  RobotDefender(float initialX, float initialY);
  void allerToutDroit();
  void allerAGauche();
  void allerADroite();
  void allerAvantEtDroite();
  void reculer();
  void stop(bool x1, bool x2, bool x3) override;
  void resume();
  void setPosition(float newX, float newY);
  pair<float, float> getPosition() const;
  float getVitesse() const;
  float getAngle() const;
  float get_target_angle(float cibleX, float cibleY);
  void tourner_vers_angle(float cibleAngle);
  void atteindreCible(float cibleX, float cibleY);
  void dessinerArcDeCercle(float rayon, float angle);
  void process_calibrate_defender_position(const CalibrateDefenderPositionCmd &cmd) override;

protected:
  robot_motor &get_motor_left() override { return motor_left1; }
  robot_motor &get_motor_right() override { return motor_right1; }
  // robot_motor motor_left = robot_motor(OUTPUT_C);
  // robot_motor motor_right = robot_motor(OUTPUT_B);

  void logic() override;
  ActionMap get_actions_map() override;
  void move_to_target_precise(float x, float y, float delta_time) override;
  const vec2 GOAL = {10, 10};
};

RobotDefender::RobotDefender()
    : Robot(0, 0, 1000), x(0), y(0), vitesse(1000),
      motor_left1(OUTPUT_D), motor_right1(OUTPUT_A),
      motor_left2(ev3dev::OUTPUT_C), motor_right2(ev3dev::OUTPUT_B),
      gyroscope(INPUT_1)
{
  gyroscope.set_mode("GYRO-ANG");
  cout << "RobotDefender created" << endl;
}

RobotDefender::RobotDefender(float initialX, float initialY)
    : Robot(0, 0, 1000), x(initialX), y(initialY), vitesse(1000), motor_left1(OUTPUT_D), motor_right1(OUTPUT_A),
      motor_left2(ev3dev::OUTPUT_C), motor_right2(ev3dev::OUTPUT_B),
      gyroscope(INPUT_1)
{
  gyroscope.set_mode("GYRO-ANG");
}

void RobotDefender::allerToutDroit()
{
  motor_left1.set_speed_sp(vitesse);
  motor_right1.set_speed_sp(vitesse);
  motor_left2.set_speed_sp(-vitesse);
  motor_right2.set_speed_sp(-vitesse);
  motor_left1.run_forever();
  motor_right1.run_forever();
  motor_left2.run_forever();
  motor_right2.run_forever();
}

void RobotDefender::allerAGauche()
{
  motor_left1.set_speed_sp(-vitesse);
  motor_right1.set_speed_sp(vitesse);
  motor_left2.set_speed_sp(vitesse);
  motor_right2.set_speed_sp(-vitesse);
  motor_left1.run_forever();
  motor_right1.run_forever();
  motor_left2.run_forever();
  motor_right2.run_forever();
}

void RobotDefender::allerADroite()
{
  motor_left1.set_speed_sp(vitesse);
  motor_right1.set_speed_sp(-vitesse);
  motor_left2.set_speed_sp(-vitesse);
  motor_right2.set_speed_sp(vitesse);
  motor_left1.run_forever();
  motor_right1.run_forever();
  motor_left2.run_forever();
  motor_right2.run_forever();
}

void RobotDefender::allerAvantEtDroite()
{
  motor_left1.set_speed_sp(vitesse);
  motor_right1.set_speed_sp(vitesse / 2);
  motor_left2.set_speed_sp(-vitesse);
  motor_right2.set_speed_sp(-vitesse / 2);
  motor_left1.run_forever();
  motor_right1.run_forever();
  motor_left2.run_forever();
  motor_right2.run_forever();
}

void RobotDefender::reculer()
{
  motor_left1.set_speed_sp(-vitesse);
  motor_right1.set_speed_sp(-vitesse);
  motor_left2.set_speed_sp(vitesse);
  motor_right2.set_speed_sp(vitesse);
  motor_left1.run_forever();
  motor_right1.run_forever();
  motor_left2.run_forever();
  motor_right2.run_forever();
}

void RobotDefender::stop(bool x1, bool x2, bool x3)
{
  motor_left1.stop();
  motor_right1.stop();
  motor_left2.stop();
  motor_right2.stop();
}

void RobotDefender::resume()
{
  motor_left1.run_forever();
  motor_right1.run_forever();
  motor_left2.run_forever();
  motor_right2.run_forever();
}

void RobotDefender::setPosition(float newX, float newY)
{
  x = newX;
  y = newY;
}

pair<float, float> RobotDefender::getPosition() const
{
  return make_pair(x, y);
}

float RobotDefender::getVitesse() const
{
  return vitesse;
}

float RobotDefender::getAngle() const
{
  int angle = gyroscope.value(); // Lire l'angle du gyroscope
  angle = angle % 360;           // Appliquer le modulo 360
  if (angle < 0)
    angle += 360; // Assurer un angle positif
  return angle;
}

float RobotDefender::get_target_angle(float cibleX, float cibleY)
{
  return atan2(cibleY - y, cibleX - x) * 180 / M_PI;
}

void RobotDefender::tourner_vers_angle(float cibleAngle)
{
  this->vitesse = 500; // Réduire la vitesse pour tourner
  // Calculer la différence d'angle
  float angle = getAngle();
  float angle_diff = cibleAngle - angle;

  // Normaliser angleDifference à la plage [-180, 180]
  while (angle_diff > 180)
    angle_diff -= 360;
  while (angle_diff < -180)
    angle_diff += 360;

  cout << "Angle actuel : " << angle << " Angle cible : " << cibleAngle << " Différence d'angle : " << angle_diff << endl;
  stop(true, true, true);
  // Déterminer la direction de rotation
  int direction = (angle_diff > 0) ? 1 : -1;

  // Définir la vitesse maximale des moteurs
  motor_left1.set_speed_sp(direction * vitesse);
  motor_right1.set_speed_sp(-direction * vitesse);
  motor_left2.set_speed_sp(direction * -vitesse);
  motor_right2.set_speed_sp(-direction * -vitesse);

  // Lancer les moteurs
  motor_left1.run_forever();
  motor_right1.run_forever();
  motor_left2.run_forever();
  motor_right2.run_forever();

  // Attendre que le robot atteigne l'angle cible
  while (true)
  {
    float current_angle = getAngle();
    float current_angle_diff = cibleAngle - current_angle;

    while (current_angle_diff > 180)
      current_angle_diff -= 360;
    while (current_angle_diff < -180)
      current_angle_diff += 360;

    if (abs(current_angle_diff) <= 5) // Tolérance d'angle
    {
      stop(true, true, true);
      break;
    }

    this_thread::sleep_for(chrono::milliseconds(10));
  }
  this->vitesse = 1000; // Rétablir la vitesse normale
}

void RobotDefender::atteindreCible(float cibleX, float cibleY)
{
  float deltaX = cibleX - x;
  float deltaY = cibleY - y;
  float distance_to_target = std::sqrt(deltaX * deltaX + deltaY * deltaY);

  if ((distance_to_target <= 10))
  {
    cout << "Le robot est déjà à la cible" << endl;
    return;
  }
  // Calculer l'angle cible
  float targetAngle = get_target_angle(cibleX, cibleY);

  // // Tourner vers l'angle cible
  // tourner_vers_angle(targetAngle);

  // // Avancer vers la cible
  // while (distance_to_target > 10)
  // {
  //   // Calculer la distance à la cible
  //   deltaX = cibleX - x;
  //   deltaY = cibleY - y;
  //   distance_to_target = std::sqrt(deltaX * deltaX + deltaY * deltaY);
  //   cout << "Distance vers la cible : " << distance_to_target << endl;

  //   // Avancer vers la cible
  //   motor_left1.set_speed_sp(vitesse);
  //   motor_right1.set_speed_sp(vitesse);
  //   motor_left2.set_speed_sp(-vitesse);
  //   motor_right2.set_speed_sp(-vitesse);
  //   motor_left1.run_forever();
  //   motor_right1.run_forever();
  //   motor_left2.run_forever();
  //   motor_right2.run_forever();

  //   // Mise à jour de la position (simplifiée pour cet exemple)
  //   float deltaT = 0.01f; // Intervalle de temps pour la mise à jour (à ajuster selon vos besoins)
  //   x += std::cos(targetAngle * M_PI / 180.0) * vitesse * deltaT;
  //   y += std::sin(targetAngle * M_PI / 180.0) * vitesse * deltaT;

  //   // Attendre un court instant pour que le robot se déplace
  //   std::this_thread::sleep_for(std::chrono::milliseconds(100));
  // }

  // // Mettre à jour la position et l'angle du robot
  // x = cibleX;
  // y = cibleY;
  // stop(true, true, true);
}

void RobotDefender::dessinerArcDeCercle(float rayon, float angle)
{
  motor_left1.set_speed_sp(vitesse * 0.5);
  motor_right1.set_speed_sp(vitesse);
  motor_left2.set_speed_sp(-vitesse * 0.5);
  motor_right2.set_speed_sp(-vitesse);
  motor_left1.run_forever();
  motor_right1.run_forever();
  motor_left2.run_forever();
  motor_right2.run_forever();

  // Simulate varying the speed of the left motor over time
  for (int i = 0; i < 180; ++i)
  {
    motor_left1.set_speed_sp(vitesse * (0.5 + 0.5 * sin(i * 0.1)));  // Vary speed
    motor_left2.set_speed_sp(-vitesse * (0.5 + 0.5 * sin(i * 0.1))); // Vary speed
    this_thread::sleep_for(chrono::milliseconds(100));               // Wait for 100ms
  }

  // Stop the motors after completing the arc
  stop(true, true, true);
}

inline void RobotDefender::process_calibrate_defender_position(const CalibrateDefenderPositionCmd &cmd)
{
  this->x = cmd.x;
  this->y = cmd.y;
  cout << "mes positions sont " << this->getPosition().first << " " << this->getPosition().second << endl;
  cout << "mon angle est " << this->getAngle() << endl;
}

void RobotDefender::logic()
{
}

ActionMap RobotDefender::get_actions_map()
{
  auto map = Robot::get_actions_map();
  // map.merge({});
  return map;
}

inline void RobotDefender::move_to_target_precise(float x, float y, float delta_time)
{
  atteindreCible(x, y);
}
