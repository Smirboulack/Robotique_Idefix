#pragma once
#include <any>
#include <encoding/pack.h>
#include <pack.cpp>
#include "encoding/traits.h"
#include "packer.hpp"

enum RobotType
{
  None,
  Catcher,
  Defender
};

struct Entity
{
  Entity(float x, float y) : x(x), y(y), id(-1) {}
  Entity(int id, float x, float y) : x(x), y(y) {}
  int id;
  float x, y;
};

struct RemoteStateMsg
{
  encoding::List robots, balls, cubes;
};

struct AISwitchCmd
{
  bool on;
};

struct RobotStateMsg
{
  RobotStateMsg() {}
  float x = 0, y = 0, angle = 0;
  bool is_cage_lifted = false;
};

struct CalibrateMsg
{
};

struct CalibrateDefenderPositionCmd
{
  float x, y;
};

struct HandShakeMsg
{
  HandShakeMsg(int id) : robot_id(id) {}
  int robot_id;
};

struct MoveCmd
{
  float move_x, move_y;
};

struct LiftCmd
{
  bool lift;
};

struct StopCmd
{
  bool left = true, right = true, cage = true;
};

// Register available struct to be used with packer
Register_Type(Entity, "et");
Register_Type(HandShakeMsg, "hs");
Register_Type(MoveCmd, "cm");
Register_Type(StopCmd, "SC");
Register_Type(LiftCmd, "lc");
Register_Type(RobotStateMsg, "st");
Register_Type(CalibrateMsg, "CC");
Register_Type(CalibrateDefenderPositionCmd, "CD");

template <>
struct encoding::PackTraits<RemoteStateMsg> : encoding::RegisteredInFactory<RemoteStateMsg>
{
  static std::string code() { return "rs"; }
  static encoding::Bytearray encode(const encoding::Generic &b)
  {
    Bytearray buffer;

    const auto &data = b.value<const RemoteStateMsg>();

    Bytearray b1 = encoding::Packer::pack(data.robots);
    Bytearray b2 = encoding::Packer::pack(data.balls);
    Bytearray b3 = encoding::Packer::pack(data.cubes);

    buffer.insert(buffer.end(), b1.begin(), b1.end());
    buffer.insert(buffer.end(), b2.begin(), b2.end());
    buffer.insert(buffer.end(), b3.begin(), b3.end());

    return buffer;
  }
  static encoding::DecoderResult decode(const encoding::Bytearray &buffer,
                                        int index)
  {
    RemoteStateMsg msg;

    auto [i1, data1] = encoding::Packer::unpack(buffer, index);
    auto [i2, data2] = encoding::Packer::unpack(buffer, i1);
    auto [i3, data3] = encoding::Packer::unpack(buffer, i2);

    msg.robots = data1.value<List>();
    msg.balls = data2.value<List>();
    msg.cubes = data3.value<List>();

    return DecoderResult(i3, msg);
  }

private:
  static void fake() { s_bRegistered; }
};
