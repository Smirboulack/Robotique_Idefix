#pragma once

#include "shared.hpp"
#include <any>
#include <functional>
#include <typeindex>


using Action = std::function<void(const std::any&)>;
using ActionMap = std::unordered_map<std::type_index, Action>;

struct RobotBackend {
protected:
  float pos_x, pos_y, orientation;
public:
  ActionMap msgActions = {};
  void process_msg(encoding::Generic& result){
    auto actionIt = msgActions.find(result.type());
    if (actionIt != msgActions.end()){
      Action& fn = (*actionIt).second;
      fn(result.get());
    }
  }
  virtual void process_data() = 0;
};

struct CatcherRobotBackend : public RobotBackend {
private:
  bool lift;
public:
  CatcherRobotBackend() : RobotBackend() {
    this->msgActions.insert({
      {typeid(RobotStateMsg), [&](const std::any& data){
        const RobotStateMsg& msg = std::any_cast<const RobotStateMsg&>(data);
        pos_x = msg.x;
        pos_y = msg.y;
        orientation = msg.angle;
        lift = msg.is_cage_lifted;
      }}
    });
  }
  void process_data() override {
    
  }
};

struct DefenderRobotBackend : public RobotBackend {
  void process_data() override {

  }
};
