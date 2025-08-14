#include <any>
#include <bitset>
#include <iostream>
#include <iterator>
#include <map>
#include <unordered_map>
#include <networking/Exception.h>
#include <networking/TCPClient.h>

#include <networking/Buffer.h>
#include <networking/TCPAbstraction.h>
#include <networking/TCPClient.h>

#include <Buffer.cpp>
#include <TCPAbstraction.cpp>
#include <TCPClient.cpp>
#include <optional>

#include "../ArgumentParser.h"
#include "encoding/generic.h"
#include "encoding/pack.h"
#include "shared.hpp"

class RobotClient : private networking::TCPClientAbstraction {
public:
  using Action = std::function<void(const std::any&)>;
  using ActionMap = std::unordered_map<std::type_index, Action>;
  ActionMap actions = ActionMap();
public:
  RobotClient() : networking::TCPClientAbstraction(2048) {}

  void set_message_callbacks(ActionMap act){
    actions.merge(act);
  }

  void incomingMessage(int sock, networking::Buffer buffer) {
    if (buffer.length() == 0)
      return;

    encoding::Bytearray ba(buffer.data(), buffer.data() + buffer.length());

    auto [index, result] = encoding::Packer::unpack(ba, 0);

    try {
      
      auto actionIt = actions.find(result.type());
      if (actionIt != actions.end()){
        Action& fn = (*actionIt).second;
        fn(result.get());
      }
    } catch (const std::bad_any_cast &e) {}
  }

  void updateStateInServer(RobotStateMsg state) {
    networking::Buffer bufferState(encoding::Packer::pack(state));
    send(bufferState);
  }

  void start(ParsedArgs args, RobotType type) {
    std::string address(std::any_cast<std::string>(args["server"]));
    int port = std::any_cast<int>(args["port"]);
    std::cout << "initialize" << std::endl;

    this->connected = false;
    initialize(address, port);

    if (!this->connected){
      throw networking::DisconnectedException();
    }

    // Send our handshake and wait for an answer
    std::cout << "Sending handshake to server ..." << std::endl;
    send(encoding::Packer::pack(HandShakeMsg(type)));

    std::cout << "Waiting for a response" << std::endl;
    networking::Buffer buffer2;
    buffer2 = receive();
    if (buffer2.length() == 0) {
      finalize();
      return;
    }


    std::cout << "Client is started !" << std::endl;

    passiveReceive(
        [this](int d, networking::Buffer b) { this->incomingMessage(d, b); });

  
  }
  void stop() {
    std::cout << "finalize" << std::endl;
    finalize();
  }
  bool alive() { return connected; }
};
