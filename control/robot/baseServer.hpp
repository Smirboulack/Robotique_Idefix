#pragma once 

#include <any>
#include <iostream>
#include <iterator>
#include <map>

#include <memory>
#include <mutex>
#include <networking/Buffer.h>
#include <networking/TCPAbstraction.h>
#include <networking/TCPServer.h>

#include <Buffer.cpp>
#include <TCPAbstraction.cpp>
#include <TCPServer.cpp>
#include <unordered_map>

#include "../ArgumentParser.h"

#include "encoding/pack.h"
#include "robot-server.hpp"
#include "shared.hpp"

// template <typename T>
// struct Lock{
// private:
//   std::unique_lock<std::mutex> lock;
// public:
//   Lock(T& data, std::mutex& mutex): data(data), lock(mutex) {}
//   T& data;
// };

struct Server;

struct CommandBuffer {
private:
  encoding::Bytearray buffer;
  std::mutex mutex;
public:
  template <typename T>
  void pack(const T& data){
    std::unique_lock<std::mutex> lock(mutex);
    encoding::Bytearray newbuf = encoding::Packer::pack(data);
    buffer.insert(buffer.end(), newbuf.begin(), newbuf.end());
  }

  void push_back(encoding::Bytearray b){
    std::unique_lock<std::mutex> lock(mutex);
    buffer.insert(buffer.end(), b.begin(), b.end());
  }

  void send_packs(int client, Server& server);
};

struct RobotClient {
public:
  int socket;
  RobotType type = None;
  std::unique_ptr<RobotBackend> backend;
  bool alive;
  CommandBuffer cmdBuffer = CommandBuffer();

  RobotClient(){}
  RobotClient(int socket): socket(socket){}

  void assign_backend(RobotBackend* backend){
    this->backend = std::unique_ptr<RobotBackend>(backend);
  }

  RobotBackend* get_backend(){
    return this->backend.get();
  }

  void flush(Server& server){
    cmdBuffer.send_packs(socket, server);
  }
};

class Server : private networking::TCPServerAbstraction {
public:
  std::unordered_map<int, RobotClient> idToClients;
public:
  ActionMap actions = ActionMap();

  Server() : networking::TCPServerAbstraction(2048) {}

  void set_message_callbacks(ActionMap act){
    actions.merge(act);
  }

  bool clientIsConnecting(networking::ClientData datas);

  virtual void messageReceived(networking::ClientData datas,
                               networking::Buffer buffer);
  void start(ParsedArgs args);
  void stop() { finalize(); }
  void sendToRobot(int client, networking::Buffer b){
    sendTo(client, b);
  }
  template <typename T>
  void enqueue_broadcast(const T& data);
  void enqueue_broadcast(encoding::Bytearray b);
  void process_data();
  void flush();
};

bool Server::clientIsConnecting(networking::ClientData datas) {
  auto [sock, info, cnx] = datas;
  
  RobotClient& client = idToClients[sock];
  client.socket = sock;

  return true;
}

void Server::messageReceived(networking::ClientData datas,
                             networking::Buffer buffer) {
  auto [sock, info, cnx] = datas;
  encoding::Bytearray ba(buffer.data(), buffer.data() + buffer.length());
  auto [index, result] = encoding::Packer::unpack(ba, 0);
  const std::any &value = result.get();

  try {
    RobotClient& client = idToClients[sock];
 
    // If we had a succesful handshake, assign the backend to the robot
    if (result.type() == typeid(HandShakeMsg) && !client.backend){
      HandShakeMsg& msg = result.value<HandShakeMsg>();
      client.alive = true;
      
      switch (msg.robot_id){
        case Catcher: 
          client.assign_backend(new CatcherRobotBackend()); 
          break;
        case Defender: 
          client.assign_backend(new DefenderRobotBackend()); 
          break; 
      }

      // Confirmation
      sendTo(client.socket, networking::Buffer(encoding::Packer::pack(0)));
      return;
    }

    if (client.backend)
      client.backend->process_msg(result);
    
  } catch (const std::bad_any_cast &e) {}
}

void Server::start(ParsedArgs args) {
  std::string interface(std::any_cast<std::string>(args["interface"]));
  int port = std::any_cast<int>(args["port"]);

  std::cout << "port: " << port << std::endl;

  initialize(interface, port);


  passiveReceive([this](networking::ClientData d, networking::Buffer b) {
    this->messageReceived(d, b);
  });
  
  listenToClients([this](networking::ClientData d) -> bool {
    return this->clientIsConnecting(d);
  });
}

void Server::process_data() {
  for (auto& pair : idToClients){
    auto& [_, client] = pair;
    if (client.backend){
      client.backend->process_data();
    }
  }
}

template <typename T>
void Server::enqueue_broadcast(const T& data){
  enqueue_broadcast(encoding::Packer::pack(data));
}

void Server::enqueue_broadcast(encoding::Bytearray b) {
  for (auto& [_, client] : idToClients){
    if (client.alive){
      client.cmdBuffer.push_back(b);
    }
  }
}

void Server::flush() {
  for (auto& pair : idToClients){
    auto& [_, client] = pair;
    client.flush(*this);
  }
}

void CommandBuffer::send_packs(int client, Server& server){
  if (buffer.size() == 0) return;
  std::unique_lock<std::mutex> lock(mutex);
  if (buffer.size() == 0) return;

  server.sendToRobot(client, this->buffer);
  this->buffer.clear();
}
