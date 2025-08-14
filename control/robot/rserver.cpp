#include <cstdlib>
#include <iostream>

#include "baseServer.hpp"
#include "cmdline.hpp"
#include "packer.hpp"
#include "shared.hpp"

#include "../../recon/src/app.hpp"
#include "../client.cpp"

recon::app::ReconViewer SetupRecon(Client & client, int argc, char** argv) {
  recon::app::ReconViewer app;
  app.Control();
  ArgumentParser parser;
  parser.add_argument<std::string>('s',"server",std::string("192.168.1.134"),"store",true,"");
  parser.add_argument<int>('p',"port",2120,"store",true,"");
  ParsedArgs args = parser.parse_args(argc,argv);
  client.start(args);

  return app;
}

RemoteStateMsg process_image(recon::app::ReconViewer& app, Client& client){
  RemoteStateMsg state;

  if (!client._frame.empty()) {
    app.Process(client._frame);
  }

  for (auto & pos : app.RedBallPositions()) {
    state.balls.push_back({Entity(pos.x, pos.y)});
  }

  for (auto & pos : app.BlueBallPositions()) {
    state.balls.push_back({Entity(pos.x, pos.y)});
  }

  for (auto & robot : app.RobotPositions()) {
    auto pos = robot.second;
    state.robots.push_back({Entity(robot.first, pos.x, pos.y)});
  }

  return state;
}

RemoteStateMsg premade_state(){
  RemoteStateMsg msg;
  msg.balls = encodeList(std::vector<Entity>({
    Entity(0, 30)
  }));

  return msg;
}

int main(int argc, char **argv) {
  ArgumentParser parser;
  parser.add_argument<std::string>('i', "interface", std::string(""), "store",
                                   true, "");
  parser.add_argument<int>('p', "port", 4000, "store", true, "");
  ParsedArgs args = parser.parse_args(argc, argv);

  bool no_image = false;
  for (int i = 0 ; i < argc; i++){
    if (std::string(argv[i]) == "no-image") no_image = true;
  }

  long long int i = 0;
  
  Server robotServer;
  Client imageClient;

  std::cout << "pre start" << std::endl;
  robotServer.start(args);
  std::cout << "port start" << std::endl;
  
  std::thread cmdt(cmd_thread, std::ref(robotServer));

  std::vector<Entity> testarray = { Entity(30,30) };

  recon::app::ReconViewer imageApp;
  
  if (!no_image)
    imageApp = SetupRecon(imageClient, argc, argv);

  while (true) {
    RemoteStateMsg state = no_image ? premade_state() : process_image(imageApp, imageClient);

    robotServer.process_data();

    robotServer.enqueue_broadcast(state);

    robotServer.flush();

    std::this_thread::sleep_for(std::chrono::milliseconds(1000 / 60));
  }

  robotServer.stop();
  return 0;
}
