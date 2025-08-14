#pragma once

#include "baseServer.hpp"
#include <exception>

using Args = std::vector<std::string>;

std::vector<std::string> split(std::string s)
{
  if (s.size() == 0)
    return {};

  std::stringstream ss(s);
  std::istream_iterator<std::string> begin(ss);
  std::istream_iterator<std::string> end;
  std::vector<std::string> vstrings(begin, end);
  std::copy(vstrings.begin(), vstrings.end(), std::ostream_iterator<std::string>(std::cout, "\n"));
  return vstrings;
}

void cmd_calibrate(Server &server, RobotClient *client, Args args)
{
  client->cmdBuffer.pack(CalibrateMsg());
}

void cmd_calibrate_defender(Server &server, RobotClient *client, Args args)
{
  CalibrateDefenderPositionCmd cmd;
  if (args.size() > 2)
  {
    cmd.x = std::stof(args[1]);
    cmd.y = std::stof(args[2]);
    client->cmdBuffer.pack(cmd);
  }
}

void cmd_move(Server &server, RobotClient *client, Args args)
{
  MoveCmd cmd;
  if (args.size() > 2)
  {
    cmd.move_x = std::stof(args[1]);
    cmd.move_y = std::stof(args[2]);
    client->cmdBuffer.pack(cmd);
  }
}

void cmd_stop(Server &server, RobotClient *client, Args args)
{
  StopCmd cmd;
  client->cmdBuffer.pack(cmd);
}

void cmd_help(Server &server, RobotClient *client, Args args)
{
  char *commands[] = {
      "calibrate   : Calibrates the robot ",
      "calibrateDefender (x) (y) : Calibrates the defender robot",
      "stop        : Stops all motors",
      "move (x) (y): Move to target location",
  };

  for (int i = 0; i < sizeof(commands) / 8; i++)
  {
    std::cout << commands[i] << std::endl;
  }
}

RobotClient *cmd_thread_select_socket(Server &server)
{
  while (true)
  {
    std::cout << "Choose a socket to connect the command line: (r to reload)" << std::endl;
    std::vector<RobotClient *> clients;
    int i = 0;
    for (auto &pair : server.idToClients)
    {
      auto &[socket, client] = pair;
      clients.push_back(&client);
      std::cout << i << " : RobotType " << client.type << " | socket " << client.socket << std::endl;
      i++;
    }
    std::string input;
    std::getline(std::cin, input);
    std::vector<std::string> strs = split(input);

    if (strs.size() >= 1 && strs[0].compare("r") == 0)
      continue;
    if (strs.size() >= 1 && strs[0].compare("exit") == 0)
      return nullptr;

    try
    {
      int index = std::stoi(input);
      if (index < 0 || index > clients.size())
        continue;
      return clients[index];
    }
    catch (std::exception e)
    {
      continue;
    }
  }
}

void cmd_thread(Server &server)
{
  while (true)
  {
    RobotClient *client = cmd_thread_select_socket(server);

    if (client == nullptr)
      return;

    while (true)
    {
      std::string input;
      std::getline(std::cin, input);
      std::vector<std::string> args = split(input);

      if (args.size() == 0)
        std::cout << "No value given" << std::endl;
      if (args[0].length() == 0 || args[0] == "help")
        cmd_help(server, client, args);
      if (args[0].compare("move") == 0)
        cmd_move(server, client, args);
      if (args[0].compare("stop") == 0)
        cmd_stop(server, client, args);
      if (args[0].compare("calibrate") == 0)
        cmd_calibrate(server, client, args);
      if (args[0].compare("calibrateDefender") == 0)
        cmd_calibrate_defender(server, client, args);
      if (args[0].compare("exit") == 0)
        break;
    }
  }
}
