#include "robot/packer.hpp"
#include "robot/shared.hpp"
#include <ev3dev.h>
#include <fstream>
#include <iostream>
#include <unistd.h>
#include <chrono>
#include <thread>
#include <csignal>
#include <cstdlib>
#include <robot/baseClient.hpp>
#include <string>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include "robotCatcher.hpp"
#include "robotDefender.hpp"


using namespace ev3dev;
using namespace glm;

const float delta_time = 1.0f / 60 ;
const int ms_per_tick = delta_time * 1000;

Robot* robot;
RobotClient client;
std::ofstream logger;

void loop(bool offline = false)
{
    robot->loop(delta_time);
    
    std::this_thread::sleep_for(std::chrono::milliseconds(ms_per_tick));

    if (!offline)
        client.updateStateInServer(robot->get_update_msg());
}

void onSIGTERM(__attribute__((unused)) const int signum)
{
    robot->stop();
}

int main(int argc, char **argv)
{
    signal(SIGTERM, onSIGTERM);
    std::remove("log");
    logger.open("log");

    bool offline = false;

    robot = new RobotCatcher();

    if (argc == 1 && std::string(argv[0]).compare("--help") == 0){
        std::cout << "Basic usage: " << argv[0] << " [<ip@> | --ofline] ";
        return 0;
    }

    // parse argv
    ParsedArgs args;
    args["server"] = std::string("127.0.0.1");
    args["port"] = 4000;

    if (argc > 1)
    {
        if (std::string(argv[1]) ==  "--offline"){
            offline = true;
            goto endif;
        }

        if (std::string(argv[1]) == "--stop"){
            robot->stop();
            return 0;
        }

        // Else it's an ip
        std::string str = argv[1];
        auto sep = str.find(":");
        if (sep == str.npos){
            args["server"] = str;
            
            std::cout << "server: " << str << std::endl;
            goto endif;
        }

        std::string ip = str.substr(0, sep);
        std::string port = str.substr(sep + 1, str.length() - sep - 1);
        
        args["server"] = ip;
        args["port"] = std::stoi(port);

        std::cout << "server: " << std::any_cast<std::string>(args["server"]) << std::endl;
        std::cout << "port: " << std::any_cast<int>(args["port"]) << std::endl;

    } endif: 

    if (argc > 2){
        auto arg = std::string(argv[2]);
        if (arg == "defender")
            robot = new RobotDefender();
        if (arg == "catcher")
            robot = new RobotCatcher();
    }

    if (robot == nullptr) 
        robot = new RobotCatcher();

    // ArgumentParser parser;
    // parser.add_argument<std::string>('s', "server", std::string("127.0.0.1"),
    //                                  "store", true, "");
    // parser.add_argument<int>('p', "port", 23939, "store", true, "");
    // ParsedArgs args = parser.parse_args(argc, argv);


    if (offline) {
        while (!button::back.pressed())
        {
            loop();
        } 
        return 0;
    }

    client.set_message_callbacks(robot->get_actions_map());

    while (true)
    {
        try
        {
            client.start(args, RobotType::Catcher);
            while (!button::back.pressed())
            {
                loop();
            }

            return 0;
        }
        catch (networking::DisconnectedException e)
        {
            std::cout << "Plantage du serveur et/ou de la connexion" << std::endl;

            client.stop();

            // Retry every 3 seconds
            std::this_thread::sleep_for(std::chrono::milliseconds(3 * 1000));
        }
    }

    robot->stop();
}
