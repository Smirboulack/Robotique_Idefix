#include <iostream>
#include <iterator>
#include <map>

#include <opencv2/opencv.hpp>

#include <networking/TCPServer.h>
#include <networking/Buffer.h>
#include <networking/TCPServer.h>
#include <networking/TCPAbstraction.h>

#include <Buffer.cpp>
#include <TCPServer.cpp>
#include <TCPAbstraction.cpp>


#include "ArgumentParser.h"
#include "PackImage.h"

class Server : private networking::TCPServerAbstraction
{
public:
    Server() : networking::TCPServerAbstraction(2048) {
        size.push_back(480);
        size.push_back(640);
        size.push_back(3);
        _frame = cv::Mat(480,640,CV_8UC3);
        encoding::Bytearray ba = encoding::Packer::pack(size);
        sizeBuffer = networking::Buffer(ba);
    }
    bool clientIsConnecting(networking::ClientData datas) {
        auto [sock, info, cnx] = datas;
        sendTo(sock,sizeBuffer);
        return true;
    }
    void messageReceived(networking::ClientData datas,networking::Buffer buffer) {
        auto [sock, info, cnx] = datas;
    }
    void start(ParsedArgs args)
    {
        std::string interface(std::any_cast<std::string>(args["interface"]));
        int port = std::any_cast<int>(args["port"]);
        initialize(interface,port);
        passiveReceive([this](networking::ClientData d,networking::Buffer b){this->messageReceived(d,b);});
        listenToClients([this](networking::ClientData d)->bool{return this->clientIsConnecting(d);});
    }
    void stop()
    {
        finalize();
    }
    void sendAll(networking::Buffer b) {
        if (clients()==0) return;
        broadcast(b);
    }
    cv::Mat _frame;
    encoding::List size;
    networking::Buffer sizeBuffer;
};


