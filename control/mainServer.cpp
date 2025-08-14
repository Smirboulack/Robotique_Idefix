#include <iostream>

#include "server.cpp"


int main(int argc, char** argv)
{
    ArgumentParser parser;
    parser.add_argument<std::string>('i',"interface",std::string(""),"store",true,"");
    parser.add_argument<int>('p',"port",12345,"store",true,"");
    ParsedArgs args = parser.parse_args(argc,argv);
    long long int i = 0;
    cv::RNG rng(12345);
    Server server;
    std::cout << "pre start" << std::endl;
    server.start(args);
    std::cout << "port start" << std::endl;
    cv::namedWindow("emitted frame");
    while(true)
    {
        if (!server._frame.empty())
        {
            cv::imshow("emitted frame",server._frame);
            if (i%500==0)
            {
                server._frame = cv::Scalar(rng.uniform(0,255), rng.uniform(0,255), rng.uniform(0,255));
                networking::Buffer frameBuffer(encoding::Packer::pack(server._frame));
                server.sendAll(frameBuffer);
            }
        }
        int key = cv::waitKey(1) & 0x0FF;
        if (key == 'x') break;
        i++;
    }
    server.stop();
    return 0;
}