#include "client.cpp"
#include "../recon/src/app.hpp"

int main(int argc,char** argv)
{
    Client client;
    try
    {
        recon::app::ReconViewer app(true);
        app.Control();
        ArgumentParser parser;
        parser.add_argument<std::string>('s',"server",std::string("192.168.1.134"),"store",true,"");
        parser.add_argument<int>('p',"port",2120,"store",true,"");
        ParsedArgs args = parser.parse_args(argc,argv);
        client.start(args);
        cv::namedWindow("received frame");
        while (client.alive())
        {
            if (!client._frame.empty()) {
                app.Process(client._frame);
                cv::imshow("received frame",client._frame);
            }
            int key = cv::waitKey(1) & 0x0FF;
            if (key == 'x') break;
        }
        client.stop ();
    }
    catch (networking::DisconnectedException e)
    {
        std::cout << "Plantage du serveur et/ou de la connexion" << std::endl;
        client.stop ();
    }
}