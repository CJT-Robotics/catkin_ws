#include "AddonShieldCAN.h"
#include <unistd.h>
#include <iostream>
#include <cmath>

using namespace std;

int main(int argc, char* argv[])
{
    SocketCAN can(std::string("slcan0"));
    can.startListener();

    AddonShieldCAN shield(&can);


    usleep(1000000);

    shield.enable(0);
    shield.enable(1);
    shield.enable(2);
    shield.enable(3);   
    usleep(100000);

    shield.enable12V();
	
}
