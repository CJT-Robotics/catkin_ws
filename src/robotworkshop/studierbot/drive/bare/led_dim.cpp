#include "AddonShieldCAN.h"
#include <unistd.h>
#include <iostream>
#include <cmath>

int main(int argc, char* argv[]) {
    SocketCAN can(std::string("slcan0"));
    can.startListener();

    AddonShieldCAN shield(&can);

    // pin 2

    //pw in %

    int pin = 2;
    float servoFrequency = 50;
    shield.setPWMFrequency(pin, (int)servoFrequency);
    shield.enable12V();

    shield.enable(pin);

    for (int i = 0; i < 100;){
        shield.setPulseWidth(pin, i);

        if(shield.waitForSync(100))
    {
      i++;
      std::cout << "Pulse-width: " << i << ", Voltage: " << shield.getVoltage() << " V" << std::endl;
      usleep(100000);
    }
    }
    
    can.stopListener();

}