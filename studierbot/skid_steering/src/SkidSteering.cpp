#include <iostream>

#include "../../skid_steering/src/SkidSteering.h"

#include <std_msgs/Float32MultiArray.h>

using namespace std;

ros::Publisher rpmPublisher;
std_msgs::Float32MultiArray msg;

ros::Publisher modelPublisher;
std_msgs::Float32MultiArray modelMsg;

SkidSteering::SkidSteering(ChassisParams &chassisParams, MotorParams &motorParams, SocketCAN &can)
{
  _mc[0]                = new MotorControllerCAN(&can, 0, motorParams, true);
  _mc[1]                = new MotorControllerCAN(&can, 1, motorParams, true);
  _mc[2]                = new MotorControllerCAN(&can, 2, motorParams, true);
  _mc[3]                = new MotorControllerCAN(&can, 3, motorParams, true);
  _chassisParams        = chassisParams;
  _track                = _chassisParams.track;
  _pinionCircumference  = _chassisParams.wheelDiameter * M_PI;
  _vMax                 = motorParams.rpmMax * _pinionCircumference / 60.f;

  _joySub = _nh.subscribe<sensor_msgs::Joy>("/cjt/joy",        10, &SkidSteering::joyCallback,      this);
  _velSub = _nh.subscribe<geometry_msgs::Twist>("vel/teleop", 10, &SkidSteering::velocityCallback, this);
  
  rpmPublisher = _nh.advertise<std_msgs::Float32MultiArray>("cjtrobotics_gui_skidSteering_Publisher", 1); 
  modelPublisher = _nh.advertise<std_msgs::Float32MultiArray>("skid_rpm_real", 1);

  _vl          = 0.f;
  _vr          = 0.f;
  _fireButton  = 0;
  _cooliehatLR = 0.f;

  _status = false;
  _statusPrinted = false;

  _addon = new AddonShieldCAN(&can);
  float servoFrequency = 330.f;
  _addon->setPWMFrequency(2, (int)servoFrequency);
  float uCenter = 1500.f;
  int centerPoint = (int)(uCenter / ((1.f / servoFrequency) * 1000000.f) * 100.f);
  cout << "centerPoint: " << centerPoint << endl;
  _addon->enable(2);
  _addon->enable(3);
  _addon->setPulseWidth(2, centerPoint);
  _addon->setPulseWidth(3, 30);
}

SkidSteering::~SkidSteering()
{
  delete _mc[0];
  delete _mc[1];
  delete _mc[2];
  delete _mc[3];

    // _addon->disable(2);
    // _addon->disable(3);
  delete _addon;
}

void SkidSteering::run()
{
  ros::Rate rate(25);
  _lastCmd = ros::Time::now();
  unsigned int cnt = 0;
  bool run = true;

  float uSetpointLowPass = 1500.f;
  while(run)
  {
    ros::spinOnce();

    float rpm_real_0[2] = {0,0};  //index=0 -> cl; index=1 -> fl
    float rpm_real_1[2] = {0,0};  //index=0 -> rl; index=1 -> cr
    float rpm_real_2[2] = {0,0};  //index=0 -> rr; index=1 -> fr
    float rpm_real_3[2] = {0,0};

    _mc[0]->getWheelResponse(rpm_real_0);
    _mc[1]->getWheelResponse(rpm_real_1);
    _mc[2]->getWheelResponse(rpm_real_2);
    _mc[3]->getWheelResponse(rpm_real_3);
    
    ros::Duration dt = ros::Time::now() - _lastCmd;
    bool lag = (dt.toSec()>1);

    if(lag)
    {
      // ROS_WARN_STREAM("Lag detected ... deactivate motor control");
      std::cout<<"\033[1;33mLag detected ... deactivate motor control\033[0m"<<std::endl;
      _status = false;
      _statusPrinted = false;
    }
    else if(!_status)
    {
      if(!_statusPrinted) {
        std::cout<<"\033[1;32mLag detected ... press button 12 to active motor control\033[0m"<<std::endl;
        _statusPrinted = true;
      }
    }
    else
    {
      float rpmLeft  = _chassisParams.direction * trackspeedToRPM(_vl);
      float rpmRight = _chassisParams.direction * trackspeedToRPM(_vr);

      std::cout<<"rpmRight: "<<rpmRight<<"; rpmLeft: "<<rpmLeft<<std::endl;
      // cout << _vl << " " << _vr << " " << _vMax << " " << rpmLeft << " " << rpmRight << endl;

      // float rpm[8] = {10, 10, 10, 10, 10, 10, 10, 10};
      float rpm[8] = {0};
      int fl = _chassisParams.frontLeft.id*2   + _chassisParams.frontLeft.channel;
      int fr = _chassisParams.frontRight.id*2  + _chassisParams.frontRight.channel;
      int cfl = _chassisParams.centerFrontLeft.id*2  + _chassisParams.centerFrontLeft.channel;
      int cfr = _chassisParams.centerFrontRight.id*2 + _chassisParams.centerFrontRight.channel;
      int crl = _chassisParams.centerRearLeft.id*2 + _chassisParams.centerRearLeft.channel;
      int crr = _chassisParams.centerRearRight.id*2 + _chassisParams.centerRearRight.channel;
      int rl = _chassisParams.rearLeft.id*2    + _chassisParams.rearLeft.channel;
      int rr = _chassisParams.rearRight.id*2   + _chassisParams.rearRight.channel;

      if(fl>=0 && fl<8) rpm[fl] = rpmLeft;
      if(fr>=0 && fr<8) rpm[fr] = rpmRight;
      if(cfl>=0 && cfl<8) rpm[cfl] = rpmLeft;
      if(cfr>=0 && cfr<8) rpm[cfr] = rpmRight;
      if(crl>=0 && crl<8) rpm[crl] = rpmLeft;
      if(crr>=0 && crr<8) rpm[crr] = rpmRight;
      if(rl>=0 && rl<8) rpm[rl] = rpmLeft;
      if(rr>=0 && rr<8) rpm[rr] = rpmRight;

      // if(fl>=0 && fl<6) rpm[fl] = 0;
      // if(fr>=0 && fr<6) rpm[fr] = 0;
      // if(cl>=0 && cl<6) rpm[cl] = rpmLeft;
      // if(cr>=0 && cr<6) rpm[cr] = 0;
      // if(rl>=0 && rl<6) rpm[rl] = 0;
      // if(rr>=0 && rr<6) rpm[rr] = 0;

      for(int i=0; i<=3; i++)
      {
        if(!_mc[i]->setRPM(&(rpm[2*i])))
        {
          std::cout << "# Failed to set RPM values for CAN ID" << _mc[i]->getCanId() << std::endl;
        }
      }

      if(cnt++>=25)
      {
        _mc[0]->broadcastExternalSync();
        cnt=0;
      }

      // if(_fireButton)
      //   _addon->setPulseWidth(3, 100);
      // else
      //   _addon->setPulseWidth(3, 30);

      // float servoFrequency = 330.f;
      // float uSetpoint = 1500.f + (_cooliehatLR) * 500.f;
      // uSetpointLowPass = 0.9f * uSetpointLowPass + 0.1f * uSetpoint;
      // int pulseWidth = (int)(uSetpointLowPass / ((1.f / servoFrequency) * 1000000.f) * 100.f);
      // _addon->setPulseWidth(2, pulseWidth);

      msg.data = {_addon->getVoltage()/*, rpm[fl], rpm[fr], rpm[cl], rpm[cr], rpm[rl], rpm[rr]*/};
      // msg.data = {_addon->getVoltage(), rpm_real_1[1], rpm_real_1[0] * -1,rpm_real_3[1],rpm_real_2[1] * -1, rpm_real_2[0], rpm_real_3[0] * -1, rpm_real_4[0], rpm_real_4[1]};
      modelMsg.data = {rpm_real_0[1] * -1, rpm_real_1[1] * -1, rpm_real_1[0] * -1, rpm_real_0[0] * -1, rpm_real_3[1], rpm_real_2[1], rpm_real_2[0], rpm_real_3[0]};
      //msg muss noch angepasst werden
      rpmPublisher.publish(msg);
      modelPublisher.publish(modelMsg);

    }
    run = ros::ok();// && !lag;

    rate.sleep();
  }

  _mc[0]->stop();
  _mc[1]->stop();
  _mc[2]->stop();
  _mc[3]->stop();
}

void SkidSteering::normalizeVelocity(float &vl, float &vr)
{
  float trackMax = abs(vl);
  if(abs(vr)>trackMax) trackMax=abs(vr);

  float scale = 1.f;
  if(trackMax>_vMax) scale = _vMax/trackMax;

  vl = scale * vl;
  vr = scale * vr;
}

void SkidSteering::joyCallback(const sensor_msgs::Joy::ConstPtr& joy)
{
  // Assignment of joystick axes to motor commands
  float linear  = joy->axes[1];
  float angular = joy->axes[0]*joy->axes[0]*joy->axes[0];
  float speed   = (joy->axes[3]+1.f)/2.f;

  _vl = _vMax * speed * (-linear+angular);
  _vr = _vMax * speed * (linear+angular);

  normalizeVelocity(_vl, _vr);
  _fireButton  = joy->buttons[0];
  _cooliehatLR = (float)joy->axes[4];

  if(joy->buttons[11] == 1){
    for(int i=0; i<=3; i++)
      _mc[i]->enable();
    _status = true;
  }
    

  _lastCmd = ros::Time::now();
}

void SkidSteering::velocityCallback(const geometry_msgs::Twist::ConstPtr& cmd)
{
  twistToTrackspeed(&_vl, &_vr, cmd->linear.x, cmd->angular.z);

  normalizeVelocity(_vl, _vr);

  _lastCmd = ros::Time::now();
}

void SkidSteering::twistToTrackspeed(float *vl, float *vr, float v, float omega) const
{
  *vr = -1.f * (v + omega * _track);
  *vl =         v - omega * _track;
}

void SkidSteering::trackspeedToTwist(float vl, float vr, float *v, float *omega) const
{
  *v     = (vl + vr) / 2.f;
  *omega = (vr - vl) * _track;
}

float SkidSteering::trackspeedToRPM(float v) const
{
  return (v / _pinionCircumference * 60.f);
}
