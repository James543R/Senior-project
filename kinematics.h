#ifndef KINEMATICS_H
#define KINEMATICS_H
/*
    ELE 317/517 - Introduction to Robotics.
    Header file containing definitions of the Microbot class.
    This class contains data members and functions dealing
    with the Microbot.
    Last revision date : 2-4-99 by Jamie Stultz
    Last revision date : 10-11-2018 by Scott Harding: Replaced all Pointer function parms with type Reference
        so function args do not need to be passed using address-of "&" operator, e.g., InverseKinematics(t,&j) becomes
        InverseKinematics(t,j).
    Last revision date : 6-18-2019 by Scott Harding: simplify the headers for exclusive use by EGN 317
*/
#include <cmath>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <iostream>
#include <vector>
#include <algorithm>
#if __has_include("Serial.h")
#include "Serial.h"
#elif __has_include(<Serial.h>)
#include <Serial.h>
#else
// Allow IntelliSense to parse this header when the hardware serial library
// is not available in the current include path.
class CSerial {};
#endif

#define BASE_STEPS 7072
#define SHOULDER_STEPS 7072
#define ELBOW_STEPS 4158
#define RIGHT_STEPS 1536
#define LEFT_STEPS 1536
#define GRIPPER_STEPS 13.2

constexpr double PI = 3.14159265358979323846;

// Public Data Structures
struct Taskspace
{
    double x,y,z,p,r,g;
};
struct Jointspace
{
    double t[7];
};
struct Registerspace
{
    int r[9];
};

struct KinematicEntry {
    double r;        // Radius (mm)
    double elbowDeg; // Elbow angle (degrees)
    double wristDeg; // Wrist angle (degrees)
};

using KinematicTable = std::vector<KinematicEntry>;

class Microbot
{
private:
    CSerial port;
public:
// Constructor
    Microbot();

// Public Member Functions
    // to be written in kinematics.cpp
    void LookupKinematics(double x, double y, const KinematicTable& table, Jointspace &j);
    int InverseKinematics(Taskspace t, Jointspace &j);
    int ForwardKinematics(Jointspace j, Taskspace &t);
    void MoveTo(double x, double y, const KinematicTable& table);
    int GoHome(Taskspace &t, const KinematicTable& table);
    void ForwardKinematicsMove(int speed, Jointspace &current);
    void RedundantSolutions(const KinematicTable& table, double targetR, std::vector<KinematicEntry>& solutions);
    
    // written in interface.cpp
    int SendStep(int speed, Registerspace delta);
    int SendClose(int speed, int force);
    int SendRead(Registerspace *read);
    int SendSet(int speed);
    int SendReset();
};

#endif
