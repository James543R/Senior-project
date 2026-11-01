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
#include <map>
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
// The number of steps for the right and left wrist motors are the same,
// so we can use a single constant for both
#define WRIST_STEPS 1536
#define GRIPPER_STEPS 13.2
#define BIN_RESOLUTION 0.5  // Resolution for bin locations in millimeters
#define MIN_RADIUS 88       // Minimum radius for the kinematic table in millimeters
#define MAX_RADIUS 491.1    // Maximum radius for the kinematic table in millimeters
#define NUM_BINS ceil((MAX_RADIUS - MIN_RADIUS) / BIN_RESOLUTION)  // Number of bins for the bin locations

using namespace std;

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

// Kinematic table entry structure
struct KinematicEntry {
    double r;                  // Radius (mm)
    double elbowDeg;           // Elbow angle (degrees)
    double wristDeg;           // Wrist angle (degrees)
    double alpha;              // Alpha angle (degrees)
    double shoulderDeg;        // Shoulder angle (degrees)

    int motorSteps[3];         // Motor steps for shoulder, elbow, and wrist
};

// Structure to hold the bin number and the starting and ending indices of the bin
// For use in the BinLocations function
struct Bins {
	streamoff starting_offset;  // Byte offset of the first entry
	streamoff ending_offset;    // Byte offset immediately after the last entry
};

// Returns the joint distance of two given rows of kinematic data
double JointDistance(const KinematicEntry& a, const KinematicEntry& b){
    double elbowDist = a.elbowDeg - b.elbowDeg;
    double wristDist = a.wristDeg - b.wristDeg;
    double shoulderDist = a.shoulderDeg - b.shoulderDeg;
    return sqrt(elbowDist * elbowDist + wristDist * wristDist + shoulderDist * shoulderDist);
}

using KinematicTable = vector<KinematicEntry>;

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
    void ForwardKinematicsMoveTo(int speed, Jointspace &current);
    void ForwardKinematicsMoveToHelper(int speed, Jointspace &current, Jointspace &next, Registerspace &delta, int &repeat);
    void RedundantSolutions(const KinematicTable& table, double targetR, std::vector<KinematicEntry>& solutions);
    bool loadKinematicTable(const std::string& filename, std::vector<KinematicEntry>& table);
    void BinLocations(string filename, vector<Bins>& binArray);
    void ShoulderKinematics(double x, double y, vector<Bins>& binArray, map<int, vector<KinematicEntry>>& manifolds);
    void CollectEntriesFromBin(string filename, Bins& bin, map<int, vector<KinematicEntry>>& manifolds, double phi);
    void ManifoldTraversal(int speed, vector<Bins>& binArray, Registerspace& current);
    void ExportManifoldCSV(string filename, double x, double y, map<int, vector<KinematicEntry>>& manifolds);
    void AnglesToSteps(Jointspace &jointAngles, Registerspace &motorSteps);
    int ChooseManifold(map<int, vector<KinematicEntry>>& manifolds);

    // written in interface.cpp
    int SendStep(int speed, Registerspace delta);
    int SendClose(int speed, int force);
    int SendRead(Registerspace *read);
    int SendSet(int speed);
    int SendReset();
};

#endif
