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

constexpr double shoulder_min = -18;
constexpr double shoulder_max = 135;
constexpr double elbow_min = -150.0;
constexpr double elbow_max = 65.0;
constexpr double wrist_min = -65.0;
constexpr double wrist_max = 105.0;
constexpr double min_yaxis = -305;   // lowest the tip may go (mm); targets below it are rejected

using namespace std;

constexpr double PI = 3.14159265358979323846;

constexpr double LINK1 = 177.8;
constexpr double LINK2 = 177.8;
constexpr double LINK3 = 135.5;

// ---- The 3D-printed marker holder and the robot's base ----------------------------------------------------
// The end of the printed part is found from the angles like the wrist is.
// Measured from the end effector (tip): 94 mm back toward the wrist and 62.71 mm to the arm's right, with the
// arm pointing straight up (home). From the wrist joint that is PART_ALONG along link 3 and PART_SIDE sideways
// (positive = left of the direction link 3 points, negative = right).
constexpr double PART_ALONG = LINK3 - 94.0;
constexpr double PART_SIDE  = -62.71;
// The base is a box centred on the shoulder pivot (x and y in mm, world frame: x right, y straight ahead at home)
constexpr double BASE_HALF_X    = 43.0;
constexpr double BASE_HALF_Y    = 42.0;   // bottom of the base
constexpr double BASE_TOP_Y     = 42.0;   // top of the base
constexpr double BASE_CLEARANCE = 3.0;    // extra gap to keep between the end of the part and the base

// True if the end of the printed part would be inside the base box (plus clearance) for these joint angles (degrees)
// The base has a wall under it (measured on the robot, safety factors included). The part cannot go left of x = KEEPOUT_X_LOW
// while it is below y = KEEPOUT_SPLIT_Y, or left of x = KEEPOUT_X_HIGH between KEEPOUT_SPLIT_Y and the wall's top, KEEPOUT_Y.
constexpr double KEEPOUT_X_LOW    = 63.0;
constexpr double KEEPOUT_X_HIGH   = 58.0;
constexpr double KEEPOUT_SPLIT_Y  = -170.0;
constexpr double KEEPOUT_Y        = 63.0;   // measured about 30; raised in steps to 63 because the part's measured point is the middle of its end
inline bool PartHitsBase(double shoulderDeg, double elbowDeg, double wristDeg) {
    const double toRad = PI / 180.0;
    double a = shoulderDeg * toRad, b = (shoulderDeg + elbowDeg) * toRad, c = (shoulderDeg + elbowDeg + wristDeg) * toRad;
    // the wrist, and the end of the printed part
    double wx = LINK1 * cos(a) + LINK2 * cos(b), wy = LINK1 * sin(a) + LINK2 * sin(b);
    double x = wx + PART_ALONG * cos(c) - PART_SIDE * sin(c);
    double y = wy + PART_ALONG * sin(c) + PART_SIDE * cos(c);
    // the part is a straight bar from the wrist to its end: test points along it, not just the end
    for (int i = 0; i <= 20; ++i) {
        double t = i / 20.0, px = wx + t * (x - wx), py = wy + t * (y - wy);
        if (fabs(px) < BASE_HALF_X + BASE_CLEARANCE && py > -(BASE_HALF_Y + BASE_CLEARANCE) && py < BASE_TOP_Y + BASE_CLEARANCE) return true;
        if (py < KEEPOUT_Y && px < (py < KEEPOUT_SPLIT_Y ? KEEPOUT_X_LOW : KEEPOUT_X_HIGH) && px > -(BASE_HALF_X + BASE_CLEARANCE)) return true;
    }
    return false;
}


// ---- Where a pose sits on its self-motion manifold --------------------------------------------------------
// With the tip fixed at radius r the hand can still point in any direction. Measure the hand direction from the direction of
// the tip (hand = elbow + wrist - alpha, alpha being the tip's direction as seen from link 1).
// Sorting a manifold's entries by t puts them in order along it.
struct ManifoldSpot { int which; double t; };
inline ManifoldSpot ManifoldPosition(double elbowDeg, double wristDeg, double alphaDeg, double r) {
    const double d2r = PI / 180.0;
    double hand = fmod(elbowDeg + wristDeg - alphaDeg, 360.0);
    if (hand > 180.0) hand -= 360.0;
    if (hand <= -180.0) hand += 360.0;
    ManifoldSpot s;
    if (r <= LINK1 + LINK2 - LINK3) {
        s.which = elbowDeg > 0 ? 1 : 0;
        s.t = hand < 0 ? hand + 360.0 : hand;
    } else {
        double kappa = (r * r + LINK3 * LINK3 - (LINK1 + LINK2) * (LINK1 + LINK2)) / (2 * r * LINK3);
        double halfWindow = acos(std::min(kappa, 1.0)) / d2r;
        double a = asin(std::max(-1.0, std::min(1.0, hand / halfWindow))) / d2r;
        s.which = 0;
        s.t = elbowDeg >= 0 ? a : 180.0 - a;
        if (s.t < 0) s.t += 360.0;
    }
    return s;
}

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
    int    isLoop;             // 1 if this manifold is a complete closed loop, 0 if it is an open string

    int motorSteps[3];         // Motor steps for shoulder, elbow, and wrist
};

// Structure to hold the bin number and the starting and ending indices of the bin
// For use in the BinLocations function
struct Bins {
	streamoff starting_offset;  // Byte offset of the first entry
	streamoff ending_offset;    // Byte offset immediately after the last entry
};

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
    void ForwardKinematicsMoveToHelper(int speed, Jointspace &current, Jointspace &next, Registerspace &delta);
    void RedundantSolutions(const KinematicTable& table, double targetR, std::vector<KinematicEntry>& solutions);
    bool loadKinematicTable(const std::string& filename, std::vector<KinematicEntry>& table);
    void BinLocations(string filename, vector<Bins>& binArray);
    void ShoulderKinematics(double x, double y, vector<Bins>& binArray, map<int, vector<KinematicEntry>>& manifolds);
    void CollectEntriesFromBin(string filename, Bins& bin, map<int, vector<KinematicEntry>>& manifolds, double phi, double targetR);
    void ManifoldTraversal(int speed, vector<Bins>& binArray, Registerspace& current);
    void ExportManifoldCSV(string filename, double x, double y, map<int, vector<KinematicEntry>>& manifolds);
    void AnglesToSteps(Jointspace &jointAngles, Registerspace &motorSteps);
    int ChooseManifold(map<int, vector<KinematicEntry>>& manifolds);
    void NormalizeManifoldPath(vector<KinematicEntry>& manifold);
    void MapWorkspace(int speed = 200);

    // written in interface.cpp
    int SendStep(int speed, Registerspace delta);
    int SendClose(int speed, int force);
    int SendRead(Registerspace *read);
    int SendSet(int speed);
    int SendReset();
};

#endif
