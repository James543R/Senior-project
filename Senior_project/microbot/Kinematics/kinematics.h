#ifndef KINEMATICS_H
#define KINEMATICS_H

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
// so one number is used for both
#define WRIST_STEPS 1536
#define GRIPPER_STEPS 13.2
#define BIN_RESOLUTION 0.5  // Resolution for bin locations in millimeters
#define MIN_RADIUS 83       // Minimum radius for the kinematic table in millimeters
#define MAX_RADIUS 491.1    // Maximum radius for the kinematic table in millimeters
#define NUM_BINS ceil((MAX_RADIUS - MIN_RADIUS) / BIN_RESOLUTION)  // Number of bins for the bin locations

#define SHOULDER_HOME_DEG 70.0
#define ELBOW_HOME_DEG 0.0
#define WRIST_HOME_DEG 0.0

constexpr double shoulder_min = -18;
constexpr double shoulder_max = 135;
constexpr double elbow_min = -150.0;
constexpr double elbow_max = 65.0;
constexpr double wrist_min = -68.0;
constexpr double wrist_max = 108.0;

using namespace std;

constexpr double PI = 3.14159265358979323846;

constexpr double LINK1 = 177.8;
constexpr double LINK2 = 177.8;
constexpr double LINK3 = 135.5;

// The 3D printed part is 94 mm back from the tip or link 3's end.
constexpr double PART_ALONG = LINK3 - 94.0;
// The 3D printed part is 62.71 mm to the right of the tip or link 3's end.
constexpr double PART_SIDE  = -62.71;
// The base is a box centered on the shoulder pivot
constexpr double BASE_HALF_X    = 43.0;
constexpr double BASE_HALF_Y    = 42.0;   // bottom of the base box, below the pivot
constexpr double BASE_TOP_Y     = 42.0;   // top of the base box, above the pivot
constexpr double BASE_CLEARANCE = 6.0;    // extra gap to keep between the end of the part and the base
// The end of the printed part is a flat face, and the point measured for it is the middle of that face. PART_END_HALF is half the
// length of the face (mm), measured along the hand. With the hand turned away from straight down, the corners of the face reach
// PART_END_HALF * |cos(hand direction)| closer to the wall and hang PART_END_HALF * |sin(hand direction)| below the measured point.
// (From KEEPOUT_Y below: measured about 30, raised to 63, so about 33.) MEASURE THIS ON THE PART.
constexpr double PART_END_HALF  = 33.0;

// The robot is tilted: its x axis points TILT_DEG above the horizontal, so the arm at home (shoulder 70) points straight up in the room.
// The base moves with the robot, but the stand under it does not, so the stand is checked in the room's frame (the robot's frame turned up by TILT_DEG).
constexpr double TILT_DEG = 20.0;

// True if the end of the printed part would be inside the base box (plus clearance) for these joint angles (degrees)
//
// Two things are in the way, and they do not move together:
//  * the robot's base. It is tilted with the robot, so in the robot's frame its right face is a straight vertical line, BASE_FACE_X to the
//    right of the shoulder. (In the room that face leans: it is at x = 40 mm where y = 0 and 103 mm at its lowest part, y = -173 mm.)
//  * the stand under the base. It does not tilt, so it is checked in the room's frame (the robot's frame turned up by TILT_DEG).
//
// The part cannot go left of x = KEEPOUT_X_LOW (robot frame) while it is in the lowest part of the base (below y = KEEPOUT_SPLIT_Y),
// or left of x = KEEPOUT_X_HIGH between KEEPOUT_SPLIT_Y and the top of the base, KEEPOUT_Y.
constexpr double BASE_FACE_X      = 37.6;
constexpr double BASE_BOTTOM_Y    = -198.0;
constexpr double KEEPOUT_X_HIGH   = BASE_FACE_X;
constexpr double KEEPOUT_X_LOW    = KEEPOUT_X_HIGH + 5.0;
constexpr double KEEPOUT_SPLIT_Y  = -170.0;
constexpr double KEEPOUT_Y        = 63.0;   // measured about 30; raised in steps to 63 because the part's measured point is the middle of its end

constexpr double KEEPOUT_FOOT_X   = 110.0;
constexpr double KEEPOUT_FOOT_Y   = -195.0;
// margin: extra mm to keep clear of the base and the stand (0 = just the safety factors already included)
inline bool PartHitsBase(double shoulderDeg, double elbowDeg, double wristDeg, double margin = 0.0) {
    const double toRad = PI / 180.0;
    double a = shoulderDeg * toRad, b = (shoulderDeg + elbowDeg) * toRad, c = (shoulderDeg + elbowDeg + wristDeg) * toRad;
    // the wrist, and the end of the printed part (in the robot's frame)
    double wx = LINK1 * cos(a) + LINK2 * cos(b), wy = LINK1 * sin(a) + LINK2 * sin(b);
    double x = wx + PART_ALONG * cos(c) - PART_SIDE * sin(c);
    double y = wy + PART_ALONG * sin(c) + PART_SIDE * cos(c);
    const double cosT = cos(TILT_DEG * toRad), sinT = sin(TILT_DEG * toRad);
    // how far the corners of the flat end reach toward the base (in the robot's frame) and toward the stand (in the room's frame, where the hand
    // points TILT_DEG higher), and how far they hang below the measured point in the room
    const double leadBase  = PART_END_HALF * fabs(cos(c));
    const double leadStand = PART_END_HALF * fabs(cos(c + TILT_DEG * toRad));
    const double dropStand = PART_END_HALF * fabs(sin(c + TILT_DEG * toRad));
    for (int i = 0; i <= 20; ++i) {
        double t = i / 20.0, px = wx + t * (x - wx), py = wy + t * (y - wy);
        // the same point in the room's frame
        double rx = px * cosT - py * sinT, ry = px * sinT + py * cosT;
        if (fabs(px) < BASE_HALF_X + BASE_CLEARANCE + margin && py > -(BASE_HALF_Y + BASE_CLEARANCE + margin) && py < BASE_TOP_Y + BASE_CLEARANCE + margin) return true;
        // the base's face, from its lowest part up to the top
        if (py > BASE_BOTTOM_Y - margin && py < KEEPOUT_Y + margin && px - leadBase < (py < KEEPOUT_SPLIT_Y ? KEEPOUT_X_LOW : KEEPOUT_X_HIGH) + margin && px > -(BASE_HALF_X + BASE_CLEARANCE + margin)) return true;
        // the stand under the base
        if (ry - dropStand < KEEPOUT_FOOT_Y + margin && rx - leadStand < KEEPOUT_FOOT_X + margin && rx > -(BASE_HALF_X + BASE_CLEARANCE + margin)) return true;
    }
    return false;
}


// Allows the manifold to be sorted
struct ManifoldSpot { int branch; double t; };
inline ManifoldSpot ManifoldPosition(double elbowDeg, double wristDeg, double alphaDeg) {
    double hand = fmod(elbowDeg + wristDeg - alphaDeg, 360.0);       // hand direction from the tip direction, -180 to 180
    if (hand > 180.0) {
        hand -= 360.0;
    }
    if (hand <= -180.0) {
        hand += 360.0;
    }
    ManifoldSpot s;
    s.branch = elbowDeg >= 0 ? 0 : 1;
    s.t = s.branch == 0 ? hand : -hand;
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
    void ExportFullLoopCSV(string filename, double x, double y);
    void AnglesToSteps(Jointspace &jointAngles, Registerspace &motorSteps);
    int ChooseManifold(map<int, vector<KinematicEntry>>& manifolds);
    void MapWorkspace(int speed);

    // written in interface.cpp
    int SendStep(int speed, Registerspace delta);
    int SendClose(int speed, int force);
    int SendRead(Registerspace *read);
    int SendSet(int speed);
    int SendReset();
};

#endif
