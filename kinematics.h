#ifndef KINEMATICS_H
#define KINEMATICS_H
/*
	EGN 402 - Capstone Project.
	Header file containing definitions of the Microbot class.
	This class contains data members and functions dealing
	with the Microbot.
*/
#include <cmath>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <vector>
// The serial implementation is included by the source file that uses it.
// Keep this header independent from the serial library's include path.
class CSerial;
#define BASE_STEPS 7072
#define SHOULDER_STEPS 7072
#define ELBOW_STEPS 4158
#define RIGHT_STEPS 1536
#define LEFT_STEPS 1536
#define GRIPPER_STEPS 13.2
constexpr double PI = 3.14159265358979323846;
// Public Data Structures
	struct KinematicEntry {
		double r;        // Radius (mm)
		double elbowDeg; // Elbow angle (degrees)
		double wristDeg; // Wrist angle (degrees)
	};

	using KinematicTable = std::vector<KinematicEntry>;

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
class Microbot
{
private:
	CSerial* port;
public:
// Constructor
	Microbot();
// Public Member Functions
	// to be written in kinematics.cpp
	void LookupKinematics(double x, double y, const KinematicTable& table, Jointspace &j);
	int InverseKinematics(Taskspace t, Jointspace &j);
	int ForwardKinematics(Jointspace j, Taskspace &t);
	int MoveTo(Taskspace &t, Taskspace &c, const KinematicTable& table);
	int GoHome(Taskspace &t, const KinematicTable& table);
	void ForwardKinematicsMove(int speed, Jointspace &current);
	
	// written in interface.cpp
	int SendStep(int speed, Registerspace delta);
	int SendClose(int speed, int force);
	int SendRead(Registerspace *read);
	int SendSet(int speed);
    int SendReset();
};
#endif
