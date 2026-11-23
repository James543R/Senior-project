#include "kinematics.h"
#include <iostream>
#include <ostream>
#include <cstdio>
#include <vector>
#include <fstream>
#include <sstream>

using namespace std;

const string filePath = "Kinematics/kinematic_table.txt";

int main()
{
	Microbot robot;			                   	 // Local variable of the microbot class
	Jointspace home;				             // Local variable to store the home position of the microbot in joint angles
	vector<KinematicEntry> matchingEntries;      // Container for matching kinematic entries
	vector<Bins> binArray(NUM_BINS);             // Container for bin locations
	Registerspace current;                       // Local variable to store the current position of the microbot in motor steps

	int spe = 230;				// Motor speed; should not be higher than 240

	home = {0}; // Initialize home position to zero
	home.t[2] = SHOULDER_HOME_DEG;
	home.t[3] = ELBOW_HOME_DEG;
	home.t[4] = WRIST_HOME_DEG;

	/*
	// Stores the bin locations in the binArray vector for later use
	robot.BinLocations(filePath, binArray);

	// Convert the home position from joint angles to motor steps
	robot.AnglesToSteps(home, current); // Home in motor steps = {-1767, -1039, -383} for shoulder, elbow, and wrist respectively

	robot.ManifoldTraversal(spe, binArray, current);
	*/

	robot.MapWorkspaceNoFloor(spe);
}
