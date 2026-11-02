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
	Registerspace homeSteps;                     // Local variable to store the home position of the microbot in motor steps


	int spe = 235;				// Motor speed; should not be higher than 240

	home = {0, 0, 90, 0, 0, 0, 0};
	 //robot.ForwardKinematicsMoveTo(spe, home);

	// Stores the bin locations in the binArray vector for later use
	robot.BinLocations(filePath, binArray);

	// Convert the home position from joint angles to motor steps
	robot.AnglesToSteps(home, current); // Home in motor steps = {-1768, -1039, -384} for shoulder, elbow, and wrist respectively
	homeSteps = current;                // Store the home position in motor steps for later use

	robot.ManifoldTraversal(spe, binArray, current);

	int r = 1;
	printf("Enter 1 to go home: \n t =  ");fflush(stdout);
	scanf("%d", &r);
	// Tell the microbot to return to its home position
	// Temporary code to return to home position
	Registerspace delta = {0};
	delta.r[2] = homeSteps.r[2]-current.r[2];
	delta.r[3] = homeSteps.r[3]-current.r[3];
	delta.r[4] = homeSteps.r[4]-current.r[4];
	delta.r[5] = delta.r[4];
	delta.r[6] = delta.r[3];

	printf("%d \n %d \n %d \n", current.r[2], current.r[3], current.r[4]);

	robot.SendStep(spe, delta);
	fflush(stdout);
}
