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
	Jointspace j;				                 // Local variable for kinematic calculations
	vector<KinematicEntry> matchingEntries;      // Container for matching kinematic entries
	vector<Bins> binArray(NUM_BINS);             // Container for bin locations


	int spe = 235;				// Motor speed; should not be higher than 240

	robot.ForwardKinematicsMoveTo(spe, j);

	// Stores the bin locations in the binArray vector for later use
	robot.BinLocations(filePath, binArray);

	// Home position of the microbot in motor steps for shoulder, elbow, and wrist respectively
	int currentSteps[3] = {0, 0, 0};

	robot.ManifoldTraversel(spe, binArray, currentSteps);

	int home = 1;
	printf("Enter 1 to go home: \n t =  ");fflush(stdout);
	scanf("%d", &home);
	// Tell the microbot to return to its home position
	Registerspace delta = {0};
	delta.r[2] = -currentSteps[0];
	delta.r[3] = -currentSteps[1];
	delta.r[4] = -currentSteps[2];
	delta.r[5] = delta.r[4];
	robot.SendStep(spe, delta);
	fflush(stdout);
    printf("Program successfully exited");
}
