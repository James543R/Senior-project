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

	j = {0, 0, 90, 0, 0, 0, 0};
	 //robot.ForwardKinematicsMoveTo(spe, j);

	// Stores the bin locations in the binArray vector for later use
	robot.BinLocations(filePath, binArray);

	// Home position of the microbot in motor steps for shoulder, elbow, and wrist respectively
	int currentSteps[3] = {-1768, -1040, -384};
	int home[3] = {-1768, -1040, -384};

	robot.ManifoldTraversel(spe, binArray, currentSteps);

	int r = 1;
	printf("Enter 1 to go home: \n t =  ");fflush(stdout);
	scanf("%d", &r);
	// Tell the microbot to return to its home position
	Registerspace delta = {0};
	delta.r[2] = home[0]-currentSteps[0];
	delta.r[3] = home[1]-currentSteps[1];
	delta.r[4] = home[2]-currentSteps[2];
	delta.r[5] = delta.r[4];
	robot.SendStep(spe, delta);
	fflush(stdout);
}
