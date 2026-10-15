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
	Taskspace t;				                 // Local variable for kinematic calculations


	int spe = 235;				// Motor speed; should not be higher than 240
	int i = 1;
	int out = 0;

	
	KinematicTable table;

	j = {0, 0, 90, 0, 0, 0, 0}; // Home position of the robot
	t = {0, 491, 0, 0, 0, 0}; // Home position of the robot

	robot.ForwardKinematicsMoveTo(spe, j);


	/*
	robot.BinLocations(filePath, binArray);
	// Print the bin locations for debugging purposes
	for (int i = 0; i < NUM_BINS; ++i) {
		cout << "Bin " << i << ": Starting offset = " << binArray[i].starting_offset
		          << ", Ending offset = " << binArray[i].ending_offset << endl;
	}

	/*
	Bins bin174 = binArray[174];
	ifstream file(filePath, ios::binary);
	file.seekg(bin174.starting_offset);
	*/

/*
	printf("Enter desired x, y: \n Coord's =  ");fflush(stdout);
	double x = 0;
	double y = 0;
	scanf("%lf %lf", &x, &y);
	robot.ShoulderKinematics(x, y, binArray);
*/

	/*
	vector<KinematicEntry> bin0;
	ifstream file(filePath, ios::binary);

	Bins bin = binArray[0];
	file.seekg(bin.starting_offset);

	string line;
	while (file && file.tellg() < bin.ending_offset && getline(file, line)) {
		istringstream row(line);
		KinematicEntry entry;
		if (row >> entry.r >> entry.elbowDeg >> entry.wristDeg >> entry.alpha) {
			bin0.push_back(entry);
		}
	}
	cout << "Bin 1 contains " << bin0.size() << " rows.\n";
	*/
}
