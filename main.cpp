#include "kinematics.h"
#include <iostream>
#include <ostream>
#include <cstdio>

bool loadKinematicTable(const char* filename, KinematicTable& table);

int main()
{
	Microbot robot;				// Local variable of the microbot class
	Registerspace delta;		// Local variable for input of motor steps
	Jointspace j;				// Local variable for kinematic calculations
	Taskspace t;				// Local variable for kinematic calculations


	int spe = 235;				// Motor speed; should not be higher than 240
	int i = 1;
	int out = 0;

	/*
	KinematicTable table;

	// Load the kinematic table
	if (!loadKinematicTable("kinematic_table.txt", table)) {
		std::cerr << "Error loading kinematic table.\n";
		return 1;
	}
	std::cout << "Loaded kinematic table with " << table.size() << " entries.\n" << std::endl;

	int repeat = 1;
	t = {0, 90, 0, 0, 0, 0}; // Home position of the robot (WRONG... THIS IS IN JOINT SPACE)
	Taskspace t_next; // Desired position of the robot
		while(repeat == 1){
			printf("Enter desired position (x, y): \n t =  ");fflush(stdout);
			scanf("%d %d", &t_next.x, &t_next.y);
			repeat = robot.MoveTo(t_next, t, table);
	}
	printf("Program succeffully exited.");fflush(stdout);
	*/

	j = {0.0, 0.0, 90.0, 0.0, 0.0, 0.0, 0.0}; // Home position of the robot
	robot.ForwardKinematicsMove(spe, j);
}
