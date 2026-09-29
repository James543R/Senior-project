#include "kinematics.h"
#include <fstream>
#include <vector>
#include <algorithm>
#include <iostream>
#define D2R (M_PI / 180.0)
#define R2D (180.0 / M_PI)

void Microbot::LookupKinematics(double x, double y, const KinematicTable& table, Jointspace &j) {
   // Calculate the radius from the origin to the point (x, y)
   double r = sqrt(x * x + y * y);
   
   // Out-of-bounds handling
    if (r < table.front().r) {
        j.t[1] = 0;
        j.t[2] = 0;
        j.t[3] = table.front().elbowDeg * D2R;
        j.t[4] = table.front().wristDeg * D2R;
        j.t[5] = 0;
        j.t[6] = j.t[3];
        return;
    }
    if (r > table.back().r) {
        j.t[1] = 0;
        j.t[2] = 0;
        j.t[3] = table.back().elbowDeg * D2R;
        j.t[4] = table.back().wristDeg * D2R;
        j.t[5] = 0;
        j.t[6] = j.t[3];
        return;
    }

    // Binary search
    auto it = std::lower_bound(table.begin(), table.end(), r, [](const KinematicEntry& entry, double targetR) {
      return entry.r < targetR;
      });

   if (it != table.end()) {
      j.t[1] = 0;
      j.t[2] = 0;
      j.t[3] = it->elbowDeg * D2R;
      j.t[4] = it->wristDeg * D2R;
      j.t[5] = 0;
      j.t[6] = j.t[3];
   }
}
bool loadKinematicTable(const std::string& filename, std::vector<KinematicEntry>& table) {
    std::ifstream file(filename);
    if (!file.is_open()) {
        std::cerr << "Error opening file: " << filename << std::endl;
        return false;
    }
    std::string headerLine, dividerLine;
    // Skips the header and divider lines
    std::getline(file, headerLine);
    std::getline(file, dividerLine);

    KinematicEntry entry;
    while (file >> entry.r >> entry.elbowDeg >> entry.wristDeg) {
        table.push_back(entry);
    }

    file.close();
    return !table.empty();
}
void Microbot::MoveTo(double x, double y, const KinematicTable& table){
	    Registerspace delta;
	    Jointspace next;
	    Jointspace current = {0.0, 0.0, 90.0, 0.0, 0.0, 0.0};
	    int repeat = 1;
        while(repeat == 1){
            //LookupKinematics(, table, current); // Get the home position of the robot in joint space
            //LookupKinematics(t.x, t.y, table, next); // Get the desired position of the robot in joint space
            double delta1 = next.t[1] - current.t[1];
            double delta2 = next.t[2] - current.t[2];
            double delta3 = next.t[3] - current.t[3];
            double delta4 = next.t[4] - current.t[4];
            double delta5 = next.t[5] - current.t[5];
            double delta234 = delta2 + delta3 + delta4;
            double delta_g = next.t[6] - current.t[6];
            delta.r[1] = (int) (BASE_STEPS * (delta1))/(2*PI);
            delta.r[2] = (int) -(SHOULDER_STEPS * (delta2))/(2*PI);
            delta.r[3] = (int) -(ELBOW_STEPS * (delta2 + delta3))/(2*PI);
            delta.r[4] = (int) -(RIGHT_STEPS * (delta234 - delta5))/(2*PI);
            delta.r[5] = (int) -(LEFT_STEPS * (delta234 + delta5))/(2*PI);
            delta.r[6] = (int) (delta.r[3] + GRIPPER_STEPS * (delta_g));
            SendStep(235, delta); // Send instruction to the microbot
            current = next; // Update the current position
            printf("Enter 1 to continue, 0 to exit, or 2 to go home: ");
            fflush(stdout);
            scanf("%d", &repeat);
        }
}
int Microbot::GoHome(Taskspace &t, const KinematicTable& table){
   Taskspace home = {0, 90, 0, 0, 0, 0}; // Home Position (THIS IS IN JOINT SPACE ... NEEDS TO BE CONVERTED)
   int i = MoveTo(home, t, table);
   return(i);
}

void Microbot::ForwardKinematicsMove(int speed, Jointspace &current){
    Registerspace delta = {0};
    Jointspace next = {0};
    int repeat = 1;
    while(repeat == 1 || repeat == 2){
        if(repeat == 1){
            printf("Enter desired theta1, theta2, and theta3: \n t =  ");fflush(stdout);
            scanf("%lf %lf %lf", &next.t[2], &next.t[3], &next.t[4]);
        }
        else{
            next.t[2] = 90;
            next.t[3] = 0;
            next.t[4] = 0;
        }
        // Calculate the differences in joint angles
        // Delta 1, 5, and g will always be zero for this implementation
        double delta1 = 0;
        double delta2 = (next.t[2] - current.t[2]) * D2R;
        double delta3 = (next.t[3] - current.t[3]) * D2R;
        double delta4 = (next.t[4] - current.t[4]) * D2R;
        double delta5 = 0;
        double delta_g = 0;
        double delta23 = delta2 + delta3;
        double delta234 = delta23 + delta4;
        delta.r[1] = (int) (BASE_STEPS * (delta1))/(2*PI);
        delta.r[2] = (int) -(SHOULDER_STEPS * (delta2))/(2*PI);
        delta.r[3] = (int) -(ELBOW_STEPS * (delta23))/(2*PI);
        delta.r[4] = (int) -(RIGHT_STEPS * (delta234 - delta5))/(2*PI);
        delta.r[5] = (int) -(LEFT_STEPS * (delta234 + delta5))/(2*PI);
        delta.r[6] = (int) (delta.r[3] + GRIPPER_STEPS * (delta_g));
		//printf("%f %f %f \n", next.t[2], next.t[3], next.t[4]);
		//printf("%f %f %f \n", current.t[2], current.t[3], current.t[4]);
        SendStep(speed, delta); // Send instruction to the microbot
		current = next; // Update the current position
        printf("Enter 1 to continue, 0 to exit, or 2 to go home: ");
        fflush(stdout);
        scanf("%d", &repeat);
    }
}
