#include "kinematics.h"
#include <fstream>
#include <vector>
#include <algorithm>
#include <iostream>
#include <sstream>
#define D2R (PI / 180.0)
#define R2D (180.0 / PI)

// The max amount of motor steps before the wrist starts to rotate
int max_wrist_steps = 1536; // Example value, replace with actual maximum wrist steps

// Tracker to check that the wrist motor hasn't exceeded its limits
int wrist_motor_steps = 0;

using namespace std;

// Records where each half-millimeter radius group starts and ends in the file.
void Microbot::BinLocations(string filename, vector<Bins>& binArray) {
    ifstream file(filename, ios::binary);
    if (!file.is_open()) {
        cerr << "Error opening file: " << filename << endl;
        return;
    }

    file.seekg(0, ios::end);
    streamoff fileEnd = streamoff (file.tellg());
    file.seekg(0, ios::beg);

    string line;
    if (!getline(file, line) || !getline(file, line)) {
        cerr << "Kinematic table is missing its header or divider line." << endl;
        return;
    }

    // The table is grouped using floor(radius / 0.5).
    int firstBin = floor(MIN_RADIUS / BIN_RESOLUTION);
    int previousBin = -1;
    streamoff lineStart = streamoff (file.tellg());
    KinematicEntry entry;

    for (size_t i = 0; i < binArray.size(); ++i) {
        binArray[i].starting_offset = -1;
        binArray[i].ending_offset = -1;
    }

    // Read the file line by line and update the bin offsets based on the radius of each entry.
    while (std::getline(file, line)) {
        streampos nextLine = file.tellg();
        streamoff lineEnd = nextLine == streampos(-1)
            ? fileEnd
            : streamoff (nextLine);

        istringstream row(line);

        // Skip lines that do not contain valid kinematic data
        // Specifically, skips the header and divider lines
        if (!(row >> entry.r >> entry.elbowDeg >> entry.wristDeg)) {
            lineStart = lineEnd;
            continue;
        }

        // Determine the bin index for the current entry based on its radius.
        int binIndex = floor(entry.r / BIN_RESOLUTION) - firstBin;

        // Update the bin indices based on the current line
        if (binIndex != previousBin) {
            if (previousBin >= 0) {
                binArray[previousBin].ending_offset = lineStart;
                for (int emptyBin = previousBin + 1; emptyBin < binIndex; ++emptyBin) {
                    binArray[emptyBin].starting_offset = lineStart;
                    binArray[emptyBin].ending_offset = lineStart;
                }
            } else {
                for (int emptyBin = 0; emptyBin < binIndex; ++emptyBin) {
                    binArray[emptyBin].starting_offset = lineStart;
                    binArray[emptyBin].ending_offset = lineStart;
                }
            }

            previousBin = binIndex;
            binArray[binIndex].starting_offset = lineStart;
        }
        binArray[binIndex].ending_offset = lineEnd;
        lineStart = lineEnd;
    }

    return;
}


/// LIKELY NOT NEEDED DUE TO NEW FUNCTION BINLOCATIONS ABOVE ///
/*
void Microbot::LookupKinematics(double x, double y, const KinematicTable& table, Jointspace &j) {
   // Calculate the radius from the origin to the point (x, y)
   double r = sqrt(x * x + y * y);

   // Out-of-bounds handling
    if (r < table.front().r) {
        j.t[1] = 0;
        j.t[2] = 0;
        j.t[3] = table.front().elbowDeg;
        j.t[4] = table.front().wristDeg;
        j.t[5] = 0;
        j.t[6] = j.t[3];
        return;
    }
    if (r > table.back().r) {
        j.t[1] = 0;
        j.t[2] = 0;
        j.t[3] = table.back().elbowDeg;
        j.t[4] = table.back().wristDeg;
        j.t[5] = 0;
        j.t[6] = j.t[3];
        return;
    }

    r = floor(r*2)/2;
    // Find the first entry in the table with a radius greater than or equal to the target radius
    auto it = std::lower_bound(table.begin(), table.end(), r, [](const KinematicEntry& entry, double targetR) {
      return entry.r < targetR;
      });

   if (it != table.end()) {
      j.t[1] = 0;
      j.t[2] = 0;
      j.t[3] = it->elbowDeg;
      j.t[4] = it->wristDeg;
      j.t[5] = 0;
      j.t[6] = j.t[3];
      printf("Jointspace: %f %f %f %f %f %f\n", j.t[0], j.t[1], j.t[2], j.t[3], j.t[4], j.t[5]);
      printf("Table entry radius: %f\n", it->r);
   }
}
*/

// Load the kinematic table from a file into the provided vector
// This stores the whole table in memory which we are trying to avoid (it takes up about 48 MB)
bool Microbot::loadKinematicTable(const std::string& filename, std::vector<KinematicEntry>& table) {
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

void Microbot::MoveToHelper(int speed, Jointspace &current, Jointspace &next, Registerspace &delta, int &repeat){
	if(repeat == 1){
		printf("Enter desired theta1, theta2, and theta3: \n t =  ");fflush(stdout);
		scanf("%lf %lf %lf", &next.t[2], &next.t[3], &next.t[4]);
	    }
	else if(repeat == 2){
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
    // Delta5 equals 0, so delta.r[4] and delta.r[5] are the same. This prevents the wrist from rotating
	delta.r[4] = (int) -(RIGHT_STEPS * (delta234 - delta5))/(2*PI);
	delta.r[5] = (int) -(LEFT_STEPS * (delta234 + delta5))/(2*PI);
	delta.r[6] = (int) (delta.r[3] + GRIPPER_STEPS * (delta_g));

    // Track the total steps for the wrist motor
    wrist_motor_steps += delta.r[5];
    // Check if the wrist motor can rotate enough to reach the desired position
    // and skip the move and print an error message if it can't
    if(wrist_motor_steps > max_wrist_steps){
        SendStep(speed, delta); // Send instruction to the microbot
        current = next; // Update the current position
    }
    else {
        printf("Wrist motor cannot rotate enough to reach the desired position.\n");
    }

    // TEMPORARY MESSAGE UNTIL PROBLEM WITH WRIST MOTOR IS RESOLVED
    printf("Wrist motor steps: %d\n", wrist_motor_steps);

	printf("Enter 1 to continue, 0 to exit, or 2 to go home: ");
	fflush(stdout);
	scanf("%d", &repeat);
}

void Microbot::MoveTo(int speed, Jointspace &current){
    Registerspace delta = {0};
    Jointspace next = {0};
    int repeat = 1;
    while(repeat == 1 || repeat == 2){
    	MoveToHelper(speed, current, next, delta, repeat);
    }
    printf("Program successfully exited");
}
