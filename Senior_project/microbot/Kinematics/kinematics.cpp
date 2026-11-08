#include "kinematics.h"
#include <fstream>
#include <vector>
#include <algorithm>
#include <iostream>
#include <sstream>
#include <map>
#define D2R (PI / 180.0)
#define R2D (180.0 / PI)

constexpr double MAX_JOINT_DISTANCE = 5.0;  // Maximum allowed distance between consecutive joint configurations in degrees
constexpr int TRAVERSAL_STEP = 5;           // The number of moves skipped every time the robot moves

const string filePath = "Kinematics/kinematic_table.txt";

// The max amount of motor steps before the wrist starts to rotate
// ABSOLUTE MAX IS ABOUT 830. USING 780 FOR SAFETY
int max_wrist_steps = 780;

// Tracker to check that the wrist motor hasn't exceeded its limits
int wrist_motor_steps = 0;

using namespace std;

// Returns the joint distance of two given rows of kinematic data
double JointDistance(const KinematicEntry& a, const KinematicEntry& b){
    double elbowDist = a.elbowDeg - b.elbowDeg;
    double wristDist = a.wristDeg - b.wristDeg;
    double shoulderDist = a.shoulderDeg - b.shoulderDeg;
    return sqrt(elbowDist * elbowDist + wristDist * wristDist + shoulderDist * shoulderDist);
}

// Maps the workspace of the microbot by moving through the extreme joint configurations
void Microbot::MapWorkspace(){
    int speed = 235;
    Jointspace current = {90, 0, 0};
    Jointspace next = {shoulder_min, 0, 0};
    Registerspace delta = {0};

    // Move to the minimum of all of the joint angles
    ForwardKinematicsMoveToHelper(speed, current, next, delta);
    next = {shoulder_min, elbow_min, 0};
    ForwardKinematicsMoveToHelper(speed, current, next, delta);
    next = {shoulder_min, elbow_min, wrist_min};
    ForwardKinematicsMoveToHelper(speed, current, next, delta);

    // Then move the shoulder and wrist to their maximum positions
    next = {shoulder_max, elbow_min, wrist_min};
    ForwardKinematicsMoveToHelper(speed, current, next, delta);
    next = {shoulder_max, elbow_min, wrist_max};
    ForwardKinematicsMoveToHelper(speed, current, next, delta);

    // Go back to the straight arm position
    next = {shoulder_max, elbow_min, wrist_min};
    ForwardKinematicsMoveToHelper(speed, current, next, delta);
    next = {shoulder_min, elbow_min, wrist_min};
    ForwardKinematicsMoveToHelper(speed, current, next, delta);
    next = {shoulder_min, elbow_min, 0};
    ForwardKinematicsMoveToHelper(speed, current, next, delta);
    next = {shoulder_min, 0, 0};
    ForwardKinematicsMoveToHelper(speed, current, next, delta);
    next = {90, 0, 0};
    ForwardKinematicsMoveToHelper(speed, current, next, delta);

    // Move to the maximum of all of the joint angles
    next = {shoulder_max, 0, 0};
    ForwardKinematicsMoveToHelper(speed, current, next, delta);
    next = {shoulder_max, elbow_max, 0};
    ForwardKinematicsMoveToHelper(speed, current, next, delta);
    next = {shoulder_max, elbow_max, wrist_max};
    ForwardKinematicsMoveToHelper(speed, current, next, delta);

    // Then move the shoulder and wrist back to their minimum positions
    next = {shoulder_max, elbow_max, wrist_min};
    ForwardKinematicsMoveToHelper(speed, current, next, delta);
    next = {shoulder_min, elbow_max, wrist_min};
    ForwardKinematicsMoveToHelper(speed, current, next, delta);

    // Move back to the home position
    next = {shoulder_max, elbow_max, wrist_min};
    ForwardKinematicsMoveToHelper(speed, current, next, delta);
    next = {shoulder_max, elbow_max, 0};
    ForwardKinematicsMoveToHelper(speed, current, next, delta);
    next = {shoulder_max, 0, 0};
    ForwardKinematicsMoveToHelper(speed, current, next, delta);
    next = {shoulder_min, 0, 0};
    ForwardKinematicsMoveToHelper(speed, current, next, delta);
    next = {90, 0, 0};
    ForwardKinematicsMoveToHelper(speed, current, next, delta);
}

// EXPERIMENTAL CODE
void Microbot::NormalizeManifoldPath(vector<KinematicEntry>& manifold) {
    if (manifold.size() < 2) return;

    // 1. Determine if this manifold is a Loop or a String
    double closureDist = JointDistance(manifold.front(), manifold.back());
    bool isLoop = (closureDist <= 8.0 && manifold.size() > 100);

    if (isLoop) {
        // --- LOOP LOGIC ---
        // Find entry with the minimum elbow angle
        auto minElbowIt = std::min_element(manifold.begin(), manifold.end(),
            [](const KinematicEntry& a, const KinematicEntry& b) {
                return a.elbowDeg < b.elbowDeg;
            });

        // Rotate vector so min elbow entry is index 0
        std::rotate(manifold.begin(), minElbowIt, manifold.end());

    } else {
        // --- STRING LOGIC ---
        // For an open string, ensure it starts at the smaller elbow boundary
        // and sweeps continuously to the larger elbow boundary.
        if (manifold.front().elbowDeg > manifold.back().elbowDeg) {
            std::reverse(manifold.begin(), manifold.end());
        }
    }
}

// Traverses the kinematic manifold at the desired x, y position
void Microbot::ManifoldTraversal(int speed, vector<Bins>& binArray, Registerspace& current){
    Registerspace delta = {0};
    Taskspace next = {0};
    map<int, vector<KinematicEntry>> manifolds;

	printf("Enter desired x, y position: \n t =  ");fflush(stdout);
	scanf("%lf %lf", &next.x, &next.y);

	if (next.y < -350) {
		cout << "Error: Target y position (" << next.y << ") is out of reach." << endl;
		        return;
	}

    ShoulderKinematics(next.x, next.y, binArray, manifolds);

    // Prompt the user to choose a manifold to traverse
    int manifoldChosen = ChooseManifold(manifolds);

    double manifoldLength = 0;

    // Traverse the chosen manifold
    for (int i = 0; i < manifolds[manifoldChosen].size(); i += TRAVERSAL_STEP) {
        // delta.r[1] is always zero. It corresponds to the base motor.
        delta.r[1] = 0;
        delta.r[2] = (int) manifolds[manifoldChosen][i].motorSteps[0] - current.r[2];
        delta.r[3] = (int) manifolds[manifoldChosen][i].motorSteps[1] - current.r[3];
        // delta.r[4] and delta.r[5] are the same. This prevents the wrist from rotating
        delta.r[4] = (int) manifolds[manifoldChosen][i].motorSteps[2] - current.r[4];
        delta.r[5] = (int) delta.r[4];
        // delta.r[6] is the gripper motor, which is kept at a constant position.
        // Since delta_g doesn't change, delta.r[6] = delta.r[3].
        delta.r[6] = delta.r[3];

        // Compute the joint distance between the current and previous entries in the manifold
        // and add it to the total manifold length to be output at the end of the traversal
        if (i != 0){
            manifoldLength += JointDistance(manifolds[manifoldChosen][i], manifolds[manifoldChosen][i-1]);
        }

        // Send the step command to the microbot
        SendStep(speed, delta);

        // Update the current steps to the new position
        current.r[2] += delta.r[2];
        current.r[3] += delta.r[3];
        current.r[4] += delta.r[4];
        current.r[5] = current.r[4];
        current.r[6] = current.r[3];
    }

	fflush(stdout);
    printf("Program successfully exited. Total manifold distance: %f\n", manifoldLength);
}

// Prompts the user to choose a manifold to traverse and returns the chosen manifold index (zero-indexed)
int Microbot::ChooseManifold(map<int, vector<KinematicEntry>>& manifolds) {
    int manifoldNumber = 1;
    int manifoldChosen = 0;
    cout << "There are " << manifolds.size() << " manifolds." << endl;
    for (auto it = manifolds.begin(); it != manifolds.end(); ++it) {
    	const auto& currentBranch = it->second;

    	// Compare first and last rows joint distance to decide if the manifold is a loop or string
    	double closureDistance = JointDistance(currentBranch.front(), currentBranch.back());

    	string type;
    	if (closureDistance <= 3){
    		type = "loop";
    	}
    	else {
    		type = "string";
    	}
        cout << "Manifold " << manifoldNumber << " has " << currentBranch.size() << " entries: " << type <<
        " (Closure Dist: " << closureDistance << " deg)" << endl;
        ++manifoldNumber;
    }
    printf("Enter the manifold number you wish to traverse: ");fflush(stdout);
	scanf("%d", &manifoldChosen);
    // Adjust the chosen manifold number to be zero-indexed
    return manifoldChosen - 1;
}

// Calculates the shoulder angle based on the x and y coordinates of the end effector
void Microbot::ShoulderKinematics(double x, double y, vector<Bins>& binArray, map<int, vector<KinematicEntry>>& manifolds) {
    // Calculate the radius from the origin to the x, y coordinates
    double r = sqrt(x * x + y * y);

    // Collect the bin location associated with the radius
    int binIndex = floor(r / BIN_RESOLUTION) - floor(MIN_RADIUS / BIN_RESOLUTION);

    // Check if the bin index is valid
    if (binIndex < 0 || binIndex >= binArray.size()) {
        cout << "Error: Target position (" << x << ", " << y << ") is out of reach." << endl;
        return;
    }

    // Calculate the angle from the origin to the point (x, y)
    double phi = atan2(y, x) * R2D;

    // Collect the kinematic entries from the specific bin based on the calculated phi angle
    CollectEntriesFromBin(filePath, binArray[binIndex], manifolds, phi);

    // Export the collected kinematic entries to a CSV file for use in Mathematica
    ExportManifoldCSV("Manifold.csv", x, y, manifolds);
    }

// Collects all VALID kinematic entries from a specific bin in the kinematic table file
// and dynamically assigns them to continuous manifolds based on joint distance.
void Microbot::CollectEntriesFromBin(string filename, Bins& bin, map<int, vector<KinematicEntry>>& manifolds, double phi) {
    ifstream file(filename, ios::binary);

    // Start reading from the starting offset of the bin
    file.seekg(bin.starting_offset);

    string line;
    KinematicEntry entry;

    double absShoulderAngle = 0;
    double absElbowAngle = 0;
    double absWristAngle = 0;
    double deltaSE = 0;
    double deltaSEW = 0;

    int nextManifoldIndex = 0;

    while (file && file.tellg() < bin.ending_offset && getline(file, line)) {
        istringstream row(line);
        if (row >> entry.r >> entry.elbowDeg >> entry.wristDeg >> entry.alpha) {

            // Calculate the shoulder angle based on kinematic equations
            entry.shoulderDeg = phi - entry.alpha;

            absShoulderAngle = (entry.shoulderDeg) * D2R;
            absElbowAngle = (entry.elbowDeg) * D2R;
            absWristAngle = (entry.wristDeg) * D2R;
            deltaSE = absShoulderAngle + absElbowAngle;
            deltaSEW = deltaSE + absWristAngle;

            // Calculate absolute motor steps
            entry.motorSteps[0] = (int) -(SHOULDER_STEPS * absShoulderAngle) / (2 * PI);
            entry.motorSteps[1] = (int) -(ELBOW_STEPS * deltaSE) / (2 * PI);
            entry.motorSteps[2] = (int) -(WRIST_STEPS * deltaSEW) / (2 * PI);

            // Validate motor steps and joint limits
            bool isValid = (max_wrist_steps >= entry.motorSteps[2]) && (entry.shoulderDeg >= shoulder_min) && (entry.shoulderDeg <= shoulder_max);

            if (isValid) {
                bool matched = false;

                // Search across all existing manifolds to see if this entry connects to any existing branch
                for (auto& pair : manifolds) {
                    auto& branch = pair.second; // 'branch' is the vector<KinematicEntry>

                    // Check if entry belongs at the END of this manifold
                    if (JointDistance(entry, branch.back()) < 8.0) {
                        branch.push_back(entry);
                        matched = true;
                        break;
                    }
                    // Check if entry belongs at the FRONT of this manifold
                    else if (JointDistance(entry, branch.front()) < 8.0) {
                        branch.insert(branch.begin(), entry);
                        matched = true;
                        break;
                    }
                }

                // If no matching branch was found, start a brand new manifold branch
                if (!matched) {
                    manifolds[nextManifoldIndex++].push_back(entry);
                }
            }
        }
    }
    // Post-process: Merge existing manifolds that touch each other at their ends
    bool merged = true;
    while (merged) {
        merged = false;
        for (auto it1 = manifolds.begin(); it1 != manifolds.end(); ++it1) {
            for (auto it2 = std::next(it1); it2 != manifolds.end(); ) {
                auto& m1 = it1->second;
                auto& m2 = it2->second;

                // Check if end of m1 connects to start of m2
                if (JointDistance(m1.back(), m2.front()) < 8.0) {
                    m1.insert(m1.end(), m2.begin(), m2.end());
                    it2 = manifolds.erase(it2);
                    merged = true;
                }
                // Check if end of m1 connects to end of m2 (append in reverse)
                else if (JointDistance(m1.back(), m2.back()) < 8.0) {
                    m1.insert(m1.end(), m2.rbegin(), m2.rend());
                    it2 = manifolds.erase(it2);
                    merged = true;
                }
                // Check if start of m1 connects to start of m2 (prepend in reverse)
                else if (JointDistance(m1.front(), m2.front()) < 8.0) {
                    m1.insert(m1.begin(), m2.rbegin(), m2.rend());
                    it2 = manifolds.erase(it2);
                    merged = true;
                }
                else {
                    ++it2;
                }
            }
        }
    }

    // Re-index map keys and filter out noise
        map<int, vector<KinematicEntry>> reindexedManifolds;
        int newIndex = 0;
        for (auto& pair : manifolds) {
            if (pair.second.size() >= 20) {
                // Apply normalization based on whether it's a loop or a string
                NormalizeManifoldPath(pair.second);

                reindexedManifolds[newIndex++] = std::move(pair.second);
            }
        }
        manifolds = std::move(reindexedManifolds);
}

// Records where each half-millimeter radius group starts and ends in the file.
void Microbot::BinLocations(string filename, vector<Bins>& binArray) {
    FILE* file = fopen(filename.c_str(), "rb");
    char buffer[256];

    // Skip the header and divider lines
    if (!fgets(buffer, sizeof(buffer), file) || !fgets(buffer, sizeof(buffer), file)) {
        cerr << "Error reading header and divider lines from file: " << filename << endl;
        fclose(file);
        return;
    }
    int firstBin = floor(MIN_RADIUS / BIN_RESOLUTION);
    int previousBin = -1;

    // Return the current byte offset of the pointer in the file
    streamoff lineStart = ftell(file);

    // Initialize the starting and ending offsets to -1
    for (size_t i = 0; i < binArray.size(); ++i) {
        binArray[i].starting_offset = -1;
        binArray[i]. ending_offset = -1;
    }
    KinematicEntry entry;
    while (fgets(buffer, sizeof(buffer), file)) {

        // Assigns lineEnd the byteoffset at the end of the row
        streamoff lineEnd = ftell(file);

        // Checks that the row being read has the expected entries
        // and they were parsed correctly
        if (sscanf(buffer, "%lf %lf %lf %lf", &entry.r, &entry.elbowDeg, &entry.wristDeg, &entry.alpha) == 4) {
            int binIndex = floor(entry.r / BIN_RESOLUTION) - firstBin;

            // Checks that the bin number has not changed
            if (binIndex != previousBin) {
                if (previousBin >= 0) {
                    // Track where the previous bin finished
                    binArray[previousBin].ending_offset = lineStart;
                }
                previousBin = binIndex;
                binArray[binIndex].starting_offset = lineStart;
            }
            binArray[binIndex].ending_offset = lineEnd;
        }
        lineStart = lineEnd;
    }
    fclose(file);
}


// Takes too long to run, so it is commented out for now. Working on a better implementation
/*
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
        if (!(row >> entry.r >> entry.elbowDeg >> entry.wristDeg >> entry.alpha)) {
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
*/



// Helper function for ForwardKinematicsMoveTo()
void Microbot::ForwardKinematicsMoveToHelper(int speed, Jointspace &current, Jointspace &next, Registerspace &delta){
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
	delta.r[4] = (int) -(WRIST_STEPS * (delta234 - delta5))/(2*PI);
	delta.r[5] = (int) -(WRIST_STEPS * (delta234 + delta5))/(2*PI);
	delta.r[6] = (int) (delta.r[3] + GRIPPER_STEPS * (delta_g));

    // Check if the wrist motor can rotate enough to reach the desired position
    // and skip the move and print an error message if it can't
    if(wrist_motor_steps + delta.r[5] < max_wrist_steps){
        SendStep(speed, delta); // Send instruction to the microbot
        current = next; // Update the current position

        // Track the total steps for the wrist motor
        wrist_motor_steps += delta.r[5];

        // TEMPORARY MESSAGE UNTIL PROBLEM WITH WRIST MOTOR IS RESOLVED
        printf("Wrist motor steps: %d\n", wrist_motor_steps);
    }
    else {
        printf("Wrist motor cannot rotate enough to reach the desired position.\n");
    }
}

// Function to convert joint angles to motor steps
void Microbot::AnglesToSteps(Jointspace &jointAngles, Registerspace &motorSteps) {
    // Convert joint angles (in degrees) to motor steps
    motorSteps.r[1] = 0; // Base motor is not used
    motorSteps.r[2] = (int)(-SHOULDER_STEPS * (jointAngles.t[2] * D2R)) / (2 * PI);
    motorSteps.r[3] = (int)(-ELBOW_STEPS * ((jointAngles.t[2] + jointAngles.t[3]) * D2R)) / (2 * PI);
    motorSteps.r[4] = (int)(-WRIST_STEPS * ((jointAngles.t[2] + jointAngles.t[3] + jointAngles.t[4]) * D2R)) / (2 * PI);
    motorSteps.r[5] = motorSteps.r[4]; // Wrist motors are the same
    motorSteps.r[6] = motorSteps.r[3]; // Gripper motor is the same as elbow motor
}

void Microbot::ForwardKinematicsMoveTo(int speed, Jointspace &current){
    Registerspace delta = {0};
    Jointspace next = {0};
    int repeat = 1;
    while(repeat == 1 || repeat == 2){
        if(repeat == 1){
            printf("Enter desired theta1, theta2, and theta3: \n t =  ");fflush(stdout);
            scanf("%lf %lf %lf", &next.t[2], &next.t[3], &next.t[4]);
	    }
	    else if(repeat == 2){
            next.t[2] = 90;
            next.t[3] = 0;
            next.t[4] = 0;
	    }
    	ForwardKinematicsMoveToHelper(speed, current, next, delta);
        printf("Enter 1 to continue, 0 to exit, or 2 to go home: ");
        fflush(stdout);
        scanf("%d", &repeat);
    }
    printf("Program successfully exited");
}

// Exports the kinematic entries to a CSV file for visualization in Mathematica.
// The CSV file will contain the following columns: EntryIndex, Radius, Alpha, ShoulderDeg, ElbowDeg, WristDeg, StepShoulder, StepElbow, StepWrist
void Microbot::ExportManifoldCSV(string filename, double x, double y, map<int, vector<KinematicEntry>>& manifolds){
    ofstream outFile(filename);
    if (!outFile.is_open()) {
        cerr << "Error opening file for writing: " << filename << endl;
        return;
    }
    outFile << "EntryIndex,Radius,Alpha,ShoulderDeg,ElbowDeg,WristDeg,StepShoulder,StepElbow,StepWrist\n";

    int entryIndex = 0;
    for (auto& manifold : manifolds) {
        for (KinematicEntry& entry : manifold.second) {
        outFile << entryIndex << ","
                << entry.r << ","
                << entry.alpha << ","
                << entry.shoulderDeg << ","
                << entry.elbowDeg << ","
                << entry.wristDeg << ","
                << entry.motorSteps[0] << ","
                << entry.motorSteps[1] << ","
                << entry.motorSteps[2] << "\n";

                entryIndex++;
        }
    }
    outFile.close();
}
