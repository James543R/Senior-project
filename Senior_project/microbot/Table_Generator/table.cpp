#include "kinematics.h"
#include <iostream>
#include <fstream>
#include <iomanip> // Required for formatting manipulators
#include <cmath>
#include <vector>
#include <algorithm>
#include <limits>

// Structure to hold kinematics data
struct KinematicsData {
    double r;           // Radius of arm
    double elbow_angle; // Elbow angle in degrees
    double wrist_angle; // Wrist angle in degrees
    double alpha;       // Alpha angle in degrees
    bool visited = false;
    int binNumber = 0;
};

// Returns the joint distance of two given rows of kinematic data
double JointDistance(const KinematicsData& a, const KinematicsData& b){
    double elbowDist = a.elbow_angle - b.elbow_angle;
    double wristDist = a.wrist_angle - b.wrist_angle;
    return sqrt(elbowDist * elbowDist + wristDist * wristDist);
}

// Sorts each bin of the table in the correct order to traverse the manifolds
std::vector<KinematicsData> SortByJointDistance(std::vector<KinematicsData> &table){
    std::vector<KinematicsData> sortedTable;
    sortedTable.reserve(table.size());

    size_t i = 0;
    while (i < table.size()){
        int currentBin = table[i].binNumber;
        size_t startOfBin = i;

        // Finds the amount of elements in the bin
        while (i < table.size() && table[i].binNumber == currentBin){
            i++;
        }
        size_t endOfBin = i;

        //size_t binSize = endOfBin - startOfBin;
        bool remainingUnvisited = true;
        while (remainingUnvisited){
            int k = -1;
            for (size_t j = startOfBin; j < endOfBin; ++j) {
                if (!table[j].visited) {
                    k = static_cast<int>(j);
                    break;
                }
            }
            if (k == -1){
                remainingUnvisited = false;
                break;
            }

            table[k].visited = true;
            sortedTable.push_back(table[k]);
                    
            bool branchActive = true;

            // Max change from one move to the next in degrees to stop the 
            // table from jumping back and forth from different manifolds (degrees)
            double max_angle_change = 5;

            while (branchActive) {
                const auto& current = sortedTable.back();
                int smallestIndex = -1;
                double minDistance = std::numeric_limits<double>::max();

                for (size_t k = startOfBin; k < endOfBin; ++k) {
                    if (table[k].visited) continue;

                    double dist = JointDistance(current, table[k]);
                    if (dist < minDistance) {
                        minDistance = dist;
                        smallestIndex = static_cast<int>(k);
                    }
                }
                if (smallestIndex != -1 && minDistance <= max_angle_change) {
                    table[smallestIndex].visited = true;
                    sortedTable.push_back(table[smallestIndex]);
                } else {
                    branchActive = false;
                }
            }
        }
    }
    return sortedTable;
}

int main() {
    // Set the precision for decimal numbers to 7 decimal places
    int precision = 7;
    
    // Angle limits for shoulder, elbow, and wrist in degrees
    double shoulder_min = -18;
    double shoulder_max = 135;
    double elbow_min = -150.0;
    double elbow_max = 65.0;
    double wrist_min = -65.0;
    double wrist_max = 105.0;
    
    // Calculate degrees per step for elbow and wrist
    double elbow_steps = 360.0 / ELBOW_STEPS;
    double wrist_steps = 360.0 / WRIST_STEPS;

    // Pi constant
    double PI = 3.14159265358979323846;

    std::ofstream file("kinematic_table.txt");

    if (!file.is_open()) {
        std::cerr << "Failed to open file." << std::endl;
        return 1;
    }

    // Set column width and alignment
    int colWidth = 25;

    // Write Header Row
    file << std::left
         << std::setw(colWidth) << "R (mm)"
         << std::setw(colWidth) << "Elbow (deg)"
         << std::setw(colWidth) << "Wrist (deg)"
         << std::setw(colWidth) << "Alpha (deg)"
         << "\n";

    // Write Divider Line
    file << std::string(colWidth * 4, '-') << "\n";

    // Link lengths
    double l1 = 177.8;
    double l2 = 177.8;
    double l3 = 135.5;

    double r; // Radius of arm
    double radians = PI/180;

    // Cosines and sines
    double c123;
    double c12;
    double s123;
    double s12;

    // x and y position
    double x;
    double y;

    int i = elbow_min/elbow_steps; // Start from minimum elbow angle in steps
    int j = wrist_min/wrist_steps; // Start from minimum wrist angle in steps

    // Alpha angle is the angle between the line connecting the origin to the end effector and the x-axis
    double alpha; // Alpha angle in degrees

    std::vector<KinematicsData> table;

    table.reserve((elbow_max/elbow_steps - elbow_min/elbow_steps + 1) * (wrist_max/wrist_steps - wrist_min/wrist_steps + 1));

    // Fill the table with kinematics data
    while (i <= ELBOW_STEPS && i <= elbow_max/elbow_steps)
    {
        while (j <= WRIST_STEPS && j <= wrist_max/wrist_steps){
            c123 = cos((i*elbow_steps+j*wrist_steps)*radians);
            c12 = cos(i*elbow_steps*radians);
            s123 = sin((i*elbow_steps+j*wrist_steps)*radians);
            s12 = sin(i*elbow_steps*radians);
            x = l3*c123+l2*c12+l1;
            y = l3*s123+l2*s12;
            r = sqrt(x*x + y*y);

            // Calculate alpha angle in degrees
            alpha = atan2(y, x) * (180.0 / PI);
            int bin = floor(r*2);
            table.push_back({r, i*elbow_steps, j*wrist_steps, alpha, false, bin});
            j++;
        }
        i++;
        j = wrist_min/wrist_steps;
    }

    // Sort the table by radius (r) and then by elbow angle in 0.5mm tolerances in ascending order
    std::sort(table.begin(), table.end(), [](const KinematicsData& a, const KinematicsData& b) {
        int bin_a = floor(a.r * 2);
        int bin_b = floor(b.r * 2);
        // Group by bins
        if (bin_a != bin_b){
            return bin_a < bin_b;
        }
        // Sort by elbow angle
        if (a.elbow_angle != b.elbow_angle){
            return a.elbow_angle < b.elbow_angle;
        }
        // Sort by wrist angle
        return a.wrist_angle < b.wrist_angle;
    });

    table = SortByJointDistance(table);

    // Write the data to the file in degrees and millimeters
    file << std::setprecision(precision);
    for (auto& row : table) {
        file << std::left
            << std::setw(colWidth) << row.r
            << std::setw(colWidth) << row.elbow_angle
            << std::setw(colWidth) << row.wrist_angle
            << std::setw(colWidth) << row.alpha
            << "\n";
    }

    file.close();
    return 0;
}
