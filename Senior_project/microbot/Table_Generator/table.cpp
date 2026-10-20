#include <iostream>
#include <fstream>
#include <iomanip> // Required for formatting manipulators
#include <cmath>
#include <vector>
#include <algorithm>
#include <limits>

// Constants for step sizes
#define ELBOW_STEPS 4158
#define WRIST_STEPS 1536

// Structure to hold kinematics data
struct KinematicsData {
    double r;           // Radius of arm
    double elbow_angle; // Elbow angle in degrees
    double wrist_angle; // Wrist angle in degrees
    double alpha;       // Alpha angle in degrees
};

int main() {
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
            table.push_back({r, i*elbow_steps, j*wrist_steps, alpha});
            j++;
        }
        i++;
        j = wrist_min/wrist_steps;
    }

    // Sort the table by radius (r) and then by elbow angle in 0.5mm tolerances in ascending order
    std::sort(table.begin(), table.end(), [](KinematicsData& a, KinematicsData& b) {
        int bin_a = floor(a.r * 2);
        int bin_b = floor(b.r * 2);
        if (bin_a != bin_b){
            return bin_a < bin_b;
        }
        return a.elbow_angle < b.elbow_angle;
    });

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
