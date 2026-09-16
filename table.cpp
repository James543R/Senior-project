#include <iostream>
#include <fstream>
#include <iomanip> // Required for formatting manipulators
#include <cmath>


int main() {


    // Pi constant
    constexpr double PI = 3.14159265358979323846;


    std::ofstream file("kinematics_table.txt");


    if (!file.is_open()) {
        std::cerr << "Failed to open file." << std::endl;
        return 1;
    }


    // Set column width and alignment
    const int colWidth = 15;


    // Write Header Row
    file << std::left
         << std::setw(colWidth) << "Elbow (deg)"
         << std::setw(colWidth) << "Wrist (deg)"
         << std::setw(colWidth) << "R (mm)"
         << "\n";


    // Write Divider Line
    file << std::string(colWidth * 3, '-') << "\n";


    int i = 0;
    int j = 0;


    // Link lengths
    double l1 = 177.8;
    double l2 = 177.8;
    double l3 = 135.5;


    double r = 0; // Radius of arm


    double radians = PI/180;


    // Cosines and sines
    double c123 = cos((i+j)*radians);
    double c12 = cos(i*radians);
    double s123 = sin((i+j)*radians);
    double s12 = sin(i*radians);


   


    // x and y position
    double x = 0;
    double y = 0;
    // Write Data Rows
    while (i<101)
    {
        while (j<101){
            c123 = cos((i+j)*radians);
            c12 = cos(i*radians);
            s123 = sin((i+j)*radians);
            s12 = sin(i*radians);
            x = l3*c123+l2*c12+l1;
            y = l3*s123+l2*s12;
            r = sqrt(x*x + y*y);


        file << std::left
            << std::setw(colWidth) << i
            << std::setw(colWidth) << j
            << std::setw(colWidth) << r
            << "\n";
           
            j++;
        }
        i++;
        j = 0;
    }


    file.close();
    return 0;
}
