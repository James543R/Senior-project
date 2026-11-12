/*
    Kinematic table generator.

    The table holds EVERY motor-step combination of the elbow and wrist inside their joint limits (about 1.8 million
    entries). For each one it stores the radius the tip would reach (r) and the direction of the tip as seen from link 1
    (alpha). Entries are grouped by radius into 0.5 mm bins, so a bin is a thin band of lattice points around the
    self-motion manifolds of the arm at that radius.

    Inside a bin the rows are sorted: first by manifold (which of the bin's one or two manifolds the entry is on), then by
    position along that manifold. Both come from ManifoldPosition in kinematics.h, evaluated at the bin's centre radius. So
    the table is a bucket sort on radius (the bin), then a sort on (manifold, position) inside each bucket, and finding a
    bin later is a direct lookup of its file offset (BinLocations).

    File layout:
      R (mm) | Elbow (deg) | Wrist (deg) | Alpha (deg) | Bin

      R      the entry's actual radius (it is NOT the bin's radius)
      Bin    index into binArray: floor(r / BIN_RESOLUTION) - floor(MIN_RADIUS / BIN_RESOLUTION)

    The runtime moves each entry onto the exact target radius (RefineToRadius in kinematics.cpp). That shifts neighbours
    by a hair, so it puts the few entries that ended up out of order back in order.
*/
#include "kinematics.h"
#include <fstream>
#include <iomanip>
#include <cmath>
#include <vector>
#include <algorithm>

struct Row { double r, elbow, wrist, alpha; int which; double t; };

int main() {
    const double D2R = PI / 180.0, R2D = 180.0 / PI;
    const double elbowStep = 360.0 / ELBOW_STEPS, wristStep = 360.0 / WRIST_STEPS;   // one motor step, in degrees
    const int firstBin = (int) floor(MIN_RADIUS / BIN_RESOLUTION);
    std::vector<std::vector<Row>> bins((size_t) NUM_BINS);

    for (int i = (int) (elbow_min / elbowStep); i <= (int) floor(elbow_max / elbowStep); ++i) {
        for (int j = (int) (wrist_min / wristStep); j <= (int) floor(wrist_max / wristStep); ++j) {
            double e = i * elbowStep, w = j * wristStep;
            double x = LINK1 + LINK2 * cos(e * D2R) + LINK3 * cos((e + w) * D2R);      // tip with the shoulder at 0
            double y = LINK2 * sin(e * D2R) + LINK3 * sin((e + w) * D2R);
            int bin = (int) floor(hypot(x, y) / BIN_RESOLUTION) - firstBin;
            if (bin >= 0 && bin < (int) bins.size()) bins[bin].push_back({ hypot(x, y), e, w, atan2(y, x) * R2D, 0, 0.0 });
        }
    }

    // Sort each bin by manifold, then by position along the manifold (evaluated at the bin's centre radius)
    for (size_t b = 0; b < bins.size(); ++b) {
        double binRadius = (firstBin + b + 0.5) * BIN_RESOLUTION;
        for (Row& row : bins[b]) {
            ManifoldSpot spot = ManifoldPosition(row.elbow, row.wrist, row.alpha, binRadius);
            row.which = spot.which;
            row.t = spot.t;
        }
        std::sort(bins[b].begin(), bins[b].end(), [](const Row& a, const Row& c) { return a.which != c.which ? a.which < c.which : a.t < c.t; });
    }

    std::ofstream file("kinematic_table.txt");
    file << std::fixed << std::setprecision(6);
    const int W = 14;
    file << std::left << std::setw(W) << "R (mm)" << std::setw(W) << "Elbow (deg)" << std::setw(W) << "Wrist (deg)"
         << std::setw(W) << "Alpha (deg)" << std::setw(W) << "Bin" << "\n" << std::string(W * 5, '-') << "\n";
    for (size_t b = 0; b < bins.size(); ++b)
        for (const Row& row : bins[b])
            file << std::setw(W) << row.r << std::setw(W) << row.elbow << std::setw(W) << row.wrist << std::setw(W) << row.alpha << std::setw(W) << b << "\n";
}
