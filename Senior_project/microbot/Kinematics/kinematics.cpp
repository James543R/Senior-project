#include "kinematics.h"
#include <fstream>
#include <vector>
#include <array>
#include <iomanip>
#include <functional>
#include <algorithm>
#include <iostream>
#include <sstream>
#include <map>
#define D2R (PI / 180.0)
#define R2D (180.0 / PI)

constexpr double MAX_JOINT_DISTANCE = 5.0; // Maximum allowed distance between consecutive joint configurations in degrees
constexpr int TRAVERSAL_STEP = 5;          // The number of moves skipped every time the robot moves

const string filePath = "Kinematics/kinematic_table.txt";

// The max amount of wrist motor steps FROM HOME before the wrist starts to rotate (one wrist cable runs out and the hand turns)
// ABSOLUTE MAX IS ABOUT 830. USING 780 FOR SAFETY
int max_wrist_steps = 780;
// The wrist motor's absolute step count at home (shoulder 90, elbow 0, wrist 0): -WRIST_STEPS * 90 / 360
constexpr int RoundToInt(double v) { return (int) (v < 0 ? v - 0.5 : v + 0.5); }
constexpr int WRIST_HOME_STEPS = RoundToInt(-WRIST_STEPS * (SHOULDER_HOME_DEG + ELBOW_HOME_DEG + WRIST_HOME_DEG) / 360.0);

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

struct WsConfig { double sh, e, w; };            // shoulder, elbow, wrist in degrees
static constexpr double MAP_MIN_Y = min_yaxis;   // lowest the tip may go (mm)

// Joint angles that put the tip at (x, y) with the hand pointing phiDeg (degrees from +x). Two elbow bends do it: bend = -1
// bends the elbow negative (the one the workspace map uses), bend = +1 bends it positive. False if (x, y) is out of the arm's reach.
static bool PoseFromTip(double x, double y, double phiDeg, WsConfig& out, int bend = -1) {
    double phi = phiDeg * D2R;
    double wx = x - LINK3 * cos(phi), wy = y - LINK3 * sin(phi);       // the wrist joint
    double c = (wx * wx + wy * wy - LINK1 * LINK1 - LINK2 * LINK2) / (2 * LINK1 * LINK2);
    if (fabs(c) > 1.0 + 1e-9) {
        return false;          // (a hair over 1 is rounding at the point where the arm is fully stretched)
    }
    double e = bend * acos(max(-1.0, min(1.0, c)));
    double sh = atan2(wy, wx) - atan2(LINK2 * sin(e), LINK1 + LINK2 * cos(e));
    double w = phiDeg - sh * R2D - e * R2D;         // the wrist angle, wrapped into -180..180 like the limits expect
    while (w > 180.0) {
        w -= 360.0;
    }
    while (w <= -180.0) {
        w += 360.0;
    }
    out = { sh * R2D, e * R2D, w };
    return true;
}

// Where the tip is for these joint angles (degrees)
static void TipOf(const WsConfig& c, double& x, double& y) {
    double a = c.sh * D2R, b = (c.sh + c.e) * D2R, h = (c.sh + c.e + c.w) * D2R;
    x = LINK1 * cos(a) + LINK2 * cos(b) + LINK3 * cos(h);
    y = LINK1 * sin(a) + LINK2 * sin(b) + LINK3 * sin(h);
}

// Maps the entire workspace of the robotic arm, moving the hand around the outer and inner reachable areas.
void Microbot::MapWorkspace(int speed){
    printf("Map the workspace of the robotic arm. Press Enter to start: ");
    fflush(stdout);
    scanf("%*[^\n]");
    getchar();

    // Set the home configuration of the robotic arm
    const WsConfig homeConfig { SHOULDER_HOME_DEG, ELBOW_HOME_DEG, WRIST_HOME_DEG };
    WsConfig at = homeConfig;
    Registerspace current = {0}, homeSteps = {0};
    {
    Jointspace home = {0, 0, SHOULDER_HOME_DEG, ELBOW_HOME_DEG, WRIST_HOME_DEG, 0, 0};
    AnglesToSteps(home, homeSteps);
    current = homeSteps;
    }

    bool stopped = false;
    bool recording = false;                   // true: remember every waypoint so it can be retraced
    vector<WsConfig> trail;
    int moveNumber = 0;

    // Moves from `at` to `to` as ONE straight joint-space move, sending absolute step targets
    auto moveTo = [&](const WsConfig& to) {
    if (stopped) return;
    double sh = to.sh, e = to.e, w = to.w;
    // lround rounds to the nearest integer
    int s0 = (int) lround(-SHOULDER_STEPS * (sh * D2R) / (2 * PI));
    int s1 = (int) lround(-ELBOW_STEPS * ((sh + e) * D2R) / (2 * PI));
    int s2 = (int) lround(-WRIST_STEPS * ((sh + e + w) * D2R) / (2 * PI));
    // In case the angles are outside the joint limits due to rounding, move them back into range
    auto angles = [&](double& E, double& W) {
        // The angles of the elbow and wrist, in degrees, for these motor steps
        double aSh = -s0 * 360.0 / SHOULDER_STEPS;
        double aSE = -s1 * 360.0 / ELBOW_STEPS;
        double aSEW = -s2 * 360.0 / WRIST_STEPS;
        E = aSE - aSh;
        W = aSEW - aSE;
    };
    double qe;  // the elbow angle in degrees
    double qw;  // the wrist angle in degrees
    // The elbow angle is adjusted to be within its limits, and the corresponding motor steps are updated accordingly.
    for (int guard = 0; guard < 4; ++guard) {
        angles(qe, qw);
        if (qe > elbow_max) {
            ++s1;
        } else if (qe < elbow_min) {
            --s1;
        } else {
            break;
        }
    }
    // The wrist angle is adjusted to be within its limits, and the corresponding motor steps are updated accordingly.
    for (int guard = 0; guard < 4; ++guard) {
        angles(qe, qw);
        if (qw > wrist_max) {
            ++s2;
        } else if (qw < wrist_min) {
            --s2;
        } else {
            break;
        }
    }
    if (s2 - WRIST_HOME_STEPS > max_wrist_steps) {         // never past the wrist motor limit (counted from home)
        std::printf("Stopped: the wrist motor would pass its step limit: %d steps from home.\n", s2 - WRIST_HOME_STEPS);
        stopped = true;
        return;
    }
    if (recording) {
        trail.push_back(to);
    }
    Registerspace delta = {0};
    delta.r[2] = s0 - current.r[2];
    delta.r[3] = s1 - current.r[3];
    delta.r[4] = s2 - current.r[4];
    delta.r[5] = delta.r[4];
    delta.r[6] = delta.r[3];
    at = to;
    if (delta.r[2] == 0 && delta.r[3] == 0 && delta.r[4] == 0) {
        return;
    }
    ++moveNumber;
    fflush(stdout);
    int reply = SendStep(speed, delta);
    if (reply < 0) {      // the microbot never reported that the move finished: stop instead of carrying on with wrong positions
        std::printf("Error: the microbot did not answer move %d, so the tracked position may be wrong.\n", moveNumber);
        stopped = true;
        return;
    }
    current.r[2] += delta.r[2];
    current.r[3] += delta.r[3];
    current.r[4] += delta.r[4];
    current.r[5] = current.r[4];
    current.r[6] = current.r[3];
 };

// Moves the tip in a straight line from where it is now to (x, y)
const double HOP_MM = 15.0;               // longest hop along the line (mm)
auto moveStraight = [&](double x, double y, double phiDeg) {
if (stopped) {
    return;
}
double x0;
double y0;
TipOf(at, x0, y0);         // the line starts where the tip is now
const double phi0 = at.sh + at.e + at.w;  // with the hand pointing the way it points now
const double dx = x - x0;
const double dy = y - y0;
const double dphi = phiDeg - phi0;
const int n = max(1, (int) ceil(hypot(dx, dy) / HOP_MM));    // number of hops
for (int i = 1; i <= n; ++i) {
    const double s = (double) i / n;         // how far along the line this hop ends (0 to 1)
    WsConfig p;
    if (!PoseFromTip(x0 + s * dx, y0 + s * dy, phi0 + s * dphi, p)) {
        printf("Stopped: (%.0f, %.0f) is out of reach.\n", x0 + s * dx, y0 + s * dy);
        stopped = true;
        return;
    }
moveTo(p);
    }
};

// Limits of the wrist motor steps before it starts to rotate the hand
const double phiLimit = -(max_wrist_steps + WRIST_HOME_STEPS) * 360.0 / WRIST_STEPS;
const double phiHold = phiLimit + 0.5;
// Where the end of the printed part is, relative to the tip, with the hand at phiHold (the part's end is the part that touches the wall)
const double partDx = -(LINK3 - PART_ALONG) * cos(phiHold * D2R) - PART_SIDE * sin(phiHold * D2R);
const double partDy = -(LINK3 - PART_ALONG) * sin(phiHold * D2R) + PART_SIDE * cos(phiHold * D2R);
// Tip x of the wall edge for the low part of the wall and the high part, 2.5 mm off the keep-out line (room for the line's small bends)
const double xLow  = KEEPOUT_X_LOW  + 2.5 - partDx;
const double xHigh = KEEPOUT_X_HIGH + 2.5 - partDx;
const double ySplit = KEEPOUT_SPLIT_Y - partDy + 3.0;     // tip height where the part's end passes the step in the wall (+3 mm above it)
const double floorY = MAP_MIN_Y + 3.0;                    // tip height of the floor line (the line's bends can dip 1.5 mm)
// Corner S: shoulder at its negative limit, wrist 0, elbow bent until the tip is on the floor
const WsConfig corner { shoulder_min, asin((floorY - LINK1 * sin(shoulder_min * D2R)) / (LINK2 + LINK3)) * R2D - shoulder_min, 0.0 };
// The few joint-angle corners of the notch at the top of the wall (shoulder, elbow, wrist), the last one carrying the elbow
// up until the line crosses the arc of radius 220 mm. Measured with the wall as it is now.
static const WsConfig innerNotch[] = {
    { 105.000, -126.000, -65.000 },   // tip ( 129,  -27)
    { 107.000, -125.000, -65.000 },   // tip ( 134,  -19)
    { 108.000, -126.000, -65.000 },   // tip ( 131,  -20)
    { 133.000, -133.000, -65.000 },   // tip ( 114,    7)
    { 135.000,  -96.500, -65.000 },   // tip ( 135,  176)
};
auto route = [&]() {
stopped = false;
moveNumber = 0;
at = homeConfig;
trail.clear();
recording = false;
moveTo({ shoulder_min, 0.0, 0.0 });
recording = true;
trail.push_back(at);
// B: the inner edge. Floor first
moveTo(corner);
const bool lowWall = floorY < ySplit;                   // does the floor sit below the step in the wall?
moveStraight(lowWall ? xLow : xHigh, floorY, phiHold);
if (lowWall) {
    moveStraight(xLow, ySplit, phiHold);                   // up the low part of the wall
    moveStraight(xHigh, ySplit, phiHold);                  // across the step
}
// up the high part until the wrist reaches its own limit
{
double yStart = max(floorY, ySplit), yEnd = yStart; WsConfig top, pose;
for (double y = yStart; y < yStart + 400; y += 0.25) {
    if (!PoseFromTip(xHigh, y, phiHold, pose) || pose.w <= wrist_min) break;
    yEnd = y;
    top = pose;
}
    moveStraight(xHigh, yEnd, phiHold);
}
    for (const WsConfig& n : innerNotch) moveTo(n);
    recording = false;
    // retrace B back to the corner and home
    for (int i = (int) trail.size() - 2; i >= 0; --i) moveTo(trail[i]);
    moveTo(homeConfig);
    // C: the left side of the outer edge: shoulder to its positive limit, then the elbow, then the wrist
    moveTo({ shoulder_max, 0.0, 0.0 });
    moveTo({ shoulder_max, elbow_max, 0.0 });
    moveTo({ shoulder_max, elbow_max, wrist_max });
    moveTo({ -5.600, elbow_max, wrist_max });
    // E: retrace back home
    moveTo({ shoulder_max, elbow_max, wrist_max });
    moveTo({ shoulder_max, elbow_max, 0.0 });
    moveTo({ shoulder_max, 0.0, 0.0 });
    moveTo(homeConfig);
    return !stopped;
};

if (!route()) return;
 {
    Registerspace delta = {0};
    delta.r[2] = homeSteps.r[2] - current.r[2];
    delta.r[3] = homeSteps.r[3] - current.r[3];
    delta.r[4] = homeSteps.r[4] - current.r[4];
    delta.r[5] = delta.r[4];
    delta.r[6] = delta.r[3];
    if (delta.r[2] || delta.r[3] || delta.r[4]) {
        SendStep(speed, delta);
        current.r[2] = homeSteps.r[2];
        current.r[3] = homeSteps.r[3];
        current.r[4] = homeSteps.r[4];
        current.r[5] = current.r[4];
        current.r[6] = current.r[3];
    }
}
    fflush(stdout);
    printf("Workspace map finished. Ending step counts: %d %d %d\n", current.r[2], current.r[3], current.r[4]);
    Registerspace actual = {0};
    SendRead(&actual);          // prints the step counts the controller itself reports, to compare with the tracked ones
}

// Orients the chosen manifold so the traversal starts at the entry closest to where the arm is now.
// A loop is rotated to start there and closed by repeating its first entry at the end;
// a string is reversed if its far end is the closer one.
static void OrientManifold(vector<KinematicEntry>& manifold, const Registerspace& current) {
    auto stepDistance = [&](const KinematicEntry& k) {
        double sum = 0;
        for (int m = 0; m < 3; ++m) {
            double d = k.motorSteps[m] - current.r[m + 2];
            sum += d * d;
        }
        return sum;
    };
    // If the manifold is a loop, rotate it so the closest entry is first and repeat that entry at the end to close the loop.
    if (manifold.front().isLoop) {
        auto nearest = std::min_element(manifold.begin(), manifold.end(),
        [&](const KinematicEntry& a, const KinematicEntry& b) { return stepDistance(a) < stepDistance(b); });
        std::rotate(manifold.begin(), nearest, manifold.end());
        manifold.push_back(manifold.front());
    } else if (stepDistance(manifold.back()) < stepDistance(manifold.front())) {
        std::reverse(manifold.begin(), manifold.end());
    }
}

// Traverses the kinematic manifold at the desired x, y position
void Microbot::ManifoldTraversal(int speed, vector<Bins>& binArray, Registerspace& current){
    Registerspace delta = {0};
    Taskspace next = {0};
    map<int, vector<KinematicEntry>> manifolds;

    Jointspace home = {0};
    home.t[2] = SHOULDER_HOME_DEG;
    home.t[3] = ELBOW_HOME_DEG;
    home.t[4] = WRIST_HOME_DEG;
    Registerspace homeSteps = {0};
    AnglesToSteps(home, homeSteps);

    int repeat = 0;
    while (repeat == 0 || repeat == 1) {
        if (repeat == 0) {
            printf("Enter desired x, y position: \n t = ");fflush(stdout);
            if (scanf("%lf %lf", &next.x, &next.y) != 2) {
                if (feof(stdin)) {
                    break;
                }
                scanf("%*[^\n]");
                continue;
            }

            if (next.y < min_yaxis) {
                cout << "Error: Target y position (" << next.y << ") is out of reach." << endl;
                continue;
            }

            manifolds.clear();
            ShoulderKinematics(next.x, next.y, binArray, manifolds);
        }
        // Prompt the user to choose a manifold to traverse
        int manifoldChosen = ChooseManifold(manifolds);
        if (manifoldChosen < 0) {
            cout << "No reachable manifold at (" << next.x << ", " << next.y << ")." << endl;
            repeat = 0;
            continue;
        }
        vector<KinematicEntry> path = manifolds[manifoldChosen];
        OrientManifold(path, current);

        double manifoldLength = 0;
        int movesTaken = 0;

        // Traverse the chosen manifold
        for (int i = 0; i < path.size(); i += TRAVERSAL_STEP) {
            // delta.r[1] is always zero. It corresponds to the base motor.
            delta.r[1] = 0;
            delta.r[2] = (int) path[i].motorSteps[0] - current.r[2];
            delta.r[3] = (int) path[i].motorSteps[1] - current.r[3];
            // delta.r[4] and delta.r[5] are the same. This prevents the wrist from rotating
            delta.r[4] = (int) path[i].motorSteps[2] - current.r[4];
            delta.r[5] = (int) delta.r[4];
            // delta.r[6] is the gripper motor, which is kept at a constant position.
            // Since delta_g doesn't change, delta.r[6] = delta.r[3].
            delta.r[6] = delta.r[3];

            // Compute the joint distance between the current and previous entries in the manifold
            // and add it to the total manifold length to be output at the end of the traversal
            if (i != 0){
                manifoldLength += JointDistance(path[i], path[i - TRAVERSAL_STEP]);
            }

            // Send the step command to the microbot
            if (delta.r[2] || delta.r[3] || delta.r[4]) {
                SendStep(speed, delta);
                movesTaken++;
            }

            // Update the current steps to the new position
            current.r[2] += delta.r[2];
            current.r[3] += delta.r[3];
            current.r[4] += delta.r[4];
            current.r[5] = current.r[4];
            current.r[6] = current.r[3];
        }
        fflush(stdout);
        printf("Total manifold distance: %f\nTotal number of moves: %d\n", manifoldLength, movesTaken);

        // Prompt the user to choose whether to repeat the traversal or go home
        while (true) {
            printf("Enter 0 to choose a new position, 1 to repeat the traversal, or 2 to go home: \n t =  ");fflush(stdout);
            int scanned = scanf("%d", &repeat);
            if (scanned == EOF) {
                repeat = 2;
                break;
            }
            if (scanned == 1 && repeat >= 0 && repeat <= 2) {
                break;
            }
            scanf("%*[^\n]");
        }
    }

    delta.r[1] = 0;
    delta.r[2] = homeSteps.r[2] - current.r[2];
    delta.r[3] = homeSteps.r[3] - current.r[3];
    delta.r[4] = homeSteps.r[4] - current.r[4];
    delta.r[5] = delta.r[4];
    delta.r[6] = delta.r[3];
    if (delta.r[2] || delta.r[3] || delta.r[4]) {
        SendStep(speed, delta);
        current.r[2] = homeSteps.r[2];
        current.r[3] = homeSteps.r[3];
        current.r[4] = homeSteps.r[4];
        current.r[5] = current.r[4];
        current.r[6] = current.r[3];
    }
    fflush(stdout);
    printf("Program successfully exited");
}

// Prompts the user to choose a manifold to traverse and returns the chosen manifold key (zero-indexed),
// or -1 if there is nothing to choose
int Microbot::ChooseManifold(map<int, vector<KinematicEntry>>& manifolds) {
    cout << "There are " << manifolds.size() << " manifolds." << endl;
    if (manifolds.empty()) {
        return -1;
    }
    int manifoldNumber = 1;
    for (auto it = manifolds.begin(); it != manifolds.end(); ++it) {
        const auto& currentBranch = it->second;
        // The table marks whether a manifold is a complete loop or an open string
        string type = currentBranch.front().isLoop ? "loop" : "string";
        cout << "Manifold " << manifoldNumber << " has " << currentBranch.size() << " entries: " << type << endl;
        ++manifoldNumber;
    }
    int manifoldChosen = 0;
    // Prompt the user to choose a manifold number
    while (true) {
        printf("Enter the manifold number you wish to traverse: ");
        fflush(stdout);
        int scanned = scanf("%d", &manifoldChosen);
        if (scanned == EOF) return -1;
        if (scanned == 1 && manifoldChosen >= 1 && manifoldChosen <= (int) manifolds.size()) break;
        scanf("%*[^\n]"); // discard a bad line and ask again
        cout << "Please enter a number from 1 to " << manifolds.size() << "." << endl;
    }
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
    CollectEntriesFromBin(filePath, binArray[binIndex], manifolds, phi, r);

    // Export the collected kinematic entries to a CSV file for use in Matlab
    ostringstream filename;
    filename << "Manifold_" << x << "_" << y << ".csv";
    ExportManifoldCSV(filename.str(), x, y, manifolds);

    // The same manifold with no joint limits at all (the whole loop), also for Mathematica
    ostringstream loopName;
    loopName << "FullLoop_" << x << "_" << y << ".csv";
    ExportFullLoopCSV(loopName.str(), x, y);
}

// Entries shorter than this are discarded (a sliver left over where a joint limit clips a manifold)
constexpr size_t MIN_MANIFOLD_ENTRIES = 2;

// After correction, entries closer together than this (joint distance in degrees) are thinned out.
// 0 keeps every entry.
#ifndef MIN_ENTRY_SPACING_DEG
#define MIN_ENTRY_SPACING_DEG 0.25
#endif

// Table entries sit in a thin band around the manifold at a radius, each at its own actual radius.
// This moves an entry's elbow and wrist angles to the exact target radius
static bool RefineToRadius(KinematicEntry& entry, double targetR) {
    double e = entry.elbowDeg * D2R;
    double w = entry.wristDeg * D2R;
    double startE = e;
    double startW = w;
    double x = 0;
    double y = 0;
    double r = 0;

    // Iteratively adjust the elbow and wrist angles to refine the entry to the target radius
    for (int iteration = 0; iteration < 4; ++iteration) {
        double sE = sin(e), cE = cos(e), sEW = sin(e + w), cEW = cos(e + w);
        x = LINK1 + LINK2 * cE + LINK3 * cEW;
        y = LINK2 * sE + LINK3 * sEW;
        r = hypot(x, y);
        if (fabs(r - targetR) < 1e-6) break;

        // Gradient of the radius with respect to elbow and wrist (per radian)
        double rE = (x * (-LINK2 * sE - LINK3 * sEW) + y * (LINK2 * cE + LINK3 * cEW)) / r;
        double rW = (x * (-LINK3 * sEW) + y * (LINK3 * cEW)) / r;
        double g2 = rE * rE + rW * rW;
        if (g2 < 1e-6) return false;

        double scale = (targetR - r) / g2;
        e += scale * rE;
        w += scale * rW;
    }
    if (fabs(r - targetR) > 1e-3) return false;
    if (hypot(e - startE, w - startW) * R2D > 2.0) return false;

    entry.elbowDeg = e * R2D;
    entry.wristDeg = w * R2D;
    entry.r = r;
    entry.alpha = atan2(y, x) * R2D;
    return true;
}

// One refined table entry waiting to be ordered
struct OrderItem {
    double elbowDeg;
    double wristDeg;
    double t;                   // position along its branch (ManifoldPosition in kinematics.h)
    bool valid;                 // inside every joint and motor limit
    KinematicEntry entry;
};

// A jump bigger than this (degrees, elbow/wrist plane) between neighbours in manifold order means the curve
// left the reachable region in between, so the two sides are separate runs
constexpr double RUN_BREAK_DEG = 3.0;

// Collects the manifolds of one radius bin that the arm can actually reach at the target radius.
void Microbot::CollectEntriesFromBin(string filename, Bins& bin, map<int, vector<KinematicEntry>>& manifolds, double phi, double targetR) {
    manifolds.clear();

    // Empty bin: nothing is reachable at this radius
    if (bin.starting_offset < 0 || bin.ending_offset <= bin.starting_offset) return;

    ifstream file(filename, ios::binary);
    if (!file.is_open()) {
        cerr << "Error opening file: " << filename << endl;
        return;
    }
    file.seekg(bin.starting_offset);

    vector<OrderItem> branch[2];           // the two elbow bends (see ManifoldPosition)

    string line;
    streamoff position;
    while ((position = file.tellg()) >= 0 && position < bin.ending_offset && getline(file, line)) {
        istringstream row(line);
        KinematicEntry entry;
        int rowBin;
        if (!(row >> entry.r >> entry.elbowDeg >> entry.wristDeg >> entry.alpha >> rowBin)) continue;

        // Move the entry onto the exact target radius; an entry that cannot be moved there is left out
        if (!RefineToRadius(entry, targetR)) continue;
        bool isValid = entry.elbowDeg >= elbow_min && entry.elbowDeg <= elbow_max &&
                       entry.wristDeg >= wrist_min && entry.wristDeg <= wrist_max;

        // The shoulder angle that puts the arm's tip in direction phi.
        // Angles repeat every 360 degrees, so use the representative that starts at shoulder_min.
        entry.shoulderDeg = phi - entry.alpha;
        while (entry.shoulderDeg < shoulder_min)             entry.shoulderDeg += 360.0;
        while (entry.shoulderDeg >= shoulder_min + 360.0)    entry.shoulderDeg -= 360.0;

        double absShoulderAngle = entry.shoulderDeg * D2R;
        double deltaSE  = absShoulderAngle + entry.elbowDeg * D2R;
        double deltaSEW = deltaSE + entry.wristDeg * D2R;

        // Absolute motor steps
        entry.motorSteps[0] = (int) lround(-SHOULDER_STEPS * absShoulderAngle / (2 * PI));
        entry.motorSteps[1] = (int) lround(-ELBOW_STEPS * deltaSE / (2 * PI));
        entry.motorSteps[2] = (int) lround(-WRIST_STEPS * deltaSEW / (2 * PI));
        entry.isLoop = 0;

        isValid = isValid && (entry.motorSteps[2] - WRIST_HOME_STEPS <= max_wrist_steps) &&
                  (entry.shoulderDeg >= shoulder_min) && (entry.shoulderDeg <= shoulder_max);
        // The end of the printed marker holder must stay clear of the base (this depends on the shoulder angle)
        if (isValid && PartHitsBase(entry.shoulderDeg, entry.elbowDeg, entry.wristDeg)) isValid = false;

        ManifoldSpot spot = ManifoldPosition(entry.elbowDeg, entry.wristDeg, entry.alpha);
        branch[spot.branch].push_back({ entry.elbowDeg, entry.wristDeg, spot.t, isValid, entry });
    }

    // Put each branch in walking order. The table already stores each bin in this order.
    // Use insertion sort because the branches are already almost sorted, and this is faster than std::sort.
    for (vector<OrderItem>& items : branch) {
        for (size_t i = 1; i < items.size(); ++i) {
            OrderItem moving = items[i];
            size_t j = i;
            for (; j > 0 && items[j - 1].t > moving.t; --j) items[j] = items[j - 1];
            items[j] = moving;
        }
    }

    // Chain the branches: one branch continues into the other if its last entry touches the other's first entry (and that is
    // closer than its own first entry, which would mean it is a whole loop by itself)
    auto gap = [](const OrderItem& a, const OrderItem& b) { return hypot(a.elbowDeg - b.elbowDeg, a.wristDeg - b.wristDeg); };
    auto leadsTo = [&](const vector<OrderItem>& from, const vector<OrderItem>& to) {
        if (from.empty() || to.empty()) return false;
        double g = gap(from.back(), to.front());
        return g <= RUN_BREAK_DEG && (from.size() < 2 || g < gap(from.back(), from.front()));
    };
    vector<vector<OrderItem>> lists;
    if (leadsTo(branch[0], branch[1])) {
        lists.push_back(branch[0]);
        lists[0].insert(lists[0].end(), branch[1].begin(), branch[1].end());
    } else if (leadsTo(branch[1], branch[0])) {
        lists.push_back(branch[1]);
        lists[0].insert(lists[0].end(), branch[0].begin(), branch[0].end());
    } else {
        lists.push_back(branch[0]);
        lists.push_back(branch[1]);
    }

    int nextManifoldIndex = 0;
    for (vector<OrderItem>& items : lists) {
        if (items.size() < 2) continue;

        // Does the end of the sequence touch its start? (a closed curve, or one that passes through the fold)
        // A sliver shorter than the touching distance itself is just a short piece of curve, not a loop.
        double pathLength = 0;
        for (size_t i = 1; i < items.size(); ++i) pathLength += gap(items[i], items[i - 1]);
        bool circular = gap(items.front(), items.back()) <= RUN_BREAK_DEG && pathLength > 2 * RUN_BREAK_DEG;

        vector<vector<KinematicEntry>> runs;
        bool inRun = false;
        for (size_t i = 0; i < items.size(); ++i) {
            if (i > 0 && hypot(items[i].elbowDeg - items[i - 1].elbowDeg, items[i].wristDeg - items[i - 1].wristDeg) > RUN_BREAK_DEG)
                inRun = false;
            if (!items[i].valid) { inRun = false; continue; }
            if (!inRun) { runs.emplace_back(); inRun = true; }
            runs.back().push_back(items[i].entry);
        }

        // A complete loop: one unbroken run holding every entry, and the curve closes on itself
        bool wholeLoop = circular && runs.size() == 1 && runs[0].size() == items.size();

        // A wrapping curve that was only clipped: its last run continues into its first run
        if (circular && !wholeLoop && items.front().valid && items.back().valid && runs.size() >= 2) {
            runs.back().insert(runs.back().end(), runs.front().begin(), runs.front().end());
            runs.erase(runs.begin());
        }

        for (auto& run : runs) {
            // Thin out entries that are closer together than MIN_ENTRY_SPACING_DEG
            vector<KinematicEntry> thinned;
            thinned.reserve(run.size());
            for (size_t i = 0; i < run.size(); ++i) {
                if (thinned.empty() || i + 1 == run.size() || JointDistance(run[i], thinned.back()) >= MIN_ENTRY_SPACING_DEG)
                    thinned.push_back(run[i]);
            }
            if (thinned.size() < MIN_MANIFOLD_ENTRIES) continue;
            for (auto& e : thinned) e.isLoop = wholeLoop ? 1 : 0;
            manifolds[nextManifoldIndex++] = std::move(thinned);
        }
    }
}

// Records where each half-millimeter radius group (bin) starts and ends in the file.
// Uses the Bin column written by table.cpp
void Microbot::BinLocations(string filename, vector<Bins>& binArray) {
    FILE* file = fopen(filename.c_str(), "rb");
    if (!file) {
        cerr << "Error opening file: " << filename << endl;
        return;
    }
    char buffer[256];

    // Skip the header and divider lines
    if (!fgets(buffer, sizeof(buffer), file) || !fgets(buffer, sizeof(buffer), file)) {
        cerr << "Error reading header and divider lines from file: " << filename << endl;
        fclose(file);
        return;
    }

    // Initialize the starting and ending offsets to -1 (-1 means the bin is empty)
    for (size_t i = 0; i < binArray.size(); ++i) {
        binArray[i].starting_offset = -1;
        binArray[i].ending_offset = -1;
    }

    int previousBin = -1;
    streamoff lineStart = ftell(file);
    while (fgets(buffer, sizeof(buffer), file)) {
    streamoff lineEnd = ftell(file);

    double r, elbow, wrist, alpha;
    int binIndex;
    if (sscanf(buffer, "%lf %lf %lf %lf %d", &r, &elbow, &wrist, &alpha, &binIndex) == 5
    && binIndex >= 0 && binIndex < (int) binArray.size()) {
        if (binIndex != previousBin) {
            if (previousBin >= 0) {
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
        current = next;         // Update the current position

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
// Takes in joint angles in degrees as a pointer to a Jointspace struct and
// outputs the corresponding motor steps as a pointer to a Registerspace struct
void Microbot::AnglesToSteps(Jointspace &jointAngles, Registerspace &motorSteps) {
    // Convert joint angles (in degrees) to motor steps
    motorSteps.r[1] = 0; // Base motor is not used
    motorSteps.r[2] = (int)(-SHOULDER_STEPS * (jointAngles.t[2] * D2R)) / (2 * PI);
    motorSteps.r[3] = (int)(-ELBOW_STEPS * ((jointAngles.t[2] + jointAngles.t[3]) * D2R)) / (2 * PI);
    motorSteps.r[4] = (int)(-WRIST_STEPS * ((jointAngles.t[2] + jointAngles.t[3] + jointAngles.t[4]) * D2R)) / (2 * PI);
    motorSteps.r[5] = motorSteps.r[4]; // Wrist motors are the same
    motorSteps.r[6] = motorSteps.r[3]; // Gripper motor is the same as elbow motor
}

// Function to move the microbot to a desired position using the
// degrees of each joint as input. Only used in main.cpp for experimental purposes.
// The user is prompted to enter the desired angles for each joint, and the microbot
// will move to that position at the specified speed.
void Microbot::ForwardKinematicsMoveTo(int speed, Jointspace &current){
    Registerspace delta = {0};
    Jointspace next = {0};
    int repeat = 1;
    while(repeat == 1 || repeat == 2){
        if(repeat == 1){
            printf("Enter desired theta1, theta2, and theta3: \n t = ");fflush(stdout);
            scanf("%lf %lf %lf", &next.t[2], &next.t[3], &next.t[4]);
        }
        else if(repeat == 2){
            next.t[2] = SHOULDER_HOME_DEG;
            next.t[3] = ELBOW_HOME_DEG;
            next.t[4] = WRIST_HOME_DEG;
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

// Exports the full loop of kinematic entries to a CSV file for visualization in Mathematica.
// The CSV file will contain the following columns: EntryIndex, Radius, Alpha, ShoulderDeg
void Microbot::ExportFullLoopCSV(string filename, double x, double y){
    const int samples = 3600;                                  // rows per half (every 0.05 degrees of the angle s below)
    const double r = hypot(x, y);
    if (r < 1.0 || r >= MAX_RADIUS) {
        cout << "Error: Target position (" << x << ", " << y << ") is out of reach." << endl;
        return;
    }
    ofstream outFile(filename);
    if (!outFile.is_open()) {
        cerr << "Error opening file for writing: " << filename << endl;
        return;
    }
    outFile << std::fixed << std::setprecision(6);             // enough digits that the tip is reproduced to well under 0.001 mm
    outFile << "EntryIndex,Radius,Alpha,ShoulderDeg,ElbowDeg,WristDeg,StepShoulder,StepElbow,StepWrist,Branch\n";

    const double centre = atan2(y, x) * R2D;                   // direction of the tip from the shoulder
    const double kappa = (r * r + LINK3 * LINK3 - (LINK1 + LINK2) * (LINK1 + LINK2)) / (2 * r * LINK3);
    const double halfWindow = acos(max(-1.0, min(1.0, kappa))) * R2D;   // how far the hand can turn either side of the tip direction (180 = it can point anywhere)

    int entryIndex = 0;
    bool haveLast = false;
    double lastShoulder = 0, lastElbow = 0, lastWrist = 0;
    for (int branch = 0; branch < 2; ++branch) {
        for (int i = 0; i <= samples; ++i) {
            double s = (branch == 0 ? -90.0 : 90.0) + 180.0 * i / samples;   // -90..90 for the first half, 90..270 for the second
            double phi = centre + halfWindow * sin(s * D2R);                  // hand direction; sin packs the rows close together near the ends of the window
            WsConfig c;
            if (!PoseFromTip(x, y, phi, c, branch == 0 ? +1 : -1)) continue;
            if (haveLast) {
                // The second half starts where the first half ended. If that is the end of the window the pose is the same: write it once
                if (branch == 1 && i == 0 && fabs(c.e - lastElbow) < 1e-4 && fabs(remainder(c.sh - lastShoulder, 360.0)) < 1e-4 && fabs(remainder(c.w - lastWrist, 360.0)) < 1e-4) continue;
                // Keep the shoulder and wrist angles continuous from one row to the next (no jumps of 360 degrees)
                while (c.sh - lastShoulder > 180.0) c.sh -= 360.0;
                while (c.sh - lastShoulder < -180.0) c.sh += 360.0;
                while (c.w - lastWrist > 180.0) c.w -= 360.0;
                while (c.w - lastWrist < -180.0) c.w += 360.0;
            }
            haveLast = true;
            lastShoulder = c.sh; lastElbow = c.e; lastWrist = c.w;

            // The same alpha and radius the table stores: the tip's position with the shoulder at 0
            double ax = LINK1 + LINK2 * cos(c.e * D2R) + LINK3 * cos((c.e + c.w) * D2R);
            double ay = LINK2 * sin(c.e * D2R) + LINK3 * sin((c.e + c.w) * D2R);
            double deltaSE = (c.sh + c.e) * D2R, deltaSEW = (c.sh + c.e + c.w) * D2R;
            outFile << entryIndex++ << ","
                    << hypot(ax, ay) << ","
                    << atan2(ay, ax) * R2D << ","
                    << c.sh << ","
                    << c.e << ","
                    << c.w << ","
                    << (int) lround(-SHOULDER_STEPS * (c.sh * D2R) / (2 * PI)) << ","
                    << (int) lround(-ELBOW_STEPS * deltaSE / (2 * PI)) << ","
                    << (int) lround(-WRIST_STEPS * deltaSEW / (2 * PI)) << ","
                    << branch << "\n";
        }
    }
    outFile.close();
}


// EXPERIMENTAL CODE
// Same as MapWorkspace, but without the lowest-y limit
void Microbot::MapWorkspaceNoFloor(int speed){
	Registerspace zero = {0};
	SendRead(&zero);
    printf("Map the workspace of the robotic arm. Press Enter to start: ");
    fflush(stdout);
    scanf("%*[^\n]");
    getchar();

    // Set the home configuration of the robotic arm
    const WsConfig homeConfig { SHOULDER_HOME_DEG, ELBOW_HOME_DEG, WRIST_HOME_DEG };
    WsConfig at = homeConfig;
    Registerspace current = {0}, homeSteps = {0};
    {
    Jointspace home = {0, 0, SHOULDER_HOME_DEG, ELBOW_HOME_DEG, WRIST_HOME_DEG, 0, 0};
    AnglesToSteps(home, homeSteps);
    current = homeSteps;
    }

    bool stopped = false;
    bool recording = false;                   // true: remember every waypoint so it can be retraced
    vector<WsConfig> trail;
    int moveNumber = 0;

    // Moves from `at` to `to` as ONE straight joint-space move, sending absolute step targets
    auto moveTo = [&](const WsConfig& to) {
    if (stopped) return;
    double sh = to.sh, e = to.e, w = to.w;
    // lround rounds to the nearest integer
    int s0 = (int) lround(-SHOULDER_STEPS * (sh * D2R) / (2 * PI));
    int s1 = (int) lround(-ELBOW_STEPS * ((sh + e) * D2R) / (2 * PI));
    int s2 = (int) lround(-WRIST_STEPS * ((sh + e + w) * D2R) / (2 * PI));
    // In case the angles are outside the joint limits due to rounding, move them back into range
    auto angles = [&](double& E, double& W) {
        // The angles of the elbow and wrist, in degrees, for these motor steps
        double aSh = -s0 * 360.0 / SHOULDER_STEPS;
        double aSE = -s1 * 360.0 / ELBOW_STEPS;
        double aSEW = -s2 * 360.0 / WRIST_STEPS;
        E = aSE - aSh;
        W = aSEW - aSE;
    };
    double qe;  // the elbow angle in degrees
    double qw;  // the wrist angle in degrees
    // The elbow angle is adjusted to be within its limits, and the corresponding motor steps are updated accordingly.
    for (int guard = 0; guard < 4; ++guard) {
        angles(qe, qw);
        if (qe > elbow_max) {
            ++s1;
        } else if (qe < elbow_min) {
            --s1;
        } else {
            break;
        }
    }
    // The wrist angle is adjusted to be within its limits, and the corresponding motor steps are updated accordingly.
    for (int guard = 0; guard < 4; ++guard) {
        angles(qe, qw);
        if (qw > wrist_max) {
            ++s2;
        } else if (qw < wrist_min) {
            --s2;
        } else {
            break;
        }
    }
    if (s2 - WRIST_HOME_STEPS > max_wrist_steps) {         // never past the wrist motor limit (counted from home)
        std::printf("Stopped: the wrist motor would pass its step limit: %d steps from home.\n", s2 - WRIST_HOME_STEPS);
        stopped = true;
        return;
    }
    if (recording) {
        trail.push_back(to);
    }
    Registerspace delta = {0};
    delta.r[2] = s0 - current.r[2];
    delta.r[3] = s1 - current.r[3];
    delta.r[4] = s2 - current.r[4];
    delta.r[5] = delta.r[4];
    delta.r[6] = delta.r[3];
    at = to;
    if (delta.r[2] == 0 && delta.r[3] == 0 && delta.r[4] == 0) {
        return;
    }
    ++moveNumber;
    fflush(stdout);
    int reply = SendStep(speed, delta);
    if (reply < 0) {      // the microbot never reported that the move finished: stop instead of carrying on with wrong positions
        std::printf("Error: the microbot did not answer move %d, so the tracked position may be wrong.\n", moveNumber);
        stopped = true;
        return;
    }
    current.r[2] += delta.r[2];
    current.r[3] += delta.r[3];
    current.r[4] += delta.r[4];
    current.r[5] = current.r[4];
    current.r[6] = current.r[3];
 };

// Moves the tip in a straight line from where it is now to (x, y)
const double HOP_MM = 15.0;               // longest hop along the line (mm)
auto moveStraight = [&](double x, double y, double phiDeg) {
if (stopped) {
    return;
}
double x0;
double y0;
TipOf(at, x0, y0);         // the line starts where the tip is now
const double phi0 = at.sh + at.e + at.w;  // with the hand pointing the way it points now
const double dx = x - x0;
const double dy = y - y0;
const double dphi = phiDeg - phi0;
const int n = max(1, (int) ceil(hypot(dx, dy) / HOP_MM));    // number of hops
for (int i = 1; i <= n; ++i) {
    const double s = (double) i / n;         // how far along the line this hop ends (0 to 1)
    WsConfig p;
    if (!PoseFromTip(x0 + s * dx, y0 + s * dy, phi0 + s * dphi, p)) {
        printf("Stopped: (%.0f, %.0f) is out of reach.\n", x0 + s * dx, y0 + s * dy);
        stopped = true;
        return;
    }
moveTo(p);
    }
};

// Limits of the wrist motor steps before it starts to rotate the hand
const double phiLimit = -(max_wrist_steps + WRIST_HOME_STEPS) * 360.0 / WRIST_STEPS;
const double phiHold = phiLimit + 0.5;
// Where the end of the printed part is, relative to the tip, with the hand at phiHold (the part's end is the part that touches the wall)
const double partDx = -(LINK3 - PART_ALONG) * cos(phiHold * D2R) - PART_SIDE * sin(phiHold * D2R);
const double partDy = -(LINK3 - PART_ALONG) * sin(phiHold * D2R) + PART_SIDE * cos(phiHold * D2R);
// Tip x of the wall edge for the low part of the wall and the high part, 2.5 mm off the keep-out line (room for the line's small bends)
const double xLow  = KEEPOUT_X_LOW  + 2.5 - partDx;
const double xHigh = KEEPOUT_X_HIGH + 2.5 - partDx;
const double ySplit = KEEPOUT_SPLIT_Y - partDy + 3.0;     // tip height where the part's end passes the step in the wall (+3 mm above it)
// Along the bottom of the reach the shoulder stays at its negative limit and the hand stays at phiHold, so only the forearm swings.
// wallDir is the direction of the forearm when the tip reaches the wall (x = xLow); the bottom edge starts 15 degrees of swing before that.
const double wallDir = -acos((xLow - LINK1 * cos(shoulder_min * D2R) - LINK3 * cos(phiHold * D2R)) / LINK2) * R2D;
const WsConfig corner { shoulder_min, wallDir + 15.0 - shoulder_min, phiHold - wallDir - 15.0 };
const WsConfig bottom { shoulder_min, wallDir - shoulder_min, phiHold - wallDir };
// The few joint-angle corners of the notch at the top of the wall (shoulder, elbow, wrist), the last one carrying the elbow
// up until the line crosses the arc of radius 220 mm. Measured with the wall as it is now.
static const WsConfig innerNotch[] = {
    { 105.000, -126.000, -65.000 },   // tip ( 129,  -27)
    { 107.000, -125.000, -65.000 },   // tip ( 134,  -19)
    { 108.000, -126.000, -65.000 },   // tip ( 131,  -20)
    { 133.000, -133.000, -65.000 },   // tip ( 114,    7)
    { 135.000,  -96.500, -65.000 },   // tip ( 135,  176)
};
auto route = [&]() {
stopped = false;
moveNumber = 0;
at = homeConfig;
trail.clear();
recording = false;
moveTo({ shoulder_min, 0.0, 0.0 });
recording = true;
trail.push_back(at);
// B: the inner edge. Along the bottom of the reach to the wall first
if (isnan(wallDir)) {
    printf("Stopped: the wall is out of reach.\n");
    return false;
}
moveTo(corner);
moveTo(bottom);
moveStraight(xLow, ySplit, phiHold);                       // up the low part of the wall
moveStraight(xHigh, ySplit, phiHold);                      // across the step
// up the high part until the wrist reaches its own limit
{
double yStart = ySplit, yEnd = yStart; WsConfig top, pose;
for (double y = yStart; y < yStart + 400; y += 0.25) {
    if (!PoseFromTip(xHigh, y, phiHold, pose) || pose.w <= wrist_min) break;
    yEnd = y;
    top = pose;
}
    moveStraight(xHigh, yEnd, phiHold);
}
    for (const WsConfig& n : innerNotch) moveTo(n);
    recording = false;
    // retrace B back to the corner and home
    for (int i = (int) trail.size() - 2; i >= 0; --i) moveTo(trail[i]);
    moveTo(homeConfig);
    // C: the left side of the outer edge: shoulder to its positive limit, then the elbow, then the wrist
    moveTo({ shoulder_max, 0.0, 0.0 });
    moveTo({ shoulder_max, elbow_max, 0.0 });
    moveTo({ shoulder_max, elbow_max, wrist_max });
    moveTo({ -5.600, elbow_max, wrist_max });
    // E: retrace back home
    moveTo({ shoulder_max, elbow_max, wrist_max });
    moveTo({ shoulder_max, elbow_max, 0.0 });
    moveTo({ shoulder_max, 0.0, 0.0 });
    moveTo(homeConfig);
    return !stopped;
};

if (!route()) return;
 {
    Registerspace delta = {0};
    delta.r[2] = homeSteps.r[2] - current.r[2];
    delta.r[3] = homeSteps.r[3] - current.r[3];
    delta.r[4] = homeSteps.r[4] - current.r[4];
    delta.r[5] = delta.r[4];
    delta.r[6] = delta.r[3];
    if (delta.r[2] || delta.r[3] || delta.r[4]) {
        SendStep(speed, delta);
        current.r[2] = homeSteps.r[2];
        current.r[3] = homeSteps.r[3];
        current.r[4] = homeSteps.r[4];
        current.r[5] = current.r[4];
        current.r[6] = current.r[3];
    }
}
    fflush(stdout);
    printf("Workspace map finished. Ending step counts: %d %d %d\n", current.r[2], current.r[3], current.r[4]);
    Registerspace actual = {0};
    SendRead(&actual);          // prints the step counts the controller itself reports, to compare with the tracked ones
    printf("Total step change: %d %d %d %d %d\n", actual.r[2] - zero.r[2], actual.r[3] - zero.r[3], actual.r[4] - zero.r[4], actual.r[5] - zero.r[5], actual.r[6] - zero.r[6]);
}
