#include "kinematics.h"
#include <fstream>
#include <vector>
#include <array>
#include <functional>
#include <algorithm>
#include <iostream>
#include <sstream>
#include <map>
#define D2R (PI / 180.0)
#define R2D (180.0 / PI)

constexpr double MAX_JOINT_DISTANCE = 5.0; // Maximum allowed distance between consecutive joint configurations in degrees
constexpr int TRAVERSAL_STEP = 5; // The number of moves skipped every time the robot moves

const string filePath = "Kinematics/kinematic_table.txt";

// The max amount of wrist motor steps FROM HOME before the wrist starts to rotate (one wrist cable runs out and the hand turns)
// ABSOLUTE MAX IS ABOUT 830. USING 780 FOR SAFETY
int max_wrist_steps = 780;
// The wrist motor's absolute step count at home (shoulder 90, elbow 0, wrist 0): -WRIST_STEPS * 90 / 360
constexpr int WRIST_HOME_STEPS = -384;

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

// Maps the whole boundary of the region the microbot's tip can reach, as one loop, then returns home.
// "Reachable" here means: inside the joint limits, inside the wrist motor-step limit (counted from home), with the printed
// marker holder (a bar from the wrist to its end) clear of the base and of the wall under it (PartHitsBase in
// kinematics.h), and with the tip no lower than MAP_MIN_Y. Everything between the outer and the inner boundary is then
// reachable. The loop, in order:
//   A  home, shoulder alone to its negative limit, arm straight out (the outer edge, radius 491 mm)
//   B  the inner edge, drawn with moveStraight: along the floor (tip y = MAP_MIN_Y), then straight up the wall at the
//      hand angle where the wrist motor is nearly out of cable, then the small notch at the top of the wall
//   C  retrace B back to home (the arm cannot reach the top of the pocket from there without a wrist swing that
//      would mark the board), then the left side: shoulder to 135, elbow to 65, wrist to 105 (the outer edge on the left)
//   D  the top of the pocket, left to right: shoulder sweeps from 135 to -5.6 at elbow 65, wrist 105 (radius 220 mm)
//   E  retrace that back to home
// The inner edge is worked out from MAP_MIN_Y, the wall numbers (KEEPOUT_*), the part's measurements and max_wrist_steps,
// so changing MAP_MIN_Y needs no new table. Only the notch at the top of the wall (innerNotch below) is a fixed list of joint
// angles: it follows the top corner of the wall and has to be measured again if the wall's top changes.
// Before anything moves, the whole route is run once without the robot and every pose along it is checked (joint limits,
// wrist steps, base and wall, floor). If a check fails nothing moves and the failing leg is printed.
struct WsConfig { double sh, e, w; };       // shoulder, elbow, wrist in degrees
static constexpr double MAP_MIN_Y = min_yaxis;   // lowest the tip may go (mm)

// Joint angles that put the tip at (x, y) with the hand pointing phiDeg (degrees from +x). Two elbow bends do it: bend = -1
// bends the elbow negative (the one the workspace map uses), bend = +1 bends it positive. False if (x, y) is out of the arm's reach.
static bool PoseFromTip(double x, double y, double phiDeg, WsConfig& out, int bend = -1) {
    double phi = phiDeg * D2R;
    double wx = x - LINK3 * cos(phi);       // the wrist joint x coordinate
    double wy = y - LINK3 * sin(phi);       // the wrist joint y coordinate
    double c = (wx * wx + wy * wy - LINK1 * LINK1 - LINK2 * LINK2) / (2 * LINK1 * LINK2);
    if (fabs(c) > 1.0 + 1e-9) return false;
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
    double a = c.sh * D2R;
    double b = (c.sh + c.e) * D2R; 
    double h = (c.sh + c.e + c.w) * D2R;
    x = LINK1 * cos(a) + LINK2 * cos(b) + LINK3 * cos(h);
    y = LINK1 * sin(a) + LINK2 * sin(b) + LINK3 * sin(h);
}

void Microbot::MapWorkspace(int speed){
 printf("Workspace map: one loop around the reachable region. Press Enter to start: ", MAP_MIN_Y);
 fflush(stdout);
 scanf("%*[^\n]"); getchar();

    // Home is shoulder 90, elbow 0, wrist 0 (the same position main.cpp uses)
    const WsConfig homeConfig { 90.0, 0.0, 0.0 };
    WsConfig at = homeConfig;
    Registerspace current = {0};
    Registerspace homeSteps = {0};
    {
    Jointspace home = {0, 0, 90, 0, 0, 0, 0};
    AnglesToSteps(home, homeSteps);
    current = homeSteps;
    }

    bool stopped = false;
    bool dryRun = true;                       // true: only check the poses, send nothing to the robot
    bool recording = false;                   // true: remember every waypoint so it can be retraced
    vector<WsConfig> trail;
    int moveNumber = 0;

    // Moves from `at` to `to` as ONE straight joint-space move, sending absolute step targets
    auto moveTo = [&](const WsConfig& to) {
    if (stopped) return;
    double sh = to.sh, e = to.e, w = to.w;
    int s0 = (int) lround(-SHOULDER_STEPS * (sh * D2R) / (2 * PI));
    int s1 = (int) lround(-ELBOW_STEPS * ((sh + e) * D2R) / (2 * PI));
    int s2 = (int) lround(-WRIST_STEPS * ((sh + e + w) * D2R) / (2 * PI));

    auto angles = [&](double& E, double& W) {
    double aSh = -s0 * 360.0 / SHOULDER_STEPS, aSE = -s1 * 360.0 / ELBOW_STEPS, aSEW = -s2 * 360.0 / WRIST_STEPS;
    E = aSE - aSh; W = aSEW - aSE;
    };
    double qe, qw;
    for (int guard = 0; guard < 4; ++guard) {
        angles(qe, qw); 
        if (qe > elbow_max) {
            ++s1; 
        } else if (qe < elbow_min) {
            --s1; 
        } else break; 
    }
    // (fewer elbow steps = larger angle, because motor steps count the other way)
    for (int guard = 0; guard < 4; ++guard) { angles(qe, qw); if (qw > wrist_max) ++s2; else if (qw < wrist_min) --s2; else break; }
    if (s2 - WRIST_HOME_STEPS > max_wrist_steps) {         // never past the wrist motor limit (counted from home)
    printf("Stopped: the wrist motor would pass its step limit (leg %d, to shoulder %.1f elbow %.1f wrist %.1f).\n", moveNumber + 1, to.sh, to.e, to.w);
    stopped = true; return;
    }
    if (recording) trail.push_back(to);
    if (dryRun) {
    // check the straight joint-space line to this waypoint, pose by pose
    ++moveNumber;
    for (int k = 0; k <= 60; ++k) {
        double t = k / 60.0, ph = at.sh + t * (to.sh - at.sh), pe = at.e + t * (to.e - at.e), pw = at.w + t * (to.w - at.w);
        double tx, ty; TipOf({ ph, pe, pw }, tx, ty);
        const char* why = nullptr;
        if (ph < shoulder_min - 0.5 || ph > shoulder_max + 0.5 || pe < elbow_min - 0.5 || pe > elbow_max + 0.5 || pw < wrist_min - 0.5 || pw > wrist_max + 0.5) why = "a joint limit";
        else if (PartHitsBase(ph, pe, pw)) why = "the base or wall";
        else if (ty < MAP_MIN_Y) why = "the floor";
        if (why) {
        printf("Route check failed: move %d would reach %s (shoulder %.1f elbow %.1f wrist %.1f, tip %.0f %.0f). Nothing was moved.\n", moveNumber, why, ph, pe, pw, tx, ty);
        stopped = true; return;
        }
    }
    at = to;
    return;
    }
    Registerspace delta = {0};
    delta.r[2] = s0 - current.r[2];
    delta.r[3] = s1 - current.r[3];
    delta.r[4] = s2 - current.r[4];
    delta.r[5] = delta.r[4];
    delta.r[6] = delta.r[3];
    at = to;
    if (delta.r[2] == 0 && delta.r[3] == 0 && delta.r[4] == 0) return;
    printf("Move %d: shoulder %.1f elbow %.1f wrist %.1f | steps %d %d %d | wrist steps from home %d\n", ++moveNumber, to.sh, to.e, to.w, delta.r[2], delta.r[3], delta.r[4], s2 - WRIST_HOME_STEPS);
    fflush(stdout);
    int reply = SendStep(speed, delta);
    if (reply < 0) {      // the microbot never reported that the move finished: stop instead of carrying on with wrong positions
    printf("Stopped: the microbot did not answer move %d, so the tracked position may be wrong.\n", moveNumber);
    stopped = true; return;
    }
    current.r[2] += delta.r[2]; current.r[3] += delta.r[3]; current.r[4] += delta.r[4];
    current.r[5] = current.r[4]; current.r[6] = current.r[3];
 };

 // Moves the tip in a straight line from where it is now to (x, y), turning the hand smoothly to phiDeg on the way.
 // Joint-space moves are curved in tip space, so the line is cut in halves until each piece stays within STRAIGHT_TOL mm of it.
 const double STRAIGHT_TOL = 1.5;
 struct Pt { double x, y, phi; };
 std::function<void(const Pt&, const Pt&, const WsConfig&, const WsConfig&, int)> piece =
  [&](const Pt& a, const Pt& b, const WsConfig& ca, const WsConfig& cb, int depth) {
   if (stopped) return;
   bool straightEnough = true;
   for (double t : { 0.25, 0.5, 0.75 }) {
    WsConfig c { ca.sh + t * (cb.sh - ca.sh), ca.e + t * (cb.e - ca.e), ca.w + t * (cb.w - ca.w) };
    double x, y; TipOf(c, x, y);
    if (hypot(x - (a.x + t * (b.x - a.x)), y - (a.y + t * (b.y - a.y))) > STRAIGHT_TOL) straightEnough = false;
   }
   if (straightEnough || depth >= 8) { moveTo(cb); return; }
   Pt m { (a.x + b.x) / 2, (a.y + b.y) / 2, (a.phi + b.phi) / 2 };
   WsConfig cm;
   if (!PoseFromTip(m.x, m.y, m.phi, cm)) { printf("Stopped: (%.0f, %.0f) is out of reach.\n", m.x, m.y); stopped = true; return; }
   piece(a, m, ca, cm, depth + 1);
   piece(m, b, cm, cb, depth + 1);
  };
 auto moveStraight = [&](double x, double y, double phiDeg) {
  if (stopped) return;
  Pt a; TipOf(at, a.x, a.y); a.phi = at.sh + at.e + at.w;
  Pt b { x, y, phiDeg };
  WsConfig cb;
  if (!PoseFromTip(x, y, phiDeg, cb)) { printf("Stopped: (%.0f, %.0f) is out of reach.\n", x, y); stopped = true; return; }
  piece(a, b, at, cb, 0);
 };

 // ---- The inner edge, from the settings -------------------------------------------------------------------
 // Hand angle that uses the wrist motor right up to max_wrist_steps (counted from home), and a little less to stay off it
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

 auto route = [&](bool dry) {
  dryRun = dry; stopped = false; moveNumber = 0; at = homeConfig; trail.clear(); recording = false;
  // A
  moveTo({ shoulder_min, 0.0, 0.0 });
  recording = true; trail.push_back(at);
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
    yEnd = y; top = pose;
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
  // D: the top of the pocket, left to right (radius 220 mm), stopping where the right edge stopped (the shoulder angle that
  //    points the tip the same way as the right edge's end is -4.6; it goes 1 degree (about 4 mm) further so the lines meet)
  moveTo({ -5.600, elbow_max, wrist_max });
  // E: retrace back home
  moveTo({ shoulder_max, elbow_max, wrist_max });
  moveTo({ shoulder_max, elbow_max, 0.0 });
  moveTo({ shoulder_max, 0.0, 0.0 });
  moveTo(homeConfig);
  return !stopped;
 };

 if (!route(true)) return;                 // the check run: nothing has moved
 printf("Route check passed (%d moves).\n", moveNumber);
 if (!route(false)) return;
 {   // land exactly on the home step counts main.cpp uses (they are truncated, mine are rounded)
  Registerspace delta = {0};
  delta.r[2] = homeSteps.r[2] - current.r[2]; delta.r[3] = homeSteps.r[3] - current.r[3]; delta.r[4] = homeSteps.r[4] - current.r[4];
  delta.r[5] = delta.r[4]; delta.r[6] = delta.r[3];
  if (delta.r[2] || delta.r[3] || delta.r[4]) {
   SendStep(speed, delta);
   current.r[2] = homeSteps.r[2]; current.r[3] = homeSteps.r[3]; current.r[4] = homeSteps.r[4]; current.r[5] = current.r[4]; current.r[6] = current.r[3];
  }
 }
 fflush(stdout);
 printf("Workspace map finished. Tracked steps: %d %d %d\n", current.r[2], current.r[3], current.r[4]);
 Registerspace actual = {0};
 SendRead(&actual);          // prints the step counts the controller itself reports, to compare with the tracked ones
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

	printf("Enter desired x, y position: \n t = ");fflush(stdout);
	scanf("%lf %lf", &next.x, &next.y);

	if (next.y < min_yaxis) {
	cout << "Error: Target y position (" << next.y << ") is out of reach." << endl;
	return;
	}

 ShoulderKinematics(next.x, next.y, binArray, manifolds);

 // Prompt the user to choose a manifold to traverse
 int manifoldChosen = ChooseManifold(manifolds);
 if (manifoldChosen < 0) {
 cout << "No reachable manifold at (" << next.x << ", " << next.y << ")." << endl;
 return;
 }
 OrientManifold(manifolds[manifoldChosen], current);

 double manifoldLength = 0;

 // Calibration pauses: with CALIBRATION_PAUSES defined, the arm stops at evenly spaced entries so the real tip
 // position can be read against a ruler. Each stop prints the commanded angles in the format calfit.py expects.
 vector<int> pauseAt;
#ifdef CALIBRATION_PAUSES
 {
 const int pauses = 6;
 int last = ((int) manifolds[manifoldChosen].size() - 1) / TRAVERSAL_STEP * TRAVERSAL_STEP;
 for (int k = 0; k < pauses; ++k) pauseAt.push_back(((last * k) / (pauses - 1)) / TRAVERSAL_STEP * TRAVERSAL_STEP);
 }
#endif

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
 // (measured against the entry the arm actually came from, TRAVERSAL_STEP entries back)
 if (i != 0){
 manifoldLength += JointDistance(manifolds[manifoldChosen][i], manifolds[manifoldChosen][i - TRAVERSAL_STEP]);
 }

 // Send the step command to the microbot
 SendStep(speed, delta);

 // Update the current steps to the new position
 current.r[2] += delta.r[2];
 current.r[3] += delta.r[3];
 current.r[4] += delta.r[4];
 current.r[5] = current.r[4];
 current.r[6] = current.r[3];

 if (std::find(pauseAt.begin(), pauseAt.end(), i) != pauseAt.end()) {
 const KinematicEntry& k = manifolds[manifoldChosen][i];
 printf("CAL %.4f %.4f %.4f %.2f %.2f   <- measure the tip, add dx dy (mm), then press Enter\n",
 k.shoulderDeg, k.elbowDeg, k.wristDeg, next.x, next.y);
 fflush(stdout);
 scanf("%*[^\n]"); getchar(); // wait for Enter
 }
 }

	fflush(stdout);
 printf("Program successfully exited. Total manifold distance: %f\n", manifoldLength);
}

// Prompts the user to choose a manifold to traverse and returns the chosen manifold key (zero-indexed),
// or -1 if there is nothing to choose
int Microbot::ChooseManifold(map<int, vector<KinematicEntry>>& manifolds) {
 cout << "There are " << manifolds.size() << " manifolds." << endl;
 if (manifolds.empty()) return -1;

 int manifoldNumber = 1;
 for (auto it = manifolds.begin(); it != manifolds.end(); ++it) {
 const auto& currentBranch = it->second;
 // The table marks whether a manifold is a complete loop or an open string
 string type = currentBranch.front().isLoop ? "loop" : "string";
 cout << "Manifold " << manifoldNumber << " has " << currentBranch.size() << " entries: " << type << endl;
 ++manifoldNumber;
 }

 int manifoldChosen = 0;
 while (true) {
 printf("Enter the manifold number you wish to traverse: ");fflush(stdout);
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

 // Export the collected kinematic entries to a CSV file for use in Mathematica
 ExportManifoldCSV("Manifold.csv", x, y, manifolds);
 }

// Entries shorter than this are discarded (a sliver left over where a joint limit clips a manifold)
constexpr size_t MIN_MANIFOLD_ENTRIES = 2;

// After correction, entries closer together than this (joint distance in degrees) are thinned out.
// The table has about 1.8 million entries, so a manifold has far more points than the arm needs;
// 0 keeps every entry.
#ifndef MIN_ENTRY_SPACING_DEG
#define MIN_ENTRY_SPACING_DEG 0.25
#endif

// Table entries sit in a thin band around the manifold at a radius, each at its own actual radius.
// This moves an entry's elbow and wrist angles to the exact target radius by Newton steps along the
// gradient of the radius, which is the shortest move onto the target manifold. Returns false if the
// entry cannot be corrected (flat spot of the radius function, or the move is unreasonably large).
static bool RefineToRadius(KinematicEntry& entry, double targetR) {
 double e = entry.elbowDeg * D2R, w = entry.wristDeg * D2R;
 double startE = e, startW = w;
 double x = 0, y = 0, r = 0;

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
    double elbowDeg, wristDeg;
    double t;                   // position along its manifold (ManifoldPosition in kinematics.h)
    bool valid;                 // inside every joint and motor limit
    KinematicEntry entry;
};

// A jump bigger than this (degrees, elbow/wrist plane) between neighbours in manifold order means the curve
// left the reachable region in between, so the two sides are separate runs
constexpr double RUN_BREAK_DEG = 3.0;

// Collects the manifolds of one radius bin that the arm can actually reach at the target radius.
// The table is just the candidates: every elbow/wrist step combination whose radius falls in this bin. Each one sits in a
// thin band around the manifold, at its own actual radius, so:
//   1. each entry is moved onto the exact target radius (RefineToRadius),
//   2. ManifoldPosition says which manifold it is on and where along it (closed form, see kinematics.h),
//   3. each manifold's entries are sorted by that position,
//   4. the sorted entries are cut into runs wherever an entry is outside a limit or the curve jumps (it left the table), and
//   5. if the curve wraps around (position 360 meets position 0), its last run is joined to its first.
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

    vector<OrderItem> onManifold[2];       // at most two manifolds at a radius (see ManifoldPosition)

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

        ManifoldSpot spot = ManifoldPosition(entry.elbowDeg, entry.wristDeg, entry.alpha, targetR);
        onManifold[spot.which].push_back({ entry.elbowDeg, entry.wristDeg, spot.t, isValid, entry });
    }

    int nextManifoldIndex = 0;
    for (vector<OrderItem>& items : onManifold) {
        if (items.size() < 2) continue;
        // The table already stores each bin in this order, and moving entries onto the exact radius only swaps a few
        // neighbours, so an insertion sort (fast on nearly sorted data) is all that is needed
        for (size_t i = 1; i < items.size(); ++i) {
            OrderItem moving = items[i];
            size_t j = i;
            for (; j > 0 && items[j - 1].t > moving.t; --j) items[j] = items[j - 1];
            items[j] = moving;
        }

        // Does the end of the sequence touch its start? (a closed curve, or one that passes through the fold)
        bool circular = hypot(items.front().elbowDeg - items.back().elbowDeg, items.front().wristDeg - items.back().wristDeg) <= RUN_BREAK_DEG;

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
// Uses the Bin column written by table.cpp instead of recomputing it from the (rounded) radius.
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
 printf("Enter desired theta1, theta2, and theta3: \n t = ");fflush(stdout);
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
