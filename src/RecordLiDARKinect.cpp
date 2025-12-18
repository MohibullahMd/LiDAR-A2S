/*
  Program for recording human motion using dual-layer LiDAR and Kinect v2
  and displaying 3D skeletons in real time using OpenGL (GLUT).

  Main functions:
  - Acquire data from four Hokuyo URG 2D LiDAR sensors
  - Acquire color and depth images from Kinect v2
  - Visualize 3D skeletons with OpenGL (front and side views)
  - Visualize 2D LiDAR scans with OpenCV
  - Record images, skeleton coordinates, and LiDAR data to disk

  Library versions:
    - OpenCV:       4.8.1
    - freeglut:     3.6.0
    - urg_library:  1.2.7
*/

#define _CRT_SECURE_NO_WARNINGS  // Disable MSVC security warnings for old CRT functions
// ======================================================== =
// Privacy control: RGB images are used internally ONLY
// Set to 1 to save RGB images (NOT for public release)
// Set to 0 to completely disable RGB saving
// =========================================================
#define SAVE_RGB_INTERNAL 0

#include <experimental/filesystem>
#include <iostream>
#include <string>
#include <chrono>
#include <sstream>
#include <fstream>
#include <vector>
#include <mutex>   // For thread-safe access to skeleton data
#include <map>     // For std::map used with trackedSkeletons

// C standard libraries
#include <stdio.h>
#include <time.h>
#include <stdlib.h>
#include <sys/stat.h>

#include <GL/glut.h>  // OpenGL GLUT library

// Libraries for LiDAR operation
#include "aurglib.h"
#include "opencv2/core/core_c.h"
#include "opencv2/imgproc/types_c.h"
#include "opencv2/imgproc/imgproc_c.h"

// Kinect skeleton / image processing and 3D display
#include "KinectGeneral_v2.h"
#include "Dissper3D/Dispper3D.h"

using namespace std;
namespace fs = std::experimental::filesystem;

#define PI 3.14159265

// Image dimensions for LiDAR visualization
#define IMAGEWIDTH    700    // Normal image size: 640
#define IMAGEHEIGHT   700    // Normal image size: 640

// Serial port numbers for LiDAR communication (adapt to your environment)
#define COM_NO       "COM12"
#define COM_NO2      "COM11"
#define COM_NO3      "COM13"
#define COM_NO4      "COM14"

// =================================================================================
// Global variables for OpenGL / skeleton visualization
// =================================================================================

// OpenGL window handles
int glutWindowHandle_Front = 0;
int glutWindowHandle_Side = 0;

// Mutex for thread-safe access to skeleton data
std::mutex skeletonMutex;

// Map of tracked skeletons: bodyIndex -> vector of joints
std::map<int, std::vector<Joint>> trackedSkeletons;

// Colors for drawing each body in OpenGL (RGB order)
float skeletonColors[BODY_COUNT][3] = {
    { 1.0f, 0.0f, 0.0f }, // Red
    { 0.0f, 1.0f, 0.0f }, // Green
    { 0.0f, 0.0f, 1.0f }, // Blue
    { 1.0f, 1.0f, 0.0f }, // Yellow
    { 1.0f, 0.0f, 1.0f }, // Magenta
    { 0.0f, 1.0f, 1.0f }  // Cyan
};

// Application state
KinectGeneral_v2 kinect;
aurglib lrs, lrs2, lrs3, lrs4;
bool isDispCaptured = true;     // If true, show OpenCV display windows
int pnum = 120;                 // Person ID (directory number)
int filenum = 1;                // File index (recording index)
bool isRecording = false;       // Recording flag
bool skipSkeletonDrawing = false;  // Used to skip drawing right after reset
static int frame_count = 0;     // Number of frames recorded in current session

// OpenCV image matrices
cv::Mat SvideoImg, SdepthImg, SinfraredImg, RdepthImg, RirImg;
cv::Mat SvideoImgDisp;           // Color image (BGR) for display
cv::Mat lidar1Combined, lidar2Combined;
std::vector<cv::Mat> SvideoImgSeq, SdepthImgSeq, SvideoImgDispSeq, skeletonBlackSeq;

// Timing information
std::chrono::system_clock::time_point app_start_time, last_update_time;

// Connection information for each joint (global scope)
// Defines which joint pairs are connected by bones
const std::vector<std::pair<int, int>> CONNECTIONS = {
    {0, 1}, {1, 20}, {20, 2}, {2, 3},
    {20, 4}, {4, 5}, {5, 6}, {6, 7}, {7, 21}, {6, 22},
    {20, 8}, {8, 9}, {9, 10}, {10, 11}, {11, 23}, {10, 24},
    {0, 12}, {12, 13}, {13, 14}, {14, 15},
    {0, 16}, {16, 17}, {17, 18}, {18, 19}
};
// =================================================================================
// End of global variables
// =================================================================================


// =================================================================================
// Output path and directory-related variables
// =================================================================================
std::string outputDir;
std::string outputDirLiadr1;
std::string outputDirLiadr2;
std::string outputDirSkeleton3d;
std::string outputDirSkeleton3dImage;
std::string fnumber, pnumber;

#if SAVE_RGB_INTERNAL
std::string outputDirColor;
#endif

fs::path outputDirPath;
fs::path outputDirLiadr1Path;
fs::path outputDirLiadr2Path;
fs::path outputDirSkeleton3dPath;
fs::path outputDirSkeleton3dImagePath;

#if SAVE_RGB_INTERNAL
fs::path outputDirColorPath;
#endif


// ---------------------------------------------------------------------------------
// Function to set all output directory paths based on person number and file number
// ---------------------------------------------------------------------------------
void setOutputDirectoryPath(std::string pnumber, std::string fnumber) {

    outputDir = ".\\data/person" + pnumber + "/" + fnumber;

    outputDirLiadr1 = outputDir + "/lidar1_text/";
    outputDirLiadr2 = outputDir + "/lidar2_text/";
    outputDirSkeleton3d = outputDir + "/skeleton3d_text/";
    outputDirSkeleton3dImage = outputDir + "/skeleton3d_image/";

#if SAVE_RGB_INTERNAL
    outputDirColor = outputDir + "/color_image/";
#endif

    // Convert to absolute paths
    outputDirPath = fs::absolute(outputDir);
    outputDirLiadr1Path = fs::absolute(outputDirLiadr1);
    outputDirLiadr2Path = fs::absolute(outputDirLiadr2);
    outputDirSkeleton3dPath = fs::absolute(outputDirSkeleton3d);
    outputDirSkeleton3dImagePath = fs::absolute(outputDirSkeleton3dImage);

#if SAVE_RGB_INTERNAL
    outputDirColorPath = fs::absolute(outputDirColor);
#endif
}


// ---------------------------------------------------------------------------------
// Create all necessary output directories if they do not yet exist
// ---------------------------------------------------------------------------------
void createOutputDirectory() {

    if (!fs::exists(outputDirPath)) {

        fs::create_directories(outputDirPath);
        fs::create_directories(outputDirLiadr1Path);
        fs::create_directories(outputDirLiadr2Path);
        fs::create_directories(outputDirSkeleton3dPath);
        fs::create_directories(outputDirSkeleton3dImagePath);

#if SAVE_RGB_INTERNAL
        fs::create_directories(outputDirColorPath);
#endif

        printf("directory created: %s\n", outputDirPath.string().c_str());
    }
}



// ---------------------------------------------------------------------------------
// Create 3-digit recording index string (e.g., 1 -> "001")
// ---------------------------------------------------------------------------------
void createFnumber(int filenum) {
    char _baseName[1024];
    sprintf(_baseName, "%03d", filenum);
    fnumber = _baseName;
}

// ---------------------------------------------------------------------------------
// Create 3-digit person index string (e.g., 120 -> "120")
// ---------------------------------------------------------------------------------
void createPnumber(int pnum) {
    char _baseName[1024];
    sprintf(_baseName, "%03d", pnum);
    pnumber = _baseName;
}

// =================================================================================
// OpenGL drawing functions
// =================================================================================

// Draw XYZ axes at the origin in OpenGL
void drawAxes(float length) {
    glLineWidth(2.0f);
    glBegin(GL_LINES);
    // X-axis (red)
    glColor3f(1.0f, 0.0f, 0.0f);
    glVertex3f(0.0f, 0.0f, 0.0f);
    glVertex3f(length, 0.0f, 0.0f);
    // Y-axis (green)
    glColor3f(0.0f, 1.0f, 0.0f);
    glVertex3f(0.0f, 0.0f, 0.0f);
    glVertex3f(0.0f, length, 0.0f);
    // Z-axis (blue)
    glColor3f(0.0f, 0.0f, 1.0f);
    glVertex3f(0.0f, 0.0f, 0.0f);
    glVertex3f(0.0f, 0.0f, length);
    glEnd();
}

// Draw a single 3D skeleton (all joints + bones) in OpenGL
void drawSkeleton(const std::vector<Joint>& joints, const float color[3]) {
    if (joints.empty()) return;

    // Set skeleton color
    glColor3fv(color);

    // Draw joints as points
    glPointSize(8.0f);
    glBegin(GL_POINTS);
    for (const auto& joint : joints) {
        if (joint.TrackingState == TrackingState_Tracked) {
            glVertex3f(joint.Position.X, joint.Position.Y, joint.Position.Z);
        }
    }
    glEnd();

    // Draw bones as lines between connected joints
    glLineWidth(5.0f);
    glBegin(GL_LINES);
    for (const auto& bone : CONNECTIONS) {
        const auto& startJoint = joints[bone.first];
        const auto& endJoint = joints[bone.second];

        if (startJoint.TrackingState == TrackingState_Tracked &&
            endJoint.TrackingState == TrackingState_Tracked) {
            glVertex3f(startJoint.Position.X, startJoint.Position.Y, startJoint.Position.Z);
            glVertex3f(endJoint.Position.X, endJoint.Position.Y, endJoint.Position.Z);
        }
    }
    glEnd();
}

// Draw all tracked skeletons currently stored in trackedSkeletons
void drawSkeletons() {
    std::lock_guard<std::mutex> lock(skeletonMutex);
    if (trackedSkeletons.empty()) return;

    for (const auto& pair : trackedSkeletons) {
        int bodyIndex = pair.first;
        const auto& joints = pair.second;
        drawSkeleton(joints, skeletonColors[bodyIndex % BODY_COUNT]);
    }
}

// Initialize basic OpenGL state
void initGL() {
    glClearColor(0.1f, 0.1f, 0.1f, 1.0f); // Dark gray background
    glEnable(GL_DEPTH_TEST);
}

// GLUT reshape callback: adjust viewport and projection
void reshape(int w, int h) {
    if (h == 0) h = 1;
    glViewport(0, 0, w, h);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    gluPerspective(45.0, (double)w / h, 0.1, 100.0);
    glMatrixMode(GL_MODELVIEW);
}

// Display callback for the "front view" OpenGL window
void displayFront() {
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glLoadIdentity();
    // Camera placed in +Z direction, looking toward origin
    gluLookAt(0.0, 0.5, 3.5, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0);
    drawAxes(0.5f); // Draw axes
    drawSkeletons();
    glutSwapBuffers();
}

// Display callback for the "left side view" OpenGL window
void displaySide() {
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glLoadIdentity();
    // Camera placed in +X direction, looking toward origin
    gluLookAt(3.5, 0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0);
    drawAxes(0.5f); // Draw axes
    drawSkeletons();
    glutSwapBuffers();
}
// =================================================================================
// End of OpenGL drawing functions
// =================================================================================


// =================================================================================
// Main application update (registered as GLUT idle function)
//  - Acquire LiDAR data
//  - Acquire Kinect frames and skeletons
//  - Draw 2D skeleton on black background
//  - Show OpenCV windows
//  - Trigger OpenGL redraw
//  - Handle keyboard events (through OpenCV window)
//  - Handle recording and saving of data
// =================================================================================

void update() {
    // Time measurement for potential use/debugging
    auto ct = std::chrono::system_clock::now();
    last_update_time = ct;

    // ----- LiDAR processing -----
    int URG_Distance[1080], URG_Distance2[1080], URG_Distance3[1080], URG_Distance4[1080];
    lrs.getDist(URG_Distance);
    lrs2.getDist(URG_Distance2);
    lrs3.getDist(URG_Distance3);
    lrs4.getDist(URG_Distance4);

    // Parameters for simple 2D projection of LiDAR points onto an image
    double Scale = 0.1f;
    int OffsetX = IMAGEWIDTH / 2;
    int OffsetY = IMAGEHEIGHT * 3 / 4;
    double sinVal[1080], cosVal[1080];

    // Precompute sin and cos for each angle index
    for (int i = 0; i < 1080; ++i) {
        double theta = i / 1080.0 * 3 * M_PI / 2 - M_PI / 4;
        sinVal[i] = sin(theta);
        cosVal[i] = cos(theta);
    }

    // Draw combined LiDAR view (first pair)
    lidar1Combined = cv::Mat(IMAGEHEIGHT, IMAGEWIDTH, CV_8UC3, cv::Scalar(255, 255, 255));
    for (int j = 0; j < 1080; ++j) {
        int x = -::round(URG_Distance2[j] * Scale * cosVal[j]) + OffsetX;
        int y = -::round(URG_Distance2[j] * Scale * sinVal[j]) + OffsetY;
        cv::circle(lidar1Combined, cv::Point(x, y), 1, CV_RGB(0, 0, 255), -1, 8); // Blue points
    }
    for (int j = 0; j < 1080; ++j) {
        int x = ::round(URG_Distance[j] * Scale * cosVal[j]) + OffsetX;
        int y = -::round(URG_Distance[j] * Scale * sinVal[j]) + OffsetY;
        cv::circle(lidar1Combined, cv::Point(x, y), 1, CV_RGB(255, 0, 0), -1, 8); // Red points
    }

    // Draw combined LiDAR view (second pair)
    lidar2Combined = cv::Mat(IMAGEHEIGHT, IMAGEWIDTH, CV_8UC3, cv::Scalar(255, 255, 255));
    for (int j = 0; j < 1080; ++j) {
        int x = -::round(URG_Distance4[j] * Scale * cosVal[j]) + OffsetX;
        int y = -::round(URG_Distance4[j] * Scale * sinVal[j]) + OffsetY;
        cv::circle(lidar2Combined, cv::Point(x, y), 1, CV_RGB(0, 0, 255), -1, 8);
    }
    for (int j = 0; j < 1080; ++j) {
        int x = ::round(URG_Distance3[j] * Scale * cosVal[j]) + OffsetX;
        int y = -::round(URG_Distance3[j] * Scale * sinVal[j]) + OffsetY;
        cv::circle(lidar2Combined, cv::Point(x, y), 1, CV_RGB(255, 0, 0), -1, 8);
    }

    // ----- Kinect processing -----
    // Acquire color, depth, and infrared frames from Kinect
    kinect.CheckCameraInput(SvideoImg, SdepthImg, SinfraredImg);

    // Flip color image horizontally and convert BGRA -> BGR for display
    cv::flip(SvideoImg, SvideoImg, 1);
    cv::cvtColor(SvideoImg, SvideoImgDisp, cv::COLOR_BGRA2BGR);

    // Acquire 3D skeletons and store them in the global map (thread-safe)
    {
        std::lock_guard<std::mutex> lock(skeletonMutex);
        trackedSkeletons = kinect.GetAllTrackedSkeletons();
    }

    // ----- Draw 2D skeleton on black background -----
    std::vector<cv::Point> skeleton2d(JointType_Count);
    cv::Mat skeletonBlack = cv::Mat(SvideoImgDisp.size(), CV_8UC3, cv::Scalar(0, 0, 0));

    if (!skipSkeletonDrawing) {
        // Colors for different tracked bodies
        std::vector<cv::Scalar> personColors = {
            cv::Scalar(255, 0, 0),   // Blue in BGR
            cv::Scalar(0, 255, 0),   // Green
            cv::Scalar(0, 0, 255),   // Red
            cv::Scalar(255, 255, 0), // Cyan
            cv::Scalar(255, 0, 255), // Magenta
            cv::Scalar(0, 255, 255)  // Yellow
        };

        for (int bodyIndex = 0; bodyIndex < BODY_COUNT; bodyIndex++) {
            if (kinect.GetSkeleton2d(bodyIndex, skeleton2d)) {
                cv::Scalar color = personColors[bodyIndex % personColors.size()];
                std::vector<cv::Point> pts(JointType_Count);

                // Convert skeleton joint coordinates to display coordinates
                for (int joint = 0; joint < JointType_Count; joint++) {
                    pts[joint] = cv::Point(
                        (SvideoImg.cols / 2) - skeleton2d[joint].x / 2,
                        skeleton2d[joint].y / 2
                    );
                    // Draw joint on black image and on the color display
                    cv::circle(skeletonBlack, pts[joint], 5, color, -1);
                    cv::circle(SvideoImgDisp, pts[joint], 5, color, -1);
                }
                // Draw bones (connections) on both images
                for (auto const& conn : CONNECTIONS) {
                    cv::line(skeletonBlack, pts[conn.first], pts[conn.second], color, 2);
                    cv::line(SvideoImgDisp, pts[conn.first], pts[conn.second], color, 2);
                }
            }
        }
    }
    else {
        // After a reset, skip skeleton drawing for one frame
        skipSkeletonDrawing = false;
    }

    // ----- OpenCV window display -----
    if (isDispCaptured) {
        #if SAVE_RGB_INTERNAL
            cv::imshow("Color_Image", SvideoImgDisp);
        #endif

            cv::imshow("lidar1", lidar1Combined);
            cv::imshow("lidar2", lidar2Combined);
            // cv::imshow("skeleton3d_image_black_demo", skeletonBlack);
    }

    // ----- Request redraw for OpenGL windows -----
    glutSetWindow(glutWindowHandle_Front);
    glutPostRedisplay();
    glutSetWindow(glutWindowHandle_Side);
    glutPostRedisplay();

    // ----- Keyboard input (from OpenCV window) -----
    int c = cv::waitKey(1);
    if (c == 'q') {
        // Quit program
        printf("q: Exiting the program\n");
        kinect.Stop();
        exit(0);
    }
    else if (c == 's') {
        // Start recording
        if (!isRecording) {
            isRecording = true;
            frame_count = 0;
            printf("s: Recording started\n");
        }
    }
    else if (c == 'w') {
        // Stop recording and write data to disk
        if (isRecording) {
            isRecording = false;
            printf("w: Recording stopped\n");
            setOutputDirectoryPath(to_string(pnum), fnumber);
            createOutputDirectory();
            for (int i = 0; i < SvideoImgSeq.size(); ++i) {
                char baseNameCStr[1024];
                sprintf(baseNameCStr, "%04d", i);
                std::string baseName(baseNameCStr);

                #if SAVE_RGB_INTERNAL
                            cv::imwrite(
                                (outputDirColorPath / (baseName + "_color.png")).string(),
                                 SvideoImgSeq[i]
                             );
                #endif

                            cv::imwrite(
                               (outputDirSkeleton3dImagePath / (baseName + "_skel_black.png")).string(),
                                skeletonBlackSeq[i]
                            );
            }
            printf("Writing to person%03d\\%s completed\n", pnum, fnumber.c_str());

            // Clear recorded sequences
            SvideoImgSeq.clear();
            SdepthImgSeq.clear();
            SvideoImgDispSeq.clear();
            skeletonBlackSeq.clear();
            filenum++;
            createFnumber(filenum);
        }
    }
    else if (c == 'r') {
        // Reset skeleton data and clear sequences
        kinect.ResetSkeletonData();
        SvideoImgSeq.clear();
        SdepthImgSeq.clear();
        SvideoImgDispSeq.clear();
        skeletonBlackSeq.clear();
        skipSkeletonDrawing = true;
        std::cout << "Skeleton data reset." << std::endl;
    }
    // ... Other keys (d, f, t, p, b) can be implemented here if needed ...

    // ----- Recording process -----
    if (isRecording) {
        // Ensure output directories exist
        setOutputDirectoryPath(to_string(pnum), fnumber);
        createOutputDirectory();

        // Store current frame and 2D skeleton visualization
        #if SAVE_RGB_INTERNAL
                SvideoImgSeq.push_back(SvideoImgDisp.clone());
        #endif
                skeletonBlackSeq.push_back(skeletonBlack.clone());

        // Save 3D skeleton data to text file
        std::vector<Joint> skeleton3d_joints;
        std::vector<cv::Point3f> cskeleton3d(JointType_Count);
        char baseNameCStr[1024];
        sprintf(baseNameCStr, "%04d", frame_count);
        std::string baseName(baseNameCStr);
        std::ofstream fout_skeleton3d(outputDirSkeleton3dPath / (baseName + "_skeleton3d.txt"));

        for (int bodyIndex = 0; bodyIndex < BODY_COUNT; ++bodyIndex) {
            if (kinect.GetSkeleton3d(bodyIndex, skeleton3d_joints)) {
                fout_skeleton3d << "body," << bodyIndex << std::endl;
                for (int j = 0; j < JointType_Count; ++j) {
                    fout_skeleton3d << j << ","
                        << skeleton3d_joints[j].Position.X << ","
                        << skeleton3d_joints[j].Position.Y << ","
                        << skeleton3d_joints[j].Position.Z << std::endl;
                }
            }
        }
        frame_count++;
    }
}


// =================================================================================
// Application initialization
//  - Initialize filenames and paths
//  - Allocate OpenCV matrices
//  - Create OpenCV windows
//  - Initialize Kinect and LiDAR devices
// =================================================================================

void initialize() {
    createFnumber(filenum);
    createPnumber(pnum);
    setOutputDirectoryPath(pnumber, fnumber);

    // Kinect v2 resolution settings
    int color_width = 1920 / 2;
    int color_height = 1080 / 2;
    int depth_width = 512;
    int depth_height = 424;

#if SAVE_RGB_INTERNAL
    // Allocate RGB image matrices (internal use only)
    SvideoImg = cv::Mat(cv::Size(color_width, color_height), CV_8UC4);
    SvideoImgDisp = cv::Mat(cv::Size(color_width, color_height), CV_8UC3);
#endif

    // Allocate depth / IR matrices (always used)
    SdepthImg = cv::Mat(cv::Size(depth_width, depth_height), CV_16UC1);
    SinfraredImg = cv::Mat(cv::Size(depth_width, depth_height), CV_16UC1);
    RdepthImg = cv::Mat(cv::Size(color_width, color_height), CV_16UC1);
    RirImg = cv::Mat(cv::Size(color_width, color_height), CV_16UC1);

    lidar1Combined = cv::Mat(IMAGEHEIGHT, IMAGEWIDTH, CV_8UC3, cv::Scalar(0, 0, 0));
    lidar2Combined = cv::Mat(IMAGEHEIGHT, IMAGEWIDTH, CV_8UC3, cv::Scalar(0, 0, 0));

    // Create OpenCV windows
#if SAVE_RGB_INTERNAL
    cv::namedWindow("Color_Image", cv::WINDOW_AUTOSIZE);
#endif
    cv::namedWindow("lidar1");
    cv::namedWindow("lidar2");
    cv::namedWindow("skeleton3d_image_black_demo");

    // Initialize Kinect
    kinect.KinectInit();

    // Initialize all LiDAR devices
    if (!lrs.start(COM_NO, qrk::Lidar::Serial, qrk::Lidar::Distance)
        || !lrs2.start(COM_NO2, qrk::Lidar::Serial, qrk::Lidar::Distance)
        || !lrs3.start(COM_NO3, qrk::Lidar::Serial, qrk::Lidar::Distance)
        || !lrs4.start(COM_NO4, qrk::Lidar::Serial, qrk::Lidar::Distance)) {

        printf("Failed to open Lidar\n");
    }

    printf("Output file: Person%03d Dir%03d\n", pnum, filenum);
    last_update_time = std::chrono::system_clock::now();
}



// =================================================================================
// main() function
//  - Initialize GLUT and application
//  - Create two OpenGL windows (front & side views)
//  - Register display and idle callbacks
//  - Start GLUT event loop
// =================================================================================

int main(int argc, char* argv[]) {
    // Initialize GLUT
    glutInit(&argc, argv);
    glutInitDisplayMode(GLUT_DOUBLE | GLUT_RGB | GLUT_DEPTH);

    // Initialize application (Kinect, LiDAR, OpenCV structures, paths)
    initialize();

    // Initialize OpenGL settings
    initGL();

    // Create "front view" OpenGL window
    glutInitWindowSize(640, 480);
    glutInitWindowPosition(50, 50);
    glutWindowHandle_Front = glutCreateWindow("3D Skeleton - Front View");
    glutDisplayFunc(displayFront);
    glutReshapeFunc(reshape);

    // Create "left side view" OpenGL window
    glutInitWindowSize(640, 480);
    glutInitWindowPosition(720, 50);
    glutWindowHandle_Side = glutCreateWindow("3D Skeleton - Left Side View");
    glutDisplayFunc(displaySide);
    glutReshapeFunc(reshape);

    // Register update() as the idle callback (main loop)
    glutIdleFunc(update);

    // Start GLUT event loop (does not return)
    glutMainLoop();

    return 0;
}
