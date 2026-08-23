# LiDAR-A2S

C++ software for multi-sensor acquisition using ankle-level 2D LiDAR
sensors and Microsoft Kinect v2, developed for the LiDAR-A2S dataset.

The software supports synchronized acquisition and visualization of
2D LiDAR measurements and Kinect-derived 3D skeletal reference
annotations.

This repository contains the acquisition software used in the study:

> **LiDAR-A2S: A Multi-View Ankle-Level 2D LiDAR Dataset with
> Synchronized 3D Skeleton Annotations for Privacy-Preserving Human
> Motion Analysis**

The software:

- Supports up to four Hokuyo UTM-30LX 2D LiDAR sensors
- Uses Microsoft Kinect v2 for 3D skeletal reference tracking
- Provides real-time 3D skeleton visualization using OpenGL/FreeGLUT
- Provides real-time 2D LiDAR visualization using OpenCV
- Records LiDAR measurements and per-frame 3D skeletal coordinates
- Supports configuration of participant and recording identifiers

> **Privacy notice**
>
> Kinect RGB imagery was used internally during acquisition and
> verification but is not included in the publicly released
> LiDAR-A2S dataset. The public dataset contains LiDAR-derived motion
> representations and numerical 3D skeletal reference annotations.

---

## 1. Features

- Multi-LiDAR acquisition using Hokuyo UTM-30LX sensors
- Kinect v2 skeletal tracking
- Real-time 3D skeleton visualization
- Real-time 2D LiDAR visualization
- Per-frame LiDAR measurement recording
- Per-frame 3D skeletal-coordinate recording
- Participant and recording-index configuration

### Recording Output

The acquisition software generates internal recording outputs such as:

```text
recording_output/
├── skeleton3d_image/     # Rendered skeleton visualizations
├── skeleton3d_text/      # Per-frame 3D skeletal coordinates
├── lidar1_text/          # LiDAR sensor 1 measurements
├── lidar2_text/          # LiDAR sensor 2 measurements
└── color_image/          # Kinect RGB frames used internally
```

---

## 2. Repository Structure

```text
LiDAR-A2S/
├── src/
│   ├── RecordLiDARKinect.cpp
│   ├── aurglib.h
│   ├── KinectGeneral_v2.h
│   └── Dispper3D.h
│
├── config/
│   └── 2dLiDAR_ports.txt
│
├── .gitignore
├── README.md
├── LICENSE
└── CITATION.cff
```

---

## 3. Dependencies

Developed and tested on:

- **OS:** Windows 10 (64-bit)  
- **IDE:** Visual Studio 2022  
- **Language Standard:** C++17  

Required libraries:

- **OpenCV 4.8.1**
- **FreeGLUT 3.6.0**
- **Hokuyo URG Library 1.2.7**
- **Microsoft Kinect SDK 2.0**

These external SDKs are **not included** and must be installed separately.

---

## 4. Building on Windows (Visual Studio 2022)

Short version:

1. Install the required SDKs (OpenCV, FreeGLUT, Hokuyo URG, Kinect SDK v2).
2. Open Visual Studio 2022 → create an empty C++ project.
3. Add all files from `src/` to the project.
4. Set platform to `x64`.
5. Add include/library directories for each SDK.
6. Link against:
   - OpenCV libraries (e.g. `opencv_world481.lib`)
   - FreeGLUT (`freeglut.lib`)
   - Hokuyo URG library
   - Kinect v2 libraries
7. Build and run.

---

## 5. Runtime Usage

### Hardware connections
- Four Hokuyo URG LiDAR units (default COM11–COM14)
- Kinect v2 sensor (USB + power)

### Modify LiDAR ports (optional)
```cpp
#define COM_NO   "COM12"
#define COM_NO2  "COM11"
#define COM_NO3  "COM13"
#define COM_NO4  "COM14"

Expected Windows (when running)

OpenCV windows:
Color_Image (internal use only), lidar1, lidar2, skeleton3d_image_black_demo

OpenGL windows:
3D Skeleton - Front View, 3D Skeleton - Left Side View

Keyboard controls (from Color_Image window)

q – Quit program

s – Start recording

w – Stop recording and save frames to disk

r – Reset skeleton tracking and clear buffers
