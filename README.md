# LiDAR-A2S

Software for recording **ankle-level 2D LiDAR data** and **Kinect v2–based 3D human skeleton annotations**, and for visualising 3D human motion in real time.

This repository contains the C++ acquisition software used to collect the dataset described in:

> _[Title:LiDAR-A2S: A Multi-View Ankle-Level 2D LiDAR Dataset with Synchronized 3D Skeleton Annotations for Privacy-Preserving Human Motion Analysis]_

The program:
- Connects to **four Hokuyo URG / UTM-30LX 2D LiDAR sensors**
- Uses **Kinect v2** for depth, infrared, and skeleton tracking (annotation only)
- Shows **real-time 3D skeletons** in two OpenGL windows (front & side views)
- Shows **2D LiDAR projections** in OpenCV windows
- Records **de-identified motion representations** and **3D skeleton joint coordinates** to disk

⚠️ **Privacy notice**  
The Kinect RGB stream is used internally for skeleton tracking and spatial alignment only.  
**RGB images are not included in the released dataset** to preserve participant privacy.

---

## 1. Features

- Multi-LiDAR acquisition (4 sensors)
- Kinect v2 depth / infrared / skeleton acquisition
- Real-time 3D skeleton visualisation (OpenGL / FreeGLUT)
- Real-time 2D LiDAR visualisation (OpenCV)
- Person-ID and recording index configuration

### Recording Output

```text
recording_output/
├── skeleton3d_image/        # 2D skeleton visualizations rendered on a black background
├── skeleton3d_text/         # Per-frame 3D skeletal joint coordinates (.txt)
├── lidar1_text/             # LiDAR sensor 1 distance measurements (per frame)
├── lidar2_text/             # LiDAR sensor 2 distance measurements (per frame)
└── color_image/             # (Internal use only) Kinect RGB frames used during acquisition
                             # for sensor matching; not included in the public release

---
## 2. Repository Structure

LIDAR-A2S/
├── src/
│   ├── RecordLiDARKinect.cpp      # Main acquisition & visualisation program
│   ├── aurglib.h                  # Hokuyo LiDAR wrapper
│   ├── KinectGeneral_v2.h         # Kinect v2 wrapper
│   └── Dispper3D.h                # OpenGL 3D display helper
├── config/
│   └── 2dLiDAR_ports.txt          # LiDAR serial port configuration (reference only)
├── .gitignore
├── README.md
├── LICENSE        # MIT
└── CITATION.cff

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