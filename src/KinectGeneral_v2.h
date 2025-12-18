#ifndef __KINECT_GENERAL_V2__
#define __KINECT_GENERAL_V2__

#include <windows.h>
#include <Kinect.h>
#include <opencv2/opencv.hpp>
#include <array>
#include <vector>
#include <map>  // For std::map
#include <Kinect.Face.h>

#define Kinect_State_UNINITED     0
#define Kinect_State_INITED       1
#define Kinect_State_RUNNING      2
#define Kinect_State_STOP         4

#define Kinect_RefScale           2

#define M_PI 3.141592653589

// Simple macro for checking HRESULT and throwing an exception on error
#define ERROR_CHECK( ret )  \
    if ( (ret) != S_OK ) {  \
        std::stringstream ss;  \
        ss << "failed " #ret " " << std::hex << ret << std::endl;  \
        throw std::runtime_error( ss.str().c_str() );  \
    }

// Safe COM release helper
template<class Interface>
inline void SafeRelease(Interface*& pInterfaceToRelease)
{
    if (pInterfaceToRelease != NULL) {
        pInterfaceToRelease->Release();
        pInterfaceToRelease = NULL;
    }
}

// Simple camera intrinsic parameter container
struct CamParam {
    float fx, fy, cx, cy;
};

// Labels for face properties (for debugging/logging)
std::string faceProp[] = {
    "happy", "engaed", "glass", "leftEyeClosed",
    "rightEyeClosed", "mouseOpen", "mouseMoved", "lookingAway"
};

std::string dstate[] = { "unknown", "no", "maybe", "yes" };

namespace kinect_common {

    // ------------------------------------------------------------------------
    // Convert color and depth images into 3-channel images.
    // Color: BGR → HSV → BGR round trip (placeholder transformation).
    // Depth: packs 16-bit depth into two 8-bit channels in a 3-channel image.
    // ------------------------------------------------------------------------
    void KConvertSetImg3Channel(cv::Mat VImg, cv::Mat DImg,
        cv::Mat VideoImg, cv::Mat DepthImg) {
        // Convert color
        if (!VImg.empty() && !VideoImg.empty()) {
            cv::cvtColor(VImg, VideoImg, cv::COLOR_BGR2HSV);
            cv::cvtColor(VideoImg, VideoImg, cv::COLOR_HSV2BGR);
        }
        // Convert depth
        if (!DImg.empty() && !DepthImg.empty()) {
            DepthImg.setTo(cv::Scalar::all(0));
            for (int i = 0; i < DImg.cols; i++) {
                for (int j = 0; j < DImg.rows; j++) {
                    unsigned char depth_upper = DImg.data[DImg.step[0] * j + i * 2 + 1];
                    unsigned char depth_lower = DImg.data[DImg.step[0] * j + i * 2 + 0];
                    DepthImg.at<cv::Vec3b>(j, i) = cv::Vec3b(depth_upper, depth_lower, 0);
                }
            }
        }
    }

    // ------------------------------------------------------------------------
    // Convert a depth image into a hue-coded color image.
    // Depth range [500, 4500] mm is mapped into HSV hue [0, 180].
    // Output is BGR.
    // ------------------------------------------------------------------------
    void KConvertDepthImg1ChannelHue(cv::Mat DImg, cv::Mat DepthImg) {
        DepthImg.setTo(cv::Scalar::all(0));

        unsigned char idx, channel;

        if (DImg.channels() == 1 && DImg.depth() == CV_16U) {
            idx = 0;
            channel = 2;
        }
        else if (DImg.channels() == 3 && DImg.depth() == CV_8U) {
            idx = 1;
            channel = 3;
        }

        for (int i = 0; i < DImg.cols; i++) {
            for (int j = 0; j < DImg.rows; j++) {
                unsigned int realdepth = 0;
                unsigned char depth_lower, depth_upper;
                depth_lower = (unsigned char)DImg.data[DImg.step[0] * j + i * channel + idx];
                depth_upper = (unsigned char)DImg.data[DImg.step[0] * j + i * channel + idx];
                realdepth = depth_upper << 8 | depth_lower;

                if (realdepth > 4500 || realdepth < 500) {
                    continue;
                }
                else {
                    DepthImg.at<cv::Vec3b>(j, i) = cv::Vec3b(
                        (unsigned char)(((double)realdepth - 500) / 4500.0 * 180),
                        (unsigned char)255,
                        (unsigned char)255);
                }
            }
        }
        cv::cvtColor(DepthImg, DepthImg, cv::COLOR_HSV2BGR);
    }

    // ------------------------------------------------------------------------
    // Save a set of images to disk for quick verification.
    // ------------------------------------------------------------------------
    void KSaveImgSet(cv::Mat VImg, cv::Mat DImg, cv::Mat RImg) {
        cv::imwrite("CapturedCameraImage.bmp", VImg);
        cv::imwrite("CapturedDepthImage.bmp", DImg);
        cv::imwrite("Camera2DepthImage.bmp", RImg);
    }

    // ------------------------------------------------------------------------
    // Convert depth map (and optionally color image) into a point cloud.
    // For each valid depth pixel, compute (X, Y, Z) and attach color if CImg
    // is provided. Depth is restricted to [500, 4500] mm.
    // ------------------------------------------------------------------------
    void KConvertMyCloud_v2(cv::Mat DImg,
        std::vector<std::pair<cv::Point3f, cv::Point3d>>& Dst,
        cv::Mat CImg) {

        if (DImg.empty()) { return; }

        const float fx = 539.19790f;
        const float fy = 542.90993f;
        const float cx = 486.79709f;
        const float cy = 268.57043f;

        for (int i = 0; i < DImg.cols; i++) {
            for (int j = 0; j < DImg.rows; j++) {
                unsigned int realdepth = 0;
                unsigned char depth_lower, depth_upper;

                if (DImg.channels() == 1 && DImg.depth() == CV_16U) {
                    depth_lower = (unsigned char)DImg.data[DImg.step[0] * j + i * 2 + 0];
                    depth_upper = (unsigned char)DImg.data[DImg.step[0] * j + i * 2 + 1];
                }
                else if (DImg.channels() == 3 && DImg.depth() == CV_8U) {
                    depth_lower = (unsigned char)DImg.data[DImg.step[0] * j + i * 3 + 1];
                    depth_upper = (unsigned char)DImg.data[DImg.step[0] * j + i * 3 + 0];
                }

                realdepth = depth_upper << 8 | depth_lower;

                if (realdepth > 4500 || realdepth < 500) {
                    continue;
                }
                else {
                    float Z = (float)realdepth / 1000.0f;
                    float X = (((float)(i)) - cx) * Z / fx;
                    float Y = -1.0f * (((float)(j)) - cy) * Z / fy;
                    if (CImg.empty()) {
                        Dst.push_back(std::pair<cv::Point3f, cv::Point3f>
                            (cv::Point3f(X, Y, Z), cv::Point3f(0, 0, 0)));
                    }
                    else {
                        unsigned int r = (unsigned char)CImg.data[CImg.step[0] * j + i * 3 + 2];
                        unsigned int g = (unsigned char)CImg.data[CImg.step[0] * j + i * 3 + 1];
                        unsigned int b = (unsigned char)CImg.data[CImg.step[0] * j + i * 3 + 0];
                        Dst.push_back(std::make_pair(cv::Point3f(X, Y, Z),
                            cv::Point3d(r, g, b)));
                    }
                }
            }
        }
    }
}


// ============================================================================
// KinectSensor_v2
// Low-level wrapper around Kinect v2 sensor streams (color, depth, infrared,
// body, and face). Handles frame acquisition and basic processing.
// ============================================================================
class KinectSensor_v2 {

public:
    // ------------------------------------------------------------------------
    // Reset skeleton tracking information for all tracked bodies.
    // ------------------------------------------------------------------------
    void ResetSkeletonData() {
        for (int i = 0; i < BODY_COUNT; i++) {
            skeletonId[i] = -1;
            skeletonTrackingId[i] = 0;
            isSkeletonTracked[i] = false;
            if (i < skeleton.size()) {
                skeleton[i].clear();
            }
        }
        // Face-related data can also be cleared here if needed
        // (e.g., faceTrackingId[i] = -1)
    }

    KinectSensor_v2() {
        kinect = nullptr;
        width_d = 512;
        height_d = 424;
        width = 1920;
        height = 1080;
        bufferSize_d = width_d * height_d * sizeof(unsigned char);
        bufferSize = width * height * 4 * sizeof(unsigned char);

        bufferMat_c = cv::Mat(height, width, CV_8UC4);
        CMat = cv::Mat(height, width, CV_8UC4);
        bufferMat_d = cv::Mat(height_d, width_d, CV_16UC1);
        DMat = cv::Mat(height_d, width_d, CV_16UC1);
        bufferMat_ir = cv::Mat(height_d, width_d, CV_16UC1);
        IRMat = cv::Mat(height_d, width_d, CV_16UC1);

        depth2cameraMat = cv::Mat(height_d, width_d, CV_8UC4);
        camera2depthMat = cv::Mat(height / Kinect_RefScale, width / Kinect_RefScale, CV_16UC1);
        camera2irMat = cv::Mat(height / Kinect_RefScale, width / Kinect_RefScale, CV_16UC1);

        skeleton.resize(BODY_COUNT);
        skeletonId.resize(BODY_COUNT, -1);
        skeletonTrackingId.resize(BODY_COUNT);
        isSkeletonTracked.resize(BODY_COUNT, false);

        facePoint.resize(BODY_COUNT);
        faceRect.resize(BODY_COUNT);
        faceDirection.resize(BODY_COUNT);
        faceProperty.resize(BODY_COUNT);
        faceTrackingId.resize(BODY_COUNT, -1);

        for (int i = 0; i < skeleton.size(); i++)
            skeleton[i].resize(JointType_Count);
    }

    ~KinectSensor_v2() {
        Release();
    }

    // ------------------------------------------------------------------------
    // Initialize Kinect sensor, open frame sources/readers, and start
    // the background acquisition thread.
    // ------------------------------------------------------------------------
    HRESULT Init() {
        // Acquire Kinect sensor instance
        ERROR_CHECK(::GetDefaultKinectSensor(&kinect));
        // Open the sensor
        ERROR_CHECK(kinect->Open());

        // Verify sensor state
        BOOLEAN isOpen = false;
        ERROR_CHECK(kinect->get_IsOpen(&isOpen));
        std::cout << "Kinect is " << (isOpen ? "Open" : "Not Open") << std::endl;

        // Color frame source
        HRESULT hResult = kinect->get_ColorFrameSource(&pColorSource);
        if (FAILED(hResult)) {
            std::cerr << "Error : IKinectSensor::get_ColorFrameSource()" << std::endl;
            return hResult;
        }
        // Depth frame source
        hResult = kinect->get_DepthFrameSource(&pDepthSource);
        if (FAILED(hResult)) {
            std::cerr << "Error : IKinectSensor::get_DepthFrameSource()" << std::endl;
            return hResult;
        }
        pDepthSource->get_DepthMinReliableDistance(&minDepth);
        pDepthSource->get_DepthMaxReliableDistance(&maxDepth);

        // Infrared frame source
        hResult = kinect->get_InfraredFrameSource(&pInfraredSource);
        if (FAILED(hResult)) {
            std::cerr << "Error : IKinectSensor::get_InfraredFrameSource()" << std::endl;
            return hResult;
        }

        // Open color frame reader
        hResult = pColorSource->OpenReader(&pColorReader);
        if (FAILED(hResult)) {
            std::cerr << "Error : IColorFrameSource::OpenReader()" << std::endl;
            return hResult;
        }

        // Open depth frame reader
        hResult = pDepthSource->OpenReader(&pDepthReader);
        if (FAILED(hResult)) {
            std::cerr << "Error : IDepthFrameSource::OpenReader()" << std::endl;
            return hResult;
        }

        // Open infrared frame reader
        hResult = pInfraredSource->OpenReader(&pInfraredReader);
        if (FAILED(hResult)) {
            std::cerr << "Error : IInfraredFrameSource::OpenReader()" << std::endl;
            return hResult;
        }

        // Body frame source / reader
        IBodyFrameSource* bodyFrameSource;
        ERROR_CHECK(kinect->get_BodyFrameSource(&bodyFrameSource));
        ERROR_CHECK(bodyFrameSource->OpenReader(&bodyFrameReader));
        IFrameDescription* bodyFrameDescription;
        for (auto& body : bodies) {
            body = nullptr;
        }

        // Color palette for visualizing bodies
        colors[0] = cv::Vec3b(0, 0, 0);
        colors[1] = cv::Vec3b(255, 0, 0);
        colors[2] = cv::Vec3b(0, 255, 0);
        colors[3] = cv::Vec3b(0, 0, 255);
        colors[4] = cv::Vec3b(255, 255, 0);
        colors[5] = cv::Vec3b(255, 0, 255);
        colors[6] = cv::Vec3b(0, 255, 255);
        colors[7] = cv::Vec3b(255, 255, 255);

        // Face tracking features (in color space)
        DWORD features =
            FaceFrameFeatures::FaceFrameFeatures_BoundingBoxInColorSpace |
            FaceFrameFeatures::FaceFrameFeatures_PointsInColorSpace |
            FaceFrameFeatures::FaceFrameFeatures_RotationOrientation |
            FaceFrameFeatures::FaceFrameFeatures_Happy |
            FaceFrameFeatures::FaceFrameFeatures_RightEyeClosed |
            FaceFrameFeatures::FaceFrameFeatures_LeftEyeClosed |
            FaceFrameFeatures::FaceFrameFeatures_MouthOpen |
            FaceFrameFeatures::FaceFrameFeatures_MouthMoved |
            FaceFrameFeatures::FaceFrameFeatures_LookingAway |
            FaceFrameFeatures::FaceFrameFeatures_Glasses |
            FaceFrameFeatures::FaceFrameFeatures_FaceEngagement;

        // Face frame sources/readers
        for (int count = 0; count < BODY_COUNT; count++) {
            IFaceFrameSource* faceFrameSource;
            ERROR_CHECK(CreateFaceFrameSource(kinect, 0, features, &faceFrameSource));
            ERROR_CHECK(faceFrameSource->OpenReader(&faceFrameReader[count]));
        }

        // Coordinate mapper
        hResult = kinect->get_CoordinateMapper(&pCoordinateMapper);
        if (FAILED(hResult)) {
            std::cerr << "Error : IKinectSensor::get_CoordinateMapper()" << std::endl;
            return hResult;
        }

        // Start the background processing thread
        m_hEvNuiProcessStop = CreateEvent(NULL, TRUE, FALSE, NULL);
        m_hThNuiProcess = CreateThread(NULL, 0, ProcessThread, this, 0, NULL);
        return S_OK; // Return S_OK on success
    }

    // ------------------------------------------------------------------------
    // Release the Kinect sensor and close the device.
    // ------------------------------------------------------------------------
    void Release() {
        if (kinect) {
            kinect->Close();
            SafeRelease(kinect);
        }
    }

    // ------------------------------------------------------------------------
    // Retrieve the latest color frame as a resized image.
    // ------------------------------------------------------------------------
    void GetVideoBuffer(cv::Mat dst) {
        cv::Mat buf = CMat;
        cv::resize(buf, dst, dst.size(), 0, 0, 1);
    }

    // ------------------------------------------------------------------------
    // Retrieve the latest depth frame.
    // ------------------------------------------------------------------------
    void GetDepthBuffer(cv::Mat dst) {
        cv::Mat buf = DMat;
        buf.copyTo(dst);
    }

    // ------------------------------------------------------------------------
    // Retrieve the latest infrared frame.
    // ------------------------------------------------------------------------
    void GetInfraredBuffer(cv::Mat dst) {
        cv::Mat buf = IRMat;
        buf.copyTo(dst);
    }

    // ------------------------------------------------------------------------
    // Generate depth and infrared images aligned to the color frame.
    // dst_d: aligned depth image
    // dst_ir: aligned infrared image (optional)
    // ------------------------------------------------------------------------
    void GetRefImgBuffer(cv::Mat dst_d, cv::Mat dst_ir = cv::Mat()) {
        HRESULT hResult;
        std::vector<DepthSpacePoint> depthSpacePoints(width * height);
        std::vector<DepthSpacePoint> infraredSpacePoints(width * height);

        // Map color frame to depth space (for alignment)
        hResult = pCoordinateMapper->MapColorFrameToDepthSpace(
            width_d * height_d,
            reinterpret_cast<UINT16*>(DMat.data),
            width * height,
            &depthSpacePoints[0]);
        // Mapping to infrared space can be added here if needed

        if (SUCCEEDED(hResult)) {
            camera2depthMat = cv::Scalar(0, 0);
            camera2irMat = cv::Scalar(0, 0);
            for (int y = 0; y < height; y += Kinect_RefScale) {
                for (int x = 0; x < width; x += Kinect_RefScale) {
                    unsigned int index = y * width + x;

                    DepthSpacePoint point = depthSpacePoints[index];
                    int depthX = static_cast<int>(std::floor(point.X + 0.5));
                    int depthY = static_cast<int>(std::floor(point.Y + 0.5));
                    if ((depthX >= 0) && (depthX < width_d) &&
                        (depthY >= 0) && (depthY < height_d)) {
                        camera2depthMat.at<UINT16>(y / Kinect_RefScale,
                            x / Kinect_RefScale) =
                            DMat.at<UINT16>(depthY, depthX);
                    }

                    if (!dst_ir.empty()) {
                        if ((depthX >= 0) && (depthX < width_d) &&
                            (depthY >= 0) && (depthY < height_d))
                            camera2irMat.at<UINT16>(y / Kinect_RefScale,
                                x / Kinect_RefScale) =
                            IRMat.at<UINT16>(depthY, depthX);
                    }
                }
            }
            cv::Mat buf = camera2depthMat;
            cv::resize(buf, dst_d, dst_d.size(), 0, 0, cv::INTER_NEAREST);
            if (!dst_ir.empty()) {
                buf = camera2irMat;
                cv::resize(buf, dst_ir, dst_ir.size(), 0, 0, 1);
            }
        }
        else {
            std::cerr << "Error : pCoordinateMapper->MapColorFrameToDepthSpace()" << std::endl;
        }
    }

    // ------------------------------------------------------------------------
    // Map a color-frame pixel to the corresponding depth-frame pixel.
    // Returns true if mapping is valid.
    // ------------------------------------------------------------------------
    bool GetPointColor2DepthFrame(cv::Point srcPoint, cv::Point& dstPoint) {
        HRESULT hResult;
        std::vector<DepthSpacePoint> depthSpacePoints(width * height);
        hResult = pCoordinateMapper->MapColorFrameToDepthSpace(
            width_d * height_d,
            reinterpret_cast<UINT16*>(DMat.data),
            width * height,
            &depthSpacePoints[0]);
        if (SUCCEEDED(hResult)) {
            unsigned int index = srcPoint.y * width + srcPoint.x;
            DepthSpacePoint point = depthSpacePoints[index];
            int depthX = static_cast<int>(std::floor(point.X + 0.5));
            int depthY = static_cast<int>(std::floor(point.Y + 0.5));
            if ((depthX >= 0) && (depthX < width_d) &&
                (depthY >= 0) && (depthY < height_d)) {
                dstPoint.x = depthX;
                dstPoint.y = depthY;
                return true;
            }
        }
        else {
            std::cerr << "Error : pCoordinateMapper->MapColorFrameToDepthSpace()" << std::endl;
        }
        return false;
    }

    int irt1 = 0;

    // ------------------------------------------------------------------------
    // Get 2D skeleton joints (in color space) for a given body ID.
    // Returns false if the body is not tracked or data is incomplete.
    // ------------------------------------------------------------------------
    bool GetSkeleton2d1(unsigned char id, std::vector<cv::Point>& skeleton2d) {
        if (id >= BODY_COUNT || !isSkeletonTracked[id])
            return false;
        for (int i = 0; i < JointType_Count; i++) {
            if (skeleton[id][i].TrackingState == TrackingState_NotTracked) {
                return false;
            }
            else {
                if (skeleton2d.size() <= 20)
                    skeleton2d.resize(JointType_Count); // Ensure size
                if (skeleton2d.size() > 20 &&
                    skeleton2d[20].x == skeleton2d[20].x &&
                    skeleton2d[20].y == skeleton2d[20].y) {
                    irt1++;
                    if (irt1 > 20000) {
                        skeleton[id][i].TrackingState = TrackingState_NotTracked;
                        skeleton2d.clear();
                        irt1 = 0;
                    }
                }
                ColorSpacePoint cp;
                pCoordinateMapper->MapCameraPointToColorSpace(
                    skeleton[id][i].Position, &cp);
                skeleton2d[i].x = cp.X;
                skeleton2d[i].y = cp.Y;
            }
        }
        return true;
    }

    // ------------------------------------------------------------------------
    // Get 3D skeleton joints (camera coordinates) for a given body ID.
    // Returns false if the body is not tracked or data is incomplete.
    // ------------------------------------------------------------------------
    bool GetSkeleton3d(unsigned char id, std::vector<Joint>& skeleton3d) {
        if (id >= BODY_COUNT || !isSkeletonTracked[id])
            return false;
        for (int i = 0; i < JointType_Count; i++) {
            if (skeleton[id][i].TrackingState == TrackingState_NotTracked) {
                return false;
            }
            else {
                if (skeleton3d.size() != JointType_Count)
                    skeleton3d.resize(JointType_Count);
                skeleton3d[i] = skeleton[id][i];
            }
        }
        return true;
    }

    // ------------------------------------------------------------------------
    // Get both 2D (color space) and 3D skeleton information for a body.
    // Returns false if tracking is lost or data is invalid.
    // ------------------------------------------------------------------------
    bool GetSkeleton3d_1(unsigned char id,
        std::vector<cv::Point>& skeleton2d,
        std::vector<cv::Point3f>& skeleton3d) {
        if (id >= BODY_COUNT || !isSkeletonTracked[id]) {
            return false;
        }

        for (int i = 0; i < JointType_Count; i++) {
            if (skeleton[id][i].TrackingState == TrackingState_NotTracked) {
                return false;
            }
            else {
                if (skeleton2d.size() > 20 &&
                    skeleton2d[20].x == skeleton2d[20].x &&
                    skeleton2d[20].y == skeleton2d[20].y) {
                    irt1++;
                    if (irt1 > 20000) {
                        skeleton[id][i].TrackingState = TrackingState_NotTracked;
                        skeleton2d.clear();
                        skeleton3d.clear();
                        irt1 = 0;
                        return false;
                    }
                }
                if (skeleton3d.size() != JointType_Count)
                    skeleton3d.resize(JointType_Count);
                skeleton3d[i].x = skeleton[id][i].Position.X;
                skeleton3d[i].y = skeleton[id][i].Position.Y;
                skeleton3d[i].z = skeleton[id][i].Position.Z;
            }
        }
        return true;
    }

    /**
     * @brief Retrieve all currently tracked skeletons.
     * @return A map from body index to a vector of Joint structures.
     * @details Useful when the caller wants to process all active bodies
     *          in a single pass (e.g., for multi-person rendering).
     */
    std::map<int, std::vector<Joint>> GetAllTrackedSkeletons() {
        std::map<int, std::vector<Joint>> allSkeletons;
        for (int i = 0; i < BODY_COUNT; ++i) {
            if (isSkeletonTracked[i]) {
                allSkeletons[i] = skeleton[i];
            }
        }
        return allSkeletons;
    }

    // ------------------------------------------------------------------------
    // Get face information (landmarks, bounding box, orientation, properties)
    // for a given body ID.
    // ------------------------------------------------------------------------
    bool GetFaceInfo(unsigned char id,
        std::vector<PointF>& _facePoint,
        cv::Rect& _faceRect,
        cv::Vec3f& _faceDirection,
        std::vector<DetectionResult>& _faceProperty) {
        if (id >= BODY_COUNT || faceTrackingId[id] < 0) {
            return false;
        }

        _facePoint = facePoint[id];
        _faceRect = faceRect[id];
        _faceDirection = faceDirection[id];
        _faceProperty = faceProperty[id];

        return true;
    }

    // ------------------------------------------------------------------------
    // Retrieve depth camera intrinsic parameters.
    // ------------------------------------------------------------------------
    void GetDepthIntristic(CamParam* p) {
        CameraIntrinsics camParam;
        HRESULT hResult = pCoordinateMapper->GetDepthCameraIntrinsics(&camParam);
        if (!FAILED(hResult)) {
            p->cx = camParam.PrincipalPointX;
            p->cy = camParam.PrincipalPointY;
            p->fx = camParam.FocalLengthX;
            p->fx = camParam.FocalLengthX;
        }
    }

private:
    IKinectSensor* kinect;
    IColorFrameSource* pColorSource;
    IColorFrameReader* pColorReader;
    IDepthFrameReader* pDepthReader;
    IDepthFrameSource* pDepthSource;
    IInfraredFrameReader* pInfraredReader;
    IInfraredFrameSource* pInfraredSource;
    IBodyIndexFrameReader* bodyIndexFrameReader;
    IBodyFrameReader* bodyFrameReader;

    ICoordinateMapper* pCoordinateMapper;

    IBody* bodies[BODY_COUNT];

    std::array<IFaceFrameReader*, BODY_COUNT> faceFrameReader;  // Color-based face readers
    // std::array<IFaceFrameReader*, BODY_COUNT> faceFrameReader2; // Infrared-based (optional)
    std::vector<bool>    isSkeletonTracked;

    int                  width_d;
    int                  height_d;
    unsigned int         bufferSize_d;

    int                  width;
    int                  height;
    unsigned int         bufferSize;

    cv::Mat bufferMat_c;
    cv::Mat bufferMat_d;
    cv::Mat bufferMat_ir;
    cv::Mat CMat;
    cv::Mat DMat;
    cv::Mat IRMat;
    cv::Mat camera2depthMat;
    cv::Mat camera2irMat;
    cv::Mat depth2cameraMat;

    unsigned short minDepth, maxDepth;

    // Skeleton buffers and dimensions
    std::vector<BYTE> bodyIndexBuffer;
    int bodyIndexWidth;
    int bodyIndexHeight;
    cv::Vec3b   colors[8];

    // Face data
    std::vector<std::vector<PointF>>        facePoint;
    std::vector<cv::Rect>                  faceRect;
    std::vector<cv::Vec3f>                 faceDirection;
    std::vector<std::vector<DetectionResult>> faceProperty;
    std::vector<INT64>                     faceTrackingId;

    std::vector<int>                       skeletonId;
    std::vector<UINT64>                    skeletonTrackingId;
    std::vector<std::vector<Joint>>        skeleton;

    // Kinect threading and events
    HANDLE      m_hNextDepthFrameEvent;
    HANDLE      m_hNextVideoFrameEvent;
    HANDLE      m_hNextSkeletonEvent;
    HANDLE      m_pDepthStreamHandle;
    HANDLE      m_pVideoStreamHandle;
    HANDLE      m_pIRStreamHandle;
    HANDLE      m_pSkeletonHandle;
    HANDLE      m_hThNuiProcess;
    HANDLE      m_hEvNuiProcessStop;

    // ------------------------------------------------------------------------
    // Background processing thread: acquires color, depth, IR, skeleton, face.
    // ------------------------------------------------------------------------
    static DWORD WINAPI ProcessThread(LPVOID pParam)
    {
        KinectSensor_v2* pthis = (KinectSensor_v2*)pParam;
        HRESULT hResult;
        while (1) {
            if (WaitForSingleObject(pthis->m_hEvNuiProcessStop, 0) == WAIT_OBJECT_0) {
                break;
            }

            // Color frame
            IColorFrame* pColorFrame = nullptr;
            hResult = pthis->pColorReader->AcquireLatestFrame(&pColorFrame);
            if (SUCCEEDED(hResult)) {
                hResult = pColorFrame->CopyConvertedFrameDataToArray(
                    pthis->bufferSize,
                    reinterpret_cast<BYTE*>(pthis->bufferMat_c.data),
                    ColorImageFormat_Bgra);
                pthis->bufferMat_c.copyTo(pthis->CMat);
            }

            // Depth frame
            IDepthFrame* pDepthFrame = nullptr;
            hResult = pthis->pDepthReader->AcquireLatestFrame(&pDepthFrame);
            if (SUCCEEDED(hResult)) {
                hResult = pDepthFrame->AccessUnderlyingBuffer(
                    &pthis->bufferSize_d,
                    reinterpret_cast<UINT16**>(&pthis->bufferMat_d.data));
                pthis->bufferMat_d.copyTo(pthis->DMat);
            }

            // Infrared frame
            IInfraredFrame* pInfraredFrame = nullptr;
            hResult = pthis->pInfraredReader->AcquireLatestFrame(&pInfraredFrame);
            if (SUCCEEDED(hResult)) {
                hResult = pInfraredFrame->AccessUnderlyingBuffer(
                    &pthis->bufferSize_d,
                    reinterpret_cast<UINT16**>(&pthis->bufferMat_ir.data));
                pthis->bufferMat_ir.copyTo(pthis->IRMat);
            }

            // Skeleton (body joints)
            pthis->updateSkeleton();

            // Face
            pthis->updateFace();

            // Release temporary frame objects
            SafeRelease(pColorFrame);
            SafeRelease(pDepthFrame);
            SafeRelease(pInfraredFrame);

            Sleep(10);
        }

        return 0;
    }

    // ------------------------------------------------------------------------
    // Acquire the latest body frame update.
    // ------------------------------------------------------------------------
    void updateBodyFrame() {
        IBodyFrame* bodyFrame = nullptr;
        auto ret = bodyFrameReader->AcquireLatestFrame(&bodyFrame);
        if (FAILED(ret)) {
            SafeRelease(bodyFrame);
            return;
        }
        for (auto& body : bodies) {
            SafeRelease(body);
        }
        ERROR_CHECK(bodyFrame->GetAndRefreshBodyData(BODY_COUNT, &bodies[0]));
        SafeRelease(bodyFrame);
    }

    // ------------------------------------------------------------------------
    // Update skeleton tracking data for all bodies.
    // ------------------------------------------------------------------------
    void updateSkeleton() {
        updateBodyFrame();
        for (int i = 0; i < BODY_COUNT; i++) {
            skeletonId[i] = -1;
            isSkeletonTracked[i] = false;

            auto body = bodies[i];
            if (body == nullptr) continue;

            BOOLEAN isTracked = false;
            ERROR_CHECK(body->get_IsTracked(&isTracked));
            if (!isTracked) {
                continue;
            }
            isSkeletonTracked[i] = true;

            Joint joints[JointType::JointType_Count];
            body->GetJoints(JointType::JointType_Count, joints);
            for (int j = 0; j < JointType::JointType_Count; ++j) {
                skeleton[i][j] = joints[j];
            }

            skeletonId[i] = i;
            UINT64 trackingId;
            ERROR_CHECK(body->get_TrackingId(&trackingId));
            skeletonTrackingId[i] = trackingId;
        }
    }

    // ------------------------------------------------------------------------
    // Convert a rotation quaternion into Euler angles (degrees).
    // ------------------------------------------------------------------------
    inline void quaternion2degree(const Vector4* quaternion,
        float* pitch, float* yaw, float* roll) {
        double x = quaternion->x;
        double y = quaternion->y;
        double z = quaternion->z;
        double w = quaternion->w;

        *pitch = static_cast<float>(
            std::atan2(2 * (y * z + w * x),
                w * w - x * x - y * y + z * z) / M_PI * 180.0f);
        *yaw = static_cast<float>(
            std::asin(2 * (w * y - x * z)) / M_PI * 180.0f);
        *roll = static_cast<float>(
            std::atan2(2 * (x * y + w * z),
                w * w + x * x - y * y - z * z) / M_PI * 180.0f);
    }

    // ------------------------------------------------------------------------
    // Update face tracking information for each tracked body.
    // ------------------------------------------------------------------------
    void updateFace(bool isColorSpace = true) {
        for (int i = 0; i < BODY_COUNT; i++) {
            if (!isSkeletonTracked[i]) continue;

            int   bid = skeletonId[i];
            UINT64 trackingId = skeletonTrackingId[i];

            IFaceFrameSource* faceFrameSource = nullptr;
            HRESULT ret = faceFrameReader[bid]->get_FaceFrameSource(&faceFrameSource);
            if (FAILED(ret)) {
                SafeRelease(faceFrameSource);
                continue;
            }

            ERROR_CHECK(faceFrameSource->put_TrackingId(trackingId));
            IFaceFrame* faceFrame = nullptr;

            ret = faceFrameReader[bid]->AcquireLatestFrame(&faceFrame);
            if (FAILED(ret)) {
                SafeRelease(faceFrame);
                SafeRelease(faceFrameSource);
                continue;
            }

            BOOLEAN tracked;
            ERROR_CHECK(faceFrame->get_IsTrackingIdValid(&tracked));
            if (!tracked) {
                SafeRelease(faceFrame);
                SafeRelease(faceFrameSource);
                continue;
            }

            IFaceFrameResult* faceResult = nullptr;
            ERROR_CHECK(faceFrame->get_FaceFrameResult(&faceResult));
            if (faceResult != nullptr) {
                getFaceResult(faceResult, bid, trackingId);
            }
            else {
                faceTrackingId[bid] = -1;
            }

            SafeRelease(faceFrame);
            SafeRelease(faceResult);
            SafeRelease(faceFrameSource);
        }
    }

    // ------------------------------------------------------------------------
    // Extract detailed face result (bounding box, landmarks, orientation, etc.)
    // for a single body index.
    // ------------------------------------------------------------------------
    void getFaceResult(IFaceFrameResult* result,
        const int bid,
        const UINT64 trackingId) {

        RectI box = { 0 };
        ERROR_CHECK(result->get_FaceBoundingBoxInColorSpace(&box));

        cv::Rect rect((int)box.Left,
            (int)box.Top,
            (int)(box.Right - box.Left),
            (int)(box.Bottom - box.Top));
        faceRect[bid] = rect;
        faceTrackingId[bid] = trackingId;

        std::vector<PointF> points;
        points.resize(FacePointType::FacePointType_Count);

        ERROR_CHECK(result->GetFacePointsInColorSpace(
            FacePointType::FacePointType_Count, &points[0]));
        facePoint[bid] = points;

        Vector4 quaternion;
        float pitch, yaw, roll;
        ERROR_CHECK(result->get_FaceRotationQuaternion(&quaternion));
        quaternion2degree(&quaternion, &pitch, &yaw, &roll);
        cv::Vec3f dir(pitch, yaw, roll);
        faceDirection[bid] = dir;

        std::vector<DetectionResult> property;
        property.resize(FaceProperty::FaceProperty_Count);
        ERROR_CHECK(result->GetFaceProperties(
            FaceProperty::FaceProperty_Count, &property[0]));
        faceProperty[bid] = property;
    }
};


// ============================================================================
// KinectGeneral_v2
// Higher-level wrapper used by the application.
// Provides simplified APIs for initialization, retrieval of images, skeletons,
// face information, and basic state management.
// ============================================================================
class KinectGeneral_v2 {

public:
    /**
     * @brief Reset tracked skeleton data.
     * @details Call this when you want to clear all skeleton tracking state
     *          from the application side.
     */
    void ResetSkeletonData() {
        m_KinectSensor.ResetSkeletonData();
    }

    KinectGeneral_v2() {
        // Default frame sizes
        width_d = 512;
        height_d = 424;
        width_c = 1920 / Kinect_RefScale;
        height_c = 1080 / Kinect_RefScale;
        m_KinectSensorPresent = FALSE;
        State = Kinect_State_UNINITED;
    }

    ~KinectGeneral_v2() {
        m_KinectSensor.Release();
    }

    // ------------------------------------------------------------------------
    // Initialize Kinect sensor and update internal state.
    // ------------------------------------------------------------------------
    int KinectInit() {
        HRESULT hr = m_KinectSensor.Init();
        if (SUCCEEDED(hr)) {
            m_KinectSensorPresent = TRUE;
            State = Kinect_State_RUNNING;
            fprintf(stderr, "kinect general : open succeded.\n");
        }
        else {
            m_KinectSensorPresent = FALSE;
            State = Kinect_State_UNINITED;
            fprintf(stderr, "kinect general : open failed.\n");
            return 1;
        }
        return 0;
    }

    // ------------------------------------------------------------------------
    // Retrieve latest color, depth, and infrared frames (if requested).
    // ------------------------------------------------------------------------
    void CheckCameraInput(cv::Mat videoImg,
        cv::Mat depthImg,
        cv::Mat infraredImg) {
        if (m_KinectSensorPresent) {
            if (!videoImg.empty())
                m_KinectSensor.GetVideoBuffer(videoImg);
            if (!depthImg.empty())
                m_KinectSensor.GetDepthBuffer(depthImg);
            if (!infraredImg.empty())
                m_KinectSensor.GetInfraredBuffer(infraredImg);
        }
    }

    // ------------------------------------------------------------------------
    // Retrieve reference images aligned to the color frame.
    // ------------------------------------------------------------------------
    void GetRefImage(cv::Mat refDepthImg,
        cv::Mat refIRImg = cv::Mat()) {
        if (m_KinectSensorPresent) {
            m_KinectSensor.GetRefImgBuffer(refDepthImg, refIRImg);
        }
    }

    // ------------------------------------------------------------------------
    // Map point in color frame to depth frame (with flipping for UI layout).
    // ------------------------------------------------------------------------
    bool GetPointColor2DepthFrame(cv::Point src, cv::Point& dst) {
        if (!m_KinectSensorPresent) return false;
        src.x = width_c * Kinect_RefScale - src.x * Kinect_RefScale;
        src.y = src.y * Kinect_RefScale;
        bool a = m_KinectSensor.GetPointColor2DepthFrame(src, dst);
        dst.x = width_d - dst.x;
        return a;
    }

    // ------------------------------------------------------------------------
    // Get depth camera intrinsic parameters.
    // ------------------------------------------------------------------------
    void GetDepthCamParam(CamParam* p) {
        if (m_KinectSensorPresent)
            m_KinectSensor.GetDepthIntristic(p);
    }

    // ------------------------------------------------------------------------
    // Convert color and depth images into 3-channel representations.
    // Note: this is an alternative version to kinect_common::KConvertSetImg3Channel.
    // ------------------------------------------------------------------------
    void KConvertSetImg3Channel(cv::Mat VImg,
        cv::Mat DImg,
        cv::Mat VideoImg,
        cv::Mat DepthImg) {
        // Convert color
        if (!VImg.empty() && VideoImg.empty()) {
            cv::cvtColor(VImg, VideoImg, cv::COLOR_BGR2HSV);
            cv::cvtColor(VideoImg, VideoImg, cv::COLOR_HSV2BGR);
        }
        // Convert depth
        if (!DImg.empty() && !DepthImg.empty()) {
            DepthImg.setTo(cv::Scalar::all(0));
            for (int i = 0; i < DImg.cols; i++) {
                for (int j = 0; j < DImg.rows; j++) {
                    unsigned char depth_lower = (unsigned char)DImg.data[DImg.step[0] * j + i * 2 + 0];
                    unsigned char depth_upper = (unsigned char)DImg.data[DImg.step[0] * j + i * 2 + 1];
                    unsigned int realdepth = depth_upper << 5 | depth_lower >> 3;

                    if (realdepth > 40000 || realdepth < 500) {
                        continue;
                    }
                    else {
                        DepthImg.data[DepthImg.step[0] * j + i * 3 + 0] = depth_lower & 0x0007;
                        DepthImg.data[DepthImg.step[0] * j + i * 3 + 1] = (realdepth & 0x000000ff);
                        DepthImg.data[DepthImg.step[0] * j + i * 3 + 2] = (realdepth & 0x0000ff00) >> 8;
                    }
                }
            }
        }
    }

    // ------------------------------------------------------------------------
    // Get 2D skeleton joints (color space) for body id.
    // ------------------------------------------------------------------------
    bool GetSkeleton2d(unsigned char id, std::vector<cv::Point>& skeleton2d) {
        if (!m_KinectSensorPresent) return false;
        return m_KinectSensor.GetSkeleton2d1(id, skeleton2d);
    }

    // ------------------------------------------------------------------------
    // Get 3D skeleton joints (camera space) for body id.
    // ------------------------------------------------------------------------
    bool GetSkeleton3d(unsigned char id, std::vector<Joint>& skeleton3d) {
        if (!m_KinectSensorPresent) return false;
        return m_KinectSensor.GetSkeleton3d(id, skeleton3d);
    }

    /**
     * @brief Retrieve all 3D skeletons for currently tracked bodies.
     * @return Map from body ID to a vector of Joint structures.
     * @details Useful for multi-person visualization (e.g., in OpenGL).
     */
    std::map<int, std::vector<Joint>> GetAllTrackedSkeletons() {
        if (m_KinectSensorPresent) {
            return m_KinectSensor.GetAllTrackedSkeletons();
        }
        return {}; // Returns an empty map if the sensor is not present.
    }

    // ------------------------------------------------------------------------
    // Get face information for a specific body ID.
    // ------------------------------------------------------------------------
    bool GetFaceInfo(unsigned char id,
        std::vector<PointF>& _facePoint,
        cv::Rect& _faceRect,
        cv::Vec3f& _faceDirection,
        std::vector<DetectionResult>& _faceProperty) {
        if (!m_KinectSensorPresent) return false;
        return m_KinectSensor.GetFaceInfo(id, _facePoint, _faceRect,
            _faceDirection, _faceProperty);
    }

    // ------------------------------------------------------------------------
    // Stop using the Kinect sensor and update internal state.
    // ------------------------------------------------------------------------
    bool Stop() {
        m_KinectSensor.Release();
        State = Kinect_State_STOP;
        return true;
    }

    // ------------------------------------------------------------------------
    // Start (or restart) Kinect sensor.
    // ------------------------------------------------------------------------
    bool Start() {
        this->KinectInit();
        return true;
    }

    // ------------------------------------------------------------------------
    // Toggle Kinect running state.
    // If currently running, stop; if stopped, start.
    // ------------------------------------------------------------------------
    int TurnState() {
        if (State == Kinect_State_RUNNING) {
            m_KinectSensor.Release();
            State = Kinect_State_STOP;
        }
        else if (State == Kinect_State_STOP) {
            this->KinectInit();
        }
        return State;
    }

private:
    KinectSensor_v2 m_KinectSensor;
    BOOL            m_KinectSensorPresent;
    int             State;

    unsigned int    width_d;
    unsigned int    height_d;
    unsigned int    width_c;
    unsigned int    height_c;
};

#endif
