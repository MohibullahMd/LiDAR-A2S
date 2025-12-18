#ifndef __AURGLIB_H__
#define __AURGLIB_H__

#include <cstdio>
#include <thread>
#include <mutex>
#include <functional>

#include <Urg_driver.h>

#pragma comment(lib,"ws2_32.lib")
#pragma comment(lib,"Setupapi.lib")

// Link Hokuyo URG library (same for Debug/Release)
#ifdef _DEBUG
#pragma comment(lib,"urg_cpp.lib")
#else
#pragma comment(lib,"urg_cpp.lib")
#endif

// ============================================================================
//  aurglib
//  A helper class for acquiring distance and intensity data from a Hokuyo
//  URG-series 2D LiDAR sensor. Supports threaded measurement, safe access,
//  and distance / distance+intensity modes.
// ============================================================================
class aurglib {
    // Hokuyo URG driver instance
    qrk::Urg_driver urg;

    // Latest fetched distance and intensity data
    std::vector<long> data_distance;
    std::vector<unsigned short> data_intensity;

    long stamp;   // Timestamp from the LiDAR device

    // Measurement type: Distance only, or Distance + Intensity
    qrk::Lidar::measurement_type_t measure_type;

    // Worker thread and related flags
    std::thread hThread;
    std::mutex mtxThread;
    bool loopFlg;               // true while acquisition loop is running

    std::mutex mtxTimeout;
    std::condition_variable cvTimeout;
    bool isClosed;             // used to signal when thread has finished

public:
    // Constructor
    aurglib() : loopFlg(false), isClosed(true) {
    }

    // Destructor — stop thread if active
    ~aurglib() {
        if (loopFlg) end();
    }

    // Thread start routine wrapper
    static unsigned int runThread(void* _param) {
        ((aurglib*)_param)->run();
        return 0;
    }

    // =========================================================================
    //  start()
    //  Opens the LiDAR device and begins continuous measurement in a worker
    //  thread. Allows Serial or Ethernet connection.
    // =========================================================================
    bool start(const char* devname,
        qrk::Lidar::connection_type_t _type = qrk::Lidar::Ethernet,
        qrk::Lidar::measurement_type_t _measure_type = qrk::Urg_driver::Distance)
    {
        if (loopFlg) return false;   // Already running

        // ---- Open the device ----
        if (_type == qrk::Lidar::Ethernet) {
            if (!urg.open(devname, qrk::Urg_driver::Default_port, qrk::Lidar::Ethernet)) {
                fprintf(stderr, "Error on aurglib::start: %s\n", urg.what());
                return false;
            }
        }
        else if (_type == qrk::Lidar::Serial) {
            if (!urg.open(devname, qrk::Urg_driver::Default_baudrate, qrk::Lidar::Serial)) {
                fprintf(stderr, "Error on aurglib::start: %s\n", urg.what());
                return false;
            }
        }
        else {
            return false;
        }

        // ---- Begin measurement mode ----
        measure_type = _measure_type;
        if (!urg.start_measurement(measure_type, -1, 0)) {
            fprintf(stderr, "Error on aurglib::start: %s\n", urg.what());
            return false;
        }

        // ---- Launch worker thread ----
        loopFlg = true;
        isClosed = false;

        std::function<unsigned int(void*)> threadFunc = runThread;
        hThread = std::thread(threadFunc, this);

        return true;
    }

    // =========================================================================
    //  end()
    //  Stops the acquisition loop and waits briefly for the worker thread to
    //  exit cleanly.
    // =========================================================================
    bool end() {
        if (!loopFlg) return false;

        // Notify loop to stop
        {
            std::lock_guard<std::mutex> lock(mtxThread);
            loopFlg = false;
        }

        // Wait up to 500 ms for thread to confirm closure
        {
            std::unique_lock<std::mutex> lock(mtxTimeout);
            if (!cvTimeout.wait_for(lock,
                std::chrono::milliseconds(500),
                [&]() { return isClosed; }))
            {
                fprintf(stderr, "aurglib::end : Stop fetching sensor data timed out.\n");
            }
        }

        // Detach the thread (not a forced kill)
        hThread.detach();

        return true;
    }

    // =========================================================================
    //  getDist()
    //  Copies the latest distance data into distData[1080].
    // =========================================================================
    bool getDist(int distData[1080]) {
        if (!loopFlg) return false;

        std::vector<long> _data_distance;

        {
            std::lock_guard<std::mutex> lock(mtxThread);
            _data_distance = data_distance;
        }

        // Copy up to 1080 points
        for (int i = 0; i < 1080 && i < _data_distance.size(); i++) {
            distData[i] = _data_distance[i];
        }

        return true;
    }

    // =========================================================================
    //  getDistIntensity()
    //  Copies distance and intensity data (only valid if measurement mode is
    //  Distance_intensity).
    // =========================================================================
    bool getDistIntensity(int distData[1080], int intensityData[1080]) {
        if (!loopFlg || measure_type != qrk::Lidar::Distance_intensity)
            return false;

        std::vector<long> _data_distance;
        std::vector<unsigned short> _data_intensity;

        {
            std::lock_guard<std::mutex> lock(mtxThread);
            _data_distance = data_distance;
            _data_intensity = data_intensity;
        }

        for (int i = 0; i < 1080 && i < _data_distance.size(); i++) {
            distData[i] = _data_distance[i];
        }
        for (int i = 0; i < 1080 && i < _data_intensity.size(); i++) {
            intensityData[i] = _data_intensity[i];
        }

        return true;
    }

private:
    // =========================================================================
    //  run()
    //  Worker thread function. Continuously fetches LiDAR data and stores it
    //  in data_distance / data_intensity while loopFlg is true.
    // =========================================================================
    void run() {
        long _stamp = 0;
        std::vector<long> _data_distance;
        std::vector<unsigned short> _data_intensity;

        while (1) {
            // Check for exit request
            {
                std::lock_guard<std::mutex> lock(mtxThread);
                if (!loopFlg) break;
            }

            // ---- Fetch sensor data ----
            if (measure_type == qrk::Lidar::Distance) {
                if (!urg.get_distance(_data_distance, &_stamp)) {
                    fprintf(stderr, "Error on aurglib::run: %s\n", urg.what());
                    {
                        std::lock_guard<std::mutex> lock(mtxThread);
                        loopFlg = false;
                    }
                    break;
                }
            }
            else if (measure_type == qrk::Lidar::Distance_intensity) {
                if (!urg.get_distance_intensity(_data_distance, _data_intensity, &_stamp)) {
                    fprintf(stderr, "Error on aurglib::run: %s\n", urg.what());
                    {
                        std::lock_guard<std::mutex> lock(mtxThread);
                        loopFlg = false;
                    }
                    break;
                }
            }

            // ---- Store updated data ----
            {
                std::lock_guard<std::mutex> lock(mtxThread);

                switch (measure_type) {
                case qrk::Lidar::Distance_intensity:
                    data_intensity = _data_intensity;
                    // fallthrough
                case qrk::Lidar::Distance:
                    data_distance = _data_distance;
                    break;
                }
                stamp = _stamp;
            }

            // Yield CPU time
            std::this_thread::yield();
        }

        // Notify that worker thread is closed
        isClosed = true;
        cvTimeout.notify_all();
    }
};

#endif // __AURGLIB_H__

