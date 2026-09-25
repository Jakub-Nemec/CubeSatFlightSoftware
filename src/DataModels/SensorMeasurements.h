#pragma once

#include "Math/Vector3.h"
#include "Math/Quaternion.h"
#include "Common/Types.h"

namespace cubesat {

struct GyroMeasurement {
    Vector3<BodyFrame> angularVelocity;  // [rad/s], includes noise + bias
    double timestamp{0.0};
    bool valid{true};
};

struct MagnetometerMeasurement {
    Vector3<BodyFrame> field;  // [T], magnetic field in body frame
    double timestamp{0.0};
    bool valid{true};
};

struct SunSensorMeasurement {
    Vector3<BodyFrame> sunDirection;  // unit vector toward Sun in body frame
    double timestamp{0.0};
    bool valid{true};
    bool sunVisible{true};
};

struct StarTrackerMeasurement {
    Quaternion<BodyFrame, InertialFrame> attitude;  // measured attitude
    double timestamp{0.0};
    bool valid{true};    // sensor healthy (false = hardware failure)
    bool fresh{false};   // a new attitude solution was produced this tick
};

// Aggregated measurements for one flight loop tick
struct SensorPacket {
    GyroMeasurement     gyro;
    MagnetometerMeasurement magnetometer;
    SunSensorMeasurement    sunSensor;
    StarTrackerMeasurement  starTracker;
};

}  // namespace cubesat
