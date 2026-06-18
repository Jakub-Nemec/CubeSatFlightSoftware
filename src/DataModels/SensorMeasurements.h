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
    Quaternion<BodyFrame, InertialFrame> attitude;  // estimated attitude
    double timestamp{0.0};
    bool valid{false};  // must be set to true by the sensor model when a reading is available
};

// Aggregated measurements for one flight loop tick
struct SensorPacket {
    GyroMeasurement     gyro;
    MagnetometerMeasurement magnetometer;
    SunSensorMeasurement    sunSensor;
    StarTrackerMeasurement  starTracker;
};

}  // namespace cubesat
