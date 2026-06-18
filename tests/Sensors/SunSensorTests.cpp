#include <gtest/gtest.h>
#include "Sensors/SunSensor.h"
#include "DataModels/SatelliteState.h"

using namespace cubesat;

TEST(SunSensor, MeasurementUnitVector) {
    SunSensor::Params p;
    p.noiseStddev = 1e-4;
    SunSensor ss{p, 42};

    SatelliteState state;
    state.attitude = Quaternion<BodyFrame, InertialFrame>::identity();
    const Vector3<BodyFrame> sunDir{1, 0, 0};
    ss.update(state, sunDir, true, 0.01);

    const auto m = ss.getMeasurement();
    EXPECT_TRUE(m.sunVisible);
    EXPECT_NEAR(m.sunDirection.norm(), 1.0, 1e-6);
}

TEST(SunSensor, SunNotVisibleFlagsProperly) {
    SunSensor::Params p;
    SunSensor ss{p, 42};

    SatelliteState state;
    state.attitude = Quaternion<BodyFrame, InertialFrame>::identity();
    ss.update(state, Vector3<BodyFrame>{1, 0, 0}, false, 0.01);

    const auto m = ss.getMeasurement();
    EXPECT_FALSE(m.sunVisible);
}

TEST(SunSensor, FaultInvalidates) {
    SunSensor::Params p;
    SunSensor ss{p, 42};
    ss.injectFault(true);

    SatelliteState state;
    state.attitude = Quaternion<BodyFrame, InertialFrame>::identity();
    ss.update(state, Vector3<BodyFrame>{1, 0, 0}, true, 0.01);

    EXPECT_FALSE(ss.isValid());
}
