#include <gtest/gtest.h>
#include "Sensors/Magnetometer.h"
#include "DataModels/SatelliteState.h"

using namespace cubesat;

TEST(Magnetometer, MeasurementNearTruth) {
    Magnetometer::Params p;
    p.noiseStddev = 1e-8;
    Magnetometer mag{p, 42};

    SatelliteState state;
    state.attitude = Quaternion<BodyFrame, InertialFrame>::identity();
    const Vector3<BodyFrame> trueB{2e-5, -1e-5, 3e-5};
    mag.update(state, trueB, 0.01);

    const auto m = mag.getMeasurement();
    EXPECT_TRUE(m.valid);
    EXPECT_NEAR(m.field.x(), trueB.x(), 1e-6);
    EXPECT_NEAR(m.field.y(), trueB.y(), 1e-6);
    EXPECT_NEAR(m.field.z(), trueB.z(), 1e-6);
}

TEST(Magnetometer, FaultInvalidatesMeasurement) {
    Magnetometer::Params p;
    Magnetometer mag{p, 42};
    mag.injectFault(true);

    SatelliteState state;
    state.attitude = Quaternion<BodyFrame, InertialFrame>::identity();
    mag.update(state, Vector3<BodyFrame>{0, 0, 1e-5}, 0.01);
    EXPECT_FALSE(mag.getMeasurement().valid);
}

TEST(Magnetometer, Deterministic) {
    Magnetometer::Params p;
    Magnetometer m1{p, 777};
    Magnetometer m2{p, 777};

    SatelliteState state;
    state.attitude = Quaternion<BodyFrame, InertialFrame>::identity();
    const Vector3<BodyFrame> B{1e-5, 2e-5, 3e-5};

    m1.update(state, B, 0.01);
    m2.update(state, B, 0.01);

    EXPECT_DOUBLE_EQ(m1.getMeasurement().field.x(), m2.getMeasurement().field.x());
}
