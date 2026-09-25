#include <gtest/gtest.h>
#include "Sensors/StarTracker.h"
#include <cmath>

using namespace cubesat;

namespace {
double angleDeg(const Quaternion<BodyFrame, InertialFrame>& a,
                const Quaternion<BodyFrame, InertialFrame>& b) {
    const double d = a.w()*b.w() + a.x()*b.x() + a.y()*b.y() + a.z()*b.z();
    return 2.0 * std::acos(std::min(std::abs(d), 1.0)) * 180.0 / M_PI;
}
}  // namespace

TEST(StarTracker, ProducesSolutionsAtUpdateRate) {
    StarTracker::Params p;
    p.updateRateHz = 5.0;
    StarTracker st{p};
    SatelliteState s;
    int fresh = 0;
    for (int i = 0; i < 1000; ++i) {  // 10 s at 100 Hz
        st.update(s, 0.01);
        if (st.getMeasurement().fresh) ++fresh;
    }
    EXPECT_NEAR(fresh, 50, 1);
}

TEST(StarTracker, LosesLockAtHighRate) {
    StarTracker st{StarTracker::Params{}};
    SatelliteState s;
    s.angularVelocity = Vector3<BodyFrame>{0.1, 0, 0};  // well above maxRate
    for (int i = 0; i < 100; ++i) {
        st.update(s, 0.01);
        EXPECT_FALSE(st.getMeasurement().fresh);
        EXPECT_TRUE(st.getMeasurement().valid);  // no lock is not a failure
    }
}

TEST(StarTracker, NoiseMatchesSigma) {
    StarTracker::Params p;
    p.noiseStddev  = 1e-3;      // per-axis [rad]
    p.updateRateHz = 100.0;
    StarTracker st{p, 7};
    SatelliteState s;
    s.attitude = Quaternion<BodyFrame, InertialFrame>::fromAxisAngle(
        Vector3<BodyFrame>{0, 1, 0}, 0.7);

    double sumSq = 0.0;
    int n = 0;
    for (int i = 0; i < 5000; ++i) {
        st.update(s, 0.01);
        const auto m = st.getMeasurement();
        if (!m.fresh) continue;
        const double a = angleDeg(m.attitude, s.attitude) * M_PI / 180.0;
        sumSq += a * a;
        ++n;
    }
    // Total angle of a 3-axis isotropic error: E[θ²] = 3σ²
    const double rms = std::sqrt(sumSq / n);
    EXPECT_NEAR(rms, std::sqrt(3.0) * p.noiseStddev, 0.1 * std::sqrt(3.0) * p.noiseStddev);
}

TEST(StarTracker, FaultMakesMeasurementInvalid) {
    StarTracker st{StarTracker::Params{}};
    st.injectFault(true);
    SatelliteState s;
    st.update(s, 0.01);
    EXPECT_FALSE(st.getMeasurement().valid);
    EXPECT_FALSE(st.getMeasurement().fresh);
}
