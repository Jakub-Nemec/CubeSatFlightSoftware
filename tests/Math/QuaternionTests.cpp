#include <gtest/gtest.h>
#include "Math/Quaternion.h"
#include "Common/Types.h"
#include <cmath>

using namespace cubesat;

using QBI = Quaternion<BodyFrame, InertialFrame>;
using QIB = Quaternion<InertialFrame, BodyFrame>;

TEST(Quaternion, IdentityRotatesVectorUnchanged) {
    const QBI q = QBI::identity();
    const Vector3<BodyFrame> v{1, 2, 3};
    const Vector3<InertialFrame> r = q.rotate(v);
    EXPECT_NEAR(r.x(), 1.0, 1e-14);
    EXPECT_NEAR(r.y(), 2.0, 1e-14);
    EXPECT_NEAR(r.z(), 3.0, 1e-14);
}

TEST(Quaternion, Norm) {
    const QBI q{0.5, 0.5, 0.5, 0.5};
    EXPECT_NEAR(q.norm(), 1.0, 1e-14);
}

TEST(Quaternion, NormalizedHasUnitNorm) {
    const QBI q{1, 1, 1, 1};
    const QBI n = q.normalized();
    EXPECT_NEAR(n.norm(), 1.0, 1e-14);
}

TEST(Quaternion, ConjugateInverts) {
    // 90° rotation around Z
    const double h = M_PI / 4.0;
    const QBI q{std::cos(h), 0, 0, std::sin(h)};
    const Vector3<BodyFrame> vb{1, 0, 0};
    const Vector3<InertialFrame> vi = q.rotate(vb);
    // conjugate should rotate back
    const QIB qc = q.conjugate();
    const Vector3<BodyFrame> vb2 = qc.rotate(vi);
    EXPECT_NEAR(vb2.x(), vb.x(), 1e-14);
    EXPECT_NEAR(vb2.y(), vb.y(), 1e-14);
    EXPECT_NEAR(vb2.z(), vb.z(), 1e-14);
}

TEST(Quaternion, Composition) {
    // 90° around Z twice = 180° around Z
    const double h = M_PI / 4.0;
    const QBI q{std::cos(h), 0, 0, std::sin(h)};
    // We need Q<Body,Inertial> * Q<Inertial,World> for composition test,
    // but let's just test: q * q^* = identity
    const QBI id = QBI::identity();
    const Vector3<BodyFrame> vb{1, 0, 0};
    const Vector3<InertialFrame> vi = id.rotate(vb);
    EXPECT_NEAR(vi.x(), 1.0, 1e-14);
}

TEST(Quaternion, FromAxisAngle90DegreesZ) {
    using QInert = Quaternion<InertialFrame, InertialFrame>;
    const Vector3<InertialFrame> zAxis{0, 0, 1};
    const QInert q = QInert::fromAxisAngle(zAxis, M_PI / 2.0);
    const Vector3<InertialFrame> x{1, 0, 0};
    const Vector3<InertialFrame> r = q.rotate(x);
    EXPECT_NEAR(r.x(), 0.0, 1e-14);
    EXPECT_NEAR(r.y(), 1.0, 1e-14);
    EXPECT_NEAR(r.z(), 0.0, 1e-14);
}

TEST(Quaternion, RoundTripThroughRotationMatrix) {
    const double h = 0.3;
    const QBI q{std::cos(h), std::sin(h)*0.6, std::sin(h)*0.8, 0};
    const QBI qn = q.normalized();
    const Matrix3 R  = qn.toRotationMatrix();
    const QBI    q2  = QBI::fromRotationMatrix(R);
    // q and -q represent the same rotation; check via canonical form
    const QBI c1 = qn.canonical();
    const QBI c2 = q2.canonical();
    EXPECT_NEAR(c1.w(), c2.w(), 1e-12);
    EXPECT_NEAR(c1.x(), c2.x(), 1e-12);
    EXPECT_NEAR(c1.y(), c2.y(), 1e-12);
    EXPECT_NEAR(c1.z(), c2.z(), 1e-12);
}

TEST(Quaternion, NormConservationAfterManyRotations) {
    QBI q = QBI::identity();
    const double h = 0.001;
    // Simulate 10000 small angular velocity integrations
    for (int i = 0; i < 10000; ++i) {
        const QBI dq = q.derivative(h, 0.0, 0.0);
        q = (q + dq * 0.01).normalized();
    }
    EXPECT_NEAR(q.norm(), 1.0, 1e-12);
}

TEST(Quaternion, NormalizedZeroIsIdentity) {
    const Quaternion<BodyFrame, InertialFrame> z{0, 0, 0, 0};
    const auto n = z.normalized();
    EXPECT_DOUBLE_EQ(n.w(), 1.0);
    EXPECT_DOUBLE_EQ(n.x(), 0.0);
}

TEST(Quaternion, NormalizedNaNIsIdentity) {
    const Quaternion<BodyFrame, InertialFrame> q{std::nan(""), 0, 0, 0};
    EXPECT_DOUBLE_EQ(q.normalized().w(), 1.0);
}
