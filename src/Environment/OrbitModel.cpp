#include "OrbitModel.h"
#include "Math/RK4.h"
#include <cmath>

namespace cubesat {

namespace {
using namespace constants;

struct OrbState {
    double rx, ry, rz;
    double vx, vy, vz;

    OrbState operator+(const OrbState& o) const noexcept {
        return {rx+o.rx, ry+o.ry, rz+o.rz, vx+o.vx, vy+o.vy, vz+o.vz};
    }
    OrbState operator*(double s) const noexcept {
        return {rx*s, ry*s, rz*s, vx*s, vy*s, vz*s};
    }
};

OrbState twoBodyDeriv(const OrbState& x, double /*t*/) {
    const double r2   = x.rx*x.rx + x.ry*x.ry + x.rz*x.rz;
    const double r    = std::sqrt(r2);
    const double r3   = r2 * r;
    const double coef = -MU_EARTH / r3;
    return {x.vx, x.vy, x.vz,
            coef*x.rx, coef*x.ry, coef*x.rz};
}
}  // namespace

OrbitModel OrbitModel::circular(double altitude_m, double inclination_rad) {
    const double r    = R_EARTH + altitude_m;
    const double v_c  = std::sqrt(MU_EARTH / r);
    // Place satellite on the +X axis in the equatorial plane, moving in +Y direction
    // Inclined orbit: tilt velocity into XZ plane by inclination angle
    const Vector3<InertialFrame> r0{r, 0.0, 0.0};
    const Vector3<InertialFrame> v0{
        0.0,
        v_c * std::cos(inclination_rad),
        v_c * std::sin(inclination_rad)
    };
    return OrbitModel{r0, v0};
}

OrbitModel::OrbitModel(Vector3<InertialFrame> r0, Vector3<InertialFrame> v0)
    : r_(r0), v_(v0) {}

void OrbitModel::step(double dt) {
    OrbState s{r_.x(), r_.y(), r_.z(), v_.x(), v_.y(), v_.z()};
    s = rk4_step<OrbState>(s, t_, dt, twoBodyDeriv);
    r_ = {s.rx, s.ry, s.rz};
    v_ = {s.vx, s.vy, s.vz};
    t_ += dt;
}

Vector3<InertialFrame> OrbitModel::sunDirectionECI() const noexcept {
    constexpr double omega_sun = TWO_PI / (365.25 * 24.0 * 3600.0);  // rad/s
    constexpr double obliquity = 23.44 * DEG2RAD;
    const double lambda = omega_sun * t_;  // ecliptic longitude of the Sun
    return {std::cos(lambda),
            std::sin(lambda) * std::cos(obliquity),
            std::sin(lambda) * std::sin(obliquity)};
}

bool OrbitModel::inEclipse() const noexcept {
    const Vector3<InertialFrame> s = sunDirectionECI();
    const double along = r_.dot(s);
    if (along >= 0.0) return false;                     // on the sunlit side
    const Vector3<InertialFrame> perp = r_ - s * along;  // distance from Earth–Sun line
    return perp.norm() < R_EARTH;
}

double OrbitModel::period() const noexcept {
    const double r = radius();
    return TWO_PI * std::sqrt(r*r*r / constants::MU_EARTH);
}

}  // namespace cubesat
