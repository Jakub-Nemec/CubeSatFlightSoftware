#pragma once

// Quaternion convention — documented here for unambiguous reference:
//
//   Hamilton convention, active rotation.
//   q = w + x·i + y·j + z·k,  |q| = 1.
//
//   Quaternion<From, To> represents the rotation that takes a vector expressed
//   in frame 'From' and expresses it in frame 'To':
//
//       v_To = q.rotate(v_From)
//
//   Implemented as: v' = q ⊗ v_pure ⊗ q*
//   where v_pure = (0, v.x, v.y, v.z) is the pure-quaternion embedding.
//
//   Composition:
//       Quaternion<A,B> q_ab, Quaternion<B,C> q_bc
//       q_ab * q_bc  →  Quaternion<A,C>   (first rotate A→B, then B→C)
//       Implementation: q_ab.w*q_bc - q_ab.v × q_bc  (Hamilton product)
//
//   Conjugate (inverse rotation):
//       q_ab.conjugate()  →  Quaternion<B,A>  = (w, -x, -y, -z)
//
//   Attitude kinematics (body angular velocity ω expressed in body frame):
//       q_dot = 0.5 * q ⊗ ω_pure
//   where ω_pure = Quaternion<Body,Body>(0, ωx, ωy, ωz) is the pure quaternion.
//   (Use quaternionDerivative() helper below.)

#include "Vector3.h"
#include "Matrix3.h"
#include <cmath>

namespace cubesat {

template <typename From, typename To>
class Quaternion {
public:
    constexpr Quaternion() noexcept : w_(1), x_(0), y_(0), z_(0) {}
    constexpr Quaternion(double w, double x, double y, double z) noexcept
        : w_(w), x_(x), y_(y), z_(z) {}

    [[nodiscard]] constexpr double w() const noexcept { return w_; }
    [[nodiscard]] constexpr double x() const noexcept { return x_; }
    [[nodiscard]] constexpr double y() const noexcept { return y_; }
    [[nodiscard]] constexpr double z() const noexcept { return z_; }

    static constexpr Quaternion identity() noexcept { return {1, 0, 0, 0}; }

    // Hamilton product: q_AB * q_BC = q_AC
    template <typename Next>
    [[nodiscard]] constexpr Quaternion<From, Next>
    operator*(const Quaternion<To, Next>& rhs) const noexcept {
        return {
            w_ * rhs.w() - x_ * rhs.x() - y_ * rhs.y() - z_ * rhs.z(),
            w_ * rhs.x() + x_ * rhs.w() + y_ * rhs.z() - z_ * rhs.y(),
            w_ * rhs.y() - x_ * rhs.z() + y_ * rhs.w() + z_ * rhs.x(),
            w_ * rhs.z() + x_ * rhs.y() - y_ * rhs.x() + z_ * rhs.w()
        };
    }

    // Rotate a vector from 'From' frame to 'To' frame: v' = q ⊗ v ⊗ q*
    [[nodiscard]] Vector3<To> rotate(const Vector3<From>& v) const noexcept {
        // Efficient formula: v' = v + 2w(q_v × v) + 2(q_v × (q_v × v))
        const double qx = x_, qy = y_, qz = z_;
        const double vx = v.x(), vy = v.y(), vz = v.z();
        // t = 2 * (q_v × v)
        const double tx = 2.0 * (qy * vz - qz * vy);
        const double ty = 2.0 * (qz * vx - qx * vz);
        const double tz = 2.0 * (qx * vy - qy * vx);
        return {
            vx + w_ * tx + qy * tz - qz * ty,
            vy + w_ * ty + qz * tx - qx * tz,
            vz + w_ * tz + qx * ty - qy * tx
        };
    }

    // Inverse rotation (conjugate)
    [[nodiscard]] constexpr Quaternion<To, From> conjugate() const noexcept {
        return {w_, -x_, -y_, -z_};
    }

    [[nodiscard]] double norm() const noexcept {
        return std::sqrt(w_*w_ + x_*x_ + y_*y_ + z_*z_);
    }

    // Unit quaternion.  A (near-)zero or non-finite quaternion does not
    // represent a rotation; identity is returned instead of NaNs.
    [[nodiscard]] Quaternion normalized() const noexcept {
        const double n = norm();
        if (!(n > 1e-300) || !std::isfinite(n)) return identity();
        return {w_/n, x_/n, y_/n, z_/n};
    }

    // Ensure shortest-path representation (canonical form: w ≥ 0)
    [[nodiscard]] constexpr Quaternion canonical() const noexcept {
        return (w_ < 0.0) ? Quaternion{-w_, -x_, -y_, -z_} : *this;
    }

    // Convert to 3×3 rotation matrix R such that v_To = R * v_From
    [[nodiscard]] Matrix3 toRotationMatrix() const noexcept {
        const double w2 = w_*w_, x2 = x_*x_, y2 = y_*y_, z2 = z_*z_;
        return {
            w2+x2-y2-z2,       2*(x_*y_ - w_*z_),  2*(x_*z_ + w_*y_),
            2*(x_*y_ + w_*z_), w2-x2+y2-z2,        2*(y_*z_ - w_*x_),
            2*(x_*z_ - w_*y_), 2*(y_*z_ + w_*x_),  w2-x2-y2+z2
        };
    }

    // Construct from rotation matrix
    [[nodiscard]] static Quaternion fromRotationMatrix(const Matrix3& R) noexcept {
        const double trace = R(0,0) + R(1,1) + R(2,2);
        double w, x, y, z;
        if (trace > 0.0) {
            const double s = 0.5 / std::sqrt(trace + 1.0);
            w = 0.25 / s;
            x = (R(2,1) - R(1,2)) * s;
            y = (R(0,2) - R(2,0)) * s;
            z = (R(1,0) - R(0,1)) * s;
        } else if (R(0,0) > R(1,1) && R(0,0) > R(2,2)) {
            const double s = 2.0 * std::sqrt(1.0 + R(0,0) - R(1,1) - R(2,2));
            w = (R(2,1) - R(1,2)) / s;
            x = 0.25 * s;
            y = (R(0,1) + R(1,0)) / s;
            z = (R(0,2) + R(2,0)) / s;
        } else if (R(1,1) > R(2,2)) {
            const double s = 2.0 * std::sqrt(1.0 + R(1,1) - R(0,0) - R(2,2));
            w = (R(0,2) - R(2,0)) / s;
            x = (R(0,1) + R(1,0)) / s;
            y = 0.25 * s;
            z = (R(1,2) + R(2,1)) / s;
        } else {
            const double s = 2.0 * std::sqrt(1.0 + R(2,2) - R(0,0) - R(1,1));
            w = (R(1,0) - R(0,1)) / s;
            x = (R(0,2) + R(2,0)) / s;
            y = (R(1,2) + R(2,1)) / s;
            z = 0.25 * s;
        }
        return Quaternion{w, x, y, z}.normalized();
    }

    // Construct from axis-angle (axis must be unit vector)
    template <typename F>
    [[nodiscard]] static Quaternion fromAxisAngle(const Vector3<F>& axis, double angle_rad) noexcept {
        const double half = angle_rad * 0.5;
        const double s = std::sin(half);
        return Quaternion{std::cos(half), axis.x()*s, axis.y()*s, axis.z()*s};
    }

    // Quaternion derivative: q_dot = 0.5 * q ⊗ omega_pure
    // omega_body: angular velocity in body frame (From frame when q is body-to-inertial)
    // Returns d(q)/dt as a same-type quaternion (used for RK4 integration)
    [[nodiscard]] constexpr Quaternion derivative(double ox, double oy, double oz) const noexcept {
        // q_dot = 0.5 * q * omega_pure, where omega_pure = {0, ox, oy, oz}
        return {
            0.5 * (-x_ * ox - y_ * oy - z_ * oz),
            0.5 * ( w_ * ox + y_ * oz - z_ * oy),
            0.5 * ( w_ * oy - x_ * oz + z_ * ox),
            0.5 * ( w_ * oz + x_ * oy - y_ * ox)
        };
    }

    // Scalar addition (for RK4 state integration — used as a plain 4-vector)
    [[nodiscard]] constexpr Quaternion operator+(const Quaternion& rhs) const noexcept {
        return {w_+rhs.w_, x_+rhs.x_, y_+rhs.y_, z_+rhs.z_};
    }
    [[nodiscard]] constexpr Quaternion operator*(double s) const noexcept {
        return {w_*s, x_*s, y_*s, z_*s};
    }
    [[nodiscard]] friend constexpr Quaternion operator*(double s, const Quaternion& q) noexcept {
        return q * s;
    }

private:
    double w_, x_, y_, z_;
};

}  // namespace cubesat
