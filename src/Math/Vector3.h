#pragma once

#include <cmath>

namespace cubesat {

// Frame-safe 3D vector.
// The Frame template parameter is a tag (e.g. InertialFrame, BodyFrame).
// Adding vectors from different frames is a compile error by design.
//
// Convention: right-handed coordinate system.
template <typename Frame>
class Vector3 {
public:
    constexpr Vector3() noexcept : x_(0), y_(0), z_(0) {}
    constexpr Vector3(double x, double y, double z) noexcept : x_(x), y_(y), z_(z) {}

    [[nodiscard]] constexpr double x() const noexcept { return x_; }
    [[nodiscard]] constexpr double y() const noexcept { return y_; }
    [[nodiscard]] constexpr double z() const noexcept { return z_; }

    // In-frame arithmetic
    [[nodiscard]] constexpr Vector3 operator+(const Vector3& rhs) const noexcept {
        return {x_ + rhs.x_, y_ + rhs.y_, z_ + rhs.z_};
    }
    [[nodiscard]] constexpr Vector3 operator-(const Vector3& rhs) const noexcept {
        return {x_ - rhs.x_, y_ - rhs.y_, z_ - rhs.z_};
    }
    [[nodiscard]] constexpr Vector3 operator*(double s) const noexcept {
        return {x_ * s, y_ * s, z_ * s};
    }
    [[nodiscard]] constexpr Vector3 operator/(double s) const noexcept {
        return {x_ / s, y_ / s, z_ / s};
    }
    [[nodiscard]] constexpr Vector3 operator-() const noexcept {
        return {-x_, -y_, -z_};
    }

    constexpr Vector3& operator+=(const Vector3& rhs) noexcept {
        x_ += rhs.x_; y_ += rhs.y_; z_ += rhs.z_; return *this;
    }
    constexpr Vector3& operator-=(const Vector3& rhs) noexcept {
        x_ -= rhs.x_; y_ -= rhs.y_; z_ -= rhs.z_; return *this;
    }
    constexpr Vector3& operator*=(double s) noexcept {
        x_ *= s; y_ *= s; z_ *= s; return *this;
    }

    [[nodiscard]] constexpr double dot(const Vector3& rhs) const noexcept {
        return x_ * rhs.x_ + y_ * rhs.y_ + z_ * rhs.z_;
    }

    [[nodiscard]] constexpr Vector3 cross(const Vector3& rhs) const noexcept {
        return {
            y_ * rhs.z_ - z_ * rhs.y_,
            z_ * rhs.x_ - x_ * rhs.z_,
            x_ * rhs.y_ - y_ * rhs.x_
        };
    }

    [[nodiscard]] double norm() const noexcept {
        return std::sqrt(x_ * x_ + y_ * y_ + z_ * z_);
    }

    [[nodiscard]] double normSquared() const noexcept {
        return x_ * x_ + y_ * y_ + z_ * z_;
    }

    // Unit vector in the same direction.  A (near-)zero vector has no
    // direction and is returned unchanged instead of producing NaNs.
    [[nodiscard]] Vector3 normalized() const noexcept {
        const double n = norm();
        if (n < 1e-300) return *this;
        return {x_ / n, y_ / n, z_ / n};
    }

    [[nodiscard]] bool isZero(double tol = 1e-15) const noexcept {
        return normSquared() < tol * tol;
    }

    constexpr bool operator==(const Vector3& rhs) const noexcept {
        return x_ == rhs.x_ && y_ == rhs.y_ && z_ == rhs.z_;
    }

private:
    double x_, y_, z_;
};

// Scalar-on-left multiplication
template <typename Frame>
[[nodiscard]] constexpr Vector3<Frame> operator*(double s, const Vector3<Frame>& v) noexcept {
    return v * s;
}

}  // namespace cubesat
