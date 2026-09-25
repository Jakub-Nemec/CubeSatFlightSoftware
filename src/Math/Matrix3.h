#pragma once

#include "Vector3.h"
#include <array>
#include <cmath>

namespace cubesat {

// 3×3 matrix — frame-neutral linear algebra primitive.
// Used for inertia tensors, rotation matrices, and intermediate computations.
// For cross-frame rotations, use Quaternion<From, To> which wraps this.
class Matrix3 {
public:
    constexpr Matrix3() noexcept : d_{} {}

    // Row-major construction: m[row][col]
    constexpr Matrix3(double m00, double m01, double m02,
                      double m10, double m11, double m12,
                      double m20, double m21, double m22) noexcept
        : d_{{{{m00, m01, m02}}, {{m10, m11, m12}}, {{m20, m21, m22}}}}
    {}

    static constexpr Matrix3 identity() noexcept {
        return {1, 0, 0,
                0, 1, 0,
                0, 0, 1};
    }

    static constexpr Matrix3 zero() noexcept { return {}; }

    [[nodiscard]] constexpr double operator()(int row, int col) const noexcept {
        return d_[static_cast<std::size_t>(row)][static_cast<std::size_t>(col)];
    }
    [[nodiscard]] constexpr double& operator()(int row, int col) noexcept {
        return d_[static_cast<std::size_t>(row)][static_cast<std::size_t>(col)];
    }

    // Matrix-matrix product
    [[nodiscard]] constexpr Matrix3 operator*(const Matrix3& rhs) const noexcept {
        Matrix3 result{};
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                for (int k = 0; k < 3; ++k)
                    result(i, j) += (*this)(i, k) * rhs(k, j);
        return result;
    }

    // Matrix-vector product — frame-neutral (caller responsible for frame semantics)
    template <typename Frame>
    [[nodiscard]] constexpr Vector3<Frame> operator*(const Vector3<Frame>& v) const noexcept {
        return {
            d_[0][0] * v.x() + d_[0][1] * v.y() + d_[0][2] * v.z(),
            d_[1][0] * v.x() + d_[1][1] * v.y() + d_[1][2] * v.z(),
            d_[2][0] * v.x() + d_[2][1] * v.y() + d_[2][2] * v.z()
        };
    }

    [[nodiscard]] constexpr Matrix3 operator+(const Matrix3& rhs) const noexcept {
        Matrix3 result{};
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                result(i, j) = (*this)(i, j) + rhs(i, j);
        return result;
    }

    [[nodiscard]] constexpr Matrix3 operator*(double s) const noexcept {
        Matrix3 result{};
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                result(i, j) = (*this)(i, j) * s;
        return result;
    }

    [[nodiscard]] constexpr Matrix3 transpose() const noexcept {
        return {d_[0][0], d_[1][0], d_[2][0],
                d_[0][1], d_[1][1], d_[2][1],
                d_[0][2], d_[1][2], d_[2][2]};
    }

    [[nodiscard]] double determinant() const noexcept {
        return d_[0][0] * (d_[1][1] * d_[2][2] - d_[1][2] * d_[2][1])
             - d_[0][1] * (d_[1][0] * d_[2][2] - d_[1][2] * d_[2][0])
             + d_[0][2] * (d_[1][0] * d_[2][1] - d_[1][1] * d_[2][0]);
    }

    // General 3×3 inverse (adjugate / determinant).
    // A singular matrix has no inverse: the zero matrix is returned, so check
    // isInvertible() first wherever singularity is possible.
    [[nodiscard]] bool isInvertible(double tol = 1e-15) const noexcept {
        return std::abs(determinant()) > tol;
    }

    [[nodiscard]] Matrix3 inverse() const noexcept {
        const double det = determinant();
        if (!(std::abs(det) > 1e-300)) return zero();
        Matrix3 inv{};
        inv(0, 0) = (d_[1][1]*d_[2][2] - d_[1][2]*d_[2][1]) / det;
        inv(0, 1) = (d_[0][2]*d_[2][1] - d_[0][1]*d_[2][2]) / det;
        inv(0, 2) = (d_[0][1]*d_[1][2] - d_[0][2]*d_[1][1]) / det;
        inv(1, 0) = (d_[1][2]*d_[2][0] - d_[1][0]*d_[2][2]) / det;
        inv(1, 1) = (d_[0][0]*d_[2][2] - d_[0][2]*d_[2][0]) / det;
        inv(1, 2) = (d_[0][2]*d_[1][0] - d_[0][0]*d_[1][2]) / det;
        inv(2, 0) = (d_[1][0]*d_[2][1] - d_[1][1]*d_[2][0]) / det;
        inv(2, 1) = (d_[0][1]*d_[2][0] - d_[0][0]*d_[2][1]) / det;
        inv(2, 2) = (d_[0][0]*d_[1][1] - d_[0][1]*d_[1][0]) / det;
        return inv;
    }

    // Trace
    [[nodiscard]] constexpr double trace() const noexcept {
        return d_[0][0] + d_[1][1] + d_[2][2];
    }

private:
    std::array<std::array<double, 3>, 3> d_;
};

inline constexpr Matrix3 operator*(double s, const Matrix3& m) noexcept { return m * s; }

}  // namespace cubesat
