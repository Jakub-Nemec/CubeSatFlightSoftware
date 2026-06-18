#pragma once

// Strong unit types — arithmetic is defined only within the same unit.
// Cross-unit arithmetic is intentionally absent to catch bugs at compile time.

namespace cubesat {

template <typename Tag>
class Scalar {
public:
    constexpr explicit Scalar(double v = 0.0) noexcept : value_(v) {}

    [[nodiscard]] constexpr double value() const noexcept { return value_; }

    constexpr Scalar  operator+(Scalar other) const noexcept { return Scalar{value_ + other.value_}; }
    constexpr Scalar  operator-(Scalar other) const noexcept { return Scalar{value_ - other.value_}; }
    constexpr Scalar  operator*(double s)     const noexcept { return Scalar{value_ * s}; }
    constexpr Scalar  operator/(double s)     const noexcept { return Scalar{value_ / s}; }
    constexpr Scalar  operator-()             const noexcept { return Scalar{-value_}; }
    constexpr Scalar& operator+=(Scalar other) noexcept { value_ += other.value_; return *this; }
    constexpr Scalar& operator-=(Scalar other) noexcept { value_ -= other.value_; return *this; }
    constexpr bool    operator<(Scalar other)  const noexcept { return value_ < other.value_; }
    constexpr bool    operator>(Scalar other)  const noexcept { return value_ > other.value_; }
    constexpr bool    operator<=(Scalar other) const noexcept { return value_ <= other.value_; }
    constexpr bool    operator>=(Scalar other) const noexcept { return value_ >= other.value_; }
    constexpr bool    operator==(Scalar other) const noexcept { return value_ == other.value_; }

private:
    double value_;
};

template <typename Tag>
constexpr Scalar<Tag> operator*(double s, Scalar<Tag> u) noexcept {
    return u * s;
}

// Unit tags
struct RadiansTag {};
struct DegreesTag {};
struct MetersTag {};
struct MetersPerSecondTag {};
struct NewtonMetersTag {};
struct TeslaTag {};
struct KilogramsTag {};
struct KilogramMetersSquaredTag {};
struct AmperesMetersSquaredTag {};
struct SecondsTag {};
struct HertzTag {};
struct RadiansPerSecondTag {};
struct NewtonsTag {};
struct WattsTag {};

// Named unit types
using Radians           = Scalar<RadiansTag>;
using Degrees           = Scalar<DegreesTag>;
using Meters            = Scalar<MetersTag>;
using MetersPerSecond   = Scalar<MetersPerSecondTag>;
using NewtonMeters      = Scalar<NewtonMetersTag>;
using Tesla             = Scalar<TeslaTag>;
using Kilograms         = Scalar<KilogramsTag>;
using KgM2              = Scalar<KilogramMetersSquaredTag>;
using AmpereM2          = Scalar<AmperesMetersSquaredTag>;
using Seconds           = Scalar<SecondsTag>;
using Hertz             = Scalar<HertzTag>;
using RadPerSec         = Scalar<RadiansPerSecondTag>;
using Newtons           = Scalar<NewtonsTag>;
using Watts             = Scalar<WattsTag>;

// Literal helpers
namespace literals {
constexpr Radians    operator""_rad(long double v)   { return Radians{static_cast<double>(v)}; }
constexpr Degrees    operator""_deg(long double v)   { return Degrees{static_cast<double>(v)}; }
constexpr Meters     operator""_m  (long double v)   { return Meters{static_cast<double>(v)}; }
constexpr Seconds    operator""_s  (long double v)   { return Seconds{static_cast<double>(v)}; }
constexpr Kilograms  operator""_kg (long double v)   { return Kilograms{static_cast<double>(v)}; }
}  // namespace literals

}  // namespace cubesat
