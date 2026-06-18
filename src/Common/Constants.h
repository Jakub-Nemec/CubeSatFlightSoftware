#pragma once

namespace cubesat::constants {

// Gravitational parameter of Earth μ = G·M_E [m³/s²]
inline constexpr double MU_EARTH = 3.986004418e14;

// Earth mean radius [m]
inline constexpr double R_EARTH = 6.371e6;

// Earth rotation rate [rad/s]
inline constexpr double OMEGA_EARTH = 7.2921150e-5;

// Earth magnetic dipole moment [T·m³]  (≈ μ₀/(4π) · m_dipole)
inline constexpr double EARTH_DIPOLE_MOMENT = 8.0e15;

// Flight loop rate and step
inline constexpr double FLIGHT_LOOP_HZ = 100.0;
inline constexpr double FLIGHT_LOOP_DT = 1.0 / FLIGHT_LOOP_HZ;

// Mathematical constants
inline constexpr double PI       = 3.14159265358979323846;
inline constexpr double TWO_PI   = 2.0 * PI;
inline constexpr double DEG2RAD  = PI / 180.0;
inline constexpr double RAD2DEG  = 180.0 / PI;

}  // namespace cubesat::constants
