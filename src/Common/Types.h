#pragma once

// Reference frame tags — using these as template parameters enforces frame safety.
// Adding Vector3<BodyFrame> to Vector3<InertialFrame> is a compile error.

namespace cubesat {

// Reference frame tags (empty structs used purely as compile-time labels)
struct InertialFrame {};   // ECI: Earth-Centred Inertial
struct BodyFrame    {};    // Spacecraft body frame
struct OrbitalFrame {};    // Local orbital (LVLH) frame
struct ECEFFrame    {};    // Earth-Centred Earth-Fixed

// Convenient aliases used in sensor/actuator interfaces
using Inertial = InertialFrame;
using Body     = BodyFrame;
using Orbital  = OrbitalFrame;

}  // namespace cubesat
