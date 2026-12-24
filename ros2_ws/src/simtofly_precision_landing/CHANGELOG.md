# Changelog

## v0.3.7
- Populate MAVROS LandingTarget.distance with the finite, positive 3-D Euclidean range derived from the vehicle-relative target position.
- Reject zero-length and non-finite target position vectors before publishing.
- Preserve v0.3.6 fail-closed pairing, ArUco-only guidance validation, and base_link FLU to MAVROS BODY_FRD handling.
- Keep FCU-facing LandingTarget publication disabled by default.
- Add unit coverage for range calculation and invalid target positions.
- SITL packet reception and autonomous landing remain unverified; this release is not flight validated.

## v0.3.4
- Allow recent high-quality optical-flow corners to maintain PnP/TF pose continuity.
- Preserve source and quality through TF pending work.
- Add conservative DEGRADED tracking; ArUco alone initializes/reinitializes the 3-D track.
- Add STATUS_DEGRADED and source/quality provenance to LandingGuidance.
- Flow-derived guidance is always invalid; MAVROS LandingTarget remains disabled.

## v0.3.3
- Add atomic LandingGuidance, preserve measurement timestamps, and gate on freshness/status.
- Keep MAVROS LandingTarget publication disabled.
