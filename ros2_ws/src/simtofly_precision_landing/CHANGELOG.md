# Changelog

## v0.3.4
- Allow recent high-quality optical-flow corners to maintain PnP/TF pose continuity.
- Preserve source and quality through TF pending work.
- Add conservative DEGRADED tracking; ArUco alone initializes/reinitializes the 3-D track.
- Add STATUS_DEGRADED and source/quality provenance to LandingGuidance.
- Flow-derived guidance is always invalid; MAVROS LandingTarget remains disabled.

## v0.3.3
- Add atomic LandingGuidance, preserve measurement timestamps, and gate on freshness/status.
- Keep MAVROS LandingTarget publication disabled.
