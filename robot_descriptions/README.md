# Robot-description library

The edge release ships immutable embodiment packages, including their URDFs,
meshes, upstream license and provenance. The first target is SO101 1.0.0, pinned
to The Robot Studio SO-ARM100 commit
`5f6d2b876a53a4872e405b991dd925556c9e38a4` (Apache-2.0).

`catalog.json` pins each package manifest by SHA-256. A manifest lists every
asset's path, size and SHA-256, supported variants, joint names and calibration
convention. Both upstream standard and wrist-camera variants are retained;
the SO101 adapter currently selects the wrist-camera variant. This camera is
upstream's model, not a physical identification of a client's camera.

The generic `rearguard_robot_descriptions` loader verifies the release package
and fetches it into `$XDG_DATA_HOME/rearguard/robot-descriptions/`, defaulting to
`~/.local/share/rearguard/robot-descriptions/`. It verifies copied files before
admission and checks again when cached file metadata changes. It never writes
the checkout, downloads from a moving upstream branch or installs policy SDKs.
A package unavailable in this release requires the ordinary `rearguard update`.

An optional profile configuration pins a package explicitly:

```json
{
  "robot_description": {
    "robot": "so101",
    "version": "1.0.0",
    "manifest_sha256": "61ad6d3d70d0c1bc341167887aa78ae9cf15203c608ccf645990b7db9b183d80"
  }
}
```

Migration `0060_robot_description_sync.sql` carries this reference with normal
profile configuration updates for capable edges. Profiles without an explicit
pin select their embodiment's installed catalog entry. The edge snapshot and
local recovery installation receipt report the resolved package identity.
Profile changes reuse the existing notification/synchronization path.

To add a robot or publish a changed description, create a new version directory,
include its license and exact upstream revision, validate all referenced meshes
and joint conventions, then update the catalog manifest checksum. Do not edit
an already published package version. Robot availability does not automatically
supply a recovery controller for that embodiment.

The upstream SO101 model omits base collision meshes and its gripper mapping
differs from LeRobot's percent convention. The bounded recovery adapter uses
measured driver joint coordinates, preserves the measured gripper, and does
not use this URDF as a claim of workspace collision protection.
