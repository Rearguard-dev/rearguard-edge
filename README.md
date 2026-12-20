# Rearguard edge

The native CLI for connecting a robot to Rearguard, checking its profile and
monitoring state, and inspecting recorded failure incidents.

Rearguard discovers the robot's ROS graph, records observations, synchronizes
profile changes with the web app, and runs configured failure critics. Approved
recoveries can execute when the installed artifacts and hardware integrations
are ready. The CLI shows configured modes separately from runtime readiness.

This guide describes the CLI in this source version. Check `rearguard --version`
and `rearguard help` for the version installed on your edge computer.

## Install

Production releases support Linux x86_64 on an Ubuntu host compatible with ROS 2
Jazzy. The installer adds missing supported runtime dependencies, downloads the
precompiled release, verifies its SHA-256, and installs it under `~/.harness`.

```bash
curl -fsSL https://rearguard.dev/install | sh
export PATH="$HOME/.harness/bin:$PATH"
rearguard --version
```

## Connect your robot

```bash
rearguard connect --name warehouse-arm
```

In the signed-in Rearguard web app, open **Connect your robot** and enter the
one-time code printed by the CLI. After approval, the edge discovers ROS and
starts the background service. Complete the robot assignment in the web app.

```bash
rearguard status
rearguard profile
rearguard events --follow
```

Use `status` to check whether the service and monitoring are running. Starting
the service or selecting an online mode does not by itself confirm that a
recovery controller is ready.

## Commands

| Command | What it shows or does |
| --- | --- |
| `rearguard connect` | Pair the device, discover ROS, and start the service. |
| `rearguard start` | Start the background service. |
| `rearguard status` | Show service state, robot/profile assignment, ROS domain, critic state and reported recovery readiness. |
| `rearguard stop` | Stop the background service and its managed processes. |
| `rearguard restart` | Restart the service with its saved configuration and show its current status. |
| `rearguard events` | Read device events; add `--follow` to stream them. |
| `rearguard profile` | Show the selected profile, embodiment, failure propositions, linked recovery actions, modes and last-hour incident counts. |
| `rearguard history` | Show the local incident timeline, newest first. |
| `rearguard investigate <id>` | Inspect one incident's detection, evidence coverage, local review and recovery guidance. |
| `rearguard update` | Update the installed edge client through the bundled installer. |
| `rearguard purge` | Stop the service and remove local recordings and state, preserving pairing credentials. |
| `rearguard uninstall` | Remove the installation, local state, pairing credentials and installed PATH entries. |
| `rearguard help` | Show the public command menu. |
| `rearguard --version` | Show the installed version. |

For options and examples, use `rearguard <command> --help`.

### Profile and recovery modes

```bash
rearguard profile
```

The result includes the profile identity and revision, embodiment, each failure
proposition and its linked recovery action, and configured **online** or
**shadow** mode. It calls a profile active only while the supervisor reports
running monitoring with a recent status. Otherwise it shows the selected profile.

Illustrative output, shortened:

```text
rearguard  Profile
  Selected profile  warehouse-pick
  Revision  12
  Embodiment  SO-101
  Monitoring  not confirmed running
  Critic  ready in shadow

  Failure propositions and recoveries
  The object slips during the lift  ·  online
    grasp_loss  ·  detector ready in shadow
    Recovery: Retreat to checkpoint  ·  approved
    Runtime: not confirmed
  The arm makes unexpected contact  ·  shadow
    unexpected_contact  ·  detector ready in shadow
    Recovery: none linked

  Incidents in the last hour
  2 total  ·  1 shadow detected  ·  1 online detected
  0 reported or other  ·  0 detection mode unknown
```

Modes are configured settings; approval of a recovery is separate from its
execution. Last-hour counts use recorded capture wall times and the mode frozen
at detection. Operator reports are separate from model detections. Test
injections and incidents with unknown or future wall times are excluded from
hourly totals.

### Incident history and investigation

```bash
rearguard history                    # last 24 hours, up to 50 entries
rearguard history --hours 1          # last hour
rearguard history --hours 0 --limit 200
```

The timeline shows UTC capture time, historical detection mode, description,
review status, source and an ID for investigation. Unknown capture times remain
labeled as unavailable.

Illustrative timeline entry:

```text
  2026-12-15 08:15:00 UTC  ·  shadow
  The arm makes unexpected contact
  awaiting review  ·  model detection
  c-example-contact
```

Pass an ID from your own history to inspect it:

```bash
rearguard investigate c-example-contact
```

Investigation shows the capture window, detection confidence, recorded evidence
reference, topic coverage, local acceptance status and linked recovery guidance,
jobs and bundles. It accepts candidate, window and linked failure IDs. An
approved recovery match does not establish that a recovery ran or succeeded.
Use the web app for incident review and approvals.

These views read the selected local profile without changing it. History covers
locally retained incidents for that profile. To inspect another saved workflow
store without selecting or activating it:

```bash
rearguard profile --store /path/to/profile-store
rearguard history --store /path/to/profile-store
rearguard investigate INCIDENT_ID --store /path/to/profile-store
```

`profile` reads the local workflow SQLite snapshot and the observer's saved
session state. It makes no backend request and does not replay the device event
journal. History and investigation may also consult that local journal to recover
older marked windows.

### Device events and automation

```bash
rearguard events --follow
rearguard events --after 100 --json
rearguard status --json
rearguard profile --json
rearguard history --hours 1 --json
rearguard investigate INCIDENT_ID --json
```

Use `--json` on supported commands for automation; event JSON is emitted one
record per line. `start` and `stop` also support `--json`.

Readable terminal output uses bronze/copper (`#b9824d`) as its only explicit
color, including success, failure and error labels, and wraps long inspection results.
Success is marked with `✓`; failure and errors use `✗`. Text labels remain
visible, so outcomes are distinguishable when color is disabled too.
Color is disabled when piped, when `NO_COLOR` is set, or with `TERM=dumb`. JSON
output remains uncolored.

## Updates and local data

```bash
rearguard update --check
rearguard update
```

Updates use the bundled release installer, verify the downloaded artifact, and
restart the service. Pairing credentials, profile stores and recordings are
preserved. Observation pauses during the restart. To select a published release,
use `rearguard update --version VERSION`, replacing `VERSION` with its release tag.

First install and updates use the same bronze progress formatting. Successful
checks show readable summaries; a failed step prints its detailed diagnostics.
An upgrade started by an older installed CLI uses that release's bundled
installer, so the new formatting takes effect once the updated installer is used.

State, profile stores, sessions, the event journal and service logs normally live
under `~/.local/state/rearguard` (`$XDG_STATE_HOME/rearguard` when set). Override
the state root with `REARGUARD_STATE_DIR`. Pairing credentials normally live under
`~/.config/rearguard` (`$XDG_CONFIG_HOME/rearguard` when set).

Preview removal before deleting local data or uninstalling:

```bash
rearguard purge --dry-run
rearguard uninstall --dry-run
```

`purge` deletes recordings, profile stores and local state but preserves pairing.
`uninstall` also removes the installation and pairing credentials. Both prompt
before removal unless `--yes` is supplied. Use `update` to upgrade an installation.

## Additional tools and developer reference

`rearguard scan` provides ROS setup discovery and runtime recording.
`rearguard workflow` provides persistent profile/artifact lifecycle and sync tools.
Their grouped help remains available with `--help`.

- [CLI implementation and compatibility reference](tools/harness_cli/README.md)
- [Observation and ROS contract](observation/README.md)
- [Profile workflow](observation/WORKFLOW.md)
- [Recovery integration](docs/recovery-integration.md)
- [Kernel integration, source builds and releases](docs/kernel-development.md)

In the development monorepo this README lives at `edge/README.md`. The release
export copies the contents of `edge/` to the root of `rearguard-edge`, so this
same file becomes its root `README.md` and appears on the repository homepage.
All relative links above stay within the exported edge tree.
