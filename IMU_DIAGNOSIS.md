# IMU reception and visualization diagnosis

Scope: IMU telemetry only. No drive commands, motion parameters, or config.ini changes.

## Conclusion and evidence limits

The supplied Linux capture proves delivery to an independent receiver, not to the
WCS process's socket. The supplied NAV_PARA1 packet is valid for this WCS decoder
and renders successfully in an isolated test of the actual receiver, Qt signal,
model, refresh scheduler, and label-rendering method. The January 2024 JSON date
does not cause rejection. No evidence currently identifies the exact rejection
branch taken by the deployed WCS process. Clock skew, retained sequence state,
and a failed WCS-specific membership/startup remain hypotheses until its new logs
are collected. The historical Linux `Errno 19` in logs/wcs_hmi.log:4179 is a drive
telemetry setup failure, not proof of the current IMU failure.

## Protocol verified against capture

The receiver uses network byte order `!IBBHHIQI`, a 26-byte fixed header:
magic (4), version (1), flags (1), header length (2), topic length (2), JSON length
(4), timestamp (8), sequence (4). The provided first header decodes as:

- Magic UMC1, version 1, flags 0.
- Header length 39 = 26 + 13-byte `IMU/NAV_PARA1`.
- JSON length 330; total 369, matching the captured datagram.
- Envelope timestamp 1790746255478 milliseconds: 2026-09-30 05:30:55.478 UTC.
- Sequence 164914; subsequent captured sequences increase.

This establishes compatibility with the implemented decoder and supplied bytes;
the sender implementation/protocol specification was not available. Sensor
`t.epoch`/`t.iso` are displayed as sensor time, independently of the envelope.

## Path through the project (line numbers after patch)

| Stage | Location | Finding |
| --- | --- | --- |
| Config selection | wcs_hmi/app.py:54, :58; wcs_hmi/config.py:597, :883 | Project-adjacent config.ini overlays optional conservative defaults. Effective local IMU values match the requested group, port, interface, root and 500 ms threshold. Linux file identity must still be checked. |
| Construction/start | wcs_hmi/app.py:88, :89, :140 | One receiver construction site; signal connected before start. Starts regardless of drive simulation mode. No duplicate construction found. |
| Socket | wcs_hmi/transport/imu_multicast.py:121 | Wildcard port bind, reuse enabled, group membership using configured interface. Same membership bytes as imutest.py. Failed explicit join falls back to default interface, now logged. |
| Receive thread | wcs_hmi/transport/imu_multicast.py:164, :172 | Logs first datagram and unexpected thread failure. Only accepted packets emit telemetry. |
| Envelope/JSON | wcs_hmi/transport/imu_multicast.py:221 | Checks UMC1/version, declared lengths, UTF-8 and JSON object. Each failure now has a reason. |
| Topic | wcs_hmi/transport/imu_multicast.py:195 | Case-sensitive configured `IMU/` prefix; supported leaf names match model mapping. Unknown leaves are now logged and rejected. |
| Freshness | wcs_hmi/transport/imu_multicast.py:203 | Envelope age over 500 ms is rejected. JSON sensor time is not consulted. Existing handling of future timestamps (age clamped to zero) is unchanged. |
| Sequence | wcs_hmi/transport/imu_multicast.py:208 | Equal/lower sequence per topic is rejected. Sender reset/wrap while WCS stays running is still rejected; no speculative automatic reset policy was introduced. |
| Model | wcs_hmi/model/drive_state.py:437 | Dict payload mapped by topic leaf to nav_para1, sens_para, etc. Accepted receipt updates freshness and schedules model.changed. |
| Qt handoff | wcs_hmi/app.py:89; wcs_hmi/model/drive_state.py:224 | Worker emission queues delivery to GUI-owned model, verified with real Qt event processing. |
| UI refresh | wcs_hmi/ui/main_window.py:1359, :1420, :3984, :4030 | model.changed schedules 75 ms refresh, then actual labels receive formatted IMU values. |
| Expiry | wcs_hmi/ui/main_window.py:5999; wcs_hmi/model/drive_state.py:311 | 50 ms control timer calls model.tick; IMU receipt age drives STALE display. The IMU receiver connection_changed signal is not wired to this label. |

## Confirmed defects and smallest scoped changes

Only production file changed: `wcs_hmi/transport/imu_multicast.py`.

- Previously, direct stop/start retained `_last_seq_by_topic`, so fresh packets
  below the previous sequence remained rejected after restarting that receiver.
  `start()` now clears receipt/sequence state. Duplicate start on a live worker is
  ignored, preventing two threads on the same socket.
- Failed socket setup now closes the owned socket and writes a persistent traceback.
  Previously setup errors were sent only to the in-memory EventLog.
- Every decoder/filter rejection now has a reason and count, logged at most once
  per reason per five seconds. Stale logs include sender timestamp, receiver
  timestamp, age and threshold; sequence logs include current and previous values.
- Startup logs effective receive settings, bind/membership result and fallback;
  receipt logs first source/length and first accepted packet per topic.
- Connection freshness is refreshed even when traffic is continuously rejected;
  worker exit marks its connection stopped. This fixes receiver status, while the
  separate UI/model stale calculation was already independent of that signal.
- Non-object JSON and unsupported topic leaves are rejected before they can falsely
  mark the receiver live without populating displayed telemetry.

The freshness threshold and sequence checks remain enabled. This patch fixes the
reproduced lifecycle/diagnostic defects; it does not establish that one caused the
reported live incident or compensate for an unmeasured sender/receiver clock offset.

## Validation

`python -m pytest tests/test_imu_telemetry.py -q`

19 tests cover the exact captured NAV header/payload, representative sensor packet,
500/501 ms boundary, old sensor date, duplicate/reset sequence rejection, malformed
packets, reason-log throttling, startup/restart, socket membership and cleanup,
unexpected thread errors, real worker-to-Qt delivery, timed label rendering, and
LIVE-to-STALE transition. Tests use mocked sockets; no packets or commands are sent.

Combined IMU/config/drive-state run: 35 passed, 1 failed. The unrelated
`tests/test_drive_state_feedback.py:148` test
`test_axis_state_target_does_not_seed_commanded_reference` also fails when run
alone, without importing the IMU receiver. Drive code was not changed.

## Checks on deployed Linux

Install the changed receiver file in the actual running project. Restart WCS only
at an operator-approved idle opportunity; no live application was started here.
Read the `MAIN WINDOW LOADED` entry for the active config/source paths, then inspect:

```bash
grep -E 'MAIN WINDOW LOADED|IMU' /home/wcs/wcs_control_console_v6/logs/wcs_hmi.log | tail -100
ip -br -4 addr show enp3s0
ip maddr show dev enp3s0
ss -ulnp 'sport = :50020'
date -u '+%Y-%m-%dT%H:%M:%S.%3NZ'
```

Log paths are relative to the process working directory when `log_dir=logs`; adjust
the example if WCS is launched elsewhere. `ss` may need sudo to show process owners.

- No IMU startup entry: verify deployed source/config and whether startup reaches
  app.py:140. Do not infer receipt merely from tcpdump or another Python process.
- Setup/join error or fallback: verify the WCS process network namespace/interface.
- First datagram followed by `reason=stale`: compare logged `packet_ms` and
  `receiver_ms`; confirm sender and WCS clock synchronization before correcting it.
  Do not disable freshness or raise the limit to mask a large clock error.
- `reason=sequence`: check publisher reset/restart or wrap. Restarting just the
  receiver now resets its baseline; automatic sender-session recovery needs an
  explicit protocol policy.
- First accepted NAV_PARA1/SENS_PARA but blank page: capture GUI exceptions and
  confirm the running build. The local real-Qt path passes; deployed event-loop
  behavior, process duplication and socket delivery are not remotely verified.

Further data needed for exact live root cause: the new IMU log entries from the
deployed process during the failure, with contemporaneous receiver clock output.
