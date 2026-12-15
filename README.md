# QNX Launch Control

Automatic rocket launch sequence, from countdown to payload deployment,
built on the **QNX Neutrino RTOS** (SDP 8.0) as 15 cooperating processes.

Built for the QNX Global Hackathon, category **Robotics & Medical**
(real-time applications where timing, safety and reliability are critical).

## What it does

* **Countdown** at T-15:00 with a built-in hold and a **Go/No-Go poll** at T-10:00
  across six stations: weather, propulsion, range safety, ground systems,
  launch window, crew.
* **Holds, recycles and scrubs**: any redline holds the count, resume needs a fresh
  all-GO poll, and every hold uses up the launch window.
* **Ignition** at T-3 s with an engine check at T-0 (pad abort if any engine is weak).
* **Flight**: max-Q throttling, MECO, stage separation, second-stage ignition,
  fairing separation, terminal guidance, SECO, orbit check, payload deploy.
* **Range safety**: in-flight abort if the vehicle leaves its corridor.
* **Fault tolerance**: `health_mon` detects a crashed or hung process from missed
  heartbeats and restarts it while everything else keeps running.

## How it uses QNX

| QNX feature | Where |
|---|---|
| Separate processes (microkernel fault isolation) | 15 programs, one job each |
| Synchronous message passing `MsgSend/MsgReceive/MsgReply` | Go/No-Go poll, commands |
| Kernel-enforced deadlines `TimerTimeout` | 200 ms per poll message, no answer = NO-GO |
| Pulses `MsgSendPulse` | redlines, aborts, events, heartbeats (never block) |
| Send hierarchy | messages only go down, pulses go up: deadlock-free |
| Timer pulses `timer_create` | every control loop (no sleep, no busy-waiting) |
| Priorities + priority inheritance | range safety 60 ... telemetry 10 |
| Name service `name_attach/name_open` | processes find each other by name |
| Shared memory + process-shared PI mutex | vehicle state vector |
| Resource manager | `/dev/rocket/telemetry`, `/dev/rocket/board`, `/dev/rocket/cmd` |
| `posix_spawn` with scheduling parameters | automatic restart at the planned priority |

## Layout

```
lc_common/           shared library (headers in public/, code in src/)
lc_*/src/            one Momentics project per process
lc_deploy/           limits.cfg, fault scenarios, target scripts
RUN_COMMANDS.txt     setup, build, run and demo instructions
```

See **RUN_COMMANDS.txt** for everything needed to build and run it.

All limits and vehicle numbers are illustrative values for a simulation.
