<div align="center">

<img src="docs/banner.svg" alt="Asymmetric Delay Filter for agricultural drone terrain following" width="100%"/>

<br/>

![C++](https://img.shields.io/badge/C%2B%2B-ArduCopter-2f7d1f?style=for-the-badge&logo=cplusplus&logoColor=white)
![Flight controller](https://img.shields.io/badge/FC-Cube%20Orange%2B-5a8a1e?style=for-the-badge)
![Sensor](https://img.shields.io/badge/Radar-NRA24-b45309?style=for-the-badge)
![Mode](https://img.shields.io/badge/Active%20in-AUTO%20mode-8b5a2b?style=for-the-badge)
![Base](https://img.shields.io/badge/ArduCopter-4.8.0--dev-3d6b22?style=for-the-badge)

**Marut Drones · Software Engineering Internship · Summer 2026**

</div>

---

## The problem

Crop-spraying drones hold a fixed height above the canopy using a downward **NRA24 radar**. Over sugarcane, the canopy is broken up by **irrigation wells, channels and missing rows**. When the drone passes over one, the radar suddenly reports the ground as much farther away (3 m jumps to about 6.5 m), and ArduPilot's surface tracker starts to descend into the gap.

The gap itself isn't the danger. Sensing, EKF filtering, the controller and motor spin-down add up to a few hundred milliseconds, and at 3 m/s a typical 3 m gap is crossed in about **one second**. The descent therefore happens as the drone **arrives back over the crop on the far side**, and a heavy spray drone can't reverse fast enough to avoid hitting it.

## The idea: treat up and down differently

A sudden **closer** reading means crop or terrain is rising toward the drone, which is a collision risk, so it is accepted **immediately**. A sudden **farther** reading is usually a gap or dropout, which isn't urgent, so it is **held off for 2.5 s**. If the drop is still there after 2.5 s, it's real terrain and the drone follows it.

<img src="docs/filter_simulation.svg" alt="Simulated radar distance and filter output over a crop gap and a real terrain drop" width="100%"/>

<sub>Plot from <a href="tools/simulate_filter.py"><code>tools/simulate_filter.py</code></a>, which replays the same logic as the C++ on a synthetic flight.</sub>

## What I changed

Two files in ArduCopter. Nothing else in the autopilot is touched.

### [`ArduCopter/Copter.h`](ArduCopter/Copter.h): filter state

Two members added to the `SurfaceTracking` class:

```cpp
uint32_t gap_start_time_ms = 0;         // when a possible gap was first seen (the filter's timer)
float last_valid_surface_dist = 0.01f;  // last accepted canopy distance (the filter's memory)
```

### [`ArduCopter/surface_tracking.cpp`](ArduCopter/surface_tracking.cpp): the filter

Inside `update_surface_offset()`, for downward (ground) tracking in **AUTO** mode:

```cpp
static constexpr float    GAP_DETECT_THRESHOLD_M = 0.5f;
static constexpr uint32_t GAP_HOLD_TIME_MS       = 2500;

if (raw_dist > last_valid_surface_dist + GAP_DETECT_THRESHOLD_M) {     // surface jumped away
    if (gap_start_time_ms == 0) {
        gap_start_time_ms = now_ms;                                   // start the timer
    }
    if (now_ms - gap_start_time_ms < GAP_HOLD_TIME_MS) {
        filtered_alt_m = last_valid_surface_dist;                     // ignore it: hold canopy height
    } else {
        last_valid_surface_dist = raw_dist;                           // persisted: accept as terrain
    }
} else {
    gap_start_time_ms = 0;                                            // closer or level: accept now
    last_valid_surface_dist = raw_dist;
}
```

The filter memory is also cleared when the rangefinder goes unhealthy, when tracking times out, and when switching between ground and ceiling tracking, so a stale value can never carry over.

### Design choices

| Choice | Reason |
|---|---|
| Filter only the **terrain target** | Raw radar data, the EKF and flight logs stay untouched, so logs still show what the radar really saw |
| **AUTO mode only** | The gap hold only runs on automated spray missions. In manual modes the filter memory just tracks the live reading |
| **Rises are never delayed** | The one direction that can cause a crop strike always gets an instant response |
| **2.5 s hold, 0.5 m threshold** | Long enough to cross typical gaps at spray speed, short enough to follow real slopes |
| **Ground surface only** | Upward (ceiling) tracking behaves exactly as stock |

## Where it sits in the stack

```mermaid
flowchart LR
    R[NRA24 radar] -->|UART| D[AP_RangeFinder_USD1_Serial<br/>parse + checksum]
    D --> F[AP_RangeFinder<br/>range checks, health, glitches]
    F --> S["surface_tracking.cpp<br/><b>Asymmetric Delay Filter</b>"]
    S -->|terrain target| P[AC_PosControl<br/>altitude error → climb rate]
    P --> M[Motors]
```

## What's in this repo

This is **not** a full ArduPilot checkout. It holds only the files I changed, at the same paths they have inside ArduPilot, so you can drop them in or apply the patch.

```
Asymmetric_Delay_Filter/
├── ArduCopter/
│   ├── Copter.h                 ← filter state (modified)
│   └── surface_tracking.cpp     ← filter logic (modified)
├── patches/asymmetric_delay_filter.patch   ← the same change as one git patch
├── tools/simulate_filter.py     ← Python replay of the filter, makes the plot above
├── docs/                        ← banner + simulation plot
└── COPYING.txt                  ← ArduPilot GPLv3 licence
```

## Build and flash

The patch is based on ArduPilot `master` at commit [`4b0c2a2`](https://github.com/ArduPilot/ardupilot/commit/4b0c2a22e6280c4ac35078ee7059411e51433bb0) (ArduCopter 4.8.0-dev).

```bash
git clone --recurse-submodules https://github.com/ArduPilot/ardupilot.git
cd ardupilot
git checkout 4b0c2a2 && git submodule update --init --recursive
git apply /path/to/Asymmetric_Delay_Filter/patches/asymmetric_delay_filter.patch

./waf configure --board CubeOrangePlus
./waf copter
# flash build/CubeOrangePlus/bin/arducopter.apj with Mission Planner → Install Firmware → Load custom firmware
```

To try it without hardware, build SITL with `./waf configure --board sitl && ./waf copter` and fly an AUTO mission with a simulated rangefinder. The change is also on the [`terrain-delay-filter`](https://github.com/theadarshbalaji/ardupilot/tree/terrain-delay-filter) branch of my ArduPilot fork.

## Related work from the same internship

- **[Radar Delay Optimization](https://github.com/theadarshbalaji/DelayOptimization)**: radar mounting geometry and UART driver changes that cut sensing latency for the NRA24 and MR72

---

<sub>Adarsh Balaji · <a href="https://www.linkedin.com/in/theadarshbalaji/">LinkedIn</a> · Built on <a href="https://github.com/ArduPilot/ardupilot">ArduPilot</a>, licensed GPLv3 (see COPYING.txt).</sub>
