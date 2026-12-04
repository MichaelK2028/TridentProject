# TurtleBot 4 Block Delivery — Quick Demo (step unloading)

## NEWEST: fix for "the piston dropped two blocks" (first powered run, 2026-12-03)

**What happened.** Navigation, first-block recognition and the RED trip all worked. Then one continuous 0.47 s push at duty 5500 used the whole measured stroke (0.46 s) and pushed **two** blocks off. The camera saw the front block move only 2 px and then no block at all: at ~5 cm, blocks moving at that speed are not recognised by the Pixy, so the program was blind exactly when it needed to stop.

**What changed.**
1. **Step unloading** (`step_s`, default 0.06 s). The piston pushes for 0.06 s, writes neutral, waits 0.10 s for the crank to stop (`step_settle_s`), then reads the camera with everything still for 0.15 s (`step_look_s`). It only pushes again if the next block is not yet in front. All decisions use frames taken with the motor stopped.
2. **New "next block" rule.** It no longer waits for the next block to reach the exact spot where the first one stood (with your close camera that window was only a few mm wide, and every push overshot it). The next block counts when the old front block has **left the camera view** and a different block is in front: its back edge jumped back, or the old block had been pushed onto the image edge and the front blob is now clear of it, or the colour changed. It also needs **5 frames in a row**, and then a **0.3 s re-check with the motor stopped**. If the old block shows up again in that re-check, it was a camera dropout, and the piston keeps pushing.
3. **Touching blocks of the same colour** (Pixy sees them as one blob, like the 295-px red blob in your camera test) go to the same station. So the piston keeps pushing until the colour in front changes or the lane is empty. No trip is lost.
4. **The end of the row** is recognised by the lane being empty with the motor stopped (6+ frames, then a 0.3 s re-check).
5. If two blocks of **different** colours leave at once and the camera can see it, the run stops with the fault "two blocks appear to have been pushed off".

**Second powered run (2026-12-03, step_s 0.1): one block off, then it stopped.** The yellow front block fell during the first step, before any stationary check had seen it move. The program then insisted on seeing the old block move, so it kept stepping until the budget ran out, with the next two blocks still on the platform. **Fixed:** the block now in front also counts as movement evidence when its front edge is clearly ahead of where the old block's back edge started (40 % of a block). A dropout of the front block can't fake this, because the block behind it would still be at its starting place. A test replays this run for all 39 arrangements and checks that exactly one colour group leaves per stop.

**Re-measure the travel times in steps.** `measure budget` and `measure eject` in `motor_test.py` now push in the same steps as the demo (`step_s` on, then the settle and look pause). Each restart costs a little travel, so a stroke takes more motor-on time in steps than in one continuous push. The 0.46 s you measured continuously is too short for three blocks in steps. Measure both again after changing `step_s`.

**Tuning from the terminal (no code edits):**
```bash
python3 delivery_controller.py --demo-set step_s=0.08          # longer steps if 0.06 s doesn't move the piston
python3 delivery_controller.py --demo-set step_settle_s=0.15   # if the crank still coasts when the camera looks
python3 delivery_controller.py --demo-set step_s=0             # back to one continuous push
```
The forward budget counts motor-on time. If short steps move the piston less than a continuous run, the budget can run out before the last block. If you see "forward travel budget used up" with blocks still on the platform, increase `step_s`.

**Limitation.** The camera can't see the platform edge. "Left the camera view" is taken to mean "fell off". Check this on the first run: each time the log says "the old front block has left the camera view", that block should already have fallen.

---

## Previous version: your camera geometry (from your camera test, 2026-12-03)

Your camera test showed the red block at centre x≈168 y≈129, w≈295 h≈155, edges L≈20 R=316 T≈51 **B=205–207** in a 316×208 image. Two problems followed from that:

1. **"REJECTED: top/bottom cut off by image edge" (flickering).** The block's bottom edge touches the last image row (207). The blocks ride at a fixed height on the platform, so touching the top or bottom doesn't hide any of the block's length along the push. The demo now **allows top/bottom contact** (`allow_top_bottom_edge: true` in `demo_config.json`). The camera test prints `OK: full block (touches top/bottom of image - allowed)`. The left/right (push-direction) checks are unchanged.
2. **The next block could never have been accepted.** The camera is close: the front block's leading edge is only ~20 px from the image edge it moves toward. The old rule needed to *see* the block move half a block (~78 px), which is impossible here, so the run would have timed out after the first delivery. The movement evidence is now **"half a block OR all the way to the image edge, whichever is smaller"**. The old front block counts as gone when, after moving, it was pushed onto the image edge (or, as before, the front-most blob jumped back by half a block). The next block must then be a full block at the detection position, **visibly inside the image** (at least 10 % of a block away from the edge), the same height, for 3 frames in a row.

Unchanged protections (all re-tested in your geometry): no delivery without camera-seen motion (a dead motor gives a fault, not a trip); front-block flicker is ignored; a stuck row times out with no trip; 3.0 s motor cap; PROVISIONAL 2.0 s / 1.0 s budgets; no automatic retraction.

**Tip:** if you can, tilt the camera slightly so the block's bottom edge reads B ≤ ~200. It isn't required any more, but a bit of margin makes the detection steadier.

**Question for you:** what was in front of the camera during that test? A 295-px-wide red blob is about two block lengths at that distance. If two red blocks were touching, Pixy merges them into one blob. That's fine for the demo (same colour = one trip), but the program can only count them as one block.

Everything else is unchanged: motor control (raw duty 5600 / 5780 / 6100 on channel 12), the 2.0 s / 1.0 s travel values (still labelled **PROVISIONAL**), navigation, and the launch:

| Terminal | Command |
|---|---|
| Terminal 2 | `python3 trident_navigator.py` |
| Terminal 1 | `python3 delivery_controller.py --demo` |

> **Simulation vs. hardware:** `python3 simulation_test.py` ran **134 automated tests, all passed** (`TEST_RESULTS.txt`). 4 new tests replay your real camera readings and run all 39 block arrangements with your close camera geometry. The tests use **fake** camera modules and a simulated motor, crank, blocks and navigation. They do **not** show that your camera, the motor or the robot work. Only the robot can show that. The motor not moving physically (duty 5600) is a **separate, unresolved issue**; the camera fix cannot change it.

---

## 0. Camera: what changed and why

### 0.1 What the evidence says about your camera
- **The previous program could only talk to a Pixy2.** It imported the Pixy2 Python module and called `init()` and `ccc_get_blocks()`.
- **"Pixy2: 316x208" was not a hardcoded label of the model.** 316 × 208 is the size the Pixy2 library reported after `init()` returned success. The original Pixy's frame is **320 × 200** (x 0–319, y 0–199).
- **What that implies.** The Pixy2 library's USB connection looks up a Pixy2-specific function on the camera ("ser_packet") and fails if it isn't there. So a camera that lets the Pixy2 library start and report 316 × 208 most likely **answered the Pixy2 protocol**. That would mean either the camera is a Pixy2, or it runs Pixy2 firmware. This is why earlier versions could report red and yellow detections. I can't confirm this from here.
- **How to check yourself:**
  - Which **PixyMon** did you train it with? PixyMon v2 works only with Pixy2.
  - Run the camera test below. It now says which protocol actually answered.

### 0.2 Why "the first block is not fully visible" probably happened
This fault means no front block passed the checks in 3 consecutive frames during 1.5 s. The old message did not say why. Likely causes:

| Cause | What it means | Change in this version |
|---|---|---|
| (a) Strict length check | A blob had to be at least 90 % as long as it is tall | Relaxed to **75 %** for a blob fully inside the image. It stays 90 % when the blob touches the image edge behind it, because it could then be only part of a block. |
| (b) Block at the image edge | The block's front edge, or its top/bottom, touched the image border | Unchanged (these checks stay) |
| (c) No blocks reported | The camera returned no blocks at all (lighting, signatures, or the wrong library/protocol) | The fault message now separates this case |

The fault message now lists:
- how many frames were read
- how many frames had no blocks at all
- the most common rejection reasons
- every blob in the last frame: signature, colour, centre, width, height, left/right/top/bottom edges and the exact reason it was rejected

### 0.3 Automatic camera detection
At startup the program:
1. Finds the installed camera libraries by reading their `pixy.py` files. Both official libraries are called `pixy`, so neither is imported into the main program.
2. Tries the **Pixy2** library first, in its own process. It counts as a Pixy2 only if `init()` succeeds, the camera reports a plausible frame size, and a block read succeeds.
3. If that fails, tries the **original Pixy** library (`libpixyusb`: `pixy_init()`, `pixy_get_blocks()`, `BlockArray`, block fields `type, signature, x, y, width, height`). That library can't report the resolution, so **320 × 200** is used and stated as such.
4. Prints the result, for example:
   `[2] Camera detected: Pixy (CMUcam5, original), 320x200 frames (pixy_init() succeeded; ... ) library /home/ubuntu/pixy/build/libpixyusb_swig`
   and also lists any attempt that failed before it.

**Pixy1 specifics handled:**
- The Pixy1 library keeps the newest frame's blocks, so the reader publishes a frame only when the data changes, or at most every 20 ms (the camera's nominal 50 fps).
- Colour-code blocks are ignored.
- There is no tracking index or age (not needed).
- Communication errors and timeouts become camera faults, and the motor stops.

**Pixy1 limitation:** if the USB cable is pulled, this library may keep returning the last blocks or 0 instead of an error. While the piston runs, that shows up as "no block movement" and the run stops at the 3.0 s limit; it is never counted as a delivery.

Your signatures stay **red 1, green 2, yellow 3**. No retraining is needed unless the camera test shows otherwise.

To force a model, add `"model": "pixy1"` or `"model": "pixy2"` in the `camera` section of `config.json`. The default is `"auto"`, and normally nothing needs to be set.

### 0.3b Huge numbers in the camera test (x=32916, w=65496 ...) = wrong library for the camera
The original Pixy frame is 320 × 200, so a real block can never have x = 32916 or w = 65496. Values like these mean the **original-Pixy library was talking to a camera that uses a different protocol**: almost certainly a **Pixy2, or a Pixy with Pixy2 firmware**. They are the camera's bytes read in the wrong format. They are not real measurements.

This version checks the first 1.5 s of data from each library. A library that returns impossible numbers is rejected with a clear message, and the program moves on to the other library. It also now finds a Pixy2 module installed in the virtual environment, the system Python packages or the project folder, not only in `~/pixy2/build/python_demos`.

If the camera test still cannot connect, find where your working Pixy2 module lives:
```bash
source ~/motor_env/bin/activate
python3 -c "import pixy, sys; print(pixy.__file__); print('ccc_get_blocks' in dir(pixy), 'pixy_get_blocks' in dir(pixy))"
ls ~/pixy2/build/python_demos
```
`True False` means `import pixy` finds the Pixy2 library. The program will then find it at the printed location.

### 0.4 Install the original Pixy library (only if the camera test says it is "NOT installed")
On the robot (one time, about 5–10 minutes). The Pixy2 library and `motor_env` are not touched:
```bash
ssh ubuntu@167.96.157.132
deactivate 2>/dev/null
sudo apt-get update
sudo apt-get install -y git cmake g++ swig libusb-1.0-0-dev libboost-all-dev python3-dev python3-setuptools python-is-python3
cd ~ && rm -rf ~/pixy && git clone https://github.com/charmedlabs/pixy.git
cd ~/pixy/scripts && ./build_libpixyusb_swig.sh
ls ~/pixy/build/libpixyusb_swig
```
The last command should list `pixy.py` and a `_pixy...so` file. The program looks in `~/pixy/build/libpixyusb_swig` automatically.

- **USB permission:** the original Pixy uses the same udev rule as before. Check `lsusb` for the Pixy line; if you created the earlier rule for its ID, nothing more is needed.
- **If the build fails:** the original Pixy library is old and was written for Python 2, so its build may not work on Python 3.12. Send me the error output.
- **You may not need it at all:** if the camera test finds a working Pixy2 connection, the original library isn't needed.

### 0.5 Camera-only test (optional, does not move anything)
```bash
ssh ubuntu@167.96.157.132
cd ~/piston_delivery/piston_delivery
source ~/motor_env/bin/activate
python3 delivery_controller.py --camera-test
```
It shows:
- which libraries are installed
- which camera model answered, and its frame size
- twice a second, every blob: signature, colour, centre, width, height, edges and **OK / REJECTED (reason)**

Press `q` or Ctrl+C to stop. Put the first block where it sits for the demo: it should read `OK: full block`.

---

## 1. Earlier fixes (previous version, unchanged)

### 1.1 Premature "delivery" (a software fault, now fixed)
The old next-block rule accepted a new block as soon as the front-most blob in the image **jumped backward by half a block** for 2 frames. Your log shows RED accepted after only 0.04 s of commanded motion. In that time the piston cannot have moved a block, so the front (yellow) block must have dropped out of the Pixy2 detections for a couple of frames. The red block already sitting behind it then became the "front-most blob", the jump rule fired, and the program requested navigation to RED. The first block was also accepted 0.01 s after the motor started. It had been read for only 3 stationary frames, missed one of them (flicker), and was then confirmed on the first frame after the motor command.

**The new rule.** The next block counts only when **all** of these hold for **3 consecutive frames**:
1. The front block was **seen by the camera moving forward by at least half a block** during this run. This is proof of physical motion; a motor command is not.
2. The front-most blob in the **block lane** jumped back by at least half a block (the old front block is gone).
3. That blob is a **full block** (edges, top and bottom, length).
4. Its front edge is at the **detection position**: where the first block's front edge was when you typed GO, within 0.35 block.
5. It is the same size as the previous block.

This means:
- A second block that is already visible (partly or fully) before the run cannot trigger a delivery.
- A dropout of the front block cannot trigger one either; it is just ignored.
- Merged same-colour blobs are handled the same way.
- Blobs outside the block lane (sideways) are ignored, so stationary background objects are rejected.

If the next block never reaches the detection position, the motor stops at the 3.0 s limit or the travel budget, a fault is reported, and **no new destination is requested**.

### 1.2 The motor did not physically move
I compared the program with your working manual script:
- It makes the **same library calls**: `busio.I2C(board.SCL, board.SDA)`, `PCA9685(address=0x40)`, `frequency = 50`, `channels[12].duty_cycle = 5600` (raw duty, no microsecond conversion).
- In `--demo` mode **nothing else writes to the PCA9685**. There is no second motor object, no background thread or process touching I2C (the camera reader process only uses USB, and the ROS 2 thread only uses the network), and neutral is written only when a run ends.

The only significant difference I found is **how long** forward was commanded:

| Run | Commanded forward time | Why |
|---|---|---|
| First two runs | 0.01 s and 0.04 s | Cut short by the false detection; far too short to see any movement |
| At RED | about 1.96 s at duty 5600 | Ended by the 2.0 s travel budget, with no visible movement |

A 2-second command that moves nothing points to the physical side. I can't confirm which of these it is from here:
- motor battery or cutoff open
- MC29 lead not on channel 12
- **5600 is too weak under load.** It is only 11 PCA9685 register steps from neutral. The manual test may have been done with less load on the crank.

What the program now does about it:
- After every run it prints the **commanded** duty and time, the **register readback** taken right after the command, and the **camera-observed block movement**. These are three different things, and only the last one is evidence of physical motion.
- If a run ends without the camera seeing the blocks move, the fault says so explicitly and nothing is counted as delivered.

**Quick check on the robot (two minutes, before the demo):**
```bash
cd ~/piston_delivery/piston_delivery
source ~/motor_env/bin/activate
python3 motor_test.py
```
Then type these commands:
```
mode attached
f 5600 2.0        (type yes when asked - watch the crank with the blocks loaded)
f 5500 1.0        (stronger: further below 5780; only if 5600 did not move it)
s
q
```
If you need a stronger duty, save it for the demo (back in the shell):
```bash
python3 delivery_controller.py --demo-set forward_duty=5500
```
Forward must stay below 5780 and no more than 800 away from it, so 4980 is the strongest allowed.

---

## 2. Exact commands

Your setup: user `ubuntu`, IP `167.96.157.132`, project `~/piston_delivery/piston_delivery`, venv `~/motor_env`, ROS 2 Jazzy. Nothing needs to be reinstalled.

### 2.1 Back up the code on the robot (WSL terminal on the laptop)
```bash
ssh ubuntu@167.96.157.132 'cp -a ~/piston_delivery ~/piston_delivery_backup_$(date +%Y%m%d_%H%M) && ls ~ | grep piston_delivery'
```

### 2.2 Extract the ZIP in WSL Ubuntu
Download `piston_delivery_quick_demo.zip` into Windows **Downloads**, then:
```bash
cd /mnt/c/Users/rolan/Downloads
rm -rf piston_delivery_quick_demo
unzip -o piston_delivery_quick_demo.zip
cd piston_delivery_quick_demo
ls
```
If `unzip` is missing: `sudo apt install unzip`

### 2.3 Transfer the files to the robot
```bash
scp *.py README.md TEST_RESULTS.txt requirements.txt ubuntu@167.96.157.132:~/piston_delivery/piston_delivery/
```
- `demo_config.json` is **deliberately not copied**, so your saved settings are kept. They are upgraded automatically on first start. The 2.0 s budget and 1.0 s final-ejection value you typed earlier are kept but **labelled "PROVISIONAL - entered by hand, NOT physically verified"**.
- `config.json` and `demo_state*.json` are not copied either.
- On a robot that has never had a `demo_config.json`, one is created automatically with the confirmed hardware settings.

### 2.4 Optional: run the tests on the robot
```bash
ssh ubuntu@167.96.157.132
cd ~/piston_delivery/piston_delivery
source ~/motor_env/bin/activate
python3 simulation_test.py 2>&1 | tail -3
```
Expect `Ran 134 tests ... OK`. If ROS 2 is sourced in that terminal, expect `OK (skipped=9)`.

### 2.5 Terminal 2: navigation controller
```bash
ssh ubuntu@167.96.157.132
source /opt/ros/jazzy/setup.bash
cd ~/piston_delivery/piston_delivery
python3 trident_navigator.py
```

### 2.6 Terminal 1: delivery controller
```bash
ssh ubuntu@167.96.157.132
source /opt/ros/jazzy/setup.bash
cd ~/piston_delivery/piston_delivery
source ~/motor_env/bin/activate
python3 delivery_controller.py --demo
```
Use your team's usual ROS setup line instead of `/opt/ros/jazzy/setup.bash` if it differs (for example `source /etc/turtlebot4/setup.bash`). It must match what you used successfully in the demo.

### 2.7 Running the demonstration
Before starting, set up the robot:
- Robot at START, facing forward.
- Piston fully retracted at home.
- **First block completely in front of the camera**; the other blocks touching it, lined up toward the piston.
- Motor power cutoff in your hand.

Terminal 1 then prints and asks, in order:

| Step | What happens | Your answer |
|---|---|---|
| [1] Motor | 50 Hz, neutral 5780, register readback shown | — |
| [2] Camera | Detected model and frame size printed | — |
| [3] Navigation | `trident_navigator` responding | — |
| [4] Settings | Shown. If the travel values are PROVISIONAL, you're asked to accept them. | `y` |
| [5] Piston home? | | `y` |
| [6] How many blocks? | | `1`, `2` or `3` |
| [6b] Robot at START, cutoff in hand? | | `y` |
| [7] | | Type `GO` |

After GO, everything is automatic:
1. The first block is read **with the motor stationary**.
2. The robot drives to that block's station and the program waits for arrival and stationary confirmation.
3. The piston runs smoothly until the next block reaches the detection position, then neutral is written.
4. A same colour stays at the station; a new colour starts a trip.
5. The last block gets a bounded ejection run.
6. The robot returns to START.

### 2.8 Stopping
- **Piston only:** press **SPACE** or **s** in Terminal 1 while it is moving.
- **Delivery controller:** **Ctrl+C** in Terminal 1 (neutral 5780 is written).
- **Navigation:** **Ctrl+C** in Terminal 2.
- **Everything:**
  1. Ctrl+C in Terminal 1.
  2. Ctrl+C in Terminal 2.
  3. **Open the motor power cutoff.** The PCA9685 keeps outputting its last value after a program exits.
- **After any fault:** inspect the robot. The next `--demo` start shows the fault; type `ACK` to clear it.
- **Retract the piston afterwards** (automatic retraction stays off): run `python3 motor_test.py`, then type `mode attached`, then `r 6100 1.0` (repeat while watching), then `home`.

### 2.9 Motor-disabled demonstration (no settings needed)
Real camera and navigation, motor never energised. Slide the block row by hand while it "unloads":
```bash
python3 delivery_controller.py --demo --dry-run
```
With no hardware at all:
```bash
python3 delivery_controller.py --demo --dry-run --sim-camera --standalone
```

---

## 3. Travel protection: the only motion prerequisite

The powered demo needs two values:

| Value | Meaning |
|---|---|
| `forward_budget_s` | Total forward motor-on time allowed since home: the cumulative travel protection |
| `final_eject_s` | **Maximum** last-block run (at most 3.0 s). The run stops earlier as soon as the camera sees the block leave. |

**Your earlier 2.0 s and 1.0 s are kept but shown as PROVISIONAL.** The demo asks you to accept them each time. They were never measured. Note that 1.0 s may be too short with **one** block loaded, because the piston must first close the gap to the block; the program will then report "did not see the last block move".

**Quickest way to measure both properly** (about 3 minutes):
```bash
python3 motor_test.py
```
Then type these commands:
```
measure budget     (linkage attached, platform empty, piston home: Enter, then SPACE at maximum SAFE extension)
r 6100 1.0         (retract; repeat while watching)
home
measure eject      (ONE block in front of the camera, piston home: Enter, then SPACE when the block falls)
r 6100 1.0
home
q
```
Measured values are saved as "measured <date>" and the PROVISIONAL prompt disappears. Runs are still limited to 3.0 s each; for the budget measurement you press Enter between runs.

Or type known-good values directly. They will be labelled PROVISIONAL:
```bash
python3 delivery_controller.py --demo-set forward_budget_s=SECONDS final_eject_s=SECONDS
```

---

## 4. Safety behaviour (unchanged unless noted)
- **3.0 s per run.** At most 3.0 s of continuous motor running. If reached before the expected block, a TIMEOUT fault is latched, nothing moves until `ACK`, and there is no automatic restart. The limit is checked in the motor loop and never waits on the camera.
- **Camera.** Polled without blocking. No new frame for 0.5 s while moving → neutral and a fault.
- **Neutral writes.** Neutral 5780 is written immediately on detection, at the end of every run, on Ctrl+C, on exceptions and at exit. A failed neutral write or readback → **DISCONNECT MOTOR POWER** fault.
- **Navigation interlock.** Checked on every loop. The piston never runs unless the robot is holding, stationary, at the right station, and the navigator never drives while the motor is active.
- **Cumulative travel budget.** Never reset by stations or blocks, only by confirming home.
- **Restart protection.** A stop during motion marks the position uncertain until you `ACK` and confirm home.
- **New:** the camera-observed movement is reported after every run, and a run with no observed movement is never a delivery.
- **New:** no piston movement before or during the first block reading.
- **No automatic retraction.**
- **Physical motor power cutoff required.**

**Region duties.** Duty by estimated crank position (beginning / middle / end) is still available but **not required**: `--demo-set middle_starts_at_s=SECONDS end_starts_at_s=SECONDS profiles.end.forward_duty=DUTY`.

---

## 5. Navigation
`trident_navigator.py` is **unchanged**.

| Destination | Route |
|---|---|
| Red | Red route |
| Yellow | Yellow route |
| Green | Original **blue** route |

Topics, acknowledgements, arrival confirmation, heartbeats, interlocks and the return to START are all unchanged. A new destination is requested only after the camera has confirmed that the next block advanced into the detection position.

---

## 6. Files
| File | Status in this version |
|---|---|
| `pixy_controller.py` | **Updated**: Pixy2 and original Pixy readers, automatic model detection with a garbage-data check, site-packages search, edge-cut length rule |
| `quick_demo.py` | **Updated**: detected camera printed, relaxed full-face check, first-block rejection diagnostics, `--camera-test` |
| `delivery_controller.py` | **Updated**: `--camera-test`, camera labels |
| `demo_config.json` | New keys `min_extent_ratio` / `min_extent_ratio_clipped` (added to your saved file automatically); **not copied** in 2.3 |
| `simulation_test.py` | **Updated**: 134 tests (incl. your real camera geometry and both powered runs) |
| `quick_demo.py` motor code, `motor_test.py`, `motor_controller.py`, `navigation_interface.py`, `delivery_protocol.py`, `config_manager.py`, `trident_navigator.py`, `requirements.txt` | Unchanged |
| `README.md`, `TEST_RESULTS.txt` | This file; actual test output |

---

# PART 2 — Full calibration program reference (version 2, unchanged)

> This part describes the original calibration program (menus 1–11), which is still included. Test counts quoted below refer to that earlier version; the current suite is described in Part 1.

This version makes two changes:

- **Motor control uses raw duty cycles.** The program now writes exactly the duty-cycle values that worked when you typed them into Python by hand, on channel 12.
- **Green is a third block colour.** Its default Pixy2 signature is your trained value 2. Its drop-off station replaces the original blue station, so by default green uses your partner's existing blue branch route exactly.

Everything else (block separation, travel limits, the handshake with navigation, fault handling) works as before.

> **Status:** 59 automated tests pass against simulated hardware (section 9). Nothing in this version has run on your robot. Simulated success does not show that the motor, MC29, Pixy2, ROS 2 links or TurtleBot driving work.

---

## 1. Why the motor did not behave in the old program

These causes come from the code in the previous version that I gave you. I can't see the files or `config.json` currently on your robot. If either was edited by hand, some details may differ.

1. **The old default commands were all "forward" on your hardware.** The old version converted microseconds to register counts using the frequency the library reports (50.0288 Hz):

   | Old setting | Register value | What your MC29 does with it |
   |---|---|---|
   | 1500 µs "neutral" | 4912 (count 307) | Well below your real neutral of 5780 (count 361), and even below your working forward value of 5600 → runs **forward** |
   | 1550 µs "forward" | 5088 | Forward |
   | 1450 µs "reverse" | 4752 | Forward |

   This explains the original symptoms: the motor ran at startup, "neutral" and `q` didn't stop it, and "reverse" didn't reverse. Your MC29 setup only stops at register count 361, which the old code would call about 1762 µs. The µs labels were never trustworthy anyway, because 50.0288 Hz is calculated from the prescaler, not measured.

2. **Changing the channel in the settings menu had no effect until a restart.** The old driver stored `pca.channels[channel]` once, at startup. If the program started with channel 0 and you changed it to 12 in the menu, every command still went to channel 0 until you restarted.

3. **The "opposite direction" fix in the powered response test mirrored the values instead of swapping them.** It computed `neutral − (forward − neutral)`. With your asymmetric values, a forward of 5600 would have become 5960 instead of your tested reverse of 6100. A value that close to neutral may sit in the MC29 dead band, so reverse becomes unreliable.

4. **Jogs lasted only 0.3 s.** Your manual tests ran the motor continuously. A 0.3 s jog at slow speed, with the linkage attached, can produce no visible motion.

5. **Forward and reverse couldn't be edited from the menu,** so they had to be hand-converted and typed into `config.json`. Every conversion step was another chance for error.

Converting your duty values correctly does give the right register counts: 5600 → 1708 µs → count 350, 5780 → 1762.9 µs → count 361, and 6100 → 1860.5 µs → count 381. That is why the converted neutral held the motor still. Causes 2–4 are the most likely reasons forward and reverse still failed.

### What changed

- **No microseconds anywhere.** `config.json` stores `forward_duty`, `neutral_duty` and `reverse_duty`, and the driver writes them with the same calls as your manual test: `busio.I2C(board.SCL, board.SDA)`, `PCA9685(address=0x40)`, `frequency = 50`, `channels[12].duty_cycle = …`.
- **The channel is looked up on every write.** A channel or frequency change first writes neutral on the old channel, then neutral on the new one.
- **"Opposite direction" swaps the two values exactly.**
- **Jogs default to 1.0 s.** Jog length, step, channel, frequency, all three duty values, maximum rotation and maximum movement time can all be edited in menu 4 → 6.
- **Forward may be below neutral.** Validation only requires forward and reverse to sit on opposite sides of neutral, and neither may share neutral's 12-bit register value.
- **Every neutral write is read back.** If the readback doesn't hold neutral, that is a fault telling you to use the physical cutoff. A good readback is reported as "register OK", never as "motor stopped".

### 12-bit quantisation

The PCA9685 keeps `duty >> 4`, so the library reads back `(duty >> 4) << 4`:

| Command | Requested | Register count | Readback |
|---|---|---|---|
| Forward | 5600 | 350 | 5600 |
| Neutral | 5780 | 361 | 5776 |
| Reverse | 6100 | 381 | 6096 |

One register step equals 16 duty units, so the default adjustment step is 16.

---

## 2. Files

| File | Changed in v2? | Purpose |
|---|---|---|
| `delivery_controller.py` | yes | Menu, delivery state machine, lock explanations, migration notice |
| `motor_controller.py` | **rewritten** | Raw-duty driver, calibration, manual control, retraction |
| `pixy_controller.py` | yes | Green colour; each colour learned separately; green check |
| `navigation_interface.py` | yes | Green; fails fast if the navigator has no green route |
| `delivery_protocol.py` | yes | Green added; navigator advertises its available stations |
| `trident_navigator.py` | yes | Green = the existing blue branch route by default (section 6) |
| `config_manager.py` | yes | Schema 3 (duty values; signatures red 1 / green 2 / yellow 3) and automatic migration |
| `simulation_test.py` | yes | 39 arrangements plus duty, driver and migration regression tests |
| `README.md` | yes | This file |
| `requirements.txt` | no | Unchanged; no new dependencies |
| `config.json` | **not shipped** | Your existing file is migrated automatically (section 3) |

---

## 3. Configuration migration (keep your existing config.json)

Don't copy a new `config.json` over yours. The first time the new program loads your file, it saves an untouched copy first. The copy is called `config.json.v1-backup` for the original µs format, or `config.json.v2-backup` if you already ran the previous version of this program.

**If your file is still in the original µs format (schema 1),** the program:

1. saves the backup
2. removes `neutral_us`, `forward_us`, `reverse_us`, `step_us`, `max_offset_from_neutral_us` and `calibration_max_run_s`, so no µs value can override the duty values
3. sets the confirmed motor values: channel 12, 50 Hz, forward 5600, neutral 5780, reverse 6100, step 16
4. keeps the I2C bus and address, `max_extension_deg` (90), navigation topics, red signature 1, yellow signature 3, motion axis X, motion direction −1, and all other camera thresholds
5. sets `green_signature` to **2**, your trained value (see below)
6. clears the motor measurements made with the old commands: speeds, coast, stop latency and ejection angle. It also turns off and un-validates automatic retraction.
7. resets the checklist items those measurements depended on: channel, neutral, forward, reverse, stop, speeds, ejection
8. resets the **PWM waveform** and **battery voltage** items. You've said you had no oscilloscope, logic analyser or multimeter, so earlier "yes" answers can't count as measurements. Re-answer them in menu 1, where you may **waive** them (see section 8).
9. keeps the camera checklist items, I2C, frequency readback, MC29 wiring, common ground and physical cutoff
10. marks the piston position as unverified, so you must confirm home before timed moves

**If you already ran the previous version (schema 2),** only the signatures change. A missing green signature is filled with 2, and a missing red or yellow with 1 or 3. A value you calibrated yourself is **never overwritten**. Your motor calibration and checklist are left untouched.

For a brand-new install, the defaults are already red 1, green 2 and yellow 3.

Preview the migration without saving anything:
```bash
cd ~/piston_delivery/piston_delivery
python3 config_manager.py
```

---

## 4. Green colour

- **Default signature: green = 2**, as trained in PixyMon (red = 1, yellow = 3). No calibration is needed to use it.
- **Recommended live check:** menu 3 → 3 → answer **n** to re-learning, then **y** to the live check. The program confirms that a full green block is accepted and a half-visible one is rejected. The result is recorded as `camera_green_signature`. It isn't required, because the full-visibility geometry check already applies to every colour.
- **Recalibrating:** menu 3 → 1 / 2 / 3 → answer **y** to re-learn. The program refuses a signature that another colour already uses, and never changes the other colours.
- **Unknown signatures:** a block whose signature is not 1, 2 or 3 stops the motor and faults.

## 5. Delivery behaviour (unchanged logic, now three colours)

```
START: camera checks first; piston pushes only if no full block is visible
  → full block seen in 2 consecutive frames → NEUTRAL written first → colour → request station
  → robot drives (piston stopped) → arrives and is stationary → piston pushes
  → next distinct block fully visible → NEUTRAL first
       same colour      → previous block counted (inferred), keep unloading here
       different colour → previous block counted (inferred), request the new station
  last block → push to the calibrated ejection angle → camera must no longer see it
  → optional retraction (only if validated) → you confirm home → robot returns to START
```

**Inferred vs. verified ejection.** There is no ejection sensor. A block is counted as delivered because the next block becomes fully visible (your mechanical assumption). The last block counts as "presumed delivered" when the camera no longer sees it after the ejection movement. If the camera still sees it, the program faults and asks for manual confirmation.

**Safeguards kept.** Partial blocks are rejected. Touching same-colour blocks are separated by a backward jump of the leading edge of at least half a block. A dropout or a change of tracking index never counts as a new block. Two consecutive frames must agree. The cumulative travel limit is enforced. Automatic retraction is refused when the position is uncertain.

---

## 6. Navigation changes (`trident_navigator.py`)

Your partner's routes are red (straight ahead), blue (left branch) and yellow (right branch). **The green station replaces the blue station.** By default, a green request runs the **existing blue branch functions themselves** (`intersection_to_station('blue')` and `station_to_intersection('blue')`), so the moves, distances, turn angles, speeds and return path are identical:

| Leg | Moves (unchanged from the original blue route) |
|---|---|
| Intersection → green | rotate LEFT_90 (+1.5708 rad) → drive 1.0 m → rotate RIGHT_90 (−1.5708 rad) → drive 1.0 m → rotate TURN_180 |
| Green → intersection | drive 1.0 m → rotate LEFT_90 → drive 1.0 m → rotate LEFT_90 |
| Speeds | drive 0.20 m/s, turn 0.45 rad/s |

A test drives both green legs with the movement commands recorded. It checks that the commands are identical to the blue route and to the table above, and that the red and yellow commands are unchanged.

What was added to the file (nothing existing was changed):

- **`green_route` parameter, default `blue_branch`.** No launch option is needed. Other values are only for a future course change:
  - `-p green_route:=none` refuses green requests with a reason.
  - `-p green_route:=custom -p green_steps:="…"` takes `L90` / `R90` / `D<metres>` steps from the intersection, with the 180° turn added automatically.
- **Advertised stations:** every `/nav_status` message carries a `stations` list. With the default setting it is `red, yellow, blue, green`.
- **Test mode:** also accepts `green`, which drives the blue branch.
- **The original blue route is still in the code untouched.** A `blue` request goes to the same physical station as green.
- **Unchanged:** request IDs, acknowledgements, heartbeats, timeouts, the interlock checked before every action, holding at a station until the controller sends the next authorised request, and the `all` test course.

## 7. ROS 2 topics (unchanged names)

| Topic | Direction | Content (std_msgs/String, JSON in delivery mode) |
|---|---|---|
| `/target_color` | controller → navigator | `{"cmd":"goto","req":N,"color":"red|yellow|green|blue"}`, `{"cmd":"return_start","req":N}`, `{"cmd":"cancel","req":N}`; plain `red`/`yellow`/`green`/`blue`/`all` in test mode only |
| `/nav_status` | navigator → controller | `{"state":…,"req":N,"station":…,"stationary":bool,"stations":[…],"detail":…}`. States: `idle`, `ack`, `rejected`, `traveling`, `arrived`, `holding`, `at_start`, `failed`, `cancelled`, `test_mode` |
| `/unload_status` | controller → navigator | `{"state":…,"next_req":N,"destination":…,"motor_stopped":bool,…}`. States: `idle`, `detecting`, `ready_to_travel`, `waiting_for_navigation`, `unloading`, `unloading_complete`, `retracting`, `all_complete`, `fault` |

**Handshake rules:**

- The navigator moves only for the exact request ID that the controller's fresh heartbeat authorises, and only while that heartbeat reports the motor stopped.
- The navigator re-checks the heartbeat before and during every drive or rotate action.
- The controller pushes only after an `arrived`/`holding` message with its own request ID, the right station and stationary status. It re-checks that on every camera frame.

---

## 8. What remains unverified, and how that affects testing

| Item | Status | Effect on safe testing |
|---|---|---|
| PWM waveform (oscilloscope / logic analyser) | **Not measured.** Waive it in menu 1 if you have no instrument. | You can't independently confirm what the pin outputs. You're relying on the register readback and on watching the motor. Keep the linkage disengaged and the cutoff in hand for first tests. |
| Motor battery voltage | **Not measured** (no multimeter). Waive it in menu 1 by giving the nominal 5 V. | A charged pack can exceed its nominal voltage. If motor current flows through the PCA9685 V+ terminal (6 V rating), measure it as soon as a meter is available. |
| Common ground | Confirmed by inspection, if you answered yes | The motor responding correctly to all three duties is consistent with a working ground, but is not proof of it |
| Real pulse width in µs | Unknown | Doesn't matter now: everything uses the register values that physically worked |
| MC29 behaviour when pulses stop | Unknown | The program never relies on it, and always writes neutral |
| Neutral / forward / reverse / stop | Must be re-observed (menu 4 → 1) | Required before any other powered option |
| Speeds, coast, ejection angle | Must be re-measured (menu 4 → 4 twice, then 4 → 5) | Required for single-block and delivery runs |
| Green signature | Default 2 (trained in PixyMon); live check optional (menu 3 → 3) | Usable now. If 2 turns out to be wrong, a green block faults as an unknown signature, which is a safe stop. |
| Green station route | Uses the existing blue branch route | Nothing to supply |
| Retraction | Not validated (menu 8 → 3) | Automatic retraction stays off. Retract from menu 8 and confirm home yourself. |

Press **L** in the main menu at any time to see every missing item and the menu option that fixes it.

---

## 9. Simulation tests: actual results

`python3 simulation_test.py` ran **59 tests: all passed** (Python 3.13, no hardware, no real ROS).

**Hardware-command regressions:**
- Startup writes only neutral 5780 on channel 12, after setting 50 Hz.
- Forward writes exactly 5600, neutral 5780 and reverse 6100, all on channel 12. Register readback is 5600, 5776 and 6096.
- The real `AdafruitPCA9685Driver` class, run against stand-in `board` / `busio` / `adafruit_pca9685` modules, makes the same calls as your manual commands.
- The quantisation helper matches the library.
- Forward below neutral and reverse above neutral are accepted. A value with the same register as neutral, or on the wrong side, is refused.
- "Faster" and "slower" move each duty away from or toward neutral in the correct numeric direction, and never reach neutral or exceed the offset limit.
- A channel change takes effect immediately, with neutral written on the old channel first.
- Every bounded movement ends with neutral: on timeout, stop key, navigation abort and Ctrl+C.
- A failed neutral write, or a readback that doesn't hold neutral, latches a "use the physical cutoff" fault and blocks further movement.

**Migration:**
- An old µs config becomes duty values with no leftover µs keys, and a backup is written.
- Red 1, yellow 3, X and −1, the camera thresholds, topics and 90° limit are all preserved. Green is added as null.
- Old motor and instrument checklist items are reset, and camera items are kept.
- A config from the previous version gets green = 2 while keeping all its motor calibration and checklist.
- A green signature you calibrated yourself is never overwritten.
- Fresh defaults are red 1, green 2, yellow 3.
- Running the migration a second time changes nothing.

**Delivery:**
- All **39** arrangements (3 + 9 + 27) run with motion direction −1. Each checks the colour order, the station trips (no extra trip for a repeated colour), that every block is off, neutral at the end, the travel bound under the limit, retraction near home and no motor command while driving.
- Also tested: no blocks loaded, a block already visible at startup, partial blocks, merged blobs, touching same-colour blocks, a false single-frame detection, temporary detection loss, camera disconnection and silence, invalid data, an unknown signature, navigation failure, wrong-station arrival, lost navigation heartbeat while unloading, the travel limit, position uncertainty, an uncertain final block, the manual stop key, Ctrl+C, missing calibration, restart after a crash mid-move, home not confirmed, neutral written before any print or navigation call, and the cumulative limit never reset.

**Both programs over an in-process fake rclpy:**
- A red/yellow/red delivery.
- A **red/green/yellow** delivery with the **default** settings (green on the blue branch).
- Green's recorded moves are identical to the original blue route; red and yellow moves are unchanged.
- A green/green delivery on a custom route.
- Green with `green_route:=none`: refused, the controller faults, the robot stays at START and the piston is at neutral.
- Unauthorised requests refused.
- A failed rotate action stops everything.

**Not tested:** anything physical, and real ROS 2 transport between the two programs.

---

## 10. Step-by-step guide on the robot

Placeholders below: `ROBOT_IP` is the IP address shown on the TurtleBot 4 display. `WINDOWS_USER` is your Windows user name (WSL path `/mnt/c/Users/WINDOWS_USER`).

### 10.1 Back up the existing project (on the robot)
```bash
ssh ubuntu@ROBOT_IP
cp -a ~/piston_delivery ~/piston_delivery_backup_$(date +%Y%m%d_%H%M)
ls ~ | grep piston_delivery
```

### 10.2 Transfer the files from your laptop without GitHub (in WSL on the laptop)
Unzip `piston_delivery_v2.zip` in Windows Downloads first.
```bash
cd /mnt/c/Users/WINDOWS_USER/Downloads/piston_delivery_v2
scp delivery_controller.py motor_controller.py pixy_controller.py navigation_interface.py \
    delivery_protocol.py trident_navigator.py config_manager.py simulation_test.py README.md \
    ubuntu@ROBOT_IP:~/piston_delivery/piston_delivery/
```
`config.json` and `piston_state.json` are deliberately not copied.

If your partner keeps a newer `trident_navigator.py` elsewhere, compare it with this one before replacing it. The only v2 changes are listed in section 6.

### 10.3 Migrate the configuration
```bash
cd ~/piston_delivery/piston_delivery
source ~/motor_env/bin/activate
python3 config_manager.py          # preview only
```
The real migration happens automatically at the next program start, and a backup is kept.

### 10.4 Run the simulation tests on the robot
```bash
python3 simulation_test.py 2>&1 | tail -3      # expect: Ran 59 tests ... OK
```
On the robot, real rclpy may be visible if ROS is sourced. In that case the three fake-ROS test groups are skipped automatically, and you'll see a lower total with `skipped=` in the line above `OK`.

### 10.5 Verify the motor driver with the motor battery disconnected
```bash
python3 delivery_controller.py
```
Startup should print the frequency readback and `Neutral 5780 written to channel 12: register reads back 5776`.

Then choose menu **1**:
1. Answer **y** (battery disconnected).
2. Check the listed values: 5600→5600, 5780→5776, 6100→6096.
3. Answer the checklist. Use **w** for the waveform and for the battery voltage if you have no instruments; for the battery, give the nominal 5 V when asked.

### 10.6 Powered response test (menu 4 → 1)
- **Disengage the piston linkage** so the axle turns freely.
- Keep the physical cutoff in your hand, then connect the battery.
- Steps: neutral (3 s, check it stays still), forward 1 s (clockwise?), reverse 1 s (counter-clockwise?), a stop test with SPACE, and a short reverse.
- Every step prints the requested duty, the channel, the direction, the duration and the neutral readback.
- If forward turns counter-clockwise, answer `o`. The program offers to swap 5600 and 6100 exactly.

### 10.7 Find the slowest reliable speeds (menu 4 → 2, then 4 → 3)
- Linkage still disengaged.
- `j` jogs, `-` steps 16 toward neutral (slower), `+` steps 16 away (faster).
- Go slower until motion becomes unreliable, then go back one or two steps and press `a`.
- After accepting a new value, repeat 4 → 1.

### 10.8 Speeds, coast and ejection angle (menu 4 → 4 twice, then 4 → 5)
- **Re-engage the linkage** and keep the platform empty.
- 4 → 4: press SPACE at full extension, then at home, and estimate the coast in degrees. Do this two or three times.
- 4 → 5: step forward until the piston face reaches the platform edge, then press `m`.

### 10.9 Green signature (menu 3 → 3, optional check)
Green is already set to signature 2. To check it, answer **n** to re-learn and **y** to the live check, then place a green block fully in view and then half in view. Re-learn only if the check fails.

### 10.10 Full-visibility verification (menu 3 → 5)
Your earlier pass is kept. Re-run it if the camera or lighting has changed. It takes five placements.

### 10.11 Verify the piston home position (menu 8 → 2)
Look at the mechanism and confirm it's fully retracted. Also run menu 8 → 3 (validate retraction for partial and full extension) if you want automatic retraction, then enable it with 8 → 4.

### 10.12 Single-block test (menu 6)
Load one red or yellow block. The piston pushes until the block is fully visible, stops and prints the colour, signature and pixel data. Afterwards, retract from menu 8 → 1.

### 10.13 Standalone delivery (menu 7)
Load 1–3 blocks. When the program asks which station the robot is at, type `red`, `yellow` or `green` after you've moved the robot there by hand. Try R, G, RR, RYG and GYR.

### 10.14 Start your partner's navigation (terminal 1)
```bash
ssh ubuntu@ROBOT_IP
source /opt/ros/jazzy/setup.bash
cd ~/piston_delivery/piston_delivery
python3 trident_navigator.py          # green = original blue branch route by default
```
If your team normally runs `source /etc/turtlebot4/setup.bash`, run it in both terminals.

### 10.15 Start the delivery controller (terminal 2)
Source ROS **before** the venv so menu 9 can import rclpy:
```bash
ssh ubuntu@ROBOT_IP
source /opt/ros/jazzy/setup.bash
cd ~/piston_delivery/piston_delivery
source ~/motor_env/bin/activate
python3 delivery_controller.py
```

### 10.16 Verify communication (menu 9 → 2)
Listens for 5 s. Expect `/nav_status` with `"state": "idle"` and `"stations": [... "green"]`.

### 10.17 Full three-colour integrated test (menu 9 → 1)
Robot at START facing forward. Load red, yellow and green blocks (start with RYG, then GYR, then RRG). Watch:
- the robot drives only while the piston is stopped
- it waits at each station until unloading there is finished
- same-colour blocks are unloaded without an extra trip
- it returns to START at the end

### 10.18 Stopping safely
- **Piston:** SPACE or `s` during any movement. Ctrl+C anywhere writes neutral and exits. Menu 11 exits normally (neutral, then a register check).
- **Navigation:** Ctrl+C in terminal 1. A navigator that faulted stays stopped until you restart it.
- **Everything:**
  1. Ctrl+C the controller.
  2. Ctrl+C the navigator.
  3. **Open the physical motor cutoff.** The PCA9685 keeps outputting its last value after the program exits.
- **After any fault:** inspect the robot, then choose `A` in the menu and type `ACK`.

---

## 11. Remaining hardware calibration checklist

- [ ] Menu 1 re-answered (waveform and battery may be waived; cutoff tested)
- [ ] 4 → 1 powered response test with the linkage disengaged
- [ ] 4 → 2 / 4 → 3 slowest reliable forward and reverse duties (optional; 5600 and 6100 already work)
- [ ] 4 → 4 speeds and coast, at least twice, linkage engaged
- [ ] 4 → 5 ejection angle
- [ ] 3 → 3 green live check (optional; green = 2 is already set)
- [ ] 3 → 5 full-visibility check (re-run if the camera or lighting changed)
- [ ] 8 → 2 home confirmed; 8 → 3 retraction validated (only needed for automatic retraction)
- [ ] Battery voltage measured when a meter is available, especially if motor power goes through the PCA9685 V+ terminal

---

## 12. Software can't guarantee a stop

The PCA9685 keeps outputting its last value if Python crashes, the Pi freezes or I2C fails. Keep the physical cutoff within reach for every powered test.

A recommended improvement is a relay or MOSFET in the motor battery lead, held closed only while a Pi GPIO pin sends a steady heartbeat to a small watchdog circuit. Power is then cut automatically if the program stops, regardless of what the PCA9685 is outputting.
