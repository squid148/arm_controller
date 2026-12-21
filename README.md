# Step 2 firmware: Exercises B, E, F and G

**Status, 19 Dec:** the elbow servo (motor 2) failed and can't be replaced, so none of this has been run on the arm. B, E, F and G are tested in a **PC simulator** that runs this exact firmware code (see `sim/`). The arm tests we would have done are listed under each section, so the report can say what was planned and what was substituted.

Files:

- `arm_controller.ino` is Jamie's `main.cpp` with B, E, F and G added. Every original command still works.
- `ik.c`, `ik.h` hold Toby's inverse kinematics, tested by `test/test_ik.c`. The Arduino IDE ignores the `test` and `sim` folders.
- `sim/` holds the PC simulator, the test scripts and their saved logs.
- `twin_comparison/compare_twin.m` is the MATLAB firmware-vs-twin comparison (Exercise G).

---

## What changed and why (C, which B and E need)

The original `moveAll()` was a `for` loop with `delay()`. While the arm moved, `loop()` was stuck in that loop, so nothing could read a STOP, the button or a heartbeat. Now:

- Every move goes into a short **queue** of target poses.
- `updateMove()` runs on every pass of `loop()`. Every 20 ms it takes one small step, so the speed is unchanged.
- `loop()` is now five calls and never waits:

```
wdtPet();      // hardware watchdog: "I'm still alive"
checkSafety(); // e-stop button + PC link watchdog
pollSerial();  // read characters; act on a whole line
updateMove();  // one motion step if it's time
updateLeds();
```

- Serial input is collected one character at a time, with no `readStringUntil`, so reading never blocks.
- Motion commands reply `OK` straight away and `DONE` when the arm arrives. A second motion command sent mid-move gets `ERR BUSY`.
- The joint tests (`0`–`5`, `a`) are queued too, so STOP works during them.

**Bluetooth fix.** On the Nano Every, `Serial` is the USB cable and `Serial1` is D0/D1, where the HC-05 is connected. The original code only listened on `Serial`, so it would never have heard the voice PC over Bluetooth. This version listens on both ports and sends every reply to both.

---

## B: Calibration

Everything you measure goes in the **CALIBRATION BLOCK** at the top of the file. Nothing else in the code holds a number you need to change.

| Setting | What it is | How to get it |
|---|---|---|
| `GEO` | H, L1, L2, L3 in mm | 90, 146.1, 370, 81 (measured on the arm 19 Dec). Use the same numbers in test_ik.c and the Step 1 twin. |
| `IK_ZERO[4]` | the joint angle (as `s` prints it) when that joint is at its IK zero | Use your calibration zero points. Base: arm pointing straight along +x. Shoulder: upper arm horizontal. Elbow: forearm in line with the upper arm. Wrist: gripper in line with the forearm. |
| `IK_SIGN[4]` | +1 or −1 | Do `m J (zero+10)`. If the joint moved the IK-positive way, use +1. That means base to the left, shoulder up, and elbow or wrist counter-clockwise seen from the arm's left side. |
| `MIN_DEG` / `MAX_DEG` | joint limits | `m J A` in 5° steps towards each end. Note where it hits a stop or a cable pulls, and set the limit 5° inside that. |
| `PARK` | the angles the arm sags to when limp | Type `x`, let it settle, then for each joint try `m J A` around that position and find the angle where it just takes the weight without moving. `go` jumps straight to PARK, so a wrong PARK makes the arm jerk at start-up. |
| `GRIP_OPEN_DEG` / `GRIP_CLOSED_DEG` | gripper | Use `m 5 A` until it holds the ball firmly without the servo buzzing. |

Type `trim reset` once, so that every offset lives in `IK_ZERO` and there is only one place to look.

**Planned on the arm but not possible:** all of the above. Only the shoulder, base and wrist could have been calibrated without the elbow, and `move` needs all four.

**Check that calibration worked:** after `go`, run `move 500 0 21`, then `where`. The `where` output should read back 500 0 21. Then measure the real ball centre with a ruler. If it is out by more than about 10 mm, one of `IK_ZERO` or `GEO` is wrong. The Exercise G script shows which axis is off.

---

## E: Safety

| Feature | How it works | Wiring |
|---|---|---|
| **STOP** | It is checked before every other command, at any time, including mid-move. The arm freezes where it is, holding position, and replies `ESTOP`. After that, every motion command gets `ERR ESTOP` until `reset`. | none |
| **E-stop button** | An interrupt on D2 sets a flag. `checkSafety()` sees it on the next loop pass, within milliseconds, and does the same thing as STOP. `reset` is refused (`ERR BUTTON`) while the button is still pressed. | **Normally-closed** button between **D2 and GND**. The pull-up is internal. Pressed, or a broken wire, reads HIGH and means stop, so a loose wire fails safe. It is switched off for now (`ESTOP_FITTED = false`) because no button is fitted. |
| **LEDs** | Green means idle (blinking means not homed yet, so type `go`). Amber means moving. Red solid means e-stop. Red blinking means an error (PCA9685 not found). | D4 green, D5 amber, D6 red, each through a 220 Ω resistor to GND |
| **Hardware watchdog** | If `loop()` stops running for about 4 s (a hang or a stuck I²C bus), the Nano resets itself. It then starts **in ESTOP** with the servos limp, and says so. | none. **Support the arm**, because after a reset it goes limp. |
| **Link watchdog** | Only for moves sent from a port that is sending STATUS every second (the voice PC). If that port goes silent for 3 s mid-move, the arm stops and sends `ESTOP`. Typing in the Serial Monitor never trips it. | none |

The voice software sees `ESTOP` and tells the user. Saying "resume" sends `RESET`.

The software e-stop only freezes the servos. For a real hardware e-stop, wire a second contact of the button in series with the **servo supply** too, so it cuts power to the servos even if the Nano has crashed. The arm then sags, so mention that in the report's risk assessment.

**Tested in the simulator** (`sim/e_safety.txt`, results in `sim/e_safety_log.txt`):

| Test | Result in the log |
|---|---|
| E1: `stop` mid-move | `ESTOP` within 1 ms, and the angles stay the same 2 s later |
| E2: moves while stopped | `move`, `m`, `home` all give `ERR ESTOP`; after `reset`, moves work again |
| E3: second move while moving | `ERR BUSY`, and the first move finishes normally |
| E4: `x` mid-move | the arm is released straight away |
| E5: voice PC goes silent mid-move | `ESTOP` "link lost" exactly 3 s after its last STATUS |
| E6: heartbeat keeps coming | moves finish normally, nothing trips |
| E7: bad input | `ERR REACH`, `ERR USAGE`, `ERR UNKNOWN`, and nothing moves |

**Planned on the arm but not possible:** the same tests filmed on the real arm, plus the physical button and `reset` refused while it's held. The hardware watchdog can't be simulated. It needs the real chip.

---

## G: Firmware vs digital twin

After every finished `move`, the firmware prints:
`LOG,t_ms,target_x,target_y,target_z,pitch,base,shoulder,elbow,wrist,fk_x,fk_y,fk_z`
The angles are IK angles in degrees, so the MATLAB twin can use them directly.

**What was done (no arm):**
1. `sim/g_workspace.txt` sends 75 moves across the workspace: 5 reaches (450–570 mm) × 5 base angles (−45° to 45°) × 3 heights (21, 60, 100 mm).
2. The simulator runs the real firmware on them and saves `sim/g_workspace_log.txt`.
3. In MATLAB, from the repo folder, run `compare_twin('sim/g_workspace_log.txt')`. It gives:
   - **C vs twin:** the firmware's own FK vs the MATLAB twin for the same angles. Result: mean 0.04 mm, max 0.08 mm. That's only the 2-decimal rounding in the LOG line, so ik.c matches the twin.
   - **twin vs target:** whether the IK puts the ball where it was asked. Same result.
   - **A 3D plot** of every target tested.

If the Step 1 twin is a rigidBodyTree, replace the body of `twin_fk` at the bottom of `compare_twin.m` with its `getTransform` call. That way the comparison uses the Step 1 model itself.

**Planned on the arm but not possible:** measure the real ball position for 8 points × 3 trials against the twin, to get accuracy and repeatability (ISO 9283), plus 10 timed tee runs. `compare_twin(log, 'real_measurements.csv', 'tee_trials.csv')` already handles that data if it is ever collected.

**Running the simulator yourself** (MSYS2 UCRT64 terminal, from the repo folder):
```
g++ -std=gnu++17 -DSIM -Isim/stubs sim/sim_main.cpp ik.c -lm -o sim/arm_sim
sim/arm_sim < sim/e_safety.txt > sim/e_safety_log.txt
sim/arm_sim < sim/g_workspace.txt > sim/g_workspace_log.txt
sim/arm_sim            (type commands like in the Serial Monitor; Ctrl+C quits)
```
Use the MSYS2 terminal or Command Prompt, **not PowerShell**. PowerShell has no `<` and saves `>` files as UTF-16, which MATLAB can't read. The logs in `sim/` are already generated, so you only need this to re-run them.

`-DSIM` changes one thing: the elbow's `IK_ZERO` is set to 45° so the workspace fits inside ±85°, because the real value was never measured.

---

## F: Teach mode (SAVE / DEL / PLAY)

**What it does.** The Nano keeps 12 pose slots in EEPROM, so a taught task survives a power cycle and plays without the PC.

- Slot 0 is the default pose (`go` and `home` use it). Slots 1 to 11 hold a taught sequence, which meets SYS-09 (at least 10 poses).
- `save N` stores all six joint angles, gripper included, in slot N. A plain `save` uses the lowest free slot.
- `del N` empties slot N (1 to 11). Slot 0 can only be overwritten (`save 0`) or cleared (`clear`).
- `play` runs every filled slot from 1 to 11 in order, pausing 0.3 s at each pose. `play 6 2` runs only those slots, in that order. Reply: `OK playing n poses`, then `DONE`. `stop` freezes it like any other move.
- Commands are not case-sensitive, so the voice program's `SAVE n` / `DEL n` / `PLAY` work as they are.

**Why 16-bit storage.** The Nano Every has 256 bytes of EEPROM. Twelve poses of six `float`s would need 288 bytes. Storing each angle as whole tenths of a degree (`int16`) takes 144 bytes, and the store plus the trims fit in 174. A tenth of a degree is finer than the servos can position. Changing the layout also resets any poses and trims saved by the old 8-slot firmware.

**What was done (no arm):** `sim/f_teach.txt` teaches a 10-pose pick-and-tee cycle, plays it 6 times, plays a chosen list, deletes a slot, tries the voice program's upper-case form, checks the refusals, and stops a sequence part-way. Log: `sim/f_teach_log.txt`.

- All 6 replays end at the same point (500.06, 0.00, 100.51 mm for a 500, 0, 100 target), so simulated repeatability is 0 mm. The 0.5 mm offset from the target is the 0.1° storage rounding. The [ver 16] criterion is 5 mm.
- One 10-pose cycle takes 7.0 s at the firmware's motion speed (1° per 20 ms, plus 0.3 s per pose). That is simulated, not real servo speed.
- `stop` during `play` froze the arm, and the angles were unchanged 3 s later. `play` was refused until `reset`.

**Planned on the arm but not possible:** record 10 poses on the real arm and replay them 5 times, measuring each pose against a grid ([ver 16]).

---

## Command summary

| Command | Reply |
|---|---|
| `move x y z [pitch]` | `OK` … `LOG,…` `DONE`, or `ERR REACH` / `ERR LIMIT` / `ERR NOT READY` / `ERR BUSY` / `ERR ESTOP` |
| `grip open` / `grip close`, `home` (or `h`), `goto N`, `0`–`5`, `a`, `park`, `m J A`, `go` | `OK` … `DONE` |
| `stop` | `ESTOP` |
| `reset` | `OK` or `ERR BUTTON` |
| `status` | `STATE IDLE 450 0 21 GRIP OPEN` |
| `save [N]`, `del N` | `OK saved pose N` / `OK deleted pose N`, or `ERR SLOT` / `ERR FULL` / `ERR NOT READY` |
| `play`, `play N N ...` | `OK playing n poses` … `DONE`, or `ERR SLOT` |
| `ik x y z [pitch]`, `where`, `s`, `poses`, `trims`, `i` | information only, never moves |
| anything else | `ERR UNKNOWN` (`ERR NOT READY` before `go`) |

The voice program's protocol uses slots 1 to 11 for a sequence sent to the arm, and leaves slot 0 (the default pose) alone.
