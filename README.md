# Step 2 firmware: Exercises B, E and G

Files:

- `arm_controller.ino` is Jamie's `main.cpp` with B, E and G added. Every original command still works.
- `ik.c`, `ik.h` hold Toby's inverse kinematics (tested by `test/test_ik.c`; the Arduino IDE ignores the `test` folder).
- `twin_comparison/compare_twin.m`, `twin_trials.csv` and `tee_trials.csv` are for Exercise G.

Open `arm_controller.ino` in the Arduino IDE. The folder name must match the file name. Choose the board **Arduino Nano Every** and click Verify.

It was checked on a PC against stand-in Arduino libraries. It has not yet been compiled for the real board or run on the arm, so do the first test with the arm supported.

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

**Check that calibration worked:** after `go`, run `move 500 0 21`, then `where`. The `where` output should read back 500 0 21. Then measure the real ball centre with a ruler. If it is out by more than about 10 mm, one of `IK_ZERO` or `GEO` is wrong. The Exercise G script shows which axis is off.

---

## E: Safety

| Feature | How it works | Wiring |
|---|---|---|
| **STOP** | It is checked before every other command, at any time, including mid-move. The arm freezes where it is, holding position, and replies `ESTOP`. After that, every motion command gets `ERR ESTOP` until `reset`. | none |
| **E-stop button** | An interrupt on D2 sets a flag. `checkSafety()` sees it on the next loop pass, within milliseconds, and does the same thing as STOP. `reset` is refused (`ERR BUTTON`) while the button is still pressed. | **Normally-closed** button between **D2 and GND**. The pull-up is internal. Pressed, or a broken wire, reads HIGH and means stop, so a loose wire fails safe. Until the button is fitted, a jumper wire from D2 to GND is needed or the arm stays stopped. On the bench you can instead set `ESTOP_FITTED = false`. |
| **LEDs** | Green means idle (blinking means not homed yet, so type `go`). Amber means moving. Red solid means e-stop. Red blinking means an error (PCA9685 not found). | D4 green, D5 amber, D6 red, each through a 220 Ω resistor to GND |
| **Hardware watchdog** | If `loop()` stops running for about 4 s (a hang or a stuck I²C bus), the Nano resets itself. It then starts **in ESTOP** with the servos limp, and says so. | none. **Support the arm**, because after a reset it goes limp. |
| **Link watchdog** | Only for moves sent from a port that is sending STATUS every second (the voice PC). If that port goes silent for 3 s mid-move, the arm stops and sends `ESTOP`. Typing in the Serial Monitor never trips it. | none |

The voice software sees `ESTOP` and tells the user. Saying "resume" sends `RESET`.

The software e-stop only freezes the servos. For a real hardware e-stop, wire a second contact of the button in series with the **servo supply** too, so it cuts power to the servos even if the Nano has crashed. The arm then sags, so mention that in the report's risk assessment.

**Tests to do on the arm and film for the report:**

1. `move` to a far point, then type `stop` halfway. The arm freezes, `ESTOP` appears, and the red LED lights.
2. The same, but press the button.
3. `reset` while the button is held gives `ERR BUTTON`. Release it, `reset` gives `OK`.
4. Start the voice program, say a move, and pull the Bluetooth module's power mid-move. The arm stops within about 3 s.

---

## G: Digital twin vs real arm

1. After every finished `move`, the firmware prints a line like this (the voice software ignores it):
   `LOG,t_ms,target_x,target_y,target_z,pitch,base,shoulder,elbow,wrist,fk_x,fk_y,fk_z`
   For example: `LOG,1401,450.0,0.0,21.0,0.0,0.00,38.20,-70.28,32.08,450.0,0.0,21.0`
2. Tape an A3 sheet of graph paper on the plank with the base axis at (0, 0) and x pointing forward. `twin_trials.csv` lists 8 test points, 3 trials each. Before each trial, send `home` first so you approach from the same side each time.
3. For each row:
   - type the `move`;
   - copy the last three LOG numbers into `fw_x, fw_y, fw_z`;
   - measure the real ball centre into `real_x, real_y, real_z`. For x and y, use a set square down to the paper. For z, use a ruler from the plank to the middle of the ball.
4. Do 10 full tee runs and fill in `tee_trials.csv` (success 1 or 0, and the cycle time from a phone stopwatch).
5. In MATLAB, from that folder, run `compare_twin`. It prints the following and saves three PNGs for the report:
   - **twin vs target**: should be 0. This checks the twin.
   - **C vs twin**: should be under 1 mm. This proves ik.c matches the MATLAB twin.
   - **real vs twin**: the real accuracy, as mean, max and RMS.
   - **Per point**: accuracy (AP) and repeatability (RP = mean + 3σ, ISO 9283 style).
   - **Tee trials**: success rate and cycle time.

If the Step 1 twin is a rigidBodyTree, replace the body of `twin_predict` at the bottom of `compare_twin.m` with its `getTransform` call. The comment there shows how.

**Reading the plots:** if every arrow points the same way, the error is an offset (calibration, so fix `IK_ZERO`). If the error grows with reach, it is sag or an `L2`/`L3` error. If the arrows scatter randomly, it is backlash or play in the joints.

---

## Command summary

| Command | Reply |
|---|---|
| `move x y z [pitch]` | `OK` … `LOG,…` `DONE`, or `ERR REACH` / `ERR LIMIT` / `ERR NOT READY` / `ERR BUSY` / `ERR ESTOP` |
| `grip open` / `grip close`, `home` (or `h`), `goto N`, `0`–`5`, `a`, `park`, `m J A`, `go` | `OK` … `DONE` |
| `stop` | `ESTOP` |
| `reset` | `OK` or `ERR BUTTON` |
| `status` | `STATE IDLE 450 0 21 GRIP OPEN` |
| `ik x y z [pitch]`, `where`, `s`, `poses`, `trims`, `i` | information only, never moves |
| anything else | `ERR UNKNOWN` (`ERR NOT READY` before `go`) |

Not done yet (Exercise F): `SAVE n` / `DEL n` / `PLAY` in the voice protocol's form. The voice thread expects 12 slots, and this firmware has 8.
