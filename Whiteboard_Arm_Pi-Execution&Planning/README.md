# Whiteboard Arm — Rebuilt

This is a **new independent project**. It does **not** modify or depend on any of the v1–v27 patches. There is **one desktop app**, one set of arm dimensions, one discrete path planner, and one Pi worker.

## Start on Windows

1. Extract the ZIP into `Downloads\Whiteboard_Arm_Rebuilt`.
2. Double-click **INSTALL_AND_RUN.cmd** (Python 3.12 required). This creates a local `.venv`, installs Pillow, NumPy, OpenCV, and Paramiko, and launches the window.
3. After first installation, double-click **RUN.cmd** or run:

   ```powershell
   cd "$env:USERPROFILE\Downloads\Whiteboard_Arm_Rebuilt"
   .\.venv\Scripts\python.exe app.py
   ```

No Python install, Pi SSH, or older project files are needed to **preview** and plan images. Pi SSH is used only for physical motor commands or electrical direction verification. The app transfers its Pi worker automatically.

## Permanent motor wiring — no swapping

| Mechanical function | Waveshare HAT (B) | Raspberry Pi BCM | Electrical terminals |
|---|---|---|---|
| MAIN LINK / shaft 1 | M1 | DIR 13, STEP 19, EN 12 | A1, A2, B1, B2 |
| FOREARM / shaft 2 | M2 | DIR 24, STEP 18, EN 4 | A3, A4, B3, B4 |

**Positive shaft rotation = clockwise, viewed directly at the corresponding shaft end.** Your open-belt output linkage is assumed to rotate clockwise with the shaft, as you specified. Thus positive main-link motor steps rotate the main link clockwise; positive forearm motor steps rotate the forearm clockwise. The forearm command is the **absolute forearm angle**, not the elbow's relative angle.

**The DIR electrical level that actually turns your shaft clockwise cannot be inferred from the CAD or HAT terminals; it depends on coil wiring.** The one-time direction test below saves this polarity permanently to `user_settings.json`—no swap/invert controls or code edits are required afterward.

### One-time clockwise polarity check (mandatory for physical runs)

1. **Disconnect both motor belts.** The test deliberately bypasses arm collision constraints and rotates a free motor shaft.
2. Enter Pi host, username, SSH password. Press **Test M1 shaft clockwise**. The Pi commands M1 shaft to move 18° at low speed. Observe **looking directly at its shaft**. Answer whether it actually moved clockwise. If counterclockwise, the software reverses electrical DIR; repeat the test. Same process with M2.
3. Once both show OK, the polarities are saved in `user_settings.json` and the software always uses them. Re-verify if you change motor wiring.
4. Reconnect belts and, with motor power OFF, manually place the linkage in its defined home pose. Select appropriate DIP settings, then confirm both home/DIP boxes.

The direction check **must not be run with belts connected**, particularly at the mechanical collision home angle.

## Microstepping DIP switches (HAT B)

| Software selection | D0,D1,D2 (M1) | D3,D4,D5 (M2) | Output increment with 4:1 reduction |
|---|---|---|---|
| Full step | `0,0,0` | `0,0,0` | 0.45° per motor STEP pulse |
| 1/8 step | `1,1,0` | `1,1,0` | 0.05625° per motor STEP pulse |

The software cannot alter these physical DIP switches. The GUI scales speed/acceleration when the mode changes; **turn power off before moving the switches**. Note: D0/D3 control MODE0, D1/D4 control MODE1, D2/D5 control MODE2, so 1/8 stepping is `110` **in D0,D1,D2 order** (although some tables show `011` in the reversed MODE2,MODE1,MODE0 order).

## Geometry / home

- 36 × 24-inch board, pivot at top center (X=18, Y=0), +Y down.
- 8-inch primary rod, 8-inch parallel return rod, equal 2-inch end brackets.
- Elbow-to-contact-point distance 232.28 mm measured in CAD. Contact point offset: **50.84 mm along forearm, 13.29 mm perpendicular**; nominal rigid forearm body is derived and avoids double counting.
- Manual home: main link straight vertically down (0°), absolute forearm +34.57512606° clockwise from down. This is the **collision boundary**, not a safe drawing pose. Increasing the relative forearm-minus-main angle is safe; pen-down adds +2° clearance.
- The physical working region is sampled from exact marker-tip IK and reduced to an interior rectangle capped at 50% of the reachable region's width and height. Moving pen-up to/from home can occur outside that drawing region while respecting the joint collision boundary.
- 4:1 pulley reduction for both shafts. Servo GPIO23: 110° UP, 90° DOWN by default.

## Image → physical grid → smooth curve → grid

1. Load a JPG/PNG; trace as centerline or outline. The actual traced artwork bbox, not the image's whitespace, is centered in the interior safe region.
2. For every sample, compute ideal IK and test nearby **integer M1/M2 step pairs** using exact forward kinematics. Select low-error pairs with a DP search penalizing extra step travel and motor direction reversals.
3. Use a **uniform cubic B-spline on those selected grid points**. A B-spline generally travels **between** reachable motor dots, so its densely sampled curve is **snapped to a second sequence of valid motor dots**.
4. Validate **every synchronized DDA step between motor targets** against the mechanical collision and drawing constraints. A target that cannot pass validation causes a plan error, not an unsafe run.
5. Move via synchronized two-motor GPIO waves on the Pi, with acceleration/deceleration look-ahead and soft jerk shaping. The engine stops to zero at a motor sign reversal. Microstepping remains selectable.

The blue stroke in the preview shows the actual snapped motor-dot path; gray is the intended image. Small gray dots show samples of the reachable motor positions. The preview is **commanded position**, not measured motion.

**Important limitation:** The soft jerk option smooths changing acceleration but does *not* mathematically guarantee a strictly bounded-jerk S-curve. Neither software nor a B-spline can eliminate motor stalls caused by insufficient torque, mechanical binding, or thermal driver shutdown. The system has no encoders or limit switches.

## Files

- `app.py`: the only Windows GUI.
- `settings.py` and generated `user_settings.json`: all dimensions, electrical direction calibration, motor rates, step mode, servo positions.
- `arm.py`: physical FK/IK, link orientation, motor lattice, collision and workspace.
- `image_trace.py`: standalone image tracing.
- `planner.py`: discrete motor-dot planning and cubic B-splines.
- `motion_plan.py`: synchronized acceleration and soft jerk look-ahead.
- `pi_worker.py`: Pi pulse generation, servo, STOP, command feedback.
- `direction_check.py`: two isolated unloaded clockwise shaft tests.
- `connection.py`: SSH upload and command/control.
- `test_rebuild.py`: runnable offline regression tests.

Run tests on Windows:

```powershell
.\.venv\Scripts\python.exe -m unittest test_rebuild -v
```

## Safety

Motor movement is **open-loop**. The Pi reports commanded steps only. Manually re-home after stalls, stops, failed jobs, driver power interruptions, or switching DIP modes. STOP is a software request that disables drivers; it is **not a physical emergency stop** and may release holding torque. Keep an accessible physical motor-power cutoff and support the arm against falling. Always test unloaded direction first, with the belts disengaged.
