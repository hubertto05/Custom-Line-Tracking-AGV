# AGV KIET17 PD/PI

Target: KiệtPCB STM32F103C8, rear differential drive with two independent motors,
front caster. User measured wheel diameter 65 mm, rear track 180 mm,
rear axle to optical sensor row 245 mm. Five horizontal TCRT5000 sensors, pitch 17 mm.

Retained from AGV_PD_Y_030_20261201: event-driven mission, chosen-branch guide,
omega PD with filtered D/slew, direct encoder PI and manual v_ref/gains.
PD/PI/kinematics source algorithms are byte-identical to supplied archive.
CURVE_FIX changes the LEARN fallback in line_guide.c as described below.
Hardware adaptation: Kiet PWM/encoders/ADC/software I2C, 1 us isolator pulses,
3S voltage calibration/protection, board-specific Flash, START/STOP and optional OLED.
No KF/EKF/AUTO/SURVEY, distance windows, recovery search or position creep.

Read ../../huong_dan/HUONG_DAN.txt. Start with the SENSOR WIRING TABLE.
Sensor connector is NOT pin-compatible with Kiet main-board J2.
Firmware source and binaries are for this combination only. Do not flash the R22 binary.

PowerShell from this folder:
  powershell -ExecutionPolicy Bypass -File .\build_firmware.ps1
  powershell -ExecutionPolicy Bypass -File .\nap_firmware.ps1
  powershell -ExecutionPolicy Bypass -File .\kiet.ps1 -Mode Monitor -Port COM7
  powershell -ExecutionPolicy Bypass -File .\kiet.ps1 -Mode Run -Port COM7 -OutDir .\logs\do

Run mode waits for typed START then Enter. STOP or Q then Enter stops/saves.
Monitor mode opens braked. Every new board starts with autostart=0, no valid calib.
Voltage calibration is optional. Timed motor service/START still require motor power.
Uncalibrated voltage readings and low-battery thresholds are not verified against real volts.
SAVE stores calibration. Do not restore old board parameter pages.

Switch autostart: STOP, SET autostart 1, SAVE. With valid line/color calibration,
motor supply OFF for at least 1 second then ON arms a nonblocking 1-second start,
also while USB keeps the MCU alive. A true MCU power-on can also arm startup.
Actual START still requires detected line, fresh TCS data and supply state OK.
STOP cancels the countdown. DONE/STOP never restart while supply stays ON.
A fresh supply cycle acknowledges only BATTERY errors, never other faults.
Disable persistently: STOP, SET autostart 0, SAVE. Setting 1 while already ON
does not start the vehicle. Flash record remains K171/version 9/228 bytes;
existing saved KIET17 calibration and manual gains are preserved.
First 100 CSV headers exactly match the user's sample; four battery columns appended.

KIT_SYNC_20261208: kit.pdf printed pp.69-78 identifies actual duty % -> rpm:
RIGHT (report motor 1): 42.405/(s+26.353), PI Kp=.71569 Ki=18.8607.
LEFT (report motor 2): 44.13/(s+27.22), PI Kp=.75978 Ki=20.6811.
PD report gains 186.570/36.842 use metres; runtime gains .186570/.036842 use mm,
with the existing negative sign for the right-positive line-error coordinate.
The measured sensor offset remains 245 mm; the PDF analysis uses 220 mm.
The supplied PD gains do not produce the complex poles claimed in the report.
See ../../verification/Kit_model_mapping.json and guide section 8 for the check.

Saved manual v_ref and gains always override defaults at boot. To explicitly
select the PDF gains: STOP, KIT_GAINS, GAINS, SAVE. KIT_GAINS changes exactly six
PI/PD gains in RAM, cancels any pending autostart, and preserves all calibration,
CPR, signs, manual speed, filter, limits and autostart flag. It never starts motion.
All SET v_ref / pi_kp_l / pi_ki_l / pi_kp_r / pi_ki_r / pd_kp / pd_kd remain active;
SAVE persists the manually selected values. No automatic speed-based retuning.
START refusal now prints STATUS/LINE/VBAT to show the actual missing gate.

CURVE_FIX_20261208: the recorded run stopped at t=1990890ms with found=1,
phase LEARN, guide_valid=0 after 80ms HOLD. In LEARN, a single observed line
with at least one visible edge now uses its FULL centroid. Two visible edges
remain mandatory for learning line width, not ordinary following on a curve.
An unbounded all-dark patch, actual lost line and active chosen-branch guards
retain their brakes. See verification/Before_patch_regression.json at package root.

RAM trial for .30 m/s: STOP, RESET, SET pd_kp .16, SET pd_kd .009,
SET pd_d_tau .06, SET pd_omega_slew 10. No hardware optimum is claimed.
Standalone trials require SAVE before resetting or cutting MCU power. Confirm
GAINS after saving. KIT_GAINS restores the PDF gains, not this trial profile.
Do not infer a failed trial of new gains from an offline run that reloaded old Flash.

Verification (PC only): tools/run_native_direct.py and python -m unittest discover -s python_tests.
No upload or hardware run performed during preparation. No measured tracking-performance claim.
Historical R22-only tests/fixtures are excluded from the release package and test filters.
