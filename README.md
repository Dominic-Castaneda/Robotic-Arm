# Robotic Arm Pick-and-Place System

EGR 2800, Group 8. Oakland University, Fall 2026.

**Team:** Claire Wilson, Melissa Seiti, Anthony Cruz-Gomez and Dominic Castaneda.

A five-servo pick-and-place arm on a rotating base, run by an Arduino Uno and two joysticks. It picks a small cube from a shelf and places it in one of three pockets. An IR break-beam in each pocket lights that pocket's LED when a cube is in it. The final build is v4.5. The CAD has 627ZZ roller bearings under the base, but they were left out of the finished arm.

![CAD render of the arm](media/arm_cad_render.png)

**Demo video:** [watch it on dominiccastaneda.com](https://www.dominiccastaneda.com/project/51e3fe03-8f2a-40ee-ae73-c15bd0775215#demo)

## Hardware

| Joint | Pin | Servo | Safe range (deg) | Home (deg) |
|---|---|---|---|---|
| Gripper | D10 | MG90S | 20 to 90 (90 = open) | 90 |
| Wrist | D9 | MG90S | 5 to 110 | 5 |
| Elbow | D6 | MG90S | 5 to 175 | 113 |
| Shoulder | D5 | MG996R | 20 to 170 | 67 |
| Base | D3 | MG996R | 5 to 175 | 142 |

The limits were measured one joint at a time (Dec 6, 2026). They keep each joint off its hard stops but do not prevent every combined pose from reaching the table or shelf, so drive slowly near them. Details are in [`firmware/Arm_Calibration/Servo_Limits_for_Coding_Team.txt`](firmware/Arm_Calibration/Servo_Limits_for_Coding_Team.txt).

## Wiring

| Arduino pin | Connects to |
|---|---|
| D3, D5, D6, D9, D10 | Servo signals: base, shoulder, elbow, wrist, gripper |
| A0 / A1 | Joystick 1 VRx (base) / VRy (shoulder) |
| D2 | Joystick 1 button: go to home pose |
| A2 / A3 | Joystick 2 VRx (wrist) / VRy (elbow) |
| D4 | Joystick 2 button: gripper open / close |
| D7, D8, D12 | IR receivers for pockets 1 to 3 (internal pull-ups) |
| A4, A5, D11 | Pocket LEDs 1 to 3, each through a 220 ohm resistor to GND |

- The servos run from a separate 6 V supply with its ground tied to the Arduino GND. Never power them from the Arduino's 5 V pin.
- The IR emitters, receivers and joysticks run from the Arduino 5 V.

## Repository layout

```
firmware/
  Arm_Joystick_Final/   final demo code: joystick control, pocket sensing and LEDs
  Control_Panel/        Arm_Control_Panel.html (3D browser control panel over USB) and the
                        Arm_Serial_Control sketch it talks to (also takes the joysticks, saves calibration to EEPROM)
  Arm_Starter/          minimal sketch with the joint limits and slow homing
  Arm_Calibration/      jog one joint at a time to find its stops, plus the measured limits
  Easy_Calibration/     guided +/- calibration that prints the limits and home pose
  Gripper_Sweep_Test/   sweeps the gripper servo (D10)
  Wrist_Sweep_Test/     sweeps the wrist servo (D9)
cad/
  Robotic_Arm_v4.5_full_assembly.step   the as-built arm, with every part
  09_Gripper_Palm_v4.5.step             revised gripper palm
  09b_Wrist_Elbow_Tab_Shim_3mm.step     3.0 mm tab shim (make 4)
  21_Shelf.step                         pick-up shelf
  Joystick_Box_v5.step                  one-piece joystick box
  stl/                                  printable versions of the parts above
media/                                  render and section views
```

## Running it

**Joystick demo.** Upload `firmware/Arm_Joystick_Final` to an Arduino Uno (Serial Monitor at 115200 baud). At power-up, keep both sticks centred and the pockets empty for the first second while the sketch learns the centred and empty readings. The arm then moves to home. Joystick 1 drives the base and shoulder, joystick 2 the wrist and elbow. The further a stick is pushed, the faster the joint moves (up to 60 deg/s).

**Browser control panel.** Upload `firmware/Control_Panel/Arm_Serial_Control`, then open `Arm_Control_Panel.html` in Chrome or Edge and connect to the Arduino's serial port. The panel shows a 3D model of the arm and sends joint moves, homing, calibration and LED tests over USB.

## Printing notes

- Print the joystick box upside down, and print the hole test piece first to check the fit.
- The v4.5 gripper palm replaces the v4.4 palm (grey below), and is used with four 3.0 mm wrist-elbow tab shims (orange).

![Palm v4.4 vs v4.5](media/palm_v4.4_vs_v4.5.png)
