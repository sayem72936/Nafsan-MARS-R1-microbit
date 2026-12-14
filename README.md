# NAFSAN MARS R1 – 3D-printed 6-wheel rocker-bogie Mars rover

![NAFSAN MARS R1](Images/rover_iso.png)

A small Mars rover in the style of NASA's Curiosity and Perseverance. It has **6 driven wheels**, a real
**rocker-bogie suspension with a differential bar**, **4 steering corners** (curves and turning on the
spot) and a **camera mast** that turns and tilts the HC-SR04P "eyes". It runs on a **BBC micro:bit V2**
in a **micro:bit breakout board** with a **PCA9685 servo board** and 2 small **DRV8833** motor drivers, which drive the 6 cheap **TT gear motors** and the 6
small servos, and you drive it from a **phone over Bluetooth** (built into the micro:bit). The
micro:bit's LED display and buttons A / B look out of a window in the rear wall. In auto mode it explores on its own: it scans with the mast, stops for
rocks and walls, looks left and right and picks the clearer way.

![The rover crossing rocks (from the animation)](Images/mars_rover_animation_preview.gif)

**▶ Watch the 3D animation:** [Images/mars_rover_animation.mp4](Images/mars_rover_animation.mp4) (43 s). It shows the steering, driving over rocks with the suspension at work, a curve, a spin on the spot, a camera panorama and auto-explore stopping in front of a boulder. The motion comes from the same suspension solver as `check_fit.py` and copies the micro:bit program, so the real rover moves the same way.

| Folder | What's inside |
|---|---|
| `STL/` | **The print files: 6 beds for a 200 × 200 mm printer**, already laid out in print orientation, plus previews. `STL/single_parts/` has each part alone, for reprints. |
| `CAD/` | Parametric source (Python). `rover_generator.py` = the parts, `check_fit.py` = fit, motion and collision tests, `bed_layouts.py` = print beds. `check_fit_report.txt` = the latest test result. |
| `MakeCode/` | **`NafsanMars_microbit.hex`: drag it onto the micro:bit.** `robot.ts` is the program (MakeCode TypeScript), `main.ts` adds the shared PCA9685 + Bluetooth code. |
| `PhoneApp/NafsanMars_Controller.html` | The phone app: one web page using Web Bluetooth (Android Chrome, iPhone Bluefy). `build_app.py` regenerates it. |
| `Images/` | Rendered views, bed previews, the 2D design sheet (`mars_2D_design_sheet.png` / `.svg`), the wiring diagram (`mars_wiring_diagram.png` / `.svg`), the step-by-step assembly pictures (`guide/`) and the 3D animation (`mars_rover_animation.mp4`). |
| `NAFSAN MARS R1 (microbit) - Build Guide.pdf` | **This guide as a printable PDF**, with all the pictures. `CAD/build_guide_pdf.py` rebuilds it after you edit this README. |

---

## 1. How it works

**Rocker-bogie.** Each side has a long **rocker** (pivoting on the body) carrying the front wheel and a
shorter **bogie** (pivoting on the rocker) carrying the middle and rear wheels. There are no springs:
when one wheel climbs a rock the rocker and bogie tilt, and the other wheels stay on the ground.

**Differential bar.** The two rockers are joined through the bar on the deck. When the left rocker
tilts up, the bar makes the right one tilt down by the same angle, and the body stays at the average,
so it tilts only half as much as the wheels move.

**Driving.** All 6 wheels are driven by 4 motor outputs on the 2 DRV8833 modules: on each side the front and
middle motors share one output (in parallel) and the rear motor has its own, and the program drives
both outputs of a side together. The 4 corner wheels steer with servos so that all wheels roll around the same centre
(Ackermann geometry, as on the real rover). For a **spin on the spot** the corners turn to 43.5° and the
two sides run in opposite directions.

**Camera mast.** One servo turns the mast (pan), one tilts the head. The HC-SR04 is in the head, so the
rover measures distance wherever it looks.

**Electronics.** The electronics carrier (breakout, PCA9685, AMS1117) sits on 4 stand-offs at the back of the body with the micro:bit near the rear wall. The 2 × 18650 holder lies at the front left, the buck converter and the 2 DRV8833 modules at the front right.

| Turning on the spot | Climbing a 30 mm rock |
|---|---|
| ![spin steering](Images/rover_spin_steering.png) | ![on a rock](Images/rover_on_rock.png) |

| Side | Inside (deck removed) |
|---|---|
| ![side](Images/rover_side.png) | ![inside](Images/rover_inside.png) |

Main sizes: 262 × 230 mm, 273 mm tall to the top of the mast head. Wheels Ø72 × 30 mm, track 200 mm,
wheelbase 190 mm. The body is **88 mm above the ground**. The suspension is tested for rocker ±12° and
bogie ±18°, which covers **rocks 30 mm high** under any wheel with all 6 wheels touching.

### Studs that fit LEGO® bricks: 2 × 4 on top, 2 × 4 underneath

- **On top: 8 studs** (2 × 4), standard 4.8 mm studs on the standard 8 mm brick grid, on the deck, between the high-gain antenna and the differential bar. Click on a 2 × 4 LEGO® brick or plate, or any bigger plate, and build on it.
- **Underneath: 8 sockets** (2 × 4), under the middle of the body floor. They take the studs of a 2 × 4 brick or plate from below. (Studs pointing down can't print, because the floor lies on the print bed.)
- Eight points hold far better than two, so the mount carries bigger builds: a rider, a sensor holder, a flag, a cargo box, a trailer hitch or your own add-on.
- Too tight or too loose with your bricks? Change `STUD_D` (studs) or `SOCKET_D` (sockets) in `CAD/lego.py` and re-run the generator; the notes at the top of that file say which way to go. `check_fit.py` checks that both spots are flat and solid and that a 2 × 4 brick on them stays clear of everything that moves.

### 2D design sheet

All views to scale with the main dimensions, and every part numbered (`Images/mars_2D_design_sheet.png`, or the `.svg` to zoom or print sharp):

![2D design sheet](Images/mars_2D_design_sheet.png)

## 2. Parts list

**Electronics**

| Qty | Part | Notes |
|---|---|---|
| 1 | **BBC micro:bit V2** (V2.2 is fine) | V2 needed: Bluetooth + speaker for beeps and the horn |
| 1 | **PCA9685 16-channel servo board** (the common blue "16-channel 12-bit PWM / servo driver", I2C address 0x40) | Makes the servo pulses (and the motor PWM). Servo **S1 plugs onto channel 0**, S2 onto channel 1 and so on. 62.5 × 25.4 mm. Its two 6-pin end headers get **bent straight up with pliers** (no soldering). |
| 1 | **micro:bit breakout board with an upright edge socket** (search "micro:bit breakout board"; the micro:bit stands up in it and every pin comes out on a 2.54 mm header) | Brings P1, P2, P19 (SCL), P20 (SDA), 3V and GND out to header pins. The pin order differs between makers: follow the labels printed on yours. |
| 1 | **AMS1117-3.3** regulator module (3 pins: IN, GND, OUT) | Makes 3.3 V for the micro:bit and the PCA9685 chip from the buck's 5 V. |
| 2 | **DRV8833 dual motor driver module** (the small 2-motor board, about 18 × 16 mm) | Drives 2 motor outputs each (M1 / M2 on #1, M3 / M4 on #2). Its 4 inputs take jumper wires from the PCA9685's PWM pins; its VCC comes from the switched 7.4 V battery. |
| 6 | TT gear motor, 1:48, **double shaft** (yellow, 3–6 V) | The common "smart car" motor. Single-shaft works too. |
| 4 | MG90S micro servo (metal gears), with the double-arm horn and screws | Steering. SG90 works, but MG90S hold the wheels straighter. |
| 2 | SG90 micro servo, with the single-arm horn and screws | Mast pan + tilt |
| 1 | **HC-SR04P** ultrasonic sensor (3.3 V version, or RCWL-1601) | The eyes, in the mast head. The plain 5 V HC-SR04 is not safe on micro:bit pins. |
| 1 | 2 × 18650 battery holder + 2 × **protected** 18650 cells | 7.4 V. The rover does not measure the battery: use cells with a protection circuit. |
| 1 | 5 V buck converter, **5 A** (XL4015 5 A module or a 5 V 5 A UBEC) | Powers the 6 servos (PCA9685 V+) and, through the AMS1117, the micro:bit. The motors run from the battery through the DRV8833s. |
| 1 | KCD1 mini rocker switch (cut-out 19 × 13 mm) | In the deck |
| 1 | 1000 µF / 10 V capacitor | Across the 5 V output, stops resets |
| 4 | Dupont F-F jumper wires, 30 cm | HC-SR04P up the mast to the P-header |
| — | Thin hook-up wire, heat-shrink, foam tape, velcro | |

**Screws and nuts** (all M3 bolts with nyloc or plain nuts as listed)

| Qty | Size | Where |
|---|---|---|
| 12 + 12 | M3 × 30 + nut | 2 per TT motor, through the wheel leg |
| 8 + 8 | M3 × 25 + nut | Steering brackets to the rocker / bogie feet |
| 4 | M3 × 12 | Middle wheel legs to the bogies (self-tapping into the bogie pads) |
| 2 + 2 | M3 × 20 + nut | Rocker pivots on the body (bolt from inside, nut in the hex trap of the rocker) |
| 2 + 2 | M3 × 25 pan or button head + nyloc nut | Bogie pivots: the head goes on the body side (only 4 mm room there), nyloc outside |
| 1 + 1 | M3 × 25 + nyloc nut | Differential bar pivot on the deck |
| 4 + 4 | M3 × 20 + nyloc nut | Differential links, both ends |
| 4 | M3 × 10 | Deck into the body corner posts (self-tapping into the printed posts) |
| 4 | M3 × 6 countersunk | Electronics carrier on the body stand-offs |
| 2 | M3 × 10 | Robot arm to the front wall |
| 6 | M2 × 8 (or the motor kit's long screw) | Wheel onto the motor shaft end |
| — | Servo screws | Included with the servos: flange screws (M2 self-tapping) and horn screws |

Snug every **pivot** nut only until the part still swings freely: the suspension must move by its own weight.

## 3. Printing

Six jobs, plus the small electronics carrier. All files are in `STL/`, laid out for a **200 × 200 mm bed** (each layout fits inside 190 × 190 mm), every part in its print orientation:

| File | On the bed | Layout | Supports |
|---|---|---|---|
| `NAFSAN_MARS_BED_1_body.stl` | Body (open top up) | 150 × 113 × 60 mm | none |
| `NAFSAN_MARS_BED_2_deck_2rockers.stl` | Deck + 2 rockers | 166 × 179 × 22 mm | none |
| `NAFSAN_MARS_BED_3_4wheels.stl` | 4 wheels | 151 × 151 × 30 mm | none |
| `NAFSAN_MARS_BED_4_6legs_4brackets.stl` | 6 wheel legs + 4 steering brackets | 186 × 172 × 55 mm | none |
| `NAFSAN_MARS_BED_5_2wheels_bogies_bar_links.stl` | 2 wheels, 2 bogies, differential bar, 2 links | 151 × 188 × 30 mm | none |
| `NAFSAN_MARS_BED_6_mast_head_rtg_antenna_arm.stl` | Mast, head, RTG, antenna, robot arm | 152 × 98 × 73 mm | none |
| `NAFSAN_electronics_carrier.stl` | Electronics carrier (flat side down) | 58 × 63 × 6 mm | none |

| Bed 1 | Bed 2 | Bed 3 |
|---|---|---|
| ![bed 1](Images/bed_1_layout.png) | ![bed 2](Images/bed_2_layout.png) | ![bed 3](Images/bed_3_layout.png) |

| Bed 4 | Bed 5 | Bed 6 |
|---|---|---|
| ![bed 4](Images/bed_4_layout.png) | ![bed 5](Images/bed_5_layout.png) | ![bed 6](Images/bed_6_layout.png) |

**Settings:** PLA or PETG, 0.2 mm layers, 3 walls, 20 % infill (use 40 % for the rockers, bogies and
wheel legs if your slicer allows per-object settings). No supports, no brim needed.

**Colours like the real rover:** body, deck and mast in white or light grey, rockers and bogies in
silver, legs and brackets in dark grey, wheels in silver or grey, the antenna in gold, the RTG in
black or dark grey.

- **The electronics carrier** (`STL/NAFSAN_electronics_carrier.stl`, about 14 g) holds the micro:bit breakout, the PCA9685 and the AMS1117. Print it flat side down, rails and fence up. It is small, so it can go on the same bed as another job if there is room.
- The wheels print inner face down; their grousers (the chevron treads) need no support.
- The motor and pivot holes are sized for 0.2 mm clearance. Turn on elephant-foot compensation so the
  first-layer holes keep their size.

## 4. Measure first (2 minutes with calipers)

TT motors and servos differ slightly between makers. The defaults are typical. If yours differ, change
the number at the top of `CAD/rover_generator.py`, then run the scripts again (section 10).

| Parameter | Default | What it is |
|---|---|---|
| `MOTOR_THICK`, `MOTOR_W` | 18.8, 22.5 | TT motor gearbox thickness (along the shaft) and width |
| `MOTOR_HOLE_D`, `MOTOR_HOLE_DX` | 20.0, 8.75 | Shaft to the 2 long mounting holes, and their half-spacing across (17.5 mm apart) |
| `SHAFT_OUT` | 9.0 | How far the shaft sticks out of the gearbox face |
| `FL_HOLE` | 27.8 | Servo: distance between the 2 flange screw holes |
| `HORN_TOP` | 32.4 | Servo: case bottom to the outer face of the fitted horn |
| `HORN_HOLE` | 11.5 | Horn hub to the horn hole used for the fixing screws |

Quick test: print one wheel leg and one wheel first. Bolt a motor into the leg and push the wheel on.
If both fit, print everything.

## 5. Wiring

![Wiring diagram](Images/mars_wiring_diagram.png)

For a sharp version you can zoom or print, open `Images/mars_wiring_diagram.svg` (regenerated by
`CAD/rover_wiring.py`). Every part is drawn from above with its pins in their real places.

**Power**

```
 BATTERY + ──► deck SWITCH ──┬─► BUCK IN+      BUCK OUT+ (5.0 V) ──┬─► PCA9685 V+ screw terminal (servo power)
                             │                                     └─► AMS1117 IN ─► OUT (3.3 V) ─► breakout 3V (micro:bit)
                             └─► DRV8833 VCC (motor power, 7.4 V)
 BATTERY – ────────────────────► BUCK IN–      BUCK OUT– ──► every GND: PCA9685, breakout, AMS1117, DRV8833
                                               + 470–1000 µF capacitor across OUT+ / OUT–
 breakout 3V ─► PCA9685 VCC      breakout P19 ─► PCA9685 SCL      breakout P20 ─► PCA9685 SDA
```

- **Set the buck to 5.0 V with a multimeter BEFORE you connect it.** The 5 V goes only to the PCA9685's
  **V+ screw terminal** (servo power) and the **AMS1117 IN**. The micro:bit and the PCA9685's VCC pin take **3.3 V only**.
- All the GNDs are joined: battery –, buck, PCA9685, breakout, AMS1117, DRV8833.
- **Switch the robot OFF before you plug the USB cable into the micro:bit** to flash it.

**Connections**

| PCA9685 channel / breakout pin | To | Note |
|---|---|---|
| **0 / 1 / 2 / 3** (S1–S4) | Steering servos **FL / FR / RL / RR** | Servo plugs: brown = GND, red = V+, orange = PWM |
| **4** (S5) | Mast **pan** servo | |
| **5** (S6) | Mast **tilt** servo | |
| **P1** (breakout) | HC-SR04P **TRIG** | |
| **P2** (breakout) | HC-SR04P **ECHO** | |
| **3V / GND** (breakout) | HC-SR04P **VCC / GND** | 3.3 V only |

**Motor drivers (DRV8833).** Each motor is driven by 2 PCA9685 channels through a DRV8833 module. Use F-F jumpers
from the PCA9685's **PWM pins** (the signal row of the servo headers) to the DRV8833 inputs:

| Motor | PCA9685 channels | DRV8833 | Inputs | Motor wires on |
|---|---|---|---|---|
| **M1** left front + left middle | 14, 15 | #1 | IN1, IN2 | OUT1, OUT2 |
| **M2** right front + right middle | 12, 13 | #1 | IN3, IN4 | OUT3, OUT4 |
| **M3** left rear | 10, 11 | #2 | IN1, IN2 | OUT1, OUT2 |
| **M4** right rear | 8, 9 | #2 | IN3, IN4 | OUT3, OUT4 |

- DRV8833 **VCC** → switched battery + (7.4 V), **GND** → GND. The program limits the motors to 75 % so they see
  about 5.5 V.
- If your module has an **EEP**, **SLP** or **STBY** pin, wire it to **3V** (the driver sleeps when it is low).
- A motor turns the wrong way? Swap its 2 wires on the DRV8833 outputs.
- On each side, the front and middle motors share one output: wire them in parallel (red to red).

Bluetooth and the speaker (horn and beeps) are built into the micro:bit V2.

Label each cable (FL, FR, RL, RR, PAN, TILT, M1–M4) before you close the body. It saves a lot of guessing.

## 6. Assembly

**Tools:** small Phillips screwdriver, 2.5 mm Allen key, 5.5 mm spanner or pliers for the M3 nuts,
soldering iron, side cutters, multimeter.

### The electronics carrier (build it first)

All the micro:bit electronics sit on one small printed plate, **`STL/NAFSAN_electronics_carrier.stl`**
(58 × 63 × 3 mm, prints flat with no supports in about 25 minutes). It has 4 countersunk corner holes,
2 low rails for the PCA9685 and a low fence for the breakout.

1. **Bend the PCA9685's two 6-pin end headers straight up** with flat-nose pliers, one row at a time.
   They come bent sideways at 90°. Standing upright, they take the jumper plugs from above and keep the board
   narrow enough to fit the robot. No soldering.
2. Stick the **PCA9685** on the 2 rails with foam tape, servo headers along the outer edge.
3. Stick the **micro:bit breakout** on the other half with foam tape, its edge against the fence, the
   socket upright and its pin header towards the PCA9685.
4. Stick the **AMS1117-3.3** module in the free corner between the two boards, at the end of the fence.
5. Jumper wires (female-female): breakout **P19 → SCL**, **P20 → SDA**, **3V → VCC** and **GND → GND**
   of the PCA9685 (its upright end pins). AMS1117 **OUT → 3V** of the breakout, AMS1117 **GND → GND**.
   The AMS1117 **IN** and the PCA9685's **V+ screw terminal** get the buck's 5 V later (section 5).
6. Push the micro:bit into the socket, **display facing away from the PCA9685**.

### Which part goes where

| Part | Where it goes | Fixed with |
|---|---|---|
| Body (printed) | The centre box. Electronics inside, rockers on its sides, a window in the rear wall for the micro:bit. | — |
| Deck (printed) | The lid. Carries the switch, mast, differential bar and decorations. | 4 × M3 × 10 into the corner posts |
| 6 wheel legs (printed) | One per wheel. The TT motor bolts inside, the wheel goes on its shaft. | 2 × M3 × 30 + nuts per motor |
| 6 wheels (printed) | On the motor D-shafts | Press fit + M2 × 8 into the shaft end |
| 4 steering brackets (printed) | Under the ends of the rockers and bogies. The steering servo hangs in them, shaft down. | 2 × M3 × 25 + nuts to the beam, servo flange screws |
| 2 rockers (printed) | Long beams, pivot on the body sides. Front steering corner at the front end. | M3 × 20 + nut in the hex trap |
| 2 bogies (printed) | Pivot under the rear of the rockers. Middle wheel + rear steering corner. | M3 × 25 + nyloc |
| Differential bar + 2 links (printed) | On top of the deck, links down to the front of each rocker | M3 × 25 pivot, 4 × M3 × 20, all with nyloc |
| Mast + head (printed) | Mast on the pan servo, head on the tilt servo, HC-SR04 in the head | Servo horn screws |
| RTG, antenna, robot arm (printed) | Decorations at the rear, on the deck and on the front wall | Pegs / 2 × M3 × 10 |

### Step 1: Print the parts

![Step 1: printed parts](Images/guide/guide_01_printed_parts.png)

Print the 6 beds (section 3). Clean the holes with a 3 mm drill by hand if a bolt is tight, especially
the pivot holes: they must turn freely.

### Step 2: Wheel modules (make 6)

![Step 2: wheel module](Images/guide/guide_02_wheel_module.png)

Put a TT motor inside each wheel leg with its wires pointing up and the shaft through the big hole.
Fix it with 2 × M3 × 30 and nuts through the long motor holes. Push a wheel onto the D-shaft and fix it
with an M2 × 8 screw into the shaft end. Solder 2 wires (about 30 cm) to each motor and mark the red
(+) one.

### Step 3: Steering corners (make 4)

![Step 3: steering corner](Images/guide/guide_03_steering_corner.png)

Hang an MG90S in each steering bracket, **shaft down**, and fix it with its 2 flange screws. Screw the
double-arm horn onto the top plate of a wheel leg (front and rear legs only). Do **not** push the horn
onto the servo yet: that happens in step 10 in calibrate pose.

### Step 4: Rocker-bogie sides (make a left and a right)

![Step 4: rocker-bogie side](Images/guide/guide_04_rocker_bogie.png)

Bolt a steering bracket under the front end of each rocker and under the rear end of each bogie
(2 × M3 × 25 + nuts each). Screw the middle wheel leg straight under the bogie with 2 × M3 × 12 (no
steering). Join the bogie to the rocker with an M3 × 25 bolt, **head on the rocker's inner (body)
side** and the nyloc nut outside on the bogie: tighten only until the bogie still swings freely. The
two sides are mirror images.

### Step 5: Electronics into the body

![Step 5: electronics](Images/guide/guide_05_electronics.png)

1. Build the electronics carrier (above) with the micro:bit in its socket.
2. Screw the carrier onto the 4 stand-offs at the back of the body with 4 × M3 × 6 countersunk screws: the
   micro:bit stands near the rear wall, **display facing the rear window**. Stick the 2 DRV8833 modules next to
   the buck converter with foam tape.
3. Stick the battery holder (front left) and the buck converter (front right, **set it to 5.0 V first!**)
   down with foam tape or velcro.
4. Wire the power as in section 5. Leave the motor and servo plugs free for now.

### Step 6: Mount both sides on the body

![Step 6: sides on the body](Images/guide/guide_06_sides_on_body.png)

Push an M3 × 20 bolt from inside the body through the pivot hole, put the rocker on it and screw an
M3 nut into the hex trap on the outer face of the rocker. Snug, not tight: the rocker must swing. Lead the motor and
servo cables through the body slots and connect them (motors to M1–M4, steering servos to S1–S4,
see section 5).

### Step 7: Deck and differential bar

![Step 7: deck and differential](Images/guide/guide_07_deck_differential.png)

Snap the rocker switch into the deck and wire it. Bolt the differential bar to the deck with the
M3 × 25 pivot bolt and a nyloc nut. Connect each end of the bar to the front of its rocker with a link
(M3 × 20 + nyloc at both ends). Put the deck on and fix it with 4 × M3 × 10. Now push one side of the
rover down: the other side must rise. If it binds, loosen the pivot nuts a little.

### Step 8: Camera mast

![Step 8: camera mast](Images/guide/guide_08_mast.png)

Fix the pan SG90 under the deck (shaft up through the deck), the tilt SG90 in the top of the mast, and
clip the HC-SR04P into the front of the head. Run the 4 sensor wires and the tilt servo cable down
through the mast (pan on channel 4, tilt on channel 5, sensor on P1 / P2 / 3V / GND). Leave the mast and head off their horns until step 10.

### Step 9: Mars look: RTG, antenna and robot arm

![Step 9: decorations](Images/guide/guide_09_decorations.png)

Push the RTG into the cradle at the rear, the high-gain antenna into its deck hole, and screw the
robot arm onto the front wall with 2 × M3 × 10.

### Step 10: Flash, calibrate and fit the horns

![Step 10: finished](Images/guide/guide_10_finished.png)

1. **Flash the program** (section 7) and switch on. It plays 3 rising beeps and shows a sleeping face.
2. Send `C` (or tap **CALIBRATE** in the app, or press **A** on the micro:bit). Every servo goes to its centre.
3. Now push on the horns: each corner wheel **pointing straight ahead**, the mast with the **head
   facing forward**, the head **level**. Turn a horn one spline tooth at a time until it is as close as
   possible, then fix it with the horn screw.
4. **Trim** the last few degrees (section 8), connect the phone (section 9) and drive.

## 7. The micro:bit program (MakeCode)

**Flash the ready-made file (easiest):**

1. Lift the deck (4 screws) and plug the micro:bit into the computer with a micro-USB **data** cable (the
   socket is on the back of the micro:bit, at the top). A drive called **MICROBIT** appears.
2. Drag **`MakeCode/NafsanMars_microbit.hex`** onto it. The yellow LED flashes, and the program starts when it stops.

**Open it in the editor to change it:** go to **https://makecode.microbit.org**, choose
**Import → Import File** and pick the `.hex`. The Bluetooth extension is included. Edit, then
**Download** and drag the new `.hex` onto MICROBIT. The settings are at the top of `robot.ts`.

The project is set to **"No pairing required"**: any phone can connect without a PIN.

**Behaviour**

- **Manual:** hold a direction in the app. The rover drives while you hold and stops when you let go.
  The wheels steer first and the motors start only once the wheels point the right way.
- **Soft start:** the motor speed ramps up and down, which is easier on the gearboxes.
- **Wall stop:** in manual mode it refuses to drive forward into something closer than 15 cm in front of the eyes.
- **Auto explore:** it drives forward while the mast looks around. If something is closer than 30 cm it
  stops, looks left, looks right, and turns towards the clearer side (or backs off if both are blocked).
- **Panorama:** the mast makes a slow look around and comes back to the front.
- **Failsafe:** the app repeats the held button every 200 ms. If the phone disconnects, the rover stops at once.
- **Telemetry:** the app shows the distance the eyes see.
- **Ranges:** steering ±45°, pan ±80°, tilt –30° … +35°. `check_fit.py` tests all of them for collisions.
- **micro:bit display** (through the rear window): sleeping face = waiting, tick = connected,
  target = auto explore, diamond = panorama.
- **micro:bit buttons:** **A** = calibrate, **B** = panorama, **A+B** = auto explore on / off.

**Commands** (text over the Bluetooth UART, ending with a newline).

| Key | Action | Key | Action |
|---|---|---|---|
| F B S | forward, back, stop | G I H J | curves: fwd-left, fwd-right, back-left, back-right |
| L R | turn left / right on the spot | 0–9, q | speed slow … fast, q = maximum |
| P O | mast: look left / right | U u | mast: look up / down |
| N | mast: look straight ahead | K | panorama (look around) |
| V v | horn on / off | C | calibrate: every servo to its centre |
| A M | auto explore / manual | D | stop everything |
| # | app hello: turns on the failsafe and the telemetry | | |

## 8. Calibration (after assembly)

Send `C` (or tap **CALIBRATE**). Every servo goes to its centre. Look at the rover:

- All 4 corner wheels should point straight ahead.
- The head should face forward and be level.

A spline tooth is about 17°, so some will be a few degrees off. Correct them at the top of
`robot.ts`: `STEER_TRIM` (degrees, order FL, FR, RL, RR), `PAN_TRIM` and `TILT_TRIM`. Flash again.

**Directions.** Send `G` (forward + curve left): the **front** wheels must point **left** and the rear
wheels right. If a wheel turns the wrong way, flip its value in `STEER_DIR` from `-1` to `1`. The same
for the mast: `P` must turn the head left (`PAN_DIR`), `U` must look up (`TILT_DIR`).

**Motors.** Send `F`. If one side drives backwards, set `INVERT_LEFT` / `INVERT_RIGHT` to `true`. If one
single wheel turns the wrong way, swap that motor's two wires at its M terminal: all 3 wheels of a side
must turn the same way.

## 9. Phone app

![Phone app](Images/phone_app.png)

The app is one web page, `PhoneApp/NafsanMars_Controller.html`, that talks to the micro:bit over Web Bluetooth.

1. Copy the file to the phone and open it in **Chrome** (Android), or put the `PhoneApp` folder on any
   https site (for example GitHub Pages). On an iPhone or iPad use the free **Bluefy** browser: Safari
   has no Web Bluetooth. Chrome or Edge on a laptop work too.
2. Switch the rover on, tap **CONNECT** and pick **"BBC micro:bit [xxxxx]"**. On Android, allow
   Bluetooth / "Nearby devices" when asked.
3. Chrome menu → **Add to Home screen** makes it open like an app.

The screen has:

- **D-pad:** forward, back, spin left/right and 4 curves. Hold to drive, let go to stop. ■ stops.
- **Speed slider** (1–10) and **MAX SPEED**.
- **Mast camera head:** look left / right / up / down, CENTRE, and PANORAMA.
- **HORN** (hold) and **ALL STOP**.
- **Mode buttons:** MANUAL, AUTO EXPLORE, CALIBRATE.
- **Live readout:** the sonar distance in cm.

## 10. Changing the design

```
cd CAD
pip install manifold3d numpy pillow
python rover_generator.py      # parts + pictures (CAD/build, Images)
python check_fit.py            # must end with "ALL CHECKS PASSED"
python bed_layouts.py          # print beds -> STL/
python design_sheet.py         # 2D design sheet -> Images/
python rover_wiring.py         # wiring diagram -> Images/
python assembly_guide.py       # step-by-step pictures -> Images/guide/
python animate.py              # 3D animation -> Images/mars_rover_animation.mp4 (about 45 minutes, needs ffmpeg)
python build_guide_pdf.py      # this README -> "NAFSAN MARS R1 (microbit) - Build Guide.pdf" (needs Chrome or Edge)
cd ../PhoneApp
python build_app.py            # phone app -> NafsanMars_Controller.html
cd ../../Common
python build_firmware.py "Nafsan MARS R1 (microbit)"   # MakeCode/robot.ts -> .hex (needs Node.js + pxt)
```

**What `check_fit.py` tests (49 checks, all passing, see `CAD/check_fit_report.txt`):**

- **Parts:** every printed part is one solid piece.
- **Assembly:** the 57 parts of the assembled rover (printed parts, motors, servos, electronics, nuts) do not overlap.
- **micro:bit:** its top stays under the deck, its display and buttons look out through the rear window, the AMS1117 regulator stays inside the body.
- **Steering:** each corner turns −45° … +45° without hitting anything, also in the curve and spin poses.
- **Suspension:** every combination of rocker ±12° and bogies ±18°, with the wheels turning, is collision-free.
- **Camera mast:** pan −80° … +80° and tilt −30° … +35° are free.
- **Ground:** all 6 wheels touch flat ground, the body is 88 mm up, and with a 30 mm rock under any wheel all 6 still touch and the suspension stays in its tested range.
- **Differential bar:** it clears the deck over the whole rocker range.

## 11. Troubleshooting

| Problem | Fix |
|---|---|
| No MICROBIT drive | Use a data cable (some are charge-only). Try another USB port. |
| Phone doesn't find the micro:bit | Use Chrome on Android or Bluefy on iPhone. Switch the phone's Bluetooth and location on. Close any other app connected to it. |
| The micro:bit resets when the rover starts, servos twitch | The buck must give 5 V at 5 A, with the capacitor. Charge the cells. Lower the speed. |
| Nothing moves at all | Check the buck gives 5 V at the PCA9685's V+ terminal, P19 / P20 go to SCL / SDA, and the DRV8833s get the 7.4 V. |
| Motors hum but the rover does not move | Speed too low for the load: use speed 6–9 or MAX. Check the motor wires in M1–M4. |
| Drives in a curve when it should go straight | Check the steering trims (section 8). One motor of a side may be wired backwards. |
| The rover stops by itself when driving forward | The wall stop: something is closer than 15 cm in front of the eyes (or the mast is looking at the deck: centre it with `N`). |
| The distance always shows "--" | HC-SR04P: VCC on 3V, TRIG on P1, ECHO on P2. The 5 V HC-SR04 does not work at 3.3 V. |
| The body leans or the suspension is stiff | The pivot nuts are too tight. Loosen them until the rockers and bogies swing by their own weight. |
| Slows down after a while | The cells are getting empty. Recharge when it gets slow. |

## Licence

© 2026 NAFSAN ROBOTICS. Everything here (3D designs, pictures, video, this guide and all the code) is
licensed **CC BY-NC-SA 4.0: non-commercial use only**. You may build, change and share it for personal,
school and club use if you credit NAFSAN ROBOTICS and share your changes the same way. Selling parts, kits,
robots or files, or using the code or designs commercially, needs written permission. See [LICENSE](LICENSE).

"NASA", "Curiosity" and "Perseverance" are named only to describe the style of the design. This is an
independent hobby project and is not affiliated with or endorsed by NASA.

BBC micro:bit is a trademark of the Micro:bit Educational Foundation. NAFSAN ROBOTICS is not connected with or endorsed by the Foundation. LEGO® is a trademark of the LEGO Group, which does not sponsor or endorse this project.
