// ============================================================================
//  NAFSAN micro:bit robots - shared core (same in every robot)
//  * Generic PCA9685 16-channel servo board (the common blue "16-channel 12-bit PWM / servo
//    driver"), I2C address 0x40 (no address jumpers bridged), wired to the micro:bit's I2C:
//    SDA -> P20, SCL -> P19, VCC -> 3V3, GND -> G (all on the breakout's I2C header)
//      servo S1..S8  -> PCA9685 channel 0..7       (50 Hz, pulse in microseconds)
//      servo S9      -> channel 8                  (only the Dog uses it: neck)
//      motor M1..M4  -> channel pairs (14,15) (12,13) (10,11) (8,9) -> IN1 / IN2 of the
//                       DRV8833 motor-driver modules (2 motors per module)
//  * Bluetooth LE UART: the phone app sends text commands ending in a newline
//  * HC-SR04P ultrasonic sensor (3.3 V version) on P1 (TRIG) / P2 (ECHO)
//  No extensions needed except "bluetooth" (already in pxt.json).
// ============================================================================

namespace drv {
    const ADDR = 0x40
    // IN1 / IN2 channels of M1..M4
    const M_IN1 = [14, 12, 10, 8]
    const M_IN2 = [15, 13, 11, 9]
    // The DRV8833 gives the motors the full battery voltage (7.4 V); TT motors are 3-6 V motors,
    // so full speed (255) is limited to this share of the time.
    export let MOTOR_MAX_PCT = 75
    let ready = false

    function w8(reg: number, v: number) {
        const b = pins.createBuffer(2)
        b[0] = reg
        b[1] = v
        pins.i2cWriteBuffer(ADDR, b)
    }

    function r8(reg: number): number {
        pins.i2cWriteNumber(ADDR, reg, NumberFormat.UInt8BE, true)
        return pins.i2cReadNumber(ADDR, NumberFormat.UInt8BE)
    }

    /** Wake the PCA9685, 50 Hz, auto-increment on, every output off. */
    export function init() {
        w8(0x00, 0x00)
        const old = r8(0x00)
        w8(0x00, (old & 0x7F) | 0x10)          // sleep
        w8(0xFE, 121)                          // prescale: 25 MHz / 4096 / 50 Hz - 1
        w8(0x00, old)
        control.waitMicros(5000)
        w8(0x00, old | 0xA1)                   // restart + auto-increment + all-call
        w8(0x01, 0x04)                         // outputs push-pull (totem pole)
        ready = true
    }

    /** One PWM channel: on at 0, off at `off` (0..4095; 4095 = fully on). */
    export function pwm(ch: number, off: number) {
        if (!ready) init()
        off = Math.max(0, Math.min(4095, Math.round(off)))
        const b = pins.createBuffer(5)
        b[0] = 0x06 + 4 * ch
        if (off >= 4095) {                     // full on: bit 12 of ON_H
            b[1] = 0
            b[2] = 0x10
            b[3] = 0
            b[4] = 0
        } else {
            b[1] = 0
            b[2] = 0
            b[3] = off & 0xFF
            b[4] = (off >> 8) & 0x0F
        }
        pins.i2cWriteBuffer(ADDR, b)
    }

    /** Servo S1..S9, pulse in microseconds (0 = signal off, the servo goes limp). */
    export function servoUs(s: number, us: number) {
        pwm(s - 1, us <= 0 ? 0 : us * 4096 / 20000)
    }

    /** Servos S1..S8 in one I2C write. us[0] = S1 ... us[7] = S8 (shorter arrays: the rest off). */
    export function servosUs(us: number[]) {
        if (!ready) init()
        const b = pins.createBuffer(33)
        b[0] = 0x06                            // channel 0 = S1 first
        for (let ch = 0; ch < 8; ch++) {
            const v = ch < us.length && us[ch] > 0 ? Math.round(us[ch] * 4096 / 20000) : 0
            const i = 1 + 4 * ch
            b[i] = 0
            b[i + 1] = 0
            b[i + 2] = v & 0xFF
            b[i + 3] = (v >> 8) & 0x0F
        }
        pins.i2cWriteBuffer(ADDR, b)
    }

    /** Servo angle 0..180 deg -> pulse 544..2400 us (the same scale as the Arduino Servo library,
     *  so every angle tested in the CAD fit checks means the same thing here). */
    export function angleUs(deg: number): number {
        deg = Math.max(0, Math.min(180, deg))
        return 544 + deg * 1856 / 180
    }

    /** DC motor M1..M4, speed -255..255 (+ = "forward" as wired: motor red wire on OUT1 / OUT3). */
    export function motor(m: number, speed: number) {
        if (m < 1 || m > 4) return
        speed = Math.max(-255, Math.min(255, speed))
        const v = Math.abs(speed) * 4095 * MOTOR_MAX_PCT / (255 * 100)
        if (speed >= 0) {
            pwm(M_IN2[m - 1], 0)
            pwm(M_IN1[m - 1], v)
        } else {
            pwm(M_IN1[m - 1], 0)
            pwm(M_IN2[m - 1], v)
        }
    }

    export function motorsOff() {
        for (let m = 1; m <= 4; m++) motor(m, 0)
    }
}

namespace sonar {
    let trig = DigitalPin.P1
    let echo = DigitalPin.P2

    export function setPins(t: DigitalPin, e: DigitalPin) {
        trig = t
        echo = e
    }

    /** Distance in cm (400 = nothing in range). */
    export function cm(): number {
        pins.setPull(echo, PinPullMode.PullDown)
        pins.digitalWritePin(trig, 0)
        control.waitMicros(2)
        pins.digitalWritePin(trig, 1)
        control.waitMicros(10)
        pins.digitalWritePin(trig, 0)
        const us = pins.pulseIn(echo, PulseValue.High, 23000)
        if (us <= 0) return 400
        return Math.min(400, Math.idiv(us, 58))
    }
}

namespace link {
    export let connected = false
    export let lastCmd = 0
    let handler: (c: string) => void = null

    /** Start the Bluetooth UART; every character received is passed to `h`. */
    export function start(h: (c: string) => void) {
        handler = h
        bluetooth.startUartService()
        bluetooth.onBluetoothConnected(function () {
            connected = true
            lastCmd = control.millis()
        })
        bluetooth.onBluetoothDisconnected(function () {
            connected = false
            if (handler) handler("D")          // link lost: stop everything
        })
        bluetooth.onUartDataReceived(serial.delimiters(Delimiters.NewLine), function () {
            const s = bluetooth.uartReadUntil(serial.delimiters(Delimiters.NewLine))
            lastCmd = control.millis()
            for (let i = 0; i < s.length; i++) {
                const c = s.charAt(i)
                if (c != "\r" && c != " " && handler) handler(c)
            }
        })
    }

    export function send(s: string) {
        if (connected) bluetooth.uartWriteString(s + "\n")
    }
}

function clamp(v: number, lo: number, hi: number): number {
    return v < lo ? lo : (v > hi ? hi : v)
}

/** 0..1 eased (cosine) */
function smooth(s: number): number {
    return 0.5 - 0.5 * Math.cos(Math.PI * s)
}

/** Short tone on the micro:bit V2 speaker, without stopping the program. */
function beep(ms: number, hz: number) {
    control.inBackground(function () {
        music.playTone(hz, ms)
    })
}

// ============================================================================
//  NAFSAN MARS R1 - micro:bit edition: 6-wheel rocker-bogie Mars rover, Bluetooth LE
// ============================================================================
//  Hardware : BBC micro:bit V2 on a micro:bit breakout board + a PCA9685 16-channel servo board
//             6 TT gear motors on the 4 motor outputs (2 x DRV8833 module):
//               M1 = left front + left middle (in parallel)    M3 = left rear
//               M2 = right front + right middle (in parallel)  M4 = right rear
//             4 x MG90S steering servos: S1 FL  S2 FR  S3 RL  S4 RR
//             2 x SG90 on the camera mast: S5 PAN (turns the head)  S6 TILT (looks up / down)
//             HC-SR04P "eyes" in the mast head: TRIG -> P1, ECHO -> P2 (3V / GND from the breakout)
//             the micro:bit's own speaker = beeps and horn
//             2 x 18650 -> switch -> breakout power (micro:bit), 5 V 5 A buck -> PCA9685 V+ (servos)
//             and battery -> DRV8833 VM (motors)
//  Phone app: PhoneApp/NafsanMars_Controller.html (Web Bluetooth), or any
//             Bluetooth UART app that sends the characters below + newline.
//
//  Commands:  F forward      B back        S stop
//             G forward + curve left       I forward + curve right
//             H back + curve left          J back + curve right
//             L turn left on the spot      R turn right on the spot
//             0..9 speed (slow..fast)      q fastest
//             P / O  mast: look left / right     U / u  mast: look up / down
//             N      mast: look straight ahead   K      look around (panorama)
//             C  calibrate: every servo to its centre (fit the horns in this pose)
//             V / v  horn on / off
//             A  auto explore (drives on its own, scans with the mast, avoids obstacles)
//             M  manual mode                     D  stop everything
//             #  app hello: turns on the connection-lost failsafe and the
//                distance telemetry "Eyes <cm> cm"
//  micro:bit buttons:  A = calibrate   B = panorama   A+B = auto explore on / off
// ============================================================================

// ---------------- calibration ----------------
// Fine trim in degrees, after the horns are fitted in calibrate pose 'C' (see the guide).
const STEER_TRIM = [0, 0, 0, 0]          // FL, FR, RL, RR
const PAN_TRIM = 0
const TILT_TRIM = 0
// If a wheel steers the wrong way when you send G (front wheels must point LEFT),
// flip its -1 to 1. Same for the mast: P must turn the head LEFT, U must look UP.
const STEER_DIR = [-1, -1, -1, -1]
const PAN_DIR = 1
const TILT_DIR = -1
// If a side drives backwards when you send F, flip it here (no rewiring needed).
const INVERT_LEFT = false
const INVERT_RIGHT = false

// ---------------- geometry (matches the 3D model) ----------------
const WHEEL_X = 95.0      // corner wheels are 95 mm in front of / behind the middle wheels
const HALF_TRACK = 100.0  // wheel centre plane -> middle of the rover
const CURVE_R = 420.0     // turning radius of G / I / H / J (mm, to the rover's centre)
const STEER_MAX = 45.0    // tested collision-free range (CAD/check_fit.py)
const PAN_MIN = -80, PAN_MAX = 80, TILT_MIN = -30, TILT_MAX = 35

// ---------------- tuning ----------------
const TICK_MS = 20        // 50 Hz control loop
const STEER_RATE = 5.0    // fastest steering movement, degrees per tick
const MAST_RATE = 3.0     // mast, degrees per tick (smooth camera moves)
const RAMP = 18           // motor speed change per tick (soft start: easy on the gearboxes)
const FAILSAFE_MS = 700
const STOP_CM = 15        // manual mode: refuses to drive forward into walls
const AVOID_CM = 30       // auto mode: obstacle closer than this -> stop and scan

// ---------------- state ----------------
const MANUAL = 0, EXPLORE = 1, PANORAMA = 2
let steerCur = [0, 0, 0, 0]
let steerTgt = [0, 0, 0, 0]
let panCur = 0, panTgt = 0, tiltCur = 0, tiltTgt = 0
let pwmCur = [0, 0]       // left, right (-255..255)
let pwmTgt = [0, 0]
let speedPwm = 190
let driveCmd = "S"
let smartApp = false
let hornOn = false
let distanceCm = 400
let mode = MANUAL
let astep = 0
let auntil = 0
let scanLeft = 0, scanRight = 0
let lastTelemetry = 0

// ---------------- helpers ----------------
function approach(cur: number, tgt: number, rate: number): number {
    return cur + clamp(tgt - cur, -rate, rate)
}

function degrees(rad: number): number {
    return rad * 180 / Math.PI
}

function writeServos() {
    const us: number[] = []
    for (let i = 0; i < 4; i++) us.push(drv.angleUs(90 + STEER_DIR[i] * steerCur[i] + STEER_TRIM[i]))
    us.push(drv.angleUs(90 + PAN_DIR * panCur + PAN_TRIM))
    us.push(drv.angleUs(90 + TILT_DIR * tiltCur + TILT_TRIM))
    us.push(0)
    us.push(0)
    drv.servosUs(us)
}

function motorsOut(left: number, right: number) {
    if (INVERT_LEFT) left = -left
    if (INVERT_RIGHT) right = -right
    drv.motor(1, left)
    drv.motor(3, left)
    drv.motor(2, right)
    drv.motor(4, right)
}

function steerReady(): boolean {
    for (let i = 0; i < 4; i++)
        if (Math.abs(steerCur[i] - steerTgt[i]) > 2.0) return false
    return true
}

// Point the 4 corner wheels for a curve around a centre on the left (r > 0) or right (r < 0)
// of the rover, r = 0 means straight. Sets the motor speeds of the two sides to match.
function setCurve(r: number, dir: number) {       // dir: 1 forward, -1 back
    const X = [WHEEL_X, WHEEL_X, -WHEEL_X, -WHEEL_X]
    const Y = [HALF_TRACK, -HALF_TRACK, HALF_TRACK, -HALF_TRACK]
    let kL = 1, kR = 1
    for (let i = 0; i < 4; i++) {
        let a = 0
        if (r != 0) a = degrees(Math.atan(X[i] / (r - Y[i])))
        steerTgt[i] = clamp(a, -STEER_MAX, STEER_MAX)
    }
    if (r != 0) {                                  // outer side runs faster than the inner side
        const rl = Math.abs(r - HALF_TRACK), rr = Math.abs(r + HALF_TRACK)
        const rm = Math.max(rl, rr)
        kL = rl / rm
        kR = rr / rm
    }
    pwmTgt[0] = dir * speedPwm * kL
    pwmTgt[1] = dir * speedPwm * kR
}

function setSpin(dir: number) {                   // dir: 1 = turn left (anticlockwise seen from above)
    const a = degrees(Math.atan(WHEEL_X / HALF_TRACK))   // 43.5 deg: wheels on a circle
    steerTgt[0] = -a
    steerTgt[1] = a
    steerTgt[2] = a
    steerTgt[3] = -a
    const s = speedPwm * 0.85
    pwmTgt[0] = -dir * s
    pwmTgt[1] = dir * s
}

function stopMotors() {
    pwmTgt[0] = 0
    pwmTgt[1] = 0
}

function driveCommand(c: string) {
    driveCmd = c
    if (c == "F") setCurve(0, 1)
    else if (c == "B") setCurve(0, -1)
    else if (c == "G") setCurve(CURVE_R, 1)
    else if (c == "I") setCurve(-CURVE_R, 1)
    else if (c == "H") setCurve(CURVE_R, -1)
    else if (c == "J") setCurve(-CURVE_R, -1)
    else if (c == "L") setSpin(1)
    else if (c == "R") setSpin(-1)
    else {
        driveCmd = "S"
        stopMotors()
    }
}

function hornOff() {
    hornOn = false
    music.stopAllSounds()
}

function setMode(m: number) {
    mode = m
    astep = 0
    auntil = 0
    driveCommand("S")
    panTgt = 0
    tiltTgt = 0
    if (m != MANUAL) beep(80, 1800)
    showFace()
}

// ---------------- commands ----------------
function handle(c: string) {
    const k = "0123456789".indexOf(c)
    if (k >= 0) {
        speedPwm = 110 + Math.idiv(k * 135, 9)
        if (mode == MANUAL) driveCommand(driveCmd)
        return
    }
    if (c == "q") {
        speedPwm = 255
        if (mode == MANUAL) driveCommand(driveCmd)
    } else if (c == "P") panTgt = clamp(panTgt + 15, PAN_MIN, PAN_MAX)
    else if (c == "O") panTgt = clamp(panTgt - 15, PAN_MIN, PAN_MAX)
    else if (c == "U") tiltTgt = clamp(tiltTgt + 10, TILT_MIN, TILT_MAX)
    else if (c == "u") tiltTgt = clamp(tiltTgt - 10, TILT_MIN, TILT_MAX)
    else if (c == "N") {
        panTgt = 0
        tiltTgt = 0
    } else if (c == "K") setMode(PANORAMA)
    else if (c == "C") {
        setMode(MANUAL)
        for (let i = 0; i < 4; i++) {
            steerTgt[i] = 0
            steerCur[i] = 0
        }
        panTgt = 0
        panCur = 0
        tiltTgt = 0
        tiltCur = 0
        writeServos()
        beep(120, 2400)
    } else if (c == "V") {
        if (!hornOn) music.ringTone(880)
        hornOn = true
    } else if (c == "v") hornOff()
    else if (c == "A") setMode(EXPLORE)
    else if (c == "M") setMode(MANUAL)
    else if (c == "D") {
        setMode(MANUAL)
        hornOff()
    } else if (c == "#") {
        smartApp = true
        beep(60, 2600)
    } else if ("FBSGIHJLR".indexOf(c) >= 0) {
        if (mode != MANUAL) setMode(MANUAL)
        driveCommand(c)
    }
}

// ---------------- auto explore ----------------
// 0 cruise forward, mast sweeping   1 stopped, look left   2 look right   3 decide
// 4 turning on the spot             5 backing off
function explore(now: number) {
    if (astep == 0) {
        if (driveCmd != "F") driveCommand("F")
        panTgt = 20.0 * Math.sin(now / 900.0)         // look around while driving
        tiltTgt = -8
        if (distanceCm < AVOID_CM) {
            driveCommand("S")
            beep(90, 1500)
            panTgt = 60
            tiltTgt = 0
            astep = 1
            auntil = now + 700
        }
    } else if (astep == 1) {
        if (now > auntil) {
            scanLeft = distanceCm
            panTgt = -60
            astep = 2
            auntil = now + 1100
        }
    } else if (astep == 2) {
        if (now > auntil) {
            scanRight = distanceCm
            panTgt = 0
            astep = 3
        }
    } else if (astep == 3) {
        if (scanLeft < AVOID_CM && scanRight < AVOID_CM) {
            driveCommand("B")
            astep = 5
            auntil = now + 1200
        } else {
            driveCommand(scanLeft >= scanRight ? "L" : "R")
            astep = 4
            auntil = now + 1500
        }
    } else if (astep == 4) {
        if (now > auntil) {
            driveCommand("S")
            astep = 0
        }
    } else if (astep == 5) {
        if (now > auntil) {
            driveCommand("L")
            astep = 4
            auntil = now + 1500
        }
    }
}

// a slow look around, like the real rover taking a panorama
const PANO_P = [70, 70, 35, 0, -35, -70, -70, 0]
const PANO_T = [10, -15, -15, 15, -15, -15, 10, 0]

function panorama(now: number) {
    if (now > auntil) {
        if (astep >= PANO_P.length) {
            setMode(MANUAL)
            return
        }
        panTgt = PANO_P[astep]
        tiltTgt = PANO_T[astep]
        astep++
        auntil = now + 900
    }
}

// ---------------- micro:bit display (seen through the rear window) ----------------
function showFace() {
    if (mode == EXPLORE) basic.showIcon(IconNames.Target)
    else if (mode == PANORAMA) basic.showIcon(IconNames.Diamond)
    else if (link.connected) basic.showIcon(IconNames.Yes)
    else basic.showIcon(IconNames.Asleep)
}

input.onButtonPressed(Button.A, function () { handle("C") })
input.onButtonPressed(Button.B, function () { handle("K") })
input.onButtonPressed(Button.AB, function () { handle(mode == EXPLORE ? "M" : "A") })

// ---------------- start ----------------
sonar.setPins(DigitalPin.P1, DigitalPin.P2)
drv.init()
motorsOut(0, 0)
writeServos()
link.start(handle)
showFace()
beep(80, 1200)
basic.pause(110)
beep(80, 1800)
basic.pause(110)
beep(120, 2600)

// the sonar looks where the mast looks; telemetry and the face, about 15 x per second
control.inBackground(function () {
    let wasConnected = false
    while (true) {
        distanceCm = sonar.cm()
        const now = control.millis()
        if (smartApp && now - lastTelemetry > 400) {
            lastTelemetry = now
            link.send("Eyes " + (distanceCm >= 400 ? "--" : "" + distanceCm) + " cm")
        }
        if (link.connected != wasConnected) {
            wasConnected = link.connected
            if (!wasConnected) smartApp = false
            showFace()
        }
        basic.pause(60)
    }
})

// 50 Hz control loop
let lastTick = control.millis()
basic.forever(function () {
    const now = control.millis()
    const dt = now - lastTick
    if (dt < TICK_MS) {
        basic.pause(TICK_MS - dt)
        return
    }
    lastTick = now
    // connection-lost failsafe (the app repeats a held button every 200 ms)
    if (smartApp && mode == MANUAL && driveCmd != "S" && now - link.lastCmd > FAILSAFE_MS) driveCommand("S")

    if (mode == EXPLORE) explore(now)
    else if (mode == PANORAMA) panorama(now)

    // safety: do not drive forward into something right in front of the eyes
    const fwd = driveCmd == "F" || driveCmd == "G" || driveCmd == "I"
    if (mode == MANUAL && fwd && Math.abs(panCur) < 25 && distanceCm < STOP_CM) {
        driveCommand("S")
        beep(150, 1000)
    }

    // smooth servo moves
    for (let i = 0; i < 4; i++) steerCur[i] = approach(steerCur[i], steerTgt[i], STEER_RATE)
    panCur = approach(panCur, panTgt, MAST_RATE)
    tiltCur = approach(tiltCur, tiltTgt, MAST_RATE)
    writeServos()

    // motors only run once the wheels point the right way (important when going into a spin)
    const ready = steerReady()
    for (let s = 0; s < 2; s++) {
        const tgt = ready ? pwmTgt[s] : 0
        pwmCur[s] += clamp(tgt - pwmCur[s], -RAMP, RAMP)
    }
    motorsOut(pwmCur[0], pwmCur[1])
})
