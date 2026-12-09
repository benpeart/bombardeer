/*
    Bombardeer Autonomous Wildlife Deterrent Turret Controller
    ----------------------------------------------------------
    - Native Milliradian (mrad) Motion Protocol:
        * P <pan_mrad> <tilt_mrad> : Atomic absolute waypoint target (mrad)
        * V <pan_s> <tilt_s>       : Dynamic continuous velocity trim (mrad/s)
        * X                        : Emergency instant halt (motion + firing)
        * H                        : Zero current mechanical coordinates (waits for stop)
        * T <0|1>                  : Autonomous solenoid trigger enable/disable
        * S <p> <t> <f> <m>        : 20 Hz deterministic telemetry stream
    - FastAccelStepper hardware-timed trapezoidal acceleration profiles.
    - TMC2209 silent stepping with dynamic torque transition.
    - Automated solenoid trigger pulse state machine.
    - Xbox Series X Bluetooth controller manual override with auto-timeout.
    - Non-blocking zero-allocation serial streaming parser with framing watchdog.
    - Failsafe serial timeout watchdog against host disconnect or reboot.
*/

#include <Arduino.h>
#include <TMCStepper.h>
#include <FastAccelStepper.h>
#include <XboxSeriesXControllerESP32_asukiaaa.hpp>
#include <errno.h>
#include <inttypes.h>
#include "debug.h"
#include <esp_system.h>
#include <Update.h>
#include "soc/rtc_cntl_reg.h"

// ============================================================================
// ESP32 Pin Assignments
// ============================================================================

// Driver 1: Pan Axis
#define PAN_USTEP_PIN1 4
#define PAN_USTEP_PIN2 27
#define PAN_STEP_PIN 26
#define PAN_DIR_PIN 25

// Driver 2: Tilt Axis
#define TILT_USTEP_PIN1 18
#define TILT_USTEP_PIN2 5
#define TILT_STEP_PIN 33
#define TILT_DIR_PIN 32

#define SHARED_ENABLE_PIN 19

// TMC2209 Single-Wire UART Pins (Shared UART2)
#define TMC_RX_PIN 16 // ESP32 RX2 connected to TMC2209 TX/RX pins
#define TMC_TX_PIN 17 // ESP32 TX2 connected through 1k ohm resistor
#define SERIAL_PORT Serial2
#define R_SENSE 0.11f // Standard sense resistor value for stepsticks

// Driver Addresses on the shared UART bus
#define PAN_DRIVER_ADDR 0b00  // MS1=GND, MS2=GND
#define TILT_DRIVER_ADDR 0b01 // MS1=VCC, MS2=GND

// Actuators
#define PIN_SOLENOID 13

// ============================================================================
// Milliradian Kinematic Conversion Constants
// ============================================================================
// Standard 1.8 deg NEMA 17 motor: 200 full steps/rev * 16 usteps = 3200 steps/rev
constexpr double STEPPER_FULL_STEPS = 200.0;
constexpr uint16_t STEPPER_MICROSTEPS = 16;
constexpr double STEPS_PER_MOTOR_REV = STEPPER_FULL_STEPS * STEPPER_MICROSTEPS; // 3200.0 steps/rev

// Pan Axis: copied from pan_timing_gears.scad
constexpr double PAN_RING_TEETH = 246.0;  // ring_teeth
constexpr double PAN_PINION_TEETH = 37.0; // pinion_teeth

// Tilt Axis: copied from tilt_gears.scad
constexpr double TILT_GEAR_TEETH = 50.0; // teeth
constexpr double TILT_WORM_STARTS = 1.0; // starts

// Mathematical constants
constexpr double K_PI = 3.14159265358979323846;
constexpr double MRAD_PER_REV = 2000.0 * K_PI; // ~6283.1853 mrad

// Compile-time ratio calculations
constexpr double PAN_GEAR_RATIO = PAN_RING_TEETH / PAN_PINION_TEETH;
constexpr double PAN_STEPS_PER_REV = STEPS_PER_MOTOR_REV * PAN_GEAR_RATIO;
constexpr double PAN_STEPS_PER_MRAD = PAN_STEPS_PER_REV / MRAD_PER_REV;
constexpr double PAN_MRAD_PER_STEP = MRAD_PER_REV / PAN_STEPS_PER_REV;

constexpr double TILT_GEAR_RATIO = TILT_GEAR_TEETH / TILT_WORM_STARTS;
constexpr double TILT_STEPS_PER_REV = STEPS_PER_MOTOR_REV * TILT_GEAR_RATIO;
constexpr double TILT_STEPS_PER_MRAD = TILT_STEPS_PER_REV / MRAD_PER_REV;
constexpr double TILT_MRAD_PER_STEP = MRAD_PER_REV / TILT_STEPS_PER_REV;

inline int32_t panMradToSteps(int32_t mrad)
{
    double steps = mrad * PAN_STEPS_PER_MRAD;
    return static_cast<int32_t>((steps >= 0.0) ? (steps + 0.5) : (steps - 0.5));
}

inline int32_t panStepsToMrad(int32_t steps)
{
    double mrad = steps * PAN_MRAD_PER_STEP;
    return static_cast<int32_t>((mrad >= 0.0) ? (mrad + 0.5) : (mrad - 0.5));
}

inline int32_t tiltMradToSteps(int32_t mrad)
{
    double steps = mrad * TILT_STEPS_PER_MRAD;
    return static_cast<int32_t>((steps >= 0.0) ? (steps + 0.5) : (steps - 0.5));
}

inline int32_t tiltStepsToMrad(int32_t steps)
{
    double mrad = steps * TILT_MRAD_PER_STEP;
    return static_cast<int32_t>((mrad >= 0.0) ? (mrad + 0.5) : (mrad - 0.5));
}

// ============================================================================
// Physical Travel Boundaries (FastAccelStepper int32_t Steps)
// ============================================================================
// Pan: +-180.0 deg (+-0.5 revs = 360 deg total continuous sweep)
constexpr double PAN_MAX_DEGREES = 180.0;
constexpr int32_t PAN_MAX_STEPS = static_cast<int32_t>((PAN_STEPS_PER_REV * (PAN_MAX_DEGREES / 360.0)) + 0.5);
constexpr int32_t PAN_MIN_STEPS = -PAN_MAX_STEPS;

// Tilt: +-22.5 deg (+-1/16 revs = 45 deg total vertical envelope)
constexpr double TILT_MAX_DEGREES = 22.5;
constexpr int32_t TILT_MAX_STEPS = static_cast<int32_t>((TILT_STEPS_PER_REV * (TILT_MAX_DEGREES / 360.0)) + 0.5);
constexpr int32_t TILT_MIN_STEPS = -TILT_MAX_STEPS;

/*
    Timing for Heschen HS-1564B / HS-4564B Solenoid (Arduino millis() native unsigned long)
    * SOLENOID_PULSE_LENGTH = 40-60 ms
    * SOLENOID_COOLDOWN_LENGTH = 190 ms
    * Total cycle = 250 ms (4.0 BPS)
*/
constexpr unsigned long SOLENOID_PULSE_LENGTH = 60;
constexpr unsigned long SOLENOID_COOLDOWN_LENGTH = 190;
constexpr unsigned long MAX_AUTONOMOUS_FIRE_DURATION_MS = 2000;

// Host Serial Link Watchdog Timeout (500ms without serial data -> halt autonomous motion)
constexpr unsigned long SERIAL_WATCHDOG_TIMEOUT_MS = 500;

// Bounded wait timeout for 'H' homing deceleration
constexpr unsigned long HOME_STOP_TIMEOUT_MS = 1500;

// Xbox Controller Deadzone and Trigger Thresholds
constexpr float DEADZONE_RADIUS = 0.30f;
constexpr float TRIGGER_THRESHOLD = 0.15f;
constexpr unsigned long MANUAL_OVERRIDE_TIMEOUT_MS = 400;

// Bind to any Xbox controller
XboxSeriesXControllerESP32_asukiaaa::Core xboxController;

// ============================================================================
// Stepper & TMC2209 Configuration Constants
// ============================================================================

constexpr uint16_t PAN_RUN_MA = 1400;         // ~rated RMS for 2.0A peak 17HS19-2004S1
constexpr float PAN_HOLD_MULT = 0.25f;        // hold multiplier against outdoor wind
constexpr bool PAN_FORCE_SPREADCYCLE = false; // Keep quiet StealthChop for slow deer tracking

constexpr uint16_t TILT_RUN_MA = 1100;
constexpr float TILT_HOLD_MULT = 0.15f; // Self-locking 50:1 worm gear needs minimal hold
constexpr bool TILT_FORCE_SPREADCYCLE = false;

constexpr int32_t PAN_STEPPER_ACCELERATION = 6000;  // ~1,772 mrad/s^2 (>50% less inertial torque for cold-weather margin)
constexpr uint32_t PAN_STEPPER_MAXSPEEDHZ = 3400;   // ~1,004 mrad/s (~64 RPM); safely above 850 mrad/s tracking cap
constexpr uint32_t PAN_STEPPER_MINSPEEDHZ = 15;

constexpr int32_t TILT_STEPPER_ACCELERATION = 50000; // Benchmarked production acceleration (~72% limit)
constexpr uint32_t TILT_STEPPER_MAXSPEEDHZ = 14800;  // Benchmarked production max speed (80% limit)
constexpr uint32_t TILT_STEPPER_MINSPEEDHZ = 15;

constexpr uint32_t STEPPER_HYSTERESISHZ = 300;
constexpr uint32_t VELOCITY_SPEED_HYSTERESIS_HZ = 40;
constexpr float STEPPER_EXPONENT = 2.0f; // 1.0f = linear, 2.0f = quadratic, 3.0f = cubic

// TMCStepper Driver Configuration Objects
TMC2209Stepper panTMC(&SERIAL_PORT, R_SENSE, PAN_DRIVER_ADDR);
TMC2209Stepper tiltTMC(&SERIAL_PORT, R_SENSE, TILT_DRIVER_ADDR);

// FastAccelStepper Engine & Motor Handles
FastAccelStepperEngine engine = FastAccelStepperEngine();
FastAccelStepper *panStepper = NULL;
FastAccelStepper *tiltStepper = NULL;

static bool autoFireRequested = false;
static unsigned long autoFireStartTime = 0;
static bool manualOverrideActive = false;
static unsigned long lastSerialRxTime = 0;

// Control Modes
enum MotionMode
{
    MODE_VELOCITY,
    MODE_POSITION
};
static MotionMode currentMotionMode = MODE_VELOCITY;

// Autonomous Target Speeds (mrad/s)
static int32_t commandedPanSpeed = 0;
static int32_t commandedTiltSpeed = 0;

// Active Applied Stepper States (Hz, matching FastAccelStepper::setSpeedInHz)
static uint32_t appliedPanSpeed = 0;
static uint32_t appliedTiltSpeed = 0;
static int8_t activePanDir = 0; // -1 = backward, 0 = stopped, 1 = forward
static int8_t activeTiltDir = 0;

// ============================================================================
// TMC2209 Driver Configuration
// ============================================================================

/*
 * Configure TMC2209 Driver Parameters deterministically over UART with read-back validation
 */
bool initTMC2209(TMC2209Stepper &driver, const char *axisName, uint16_t current_mA, float hold_multiplier = 0.25f, bool forceSpreadCycle = false)
{
    driver.begin();

    // 1. Verify basic UART Communication
    uint8_t result = driver.test_connection();
    if (result != 0)
    {
        DB_PRINTF("[TMC2209] ERROR: %s axis connection failed! Code: %u (Check wiring/addressing)\n", axisName, result);
        return false;
    }

    // 2. Clear fault flags & configure operating mode
    driver.toff(0);                // Disable driver output during register configuration
    driver.pdn_disable(true);      // Use PDN pin exclusively for UART communication
    driver.I_scale_analog(false);  // Use internal VREF so trimpot cannot scale down UART current
    driver.mstep_reg_select(true); // Microsteps configured via UART registers, not hardware pins

    // 3. Set RMS active current and reduced holding current to prevent standstill overheating
    driver.rms_current(current_mA, hold_multiplier);

    // 4. Microstepping & Internal Interpolation
    driver.microsteps(STEPPER_MICROSTEPS); // 1/16 Microstepping from FastAccelStepper
    driver.intpol(true);                   // Interpolate to 1/256 internally for smooth motion

    // 5. Standstill & Powerdown Timing (drops to hold current ~2.8s after motion stops)
    driver.iholddelay(4);   // Smooth ramp-down rate to hold current (~87 ms per step)
    driver.TPOWERDOWN(128); // Delay before current reduction begins (~2.8 s at 12 MHz)
    driver.freewheel(0);    // Normal energized coil holding during standstill

    // 6. Chopper Configuration
    driver.blank_time(24); // Comparator blank time

    if (forceSpreadCycle)
    {
        // Pure SpreadCycle (Higher torque across all speeds, but hums at standstill)
        driver.en_spreadCycle(true);
        driver.pwm_autoscale(false);
        DB_PRINTF("[TMC2209] %s Configured: %u mA RMS, Pure SpreadCycle\n", axisName, current_mA);
    }
    else
    {
        // Hybrid Mode: Silent StealthChop at standstill and low speed,
        // automatically transitions to SpreadCycle at high speed to avoid step loss.
        driver.en_spreadCycle(false); // Enable StealthChop for dead-silent standstill
        driver.pwm_autoscale(true);   // Automatically scale StealthChop voltage
        driver.pwm_autograd(true);    // Automatically tune PWM gradient

        // Threshold where driver switches from StealthChop to SpreadCycle:
        // 1200 -> ~625 Hz (~185 mrad/s on pan, ~25 mrad/s on tilt): standstill & slow tracking stay silent,
        // while fast slews enter high-torque SpreadCycle well before motor torque drops off.
        driver.TPWMTHRS(1200);
        DB_PRINTF("[TMC2209] %s Configured: %u mA RMS, StealthChop Standstill + Hybrid Switch\n", axisName, current_mA);
    }

    // 7. Enable chopper
    driver.toff(4);

    // 8. Read-back register validation to ensure UART writes were latched
    uint16_t readMicrosteps = driver.microsteps();
    uint16_t readRunCurrent = driver.cs2rms(driver.irun());
    uint16_t readHoldCurrent = driver.cs2rms(driver.ihold());
    bool regSelectActive = driver.mstep_reg_select();
    bool internalVref = !driver.I_scale_analog();

    if (!regSelectActive || !internalVref || readMicrosteps != STEPPER_MICROSTEPS)
    {
        DB_PRINTF("[TMC2209] ERROR: %s register read-back failed! (Microsteps: %u, RegSelect: %d, IntVref: %d)\n",
                  axisName, readMicrosteps, regSelectActive ? 1 : 0, internalVref ? 1 : 0);
        return false;
    }

    DB_PRINTF("[TMC2209] %s OK: %u mA Run, %u mA Hold, %u Microsteps, SpreadCycle: %d\n",
              axisName, readRunCurrent, readHoldCurrent, readMicrosteps, forceSpreadCycle ? 1 : 0);
    return true;
}

// Persistent state tracker per axis to manage hysteresis and single-shot stops
struct AxisControlState
{
    int8_t lastDir = 0;       // -1 = Reverse, 0 = Stopped, 1 = Forward
    uint32_t lastSpeedHz = 0; // Last speed commanded to the driver
};

/**
 * Controls a FastAccelStepper motor smoothly using analog joystick input.
 */
void updateAxisFromJoystick(
    FastAccelStepper *stepper,
    AxisControlState &state,
    float rawInput,
    uint32_t maxSpeedHz,
    uint32_t minSpeedHz,
    float deadzone = DEADZONE_RADIUS,
    uint32_t hysteresisHz = STEPPER_HYSTERESISHZ,
    float exponent = STEPPER_EXPONENT)
{
    if (!stepper)
        return;

    float absInput = fabsf(rawInput);

    // Single-Shot Stop on Deadzone Release
    if (absInput <= deadzone)
    {
        if (state.lastDir != 0)
        {
            stepper->stopMove();
            state.lastDir = 0;
            state.lastSpeedHz = 0;
        }
        return;
    }

    // Percentage of Stick Travel Past Deadzone (0.0 to 1.0)
    float normPct = (absInput - deadzone) / (1.0f - deadzone);
    if (normPct > 1.0f)
        normPct = 1.0f;

    // Exponential Response Curve
    float curvedPct = powf(normPct, exponent);

    uint32_t targetSpeedHz = static_cast<uint32_t>(curvedPct * maxSpeedHz);
    if (targetSpeedHz < minSpeedHz)
        targetSpeedHz = minSpeedHz;

    int8_t currentDir = (rawInput > 0.0f) ? 1 : -1;

    uint32_t speedDiffHz = (targetSpeedHz > state.lastSpeedHz)
                               ? (targetSpeedHz - state.lastSpeedHz)
                               : (state.lastSpeedHz - targetSpeedHz);
    bool dirChanged = (currentDir != state.lastDir);
    bool speedChangedSignificantly = (speedDiffHz > hysteresisHz);

    if (dirChanged)
    {
        stepper->setSpeedInHz(targetSpeedHz);
        if (currentDir > 0)
            stepper->runForward();
        else
            stepper->runBackward();
        state.lastDir = currentDir;
        state.lastSpeedHz = targetSpeedHz;
    }
    else if (speedChangedSignificantly)
    {
        stepper->setSpeedInHz(targetSpeedHz);
        stepper->applySpeedAcceleration();
        state.lastSpeedHz = targetSpeedHz;
    }
}

// ============================================================================
// Solenoid State Machine
// ============================================================================

enum SolenoidState
{
    SOLENOID_IDLE,
    SOLENOID_FIRING,
    SOLENOID_COOLDOWN
};

static SolenoidState solenoidState = SOLENOID_IDLE;
static unsigned long solenoidTimer = 0;

void triggerSolenoid()
{
    if (solenoidState == SOLENOID_IDLE)
    {
        DB_PRINTLN("[SOLENOID] Firing!");
        digitalWrite(PIN_SOLENOID, HIGH);
        solenoidTimer = millis();
        solenoidState = SOLENOID_FIRING;
    }
}

void updateSolenoid()
{
    unsigned long now = millis();

    switch (solenoidState)
    {
    case SOLENOID_FIRING:
        if (now - solenoidTimer >= SOLENOID_PULSE_LENGTH)
        {
            DB_PRINTLN("[SOLENOID] Pulse expired, turning OFF.");
            digitalWrite(PIN_SOLENOID, LOW);
            solenoidTimer = now;
            solenoidState = SOLENOID_COOLDOWN;
        }
        break;

    case SOLENOID_COOLDOWN:
        if (now - solenoidTimer >= SOLENOID_COOLDOWN_LENGTH)
        {
            DB_PRINTLN("[SOLENOID] Cooldown expired, returning to IDLE.");
            solenoidState = SOLENOID_IDLE;
        }
        break;

    case SOLENOID_IDLE:
    default:
        break;
    }
}

// ============================================================================
// Xbox Controller Processing Engine
// ============================================================================

void processXboxOverride(AxisControlState &panState, AxisControlState &tiltState)
{
    static unsigned long lastManualInputTime = 0;
    static bool manualInputSeen = false;
    static bool lastBtnA = false;

    float rawPan = 0.0f;
    float rawTilt = 0.0f;
    float trigger = 0.0f;
    bool stickActive = false;
    bool triggerActive = false;

    xboxController.onLoop();

    if (xboxController.isConnected() && !xboxController.isWaitingForFirstNotification())
    {
        constexpr float invHalfJoy = 2.0f / XboxControllerNotificationParser::maxJoy;
        constexpr float invMaxTrig = 1.0f / XboxControllerNotificationParser::maxTrig;

        rawPan = (xboxController.xboxNotif.joyLHori * invHalfJoy) - 1.0f;
        rawTilt = (xboxController.xboxNotif.joyLVert * invHalfJoy) - 1.0f;
        trigger = xboxController.xboxNotif.trigRT * invMaxTrig;

        stickActive = (fabsf(rawPan) > DEADZONE_RADIUS || fabsf(rawTilt) > DEADZONE_RADIUS);
        triggerActive = (trigger > TRIGGER_THRESHOLD);

        // Single-Shot 'A' Button: Zero Current Mechanical Coordinates
        bool btnAPressed = xboxController.xboxNotif.btnA;
        if (btnAPressed && !lastBtnA)
        {
            if (panStepper)
                panStepper->forceStopAndNewPosition(0);
            if (tiltStepper)
                tiltStepper->forceStopAndNewPosition(0);

            panState = AxisControlState();
            tiltState = AxisControlState();
            commandedPanSpeed = 0;
            commandedTiltSpeed = 0;
            activePanDir = 0;
            activeTiltDir = 0;
            appliedPanSpeed = 0;
            appliedTiltSpeed = 0;
            currentMotionMode = MODE_VELOCITY;

            DB_PRINTLN("[XBOX] Re-zeroed home coordinates via 'A' button.");
        }
        lastBtnA = btnAPressed;

        if (stickActive || triggerActive || btnAPressed)
        {
            lastManualInputTime = millis();
            manualInputSeen = true;
            commandedPanSpeed = 0;
            commandedTiltSpeed = 0;
            activePanDir = 0;
            activeTiltDir = 0;
            appliedPanSpeed = 0;
            appliedTiltSpeed = 0;
            currentMotionMode = MODE_VELOCITY;
        }
    }
    else
    {
        rawPan = 0.0f;
        rawTilt = 0.0f;
        trigger = 0.0f;
        lastBtnA = false;
    }

    if (manualInputSeen && (millis() - lastManualInputTime >= MANUAL_OVERRIDE_TIMEOUT_MS))
    {
        manualInputSeen = false;
    }
    manualOverrideActive = manualInputSeen;

    if (manualOverrideActive)
    {
        updateAxisFromJoystick(panStepper, panState, -rawPan, PAN_STEPPER_MAXSPEEDHZ, PAN_STEPPER_MINSPEEDHZ);
        updateAxisFromJoystick(tiltStepper, tiltState, rawTilt, TILT_STEPPER_MAXSPEEDHZ, TILT_STEPPER_MINSPEEDHZ);

        // Manage continuous firing during manual override
        if (triggerActive)
        {
            autoFireRequested = true;
            autoFireStartTime = millis(); // Refresh timeout while trigger is physically held
        }
        else
        {
            autoFireRequested = false;
        }
    }
    else
    {
        if (panState.lastDir != 0 || tiltState.lastDir != 0)
        {
            if (panStepper && panStepper->isRunning())
                panStepper->stopMove();
            if (tiltStepper && tiltStepper->isRunning())
                tiltStepper->stopMove();
            panState = AxisControlState();
            tiltState = AxisControlState();
        }
    }
}

// ============================================================================
// Atomic Absolute Waypoint Actuation (P Command)
// ============================================================================

void commandAbsolutePositionMrad(int32_t targetPanMrad, int32_t targetTiltMrad)
{
    currentMotionMode = MODE_POSITION;
    commandedPanSpeed = 0;
    commandedTiltSpeed = 0;
    activePanDir = 0;
    activeTiltDir = 0;
    appliedPanSpeed = 0;
    appliedTiltSpeed = 0;

    if (panStepper)
    {
        panStepper->setSpeedInHz(PAN_STEPPER_MAXSPEEDHZ);
        int32_t targetSteps = constrain(panMradToSteps(targetPanMrad), PAN_MIN_STEPS, PAN_MAX_STEPS);
        panStepper->moveTo(targetSteps);
    }

    if (tiltStepper)
    {
        tiltStepper->setSpeedInHz(TILT_STEPPER_MAXSPEEDHZ);
        int32_t targetSteps = constrain(tiltMradToSteps(targetTiltMrad), TILT_MIN_STEPS, TILT_MAX_STEPS);
        tiltStepper->moveTo(targetSteps);
    }
}

// ============================================================================
// Continuous Dynamic Velocity Slew Actuation (V Command)
// ============================================================================

void applyVelocityActuation()
{
    if (currentMotionMode != MODE_VELOCITY || !panStepper || !tiltStepper)
        return;

    int32_t curPan = panStepper->getCurrentPosition();
    int32_t curTilt = tiltStepper->getCurrentPosition();

    // --- 1. PAN AXIS VELOCITY ---
    int32_t targetPan = commandedPanSpeed; // in mrad/s
    if (targetPan > 0 && curPan >= PAN_MAX_STEPS)
        targetPan = 0;
    if (targetPan < 0 && curPan <= PAN_MIN_STEPS)
        targetPan = 0;

    // Convert mrad/s into unsigned steps/s (Hz), clamping before integer conversion
    double rawPanHz = fabs(targetPan * PAN_STEPS_PER_MRAD);
    uint32_t targetPanHz = (rawPanHz >= PAN_STEPPER_MAXSPEEDHZ)
                               ? PAN_STEPPER_MAXSPEEDHZ
                               : static_cast<uint32_t>(rawPanHz);

    if (targetPanHz < PAN_STEPPER_MINSPEEDHZ)
    {
        if (activePanDir != 0 || panStepper->isRunning())
        {
            panStepper->stopMove();
            activePanDir = 0;
            appliedPanSpeed = 0;
        }
    }
    else
    {
        int8_t reqPanDir = (targetPan > 0) ? 1 : -1;
        if (reqPanDir != activePanDir)
        {
            panStepper->setSpeedInHz(targetPanHz);
            if (reqPanDir > 0)
                panStepper->runForward();
            else
                panStepper->runBackward();
            activePanDir = reqPanDir;
            appliedPanSpeed = targetPanHz;
        }
        else if (targetPanHz < appliedPanSpeed || (targetPanHz - appliedPanSpeed) >= VELOCITY_SPEED_HYSTERESIS_HZ)
        {
            panStepper->setSpeedInHz(targetPanHz);
            panStepper->applySpeedAcceleration();
            appliedPanSpeed = targetPanHz;
        }
    }

    // --- 2. TILT AXIS VELOCITY ---
    int32_t targetTilt = commandedTiltSpeed; // in mrad/s
    if (targetTilt > 0 && curTilt >= TILT_MAX_STEPS)
        targetTilt = 0;
    if (targetTilt < 0 && curTilt <= TILT_MIN_STEPS)
        targetTilt = 0;

    // Convert mrad/s into unsigned steps/s (Hz), clamping before integer conversion
    double rawTiltHz = fabs(targetTilt * TILT_STEPS_PER_MRAD);
    uint32_t targetTiltHz = (rawTiltHz >= TILT_STEPPER_MAXSPEEDHZ)
                                ? TILT_STEPPER_MAXSPEEDHZ
                                : static_cast<uint32_t>(rawTiltHz);

    if (targetTiltHz < TILT_STEPPER_MINSPEEDHZ)
    {
        if (activeTiltDir != 0 || tiltStepper->isRunning())
        {
            tiltStepper->stopMove();
            activeTiltDir = 0;
            appliedTiltSpeed = 0;
        }
    }
    else
    {
        int8_t reqTiltDir = (targetTilt > 0) ? 1 : -1;
        if (reqTiltDir != activeTiltDir)
        {
            tiltStepper->setSpeedInHz(targetTiltHz);
            if (reqTiltDir > 0)
                tiltStepper->runForward();
            else
                tiltStepper->runBackward();
            activeTiltDir = reqTiltDir;
            appliedTiltSpeed = targetTiltHz;
        }
        else if (targetTiltHz < appliedTiltSpeed || (targetTiltHz - appliedTiltSpeed) >= VELOCITY_SPEED_HYSTERESIS_HZ)
        {
            tiltStepper->setSpeedInHz(targetTiltHz);
            tiltStepper->applySpeedAcceleration();
            appliedTiltSpeed = targetTiltHz;
        }
    }
}


// ============================================================================
// Serial OTA Firmware Update (replaces download-mode entry)
// ============================================================================
// The classic ESP32 ROM ignores every software "force download boot" request, so
// firmware is updated by the running app instead, over the same USB serial link:
//
//   host -> "U <size> <md5hex>\n"        app -> "U READY\n"  (or "U ERR <why>\n")
//   host -> <=1024 raw bytes              app -> "U ACK <total>\n"  (per chunk)
//   ... until <size> bytes are received   app -> "U OK\n", then reboots into new image
//
// The image is written to the idle OTA slot and only activated if the MD5 matches,
// so a failed or interrupted transfer leaves the current firmware running.

static void serialOtaUpdate(size_t imageSize, const char *md5Hex)
{
    // Safe state first: nothing may move or fire while flash is being written.
    currentMotionMode = MODE_VELOCITY;
    commandedPanSpeed = 0;
    commandedTiltSpeed = 0;
    activePanDir = 0;
    activeTiltDir = 0;
    appliedPanSpeed = 0;
    appliedTiltSpeed = 0;
    autoFireRequested = false;
    digitalWrite(PIN_SOLENOID, LOW);
    solenoidState = SOLENOID_IDLE;
    if (panStepper)
        panStepper->forceStop();
    if (tiltStepper)
        tiltStepper->forceStop();
    digitalWrite(SHARED_ENABLE_PIN, HIGH);

    if (imageSize == 0 || !Update.begin(imageSize, U_FLASH))
    {
        Serial.printf("U ERR begin %s\n", Update.errorString());
        return;
    }
    if (md5Hex && strlen(md5Hex) == 32)
        Update.setMD5(md5Hex);

    Serial.print("U READY\n");
    Serial.flush();

    static uint8_t chunk[1024];
    size_t received = 0;
    unsigned long lastRx = millis();
    while (received < imageSize)
    {
        size_t want = imageSize - received;
        if (want > sizeof(chunk))
            want = sizeof(chunk);
        size_t got = 0;
        while (got < want)
        {
            int avail = Serial.available();
            if (avail <= 0)
            {
                if (millis() - lastRx > 5000)
                {
                    Update.abort();
                    Serial.print("U ERR timeout\n");
                    return;
                }
                delay(1);
                continue;
            }
            size_t n = Serial.readBytes(chunk + got, min((size_t)avail, want - got));
            got += n;
            lastRx = millis();
        }
        if (Update.write(chunk, got) != got)
        {
            Serial.printf("U ERR write %s\n", Update.errorString());
            Update.abort();
            return;
        }
        received += got;
        Serial.printf("U ACK %u\n", (unsigned)received);
    }

    if (!Update.end(true)) // true = verify MD5 / commit even if size mismatch handled above
    {
        Serial.printf("U ERR end %s\n", Update.errorString());
        return;
    }
    Serial.print("U OK\n");
    Serial.flush();
    delay(100);
    ESP.restart();
}

// ============================================================================
// Non-Blocking High-Speed Serial Protocol Parser
// ============================================================================

void processSerialCommands()
{
    static char rxBuffer[64];
    static uint8_t rxIdx = 0;
    static unsigned long rxStartTime = 0;

    if (manualOverrideActive)
    {
        while (Serial.available() > 0)
            Serial.read();
        return;
    }

    while (Serial.available() > 0)
    {
        char c = static_cast<char>(Serial.read());

        if (rxIdx == 0)
        {
            rxStartTime = millis();
        }
        else if (millis() - rxStartTime > 250)
        {
            rxIdx = 0;
            rxStartTime = millis();
        }

        if (c == '\n')
        {
            rxBuffer[rxIdx] = '\0';
            if (rxIdx > 0)
            {
                lastSerialRxTime = millis();
                char cmdType = rxBuffer[0];

                switch (cmdType)
                {
                case 'P': // Dynamic Absolute Waypoint Target (mrad)
                {
                    char *ptr = rxBuffer + 1;
                    char *endptr = nullptr;

                    // 1. Parse Pan Target
                    errno = 0;
                    long parsedPan = strtol(ptr, &endptr, 10);
                    if (endptr == ptr || errno == ERANGE || *endptr != ' ')
                    {
                        break; // No digits parsed, overflow/underflow, or missing space delimiter
                    }

                    // 2. Parse Tilt Target
                    ptr = endptr + 1;
                    errno = 0;
                    long parsedTilt = strtol(ptr, &endptr, 10);
                    if (endptr == ptr || errno == ERANGE)
                    {
                        break; // No digits parsed or overflow/underflow
                    }

                    // 3. Ensure no trailing garbage characters exist before line end
                    while (*endptr == ' ' || *endptr == '\t' || *endptr == '\r')
                    {
                        endptr++;
                    }
                    if (*endptr != '\0')
                    {
                        break; // Malformed payload with unparsed trailing bytes
                    }

                    commandAbsolutePositionMrad(static_cast<int32_t>(parsedPan), static_cast<int32_t>(parsedTilt));
                    break;
                }

                case 'V': // Continuous Velocity Streaming (mrad/s)
                {
                    char *ptr = rxBuffer + 1;
                    char *endptr = nullptr;

                    // 1. Parse Pan Speed
                    errno = 0;
                    long parsedPanSpeed = strtol(ptr, &endptr, 10);
                    if (endptr == ptr || errno == ERANGE || *endptr != ' ')
                    {
                        break; // No digits parsed, overflow/underflow, or missing space delimiter
                    }

                    // 2. Parse Tilt Speed
                    ptr = endptr + 1;
                    errno = 0;
                    long parsedTiltSpeed = strtol(ptr, &endptr, 10);
                    if (endptr == ptr || errno == ERANGE)
                    {
                        break; // No digits parsed or overflow/underflow
                    }

                    // 3. Ensure no trailing garbage characters exist before line end
                    while (*endptr == ' ' || *endptr == '\t' || *endptr == '\r')
                    {
                        endptr++;
                    }
                    if (*endptr != '\0')
                    {
                        break; // Malformed payload with unparsed trailing bytes
                    }

                    currentMotionMode = MODE_VELOCITY;
                    commandedPanSpeed = static_cast<int32_t>(parsedPanSpeed);
                    commandedTiltSpeed = static_cast<int32_t>(parsedTiltSpeed);
                    break;
                }

                case 'X': // Emergency Stop (big red button: cease all motion & firing immediately)
                {
                    currentMotionMode = MODE_VELOCITY;
                    commandedPanSpeed = 0;
                    commandedTiltSpeed = 0;
                    activePanDir = 0;
                    activeTiltDir = 0;
                    appliedPanSpeed = 0;
                    appliedTiltSpeed = 0;

                    // Immediately cut solenoid power and cancel autonomous fire
                    autoFireRequested = false;
                    digitalWrite(PIN_SOLENOID, LOW);
                    if (solenoidState == SOLENOID_FIRING)
                    {
                        solenoidTimer = millis();
                        solenoidState = SOLENOID_COOLDOWN;
                    }

                    if (panStepper)
                        panStepper->forceStop();
                    if (tiltStepper)
                        tiltStepper->forceStop();
                    break;
                }

                case 'T': // Autonomous Solenoid Trigger
                {
                    int reqState = 0;
                    if (sscanf(rxBuffer, "T %d", &reqState) == 1)
                    {
                        if (reqState == 1)
                        {
                            if (!autoFireRequested)
                            {
                                autoFireRequested = true;
                                autoFireStartTime = millis();
                            }
                        }
                        else
                        {
                            autoFireRequested = false;
                        }
                    }
                    break;
                }

                case 'H': // Zero Current Coordinates (decelerate to full stop, then zero)
                {
                    currentMotionMode = MODE_VELOCITY;
                    commandedPanSpeed = 0;
                    commandedTiltSpeed = 0;
                    activePanDir = 0;
                    activeTiltDir = 0;
                    appliedPanSpeed = 0;
                    appliedTiltSpeed = 0;

                    // Ensure solenoid cannot remain energized while waiting for deceleration
                    autoFireRequested = false;
                    digitalWrite(PIN_SOLENOID, LOW);
                    if (solenoidState == SOLENOID_FIRING)
                    {
                        solenoidTimer = millis();
                        solenoidState = SOLENOID_COOLDOWN;
                    }

                    if (panStepper)
                        panStepper->stopMove();
                    if (tiltStepper)
                        tiltStepper->stopMove();

                    unsigned long stopStart = millis();
                    while (((panStepper && panStepper->isRunning()) ||
                            (tiltStepper && tiltStepper->isRunning())) &&
                           (millis() - stopStart < HOME_STOP_TIMEOUT_MS))
                    {
                        updateSolenoid();
                        delay(1);
                    }

                    if (panStepper)
                    {
                        if (panStepper->isRunning())
                            panStepper->forceStopAndNewPosition(0);
                        else
                            panStepper->setCurrentPosition(0);
                    }

                    if (tiltStepper)
                    {
                        if (tiltStepper->isRunning())
                            tiltStepper->forceStopAndNewPosition(0);
                        else
                            tiltStepper->setCurrentPosition(0);
                    }

                    lastSerialRxTime = millis();
                    DB_PRINTLN("[SERIAL] Axes stopped; home coordinates zeroed to (0,0) via 'H'.");
                    break;
                }

                case 'Y': // Time Sync Ping: Echo Pi's timestamp immediately
                {
                    unsigned long piStamp = 0;
                    if (sscanf(rxBuffer, "Y %lu", &piStamp) == 1)
                    {
                        // Echo: Y <pi_timestamp_sent> <esp32_now_ms>
                        Serial.printf("Y %lu %lu\n", piStamp, millis());
                    }
                    break;
                }

                case 'U': // Serial OTA: "U <size> <md5hex>" then raw image bytes
                {
                    unsigned long size = 0;
                    char md5[40] = {0};
                    if (sscanf(rxBuffer, "U %lu %32s", &size, md5) >= 1)
                        serialOtaUpdate(size, md5);
                    else
                        Serial.print("U ERR syntax\n");
                    break;
                }

                default:
                    break;
                }
            }
            rxIdx = 0;
        }
        else if (c != '\r')
        {
            if (rxIdx < (sizeof(rxBuffer) - 1))
            {
                rxBuffer[rxIdx++] = c;
            }
            else
            {
                rxIdx = 0;
            }
        }
    }
}

// ============================================================================
// Setup
// ============================================================================

void setup()
{
    Serial.begin(921600);
    Serial.setTimeout(2);

    unsigned long startWait = millis();
    while (!Serial && (millis() - startWait < 1500))
        ;

    DB_PRINTLN("\nStarting Bombardeer Turret Controller on " + String(ARDUINO_BOARD));

    xboxController.begin();

    pinMode(SHARED_ENABLE_PIN, OUTPUT);
    digitalWrite(SHARED_ENABLE_PIN, HIGH);

    pinMode(PAN_USTEP_PIN1, OUTPUT);
    pinMode(PAN_USTEP_PIN2, OUTPUT);
    pinMode(TILT_USTEP_PIN1, OUTPUT);
    pinMode(TILT_USTEP_PIN2, OUTPUT);

    digitalWrite(PAN_USTEP_PIN1, LOW);
    digitalWrite(PAN_USTEP_PIN2, LOW);

    digitalWrite(TILT_USTEP_PIN1, HIGH);
    digitalWrite(TILT_USTEP_PIN2, LOW);

    delay(10);

    SERIAL_PORT.begin(115200, SERIAL_8N1, TMC_RX_PIN, TMC_TX_PIN);

    initTMC2209(panTMC, "PAN", PAN_RUN_MA, PAN_HOLD_MULT, PAN_FORCE_SPREADCYCLE);
    initTMC2209(tiltTMC, "TILT", TILT_RUN_MA, TILT_HOLD_MULT, TILT_FORCE_SPREADCYCLE);

    digitalWrite(SHARED_ENABLE_PIN, LOW);

    engine.init();

    panStepper = engine.stepperConnectToPin(PAN_STEP_PIN);
    if (panStepper)
    {
        panStepper->setDirectionPin(PAN_DIR_PIN);
        panStepper->setSpeedInHz(PAN_STEPPER_MAXSPEEDHZ);
        panStepper->setAcceleration(PAN_STEPPER_ACCELERATION);
        panStepper->setCurrentPosition(0);
    }
    else
    {
        DB_PRINTLN("[ERROR] Failed to attach Pan stepper to hardware timer!");
    }

    tiltStepper = engine.stepperConnectToPin(TILT_STEP_PIN);
    if (tiltStepper)
    {
        tiltStepper->setDirectionPin(TILT_DIR_PIN);
        tiltStepper->setSpeedInHz(TILT_STEPPER_MAXSPEEDHZ);
        tiltStepper->setAcceleration(TILT_STEPPER_ACCELERATION);
        tiltStepper->setCurrentPosition(0);
    }
    else
    {
        DB_PRINTLN("[ERROR] Failed to attach Tilt stepper to hardware timer!");
    }

    pinMode(PIN_SOLENOID, OUTPUT);
    digitalWrite(PIN_SOLENOID, LOW);

    lastSerialRxTime = millis();
}

// ============================================================================
// Main Execution Loop
// ============================================================================

void loop()
{
    static AxisControlState panState;
    static AxisControlState tiltState;
    static unsigned long lastTelemetryTime = 0;

    // Periodic check to restore register configuration if a TMC2209 brownout reset occurred
    static unsigned long lastDriverCheck = 0;
    if ((millis() - lastDriverCheck >= 3000) &&
        (!panStepper || !panStepper->isRunning()) &&
        (!tiltStepper || !tiltStepper->isRunning()))
    {
        lastDriverCheck = millis();

        if (panTMC.test_connection() == 0 &&
            (!panTMC.mstep_reg_select() || panTMC.I_scale_analog() || panTMC.microsteps() != STEPPER_MICROSTEPS))
        {
            DB_PRINTLN("[TMC2209] PAN driver reset detected! Re-applying UART parameters...");
            initTMC2209(panTMC, "PAN", PAN_RUN_MA, PAN_HOLD_MULT, PAN_FORCE_SPREADCYCLE);
        }

        if (tiltTMC.test_connection() == 0 &&
            (!tiltTMC.mstep_reg_select() || tiltTMC.I_scale_analog() || tiltTMC.microsteps() != STEPPER_MICROSTEPS))
        {
            DB_PRINTLN("[TMC2209] TILT driver reset detected! Re-applying UART parameters...");
            initTMC2209(tiltTMC, "TILT", TILT_RUN_MA, TILT_HOLD_MULT, TILT_FORCE_SPREADCYCLE);
        }
    }

    // 1. Process Xbox Controller Input & Manual Overrides
    processXboxOverride(panState, tiltState);

    // 2. Process Incoming Host Serial Commands
    processSerialCommands();

    // 3. Failsafe Watchdog: Prevent runaway motion if serial link is lost
    if ((millis() - lastSerialRxTime > SERIAL_WATCHDOG_TIMEOUT_MS) && !manualOverrideActive)
    {
        if (currentMotionMode == MODE_VELOCITY && (commandedPanSpeed != 0 || commandedTiltSpeed != 0))
        {
            commandedPanSpeed = 0;
            commandedTiltSpeed = 0;
            activePanDir = 0;
            activeTiltDir = 0;
            appliedPanSpeed = 0;
            appliedTiltSpeed = 0;
            if (panStepper)
                panStepper->stopMove();
            if (tiltStepper)
                tiltStepper->stopMove();
        }

        if (autoFireRequested)
        {
            autoFireRequested = false;
        }
    }

    // 4. Autonomous Tracking Actuation
    if (!manualOverrideActive)
    {
        applyVelocityActuation();
    }

    // 5. Autonomous Firing Logic
    if (autoFireRequested)
    {
        if (millis() - autoFireStartTime >= MAX_AUTONOMOUS_FIRE_DURATION_MS)
            autoFireRequested = false;
        else
            triggerSolenoid();
    }

    // 6. Update Solenoid Actuator Timing
    updateSolenoid();

    // 7. Broadcast Telemetry to Raspberry Pi at 20 Hz (every 50 ms) in milliradians
    unsigned long now = millis();
    if (now - lastTelemetryTime >= 50)
    {
        lastTelemetryTime = now;
        int32_t currentPanSteps = panStepper ? panStepper->getCurrentPosition() : 0;
        int32_t currentTiltSteps = tiltStepper ? tiltStepper->getCurrentPosition() : 0;
        bool isMoving = (panStepper && panStepper->isRunning()) || (tiltStepper && tiltStepper->isRunning());
        bool firingActive = (autoFireRequested || solenoidState != SOLENOID_IDLE);

        Serial.printf("S %lu %" PRId32 " %" PRId32 " %d %d\n",
                      now,
                      panStepsToMrad(currentPanSteps),
                      tiltStepsToMrad(currentTiltSteps),
                      firingActive ? 1 : 0,
                      isMoving ? 1 : 0);
    }
}