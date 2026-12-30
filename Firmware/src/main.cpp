/**
 * @file main.cpp
 * @author  Electrodildonics (https://github.com/electrodildonics)
 * @brief   Firmware for an automated cocktail machine: dosing two components by weight,
 *          L298N pump control, LVGL UI and WS2812 lighting.
 * @version 0.0
 * 
 * @copyright Copyright (c) 2026
 * SPDX-License-Identifier: MIT
 * 
 * Hardware:
 * - MCU: RP2040
 * - Display: TFT GC9A01 Circular Display 240x240 (TFT_eSPI + LVGL)
 * - Scale: Load cell + HX711 ADC
 * - Pumps: Two R365 diaphragm pumps and L298N Dual H-Bridge Motor Driver
 * - Controls: Thow 10k potentiometers and push button
 * - Lighting: 12x WS2812, adressable LED ring
 * 
 */


#include <Arduino.h>
#include <HX711.h>
#include <L298NX2.h>
#include <TFT_eSPI.h>
#include <EncButton.h>
#include <FastLED.h>
#include <lvgl.h>
#include <ui.h>
#include "moving_average.h"

// ------------------------- PIN DEFINITIONS -------------------------
#define HX711_DT_PIN        5
#define HX711_SCK_PIN       4

#define MOT_EN_A_PIN        21
#define MOT_EN_B_PIN        17
#define MOT_IN1_PIN         19
#define MOT_IN2_PIN         18
#define MOT_IN3_PIN         20
#define MOT_IN4_PIN         16

#define BTN_PIN             11
#define POT_RATIO_PIN       27
#define POT_VOLUME_PIN      26

#define LED_PIN             3

// ------------------------- USER DEFINES -------------------------
#define NUM_LEDS            8
#define BRIGHTNESS          150
#define LED_TYPE            WS2812B
#define COLOR_ORDER         GRB
#define LED_FADE_STEP_MS    2                 // step interval of the LED crossfade (ms)

#define MOT_MAX_SPEED       255
#define MOT_SLOW_SPEED      128
#define MOT_MIN_SPEED       100

#define POUR_STAGE_TIMEOUT_MS   30000        // per-stage ERROR pour timeout (ms)
#define ERROR_AUTO_RESET_MS     5000         // exit the error state after 5 seconds

// Dosing parameters
#define SCALE_COEFF             1029.8f     // !!! CHANGE THIS VALUE ACCORDING YOUR LOAD CELL !!!
#define DENSITY_A               1.0f        // default components density coeefitient
#define DENSITY_B               1.0f
//#define DENSITY_A             1.05f       // For Tonic
//#define DENSITY_B             0.96f       // For Jin

#define MIN_VOLUME_ML       25
#define MAX_VOLUME_ML       450
#define VOLUME_STEP_ML      25

// ------------------------- Named magic-number constants -------------------------
#define ADC_MAX                  4095    // 12-bit ADC full scale
#define TARGET_EPSILON_G         0.01f   // Weights below this are treated as zero
#define SLOWDOWN_THRESHOLD       0.20f   // Slow down below this fraction of the stage target
#define SLOWDOWN_MIN_REMAIN_G    1.0f    // ...but keep the full speed for the last gram
#define END_OF_CYCLE_PAUSE_MS    2000    // End screen pause before returning to the main screen (ms)
#define LABEL_TIMER_PERIOD_MS    100     // Period of the value label update timer (ms)
#define PROGRESS_TIMER_PERIOD_MS 100     // Period of the progress bar update timer (ms)
#define SCALE_READ_PERIOD_MS     50      // Minimum period between two scale readings (ms)

// State machine states
enum SystemState {
    STATE_READY = 0,
    STATE_POUR_A,
    STATE_POUR_B,
    STATE_ERROR
};

// Structure holding a ratio pair
struct RatioPair {
    uint8_t a;
    uint8_t b;
};

// Predefined ratio presets
const RatioPair ratioPresets[] = {
    {1, 6},   // 1:6 – weakest
    {1, 5},   // 1:5
    {1, 4},   // 1:4
    {1, 3},   // 1:3
    {2, 5},   // 2:5
    {1, 2},   // 1:2
    {2, 3},   // 1:1.5
    {1, 1},   // 1:1
    {1, 0},   // 1:0 – pure alcohol
};
const int RATIO_PRESETS_COUNT = sizeof(ratioPresets) / sizeof(ratioPresets[0]);

// ------------------------- GLOBAL OBJECTS -------------------------
HX711 scale;
TFT_eSPI tft = TFT_eSPI();
L298NX2 pumps(MOT_EN_A_PIN, MOT_IN1_PIN, MOT_IN2_PIN, MOT_EN_B_PIN, MOT_IN3_PIN, MOT_IN4_PIN);
Button butt(BTN_PIN);
CRGB leds[NUM_LEDS];
MovingAverage<8> volFilter;
MovingAverage<8> ratFilter;

// LVGL Stuff
static const uint16_t screenWidth = 240;
static const uint16_t screenHeight = 240;
static constexpr size_t LVGL_BUFFER_RATIO = 10;  // one LVGL render buffer is 1/10 of the screen
static constexpr size_t SCREENBUFFER_SIZE_PIXELS = (size_t)screenWidth * screenHeight / LVGL_BUFFER_RATIO;
static uint16_t buf[SCREENBUFFER_SIZE_PIXELS] __attribute__((aligned(4)));
static lv_timer_t* progressTimer = NULL;
static lv_timer_t* labelTimer = NULL;

// Dosing variables
SystemState currentState = STATE_READY;
float targetWeight_A_g = 0.0f;
float targetWeight_B_g = 0.0f;
float baseWeightForB_g = 0.0f;  
float totalTargetWeight_g = 0.0f;
float lastWeight_g = 0.0f;

unsigned long stageStartTime = 0;
unsigned long errorEnterTime = 0; 

// LED strip stuff
static bool fadeActive = false;             // a crossfade is currently running
static CRGB fadeFrom, fadeTo;               // fade endpoints
static int fadeStep = 0;                    // current blend step (0..255)
static unsigned long fadeLastStepMs = 0;    // time of the last executed fade step

static unsigned long finishScreenAtMs = 0;  // Time when the main screen must be restored after a finished cycle (0 = not scheduled)

// UI Variables
int volValue = 0;
int ratioAValue = 0;
int ratioBValue = 0;
int mlAValue = 0;
int mlBValue = 0;

// Last values written to the UI labels: a label is only redrawn when its value
// actually changes (see update_vol_label).
static int lastLabelVol = -1, lastLabelRatioA = -1, lastLabelRatioB = -1;
static int lastLabelMlA = -1, lastLabelMlB = -1;

// Current values from the potentiometers
uint8_t currentRatioA = 1;
uint8_t currentRatioB = 3;
float targetVol_ml = 250.0f;

// "Last seen" values for change detection. 
static uint8_t oldRatioA = 0, oldRatioB = 0;   // last ratio preset seen while idle
static float oldVolume = -1;                    // last target volume seen while idle
static float lastStableVolume = -1;             // last quantized volume of the volume pot
static unsigned long lastWeightRead = 0;        // time of the last scale reading

// ------------------------- FUNCTION PROTOTYPES -------------------------
void my_disp_flush(lv_display_t *disp, const lv_area_t *area, uint8_t *pixelmap);
static uint32_t my_tick_get_cb(void);
static void update_vol_label(lv_timer_t *timer);
static void update_progress(lv_timer_t* timer);

void fadeInColor(CRGB targetColor);
void crossFade(CRGB startColor, CRGB endColor);
void updateLedFade();

void recalcTargets();
void startPourA();
void startPourB();
void finishPourA();
void finishPourB();
void finishAll();
void emergencyStop();
static bool shouldSlowDown(float remaining, float target);

void readRatioPotentiometer();
void readVolumePotentiometer();

// ------------------------------------------------------------

/**
 * @brief Initializes the device peripherals and subsystems.
 *
 * Configures Serial, the button, ADC resolution, the HX711 load cell,
 * the WS2812 LED strip, the TFT display with LVGL, the UI and the label
 * update timers, then performs the initial potentiometer reading and
 * target weight calculation.
 */
void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println("--- System Start ---");

    lv_init();

    // --- Analog inputs for the potentiometers ---
    analogReadResolution(12);

    // --- Scale HX711 ---
    scale.begin(HX711_DT_PIN, HX711_SCK_PIN);
    scale.set_scale(SCALE_COEFF);
    scale.tare();

    // --- WS2812 ---
    FastLED.addLeds<LED_TYPE, LED_PIN, COLOR_ORDER>(leds, NUM_LEDS).setCorrection(TypicalLEDStrip);
    FastLED.setBrightness(BRIGHTNESS);
    fadeInColor(CRGB::PeachPuff);

    // --- TFT DISPLAY ---
    tft.begin();
    tft.setRotation(0);
    lv_display_t *disp = lv_display_create(screenWidth, screenHeight);
    lv_display_set_color_format(disp, LV_COLOR_FORMAT_RGB565);
    lv_display_set_buffers(disp, buf, NULL, sizeof(buf), LV_DISPLAY_RENDER_MODE_PARTIAL);
    lv_display_set_flush_cb(disp, my_disp_flush);
    lv_tick_set_cb(my_tick_get_cb);
    ui_init();

    labelTimer = lv_timer_create(update_vol_label, LABEL_TIMER_PERIOD_MS, NULL);
    progressTimer = lv_timer_create(update_progress, PROGRESS_TIMER_PERIOD_MS, NULL);

    lastLabelVol = lastLabelRatioA = lastLabelRatioB = -1;
    lastLabelMlA = lastLabelMlB = -1;

    // Initial potentiometer reading and target calculation
    readRatioPotentiometer();
    readVolumePotentiometer();

    Serial.println("Setup done");
}

// ====================== DOSING HELPERS ======================
/**
 * @brief Tells whether the pump should be switched to the slow speed.
 *
 * Slowdown condition: less than 20% of the stage target remains and more
 * than 1 g is still left to pour.
 *
 * @param remaining Grams left to pour in the current stage.
 * @param target Total gram target of the current stage.
 * @return True when the pump should run at MOT_SLOW_SPEED.
 */
static bool shouldSlowDown(float remaining, float target) {
    return (remaining < target * SLOWDOWN_THRESHOLD) && (remaining > SLOWDOWN_MIN_REMAIN_G);
}

// ====================== STATE MACHINE HELPERS ======================
/**
 * @brief Reads the potentiometers while the machine is idle (STATE_READY or
 *        STATE_ERROR) and recalculates the target weights on any change.
 *
 * Shared by the idle branches of the state machine. The static "last seen"
 * values are common to both states, so a change made while the machine was in
 * STATE_ERROR still triggers exactly one recalculation afterwards.
 */
static void updateIdlePotentiometers() {
    // The "last seen" values (oldRatioA/oldRatioB/oldVolume) live at file scope
    readRatioPotentiometer();
    readVolumePotentiometer();

    if (oldRatioA != currentRatioA || oldRatioB != currentRatioB || oldVolume != targetVol_ml) {
        oldRatioA = currentRatioA;
        oldRatioB = currentRatioB;
        oldVolume = targetVol_ml;
        recalcTargets();
    }
}

/**
 * @brief Reads the scale into lastWeight_g at most once every 50 ms.
 *
 * Only called while a pour stage is active; the lastWeightRead timestamp
 * persists between stages so the read cadence is kept across the A/B transition.
 */
static void readScalePeriodically() {
    if (millis() - lastWeightRead >= SCALE_READ_PERIOD_MS) {
        lastWeightRead = millis();
        if (scale.is_ready()) {
            lastWeight_g = scale.get_units(1);
        }
    }
}

/**
 * @brief Handles the STATE_ERROR state: automatic exit after
 *        ERROR_AUTO_RESET_MS and manual exit on a fresh button click.
 *
 * The click is consumed with butt.clear(true) so it cannot start a new cycle.
 * May be called in the same loop() pass in which emergencyStop() has just
 * switched the machine into STATE_ERROR.
 */
static void handleErrorState() {
    // Check whether 5 seconds have passed since entering the error state
    if (millis() - errorEnterTime >= ERROR_AUTO_RESET_MS) {
        currentState = STATE_READY;
        butt.clear(true);   // consume a pending click so it cannot start a new cycle
        crossFade(CRGB::Red, CRGB::PeachPuff);
        Serial.println("Auto-reset from ERROR to READY after timeout");
    }
    // Additionally: reset by a fresh button click (a new event, not the
    // one that may have triggered the error)
    else if (butt.click()) {
        currentState = STATE_READY;
        butt.clear(true);   // consume the click so it does not start a new cycle
        crossFade(CRGB::Red, CRGB::PeachPuff);
        Serial.println("Manual reset from ERROR by button click");
    }
}

/**
 * @brief Runs the dosing logic of the pour A stage (timeout, slowdown, finish).
 *
 * On the stage timeout performs an emergency stop and handles the fresh error
 * state right away in the same loop() pass.
 */
static void runPourStageA() {
    if (millis() - stageStartTime > POUR_STAGE_TIMEOUT_MS) {
        emergencyStop();
        // no return here: STATE_ERROR is handled in the same pass
        handleErrorState();
    } else {
        float remaining = targetWeight_A_g - lastWeight_g;
        if (shouldSlowDown(remaining, targetWeight_A_g)) {
            pumps.setSpeedA(MOT_SLOW_SPEED);
            pumps.forwardA();
        }
        if (lastWeight_g >= targetWeight_A_g) {
            finishPourA();
        }
    }
}

/**
 * @brief Runs the dosing logic of the pour B stage (timeout, slowdown, finish).
 *
 * On the stage timeout performs an emergency stop and handles the fresh error
 * state right away in the same loop() pass.
 */
static void runPourStageB() {
    if (millis() - stageStartTime > POUR_STAGE_TIMEOUT_MS) {
        emergencyStop();
        // no return here: STATE_ERROR is handled in the same pass
        handleErrorState();
    } else {
        float addedWeight = lastWeight_g - baseWeightForB_g;
        float remaining = targetWeight_B_g - addedWeight;

        // Smooth slowdown when less than 20% is left and more than 1 g remains
        if (shouldSlowDown(remaining, targetWeight_B_g)) {
            pumps.setSpeedB(MOT_SLOW_SPEED);
            pumps.forwardB();
        }

        // Stop when the target added weight is reached
        if (addedWeight >= targetWeight_B_g) {
            finishPourB();
        }
    }
}

/**
 * @brief Runs the dosing stage logic once for the active pour state, if any.
 *
 * Called from two places of the state machine: the pour cases themselves and
 * the cycle-start branch (the former flat loop() code evaluated the dosing
 * block in the very pass in which the cycle was started).
 */
static void runDosingIfPouring() {
    if (currentState == STATE_POUR_A) {
        readScalePeriodically();
        runPourStageA();
    } else if (currentState == STATE_POUR_B) {
        readScalePeriodically();
        runPourStageB();
    }
}

/**
 * @brief Performs the emergency stop on a button hold during a pour stage.
 *
 * Stops the pumps, switches the machine into STATE_ERROR, consumes the hold
 * event and handles the fresh error state right away in the same loop() pass.
 *
 * @return true when a hold was processed and the caller must skip the dosing
 *         stage logic for this pass.
 */
static bool handleEmergencyHold() {
    if (!butt.hold()) return false;
    emergencyStop();
    // Consume the hold event so it cannot be reused by other branches
    butt.clear(true);
    // Handle the fresh error state in the same pass
    handleErrorState();
    return true;
}

// ====================== LOOP ======================
/**
 * @brief Main loop of the dosing state machine.
 *
 * Polls the button and the LVGL handler, advances the non-blocking LED fade
 * and the scheduled end-of-cycle actions, then dispatches on the current
 * state: idle potentiometer reading and cycle start in STATE_READY, the
 * dosing stages with emergency-stop handling in STATE_POUR_A/STATE_POUR_B,
 * and automatic/manual reset in STATE_ERROR.
 */
void loop() {
    butt.tick();
    lv_timer_handler();
    updateLedFade();
    
    
    if (finishScreenAtMs != 0 && (long)(millis() - finishScreenAtMs) >= 0) {
        finishScreenAtMs = 0;
        lv_screen_load_anim(ui_Screen1, LV_SCR_LOAD_ANIM_FADE_IN, 500, 0, false);
        crossFade(CRGB::Green, CRGB::PeachPuff);
    }

    switch (currentState) {
        case STATE_READY: {
            updateIdlePotentiometers();

            // --- Button handling for cycle start (short click) ---
            if (butt.click()) {
                Serial.println("!!!-----STARTING  CYCLE-----!!!");
                finishScreenAtMs = 0;   // cancel a pending end-of-cycle screen return
                currentState = STATE_POUR_A;
                lv_screen_load_anim(ui_Screen2, LV_SCR_LOAD_ANIM_FADE_IN, 500, 0, false);
                startPourA();

                // The former flat code evaluated the dosing block in this very
                // pass (right after the start); keep that behavior.
                runDosingIfPouring();
            }
            break;
        }

        case STATE_POUR_A:
        case STATE_POUR_B: {
            // --- Emergency stop on button hold ---
            if (handleEmergencyHold()) break;

            // --- Main dosing cycle ---
            runDosingIfPouring();
            break;
        }

        case STATE_ERROR: {
            updateIdlePotentiometers();
            handleErrorState();
            break;
        }
    }
}

// --- LVGL FUNCTIONS  ---
/**
 * @brief Pushes the rendered LVGL buffer to the TFT display.
 *
 * @param disp The LVGL display being flushed.
 * @param area The screen area to update.
 * @param pixelmap Pointer to the pixel buffer in RGB565 format.
 */
void my_disp_flush(lv_display_t *disp, const lv_area_t *area, uint8_t *pixelmap) {
    uint32_t w = (area->x2 - area->x1 + 1);
    uint32_t h = (area->y2 - area->y1 + 1);
    tft.startWrite();
    tft.setAddrWindow(area->x1, area->y1, w, h);
    tft.pushColors((uint16_t *)pixelmap, w * h, true);
    tft.endWrite();
    lv_disp_flush_ready(disp);
}

/**
 * @brief Copies the current dosing target values into the first screen labels.
 *
 * @param timer The LVGL timer that called the function (unused).
 */
static void update_vol_label(lv_timer_t *timer) {
    volValue = (int)lroundf(targetVol_ml);
    ratioAValue = currentRatioA;
    ratioBValue = currentRatioB;
    mlAValue = (int)lroundf(targetWeight_A_g);
    mlBValue = (int)lroundf(targetWeight_B_g);

    // Redraw a label only when its value actually changed: an unconditional
    // lv_label_set_text_fmt() triggers an LVGL partial redraw (and a display
    // flush) on every timer tick even when the text stays the same.
    if (volValue != lastLabelVol) {
        lastLabelVol = volValue;
        lv_label_set_text_fmt(ui_Vol, "%d", volValue);
    }
    if (ratioAValue != lastLabelRatioA) {
        lastLabelRatioA = ratioAValue;
        lv_label_set_text_fmt(ui_RatioA, "%d", ratioAValue);
    }
    if (mlAValue != lastLabelMlA) {
        lastLabelMlA = mlAValue;
        lv_label_set_text_fmt(ui_mlA, "%d", mlAValue);
    }
    if (ratioBValue != lastLabelRatioB) {
        lastLabelRatioB = ratioBValue;
        lv_label_set_text_fmt(ui_RatioB, "%d", ratioBValue);
    }
    if (mlBValue != lastLabelMlB) {
        lastLabelMlB = mlBValue;
        lv_label_set_text_fmt(ui_mlB, "%d", mlBValue);
    }
}

/**
 * @brief Updates the load bar with the poured weight as a percentage.
 *
 * @param timer The LVGL timer that called the function (unused).
 */
static void update_progress(lv_timer_t* timer) {
    // If the bar object does not exist, skip the update entirely
    if (ui_LoadBar == NULL) return;

    // Calculate progress (0..100)
    float progress = 0.0f;
    if (totalTargetWeight_g > TARGET_EPSILON_G) {
        progress = (lastWeight_g / totalTargetWeight_g) * 100.0f;
        progress = constrain(progress, 0.0f, 100.0f);
    }
    int percent = (int)progress;

    // Update the Bar
    lv_bar_set_value(ui_LoadBar, percent, LV_ANIM_ON);
}

/**
 * @brief Returns the current time in milliseconds for the LVGL tick.
 *
 * @return The value of millis().
 */
static uint32_t my_tick_get_cb(void) { return millis(); }

// ----- LED STRIP CONTROL -----
/**
 * @brief Fades the strip in to the given color by ramping brightness from 0 to BRIGHTNESS.
 *
 * Blocking on purpose: it is only used once in setup() before the main loop.
 * The brightness is left at BRIGHTNESS after the fade-in.
 *
 * @param targetColor Target fill color for the strip.
 */
void fadeInColor(CRGB targetColor) {
    for (int b = 0; b <= BRIGHTNESS; b++) {
        fill_solid(leds, NUM_LEDS, targetColor);
        FastLED.setBrightness(b);
        FastLED.show();
        delay(10);
    }
}

/**
 * @brief Starts a non-blocking color crossfade of the strip over 256 steps.
 *
 * Only arms the fade state; the blending itself is advanced step-by-step
 * from loop() by updateLedFade() using the LED_FADE_STEP_MS interval between steps.
 *
 * @param startColor Starting color. When a fade is still active, the blend
 *                    currently displayed by that fade is used instead, so
 *                    overlapping fades do not visually jump back.
 * @param endColor Final color.
 */
void crossFade(CRGB startColor, CRGB endColor) {
    // A still-running fade starts the new blend from what is actually
    // displayed right now, not from the raw start color (which would reset
    // the fade progress to zero and cause a visual jump).
    if (fadeActive) {
        startColor = blend(fadeFrom, fadeTo, (uint8_t)fadeStep);
    }
    fadeFrom = startColor;
    fadeTo = endColor;
    fadeStep = 0;
    fadeLastStepMs = millis() - LED_FADE_STEP_MS;   // first step runs immediately
    fadeActive = true;
}

/**
 * @brief Advances the active LED crossfade by one step (non-blocking).
 *
 * Called from loop(); replaces the blocking delay() loop of the original
 * crossFade() implementation. Does nothing when no fade is active.
 */
void updateLedFade() {
    if (!fadeActive) return;
    unsigned long now = millis();
    if (now - fadeLastStepMs < LED_FADE_STEP_MS) return;
    fadeLastStepMs = now;
    fill_solid(leds, NUM_LEDS, blend(fadeFrom, fadeTo, (uint8_t)fadeStep));
    FastLED.show();
    if (fadeStep >= 255) {
        fadeActive = false;
    } else {
        fadeStep++;
    }
}

// ----- POTENTIOMETER VALUE UPDATES -----
/**
 * @brief Reads the ratio potentiometer and selects a preset.
 *
 * The ADC value is filtered with a moving average, converted into a preset
 * index, and the ratio components are stored into currentRatioA and
 * currentRatioB.
 */
void readRatioPotentiometer() {
    int raw = analogRead(POT_RATIO_PIN);
    float filteredRaw = ratFilter.addValue(raw);
    
    int index = (int)lroundf(filteredRaw * (float)(RATIO_PRESETS_COUNT - 1) / (float)ADC_MAX);
    index = constrain(index, 0, RATIO_PRESETS_COUNT - 1);
    currentRatioA = ratioPresets[index].a;
    currentRatioB = ratioPresets[index].b;
}

/**
 * @brief Reads the volume potentiometer and updates the target volume.
 *
 * The ADC value is filtered with a moving average and quantized to
 * VOLUME_STEP_ML steps; the quantization itself acts as hysteresis, and a
 * changed value is stored into targetVol_ml with a target weight
 * recalculation.
 */
void readVolumePotentiometer() {
    // Raw ADC value
    int raw = analogRead(POT_VOLUME_PIN);
    // Convert to volume (ml)
    float rawVol = map(raw, 0, ADC_MAX, MIN_VOLUME_ML, MAX_VOLUME_ML);
    rawVol = constrain(rawVol, MIN_VOLUME_ML, MAX_VOLUME_ML);

    // Pass through the moving average
    float filteredVol = volFilter.addValue(rawVol);

    // Round to the nearest multiple of VOLUME_STEP_ML
    float steppedVol = round(filteredVol / VOLUME_STEP_ML) * VOLUME_STEP_ML;
    steppedVol = constrain(steppedVol, MIN_VOLUME_ML, MAX_VOLUME_ML);

    // Apply the new value only when the quantized step actually changed.
    if (steppedVol != lastStableVolume) {
        lastStableVolume = steppedVol;
        targetVol_ml = steppedVol;
        recalcTargets();
    }
}

// ----- TARGET WEIGHT RECALCULATION -----
/**
 * @brief Recalculates the target weights of components A and B from the target
 *        volume and the ratio.
 *
 * Splits targetVol_ml proportionally to the ratio parts, multiplies by the
 * densities and stores targetWeight_A_g, targetWeight_B_g and
 * totalTargetWeight_g, then prints the result to Serial.
 */
void recalcTargets() {
    float totalParts = (float)(currentRatioA + currentRatioB);
    if (totalParts == 0) totalParts = 1; // guard against division by zero (1:0 gives 1+0=1 anyway)
    float volA_ml = targetVol_ml * ((float)currentRatioA / totalParts);
    float volB_ml = targetVol_ml * ((float)currentRatioB / totalParts);

    targetWeight_A_g = volA_ml * DENSITY_A;
    targetWeight_B_g = volB_ml * DENSITY_B;
    totalTargetWeight_g = targetWeight_A_g + targetWeight_B_g;

    // For a 1:0 ratio, explicitly zero the unused component. 
    if (currentRatioB == 0) {
        targetWeight_B_g = 0.0f;
        totalTargetWeight_g = targetWeight_A_g;
    }
    Serial.print("Recalc: totalVol="); Serial.print(targetVol_ml);
    Serial.print(" ml, ratio "); Serial.print(currentRatioA); Serial.print(":"); Serial.print(currentRatioB);
    Serial.print(", targets -> A="); Serial.print(targetWeight_A_g);
    Serial.print("g, B="); Serial.println(targetWeight_B_g);
}

// ----- PUMP START FUNCTIONS -----
/**
 * @brief Prepares and starts pouring component A.
 *
 * If the target for A is zero, jumps straight to stage B or finishes the
 * cycle; otherwise tares the scale, resets the weight counters and ramps
 * pump A smoothly from MOT_MIN_SPEED to MOT_MAX_SPEED.
 */
void startPourA() {
    if (targetWeight_A_g <= TARGET_EPSILON_G) {
        Serial.println("Component A volume is zero, skipping to B");
        if (targetWeight_B_g <= TARGET_EPSILON_G) {
            finishAll();
        } else {
            currentState = STATE_POUR_B;
            startPourB();
        }
        return;
    }
    // Non-blocking tare: take one fresh conversion as the new zero offset.
    // Falls back to the blocking tare only if the converter is not ready.
    if (scale.is_ready()) {
        scale.set_offset(scale.read());
    } else {
        scale.tare(5);
    }
    lastWeight_g = 0.0f;
    baseWeightForB_g = 0.0f;
    stageStartTime = millis();
    for (uint8_t i = MOT_MIN_SPEED; i < MOT_MAX_SPEED; i++) {
        pumps.setSpeedA(i);
        pumps.forwardA();
        delay(2);
    }
    Serial.println("Started A");
}

/**
 * @brief Starts pouring component B.
 *
 * If the target for B is zero, finishes the cycle; otherwise records the
 * stage start time and ramps pump B smoothly from MOT_MIN_SPEED to
 * MOT_MAX_SPEED.
 */
void startPourB() {
    if (targetWeight_B_g <= TARGET_EPSILON_G) {
        finishAll();
        return;
    }
    stageStartTime = millis();
    for (uint8_t i = MOT_MIN_SPEED; i < MOT_MAX_SPEED; i++) {
        pumps.setSpeedB(i);
        pumps.forwardB();
        delay(2);                 // same delay as A, for an identical ramp-up
    }
    Serial.println("Started B");
}

/**
 * @brief Performs an emergency stop and puts the state machine into the error state.
 *
 * Stops both pumps and cancels a pending end-of-cycle screen return; on
 * first entry into the error state it records the entry time, loads the
 * first screen and turns the strip red.
 */
void emergencyStop() {
    pumps.stop();
    finishScreenAtMs = 0;   // cancel a pending end-of-cycle screen return
    if (currentState != STATE_ERROR) {
        currentState = STATE_ERROR;
        errorEnterTime = millis();
        lv_screen_load_anim(ui_Screen1, LV_SCR_LOAD_ANIM_FADE_IN, 500, 0, false);
        crossFade(CRGB::PeachPuff, CRGB::Red);
    }
}

/**
 * @brief Finishes the pour stage of component A and moves on to stage B.
 *
 * Stops pump A, stores the gained weight in baseWeightForB_g, then either
 * finishes the cycle (if component B is not needed) or starts pouring B.
 */
void finishPourA() {
    pumps.stopA();
    Serial.print("A weight = ");
    Serial.println(lastWeight_g);
    baseWeightForB_g = lastWeight_g;   // remember the weight at which A stopped

    if (targetWeight_B_g <= TARGET_EPSILON_G) {
        finishAll();
    } else {
        currentState = STATE_POUR_B;
        startPourB();
    }
}

/**
 * @brief Finishes the pour stage of component B and ends the dosing cycle.
 *
 * Stops pump B, prints the weight added during stage B and the total
 * weight, then finishes the cycle.
 */
void finishPourB() {
    pumps.stopB();
    float addedWeight = lastWeight_g - baseWeightForB_g;
    Serial.print("B weight = ");
    Serial.println(addedWeight);
    Serial.print("Total weight = ");
    Serial.println(lastWeight_g);
    Serial.println("!!!-----END  CYCLE-----!!!");
    finishAll();
}

/**
 * @brief Finishes the dosing cycle.
 *
 * Stops both pumps, returns the state machine to STATE_READY, turns the
 * strip green, and schedules the return to the first screen and the fade
 * back to the background color after a 2 s pause (executed non-blocking
 * from loop()).
 */
void finishAll() {
    pumps.stop();
    currentState = STATE_READY;
    crossFade(CRGB::PeachPuff, CRGB::Green);
    // Schedule the return to the first screen and the fade back to the
    // background color after the end-of-cycle pause (non-blocking
    // replacement of a blocking delay; handled in loop()).
    finishScreenAtMs = millis() + END_OF_CYCLE_PAUSE_MS;
}

