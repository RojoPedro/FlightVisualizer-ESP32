// Flight Visualizer ESP32 — Main Firmware
// Target hardware: Makerfabs MaTouch MTE21R0 (ESP32-S3 + 2.1" 480x480 ST7701 round RGB TFT + rotary encoder + touch)
// Note: Set Arduino IDE Sketchbook location to the parent `Tesi2/` folder so local libraries resolve cleanly.

#include <Arduino.h>
#include <Wire.h>
#include <Arduino_GFX_Library.h>
#include <lvgl.h>
#include <ui.h>
#include "touch.h"

// ---------------------------------------------------------------------------
// Hardware & Display Configuration
// ---------------------------------------------------------------------------

enum BoardConstants : int {
    LVGL_BUFFER_RATIO = 10,
    I2C_SDA_PIN       = 17,
    I2C_SCL_PIN       = 18,
    TOUCH_RST_PIN     = -1,
    TOUCH_IRQ_PIN     = -1,
    TFT_BL_PIN        = 38,
    BUTTON_PIN        = 14,
    ENCODER_CLK_PIN   = 13,
    ENCODER_DT_PIN    = 10
};

static constexpr uint16_t kScreenWidth = 480;
static constexpr uint16_t kScreenHeight = 480;
static constexpr size_t kScreenBufferPixels = (kScreenWidth * kScreenHeight) / LVGL_BUFFER_RATIO;
static constexpr unsigned long kButtonDebounceMs = 50;
static constexpr uint32_t kLvglTaskStackBytes = 20480;
static constexpr UBaseType_t kLvglTaskPriority = 3;
static constexpr BaseType_t kLvglTaskCore = 0;
static constexpr TickType_t kLvglMutexTimeoutTicks = pdMS_TO_TICKS(50);

static lv_color_t g_lvglDrawBuffer[kScreenBufferPixels];

Arduino_ESP32RGBPanel *g_rgbBus = new Arduino_ESP32RGBPanel(
    1 /* CS */, 46 /* SCK */, 0 /* SDA */,
    2 /* DE */, 42 /* VSYNC */, 3 /* HSYNC */, 45 /* PCLK */,
    11 /* R0 */, 15 /* R1 */, 12 /* R2 */, 16 /* R3 */, 21 /* R4 */,
    39 /* G0 */, 7 /* G1 */, 47 /* G2 */, 8 /* G3 */, 48 /* G4 */, 9 /* G5 */,
    4 /* B0 */, 41 /* B1 */, 5 /* B2 */, 40 /* B3 */, 6 /* B4 */
);

Arduino_ST7701_RGBPanel *g_display = new Arduino_ST7701_RGBPanel(
    g_rgbBus, GFX_NOT_DEFINED /* RST */, 0 /* rotation */,
    false /* IPS */, kScreenWidth, kScreenHeight,
    st7701_type5_init_operations, sizeof(st7701_type5_init_operations),
    true /* BGR */,
    10 /* hsync_front_porch */, 8 /* hsync_pulse_width */, 50 /* hsync_back_porch */,
    10 /* vsync_front_porch */, 8 /* vsync_pulse_width */, 20 /* vsync_back_porch */
);

// ---------------------------------------------------------------------------
// Shared Telemetry & Runtime State
// ---------------------------------------------------------------------------

struct FlightTelemetry {
    int waterTemp = 60;
    int oilTemp = 0;
    int fuelLeft = 28;
    int gearPosition = 0; // 0 = UP, 1 = DOWN
};

static FlightTelemetry g_telemetry;
static int g_currentScreen = 0;

// Recursive mutex protecting all LVGL calls across Core 0 (Task_TFT) and Core 1 (loop)
static SemaphoreHandle_t g_lvglMutex = nullptr;

// Rotary encoder state shared with hardware ISR
static volatile int g_encoderCounter = 0;
static volatile int g_encoderPrevState = HIGH;

// Button debounce state
static unsigned long g_lastDebounceMs = 0;
static bool g_buttonPressed = false;

// ---------------------------------------------------------------------------
// Forward Declarations
// ---------------------------------------------------------------------------

void initPins();
void IRAM_ATTR onEncoderInterrupt();
void taskLvglHandler(void *pvParameters);
static uint32_t lvglTickCallback();
void lvglDisplayFlush(lv_display_t *disp, const lv_area_t *area, uint8_t *pixelmap);
void lvglTouchpadRead(lv_indev_t *indevDriver, lv_indev_data_t *data);
void lvglEncoderRead(lv_indev_t *indevDriver, lv_indev_data_t *data);

bool parseFlightDataCsv();
void refreshActiveScreen();
void changeScreen(int screenNumber);
void updateScreen1();
void updateScreen2();
void updateScreen3();
void updateScreen4();
void updatePanelGear(int newPosition);

// ---------------------------------------------------------------------------
// Arduino Lifecycle
// ---------------------------------------------------------------------------

void setup()
{
    USBSerial.begin(115200);

    g_lvglMutex = xSemaphoreCreateRecursiveMutex();
    initPins();
    g_display->begin();

    lv_init();

    lv_display_t *disp = lv_display_create(kScreenWidth, kScreenHeight);
    lv_display_set_buffers(
        disp,
        g_lvglDrawBuffer,
        nullptr,
        kScreenBufferPixels * sizeof(lv_color_t),
        LV_DISPLAY_RENDER_MODE_PARTIAL
    );
    lv_display_set_flush_cb(disp, lvglDisplayFlush);

    lv_indev_t *touchIndev = lv_indev_create();
    lv_indev_set_type(touchIndev, LV_INDEV_TYPE_POINTER);
    lv_indev_set_read_cb(touchIndev, lvglTouchpadRead);

    lv_indev_t *encoderIndev = lv_indev_create();
    lv_indev_set_type(encoderIndev, LV_INDEV_TYPE_ENCODER);
    lv_indev_set_read_cb(encoderIndev, lvglEncoderRead);

    lv_tick_set_cb(lvglTickCallback);

    ui_init();
    USBSerial.println(F("Flight Visualizer initialized"));

    xTaskCreatePinnedToCore(
        taskLvglHandler,
        "Task_TFT",
        kLvglTaskStackBytes,
        nullptr,
        kLvglTaskPriority,
        nullptr,
        kLvglTaskCore
    );
}

void loop()
{
    if (parseFlightDataCsv())
    {
        refreshActiveScreen();
    }
    delay(100);
}

// ---------------------------------------------------------------------------
// Serial CSV Telemetry Ingestion
// Expected CSV payload per line: <time_s>,<speed_kmh>,<oil_temp>,<water_temp>
// ---------------------------------------------------------------------------

bool parseFlightDataCsv()
{
    if (USBSerial.available() <= 0)
    {
        return false;
    }

    String line = USBSerial.readStringUntil('\n');
    line.trim();
    if (line.isEmpty())
    {
        return false;
    }

    const int firstComma = line.indexOf(',');
    if (firstComma < 0) return false;

    const int secondComma = line.indexOf(',', firstComma + 1);
    if (secondComma < 0) return false;

    const int thirdComma = line.indexOf(',', secondComma + 1);
    if (thirdComma < 0) return false;

    g_telemetry.oilTemp = line.substring(secondComma + 1, thirdComma).toInt();
    g_telemetry.waterTemp = line.substring(thirdComma + 1).toInt();
    return true;
}

// ---------------------------------------------------------------------------
// Screen Navigation & Widget Updaters (Thread-Safe via g_lvglMutex)
// ---------------------------------------------------------------------------

static bool lockLvgl()
{
    return (g_lvglMutex != nullptr) &&
           (xSemaphoreTakeRecursive(g_lvglMutex, kLvglMutexTimeoutTicks) == pdTRUE);
}

static void unlockLvgl()
{
    if (g_lvglMutex != nullptr)
    {
        xSemaphoreGiveRecursive(g_lvglMutex);
    }
}

void refreshActiveScreen()
{
    if (!lockLvgl())
    {
        return;
    }

    switch (g_currentScreen)
    {
        case 1:
            updateScreen1();
            break;
        case 2:
            updateScreen2();
            break;
        case 3:
            updateScreen3();
            break;
        case 4:
            updateScreen4();
            break;
        default:
            break;
    }

    unlockLvgl();
}

void changeScreen(int screenNumber)
{
    if (!lockLvgl())
    {
        return;
    }

    switch (screenNumber)
    {
        case 1:
            lv_scr_load(ui_Screen1);
            g_currentScreen = 1;
            break;
        case 2:
            lv_scr_load(ui_Screen2);
            g_currentScreen = 2;
            break;
        case 3:
            lv_scr_load(ui_Screen3);
            g_currentScreen = 3;
            break;
        case 4:
            lv_scr_load(ui_Screen4);
            g_currentScreen = 4;
            break;
        default:
            break;
    }

    unlockLvgl();
}

void updateScreen1()
{
    lv_arc_set_value(ui_ArcWater, g_telemetry.waterTemp);
    lv_arc_set_value(ui_ArcOil, g_telemetry.oilTemp);
}

void updateScreen2()
{
    lv_arc_set_value(ui_ArcFuelLeft, g_telemetry.fuelLeft);
}

void updateScreen3()
{
    updatePanelGear(g_telemetry.gearPosition);
}

void updateScreen4()
{
    // Reserved for additional flight instruments
}

// Reusable LVGL instrument helpers
void updateWater(int newValue)
{
    lv_arc_set_value(ui_ArcWater, newValue);
    lv_label_set_text_fmt(ui_LabelWaterValue, "%d°", newValue);
}

void updateOil(int newValue)
{
    lv_arc_set_value(ui_ArcOil, newValue);
    lv_label_set_text_fmt(ui_LabelOilValue, "%d°", newValue);
}

void updateFuelPressure(float newValue)
{
    const int barValue = static_cast<int>(newValue);
    lv_bar_set_value(ui_BarFuelPressure, barValue, LV_ANIM_ON);
    lv_label_set_text_fmt(ui_LabelFuelPressureValue, "%d", barValue);
}

void updateArcFuelRight(int newValue)
{
    lv_arc_set_value(ui_ArcFuelRight, newValue);
    lv_label_set_text_fmt(ui_LabelRightValue, "%d", newValue);
}

void updateArcFuelLeft(int newValue)
{
    lv_arc_set_value(ui_ArcFuelLeft, newValue);
    lv_label_set_text_fmt(ui_LabelLeftValue, "%d", newValue);
}

void updateFlap(int newValue)
{
    lv_arc_set_value(ui_ArcFlap, newValue);
    lv_arc_set_value(ui_ArcFlapAngle, newValue);
    lv_label_set_text_fmt(ui_LabelPositionValue, "%d", newValue);
}

void updateSpeed(int newValue)
{
    lv_arc_set_value(ui_ArcSpeed, newValue);
    lv_label_set_text_fmt(ui_LabelSpeedValue, "%d", newValue);
}

void updatePanelGear(int newPosition)
{
    if (newPosition == 0)
    {
        lv_obj_set_style_bg_color(ui_PanelGearColor, lv_color_hex(0x00FF00), 0);
        lv_label_set_text_fmt(ui_LabelFlapDown, "UP");
    }
    else if (newPosition == 1)
    {
        lv_obj_set_style_bg_color(ui_PanelGearColor, lv_color_hex(0xFF0000), 0);
        lv_label_set_text_fmt(ui_LabelFlapDown, "DOWN");
    }
}

void updateSpeed1(int newValue)
{
    lv_label_set_text_fmt(ui_LabelSpeedValue1, "%d", newValue);
    lv_arc_set_value(ui_ArcSpeed1, newValue);
}

void updateAltitudeValue(int newValue)
{
    lv_label_set_text_fmt(ui_LabelAltitudeValue, "%d", newValue);
}

void updateQNHValue(int newValue)
{
    lv_label_set_text_fmt(ui_LabelQNHValue, "%d", newValue);
}

// ---------------------------------------------------------------------------
// FreeRTOS Task & Hardware / LVGL Driver Callbacks
// ---------------------------------------------------------------------------

void taskLvglHandler(void *pvParameters)
{
    (void)pvParameters;
    while (true)
    {
        if (lockLvgl())
        {
            lv_timer_handler();
            unlockLvgl();
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

static uint32_t lvglTickCallback()
{
    return millis();
}

void initPins()
{
    pinMode(TFT_BL_PIN, OUTPUT);
    digitalWrite(TFT_BL_PIN, HIGH);

    pinMode(BUTTON_PIN, INPUT_PULLUP);
    pinMode(ENCODER_CLK_PIN, INPUT_PULLUP);
    pinMode(ENCODER_DT_PIN, INPUT_PULLUP);

    g_encoderPrevState = digitalRead(ENCODER_CLK_PIN);
    attachInterrupt(ENCODER_CLK_PIN, onEncoderInterrupt, CHANGE);

    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
}

void lvglDisplayFlush(lv_display_t *disp, const lv_area_t *area, uint8_t *pixelmap)
{
    const uint32_t width = static_cast<uint32_t>(area->x2 - area->x1 + 1);
    const uint32_t height = static_cast<uint32_t>(area->y2 - area->y1 + 1);

    g_display->draw16bitRGBBitmap(area->x1, area->y1, reinterpret_cast<uint16_t *>(pixelmap), width, height);
    lv_disp_flush_ready(disp);
}

void lvglTouchpadRead(lv_indev_t *indevDriver, lv_indev_data_t *data)
{
    (void)indevDriver;
    int touchX = 0;
    int touchY = 0;

    if (read_touch(&touchX, &touchY) == 1)
    {
        data->state = LV_INDEV_STATE_PR;
        data->point.x = static_cast<uint16_t>(touchX);
        data->point.y = static_cast<uint16_t>(touchY);
    }
    else
    {
        data->state = LV_INDEV_STATE_REL;
    }
}

void lvglEncoderRead(lv_indev_t *indevDriver, lv_indev_data_t *data)
{
    (void)indevDriver;
    (void)data;

    static int lastButtonState = HIGH;
    const int buttonState = digitalRead(BUTTON_PIN);

    if (buttonState != lastButtonState)
    {
        g_lastDebounceMs = millis();
    }

    if ((millis() - g_lastDebounceMs) > kButtonDebounceMs)
    {
        if (buttonState == LOW && !g_buttonPressed)
        {
            g_buttonPressed = true;
        }
        else if (buttonState == HIGH && g_buttonPressed)
        {
            g_buttonPressed = false;
            g_currentScreen = (g_currentScreen >= 4) ? 1 : (g_currentScreen + 1);
            changeScreen(g_currentScreen);
        }
    }

    lastButtonState = buttonState;
}

void IRAM_ATTR onEncoderInterrupt()
{
    const int currentState = digitalRead(ENCODER_CLK_PIN);
    if (currentState != g_encoderPrevState)
    {
        if (digitalRead(ENCODER_DT_PIN) == currentState)
        {
            g_encoderCounter = g_encoderCounter + 1;
        }
        else
        {
            g_encoderCounter = g_encoderCounter - 1;
        }
    }
    g_encoderPrevState = currentState;
}

// ---------------------------------------------------------------------------
// SquareLine Studio LVGL Event Callbacks (declared extern "C" in ui_events.h)
// ---------------------------------------------------------------------------

void changeScreenTo0(lv_event_t *e) { (void)e; g_currentScreen = 0; }
void changeScreenTo1(lv_event_t *e) { (void)e; g_currentScreen = 1; }
void changeScreenTo2(lv_event_t *e) { (void)e; g_currentScreen = 2; }
void changeScreenTo3(lv_event_t *e) { (void)e; g_currentScreen = 3; }
void changeScreenTo4(lv_event_t *e) { (void)e; g_currentScreen = 4; }
