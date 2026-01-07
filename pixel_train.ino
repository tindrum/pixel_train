// ============================================================================
// ESP32-C3 PIXEL TRAIN -  Display low-pixel images on NeoPixel LEDs
// ============================================================================
// This sketch displays NeoPixels on a Christmas Train decoration.
// Uses the ESP32C3 or similar parts as the microcontroller.
//
// Key Features:
// - Drives two strings: one image display, one effects string
// - Global auto-gain for overall brightness adaptation
// - WiFi web interface for remote mode control
// - Multiple effects: Off, Cycler, &c
// - Visual feedback on mode changes (1-second red display)
// ============================================================================


#include <Arduino.h>          // Core Arduino framework for ESP32-C3
#include <Adafruit_NeoPixel.h> // Library for controlling WS2812/NeoPixel LEDs
#include <math.h>              // Math functions (log, sqrt, erf, pow, etc.)+
#include <WiFi.h>              // ESP32 WiFi library
#include <WebServer.h>         // ESP32 WebServer library for HTTP interface
#include <EEPROM.h>            // ESP32 EEPROM library for persistent storage
#include <ESPmDNS.h>            // mDNS library (required by ArduinoOTA for network discovery)
#include <ArduinoOTA.h>        // ESP32 OTA library for over-the-air updates from Arduino IDE
#include <Update.h>            // ESP32 Update library for firmware updates (used by web OTA)
#include <esp_system.h>        // Access to ESP-specific system utilities (chip ID, etc.)
#include "incbin.h"             // Ability to link in text files

// ============================================================================
// MARK: CONFIGURATION CONSTANTS
// ============================================================================

// ------------------------------
// NeoPixel config
// ------------------------------
// These define the physical LED strip configuration
#define COLOR_PIN       18        // GPIO pin 9: data line to NeoPixel strip 
                                  // This is where the digital signal controlling COLOR WALL
#define EFFECTS_PIN     8        // GPIO pin 7 : data line for simpler effects string
#define MAX_COLOR_PIXELS    280   // Maximum supported LEDs (for memory allocation)
                                  // for COLOR wall (33x21)
#define MAX_EFFECTS_PIXELS  108   // Mex supported LEDs for effects string (Train uses 728)

uint16_t totalColorPixelCount = 280;   // Actual LEDs connected for video wall (1-500, user configurable)
uint16_t totalEffectsPixelCount = 108;   // Actual LEDs connected for effects string (1-500, user configurable)



// Global brightness control (0-255, applied to all modes)
// This is a master brightness control that scales all LED outputs
uint8_t globalBrightness = 255;  // Default: full brightness (255 = 100%)


// ------------------------------
// LED mapping config
// ------------------------------
// Gamma correction compensates for how human eyes perceive brightness.
// LED brightness is linear (2x voltage = 2x brightness), but human vision
// is logarithmic (we perceive 2x brightness as less than 2x difference).
// Gamma correction makes the visual response feel more "natural" and gives
// better dynamic range in the lower brightness levels.
const float LED_GAMMA = 2.0f;         // Gamma correction exponent for LED brightness
                                       // pow(brightness, 2.0) makes lower values brighter
                                       // This matches human eye response (roughly gamma 2.2)
                                       // Higher = more correction, brighter low levels
                                       // Lower = less correction, more linear response
                                       // 2.0 is a good balance for visual perception



// ------------------------------
// Effects Defines
// ------------------------------
#define NUM_BANDS 5

// ------------------------------
// MARK: WiFi config
// ------------------------------
#define WIFI_SSID "Ferenginar"
#define WIFI_PASSWORD "nxtutn4upn6"
#define HOSTNAME_BASE "vminiTrain"
String deviceHostname = HOSTNAME_BASE;  // Initialized to base, replaced with unique suffix at runtime

// ------------------------------
// MARK: Mode definitions
// ------------------------------
// Enumeration of available modes
enum Mode {
  MODE_OFF,                // All LEDs off
  MODE_CYCLER,             // Color chasing cycler
  MODE_PIXEL_CHASE,        // Pixel chase: cycles through LEDs one at a time
  MODE_TRAIN_WHEELS,       // Wheel animation of train
  MODE_PIXEL_IMAGE,        // Pixel image: set pixel grid to approximation of image file
  MODE_SINGLE_COLOR,       // Single solid color across all LEDs
  // Future expansion modes:
  // MODE_COLOR_WHEEL, MODE_PASTEL_RAINBOW
};

// Forward declarations for functions used before they're defined
bool isModeActive(Mode mode);
void switchMode(Mode newMode);
void activateModeDirect(Mode mode);
void saveSettings();
void modeSingleColor();
void modePixelImage();
void modeTrainWheels();
void processCyclerBasicParams();
void processCyclerGradientParams();
void processCyclerGradientColors();

// Mode switching feedback
#define MODE_SWITCH_RED_DURATION_MS 1000  // 1 second of red feedback on mode change

// ------------------------------
// Button config
// ------------------------------
#define BUTTON_PIN 7  // GPIO 10: Physical button for mode cycling
                       // Button connects to GND, uses internal pull-up
                       // Pressing button pulls pin LOW (FALLING edge)
#define BUTTON_DEBOUNCE_MS 1000  // Button debounce time (increased to 1000ms for better stability)

// ------------------------------
// Magic number constants
// ------------------------------
#define MAPPING_FLASH_ON_MS 100       // 100ms bright flash
#define MAPPING_FLASH_OFF_MS 650      // 650ms dark period
#define MAPPING_FLASH_CYCLES 20       // ~15s total flashing per LED
#define TEST_LED_BRIGHTNESS 40  // Brightness for startup test (0-255)
#define TEST_LED_DELAY_MS 1500  // Duration of startup test in milliseconds
#define SERIAL_INIT_DELAY_MS 1000  // Delay for Serial initialization
#define LED_SELF_TEST_RED 40  // Red component for LED self-test
#define LED_SELF_TEST_GREEN 0  // Green component for LED self-test
#define LED_SELF_TEST_BLUE 0  // Blue component for LED self-test

// ------------------------------
// Debug flags
// ------------------------------
// These control optional Serial output for debugging and tuning.
// Set to 1 to enable, 0 to disable. Debug output can slow down processing.
#define DEBUG_RAW_SAMPLES  0  // Enable to print raw audio sample statistics
                               // Shows min/max/average of first 8 samples per frame
                               // Useful for checking if microphone is working and signal levels
#define DEBUG_BAND_LEVELS  0  // Enable to print bandLevel[] values for each band
                               // Shows the 0..1 level for each frequency band after auto-EQ
                               // Useful for tuning band centers/widths and seeing band response
#define DEBUG_AUTO_GAIN    0  // Enable to print auto-gain state (average level, EMA, gain)
                               // Shows how the global auto-gain is adapting
                               // Useful for tuning TARGET_MEAN_LEVEL and EMA_ALPHA
#define DEBUG_FRAME_COUNT  100  // How often to print debug info (every N frames)
                                 // Higher = less frequent output, less CPU overhead
                                 // Lower = more frequent output, more CPU overhead
                                 // 100 frames @ ~62 FPS = ~1.6 seconds between prints

// ============================================================================
// MARK: GLOBAL VARIABLES
// ============================================================================
// These variables persist across loop() iterations and store the system state.

// NeoPixel color order mode
enum ColorOrderMode {
  COLOR_ORDER_GRB,  // Green-Red-Blue (default for WS2812)
  COLOR_ORDER_RGB   // Red-Green-Blue (for some alternate strips)
};
ColorOrderMode pixelColorOrder = COLOR_ORDER_GRB;  // Default: GRB

// NeoPixel library object - will be reinitialized when color order changes
Adafruit_NeoPixel* colorPixels = nullptr;
Adafruit_NeoPixel* effectsPixels = nullptr;



// Mode management
Mode currentMode = MODE_OFF;  // Current active mode
Mode pendingMode = MODE_OFF;   // Mode to switch to after red feedback
unsigned long modeSwitchTime = 0;  // Timestamp when mode switch was requested
bool modeSwitching = false;   // True when showing red feedback during mode switch

// Mapping mode state (for VpixelMapper iOS app)
bool isMappingMode = false;
int mappingCurrentIndex = -1;
int mappingTotalCount = 0;
Mode previousMode = MODE_OFF;
bool mappingFlashActive = false;
bool mappingFlashLEDState = false;
unsigned long mappingFlashLastChange = 0;
int mappingFlashCyclesRemaining = 0;

// Web server
WebServer server(80);  // HTTP server on port 80

// === ULTIMATE CYCLER GLOBALS ===
uint32_t cyclerTimeBase = 0;  // Master animation time base
uint8_t  cyclerSpeed     = 50;    // 25–150, milliseconds per update (higher = slower)
uint8_t  cyclerDensity   = 80;    // 10–200 → how stretched/compressed the rainbow is
int8_t   cyclerDirection  = 1;    // 1 or -1
uint8_t  cyclerStyle      = 0;    // 0=pastel sine (old), 1=vibrant primary, 2=theater chase, 3=strobe, 4=custom gradient

// Custom gradient mode variables
uint8_t  cyclerGradientNumColors = 2;  // 2-5 colors
uint8_t  cyclerGradientPixelsPerSegment = 8;  // 0-20 pixels per gradient segment
uint8_t  cyclerGradientColors[5][3] = {  // RGB for 5 colors
  {128, 0, 0},    // Color 0: Red (default)
  {0, 0, 0},  // Color 1: Black (default)
  {0, 128, 0},    // Color 2: Green (default)
  {0, 0, 0},    // Color 3: Black (default)
  {255, 0, 255}   // Color 4: Magenta (default)
};

const uint8_t GRADIENT_BLEND_HSV = 0;
const uint8_t GRADIENT_BLEND_RGB = 1;
uint8_t  cyclerGradientBlendMode = GRADIENT_BLEND_RGB;  // 0 = HSV, 1 = RGB linear

// Cycler mode pixel count
int cyclerPixels = 100;  // Number of pixels to use in cycler mode (1-totalPixelCount, default: all)

// Single color mode state - default 50% Magenta
uint8_t singleColorR = 128;  // Red component (0-255)
uint8_t singleColorG = 0;    // Green component (0-255)
uint8_t singleColorB = 128;    // Blue component (0-255)
int singleColorPixels = 180;  // Number of pixels to use in single color mode (1-totalPixelCount, default: all)
int singleEffectsPixels = 75;  // Number of pixels to use in single color mode (1-totalPixelCount, default: all)
int webcolorpixels = 40;
int webeffectspixels = 20;

// Button interrupt state
volatile bool g_buttonPressed = false;  // Flag set by ISR when button is pressed
volatile unsigned long g_lastInterruptMs = 0;  // Last interrupt time for debouncing


// Pixel chase mode state
int pixelChaseCurrentIndex = 0;  // Current LED being lit (0 to pixelChasePixelCount-1)
uint8_t pixelChaseSpeed = 50;  // Delay in milliseconds (25-150, default: 50ms)
uint8_t pixelChaseR = 0;  // Red component (0-255, default: 0)
uint8_t pixelChaseG = 255;  // Green component (0-255, default: 255 for green)
uint8_t pixelChaseB = 0;  // Blue component (0-255, default: 0)
int pixelChasePixelCount = 10;  // Number of pixels to cycle through (1-totalPixelCount, default: 10)

// Train Wheel mode state
// === ULTIMATE WHEEL GLOBALS ===
uint32_t trainWheelTimeBase = 0;  // Master animation time base
uint8_t trainWheelSpeed = 30; // 25–150, milliseconds per update (higher = slower)

// Train Wheel mode state
uint8_t trainWheelR = 55;      // Train wheels have a color
uint8_t trainWheelG = 55;
uint8_t trainWheelB = 75;

uint8_t trainSmokeR = 75;      // TRain smoke has a color
uint8_t trainSmokeG = 55;
uint8_t trainSmokeB = 55;

uint8_t  trainWheelColors[9][3] = {  // RGB for 5 colors
  {128, 180, 180},    // Color 0: Red (default)
  {118, 130, 130},  // Color 1: Black (default)
  {108, 100, 100},    // Color 2: Green (default)
  {98, 70, 70},    // Color 3: Black (default)
  {88, 50, 50},   // Color 4: Magenta (default)
  {78, 35, 35},    // Color 0: Red (default)
  {68, 20, 20},    // Color 0: Red (default)
  {58, 15, 15},    // Color 0: Red (default)
  {48, 12, 12},    // Color 0: Red (default)
};

uint8_t trainWheelColor[3] = { 55, 55, 75 };

uint8_t  trainSmokeColors[5][3] = {  // RGB for 5 colors
  {128, 0, 0},    // Color 0: Red (default)
  {0, 0, 0},  // Color 1: Black (default)
  {0, 128, 0},    // Color 2: Green (default)
  {0, 0, 0},    // Color 3: Black (default)
  {255, 0, 255}   // Color 4: Magenta (default)
};

uint8_t trainSmokeColor[3] = { 75, 55, 55 };


// MARK: Pixel Image data
int desertColumns = 33;
int desertRows = 21;
const int desert[] = {
	7, 0, 144,	7, 0, 144,	7, 0, 144,	7, 0, 144,	7, 0, 144,	7, 0, 144,	7, 0, 144,	7, 0, 144,	7, 0, 144,	7, 0, 144,	7, 0, 144,	7, 0, 144,	7, 0, 144,	10, 3, 146,	9, 2, 146,	19, 13, 151,	24, 18, 154,	16, 10, 150,	10, 3, 146,	7, 0, 144,	7, 0, 144,	7, 0, 144,	7, 0, 144,	7, 0, 144,	7, 0, 144,	7, 0, 144,	8, 1, 144,	8, 1, 144,	8, 1, 145,	8, 1, 145,	7, 0, 144,	7, 0, 144,	7, 0, 144,
	12, 7, 165,	8, 1, 147,	7, 0, 144,	7, 0, 144,	7, 0, 144,	7, 0, 144,	7, 0, 144,	7, 0, 144,	7, 0, 144,	7, 0, 144,	7, 0, 144,	7, 0, 144,	39, 33, 164,	95, 93, 200,	170, 172, 245,	191, 193, 254,	187, 188, 254,	154, 154, 238,	41, 36, 166,	7, 0, 144,	7, 0, 144,	7, 0, 145,	7, 0, 145,	35, 30, 159,	56, 51, 169,	62, 57, 177,	109, 107, 209,	137, 136, 227,	126, 125, 220,	71, 68, 188,	26, 20, 164,	12, 6, 164,	13, 7, 167,
	35,  35, 253,	34, 34, 250,	32, 32, 242,	29, 28, 231,	26, 25, 221,	24, 21, 210,	22, 19, 204,	18, 15, 189,	23, 20, 207,	19, 16, 193,	14, 8, 170,	17, 12, 173,	100, 98, 212,	200, 201, 252,	236, 236, 255,	239, 239, 255,	229, 229, 255,	190, 191, 255,	74, 73, 217,	25, 23, 216,	30, 30, 236,	32, 33, 245,	33, 33, 246,	173, 173, 253,	239, 239, 255,	239, 239, 255,	239, 239, 255,	239, 239, 255,	239, 239, 255,	216, 217, 255,	93, 94, 249,	35, 36, 253,	35, 36, 255,
	35,  36, 255,	35, 36, 255,	35, 36, 255,	35, 36, 255,	35, 36, 254,	34, 35, 252,	34, 35, 252,	35, 35, 253,	35, 36, 255,	35, 36, 255,	35, 36, 255,	37, 38, 252,	113, 114, 252,	219, 220, 255,	240, 240, 255,	240, 240, 255,	238, 238, 255,	194, 194, 255,	63, 64, 255,	35, 36, 255,	35, 36, 255,	35, 36, 255,	36, 37, 255,	219, 219, 255,	240, 240, 255,	240, 240, 255,	240, 240, 255,	240, 240, 255,	240, 240, 255,	237, 237, 255,	118, 119, 255,	38, 39, 255,	35, 36, 255,
	35,  36, 255,	35, 36, 255,	35, 36, 255,	35, 36, 255,	35, 36, 255,	35, 36, 255,	35, 36, 255,	35, 36, 255,	35, 36, 255,	35, 36, 255,	35, 36, 255,	35, 36, 255,	65, 66, 255,	172, 173, 255,	233, 233, 255,	234, 234, 255,	218, 218, 255,	133, 135, 255,	36, 37, 255,	35, 36, 255,	35, 36, 255,	35, 36, 255,	35, 36, 255,	131, 132, 255,	222, 222, 255,	239, 239, 255,	240, 240, 255,	240, 240, 255,	240, 240, 255,	217, 217, 255,	72, 73, 255,	35, 36, 255,	35, 36, 255,
	35,  36, 255,	35, 36, 255,	35, 36, 255,	35, 36, 255,	35, 36, 255,	35, 36, 255,	35, 36, 255,	35, 36, 255,	36, 37, 254,	56, 51, 236,	70, 61, 222,	71, 62, 221,	64, 57, 227,	62, 56, 231,	101, 101, 248,	100, 101, 254,	60, 61, 255,	39, 40, 255,	35, 36, 255,	35, 36, 255,	35, 36, 255,	74, 63, 218,	129, 102, 167,	126, 100, 170,	69, 60, 224,	47, 48, 255,	89, 90, 255,	107, 108, 255,	104, 104, 255,	59, 60, 255,	35, 36, 255,	35, 36, 255,	35, 36, 255,
	35,  36, 255,	35, 36, 255,	35, 36, 255,	35, 36, 255,	35, 36, 255,	35, 36, 255,	40, 40, 250,	81, 68, 212,	148, 116, 149,	220, 166, 81,	248, 186, 54,	254, 190, 49,	253, 190, 50,	237, 178, 65,	210, 156, 82,	166, 123, 115,	135, 101, 144,	88, 71, 201,	70, 60, 223,	57, 52, 234,	77, 66, 215,	173, 133, 125,	235, 177, 67,	234, 176, 67,	164, 127, 133,	68, 59, 224,	36, 37, 255,	35, 36, 255,	36, 37, 255,	35, 36, 255,	35, 36, 255,	35, 36, 255,	35, 36, 255,
	35,  36, 255,	35, 36, 255,	35, 36, 255,	35, 36, 255,	39, 39, 251,	70, 60, 223,	164, 126, 133,	237, 178, 63,	254, 190, 48,	255, 191, 48,	255, 191, 48,	255, 191, 48,	255, 191, 48,	254, 188, 40,	252, 178, 18,	249, 172, 6,	250, 173, 7,	251, 180, 23,	251, 186, 47,	237, 178, 65,	204, 156, 96,	218, 165, 83,	246, 185, 57,	246, 184, 57,	195, 149, 104,	89, 74, 204,	35, 36, 255,	35, 36, 255,	35, 36, 255,	35, 36, 255,	35, 36, 255,	35, 36, 255,	35, 36, 255,
	35,  36, 255,	35, 36, 255,	35, 36, 255,	53, 49, 238,	120, 96, 175,	216, 163, 83,	251, 182, 30,	251, 179, 20,	253, 182, 28,	255, 190, 46,	255, 191, 48,	255, 191, 48,	255, 191, 48,	253, 183, 30,	250, 173, 6,	249, 170, 0,	249, 170, 0,	250, 173, 7,	253, 184, 34,	255, 191, 48,	254, 190, 49,	251, 188, 52,	250, 186, 50,	246, 182, 51,	192, 145, 101,	83, 69, 209,	36, 37, 254,	35, 36, 255,	35, 36, 255,	35, 36, 255,	35, 36, 255,	35, 36, 255,	35, 36, 255,
	35,  36, 255,	38, 38, 253,	75, 64, 218,	175, 134, 123,	245, 184, 58,	253, 183, 30,	249, 171, 2,	249, 170, 0,	249, 171, 2,	253, 183, 29,	255, 191, 48,	255, 191, 48,	255, 191, 48,	253, 183, 29,	249, 172, 4,	249, 170, 0,	249, 170, 0,	249, 172, 4,	252, 183, 28,	255, 191, 48,	255, 191, 48,	255, 190, 46,	253, 184, 33,	251, 178, 20,	249, 176, 23,	223, 164, 64,	164, 126, 131,	91, 76, 202,	58, 52, 233,	46, 44, 244,	38, 38, 252,	35, 36, 255,	35, 36, 255,
	38,  38, 253,	97, 80, 197,	210, 159, 90,	253, 190, 50,	255, 191, 48,	252, 180, 22,	249, 170, 1,	249, 170, 0,	249, 170, 0,	252, 179, 21,	255, 191, 47,	255, 191, 48,	255, 191, 48,	254, 186, 36,	250, 174, 11,	249, 170, 1,	249, 170, 1,	250, 174, 9,	253, 184, 33,	255, 191, 48,	255, 191, 48,	254, 186, 37,	251, 176, 14,	249, 171, 2,	249, 171, 2,	251, 177, 16,	254, 187, 39,	252, 189, 50,	237, 178, 65,	196, 150, 103,	124, 99, 171,	65, 57, 227,	42, 41, 249,
	82,  69, 211,	221, 167, 80,	254, 190, 49,	255, 191, 48,	255, 191, 48,	253, 184, 32,	250, 172, 4,	249, 171, 1,	249, 171, 3,	253, 183, 31,	255, 191, 48,	255, 191, 48,	255, 191, 48,	255, 190, 45,	253, 183, 30,	251, 176, 14,	251, 176, 13,	252, 181, 26,	254, 189, 43,	255, 191, 48,	255, 191, 48,	253, 185, 35,	250, 175, 11,	249, 170, 1,	249, 170, 1,	251, 176, 13,	254, 186, 37,	255, 191, 48,	255, 191, 48,	255, 191, 48,	249, 187, 54,	208, 158, 92,	125, 99, 171,
	253, 190,  50,	255, 191, 48,	255, 191, 48,	255, 191, 48,	255, 191, 48,	255, 191, 48,	253, 184, 32,	252, 180, 22,	253, 184, 31,	254, 191, 48,	254, 191, 48,	255, 191, 48,	255, 191, 48,	255, 191, 48,	255, 190, 45,	254, 187, 39,	254, 187, 38,	254, 189, 43,	255, 191, 48,	255, 191, 48,	255, 191, 48,	254, 188, 41,	252, 179, 21,	250, 173, 8,	250, 174, 8,	252, 180, 23,	254, 188, 42,	255, 191, 48,	255, 191, 48,	255, 191, 48,	255, 191, 48,	254, 190, 49,	234, 176, 67,
	255, 191,  48,	255, 191, 48,	255, 191, 48,	255, 191, 48,	255, 191, 48,	255, 191, 48,	254, 191, 48,	253, 192, 48,	241, 195, 48,	224, 201, 47,	223, 201, 47,	242, 195, 48,	255, 191, 48,	255, 191, 48,	252, 192, 48,	230, 199, 48,	217, 203, 47,	209, 205, 47,	207, 206, 47,	210, 205, 47,	224, 201, 47,	242, 195, 48,	253, 188, 41,	253, 184, 31,	253, 184, 32,	254, 188, 42,	255, 191, 48,	255, 191, 48,	255, 191, 48,	255, 191, 48,	255, 191, 48,	255, 191, 48,	254, 190, 49,
	255, 191,  48,	255, 191, 48,	255, 191, 48,	255, 191, 48,	255, 191, 48,	253, 192, 48,	227, 200, 47,	161, 220, 46,	72, 248, 44,	52, 254, 44,	51, 254, 44,	72, 247, 44,	147, 224, 46,	229, 199, 48,	109, 236, 45,	59, 251, 44,	50, 254, 44,	48, 255, 44,	48, 255, 44,	49, 255, 44,	59, 251, 44,	105, 237, 45,	187, 212, 47,	239, 196, 48,	254, 191, 48,	255, 191, 48,	255, 191, 48,	255, 191, 48,	255, 191, 48,	255, 191, 48,	255, 191, 48,	255, 191, 48,	255, 191, 48,
	255, 191,  48,	252, 192, 48,	234, 198, 48,	235, 197, 48,	251, 192, 48,	218, 202, 47,	84, 244, 45,	50, 254, 44,	43, 250, 39,	35, 243, 31,	35, 243, 30,	43, 250, 38,	54, 253, 44,	68, 249, 44,	48, 255, 44,	48, 255, 44,	48, 255, 44,	48, 255, 44,	48, 255, 44,	48, 255, 44,	48, 255, 44,	48, 255, 44,	67, 249, 44,	178, 215, 46,	254, 191, 48,	255, 191, 48,	250, 193, 48,	241, 196, 48,	236, 197, 48,	231, 199, 48,	235, 197, 48,	250, 193, 48,	255, 191, 48,
	207, 201,  42,	103, 234, 41,	58, 251, 43,	109, 236, 45,	244, 195, 48,	115, 234, 45,	50, 254, 44,	43, 250, 39,	28, 236, 23,	15, 224, 9,	15, 224, 9,	27, 235, 22,	35, 242, 29,	24, 233, 19,	25, 233, 19,	40, 247, 35,	48, 255, 44,	48, 255, 44,	48, 255, 44,	48, 255, 44,	20, 228, 14,	40, 247, 35,	63, 250, 44,	156, 222, 46,	251, 192, 48,	254, 191, 48,	232, 198, 48,	125, 231, 45,	50, 254, 44,	72, 247, 44,	84, 239, 41,	128, 226, 43,	194, 209, 46,
	15, 219,   5,	18, 225, 11,	40, 247, 35,	48, 255, 44,	107, 237, 45,	50, 254, 44,	48, 255, 44,	38, 246, 33,	18, 227, 12,	8, 217, 1,	7, 216, 1,	17, 226, 11,	23, 232, 17,	11, 219, 4,	11, 220, 4,	32, 239, 26,	48, 255, 44,	48, 255, 44,	48, 255, 44,	20, 228, 14,	8, 217, 1,	11, 219, 4,	43, 246, 35,	88, 243, 45,	169, 218, 46,	190, 211, 47,	149, 224, 46,	68, 249, 44,	48, 255, 44,	44, 251, 40,	21, 229, 15,	16, 222, 7,	19, 219, 6,
	7, 216,   1,	8, 217, 1,	36, 243, 31,	48, 255, 44,	48, 255, 44,	48, 255, 44,	48, 255, 44,	39, 247, 35,	20, 228, 14,	8, 217, 1,	8, 217, 1,	19, 227, 12,	27, 235, 22,	14, 223, 8,	15, 223, 8,	35, 243, 30,	48, 255, 44,	48, 255, 44,	48, 255, 44,	44, 252, 40,	15, 224, 9,	35, 243, 30,	47, 254, 43,	52, 254, 44,	75, 247, 45,	84, 244, 45,	68, 249, 44,	48, 255, 44,	48, 255, 44,	30, 238, 25,	11, 219, 4,	7, 216, 0,	7, 216, 0,
	16, 225,  10,	21, 230, 16,	41, 249, 37,	48, 255, 44,	48, 255, 44,	48, 255, 44,	48, 255, 44,	46, 253, 41,	34, 242, 29,	22, 230, 16,	22, 230, 16,	34, 241, 28,	42, 249, 38,	40, 247, 35,	40, 247, 35,	45, 252, 41,	48, 255, 44,	48, 255, 44,	48, 255, 44,	48, 255, 44,	44, 252, 40,	47, 254, 43,	48, 255, 44,	48, 255, 44,	48, 255, 44,	48, 255, 44,	48, 255, 44,	48, 255, 44,	48, 255, 44,	48, 255, 44,	27, 235, 22,	15, 223, 8,	10, 219, 3,
	48, 255,  44,	48, 255, 44,	48, 255, 44,	48, 255, 44,	48, 255, 44,	48, 255, 44,	48, 255, 44,	48, 255, 44,	46, 253, 41,	42, 249, 37,	41, 249, 37,	45, 252, 41,	48, 255, 44,	48, 255, 44,	48, 255, 44,	48, 255, 44,	48, 255, 44,	48, 255, 44,	48, 255, 44,	48, 255, 44,	48, 255, 44,	48, 255, 44,	48, 255, 44,	48, 255, 44,	48, 255, 44,	48, 255, 44,	48, 255, 44,	48, 255, 44,	48, 255, 44,	48, 255, 44,	48, 255, 44,	46, 253, 42,	45, 252, 41
};

 // MARK: External web page files
INCTXT(WebIndex, "index.html"); // Includes the file
// This will create global variables:
//  const __FlashStringHelper gWebIndexData[];        // NULL-terminated Flash string, pointer to the data
//  const __FlashStringHelper *const gWebIndexEnd;    // Pointer to the end of the data
//  const unsigned int gWebIndexSize;                 // Size of the data in bytes

void clampAllPixelDependentValues(){
if (singleColorPixels < 1) singleColorPixels = 1;
if (singleColorPixels > MAX_COLOR_PIXELS + MAX_EFFECTS_PIXELS) {
	singleColorPixels = MAX_COLOR_PIXELS + MAX_EFFECTS_PIXELS;
	}
}

// Clamp pixel-dependent settings whenever total pixel count changes
void clampColorPixelDependentValues() {
  if (totalColorPixelCount < 1) totalColorPixelCount = 1;
  if (totalColorPixelCount > MAX_COLOR_PIXELS) totalColorPixelCount = MAX_COLOR_PIXELS;

  if (cyclerPixels < 1) cyclerPixels = 1;
  if (cyclerPixels > MAX_COLOR_PIXELS) cyclerPixels = MAX_COLOR_PIXELS;
  
//   if (singleColorPixels < 1) singleColorPixels = 1;
//   if (singleColorPixels > MAX_COLOR_PIXELS) singleColorPixels = MAX_COLOR_PIXELS;
  
  if (pixelChasePixelCount < 1) pixelChasePixelCount = 1;
  if (pixelChasePixelCount > MAX_COLOR_PIXELS) pixelChasePixelCount = MAX_COLOR_PIXELS;
}



// Clamp pixel-dependent settings whenever total pixel count changes
void clampEffectsPixelDependentValues() {
  if (totalEffectsPixelCount < 1) totalEffectsPixelCount = 1;
  if (totalEffectsPixelCount > MAX_EFFECTS_PIXELS) totalEffectsPixelCount = MAX_EFFECTS_PIXELS;

//   if (cyclerPixels < 1) cyclerPixels = 1;
//   if (cyclerPixels > MAX_EFFECTS_PIXELS) cyclerPixels = MAX_EFFECTS_PIXELS;
  
//   if (singleColorPixels < 1) singleColorPixels = 1;
//   if (singleColorPixels > MAX_EFFECTS_PIXELS) singleColorPixels = MAX_EFFECTS_PIXELS;
  
//   if (pixelChasePixelCount < 1) pixelChasePixelCount = 1;
//   if (pixelChasePixelCount > MAX_EFFECTS_PIXELS) pixelChasePixelCount = MAX_EFFECTS_PIXELS;
}

// EEPROM storage addresses (ESP32-C3 has EEPROM emulation)
#define EEPROM_SIZE 512  // Allocate 512 bytes for settings storage
#define EEPROM_MAGIC 0xABCE  // Magic number to verify EEPROM is initialized (changed to force re-init after layout change)
#define EEPROM_ADDR_MAGIC 0  // Address for magic number (2 bytes)
#define EEPROM_ADDR_CURRENT_MODE 2  // Address for current mode (1 byte)
#define EEPROM_ADDR_GLOBAL_BRIGHTNESS 3  // Address for global brightness (1 byte)
#define EEPROM_ADDR_COLOR_ORDER 4  // Address for pixel color order (1 byte)
#define EEPROM_ADDR_BAND_COLORS 5  // Address for band colors (4 bands * 3 RGB = 12 bytes)
#define EEPROM_ADDR_COLOR_ORGAN_CONFIG 17  // Address for color organ config (pixels/channel, repeats, modes)
#define EEPROM_ADDR_CYCLER_CONFIG 22  // Address for cycler config (26 bytes: speed, brightness, pixels(2), style, density, direction, gradientNumColors, gradientPixels, 5 colors × 3 RGB, blend mode)
#define EEPROM_ADDR_SINGLE_COLOR_CONFIG 48  // Address for single color config (RGB, brightness, pixels(2) = 6 bytes)
#define EEPROM_ADDR_RANDOM_COLOR_ORGAN_PIXELS 54  // Address for random color organ pixels (2 bytes)
#define EEPROM_ADDR_PIXEL_CHASE_CONFIG 56  // Address for pixel chase config (speed, R, G, B, pixelCount(2) = 6 bytes)
#define EEPROM_ADDR_TOTAL_COLOR_PIXEL_COUNT 62  // Address for total pixel count (2 bytes, little endian)
#define EEPROM_ADDR_TOTAL_EFFECTS_PIXEL_COUNT 64  // Address for total pixel count (2 bytes, little endian)

// Precomputed sine table for cycler mode (360 values, 0-255 range)
const uint8_t sineTable[360] = {
  127,129,131,134,136,138,140,143,145,147,149,151,154,156,158,160,162,164,166,169,171,173,175,177,179,181,183,185,187,189,191,193,195,196,198,200,
  202,204,205,207,209,211,212,214,216,217,219,220,222,223,225,226,227,229,230,231,233,234,235,236,237,239,240,241,242,243,243,244,245,246,247,248,
  248,249,250,250,251,251,252,252,253,253,253,254,254,254,254,254,254,254,255,254,254,254,254,254,254,254,253,253,253,252,252,251,251,250,250,249,
  248,248,247,246,245,244,243,243,242,241,240,239,237,236,235,234,233,231,230,229,227,226,225,223,222,220,219,217,216,214,212,211,209,207,205,204,
  202,200,198,196,195,193,191,189,187,185,183,181,179,177,175,173,171,169,166,164,162,160,158,156,154,151,149,147,145,143,140,138,136,134,131,129,
  127,125,123,120,118,116,114,111,109,107,105,103,100,98,96,94,92,90,88,85,83,81,79,77,75,73,71,69,67,65,63,61,59,58,56,54,
  52,50,49,47,45,43,42,40,38,37,35,34,32,31,29,28,27,25,24,23,21,20,19,18,17,15,14,13,12,11,11,10,9,8,7,6,
  6,5,4,4,3,3,2,2,1,1,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1,1,1,2,2,3,3,4,4,5,
  6,6,7,8,9,10,11,11,12,13,14,15,17,18,19,20,21,23,24,25,27,28,29,31,32,34,35,37,38,40,42,43,45,47,49,50,
  52,54,56,58,59,61,63,65,67,69,71,73,75,77,79,81,83,85,88,90,92,94,96,98,100,103,105,107,109,111,114,116,118,120,123,125
};

// ============================================================================
// BUTTON INTERRUPT SERVICE ROUTINE
// ============================================================================

// Button interrupt handler - called when button is pressed
// Must be in IRAM (Instruction RAM) for fast interrupt response
// Debounces button presses to prevent multiple triggers from single press
void IRAM_ATTR onButtonISR() {
  unsigned long now = millis();
  // Debounce: ignore if within BUTTON_DEBOUNCE_MS of last press
  // This prevents multiple triggers from button bounce
  // Max 500ms to allow 1 second mode switch cycle (1s red + processing time)
  if (now - g_lastInterruptMs < BUTTON_DEBOUNCE_MS) return;
  g_lastInterruptMs = now;
  g_buttonPressed = true;  // Set flag for main loop to process
}

// ============================================================================
// UTILITY FUNCTIONS
// ============================================================================
// Small helper functions used throughout the code







// ============================================================================
// GLOBAL AUTO-GAIN
// ============================================================================


// ============================================================================
// LED MAPPING
// ============================================================================

// Maps scaled band levels to NeoPixel colors and updates display
// Input: scaledLevel[] (0..1 per band, already auto-gained)
// Supports multiple visual modes: dimming (forward/mirrored) and VU meter (forward/mirrored)
// Supports multiple color layouts: mirrored (a,b,c,d,d,c,b,a) and continuous (a,b,c,d,a,b,c,d)
    

// ============================================================================
// WiFi SETUP
// ============================================================================

String generateUniqueHostname() {
  uint64_t mac = ESP.getEfuseMac();
  uint16_t suffix = (uint16_t)(mac & 0x0FFF);  // Use lower 12 bits for a short, semi-unique ID
  if (suffix == 0) {
    suffix = 1;  // Avoid bare base name when suffix would be zero
  }
  String hostname = String(HOSTNAME_BASE) + String(suffix, DEC);
  hostname.toLowerCase();
  return hostname;
}

// Connects to WiFi network and sets hostname
void setupWiFi() {
  // Set hostname before connecting
  WiFi.setHostname(deviceHostname.c_str());
  
  // Enable automatic reconnection (ESP32 WiFi library feature)
  // This will automatically reconnect if WiFi drops
  WiFi.setAutoReconnect(true);
  
  Serial.print("Connecting to WiFi: ");
  Serial.println(WIFI_SSID);
  
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  
  // Wait for connection with timeout
  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 20) {
    delay(500);
    Serial.print(".");
    attempts++;
  }
  
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("");
    Serial.println("WiFi connected!");
    Serial.print("IP address: ");
    Serial.println(WiFi.localIP());
    Serial.print("Hostname: ");
    Serial.println(deviceHostname);
    Serial.println("Auto-reconnect enabled");
    
    // Start mDNS (multicast DNS) service
    // This allows accessing the device by hostname instead of IP address
    // Example: http://vTree-mini.local instead of http://192.168.1.100
    if (MDNS.begin(deviceHostname.c_str())) {
      Serial.println("mDNS responder started");
      Serial.print("Device accessible at: http://");
      Serial.print(deviceHostname);
      Serial.println(".local");
    } else {
      Serial.println("Error setting up mDNS responder!");
    }
  } else {
    Serial.println("");
    Serial.println("WiFi connection failed!");
    Serial.println("Will attempt to reconnect automatically");
  }
}

// Check WiFi connection status and reconnect if needed
// Call this periodically in loop() to monitor connection
void checkWiFiConnection() {
  static unsigned long lastCheck = 0;
  static bool wasConnected = false;
  
  unsigned long now = millis();
  // Check every 5 seconds
  if (now - lastCheck < 5000) return;
  lastCheck = now;
  
  bool isConnected = (WiFi.status() == WL_CONNECTED);
  
  if (!isConnected && wasConnected) {
    // Connection lost
    Serial.println("WiFi disconnected! Attempting to reconnect...");
    WiFi.disconnect();
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  } else if (isConnected && !wasConnected) {
    // Reconnected
    Serial.println("WiFi reconnected!");
    Serial.print("IP address: ");
    Serial.println(WiFi.localIP());
    // Restart mDNS after reconnection
    if (MDNS.begin(deviceHostname.c_str())) {
      Serial.println("mDNS responder restarted");
    }
  }
  
  wasConnected = isConnected;
}

// ============================================================================
// OVER-THE-AIR (OTA) UPDATE SUPPORT
// ============================================================================

// Setup ArduinoOTA - allows uploading firmware from Arduino IDE
// This enables "Upload Using Network" in Arduino IDE Tools menu
// Device must be on same WiFi network as your computer
void setupArduinoOTA() {
  ArduinoOTA.setHostname(deviceHostname.c_str());

  ArduinoOTA.setPassword("password");  // Change if you want

// TODO: double the fun: COLOR and EFFECTS
  ArduinoOTA.onStart([]() {
    String type;
    if (ArduinoOTA.getCommand() == U_FLASH) {
      type = "sketch";
    } else {
      type = "filesystem";
    }
    Serial.println("OTA Update Started: " + type);
    
    // ULTRA-FAST: Just clear the buffer in RAM (no show() — reboot wipes LEDs anyway)
    if (colorPixels != nullptr) {
      colorPixels->clear();  // Instant, no timing
      // NO pixels->show();  // Skip this — it's the potential blocker
    }
    if (effectsPixels != nullptr) {
      effectsPixels->clear();  // Instant, no timing
      // NO pixels->show();  // Skip this — it's the potential blocker
    }
    
    // SKIP i2s_stop() and i2s_driver_uninstall() — they block 5-20ms and crash the handshake
    // Reboot will kill I2S hardware state instantly anyway
  });

  ArduinoOTA.onEnd([]() {
    Serial.println("\nOTA Update Finished!");
    Serial.println("Device will reboot...");
  });

  ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
    unsigned int percent = (progress / (total / 100));
    Serial.printf("OTA Progress: %u%%\r", percent);
  });

  ArduinoOTA.onError([](ota_error_t error) {
    Serial.printf("OTA Error[%u]: ", error);
    if (error == OTA_AUTH_ERROR) {
      Serial.println("Authentication Failed");
    } else if (error == OTA_BEGIN_ERROR) {
      Serial.println("Begin Failed");
    } else if (error == OTA_CONNECT_ERROR) {
      Serial.println("Connect Failed");
    } else if (error == OTA_RECEIVE_ERROR) {
      Serial.println("Receive Failed");
    } else if (error == OTA_END_ERROR) {
      Serial.println("End Failed");
    }
  });

  ArduinoOTA.begin();
  Serial.println("ArduinoOTA ready");
  Serial.print("Hostname: ");
  Serial.println(deviceHostname);
}

// Web-based OTA handler - allows uploading firmware via web browser
// Access at http://<device-ip>/update
void handleWebOTA() {
  server.sendHeader("Connection", "close");
  server.send(200, "text/html", 
    "<!DOCTYPE html><html><head><title>OTA Update - vTree-mini</title>"
    "<style>body { font-family: Arial, sans-serif; text-align: center; background: #1a1a1a; color: #fff; padding: 20px; }"
    "h1 { color: #4CAF50; }"
    "form { background: #333; padding: 20px; border-radius: 5px; display: inline-block; }"
    "input[type='file'] { margin: 10px; }"
    "input[type='submit'] { background: #4CAF50; color: white; border: none; padding: 10px 20px; font-size: 16px; cursor: pointer; border-radius: 5px; }"
    "input[type='submit']:hover { background: #45a049; }"
    ".back-btn { background: #666; color: white; border: none; padding: 10px 20px; margin: 10px; font-size: 16px; cursor: pointer; border-radius: 5px; text-decoration: none; display: inline-block; }"
    ".back-btn:hover { background: #555; }"
    "</style></head><body>"
    "<h1>Firmware Update (OTA)</h1>"
    "<form method='POST' action='/update' enctype='multipart/form-data'>"
    "<input type='file' name='update' accept='.bin'>"
    "<br><br>"
    "<input type='submit' value='Upload Firmware'>"
    "</form>"
    "<br><a href='/' class='back-btn'>Back to Main</a>"
    "</body></html>"
  );
}

// Handle firmware upload
void handleUpdate() {
  HTTPUpload& upload = server.upload();
  
  if (upload.status == UPLOAD_FILE_START) {
    Serial.printf("OTA Update: %s\n", upload.filename.c_str());
    
    // Stop I2S and clear LEDs to free resources
    // Try to stop first, then uninstall (safe to call even if not running)
//     i2s_stop(I2S_PORT);  // Stop I2S (safe if already stopped)
//     i2s_driver_uninstall(I2S_PORT);  // Uninstall driver (safe if not installed)
    if (colorPixels != nullptr) {
      colorPixels->clear();
      colorPixels->show();
    }
    
    if (effectsPixels != nullptr) {
      effectsPixels->clear();
      effectsPixels->show();
    }
    
    // Start firmware update
    if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
      Update.printError(Serial);
    }
  } else if (upload.status == UPLOAD_FILE_WRITE) {
    // Write received data to flash
    if (Update.write(upload.buf, upload.currentSize) != upload.currentSize) {
      Update.printError(Serial);
    }
    Serial.printf("OTA Progress: %u%%\r", (upload.totalSize / (upload.currentSize / 100)));
  } else if (upload.status == UPLOAD_FILE_END) {
    // Finish update
    if (Update.end(true)) {
      Serial.printf("OTA Update Success: %u bytes\nRebooting...\n", upload.totalSize);
      server.sendHeader("Connection", "close");
      server.send(200, "text/plain", 
        "Update successful! Device will reboot in a few seconds.\n"
        "You can close this page."
      );
      delay(1000);
      ESP.restart();
    } else {
      Update.printError(Serial);
      server.send(500, "text/plain", "Update failed!");
    }
  } else if (upload.status == UPLOAD_FILE_ABORTED) {
    Update.abort();
    Serial.println("OTA Update aborted");
    server.send(500, "text/plain", "Update aborted!");
  }
}

// Handle update completion
void handleUpdateComplete() {
  server.sendHeader("Connection", "close");
  server.send(200, "text/plain", "Update complete! Device will reboot.");
  delay(1000);
  ESP.restart();
}

// ============================================================================
// MARK: WEB SERVER HANDLERS
// ============================================================================

// Common CSS styles for all pages (static - doesn't change)
const char* COMMON_CSS = 
  "body { font-family: Arial, sans-serif; text-align: center; background: #1a1a1a; color: #fff; padding: 20px; }"
  "h1 { color: #4CAF50; }"
  "button { background: #4CAF50; color: white; border: none; padding: 20px 40px; margin: 10px; font-size: 18px; cursor: pointer; border-radius: 5px; }"
  "button:hover { background: #45a049; }"
  "button:active { background: #3d8b40; }"
  ".back-btn { background: #666; }"
  ".back-btn:hover { background: #555; }"
  ".off-btn { background: #f44336; }"
  ".off-btn:hover { background: #da190b; }"
  ".cycler-btn { background: #2196F3; }"
  ".cycler-btn:hover { background: #0b7dda; }"
  ".pixelchase-btn { background: #9C27B0; }"
  ".pixelchase-btn:hover { background: #7B1FA2; }"
  ".wheels-btn { background: #B2A4D5; }"
  ".wheels-btn:hover { background: #7695BF; }"
  ".singlecolor-btn { background: #9C27B0; }"
  ".pixelimage-btn { background: #900090; }"
  ".singlecolor-btn:hover { background: #7B1FA2; }"
  ".status { margin: 20px; padding: 10px; background: #333; border-radius: 5px; }"
  "input[type='range'] { width: 300px; margin: 10px; }"
  "input[type='color'] { width: 100px; height: 50px; margin: 10px; border: none; border-radius: 5px; cursor: pointer; }"
  "label { display: block; margin: 10px; }";

// Common CSS styles for all pages
String getCommonCSS() {
  return String(COMMON_CSS);
}

// Root page - shows all mode buttons
// Static HTML parts to reduce string concatenation overhead
const char* HTML_HEAD_START = "<!DOCTYPE html><html><head><title>vTree-mini Control</title><style>";
const char* HTML_HEAD_END = "</style></head><body><h1>vTree-mini Train Control</h1>";
const char* HTML_COLOR_ORDER_START = "<hr><h2>Color Order</h2><label>Pixel Color Order:</label>";
const char* HTML_COLOR_ORDER_SCRIPT = "<script>function saveColorOrder(order) { window.location.href='/?colorOrder=' + order; }</script>";
const char* HTML_MODE_SELECT = "<hr><p>Select a mode:</p>";
const char* HTML_BODY_END = "</body></html>";


// MARK: HTML main page
String generateRootHTML() {
  String html;
  html.reserve(800);  // Pre-allocate space to reduce fragmentation
  
  html = HTML_HEAD_START;
  html += getCommonCSS();
  html += HTML_HEAD_END;
  html += HTML_COLOR_ORDER_START;
  html += "<input type='radio' id='colorOrderGRB' name='colorOrder' value='grb' ";
  html += (pixelColorOrder == COLOR_ORDER_GRB ? "checked" : "");
  html += " onchange='saveColorOrder(\"grb\")'><label for='colorOrderGRB'>RGB (Red-Green-Blue)</label><br>";
  html += "<input type='radio' id='colorOrderRGB' name='colorOrder' value='rgb' ";
  html += (pixelColorOrder == COLOR_ORDER_RGB ? "checked" : "");
  html += " onchange='saveColorOrder(\"rgb\")'><label for='colorOrderRGB'>GRB (Green-Red-Blue)</label><br>";
  html += HTML_COLOR_ORDER_SCRIPT;
  html += "<hr><h2>Global Brightness</h2>";
  html += "<label>Brightness: <span id='globalBrightnessValue'>" + String(globalBrightness) + "</span></label>";
  html += "<input type='range' id='globalBrightnessSlider' min='0' max='255' value='" + String(globalBrightness) + "' ";
  html += "oninput='updateGlobalBrightness(this.value)' onchange='saveGlobalBrightness(this.value)'>";

  html += "<label>Total Color Pixels (1-" + String(MAX_COLOR_PIXELS) + "):</label>";
  html += "<input type='number' id='colorPixelCountInput' min='1' max='" + String(MAX_COLOR_PIXELS) + "' value='" + String(totalColorPixelCount) + "' ";
  html += "onchange='saveColorPixelCount(this.value)' inputmode='numeric' pattern='[0-9]*'>";

  html += "<label>Total Effects Pixels (1-" + String(MAX_EFFECTS_PIXELS) + "):</label>";
  html += "<input type='number' id='effectsPixelCountInput' min='1' max='" + String(MAX_EFFECTS_PIXELS) + "' value='" + String(totalEffectsPixelCount) + "' ";
  html += "onchange='saveEffectsPixelCount(this.value)' inputmode='numeric' pattern='[0-9]*'>";

  html += "<script>";
  html += "function updateGlobalBrightness(val) { document.getElementById('globalBrightnessValue').textContent = val; }";
  html += "function saveGlobalBrightness(val) { window.location.href='/?globalBrightness=' + val; }";

  html += "function saveColorPixelCount(val) {";
  html += "  var num = parseInt(val, 10);";
  html += "  if (isNaN(num)) num = " + String(totalColorPixelCount) + ";";
  html += "  if (num < 1) num = 1;";
  html += "  if (num > " + String(MAX_COLOR_PIXELS) + ") num = " + String(MAX_COLOR_PIXELS) + ";";
  html += "  document.getElementById('colorPixelCountInput').value = num;";
  html += "  window.location.href='/?webcolorpixels=' + num;";
  html += "}";

  html += "function saveEffectsPixelCount(val) {";
  html += "  var num = parseInt(val, 10);";
  html += "  if (isNaN(num)) num = " + String(totalEffectsPixelCount) + ";";
  html += "  if (num < 1) num = 1;";
  html += "  if (num > " + String(MAX_EFFECTS_PIXELS) + ") num = " + String(MAX_EFFECTS_PIXELS) + ";";
  html += "  document.getElementById('effectsPixelCountInput').value = num;";
  html += "  window.location.href='/?webeffectspixels=' + num;";
  html += "}";

  html += "</script>";
  html += HTML_MODE_SELECT;
  html += "<button class='off-btn' onclick=\"window.location.href='/off?switch=1'\">OFF</button><br>";
  html += "<button class='cycler-btn' onclick=\"window.location.href='/cycler'\">CYCLER</button><br>";
  html += "<button class='pixelchase-btn' onclick=\"window.location.href='/pixelchase'\">PIXEL CHASE</button><br>";
  html += "<button class='wheel-btn' onclick=\"window.location.href='/trainwheels'\">WHEEL ANIMATE</button><br>";
  html += "<button class='singlecolor-btn' onclick=\"window.location.href='/singlecolor'\">SINGLE COLOR</button><br>";
  html += "<button class='pixelimage-btn' onclick=\"window.location.href='/pixelimage'\">PIXEL IMAGE</button><br>";
  html += HTML_BODY_END;
  return html;
}


// Off mode configuration page
String generateOffHTML() {
  String html = "<!DOCTYPE html><html><head>";
  html += "<title>Off Mode - vTree-mini</title>";
  html += "<style>" + getCommonCSS() + "</style></head><body>";
  html += "<h1>Off Mode</h1>";
  html += "<div class='status'>Status: All LEDs are off</div>";
  if (!isModeActive(MODE_OFF)) {
    html += "<p><button class='off-btn' onclick=\"window.location.href='/off?switch=1'\">Switch to OFF Mode</button></p>";
  } else {
    html += "<p>Currently active mode</p>";
  }
  html += "<p><button class='back-btn' onclick=\"window.location.href='/'\">Back to Main</button></p>";
  html += "</body></html>";
  return html;
}


// Cycler mode configuration page
String generateCyclerHTML() {
  String html = "<!DOCTYPE html><html><head>";
  html += "<title>Cycler Mode - vTree-mini Train</title>";
  html += "<style>" + getCommonCSS() + "</style></head><body>";
  html += "<h1>Cycler Mode</h1>";
  if (isModeActive(MODE_CYCLER)) {
    html += "<div class='status'>Status: Active - Color chasing effect running</div>";
  } else {
    html += "<div class='status'>Status: Inactive</div>";
    html += "<p><button class='cycler-btn' onclick=\"window.location.href='/cycler?switch=1'\">Switch to CYCLER Mode</button></p>";
  }
  
  // Style selector
  html += "<h3>Cycler Style</h3>";
  html += "<select onchange=\"fetch('/cycler?style='+this.value)\">";
  html += "<option value='0'" + String(cyclerStyle == 0 ? " selected" : "") + ">Dreamy Pastel (original)</option>";
  html += "<option value='1'" + String(cyclerStyle == 1 ? " selected" : "") + ">Vibrant Rainbow</option>";
  html += "<option value='2'" + String(cyclerStyle == 2 ? " selected" : "") + ">Theater Chase Rainbow</option>";
  html += "<option value='3'" + String(cyclerStyle == 3 ? " selected" : "") + ">Rave Strobe Rainbow</option>";
  html += "<option value='4'" + String(cyclerStyle == 4 ? " selected" : "") + ">Custom Gradient</option>";
  html += "</select>";
  
  // Speed slider
  html += "<label>Speed (ms): <span id='speedValue'>" + String(cyclerSpeed) + "</span> (higher = slower)</label>";
  html += "<input type='range' id='speedSlider' min='25' max='250' value='" + String(cyclerSpeed) + "' "
         "oninput='updateSpeed(this.value)' onchange='saveSpeed(this.value)'>";
  
  // Density slider (affects all styles)
  html += "<label>Density / Stretch: <span id='dval'>" + String(cyclerDensity) + "</span></label>";
  html += "<input type='range' id='densitySlider' min='10' max='200' value='" + String(cyclerDensity) + "' "
         "oninput=\"document.getElementById('dval').textContent=this.value\" "
         "onchange=\"fetch('/cycler?density='+this.value)\">";
  
  // Direction buttons
  html += "<label>Direction:</label>";
  html += "<button onclick=\"fetch('/cycler?dir=1')\"" + String(cyclerDirection == 1 ? " style='background:#4CAF50;'" : "") + ">Left -> Right</button>";
  html += "<button onclick=\"fetch('/cycler?dir=-1')\"" + String(cyclerDirection == -1 ? " style='background:#4CAF50;'" : "") + ">Right -> Left</button>";
  
  // Brightness is controlled globally from main page
  
  // Color Pixels numeric entry
  html += "<label>Color Pixels (1-" + String(totalColorPixelCount) + "):</label>";
  html += "<input type='number' id='colorPixelsInput' min='1' max='" + String(MAX_COLOR_PIXELS) + "' value='" + String(cyclerPixels) + "' "
         "onchange='saveColorPixels(this.value)' inputmode='numeric' pattern='[0-9]*'>";
  
  // Effects Pixels numeric entry
  html += "<label>Effects Pixels (1-" + String(totalEffectsPixelCount) + "):</label>";
  html += "<input type='number' id='effectsPixelsInput' min='1' max='" + String(MAX_EFFECTS_PIXELS) + "' value='" + String(cyclerPixels) + "' "
         "onchange='saveEffectsPixels(this.value)' inputmode='numeric' pattern='[0-9]*'>";
  
  // Custom gradient section (always visible)
  html += "<h3>Custom Gradient Settings</h3>";
  html += "<p><small>These settings only apply to 'Custom Gradient' style</small></p>";
  
  // Number of colors selector
  html += "<label>Number of Colors: <span id='numColorsValue'>" + String(cyclerGradientNumColors) + "</span></label>";
  html += "<input type='range' id='numColorsSlider' min='2' max='5' value='" + String(cyclerGradientNumColors) + "' "
         "oninput=\"document.getElementById('numColorsValue').textContent=this.value\" "
         "onchange=\"fetch('/cycler?gradient_colors='+this.value)\">";
  
  html += "<label>Gradient Blend Mode:</label>";
  html += "<select id='gradientBlendSelect' onchange='saveGradientBlend(this.value)'>";
  html += "<option value='hsv'" + String(cyclerGradientBlendMode == GRADIENT_BLEND_HSV ? " selected" : "") + ">HSV (smooth hue wrap)</option>";
  html += "<option value='rgb'" + String(cyclerGradientBlendMode == GRADIENT_BLEND_RGB ? " selected" : "") + ">Direct RGB (crossfade only)</option>";
  html += "</select>";
  
  // Color pickers for all 5 colors (always visible)
  html += "<h4>Gradient Colors</h4>";
  for (int i = 0; i < 5; i++) {
    // Convert RGB to hex string
    char hexColor[8];
    sprintf(hexColor, "#%02X%02X%02X", 
            cyclerGradientColors[i][0],
            cyclerGradientColors[i][1],
            cyclerGradientColors[i][2]);
    
    html += "<label>Color " + String(i + 1) + ": ";
    html += "<input type='color' id='colorPicker" + String(i) + "' value='" + String(hexColor) + "' ";
    html += "onchange=\"saveGradientColor(" + String(i) + ", this.value)\">";
    html += "</label><br>";
  }
  
  html += "<script>";
  html += "function updateSpeed(val) { document.getElementById('speedValue').textContent = val; }";

  html += "function saveSpeed(val) { window.location.href='/cycler?speed=' + val; }";

  html += "function savePixels(val) {";
  html += "  var num = parseInt(val, 10);";
  html += "  if (isNaN(num)) num = " + String(cyclerPixels) + ";";
  html += "  if (num < 1) num = 1;";
  html += "  if (num > " + String(MAX_COLOR_PIXELS) + ") num = " + String(MAX_COLOR_PIXELS) + ";";
  html += "  document.getElementById('pixelsInput').value = num;";
  html += "  window.location.href='/cycler?pixels=' + num;";
  html += "}";

  html += "function saveGradientColor(index, hexColor) { ";
  html += "  fetch('/cycler?gradient_color_' + index + '=' + hexColor.substring(1)); ";
  html += "}";

  html += "function saveGradientBlend(mode) { fetch('/cycler?gradient_blend=' + mode); }";
  html += "</script>";

  html += "<p><button class='back-btn' onclick=\"window.location.href='/'\">Back to Main</button></p>";
  html += "</body></html>";
  return html;
}

// Pixel chase mode configuration page
String generatePixelChaseHTML() {
  // Convert RGB to hex for color picker
  char hexColor[8];
  sprintf(hexColor, "#%02X%02X%02X", pixelChaseR, pixelChaseG, pixelChaseB);
  
  String html = "<!DOCTYPE html><html><head><title>Pixel Chase Mode</title>";
  html += "<style>";
  html += "body { font-family: Arial, sans-serif; margin: 20px; background: #f0f0f0; }";
  html += ".status { background: #4CAF50; color: white; padding: 10px; border-radius: 5px; margin: 10px 0; }";
  html += ".pixelchase-btn { background: #9C27B0; color: white; border: none; padding: 10px 20px; font-size: 16px; cursor: pointer; border-radius: 5px; }";
  html += ".pixelchase-btn:hover { background: #7B1FA2; }";
  html += ".back-btn { background: #757575; color: white; border: none; padding: 10px 20px; font-size: 16px; cursor: pointer; border-radius: 5px; margin-top: 20px; }";
  html += ".back-btn:hover { background: #616161; }";
  html += "label { display: block; margin: 15px 0 5px 0; font-weight: bold; }";
  html += "input[type='range'] { width: 300px; margin: 5px 0; }";
  html += "input[type='color'] { width: 100px; height: 50px; margin: 10px; border: none; border-radius: 5px; cursor: pointer; }";
  html += "</style></head><body>";
  html += "<h1>Pixel Chase Mode</h1>";
  
  if (isModeActive(MODE_PIXEL_CHASE)) {
    html += "<div class='status'>Status: Active - Cycling through LEDs</div>";
  } else {
    html += "<div class='status'>Status: Inactive</div>";
    html += "<p><button class='pixelchase-btn' onclick=\"window.location.href='/pixelchase?switch=1'\">Switch to PIXEL CHASE Mode</button></p>";
  }
  
  html += "<label>Color: <input type='color' id='colorPicker' value='" + String(hexColor) + "' ";
  html += "onchange='updateColor(this.value)'>";
  html += "<span id='colorValue'>" + String(hexColor) + "</span></label>";
  
  html += "<label>Speed (ms): <span id='speedValue'>" + String(pixelChaseSpeed) + "</span> (25-150ms)</label>";
  html += "<input type='range' id='speedSlider' min='25' max='150' value='" + String(pixelChaseSpeed) + "' ";
  html += "oninput='updateSpeed(this.value)' onchange='saveSpeed(this.value)'>";
  
  html += "<label>Pixels: <span id='pixelsValue'>" + String(pixelChasePixelCount) + "</span></label>";
  html += "<input type='range' id='pixelsSlider' min='1' max='" + String(MAX_COLOR_PIXELS) + "' value='" + String(pixelChasePixelCount) + "' ";
  html += "oninput='updatePixels(this.value)' onchange='savePixels(this.value)'>";
  
  html += "<script>";
  html += "function updateColor(hex) { document.getElementById('colorValue').textContent = hex; saveColor(hex); }";

  html += "function saveColor(hex) { window.location.href='/pixelchase?color=' + hex.substring(1); }";

  html += "function updateSpeed(val) { document.getElementById('speedValue').textContent = val; }";

  html += "function saveSpeed(val) { window.location.href='/pixelchase?speed=' + val; }";

  html += "function updatePixels(val) { document.getElementById('pixelsValue').textContent = val; }";

  html += "function savePixels(val) { window.location.href='/pixelchase?pixels=' + val; }";
  html += "</script>";

  html += "<p><button class='back-btn' onclick=\"window.location.href='/'\">Back to Main</button></p>";
  html += "</body></html>";
  return html;
}


// Wheel animation mode configuration page
String generateWheelAnimationHTML() {
  // Convert RGB to hex for color picker
  char hexColor[8];
  sprintf(hexColor, "#%02X%02X%02X", pixelChaseR, pixelChaseG, pixelChaseB);
  
  String html = "<!DOCTYPE html><html><head><title>Train Wheel Animation Mode</title>";
  html += "<style>";
  html += "body { font-family: Arial, sans-serif; margin: 20px; background: #f0f0f0; }";
  html += ".status { background: #4CAF50; color: white; padding: 10px; border-radius: 5px; margin: 10px 0; }";
  html += ".pixelchase-btn { background: #9C27B0; color: white; border: none; padding: 10px 20px; font-size: 16px; cursor: pointer; border-radius: 5px; }";
  html += ".pixelchase-btn:hover { background: #7B1FA2; }";
  html += ".back-btn { background: #757575; color: white; border: none; padding: 10px 20px; font-size: 16px; cursor: pointer; border-radius: 5px; margin-top: 20px; }";
  html += ".back-btn:hover { background: #616161; }";
  html += "label { display: block; margin: 15px 0 5px 0; font-weight: bold; }";
  html += "input[type='range'] { width: 300px; margin: 5px 0; }";
  html += "input[type='color'] { width: 100px; height: 50px; margin: 10px; border: none; border-radius: 5px; cursor: pointer; }";
  html += "</style></head><body>";
  html += "<h1>Train Wheel Animation mode</h1>";
  
  if (isModeActive(MODE_TRAIN_WHEELS)) {
    html += "<div class='status'>Status: Active - Animating Wheels</div>";
  } else {
    html += "<div class='status'>Status: Inactive</div>";
    html += "<p><button class='wheel-btn' onclick=\"window.location.href='/trainwheels?switch=1'\">Switch to WHEEL ANIMATION Mode</button></p>";
  }
  
  html += "<label>Wheel Color: <input type='color' id='colorPicker' value='" + String(hexColor) + "' ";
  html += "onchange='updateWheelColor(this.value)'>";
  html += "<span id='wheelColorValue'>" + String(hexColor) + "</span></label>";
  
  html += "<label>Smoke Color: <input type='color' id='colorPicker' value='" + String(hexColor) + "' ";
  html += "onchange='updateSmokeColor(this.value)'>";
  html += "<span id='smokeColorValue'>" + String(hexColor) + "</span></label>";
  
  html += "<label>Speed (ms): <span id='speedValue'>" + String(trainWheelSpeed) + "</span> (25-150ms)</label>";
  html += "<input type='range' id='speedSlider' min='25' max='150' value='" + String(trainWheelSpeed) + "' ";
  html += "oninput='updateWheelSpeed(this.value)' onchange='saveWheelSpeed(this.value)'>";
  
  html += "<script>";
  html += "function updateWheelColor(hex) { document.getElementById('wheelColorValue').textContent = hex; saveWheelColor(hex); }";
  html += "function updateSmokeColor(hex) { document.getElementById('smokeColorValue').textContent = hex; saveSmokeColor(hex); }";

  html += "function saveWheelColor(hex) { window.location.href='/trainwheels?wheelcolor=' + hex.substring(1); }";
  html += "function saveSmokeColor(hex) { window.location.href='/trainwheels?smokecolor=' + hex.substring(1); }";

  html += "function updateWheelSpeed(val) { document.getElementById('speedValue').textContent = val; }";

  html += "function saveSpeed(val) { window.location.href='/trainwheels?speed=' + val; }";

  html += "</script>";

  html += "<p><button class='back-btn' onclick=\"window.location.href='/'\">Back to Main</button></p>";
  html += "</body></html>";
  return html;
}

// Pixel Image mode configuration page
String generatePixelImageHTML() {
  // Convert RGB to hex for color picker
  char hexColor[8];
  sprintf(hexColor, "#%02X%02X%02X", pixelChaseR, pixelChaseG, pixelChaseB);
  
  String html = "<!DOCTYPE html><html><head><title>Pixel Image Mode</title>";
  html += "<style>";
  html += "body { font-family: Arial, sans-serif; margin: 20px; background: #f0f0f0; }";
  html += ".status { background: #4CAF50; color: white; padding: 10px; border-radius: 5px; margin: 10px 0; }";
  html += ".pixelimage-btn { background: #9C27B0; color: white; border: none; padding: 10px 20px; font-size: 16px; cursor: pointer; border-radius: 5px; }";
  html += ".pixelimage-btn:hover { background: #7B1FA2; }";
  html += ".back-btn { background: #757575; color: white; border: none; padding: 10px 20px; font-size: 16px; cursor: pointer; border-radius: 5px; margin-top: 20px; }";
  html += ".back-btn:hover { background: #616161; }";
  html += "label { display: block; margin: 15px 0 5px 0; font-weight: bold; }";
  html += "input[type='range'] { width: 300px; margin: 5px 0; }";
  html += "input[type='color'] { width: 100px; height: 50px; margin: 10px; border: none; border-radius: 5px; cursor: pointer; }";
  html += "</style></head><body>";
  html += "<h1>Pixel Image Mode</h1>";
  
  if (isModeActive(MODE_PIXEL_IMAGE)) {
    html += "<div class='status'>Status: Active - Pixel Image</div>";
  } else {
    html += "<div class='status'>Status: Inactive</div>";
    html += "<p><button class='pixelimage-btn' onclick=\"window.location.href='/pixelimage?switch=1'\">Switch to PIXEL IMAGE Mode</button></p>";
  }
  
 //  html += "<label>Color: <input type='color' id='colorPicker' value='" + String(hexColor) + "' ";
//   html += "onchange='updateColor(this.value)'>";
//   html += "<span id='colorValue'>" + String(hexColor) + "</span></label>";
//   
//   html += "<label>Speed (ms): <span id='speedValue'>" + String(pixelChaseSpeed) + "</span> (25-150ms)</label>";
//   html += "<input type='range' id='speedSlider' min='25' max='150' value='" + String(pixelChaseSpeed) + "' ";
//   html += "oninput='updateSpeed(this.value)' onchange='saveSpeed(this.value)'>";
//   
//   html += "<label>Pixels: <span id='pixelsValue'>" + String(pixelChasePixelCount) + "</span></label>";
//   html += "<input type='range' id='pixelsSlider' min='1' max='" + String(MAX_PIXELS) + "' value='" + String(pixelChasePixelCount) + "' ";
//   html += "oninput='updatePixels(this.value)' onchange='savePixels(this.value)'>";
//   
//   html += "<script>";
//   html += "function updateColor(hex) { document.getElementById('colorValue').textContent = hex; saveColor(hex); }";
//   html += "function saveColor(hex) { window.location.href='/pixelchase?color=' + hex.substring(1); }";
//   html += "function updateSpeed(val) { document.getElementById('speedValue').textContent = val; }";
//   html += "function saveSpeed(val) { window.location.href='/pixelchase?speed=' + val; }";
//   html += "function updatePixels(val) { document.getElementById('pixelsValue').textContent = val; }";
//   html += "function savePixels(val) { window.location.href='/pixelchase?pixels=' + val; }";
//   html += "</script>";
  html += "<p><button class='back-btn' onclick=\"window.location.href='/'\">Back to Main</button></p>";
  html += "</body></html>";
  return html;
}

// Single color mode configuration page
// Helper to build single color HTML body
String __attribute__((noinline)) buildSingleColorHTMLBody(const char* hexColor) {
  String html = "<label>Color:</label>";
  html += "<input type='color' id='colorPicker' value='" + String(hexColor) + "' "
         "onchange='updateColor(this.value)'>";
  html += "<label>Color Pixels: <span id='colorPixelsValue'>" + String(singleColorPixels) + "</span></label>";
  html += "<label>Effects Pixels: <span id='effectsPixelsValue'>" + String(singleEffectsPixels) + "</span></label>";
  html += "<input type='range' id='colorPixelsSlider' min='1' max='" + String(MAX_COLOR_PIXELS) + "' value='" + String(singleColorPixels) + "' "
         "oninput='updateColorPixels(this.value)' onchange='savePixels(0, this.value)'>";
  html += "<input type='range' id='effectsPixelsSlider' min='1' max='" + String(MAX_EFFECTS_PIXELS) + "' value='" + String(singleEffectsPixels) + "' "
         "oninput='updateEffectsPixels(this.value)' onchange='savePixels(1, this.value)'>";
  return html;
}

// Helper to build single color HTML scripts
String __attribute__((noinline)) buildSingleColorHTMLScripts() {
  String html = "<script>";
  html += "function updateColor(hex) {";
  html += "  var r = parseInt(hex.substr(1, 2), 16);";
  html += "  var g = parseInt(hex.substr(3, 2), 16);";
  html += "  var b = parseInt(hex.substr(5, 2), 16);";
  html += "  window.location.href='/singlecolor?r=' + r + '&g=' + g + '&b=' + b + '&pixels=' + document.getElementById('pixelsSlider').value;";
  html += "}";

  html += "function updateColorPixels(val) { document.getElementById('colorPixelsSlider').textContent = val; }";
  html += "function updateEffectsPixels(val) { document.getElementById('effectsPixelsSlider').textContent = val; }";

  html += "function savePixels(CorE, val) {";
  html += "  var hex = document.getElementById('colorPicker').value;";
  html += "  var r = parseInt(hex.substr(1, 2), 16);";
  html += "  var g = parseInt(hex.substr(3, 2), 16);";
  html += "  var b = parseInt(hex.substr(5, 2), 16);";
  html += " if (CorE == 0) {";
  html += "   window.location.href='/colorsinglecolor?r=' + r + '&g=' + g + '&b=' + b + '&webcolorpixels=' + val;";
  html += "   } else { ";
  html += "    window.location.href='/effectssinglecolor?r=' + r + '&g=' + g + '&b=' + b + '&webeffectspixels=' + val;";
  html += "  }";
  html += "}";
  html += "</script>";

  return html;
}

String generateSingleColorHTML() {
  char hexColor[8];
  sprintf(hexColor, "#%02X%02X%02X", singleColorR, singleColorG, singleColorB);
  
  String html = "<!DOCTYPE html><html><head>";
  html += "<title>Single Color Mode - vTree-mini Train</title>";
  html += "<style>" + getCommonCSS() + "</style></head><body>";
  html += "<h1>Train - Single Color Mode</h1>";
  if (isModeActive(MODE_SINGLE_COLOR)) {
    html += "<div class='status'>Status: Active - Solid color display</div>";
  } else {
    html += "<div class='status'>Status: Inactive</div>";
    html += "<p><button class='singlecolor-btn' onclick=\"window.location.href='/singlecolor?switch=1'\">Switch to SINGLE COLOR Mode</button></p>";
  }
  html += buildSingleColorHTMLBody(hexColor);
  html += buildSingleColorHTMLScripts();
  html += "<p><button class='back-btn' onclick=\"window.location.href='/'\">Back to Main</button></p>";
  html += "</body></html>";
  return html;
}

// Reinitialize NeoPixel object with new color order
void reinitializeColorPixels() {
  // Delete old object if it exists
  if (colorPixels != nullptr) {
    delete colorPixels;
    colorPixels = nullptr;
  }
   // Create new object with current color order
  uint8_t colorOrder = (pixelColorOrder == COLOR_ORDER_GRB) ? NEO_GRB : NEO_RGB;
  colorPixels = new Adafruit_NeoPixel(totalColorPixelCount, COLOR_PIN, colorOrder + NEO_KHZ800);
  colorPixels->begin();
  colorPixels->setBrightness(255);
  
  // Show red feedback during reinitialization
  for (int i = 0; i < totalColorPixelCount; ++i) {
    colorPixels->setPixelColor(i, colorPixels->Color(128, 0, 0));  // Red at half brightness
  }
  colorPixels->show();
  delay(MODE_SWITCH_RED_DURATION_MS);  // 1 second red feedback
  
  // Ensure all configured LEDs are off
  for (int i = 0; i < totalColorPixelCount; i++) {
    colorPixels->setPixelColor(i, 0);
  }
  colorPixels->show();
  
  Serial.print("NeoPixel colorPixels reinitialized with color order: ");
  Serial.println(pixelColorOrder == COLOR_ORDER_GRB ? "GRB" : "RGB");
}

// Reinitialize NeoPixel object with new color order
void reinitializeEffectsPixels() {
  // Delete old object if it exists
  if (effectsPixels != nullptr) {
    delete effectsPixels;
    effectsPixels = nullptr;
  }
  
  // Create new object with current color order
  uint8_t colorOrder = (pixelColorOrder == COLOR_ORDER_GRB) ? NEO_GRB : NEO_RGB;
  effectsPixels = new Adafruit_NeoPixel(totalEffectsPixelCount, EFFECTS_PIN, colorOrder + NEO_KHZ800);
  effectsPixels->begin();
  effectsPixels->setBrightness(255);
  
  // Show red feedback during reinitialization
  for (int i = 0; i < totalEffectsPixelCount; ++i) {
    effectsPixels->setPixelColor(i, effectsPixels->Color(0, 0, 128));  // Blue at half brightness
  }
  effectsPixels->show();
  delay(MODE_SWITCH_RED_DURATION_MS);  // 1 second red feedback
  
  // Ensure all configured LEDs are off
  for (int i = 0; i < totalEffectsPixelCount; i++) {
    effectsPixels->setPixelColor(i, 0);
  }
  effectsPixels->show();
  
  Serial.print("NeoPixel effectsPixels reinitialized with color order: ");
  Serial.println(pixelColorOrder == COLOR_ORDER_GRB ? "GRB" : "RGB");
}

// Reconfigure button interrupt (fixes OTA issues after mode switches)
void reconfigureButton() {
  detachInterrupt(digitalPinToInterrupt(BUTTON_PIN)); // Defined above as pin 7, safety first
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(BUTTON_PIN), onButtonISR, FALLING);
  Serial.printf("Button reconfigured on GPIO %d\n", BUTTON_PIN);
}

// MARK: Web Handlers
// Root handler - serves the main control page
void handleRoot() {
  // Check for color order change
  if (server.hasArg("colorOrder")) {
    String order = server.arg("colorOrder");
    ColorOrderMode newOrder = pixelColorOrder;
    if (order == "grb") {
      newOrder = COLOR_ORDER_GRB;
    } else if (order == "rgb") {
      newOrder = COLOR_ORDER_RGB;
    }
    
    // Only reinitialize if order actually changed
    if (newOrder != pixelColorOrder) {
      pixelColorOrder = newOrder;
      reinitializeColorPixels();
      reinitializeEffectsPixels();
      saveSettings();  // Save to EEPROM
    }
  }
  
  // Check for global brightness change
  if (server.hasArg("globalBrightness")) {
    int brightness = server.arg("globalBrightness").toInt();
    if (brightness >= 0 && brightness <= 255) {
      globalBrightness = brightness;
      Serial.print("Global brightness set to: ");
      Serial.println(globalBrightness);
      saveSettings();  // Save to EEPROM
    }
  }

  // Check for total Color pixel count change
  if (server.hasArg("webcolorpixels")) {
    int requestedPixels = server.arg("webcolorpixels").toInt();
    if (requestedPixels >= 1 && requestedPixels <= MAX_COLOR_PIXELS) {
      if (requestedPixels != totalColorPixelCount) {
        totalColorPixelCount = requestedPixels;
        clampColorPixelDependentValues();
        reinitializeColorPixels();
        Serial.print("Total color pixel count set to: ");
        Serial.println(totalColorPixelCount);
        saveSettings();  // Save to EEPROM
      }
    }
  }
  
  // Check for total Effects pixel count change
  if (server.hasArg("webeffectspixels")) {
    int requestedPixels = server.arg("webeffectspixels").toInt();
    if (requestedPixels >= 1 && requestedPixels <= MAX_EFFECTS_PIXELS) {
      if (requestedPixels != totalEffectsPixelCount) {
        totalEffectsPixelCount = requestedPixels;
        clampEffectsPixelDependentValues();
        reinitializeEffectsPixels();
        Serial.print("Total effects pixel count set to: ");
        Serial.println(totalEffectsPixelCount);
        saveSettings();  // Save to EEPROM
      }
    }
  }
//  server.send(200, "text/html", generateRootHTML());
  server.send(200, "text/html", gWebIndexData);
}

// Off mode handler
void handleOff() {
  // Always turn off all LEDs immediately
  colorPixels->clear();
  colorPixels->show();

  effectsPixels->clear();
  effectsPixels->show();
  
  // Check if this is a web interface call (has switch parameter OR User-Agent contains "Mozilla")
  bool isWebRequest = server.hasArg("switch");
  if (!isWebRequest) {
    String userAgent = server.header("User-Agent");
    isWebRequest = userAgent.length() > 0 && userAgent.indexOf("Mozilla") >= 0;
  }
  
  if (!isWebRequest) {
    // API call - return simple response
    server.send(200, "text/plain", "OK");
    Serial.println("All LEDs turned off (API call)");
    return;
  }
  
  // Web interface call - always switch to OFF mode when accessed from web
  // (whether switch=1 is present or not, if it's a web request, switch to OFF)
  if (!isModeActive(MODE_OFF) || server.hasArg("switch")) {
    switchMode(MODE_OFF);
  }
  
  // Return HTML page
  server.send(200, "text/html", generateOffHTML());
}

// Next handler - turn off current LED, ready for next
// API endpoint: /next
void handleNext() {
  if (!isMappingMode) {
    server.send(400, "text/plain", "Not in mapping mode");
    return;
  }
  
  // Turn off current LED
  colorPixels->clear();
  colorPixels->show();
  stopMappingFlash();
  
  mappingCurrentIndex = -1;
  
  server.send(200, "text/plain", "OK");
  Serial.println("LED turned off, ready for next");
}


// Single color mode handler
void handleSingleColor() {
  // 1. Handle mode switch if requested
  if (server.hasArg("switch") && server.arg("switch") == "1") {
    if (!isModeActive(MODE_SINGLE_COLOR)) {
      switchMode(MODE_SINGLE_COLOR);
    }
  }
  
  // 2. Process parameter updates
  bool updated = false;
  if (server.hasArg("r") && server.hasArg("g") && server.hasArg("b")) {
    int r = server.arg("r").toInt();
    int g = server.arg("g").toInt();
    int b = server.arg("b").toInt();
    if (r >= 0 && r <= 255 && g >= 0 && g <= 255 && b >= 0 && b <= 255) {
      singleColorR = r;
      singleColorG = g;
      singleColorB = b;
      updated = true;
    }
  }

  if (server.hasArg("webcolorpixels")) {
    int wcolorpixels = server.arg("webcolorpixels").toInt();
    if (wcolorpixels < 1) wcolorpixels = 1;
    if (wcolorpixels > MAX_COLOR_PIXELS) wcolorpixels = MAX_COLOR_PIXELS;
//     singleColorPixels = wcolorpixels;
    updated = true;
    Serial.print("Single color pixels set to: ");
    Serial.println(singleColorPixels);
  }
  // handle counting wcolorpixels in loop for ColorPixels

  if (server.hasArg("webeffectspixels")) {
    int weffectspixels = server.arg("webeffectspixels").toInt();
    if (weffectspixels < 1) weffectspixels = 1;
    if (weffectspixels > MAX_EFFECTS_PIXELS) weffectspixels = MAX_EFFECTS_PIXELS;
    singleEffectsPixels = weffectspixels;
    updated = true;
    Serial.print("Single effects pixels set to: ");
    Serial.println(singleEffectsPixels);
  }
  // handle counting weffectspixels in loop for EffectsPixels

  if (updated) {
    if (isModeActive(MODE_SINGLE_COLOR)) {
      modeSingleColor();
    }
    saveSettings();
  }
  
  // 3. Return appropriate response
  if (server.args() > 0 && !server.hasArg("switch")) {
    server.send(200, "text/plain", "OK");
  } else {
    server.send(200, "text/html", generateSingleColorHTML());
  }
}


// Single color mode, Color string settings handler
void handleColorSingleColor() {
  bool updated = false;
  if (server.hasArg("r") && server.hasArg("g") && server.hasArg("b")) {
    int r = server.arg("r").toInt();
    int g = server.arg("g").toInt();
    int b = server.arg("b").toInt();
    if (r >= 0 && r <= 255 && g >= 0 && g <= 255 && b >= 0 && b <= 255) {
      singleColorR = r;
      singleColorG = g;
      singleColorB = b;
      updated = true;
    }
  }

  if (server.hasArg("webcolorpixels")) {
    int wcolorpixels = server.arg("webcolorpixels").toInt();
    if (wcolorpixels < 1) wcolorpixels = 1;
    if (wcolorpixels > MAX_COLOR_PIXELS) wcolorpixels = MAX_COLOR_PIXELS;
//     singleColorPixels = wcolorpixels;
    updated = true;
    Serial.print("Color pixels count set to: ");
    Serial.println(wcolorpixels);
  }
  // handle counting wcolorpixels in loop for ColorPixels


  if (updated) {
    saveSettings();
  }
  
  // 3. Return appropriate response
  if (server.args() > 0 && !server.hasArg("switch")) {
    server.send(200, "text/plain", "OK");
  } else {
    server.send(200, "text/html", generateSingleColorHTML());
  }
}


// Single color mode, Effects string settings handler
void handleEffectsSingleColor() {
  bool updated = false;
  if (server.hasArg("r") && server.hasArg("g") && server.hasArg("b")) {
    int r = server.arg("r").toInt();
    int g = server.arg("g").toInt();
    int b = server.arg("b").toInt();
    if (r >= 0 && r <= 255 && g >= 0 && g <= 255 && b >= 0 && b <= 255) {
      singleColorR = r;
      singleColorG = g;
      singleColorB = b;
      updated = true;
    }
  }

  if (server.hasArg("webeffectspixels")) {
    int weffectspixels = server.arg("webeffectspixels").toInt();
    if (weffectspixels < 1) weffectspixels = 1;
    if (weffectspixels > MAX_EFFECTS_PIXELS) weffectspixels = MAX_EFFECTS_PIXELS;
//     singleColorPixels = wcolorpixels;
    updated = true;
    Serial.print("Effects pixels count set to: ");
    Serial.println(weffectspixels);
  }
  // handle counting wcolorpixels in loop for ColorPixels


  if (updated) {
    saveSettings();
  }
  
  // 3. Return appropriate response
  if (server.args() > 0 && !server.hasArg("switch")) {
    server.send(200, "text/plain", "OK");
  } else {
    server.send(200, "text/html", generateSingleColorHTML());
  }
}



void handleCycler() {
  // Check if user wants to switch to this mode
  if (server.hasArg("switch") && server.arg("switch") == "1") {
    if (!isModeActive(MODE_CYCLER)) {
      switchMode(MODE_CYCLER);
    }
  }
  
  // Process any parameter updates
  processCyclerBasicParams();
  processCyclerGradientParams();
  processCyclerGradientColors();
  
  // Check if this is a fetch() call for parameter updates (has params but no switch)
  bool isFetchUpdate = server.args() > 0 && !server.hasArg("switch");
  
  // If this is a fetch() call, just return OK (don't regenerate full page)
  if (isFetchUpdate) {
    server.send(200, "text/plain", "OK");
  } else {
    server.send(200, "text/html", generateCyclerHTML());
  }
}

// Pixel chase mode handler
void handlePixelChase() {
  // 1. Handle mode switch if requested
  if (server.hasArg("switch") && server.arg("switch") == "1") {
    if (!isModeActive(MODE_PIXEL_CHASE)) {
      switchMode(MODE_PIXEL_CHASE);
    }
  }
  
  // 2. Process parameter updates
  if (server.hasArg("speed")) {
    int speed = server.arg("speed").toInt();
    if (speed >= 25 && speed <= 150) {
      pixelChaseSpeed = speed;
      Serial.print("Pixel chase speed set to: ");
      Serial.print(pixelChaseSpeed);
      Serial.println(" ms");
      saveSettings();
    }
  }
  if (server.hasArg("color")) {
    String hexColor = server.arg("color");
    if (hexColor.length() == 6) {
      long color = strtol(hexColor.c_str(), NULL, 16);
      pixelChaseR = (color >> 16) & 0xFF;
      pixelChaseG = (color >> 8) & 0xFF;
      pixelChaseB = color & 0xFF;
      Serial.print("Pixel chase color set to: R=");
      Serial.print(pixelChaseR);
      Serial.print(" G=");
      Serial.print(pixelChaseG);
      Serial.print(" B=");
      Serial.println(pixelChaseB);
      saveSettings();
    }
  }
  if (server.hasArg("pixels")) {
    int pixels = server.arg("pixels").toInt();
    if (pixels < 1) pixels = 1;
    if (pixels > MAX_COLOR_PIXELS) pixels = MAX_COLOR_PIXELS;
    pixelChasePixelCount = pixels;
    Serial.print("Pixel chase pixels set to: ");
    Serial.println(pixelChasePixelCount);
    saveSettings();
  }
  
  // 3. Return appropriate response
  if (server.args() > 0 && !server.hasArg("switch")) {
    server.send(200, "text/plain", "OK");
  } else {
    server.send(200, "text/html", generatePixelChaseHTML());
  }
}


// Pulse handler for VpixelMapper iOS app (backward compatibility)
// API endpoint: /pulse?index=X
// Pulses a single LED at the specified index (0-299) bright green
void handlePulse() {
  // Turn off all LEDs first
  colorPixels->clear();
  
  // Get index parameter
  if (server.hasArg("index")) {
    int index = server.arg("index").toInt();
    
    // Validate index range
    if (index >= 0 && index < totalColorPixelCount) {
      // Pulse the LED bright green (0,255,0) for better detection
      colorPixels->setPixelColor(index, colorPixels->Color(0, 255, 0));
      colorPixels->show();
      
      // Send success response
      server.send(200, "text/plain", "OK");
      Serial.printf("Pulsed LED %d (green)\n", index);
    } else {
      // Invalid index
      server.send(400, "text/plain", "Invalid index. Must be 0-" + String(totalColorPixelCount - 1));
    }
  } else {
    // Missing index parameter
    server.send(400, "text/plain", "Missing index parameter");
  }
}


// Train Wheels mode handler
// Helper function to process train wheel color
void __attribute__((noinline)) processTrainWheelsWheelColor() {
    String argName = "wheelColor";
    if (server.hasArg(argName)) {
      String hexColor = server.arg(argName);
      if (hexColor.length() > 0 && hexColor.charAt(0) == '#') {
        hexColor = hexColor.substring(1);
      }
      if (hexColor.length() == 6) {
        char hexStr[7];
        hexColor.toCharArray(hexStr, 7);
        uint32_t colorVal = strtoul(hexStr, NULL, 16);
        trainWheelColor[0] = (colorVal >> 16) & 0xFF;
        trainWheelColor[1] = (colorVal >> 8) & 0xFF;
        trainWheelColor[2] = colorVal & 0xFF;
        Serial.print("train wheel color ");
        Serial.print(" set to RGB(");
        Serial.print(trainWheelColor[0]);
        Serial.print(",");
        Serial.print(trainWheelColor[1]);
        Serial.print(",");
        Serial.print(trainWheelColor[2]);
        Serial.println(")");
        saveSettings();
      }
    }
}

// Train Wheels mode handler
// Helper function to process train wheel color
void __attribute__((noinline)) processTrainWheelsSmokeColor() {
    String argName = "smokeColor";
    if (server.hasArg(argName)) {
      String hexColor = server.arg(argName);
      if (hexColor.length() > 0 && hexColor.charAt(0) == '#') {
        hexColor = hexColor.substring(1);
      }
      if (hexColor.length() == 6) {
        char hexStr[7];
        hexColor.toCharArray(hexStr, 7);
        uint32_t colorVal = strtoul(hexStr, NULL, 16);
        trainWheelColor[0] = (colorVal >> 16) & 0xFF;
        trainWheelColor[1] = (colorVal >> 8) & 0xFF;
        trainWheelColor[2] = colorVal & 0xFF;
        Serial.print("train smoke color ");
        Serial.print(" set to RGB(");
        Serial.print(trainSmokeColor[0]);
        Serial.print(",");
        Serial.print(trainSmokeColor[1]);
        Serial.print(",");
        Serial.print(trainSmokeColor[2]);
        Serial.println(")");
        saveSettings();
      }
    }
}



void handleTrainWheels() {
  // Check if user wants to switch to this mode
  // 1. Handle mode switch if requested
  if (server.hasArg("switch") && server.arg("switch") == "1") {
        Serial.printf("arg 'switch' found to be '1'\n");
    if (!isModeActive(MODE_TRAIN_WHEELS)) {
      switchMode(MODE_TRAIN_WHEELS);
    }
  }

  // url-passed variables:
  // speed
  // wheelColor
  // smokeColor


  // process params
  processTrainWheelsWheelColor();
  processTrainWheelsSmokeColor();
	  
  
  
  bool isFetchUpdate = server.args() > 0 && !server.hasArg("switch");
  
  // If this is a fetch() call, just return OK (don't regenerate full page)
  if (isFetchUpdate) {
    server.send(200, "text/plain", "OK");
  } else {
    server.send(200, "text/html", generateWheelAnimationHTML());
  }

//   // Get index parameter
//   if (server.hasArg("index")) {
//     int index = server.arg("index").toInt();
//     
//     // Validate index range
//     if (index >= 0 && index < totalColorPixelCount) {
//       // Pulse the LED bright green (0,255,0) for better detection
//       colorPixels->setPixelColor(index, colorPixels->Color(0, 255, 0));
//       colorPixels->show();
//       
//       // Send success response
//       server.send(200, "text/plain", "OK");
//       Serial.printf("Pulsed LED %d (green)\n", index);
//     } else {
//       // Invalid index
//       server.send(400, "text/plain", "Invalid index. Must be 0-" + String(totalColorPixelCount - 1));
//     }
//   } else {
//     // Missing index parameter
//     server.send(400, "text/plain", "Missing index parameter");
//   }
}


// Pixel Image mode handler
void handlePixelImage() {
  // 1. Handle mode switch if requested
  if (server.hasArg("switch") && server.arg("switch") == "1") {
    if (!isModeActive(MODE_PIXEL_IMAGE)) {
      switchMode(MODE_PIXEL_IMAGE);
    }
  }
  
//   // 2. Process parameter updates
//   bool updated = false;
//   if (server.hasArg("r") && server.hasArg("g") && server.hasArg("b")) {
//     int r = server.arg("r").toInt();
//     int g = server.arg("g").toInt();
//     int b = server.arg("b").toInt();
//     if (r >= 0 && r <= 255 && g >= 0 && g <= 255 && b >= 0 && b <= 255) {
//       singleColorR = r;
//       singleColorG = g;
//       singleColorB = b;
//       updated = true;
//     }
//   }
//   if (server.hasArg("pixels")) {
//     int pixels = server.arg("pixels").toInt();
//     if (pixels < 1) pixels = 1;
//     if (pixels > MAX_PIXELS) pixels = MAX_PIXELS;
//     singleColorPixels = pixels;
//     updated = true;
//     Serial.print("Single color pixels set to: ");
//     Serial.println(singleColorPixels);
//   }
//   if (updated) {
//     if (isModeActive(MODE_SINGLE_COLOR)) {
//       modeSingleColor();
//     }
//     saveSettings();
//   }
  
  // 3. Return appropriate response
  if (server.args() > 0 && !server.hasArg("switch")) {
    server.send(200, "text/plain", "OK");
  } else {
    server.send(200, "text/html", generateSingleColorHTML());
  }
}



// Start mapping mode handler
// API endpoint: /startmapping?count=X
// Enters mapping mode, stores pixel count, temporarily overrides current mode
void handleStartMapping() {
  if (server.hasArg("count")) {
    int count = server.arg("count").toInt();
    
    if (count > 0 && count <= totalColorPixelCount) {
      // Save current mode
      previousMode = currentMode;
      
      // Enter mapping mode
      isMappingMode = true;
      mappingTotalCount = count;
      mappingCurrentIndex = -1;
      
      // Turn off all LEDs
      colorPixels->clear();
      colorPixels->show();
      stopMappingFlash();
      
      // Stop current mode processing (mapping mode will override)
      modeSwitching = false;
      
      server.send(200, "text/plain", "OK");
      Serial.printf("Mapping mode started: %d pixels\n", count);
    } else {
      server.send(400, "text/plain", "Invalid count. Must be 1-" + String(totalColorPixelCount));
    }
  } else {
    server.send(400, "text/plain", "Missing count parameter");
  }
}

// Light on handler - turn on specific LED bright green
// API endpoint: /lighton?index=X
// Turns on LED at index and keeps it on until /next is called
void handleLightOn() {
  if (!isMappingMode) {
    server.send(400, "text/plain", "Not in mapping mode. Call /startmapping first");
    return;
  }
  
  if (server.hasArg("index")) {
    int index = server.arg("index").toInt();
    
    if (index >= 0 && index < totalColorPixelCount) {
      // Turn off all LEDs first and start flash pattern
      colorPixels->clear();
      colorPixels->show();
      startMappingFlash(index);
      
      server.send(200, "text/plain", "OK");
      Serial.printf("LED %d flash pattern started\n", index);
    } else {
      server.send(400, "text/plain", "Invalid index. Must be 0-" + String(totalColorPixelCount - 1));
    }
  } else {
    server.send(400, "text/plain", "Missing index parameter");
  }
}

// Stop mapping mode handler
// API endpoint: /stopmapping
// Exits mapping mode and restores previous mode
void handleStopMapping() {
  if (!isMappingMode) {
    server.send(400, "text/plain", "Not in mapping mode");
    return;
  }
  
  // Turn off all LEDs
  colorPixels->clear();
  colorPixels->show();
  stopMappingFlash();
  
  // Exit mapping mode
  isMappingMode = false;
  mappingCurrentIndex = -1;
  mappingTotalCount = 0;
  
  // Restore previous mode
  if (previousMode != MODE_OFF) {
    switchMode(previousMode);
  } else {
    currentMode = MODE_OFF;
  }
  
  server.send(200, "text/plain", "OK");
  Serial.println("Mapping mode stopped");
}


void setMappingLED(bool on) {
  if (!colorPixels || mappingCurrentIndex < 0) return;
  if (!on) {
    colorPixels->setPixelColor(mappingCurrentIndex, 0);
  } else {
    if (pixelColorOrder == COLOR_ORDER_RGB) {
      colorPixels->setPixelColor(mappingCurrentIndex, colorPixels->Color(0, 255, 0));
    } else {
      colorPixels->setPixelColor(mappingCurrentIndex, colorPixels->Color(255, 0, 0));
    }
  }
  colorPixels->show();
}

void stopMappingFlash() {
  mappingFlashActive = false;
  mappingFlashLEDState = false;
  mappingFlashLastChange = 0;
  mappingFlashCyclesRemaining = 0;
  if (mappingCurrentIndex >= 0) {
    colorPixels->setPixelColor(mappingCurrentIndex, 0);
    colorPixels->show();
  }
}

void startMappingFlash(int index) {
  mappingCurrentIndex = index;
  mappingFlashActive = true;
  mappingFlashLEDState = false;
  mappingFlashCyclesRemaining = MAPPING_FLASH_CYCLES;
  mappingFlashLastChange = millis() - MAPPING_FLASH_OFF_MS; // trigger immediate ON
  setMappingLED(false);
}

void updateMappingFlash() {
  if (!mappingFlashActive || mappingCurrentIndex < 0) {
    return;
  }
  unsigned long now = millis();
  unsigned long interval = mappingFlashLEDState ? MAPPING_FLASH_ON_MS : MAPPING_FLASH_OFF_MS;
  if (mappingFlashLastChange == 0) {
    mappingFlashLastChange = now;
    mappingFlashLEDState = false;
  }
  if (now - mappingFlashLastChange >= interval) {
    mappingFlashLEDState = !mappingFlashLEDState;
    mappingFlashLastChange = now;
    if (mappingFlashLEDState) {
      if (mappingFlashCyclesRemaining > 0) {
        mappingFlashCyclesRemaining--;
      }
      setMappingLED(true);
      if (mappingFlashCyclesRemaining == 0) {
        // ensure we still turn off on next cycle
      }
    } else {
      setMappingLED(false);
      if (mappingFlashCyclesRemaining == 0) {
        mappingFlashActive = false;
      }
    }
  }
}



// Cycler mode handler
// Helper function to process cycler gradient colors
void __attribute__((noinline)) processCyclerGradientColors() {
  for (int i = 0; i < 5; i++) {
    String argName = "gradient_color_" + String(i);
    if (server.hasArg(argName)) {
      String hexColor = server.arg(argName);
      if (hexColor.length() > 0 && hexColor.charAt(0) == '#') {
        hexColor = hexColor.substring(1);
      }
      if (hexColor.length() == 6) {
        char hexStr[7];
        hexColor.toCharArray(hexStr, 7);
        uint32_t colorVal = strtoul(hexStr, NULL, 16);
        cyclerGradientColors[i][0] = (colorVal >> 16) & 0xFF;
        cyclerGradientColors[i][1] = (colorVal >> 8) & 0xFF;
        cyclerGradientColors[i][2] = colorVal & 0xFF;
        Serial.print("Gradient color ");
        Serial.print(i);
        Serial.print(" set to RGB(");
        Serial.print(cyclerGradientColors[i][0]);
        Serial.print(",");
        Serial.print(cyclerGradientColors[i][1]);
        Serial.print(",");
        Serial.print(cyclerGradientColors[i][2]);
        Serial.println(")");
        saveSettings();
      }
    }
  }
}

// Helper function to process cycler basic parameters
void __attribute__((noinline)) processCyclerBasicParams() {
  if (server.hasArg("style")) {
    int style = server.arg("style").toInt();
    if (style >= 0 && style <= 4) {
      cyclerStyle = style;
      Serial.print("Cycler style set to: ");
      Serial.println(cyclerStyle);
      saveSettings();
    }
  }
  
  if (server.hasArg("speed")) {
    int speed = server.arg("speed").toInt();
    if (speed >= 25 && speed <= 250) {
      cyclerSpeed = speed;
      Serial.print("Cycler speed set to: ");
      Serial.print(cyclerSpeed);
      Serial.println(" ms");
      saveSettings();
    }
  }
  
  if (server.hasArg("density")) {
    int density = server.arg("density").toInt();
    if (density >= 10 && density <= 200) {
      cyclerDensity = density;
      Serial.print("Cycler density set to: ");
      Serial.println(cyclerDensity);
      saveSettings();
    }
  }
  
  
  if (server.hasArg("dir")) {
    int dir = server.arg("dir").toInt();
    if (dir == 1 || dir == -1) {
      cyclerDirection = dir;
      Serial.print("Cycler direction set to: ");
      Serial.println(cyclerDirection);
      saveSettings();
    }
  }
  
  if (server.hasArg("pixels")) {
    int pixels = server.arg("pixels").toInt();
    // Clamp to MAX_PIXELS
    if (pixels < 1) pixels = 1;
    if (pixels > MAX_COLOR_PIXELS) pixels = MAX_COLOR_PIXELS;
    cyclerPixels = pixels;
    Serial.print("Cycler pixels set to: ");
    Serial.println(cyclerPixels);
    saveSettings();
  }
}

// Helper function to process cycler gradient parameters
void __attribute__((noinline)) processCyclerGradientParams() {
  if (server.hasArg("gradient_colors")) {
    int numColors = server.arg("gradient_colors").toInt();
    if (numColors >= 2 && numColors <= 5) {
      cyclerGradientNumColors = numColors;
      Serial.print("Gradient num colors set to: ");
      Serial.println(cyclerGradientNumColors);
      saveSettings();
    }
  }
  
  if (server.hasArg("gradient_pixels")) {
    int pixelsPerSeg = server.arg("gradient_pixels").toInt();
    if (pixelsPerSeg >= 0 && pixelsPerSeg <= 20) {
      cyclerGradientPixelsPerSegment = pixelsPerSeg;
      Serial.print("Gradient pixels per segment set to: ");
      Serial.println(cyclerGradientPixelsPerSegment);
      saveSettings();
    }
  }

  if (server.hasArg("gradient_blend")) {
    String blend = server.arg("gradient_blend");
    uint8_t newMode = cyclerGradientBlendMode;
    if (blend == "rgb") {
      newMode = GRADIENT_BLEND_RGB;
    } else if (blend == "hsv") {
      newMode = GRADIENT_BLEND_HSV;
    }
    if (newMode != cyclerGradientBlendMode) {
      cyclerGradientBlendMode = newMode;
      Serial.print("Gradient blend mode set to: ");
      Serial.println(cyclerGradientBlendMode == GRADIENT_BLEND_RGB ? "RGB" : "HSV");
      saveSettings();
    }
  }
}





// MARK: URL Routes
// Setup web server routes
void setupWebServer() {
  server.on("/", handleRoot);
  server.on("/off", handleOff);
  server.on("/pulse", handlePulse);  // VpixelMapper API endpoint (backward compatibility)
  server.on("/cycler", handleCycler);
  server.on("/pixelchase", handlePixelChase);
  server.on("/singlecolor", handleSingleColor);
  server.on("/colorsinglecolor", handleColorSingleColor);
  server.on("/effectssinglecolor", handleEffectsSingleColor);
  server.on("/pixelimage", handlePixelImage);
  server.on("/trainwheels", handleTrainWheels);
  
  // VpixelMapper mapping mode endpoints
  server.on("/startmapping", handleStartMapping);
  server.on("/lighton", handleLightOn);
  server.on("/next", handleNext);
  server.on("/stopmapping", handleStopMapping);
  
  // OTA update routes
  server.on("/update", HTTP_GET, handleWebOTA);           // Show upload form
  server.on("/update", HTTP_POST, handleUpdateComplete, handleUpdate);  // Handle upload
  
  server.begin();
  Serial.println("Web server started");
  Serial.println("OTA Update available at: http://<device-ip>/update");
  Serial.println("VpixelMapper API: /startmapping, /lighton, /next, /stopmapping");
}

// ============================================================================
// MODE MANAGEMENT
// ============================================================================

// Helper function to check if a mode is currently active
// Returns true if the mode is active and not in switching state
bool isModeActive(Mode mode) {
  return (currentMode == mode && !modeSwitching);
}

// Switches to a new mode with red feedback
// Sets all LEDs red immediately, records timestamp, stops current mode,
// initializes new mode, then switches after 1 second
// Directly activate a mode without red feedback (used during startup)
void activateModeDirect(Mode newMode) {
  // Stop current mode's processing
  
  // Switch to new mode immediately
  currentMode = newMode;
  modeSwitching = false;
  
  // Ensure all configured LEDs turn off
  for (int i = 0; i < totalColorPixelCount; i++) {
    colorPixels->setPixelColor(i, 0);  // Set to black (off)
  }
  colorPixels->show();  // Update the strip
  
  // Complete initialization of new mode
 if (currentMode == MODE_CYCLER) {
    cyclerTimeBase = 0;  // Reset cycler time base
    Serial.println("Cycler mode active");
  } else if (currentMode == MODE_PIXEL_CHASE) {
    pixelChaseCurrentIndex = 0;  // Reset to first LED
    Serial.println("Pixel chase mode active");
  } else if (currentMode == MODE_OFF) {
    colorPixels->clear();
    colorPixels->show();
    effectsPixels->clear();
    effectsPixels->show();
    Serial.println("Off mode active");
  } else if (currentMode == MODE_SINGLE_COLOR) {
    // Update LEDs immediately with current color settings
    modeSingleColor();
    Serial.println("Single color mode active");
  } else if (currentMode == MODE_TRAIN_WHEELS) {
    // do train wheels animation setup
    modeTrainWheels();
    Serial.println("Train Wheels active");
  } 
  
  // Reconfigure button (fixes OTA when booting directly into a saved mode)
  reconfigureButton();
  
  // Save mode to EEPROM
  saveSettings();
}

void switchMode(Mode newMode) {
  // Immediately set all LEDs to red (128 brightness) for visual feedback
  for (int i = 0; i < totalColorPixelCount; ++i) {
    colorPixels->setPixelColor(i, colorPixels->Color(128, 0, 0));  // Red at half brightness
  }
  colorPixels->show();

  for (int i = 0; i < totalEffectsPixelCount; ++i) {
    effectsPixels->setPixelColor(i, effectsPixels->Color(0, 64, 64));  // Cyan at half brightness
  }
  effectsPixels->show();

  // Record the switch request time
  modeSwitchTime = millis();
  pendingMode = newMode;
  modeSwitching = true;
  
  
  // Initialize new mode (but don't activate yet - wait for red feedback)
  if (newMode == MODE_CYCLER) {
    cyclerTimeBase = 0;  // Reset cycler time base
    Serial.println("Cycler mode queued");
  } else if (newMode == MODE_PIXEL_CHASE) {
    pixelChaseCurrentIndex = 0;  // Reset to first LED
    Serial.println("Pixel chase mode queued");
  } else if (newMode == MODE_OFF) {
    Serial.println("Off mode queued");
  } else if (newMode == MODE_SINGLE_COLOR) {
    Serial.println("Single color mode queued");
  } else if (newMode == MODE_PIXEL_IMAGE) {
    Serial.println("Pixel Image mode queued");
  } else if (newMode == MODE_TRAIN_WHEELS) {
    Serial.println("Train Wheels mode queued");
  }
  
  // Save mode to EEPROM (will be saved again when it actually activates, but save now too)
  saveSettings();
}

// Checks if mode switch red feedback period has elapsed and completes the switch
void checkModeSwitch() {
  if (modeSwitching) {
    unsigned long elapsed = millis() - modeSwitchTime;
    if (elapsed >= MODE_SWITCH_RED_DURATION_MS) {
      // Red feedback period complete - switch to new mode
      currentMode = pendingMode;
      modeSwitching = false;
      
      // Ensure all configured LEDs turn off before activating next mode
      for (int i = 0; i < totalColorPixelCount; i++) {
        colorPixels->setPixelColor(i, 0);  // Set to black (off)
      }
      colorPixels->show();  // Update the color strip
      for (int i = 0; i < totalEffectsPixelCount; i++) {
        effectsPixels->setPixelColor(i, 0);  // Set to black (off)
      }
      effectsPixels->show();  // Update the effects strip
      
      // Complete initialization of new mode
      if (currentMode == MODE_CYCLER) {
        Serial.println("Cycler mode active");
      } else if (currentMode == MODE_PIXEL_CHASE) {
        pixelChaseCurrentIndex = 0;  // Reset to first LED
        Serial.println("Pixel chase mode active");
      } else if (currentMode == MODE_OFF) {
        colorPixels->clear();
        colorPixels->show();
        Serial.println("Off mode active");
      } else if (currentMode == MODE_SINGLE_COLOR) {
        // Update LEDs immediately with current color settings
        modeSingleColor();
        Serial.println("Single color mode active");
      } else if (currentMode == MODE_PIXEL_IMAGE) {
        // Gonna need pixel data and to set it
        modePixelImage();
        Serial.println("Pixel Image mode active");
      } else if (currentMode == MODE_TRAIN_WHEELS) {
        // Gonna need pixel data and to set it
        modeTrainWheels();
        Serial.println("Train Wheels mode active");
      }
      
      // Reconfigure button (fixes OTA after normal mode switches)
      reconfigureButton();
      
      // Save mode to EEPROM when it actually activates
      saveSettings();
    }
  }
}

// ============================================================================
// HSV COLOR CONVERSION FUNCTIONS
// ============================================================================

// Convert HSV to RGB
// hue: 0-360, saturation: 0-255, value: 0-255
// Output: r, g, b (0-255 each)
void hsvToRgb(uint16_t hue, uint8_t saturation, uint8_t value, uint8_t &r, uint8_t &g, uint8_t &b) {
  // Normalize hue to 0-360
  hue = hue % 360;
  
  // Normalize saturation and value to 0-1
  float s = (float)saturation / 255.0f;
  float v = (float)value / 255.0f;
  
  // Calculate chroma
  float c = v * s;
  float x = c * (1.0f - fabsf(fmodf((float)hue / 60.0f, 2.0f) - 1.0f));
  float m = v - c;
  
  float r_f, g_f, b_f;
  
  if (hue < 60) {
    r_f = c; g_f = x; b_f = 0;
  } else if (hue < 120) {
    r_f = x; g_f = c; b_f = 0;
  } else if (hue < 180) {
    r_f = 0; g_f = c; b_f = x;
  } else if (hue < 240) {
    r_f = 0; g_f = x; b_f = c;
  } else if (hue < 300) {
    r_f = x; g_f = 0; b_f = c;
  } else {
    r_f = c; g_f = 0; b_f = x;
  }
  
  r = (uint8_t)((r_f + m) * 255.0f);
  g = (uint8_t)((g_f + m) * 255.0f);
  b = (uint8_t)((b_f + m) * 255.0f);
}

// Convert RGB to HSV
// r, g, b: 0-255 each
// Output: hue (0-360), saturation (0-255), value (0-255)
void rgbToHsv(uint8_t r, uint8_t g, uint8_t b, uint16_t &hue, uint8_t &saturation, uint8_t &value) {
  float r_f = (float)r / 255.0f;
  float g_f = (float)g / 255.0f;
  float b_f = (float)b / 255.0f;
  
  float max_val = fmaxf(fmaxf(r_f, g_f), b_f);
  float min_val = fminf(fminf(r_f, g_f), b_f);
  float delta = max_val - min_val;
  
  // Value
  value = (uint8_t)(max_val * 255.0f);
  
  // Saturation
  if (max_val < 0.0001f) {
    saturation = 0;
    hue = 0;
    return;
  }
  saturation = (uint8_t)((delta / max_val) * 255.0f);
  
  // Hue
  if (delta < 0.0001f) {
    hue = 0;
    return;
  }
  
  if (max_val == r_f) {
    hue = (uint16_t)(60.0f * fmodf((g_f - b_f) / delta + 6.0f, 6.0f));
  } else if (max_val == g_f) {
    hue = (uint16_t)(60.0f * (((b_f - r_f) / delta) + 2.0f));
  } else {
    hue = (uint16_t)(60.0f * (((r_f - g_f) / delta) + 4.0f));
  }
  
  if (hue >= 360) hue = 0;
}

// Interpolate between two RGB colors in HSV space for smooth transitions
// color1, color2: RGB arrays [r, g, b]
// t: interpolation factor (0.0 = color1, 1.0 = color2)
// Output: interpolated RGB in result
void interpolateColorHSV(uint8_t color1[3], uint8_t color2[3], float t, uint8_t result[3]) {
  // Clamp t to [0, 1]
  if (t < 0.0f) t = 0.0f;
  if (t > 1.0f) t = 1.0f;
  
  // Convert both colors to HSV
  uint16_t h1, h2;
  uint8_t s1, s2, v1, v2;
  rgbToHsv(color1[0], color1[1], color1[2], h1, s1, v1);
  rgbToHsv(color2[0], color2[1], color2[2], h2, s2, v2);
  
  // Interpolate hue (handle wraparound at 360)
  float h_diff = (float)h2 - (float)h1;
  if (h_diff > 180.0f) h_diff -= 360.0f;
  if (h_diff < -180.0f) h_diff += 360.0f;
  float h_interp = (float)h1 + h_diff * t;
  if (h_interp < 0.0f) h_interp += 360.0f;
  if (h_interp >= 360.0f) h_interp -= 360.0f;
  
  // Interpolate saturation and value linearly
  float s_interp = (float)s1 + ((float)s2 - (float)s1) * t;
  float v_interp = (float)v1 + ((float)v2 - (float)v1) * t;
  
  // Convert back to RGB
  hsvToRgb((uint16_t)h_interp, (uint8_t)s_interp, (uint8_t)v_interp, result[0], result[1], result[2]);
}

// Interpolate directly in RGB space (no new hues)
void interpolateColorRGB(uint8_t color1[3], uint8_t color2[3], float t, uint8_t result[3]) {
  if (t < 0.0f) t = 0.0f;
  if (t > 1.0f) t = 1.0f;
  for (int c = 0; c < 3; ++c) {
    float start = (float)color1[c];
    float end = (float)color2[c];
    float val = start + (end - start) * t;
    if (val < 0.0f) val = 0.0f;
    if (val > 255.0f) val = 255.0f;
    result[c] = (uint8_t)(val + 0.5f);
  }
}

// ============================================================================
// MARK: MODE HANDLERS
// ============================================================================

// There need to be 
// COLOR modes and
// EFFECTS modes



// Off mode: all LEDs off
void modeOff() {
  colorPixels->clear();
  colorPixels->show();

  effectsPixels->clear();
  effectsPixels->show();
}


// ============================================================================
// Cycler mode: color chasing effect
// ============================================================================
void modeCycler() {
  static unsigned long lastUpdate = 0;
  unsigned long now = millis();
  if (now - lastUpdate < cyclerSpeed) return;
  lastUpdate = now;
  
  cyclerTimeBase += 3;  // Normal speed increment
  
  // Use ALL pixels defined in totalPixelCount
  int pixelsToUse = totalColorPixelCount;
  
  for (int i = 0; i < pixelsToUse; i++) {
    uint32_t color = 0;
    
    // ── STYLE 0 ── Original dreamy pastel (smooth flowing wave)
    if (cyclerStyle == 0) {
      // Each pixel has a base position in the color cycle
      // Time slowly shifts all pixels through the color spectrum
      // Density controls how many color bands are visible across the strip
      float pixelPosition = (float)i / (float)pixelsToUse;  // 0.0 to 1.0
      float numBands = cyclerDensity / 10.0f;  // How many color cycles across the strip
      
      // Calculate this pixel's phase with smooth temporal progression
      // The key: time increment is VERY small relative to 360 degrees
      float phase = fmodf((cyclerTimeBase * 0.1f * (cyclerDirection > 0 ? 1.0f : -1.0f)) + (pixelPosition * numBands * 360.0f), 360.0f);
      if (phase < 0) phase += 360.0f;
      
      // Use floating point for smooth interpolation between sine table entries
      int phase1 = (int)phase;
      int phase2 = (phase1 + 1) % 360;
      float frac = phase - phase1;
      
      // Interpolate between adjacent sine table values for ultra-smooth transitions
      float r = sineTable[phase1] * (1.0f - frac) + sineTable[phase2] * frac;
      float g = sineTable[(phase1 + 120) % 360] * (1.0f - frac) + sineTable[(phase2 + 120) % 360] * frac;
      float b = sineTable[(phase1 + 240) % 360] * (1.0f - frac) + sineTable[(phase2 + 240) % 360] * frac;
      
      color = colorPixels->Color((uint8_t)r, (uint8_t)g, (uint8_t)b);
    }
    
    // ── STYLE 1 ── Vibrant rainbow (smooth moving HSV rainbow)
    else if (cyclerStyle == 1) {
      // Smooth HSV rainbow with gradual color transitions
      float pixelPosition = (float)i / (float)pixelsToUse;
      float numBands = cyclerDensity / 10.0f;
      
      // Very slow temporal progression for smooth pixel-by-pixel changes
      float hue = fmodf((cyclerTimeBase * 0.1f * (cyclerDirection > 0 ? 1.0f : -1.0f)) + (pixelPosition * numBands * 360.0f), 360.0f);
      if (hue < 0) hue += 360.0f;
      
      // Convert HSV to RGB with smooth interpolation
      float c = 255.0f;
      float h = hue / 60.0f;
      float x = c * (1.0f - fabsf(fmodf(h, 2.0f) - 1.0f));
      int sector = (int)h % 6;
      
      float r, g, b;
      if (sector == 0) {
        r = c; g = x; b = 0;
      } else if (sector == 1) {
        r = x; g = c; b = 0;
      } else if (sector == 2) {
        r = 0; g = c; b = x;
      } else if (sector == 3) {
        r = 0; g = x; b = c;
      } else if (sector == 4) {
        r = x; g = 0; b = c;
      } else {
        r = c; g = 0; b = x;
      }
      
      color = colorPixels->Color((uint8_t)r, (uint8_t)g, (uint8_t)b);
    }
    
    // ── STYLE 2 ── Theater chase rainbow
    else if (cyclerStyle == 2) {
      float pixelPosition = (float)i / (float)pixelsToUse;
      float numBands = cyclerDensity / 10.0f;
      
      // Medium speed with smooth transitions
      float hue = fmodf((cyclerTimeBase * 0.2f * (cyclerDirection > 0 ? 1.0f : -1.0f)) + (pixelPosition * numBands * 360.0f), 360.0f);
      if (hue < 0) hue += 360.0f;
      
      uint8_t r, g, b;
      hsvToRgb((int)hue, 255, 255, r, g, b);
      color = colorPixels->Color(r, g, b);
    }
    
    // ── STYLE 3 ── Fast rainbow wave
    else if (cyclerStyle == 3) {
      float pixelPosition = (float)i / (float)pixelsToUse;
      float numBands = cyclerDensity / 10.0f;
      
      // Faster but still smooth
      float hue = fmodf((cyclerTimeBase * 0.4f * (cyclerDirection > 0 ? 1.0f : -1.0f)) + (pixelPosition * numBands * 360.0f), 360.0f);
      if (hue < 0) hue += 360.0f;
      
      uint8_t r, g, b;
      hsvToRgb((int)hue, 255, 255, r, g, b);
      color = colorPixels->Color(r, g, b);
    }
    
    // ── STYLE 4 ── Custom gradient mode (ultra-smooth flowing gradient)
    else if (cyclerStyle == 4) {
      uint8_t numColors = cyclerGradientNumColors;
      if (numColors < 2) numColors = 2;
      if (numColors > 5) numColors = 5;
      
      // Each pixel has a position in the gradient cycle
      float pixelPosition = (float)i / (float)pixelsToUse;
      float numBands = cyclerDensity / 10.0f;  // How many gradient cycles across the strip
      
      // Calculate smooth position in gradient (0.0 to numColors)
      // Time progresses very slowly for smooth transitions
      float gradientPos = fmodf((cyclerTimeBase * 0.05f * (cyclerDirection > 0 ? 1.0f : -1.0f)) + (pixelPosition * numBands * numColors), (float)numColors);
      if (gradientPos < 0) gradientPos += numColors;
      
      // Determine which two colors to interpolate between
      int colorIndex1 = (int)gradientPos;
      int colorIndex2 = (colorIndex1 + 1) % numColors;
      
      // Smooth interpolation factor (0.0 to 1.0)
      float t = gradientPos - colorIndex1;
      
      // Get the two colors
      uint8_t color1[3] = {
        cyclerGradientColors[colorIndex1][0],
        cyclerGradientColors[colorIndex1][1],
        cyclerGradientColors[colorIndex1][2]
      };
      
      uint8_t color2[3] = {
        cyclerGradientColors[colorIndex2][0],
        cyclerGradientColors[colorIndex2][1],
        cyclerGradientColors[colorIndex2][2]
      };
      
      // Interpolate colors using selected blend mode
      uint8_t result[3];
      if (cyclerGradientBlendMode == GRADIENT_BLEND_RGB) {
        interpolateColorRGB(color1, color2, t, result);
      } else {
        interpolateColorHSV(color1, color2, t, result);
      }
      color = colorPixels->Color(result[0], result[1], result[2]);
    }
    
    // Apply global brightness
    float brightnessScale = (float)globalBrightness / 255.0f;
    uint8_t r = (uint8_t)((color >> 16 & 0xFF) * brightnessScale);
    uint8_t g = (uint8_t)((color >> 8  & 0xFF) * brightnessScale);
    uint8_t b = (uint8_t)((color       & 0xFF) * brightnessScale);
    colorPixels->setPixelColor(i, r, g, b);
  }
  
  colorPixels->show();
}

// ============================================================================
// Pixel chase mode: cycles through LEDs one at a time
// ============================================================================
void modePixelChase() {
  // Use ALL pixels defined in totalPixelCount
  int pixelsToUse = totalEffectsPixelCount;
  
  // Non-blocking timing: only update if enough time has passed
  static unsigned long lastUpdate = 0;
  unsigned long now = millis();
  
  // Check if it's time to update (pixelChaseSpeed controls update rate)
  if (now - lastUpdate >= pixelChaseSpeed) {
    lastUpdate = now;
    
    // Clear all LEDs first
    effectsPixels->clear();
    
    // Light the current LED with selected color
    if (pixelChaseCurrentIndex < pixelsToUse) {
      effectsPixels->setPixelColor(pixelChaseCurrentIndex, effectsPixels->Color(pixelChaseR, pixelChaseG, pixelChaseB));
    }
    
    // Increment index and wrap around
    pixelChaseCurrentIndex = (pixelChaseCurrentIndex + 1) % pixelsToUse;
    
    effectsPixels->show();  // Update the strip
  }
}

// ============================================================================
// Single color mode: solid color across all LEDs
// ============================================================================
void modeSingleColor() {
  // Calculate final RGB values scaled by global brightness
  // Brightness is 0-255, so we scale each color component
  float brightnessScale = (float)globalBrightness / 255.0f;
  uint8_t r = (uint8_t)(singleColorR * brightnessScale);
  uint8_t g = (uint8_t)(singleColorG * brightnessScale);
  uint8_t b = (uint8_t)(singleColorB * brightnessScale);
  
  // Use ALL color pixels defined in totalColorPixelCount
  for (int i = 0; i < totalColorPixelCount; ++i) {
    colorPixels->setPixelColor(i, colorPixels->Color(r, g, b));
  }
  
  // Use ALL effects pixels defined in totalEffectsPixelCount
  for (int i = 0; i < totalEffectsPixelCount; ++i) {
    effectsPixels->setPixelColor(i, effectsPixels->Color(r, g, b));
  }
  
  colorPixels->show();  // Update the strip
  effectsPixels->show();  // Update the strip
}

// ============================================================================
// Pixel Image mode: Set LEDs to values of Pixel Image data
// ============================================================================
void modePixelImage() {
	// leaving this code for now:

  // Calculate final RGB values scaled by global brightness
  // Brightness is 0-255, so we scale each color component
  float brightnessScale = (float)globalBrightness / 255.0f;
  uint8_t r = (uint8_t)(singleColorR * brightnessScale);
  uint8_t g = (uint8_t)(singleColorG * brightnessScale);
  uint8_t b = (uint8_t)(singleColorB * brightnessScale);
  
  // Use ALL color pixels defined in totalColorPixelCount
  for (int i = 0; i < totalColorPixelCount; ++i) {
    colorPixels->setPixelColor(i, colorPixels->Color(r, g, b));
  }
  
  colorPixels->show();  // Update the strip
}


// ============================================================================
// Train Wheels mode: Animate train wheels string
// ============================================================================
void modeTrainWheels() {
  static unsigned long lastUpdate = 0;
  unsigned long now = millis();
  if (now - lastUpdate < trainWheelSpeed) return;
  lastUpdate = now;
  int wheelDensity = 6; // for quick make-it-work
  int wheelDirection = 1; // for quick make-it-work
  
  trainWheelTimeBase += 3;  // Normal speed increment
  
  // Use ALL pixels defined in totalPixelCount
  int pixelsToUse = totalEffectsPixelCount;
  
  for (int i = 0; i < pixelsToUse; i++) {
    uint32_t color = 0;
    // Dave's Smooth Jazz Rainbow
    // Smooth HSV rainbow with gradual color transitions
      float pixelPosition = (float)i / (float)pixelsToUse;
      float numBands = wheelDensity / 10.0f;
      
      // Very slow temporal progression for smooth pixel-by-pixel changes
      float hue = fmodf((trainWheelTimeBase * 0.1f * (wheelDirection > 0 ? 1.0f : -1.0f)) + (pixelPosition * numBands * 360.0f), 360.0f);
      if (hue < 0) hue += 360.0f;
      
      // Convert HSV to RGB with smooth interpolation
      float c = 255.0f;
      float h = hue / 60.0f;
      float x = c * (1.0f - fabsf(fmodf(h, 2.0f) - 1.0f));
      int sector = (int)h % 6;
      
      float r, g, b;
      if (sector == 0) {
        r = c; g = x; b = 0;
      } else if (sector == 1) {
        r = x; g = c; b = 0;
      } else if (sector == 2) {
        r = 0; g = c; b = x;
      } else if (sector == 3) {
        r = 0; g = x; b = c;
      } else if (sector == 4) {
        r = x; g = 0; b = c;
      } else {
        r = c; g = 0; b = x;
      }
      
      color = effectsPixels->Color((uint8_t)r, (uint8_t)g, (uint8_t)b);

    

    // Apply global brightness
    float brightnessScale = (float)globalBrightness / 255.0f;
    uint8_t r_final = (uint8_t)((color >> 16 & 0xFF) * brightnessScale);
    uint8_t g_final = (uint8_t)((color >> 8  & 0xFF) * brightnessScale);
    uint8_t b_final = (uint8_t)((color       & 0xFF) * brightnessScale);
    effectsPixels->setPixelColor(i, r_final, g_final, b_final);
  }
  
  effectsPixels->show();  // Update the strip
}


// Future mode handlers (placeholders for expansion)
// void modeColorWheel() { ... }
// void modePastelRainbow() { ... }

// ============================================================================
// MARK: EEPROM PERSISTENT STORAGE
// ============================================================================

// Load all settings from EEPROM
void loadSettings() {
  // Check if EEPROM has been initialized (magic number check)
  uint16_t magic = EEPROM.read(EEPROM_ADDR_MAGIC) | (EEPROM.read(EEPROM_ADDR_MAGIC + 1) << 8);
  
  if (magic != EEPROM_MAGIC) {
    // EEPROM not initialized - use defaults
    Serial.println("EEPROM not initialized, using defaults");
    return;
  }
  
  // Load current mode
  uint8_t savedMode = EEPROM.read(EEPROM_ADDR_CURRENT_MODE);
  if (savedMode >= MODE_OFF && savedMode <= MODE_SINGLE_COLOR) {
    currentMode = (Mode)savedMode;
    Serial.print("Loaded saved mode: ");
    Serial.println(currentMode);
  }
  
  // Load global brightness
  uint8_t savedBrightness = EEPROM.read(EEPROM_ADDR_GLOBAL_BRIGHTNESS);
  if (savedBrightness <= 255) {
    globalBrightness = savedBrightness;
    Serial.print("Loaded global brightness: ");
    Serial.println(globalBrightness);
  }
  
  // Load pixel color order
  uint8_t colorOrder = EEPROM.read(EEPROM_ADDR_COLOR_ORDER);
  if (colorOrder == COLOR_ORDER_GRB || colorOrder == COLOR_ORDER_RGB) {
    pixelColorOrder = (ColorOrderMode)colorOrder;
    Serial.print("Loaded color order: ");
    Serial.println(pixelColorOrder == COLOR_ORDER_GRB ? "GRB" : "RGB");
  }

  // Load total color pixel count (2 bytes, little endian)
  uint16_t savedColorPixelCount = EEPROM.read(EEPROM_ADDR_TOTAL_COLOR_PIXEL_COUNT) |
                             (EEPROM.read(EEPROM_ADDR_TOTAL_COLOR_PIXEL_COUNT + 1) << 8);
  if (savedColorPixelCount >= 1 && savedColorPixelCount <= MAX_COLOR_PIXELS) {
    totalColorPixelCount = savedColorPixelCount;
  } else {
    totalColorPixelCount = 240;  // Default
  }
  Serial.print("Loaded total color pixel count: ");
  Serial.println(totalColorPixelCount);
  
  // Load total effects pixel count (2 bytes, little endian)
  uint16_t savedEffectsPixelCount = EEPROM.read(EEPROM_ADDR_TOTAL_EFFECTS_PIXEL_COUNT) |
                             (EEPROM.read(EEPROM_ADDR_TOTAL_EFFECTS_PIXEL_COUNT + 1) << 8);
  if (savedEffectsPixelCount >= 1 && savedEffectsPixelCount <= MAX_EFFECTS_PIXELS) {
    totalEffectsPixelCount = savedEffectsPixelCount;
  } else {
    totalEffectsPixelCount = 104;  // Default
  }
  Serial.print("Loaded total effects pixel count: ");
  Serial.println(totalEffectsPixelCount);
  
  
  
  // Load cycler config
  cyclerSpeed = EEPROM.read(EEPROM_ADDR_CYCLER_CONFIG);
  if (cyclerSpeed < 25 || cyclerSpeed > 250) {
    cyclerSpeed = 50;  // Default
  }
  cyclerPixels = EEPROM.read(EEPROM_ADDR_CYCLER_CONFIG + 2) | (EEPROM.read(EEPROM_ADDR_CYCLER_CONFIG + 3) << 8);
  if (cyclerPixels < 1 || cyclerPixels > MAX_EFFECTS_PIXELS) {
    cyclerPixels = min(MAX_EFFECTS_PIXELS, 104);  // Default within bounds
  }
  
  // Load new cycler parameters (with backward compatibility)
  uint8_t style = EEPROM.read(EEPROM_ADDR_CYCLER_CONFIG + 4);
  if (style <= 4) {
    cyclerStyle = style;
  } else {
    cyclerStyle = 0;  // Default
  }
  
  uint8_t density = EEPROM.read(EEPROM_ADDR_CYCLER_CONFIG + 5);
  if (density >= 10 && density <= 200) {
    cyclerDensity = density;
  } else {
    cyclerDensity = 80;  // Default
  }
  
  int8_t dir = (int8_t)EEPROM.read(EEPROM_ADDR_CYCLER_CONFIG + 6);
  if (dir == 1 || dir == -1) {
    cyclerDirection = dir;
  } else {
    cyclerDirection = 1;  // Default
  }
  
  // Load gradient settings
  uint8_t numColors = EEPROM.read(EEPROM_ADDR_CYCLER_CONFIG + 7);
  if (numColors >= 2 && numColors <= 5) {
    cyclerGradientNumColors = numColors;
  } else {
    cyclerGradientNumColors = 2;  // Default
  }
  
  uint8_t pixelsPerSeg = EEPROM.read(EEPROM_ADDR_CYCLER_CONFIG + 8);
  if (pixelsPerSeg <= 20) {
    cyclerGradientPixelsPerSegment = pixelsPerSeg;
  } else {
    cyclerGradientPixelsPerSegment = 8;  // Default
  }
  
  // Load gradient colors (5 colors × 3 RGB = 15 bytes)
  for (int i = 0; i < 5; i++) {
    for (int j = 0; j < 3; j++) {
      cyclerGradientColors[i][j] = EEPROM.read(EEPROM_ADDR_CYCLER_CONFIG + 9 + (i * 3) + j);
    }
  }
  uint8_t blendMode = EEPROM.read(EEPROM_ADDR_CYCLER_CONFIG + 24);
  if (blendMode == GRADIENT_BLEND_RGB) {
    cyclerGradientBlendMode = GRADIENT_BLEND_RGB;
  } else {
    cyclerGradientBlendMode = GRADIENT_BLEND_HSV;
  }
  
  // Load single color config
  singleColorR = EEPROM.read(EEPROM_ADDR_SINGLE_COLOR_CONFIG);
  singleColorG = EEPROM.read(EEPROM_ADDR_SINGLE_COLOR_CONFIG + 1);
  singleColorB = EEPROM.read(EEPROM_ADDR_SINGLE_COLOR_CONFIG + 2);
  singleColorPixels = EEPROM.read(EEPROM_ADDR_SINGLE_COLOR_CONFIG + 4) | (EEPROM.read(EEPROM_ADDR_SINGLE_COLOR_CONFIG + 5) << 8);
  if (singleColorPixels < 1 || singleColorPixels > MAX_EFFECTS_PIXELS) {
    singleColorPixels = min(MAX_EFFECTS_PIXELS, 104);  // Default
  }
  
  // Load pixel chase config
  pixelChaseSpeed = EEPROM.read(EEPROM_ADDR_PIXEL_CHASE_CONFIG);
  if (pixelChaseSpeed < 25 || pixelChaseSpeed > 150) {
    pixelChaseSpeed = 50;  // Default
  }
  pixelChaseR = EEPROM.read(EEPROM_ADDR_PIXEL_CHASE_CONFIG + 1);
  pixelChaseG = EEPROM.read(EEPROM_ADDR_PIXEL_CHASE_CONFIG + 2);
  pixelChaseB = EEPROM.read(EEPROM_ADDR_PIXEL_CHASE_CONFIG + 3);
  pixelChasePixelCount = EEPROM.read(EEPROM_ADDR_PIXEL_CHASE_CONFIG + 4) | (EEPROM.read(EEPROM_ADDR_PIXEL_CHASE_CONFIG + 5) << 8);
  if (pixelChasePixelCount < 1 || pixelChasePixelCount > MAX_EFFECTS_PIXELS) {
    pixelChasePixelCount = min(MAX_EFFECTS_PIXELS, 10);  // Default
  }
  
  clampColorPixelDependentValues();
  clampEffectsPixelDependentValues();

  Serial.println("Settings loaded from EEPROM");
}

// Save all settings to EEPROM
void saveSettings() {
  // Write magic number to indicate EEPROM is initialized
  EEPROM.write(EEPROM_ADDR_MAGIC, EEPROM_MAGIC & 0xFF);
  EEPROM.write(EEPROM_ADDR_MAGIC + 1, (EEPROM_MAGIC >> 8) & 0xFF);
  
  // Save current mode
  EEPROM.write(EEPROM_ADDR_CURRENT_MODE, currentMode);
  
  // Save global brightness
  EEPROM.write(EEPROM_ADDR_GLOBAL_BRIGHTNESS, globalBrightness);
  
  // Save pixel color order
  EEPROM.write(EEPROM_ADDR_COLOR_ORDER, pixelColorOrder);
  
  // Save Color total pixel count
  EEPROM.write(EEPROM_ADDR_TOTAL_COLOR_PIXEL_COUNT, totalColorPixelCount & 0xFF);
  EEPROM.write(EEPROM_ADDR_TOTAL_COLOR_PIXEL_COUNT + 1, (totalColorPixelCount >> 8) & 0xFF);
  
  // Save Effects total pixel count
  EEPROM.write(EEPROM_ADDR_TOTAL_COLOR_PIXEL_COUNT, totalEffectsPixelCount & 0xFF);
  EEPROM.write(EEPROM_ADDR_TOTAL_COLOR_PIXEL_COUNT + 1, (totalEffectsPixelCount >> 8) & 0xFF);
  
  
  // Save cycler config
  EEPROM.write(EEPROM_ADDR_CYCLER_CONFIG, cyclerSpeed);
  EEPROM.write(EEPROM_ADDR_CYCLER_CONFIG + 2, cyclerPixels & 0xFF);
  EEPROM.write(EEPROM_ADDR_CYCLER_CONFIG + 3, (cyclerPixels >> 8) & 0xFF);
  EEPROM.write(EEPROM_ADDR_CYCLER_CONFIG + 4, cyclerStyle);
  EEPROM.write(EEPROM_ADDR_CYCLER_CONFIG + 5, cyclerDensity);
  EEPROM.write(EEPROM_ADDR_CYCLER_CONFIG + 6, (uint8_t)cyclerDirection);
  EEPROM.write(EEPROM_ADDR_CYCLER_CONFIG + 7, cyclerGradientNumColors);
  EEPROM.write(EEPROM_ADDR_CYCLER_CONFIG + 8, cyclerGradientPixelsPerSegment);
  
  // Save gradient colors (5 colors × 3 RGB = 15 bytes)
  for (int i = 0; i < 5; i++) {
    for (int j = 0; j < 3; j++) {
      EEPROM.write(EEPROM_ADDR_CYCLER_CONFIG + 9 + (i * 3) + j, cyclerGradientColors[i][j]);
    }
  }
  EEPROM.write(EEPROM_ADDR_CYCLER_CONFIG + 24, cyclerGradientBlendMode);
  
  // Save single color config
  EEPROM.write(EEPROM_ADDR_SINGLE_COLOR_CONFIG, singleColorR);
  EEPROM.write(EEPROM_ADDR_SINGLE_COLOR_CONFIG + 1, singleColorG);
  EEPROM.write(EEPROM_ADDR_SINGLE_COLOR_CONFIG + 2, singleColorB);
  EEPROM.write(EEPROM_ADDR_SINGLE_COLOR_CONFIG + 4, singleColorPixels & 0xFF);
  EEPROM.write(EEPROM_ADDR_SINGLE_COLOR_CONFIG + 5, (singleColorPixels >> 8) & 0xFF);
  
  // Save pixel chase config
  EEPROM.write(EEPROM_ADDR_PIXEL_CHASE_CONFIG, pixelChaseSpeed);
  EEPROM.write(EEPROM_ADDR_PIXEL_CHASE_CONFIG + 1, pixelChaseR);
  EEPROM.write(EEPROM_ADDR_PIXEL_CHASE_CONFIG + 2, pixelChaseG);
  EEPROM.write(EEPROM_ADDR_PIXEL_CHASE_CONFIG + 3, pixelChaseB);
  EEPROM.write(EEPROM_ADDR_PIXEL_CHASE_CONFIG + 4, pixelChasePixelCount & 0xFF);
  EEPROM.write(EEPROM_ADDR_PIXEL_CHASE_CONFIG + 5, (pixelChasePixelCount >> 8) & 0xFF);
  
  // Commit changes to EEPROM
  EEPROM.commit();
  Serial.println("Settings saved to EEPROM");
}

// ============================================================================
// MARK: SETUP
// ARDUINO SETUP FUNCTION - Runs once at startup
// ============================================================================

void setup() {
  // This function initializes all hardware and prepares the system for operation
  
  // Initialize Serial communication for debugging
  // 115200 baud = 115,200 bits per second (fast enough for debug output)
  Serial.begin(115200);
  delay(SERIAL_INIT_DELAY_MS);  // Wait for Serial to initialize (some boards need this)
  Serial.println("ESP32-C3 Pixel-Train");
  // Print startup message so we know the program is running

  deviceHostname = generateUniqueHostname();
  Serial.print("Device hostname initialized to: ");
  Serial.println(deviceHostname);

  // Initialize EEPROM for persistent storage
  EEPROM.begin(EEPROM_SIZE);
  loadSettings();  // Load saved settings from EEPROM
  clampColorPixelDependentValues();  // Ensure defaults are within valid bounds
  clampEffectsPixelDependentValues();  // Ensure defaults are within valid bounds

  colorSetup();
  
  effectsSetup();

  // Initialize button for mode cycling
  // Button connects to GND, uses internal pull-up resistor
  // Pressing button pulls pin LOW, triggering FALLING edge interrupt
  // DISABLED - power sag causing spurious triggers
  // pinMode(BUTTON_PIN, INPUT_PULLUP);
  // attachInterrupt(digitalPinToInterrupt(BUTTON_PIN), onButtonISR, FALLING);
  Serial.println("Button DISABLED - use web interface for mode switching");

  // Initialize WiFi and web server
  // This enables remote control via web interface
  setupWiFi();
  setupWebServer();
  
  // Initialize OTA (Over-The-Air) update support
  // This allows uploading new firmware wirelessly without USB cable
  setupArduinoOTA();
  // After this, device supports:
  // 1. Arduino IDE: Tools -> Upload Using Network (select device from list)
  // 2. Web browser: http://<device-ip>/update (upload .bin file)
  
  // After this, device is accessible via web browser at the IP address shown


  // Initialize random number generator for random color organ mode
  randomSeed(analogRead(0));  // Use unconnected analog pin for seed
  
  
  // Load saved mode from EEPROM (already loaded in loadSettings())
  // If a mode was saved, activate it directly without red feedback delay
  // Otherwise start in OFF mode
  if (currentMode == MODE_OFF) {
    // No saved mode or saved mode was OFF - start normally
    colorPixels->clear();
    colorPixels->show();
    effectsPixels->clear();
    effectsPixels->show();
  } else {
    // Restore saved mode (activate directly without red feedback on startup)
    Serial.print("Restoring saved mode: ");
    Serial.println(currentMode);
    activateModeDirect(currentMode);
  }

  Serial.println("Ready. Access web interface at http://");
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print(WiFi.localIP().toString());
  } else {
    Serial.print("(WiFi not connected)");
  }
  Serial.println();
  // Print ready message - system is now initialized and waiting for commands
}

// ============================================================================
// Each group of lights gets a separate setup 
// ============================================================================

void colorSetup() {
  // The Color group are all the colored background pixels. 
  // Not animated (yet)
  // Initialize NeoPixel library and LED strip
  // Create pixels object with current color order
  uint8_t colorOrder = (pixelColorOrder == COLOR_ORDER_GRB) ? NEO_GRB : NEO_RGB;
  colorPixels = new Adafruit_NeoPixel(totalColorPixelCount, COLOR_PIN, colorOrder + NEO_KHZ800);
  colorPixels->begin();  // Start the NeoPixel library (sets up timing, etc.)
  colorPixels->setBrightness(255);  // Set global brightness to maximum (255 = 100%)
                               // Note: We still cap individual pixels at MAX_BRIGHT (128)
                               // This global setting is a library-level limit
                               // Per-pixel brightness (in updateLEDs) is what actually controls LEDs

  // Quick self-test: flash all LEDs dim red to verify they're working
  // This helps diagnose hardware issues before audio processing starts
  colorPixels->clear();  // Turn off all LEDs first
  for (int i = 0; i < totalColorPixelCount; ++i) {
    colorPixels->setPixelColor(i, colorPixels->Color(LED_SELF_TEST_RED, LED_SELF_TEST_GREEN, LED_SELF_TEST_BLUE));
  }
  colorPixels->show();  // Update LEDs (they should all glow dim red)
  delay(TEST_LED_DELAY_MS);    // Wait so user can see the test
  colorPixels->clear(); // Turn off all LEDs
  colorPixels->show();  // Update LEDs (they should all turn off)
  // If LEDs don't light up here, there's a hardware/wiring problem

}

void effectsSetup() {
  // The Effects group are the wheels, smoke, and drive shaft thingie
  // These get animated.
  // Initialize NeoPixel library and LED strip
  // Create pixels object with current color order
  uint8_t colorOrder = (pixelColorOrder == COLOR_ORDER_GRB) ? NEO_GRB : NEO_RGB;
  effectsPixels = new Adafruit_NeoPixel(totalEffectsPixelCount, EFFECTS_PIN, colorOrder + NEO_KHZ800);
  effectsPixels->begin();  // Start the NeoPixel library (sets up timing, etc.)
  effectsPixels->setBrightness(255);  // Set global brightness to maximum (255 = 100%)
                               // Note: We still cap individual pixels at MAX_BRIGHT (128)
                               // This global setting is a library-level limit
                               // Per-pixel brightness (in updateLEDs) is what actually controls LEDs

  // Quick self-test: flash all LEDs dim red to verify they're working
  // This helps diagnose hardware issues before audio processing starts
  effectsPixels->clear();  // Turn off all LEDs first
  for (int i = 0; i < totalEffectsPixelCount; ++i) {
    effectsPixels->setPixelColor(i, effectsPixels->Color(LED_SELF_TEST_RED, LED_SELF_TEST_GREEN, LED_SELF_TEST_BLUE));
  }
  effectsPixels->show();  // Update LEDs (they should all glow dim red)
  delay(TEST_LED_DELAY_MS);    // Wait so user can see the test
  effectsPixels->clear(); // Turn off all LEDs
  effectsPixels->show();  // Update LEDs (they should all turn off)
  // If LEDs don't light up here, there's a hardware/wiring problem

}

// ============================================================================
// MARK: ARDUINO MAIN LOOP - Runs continuously
// ============================================================================
void loop() {
  // This function handles web server requests and runs the appropriate mode handler
  // Mode switching is handled with visual feedback (1 second red display)
  
  // Handle web server requests (non-blocking)
  // This checks for incoming HTTP requests and processes them
  server.handleClient();
  
  // Handle OTA (Over-The-Air) update requests (non-blocking)
  // This checks for incoming OTA uploads from Arduino IDE or web browser
  // Must be called frequently in loop() to process OTA packets
  ArduinoOTA.handle();
  
  // Yield to WiFi/OTA every loop (prevents timeout during heavy audio/LED updates)
  yield();  // Arduino yield
  vTaskDelay(1 / portTICK_PERIOD_MS);  // FreeRTOS yield (safer for C3)
  
  // Note: mDNS runs automatically after MDNS.begin() - no update() call needed
  
  // Check WiFi connection status periodically
  checkWiFiConnection();
  
  
  // FIXME: disabling RST button
  // Check for button press (mode cycling)
  // Button ISR sets flag, we process it here in main loop
//   if (g_buttonPressed) {
//     g_buttonPressed = false;  // Clear flag
//     
//       
//       // Restore previous mode
//       if (previousMode != MODE_OFF) {
//         switchMode(previousMode);
//       } else {
//         currentMode = MODE_OFF;
//         effectsPixels->clear();
//         effectsPixels->show();
//       }
//       
//       Serial.println("Mapping mode stopped via button press");
//       return;  // Exit early, don't process normal mode cycling
//     }
//     
//     // Cycle to next mode
//     Mode nextMode;
//     switch (currentMode) {
//       case MODE_OFF:
//         nextMode = MODE_CYCLER;
//         break;
//       case MODE_CYCLER:
//         nextMode = MODE_PIXEL_CHASE;
//         break;
//       case MODE_PIXEL_CHASE:
//         nextMode = MODE_WHEELS;
//         break;
//       case MODE_WHEELS:
//         nextMode = MODE_SINGLE_COLOR;
//         break;
//       case MODE_SINGLE_COLOR:
//         nextMode = MODE_CYCLER;
//         break;
//       default:
//         nextMode = MODE_OFF;  // Safety fallback
//         break;
//     }
//     
//     // Switch to next mode (will show red feedback)
//     switchMode(nextMode);
//     Serial.print("Button pressed: cycling to mode ");
//     Serial.println(nextMode);
//   
//   
  // If we're in mapping mode, run flashing pattern and skip other modes
  if (isMappingMode) {
    updateMappingFlash();
    delay(5);  // allow WiFi/OTA to run
    return;
  }
  
  // Check if mode switch red feedback period has elapsed
  // If a mode switch was requested, wait 1 second with red LEDs before activating
  checkModeSwitch();
  
  // If we're in mode switching state, show red LEDs and wait
  // Don't run any mode handlers until switch is complete
  if (modeSwitching) {
    // Keep showing red LEDs (already set in switchMode())
    // Just wait for the timer to complete
    delay(10);  // Small delay to prevent tight loop
    return;
  }
  
  // Run the appropriate mode handler based on current mode
  // Each mode has its own processing loop
  switch (currentMode) {
    case MODE_OFF:
      // Off mode: all LEDs off, minimal processing
      modeOff();
      delay(100);  // Small delay to prevent tight loop
      break;
      
    case MODE_CYCLER:
      // Cycler mode: color chasing effect
      // This creates a smooth rainbow wave across the LEDs
      modeCycler();
      // Timing is controlled by delay() in modeCycler()
      break;
      
    case MODE_PIXEL_CHASE:
      // Pixel chase mode: cycles through LEDs one at a time
      modePixelChase();
      // Timing is controlled by delay() in modePixelChase()
      break;
      
    case MODE_SINGLE_COLOR:
      // Single color mode: solid color across all LEDs
      // LEDs are updated when color/brightness changes, so minimal processing needed
      // Just ensure LEDs stay updated (in case of any issues)
      modeSingleColor();
      delay(100);  // Small delay to prevent tight loop
      break;
      
    case MODE_TRAIN_WHEELS:
      // Animate train wheels
      modeTrainWheels();
      delay(100);  // Small delay to prevent tight loop
      break;
      
      
    // Future modes can be added here:
    // case MODE_COLOR_WHEEL:
    //   modeColorWheel();
    //   break;
    // case MODE_PASTEL_RAINBOW:
    //   modePastelRainbow();
    //   break;
  }
}

// !!!: the last tag type that BBedit uses
// The list is: FIXME, TODO, MARK, ???, !!!
// Works in markdown too, it seems.