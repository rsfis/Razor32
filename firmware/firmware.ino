#include <Arduino.h>
#include <esp_heap_caps.h>
#include <esp_task_wdt.h>
#include <LovyanGFX.hpp>
#include <SD.h>
#include <ArduinoJson.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <algorithm>
#include <NimBLEDevice.h>
#include "time.h"
#include <vector>
#include <string>
#include <freertos/semphr.h>
#include <freertos/queue.h>
#include <esp_timer.h>
#include <atomic>
#include <cstring>
#include <stdarg.h>
#include <stdio.h>
#include <math.h>
#include <new>
#include <Update.h>
#include <esp_http_client.h>
#include <esp_crt_bundle.h>
#include <unzipLIB.h>   // biblioteca "UnzipLIB" (bitbank2): Library Manager

// Arduino compiles with -Os (size). Pixel loops (shapes, fonts, frame copy) want speed.
#pragma GCC optimize ("O3")

//Key Pins (3 rows x 10 columns matrix)
//Y1   8
//Y2   21
//Y3   41
//X1   48
//X2   45
//X3   17
//X4   16
//X5   40
//X6   18
//X7   42
//X8   39
//X9   47
//X10  7

#define KERNEL_VERSION "v0.7.1"

// ----- OTA via GitHub Releases -----
#ifndef OTA_REPO
#define OTA_REPO "rsfis/razor32"            // swap for a test repo to rehearse
#endif
#define OTA_SENTINEL "::ota::"              // "program" that closes the Lua VM and leaves the kernel owning the display
#define OTA_FW_ASSET "razoros_firmware.bin" // mandatory in the release
#define OTA_ZIP_ASSET "razoros_microsd.zip" // optional (SD files)
#define OTA_API_URL "https://api.github.com/repos/" OTA_REPO "/releases/latest"
#define OTA_JSON_MAX 49152
#define JSON_MERGE_CAP 8192
#define OTA_TLS_MIN_FREE (60 * 1024)   // minimum free internal RAM for TLS (handshake + 2 buffers of 16 KB) with the 12 KB task: below this, check with the Lua VM closed
static void otaBootCheck();   // used by syncTime()

#define LUA_HEAP_LIMIT (7 * 1024 * 1024)
// Task stacks live in INTERNAL RAM. The Lua task used to take 48 KB (and the boot animation task another 48 KB for a trivial
// loop). Every KB here is a KB the 3D buffers (z + 2 colors, ~75 KB each) can use. The Lua task logs its stack high-water mark
// when a program ends ("[LUA] stack ..."): if "min free" is always > 8 KB you can lower LUA_TASK_STACK further.
#ifndef LUA_TASK_STACK
#define LUA_TASK_STACK 8192   // sys.lua uses only ~3.5 KB (log "[LUA] stack ... min free"); frees internal RAM for the OTA check TLS
#endif
#define BOOT_TASK_STACK 6144
#define KERNEL_TASK_STACK 12288   // the OTA check (TLS) runs in kernelTask: needs more stack than the old 8 KB

#define SD_CS 4

// KEYBOARD MATRIX SIZE (#define, not const int, so it already exists when the IDE generates function prototypes)
#define KB_ROWS 3
#define KB_COLS 10

#define LUA_SPRITE_DEFINITION "Display.Sprite"
#define LUA_CLEAR_SCREEN_DEFINITION "Display_ClearScreen"
#define LUA_UPDATE_SCREEN_DEFINITION "Display_UpdateScreen"
#define LUA_GET_FREE_MEMORY_DEFINITION "OS_GetFreeMemory"
#define LUA_GET_MEMORY_SIZE_DEFINITION "OS_GetMemorySize"
#define LUA_GET_FREE_HEAP_MEMORY_DEFINITION "OS_GetFreeHeapMemory"
#define LUA_GET_HEAP_MEMORY_SIZE_DEFINITION "OS_GetHeapMemorySize"
#define LUA_GET_CPU_TEMPERATURE_DEFINITION "OS_GetCPUTemperature"
#define LUA_GET_TIME_DEFINITION "OS_GetTime"
#define LUA_GET_LUA_HEAP_USAGE_DEFINITION "OS_GetLuaVMHeapMemoryUsage"
#define LUA_GET_USER_USERNAME_DEFINITION "OS_GetUserUsername"
#define LUA_GET_USER_PASSWORD_DEFINITION "OS_GetUserPassword"
#define LUA_OS_SLEEP_DEFINITION "OS_Sleep"
#define LUA_OS_RESTART_DEFINITION "OS_Restart"
#define LUA_OS_START_PROGRAM_DEFINITION "OS_StartProgram"
#define LUA_OS_GET_KERNEL_VERSION_DEFINITION "OS_GetKernelVersion"
#define LUA_OS_SAVE_BIOS_CONFIGURATION_DEFINITION "OS_SaveBiosConfig"
#define LUA_OS_SAVE_SYSTEM_CONFIGURATION_DEFINITION "OS_SaveSystemConfig"
#define LUA_OS_SAVE_USER_CONFIGURATION_DEFINITION "OS_SaveUserConfig"
#define LUA_OS_SET_BIOS_CONFIG_INTEGER_KEY "OS_SetBiosConfigIntegerKey"
#define LUA_OS_SET_BIOS_CONFIG_STRING_KEY "OS_SetBiosConfigStringKey"
#define LUA_OS_SET_SYSTEM_CONFIG_INTEGER_KEY "OS_SetSystemConfigIntegerKey"
#define LUA_OS_SET_SYSTEM_CONFIG_STRING_KEY "OS_SetSystemConfigStringKey"
#define LUA_OS_SET_USER_CONFIG_INTEGER_KEY "OS_SetUserConfigIntegerKey"
#define LUA_OS_SET_USER_CONFIG_STRING_KEY "OS_SetUserConfigStringKey"
#define LUA_OS_SET_KEYBOARD_DELAY_DEFINITION "OS_SetKeyboardDelay"
#define LUA_OS_SET_MAX_FRAMERATE_DEFINITION "OS_SetMaxFramerate"
#define LUA_OS_GET_PRESSED_KEY_DEFINITION "OS_GetPressedKey"
#define LUA_OS_IS_KEY_PRESSED_DEFINITION "OS_IsKeyPressed"
#define LUA_OS_HAS_MOUSE_CONNECTED_DEFINITION "OS_HasMouseConnected"
#define LUA_OS_GET_MOUSE_POSITION_DEFINITION "OS_GetMousePosition"
#define LUA_OS_IS_MOUSE1_PRESSED_DEFINITION "OS_IsMouse1Pressed"
#define LUA_OS_IS_MOUSE2_PRESSED_DEFINITION "OS_IsMouse2Pressed"
#define LUA_OS_GET_MOUSE_SCROLL_DELTA_DEFINITION "OS_GetMouseScrollDelta"
#define LUA_OS_GET_MOUSE_DELTA_DEFINITION "OS_GetMouseDelta"
#define LUA_OS_UPDATE_MOUSE_TASK_DEFINITION "OS_UpdateMouseTask"
#define LUA_OS_IS_WIFI_ENABLED_DEFINITION "OS_IsWifiEnabled"
#define LUA_OS_IS_BLUETOOTH_ENABLED_DEFINITION "OS_IsBluetoothEnabled"
#define LUA_OS_ENABLE_WIFI_DEFINITION "OS_EnableWifi"
#define LUA_OS_DISABLE_WIFI_DEFINITION "OS_DisableWifi"
#define LUA_OS_ENABLE_BLUETOOTH_DEFINITION "OS_EnableBluetooth"
#define LUA_OS_GET_CONNECTED_BLUETOOTH_NAME_DEFINITION "OS_GetConnectedBluetoothName"
#define LUA_OS_DISABLE_BLUETOOTH_DEFINITION "OS_DisableBluetooth"
#define LUA_DISPLAY_DRAW_RECT_DEFINITION "Display_DrawRect"
#define LUA_DISPLAY_DRAW_ELIPSE_DEFINITION "Display_DrawElipse"
#define LUA_DISPLAY_DRAW_ARC_DEFINITION "Display_DrawArc"
#define LUA_OS_GET_FOUND_WIFI_NETWORKS_DEFINITION "OS_GetFoundWifiNetworks"
#define LUA_OS_FORGET_WIFI_DEFINITION "OS_ForgetWifi"
#define LUA_OS_CONNECT_WIFI_DEFINITION "OS_ConnectWifi"
#define LUA_OS_GET_WIFI_STATUS_DEFINITION "OS_GetWifiStatus"
#define LUA_OS_GET_CONNECTED_WIFI_SSID_DEFINITION "OS_GetConnectedWifiSSID"
#define LUA_OS_IS_WIFI_SCANNING_DEFINITION "OS_IsWifiScanning"
#define LUA_DISPLAY_DRAW_POLIGON_DEFINITION "Display_DrawPoligon"
#define LUA_DISPLAY_DRAW_LINE_DEFINITION "Display_DrawLine"

// ===== WIFI / BLUETOOTH TOGGLE =====
// Key names in kbLayout (handled only by the kernel, Lua never receives them)
#define KEY_WIFI_TOGGLE "WifiToggle"
#define KEY_BLUETOOTH_TOGGLE "BluetoothToggle"
#define TOGGLE_KEY_COOLDOWN_MS 2000   // usage timer for the two keys
#define KERNEL_KEY_DEBUG 0            // 1 = print on Serial the keys the kernel sees (for diagnostics)
#define TOAST_DURATION_MS 1500        // duration of the quick on-screen notification

// ===== HOME =====
// Key handled by the kernel (page 2 + CAPSLOCK, like WifiToggle): kills the current program and loads /sys/src/sys.lua.
#define KEY_HOME "HOME"
#define HOME_PROGRAM_PATH "/sys/src/sys.lua"
#define HOME_RELOAD_IF_ALREADY_HOME 0   // 1 = HOME reloads sys.lua even if it is already the running program
#define HOME_FORCE_RESTART_MS 3000      // last resort: stuck Lua program (not calling any API) => esp_restart() (0 = disable)
#define KB_DEFAULT_DELAY_MS 300         // default keyboard anti-flood delay (OS_SetKeyboardDelay changes it; program switch restores)

// ===== DISPLAY (same display techniques as 3d_models) =====
#ifndef SPI_WRITE_HZ
#define SPI_WRITE_HZ 80000000
#endif
#ifndef ASYNC_PRESENT
#define ASYNC_PRESENT 1     // 1 = blit task on core 0 + 2 frame buffers (Lua draws frame N+1 while N goes over SPI)
#endif                      // 0 = 1 buffer; Display_UpdateScreen itself sends (still via DMA in internal RAM, sleeping during DMA)
#ifndef BLIT_SLEEP
#define BLIT_SLEEP 1        // 1 = sleep on a high-resolution timer while DMA runs (instead of busy-wait)
#endif
#define DMA_CHUNK_PIXELS (480 * 8)    // pixels per DMA block (2 buffers in internal RAM: ~15 KB; was 480*16 = ~30 KB)

const char* ntpServer = "pool.ntp.org";
long gmtOffset_sec = -3 * 3600;  // UTC-3
const int daylightOffset_sec = 0;

StaticJsonDocument<2048> BiosConfiguration;
StaticJsonDocument<2048> SystemConfiguration;
StaticJsonDocument<2048> UserConfiguration;

struct Sprite;

// Style of basic shapes (Display_DrawRect / Display_DrawElipse).
// Defined here at the top so it already exists when the IDE generates function prototypes.
struct ShapeStyle {
  bool hasFill = false;
  bool hasBorder = false;
  uint16_t fill = 0;
  uint16_t border = 0;
  int bw = 0;            // border thickness (px)
};

#define SHAPE_DEG2RAD 0.017453292f
#define SHAPE_POLY_MAX 64          // maximum vertices in Display_DrawPoligon
#define SHAPE_JOIN_MITER 0         // pointed corner (becomes bevel if angle is too tight)
#define SHAPE_JOIN_BEVEL 1         // cut corner
#define SHAPE_JOIN_ROUND 2         // rounded corner


// ===== R3D types early (Arduino auto-prototypes all functions before later structs) =====
struct Vec3 { float x, y, z; };
struct Mat4 { float m[4][4]; };
struct Model;           // defined later in R3D engine
struct MeshletBuild;    // defined later
struct RzMesh;          // packed mesh header from .rzobj
struct LuaModel3D;      // Lua userdata wrapper
struct TexCell { int x0, y0; int r0, r1, cx0, cx1; uint32_t e00, e10, e01, e11; };   // cache of the texture filter's 2x2 cell (see texel3c)
// (at the top: Arduino generates prototypes of FORCE_INLINE functions before the types defined further below)
// Hi-Z of ONE band (each raster context has its own: no sharing between cores).
// t[] holds, per 8x8 tile, the SMALLEST z already written (z = scaled 1/w; larger = closer). Since the z-buffer only grows, a stale
// Hi-Z remains conservative: it never occludes anything visible. A tile with any still-empty pixel has minimum 0 and never occludes.
struct HiZ {
  uint16_t* t;
  int tw;              // tiles per row
  int y0, y1;          // band [y0,y1)
  int since;           // meshlets drawn since the last rebuild
  int refresh;         // current rebuild interval (adaptive, persists across frames: HIZ_REFRESH..HIZ_REFRESH_MAX)
  int hits;            // occluded meshlets/triangles since the last rebuild
  bool valid;
};


// ===== KERNEL SERVICES (forward declarations) =====
void kernelLuaCheckpoint();                 // point where the Lua task can be paused by the kernel
void kernelShowToast(const char* msg);
bool kernelAskConnectBluetooth(const char* name, const char* addr);
volatile bool toastActive = false;
static void r3dReleaseBuf(int idx);                                   // returns a 3D color buffer to the pool (defined in R3D section)
static const uint16_t* r3dLayerPtr(int idx, int* w, int* h);          // pixels + size of a 3D color buffer

// ===== Lua headers =====
extern "C" {
  #include "lua.h"
  #include "lauxlib.h"
  #include "lualib.h"
}

class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_ST7796 _panel_instance;
  lgfx::Bus_SPI _bus_instance;
  lgfx::Light_PWM _light_instance;

public:
  LGFX(void)
  {
    { // SPI
      auto cfg = _bus_instance.config();
      cfg.spi_host = SPI2_HOST;
      cfg.spi_mode = 0;
      cfg.freq_write = SPI_WRITE_HZ;
      cfg.freq_read  = 20000000;
      cfg.spi_3wire  = false;
      cfg.use_lock   = true;
      cfg.dma_channel = SPI_DMA_CH_AUTO;
      cfg.pin_sclk = 14;
      cfg.pin_mosi = 13;
      cfg.pin_miso = 12;
      cfg.pin_dc   = 9;
      _bus_instance.config(cfg);
      _panel_instance.setBus(&_bus_instance);
    }

    { // ST7796 Panel
      auto cfg = _panel_instance.config();
      cfg.pin_cs  = 10;
      cfg.pin_rst = 11;
      cfg.pin_busy = -1;

      cfg.memory_width  = 320;
      cfg.memory_height = 480;
      cfg.panel_width   = 320;
      cfg.panel_height  = 480;

      cfg.offset_x = 0;
      cfg.offset_y = 0;

      cfg.readable   = false;
      cfg.invert     = true;    // ⚠️ leave true
      cfg.rgb_order  = false;   // ⚠️ force BGR mode (most of these screens use it)
      cfg.dlen_16bit = false;
      cfg.bus_shared = true;

      _panel_instance.config(cfg);
    }

    { // Backlight
      auto cfg = _light_instance.config();
      cfg.pin_bl = 38;
      cfg.invert = false;
      cfg.freq   = 10000;
      cfg.pwm_channel = 7;
      _light_instance.config(cfg);
      _panel_instance.setLight(&_light_instance);
    }

    setPanel(&_panel_instance);
  }
};

LGFX tft;

// Two frame buffers (PSRAM): Lua draws on one while the other goes over SPI (see DISPLAY ENGINE).
// 'frame' remains the name used throughout the code: always points to the buffer Lua is currently drawing on.
static LGFX_Sprite frameBuf0(&tft);
static LGFX_Sprite frameBuf1(&tft);
static LGFX_Sprite* const frameBufs[2] = { &frameBuf0, &frameBuf1 };
static LGFX_Sprite* gDrawFrame = &frameBuf0;
static int gDrawIdx = 0;
#define frame (*gDrawFrame)

// ===== DIRTY RECT TRACKING =====
// Instead of clearing/sending the entire screen every Display_ClearScreen()/Display_UpdateScreen() cycle, we track
// the regions that were actually drawn (Sprite:draw(), Font:drawString(), shapes) between a clear and the
// following update, and only touch those regions in PSRAM and on SPI.
// BEFORE: a single rectangle (union of everything). Two elements far from each other (e.g. status bar + icon in
// opposite corner) made the UNION cover almost the entire screen. NOW: a small list of up to DIRTY_MAX rectangles;
// two rectangles are only merged when the union rectangle costs almost the same as the two separate ones.
#define DIRTY_MAX 6
#define DIRTY_MERGE_SLACK 512   // "free" pixels tolerated when merging (~ fixed cost of one more window + DMA)

struct IRect { int16_t x, y, w, h; };
struct DirtyList {
  IRect r[DIRTY_MAX];
  int n = 0;
};

DirtyList frameDirtyAccum;  // what was drawn in THIS frame (between clear and update)
DirtyList frameDirtyPrev;   // what was drawn (and therefore remained visible) in the previous frame
bool frameEverPushed = false;

// Temporary/bulk buffers (PNG file, Lua script text...) go to PSRAM first so they never fragment or consume internal RAM.
static inline void* psramFirstAlloc(size_t n) {
  void* p = heap_caps_malloc(n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  return p ? p : malloc(n);            // free() accepts both
}

void clampRectToScreen(int &x, int &y, int &w, int &h) {
  if (x < 0) { w += x; x = 0; }
  if (y < 0) { h += y; y = 0; }
  if (x + w > tft.width())  w = tft.width()  - x;
  if (y + h > tft.height()) h = tft.height() - y;
  if (w < 0) w = 0;
  if (h < 0) h = 0;
}

static inline int irArea(const IRect& a) { return (int)a.w * (int)a.h; }

static inline IRect irUnion(const IRect& a, const IRect& b) {
  const int x1 = min((int)a.x, (int)b.x), y1 = min((int)a.y, (int)b.y);
  const int x2 = max((int)a.x + a.w, (int)b.x + b.w), y2 = max((int)a.y + a.h, (int)b.y + b.h);
  IRect r;
  r.x = (int16_t)x1; r.y = (int16_t)y1; r.w = (int16_t)(x2 - x1); r.h = (int16_t)(y2 - y1);
  return r;
}

// Add a rectangle to the list, funding with the existents when its worth
static void dlAdd(DirtyList& d, IRect nr) {
  for (;;) {                                   // cascade merge: the rectangle grows and may reach others
    int hit = -1;
    IRect u = nr;
    for (int i = 0; i < d.n; i++) {
      u = irUnion(d.r[i], nr);
      if (irArea(u) <= irArea(d.r[i]) + irArea(nr) + DIRTY_MERGE_SLACK) { hit = i; break; }
    }
    if (hit < 0) break;
    nr = u;
    d.r[hit] = d.r[--d.n];                     // remove the absorbed one
  }
  if (d.n < DIRTY_MAX) { d.r[d.n++] = nr; return; }

  // List full: merge the pair (including the new one) that generates the fewest extra pixels
  IRect t[DIRTY_MAX + 1];
  for (int i = 0; i < d.n; i++) t[i] = d.r[i];
  t[d.n] = nr;
  const int n = d.n + 1;
  int bi = 0, bj = 1, bw = 0x7FFFFFFF;
  for (int i = 0; i < n; i++) {
    for (int j = i + 1; j < n; j++) {
      const int waste = irArea(irUnion(t[i], t[j])) - irArea(t[i]) - irArea(t[j]);
      if (waste < bw) { bw = waste; bi = i; bj = j; }
    }
  }
  t[bi] = irUnion(t[bi], t[bj]);
  t[bj] = t[n - 1];
  d.n = n - 1;
  for (int i = 0; i < d.n; i++) d.r[i] = t[i];
}

void markDirty(int x, int y, int w, int h) {
  if (w <= 0 || h <= 0) return;
  clampRectToScreen(x, y, w, h);               // the list only stores rectangles inside the screen
  if (w <= 0 || h <= 0) return;
  IRect r;
  r.x = (int16_t)x; r.y = (int16_t)y; r.w = (int16_t)w; r.h = (int16_t)h;
  dlAdd(frameDirtyAccum, r);
}

// ---- DRAW COMMANDS: hash + rectangle of each, compared frame by frame ----
// Each Sprite:draw / Font:drawString / Display_Draw* records {hash of arguments, rectangle}. The frame is a deterministic
// function of the command list; if command i is equal to the previous frame's, only the pixels inside the rectangle
// of the commands that CHANGED (old + new) may have changed. So what goes to SPI is only that (a wallpaper
// redrawn every frame costs nothing extra on the bus). Any doubt => falls back to the old rule (previous + current).
static inline uint32_t hmix(uint32_t h, uint32_t v) {
  h ^= v; h *= 0x85EBCA6Bu; h ^= h >> 15; h *= 0xC2B2AE35u; h ^= h >> 13;
  return h;
}
static inline uint32_t hmixf(uint32_t h, float f) { uint32_t u; memcpy(&u, &f, 4); return hmix(h, u); }
static uint32_t hmixStr(uint32_t h, const char* t) {
  while (*t) h = hmix(h, (uint8_t)*t++);
  return hmix(h, 0xFFu);
}

#define CMD_MAX 128
struct CmdRec { uint32_t h; IRect r; };
static CmdRec gCmdBufA[CMD_MAX], gCmdBufB[CMD_MAX];
static CmdRec* gCmdCur = gCmdBufA;       // commands of the frame being drawn
static CmdRec* gCmdPrev = gCmdBufB;      // commands of the frame the panel shows
static int gCmdN = 0, gCmdPrevN = 0;
static bool gCmdOverflow = false;        // CMD_MAX exceeded in this frame => no diff
static bool gCmdPrevValid = false;       // painel == render(gCmdPrev)
static bool gClearedSinceUpdate = false; // the app called Display_ClearScreen in this frame (without a clear the diff is not guaranteed)

static void cmdRecord(uint32_t hash, int x, int y, int w, int h) {
  IRect r; r.x = 0; r.y = 0; r.w = 0; r.h = 0;
  if (w > 0 && h > 0) {
    clampRectToScreen(x, y, w, h);
    if (w > 0 && h > 0) { r.x = (int16_t)x; r.y = (int16_t)y; r.w = (int16_t)w; r.h = (int16_t)h; }
  }
  if (gCmdN < CMD_MAX) { gCmdCur[gCmdN].h = hash; gCmdCur[gCmdN].r = r; gCmdN++; }
  else gCmdOverflow = true;
  if (r.w > 0) dlAdd(frameDirtyAccum, r);
}

// ---- LAZY CLEAR ----
// Display_ClearScreen only notes what needs to go back to black. The memset happens on the 1st draw that does not cover everything
// (or on Display_UpdateScreen). An opaque sprite that covers the region (wallpaper) makes the memset useless.
static DirtyList gPendClear;

static void clearRectBlack(const IRect& r) {
  uint16_t* b = (uint16_t*)frame.getBuffer();
  if (!b) return;
  const int fw = (int)frame.width();
  if ((int)r.w == fw) {
    memset(b + (size_t)r.y * fw, 0, (size_t)fw * r.h * 2);
  } else {
    for (int j = 0; j < r.h; ++j)
      memset(b + (size_t)(r.y + j) * fw + r.x, 0, (size_t)r.w * 2);
  }
}

static void flushClear() {
  for (int i = 0; i < gPendClear.n; i++) clearRectBlack(gPendClear.r[i]);
  gPendClear.n = 0;
}

// Call before an OPAQUE draw at [x,x+w) x [y,y+h): if it covers all pending regions, discard the clear
static void flushClearUnless(int x, int y, int w, int h) {
  if (gPendClear.n == 0) return;
  clampRectToScreen(x, y, w, h);
  bool covered = (w > 0 && h > 0);
  for (int i = 0; covered && i < gPendClear.n; i++) {
    const IRect& r = gPendClear.r[i];
    if (!(r.x >= x && r.y >= y && r.x + r.w <= x + w && r.y + r.h <= y + h)) covered = false;
  }
  if (covered) gPendClear.n = 0; else flushClear();
}

static uint32_t gSpriteSerial = 0;

// ===== DISPLAY ENGINE =====
// Same ideas as the 3d_models blit:
//  - the dirty rectangle of the frame (PSRAM) goes to the panel in BLOCKS of lines copied to 2 DMA buffers in INTERNAL RAM
//    (alternating: while one block runs over SPI, the next is already being copied);
//  - while DMA runs, the task SLEEPS on a high-resolution timer instead of spinning in busy-wait and only spins the remainder
//    (the wake margin self-adjusts): CPU left for Wi-Fi / BLE / kernel;
//  - ASYNC_PRESENT: 2 frame buffers + blit task on core 0 (free/full queues);
//  - the toast is composited directly into the DMA blocks (like the FPS overlay of 3d_models): no extra SPI transaction or flicker.
static const int TOAST_X = 140, TOAST_Y = 6, TOAST_W = 200, TOAST_H = 26;

struct PresentJob { int16_t idx, n, layer; IRect r[DIRTY_MAX]; };

static DirtyList bufDirty[2];              // per frame buffer: region drawn ON IT (outside it is black)
static bool gAsync = false;
static uint16_t* gDmaBuf[2] = { nullptr, nullptr };
static QueueHandle_t gFreeQ = nullptr, gFullQ = nullptr;
static SemaphoreHandle_t gPresentMutex = nullptr;   // serializes ALL write access to the panel + the DMA buffers
static std::atomic<int> gJobsPending(0);
// 3D LAYER: Composite3DToFrame() no longer copies the 3D to the 2D buffer. It only "claims" the 3D color buffer as the BACKGROUND of
// the frame (gLayerSrcIdx); the display engine upscales 2x directly in the DMA blocks and puts the HUD (non-black pixels of the 2D buffer,
// only inside the dirty rectangles) on top. Without the 307 KB write to PSRAM + re-reading them.
static int gLayerSrcIdx = -1;      // pending layer of the frame being drawn (-1 = none)
static int gLayerPrevShown = 0;    // the last sent frame had a layer (the panel shows 3D outside the HUD)
static int gLastLayerIdx = -1;     // layer of the last sent frame (the kernel repaints the toast with it)
static std::atomic<int> gR3DPending(0);            // 3D frames queued / still going over SPI (3D blit task)
static volatile int gLastShownIdx = -1;             // buffer of the last sent frame (used to repaint toast/dialog)
static esp_timer_handle_t gBlitTimer = nullptr;
static volatile TaskHandle_t gBlitWaiter = nullptr;
static int gBlitMarginUs = 250;
static LGFX_Sprite toastSpr(&tft);                  // pre-rendered toast (internal RAM), composited into the DMA blocks
static uint16_t toastKey = 0;                       // raw value of the toast transparent color
static bool gToastOk = false;

static void blitTimerCb(void*) {
  TaskHandle_t t = gBlitWaiter;
  if (t) xTaskNotifyGive(t);
}

static inline void blitSleepUntil(int64_t deadlineUs) {
#if BLIT_SLEEP
  if (!gBlitTimer) return;
  const int64_t d = deadlineUs - (int64_t)gBlitMarginUs - esp_timer_get_time();
  if (d > 150) {
    esp_timer_stop(gBlitTimer);        // ensures the timer is stopped and no stale notification is pending
    ulTaskNotifyTake(pdTRUE, 0);
    if (esp_timer_start_once(gBlitTimer, (uint64_t)d) == ESP_OK)
      ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
  }
#else
  (void)deadlineUs;
#endif
}

// Overlays the toast on rows [y0, y0+rows) of the block (which covers columns [x0, x0+w)). Pixel == toastKey = transparent.
static void compositeToast(uint16_t* buf, int x0, int y0, int w, int rows) {
  const int ty0 = max(y0, TOAST_Y), ty1 = min(y0 + rows, TOAST_Y + TOAST_H);
  const int tx0 = max(x0, TOAST_X), tx1 = min(x0 + w, TOAST_X + TOAST_W);
  if (ty1 <= ty0 || tx1 <= tx0) return;
  const uint16_t* ts = (const uint16_t*)toastSpr.getBuffer();
  if (!ts) return;
  for (int ty = ty0; ty < ty1; ++ty) {
    uint16_t* d = buf + (size_t)(ty - y0) * w + (tx0 - x0);
    const uint16_t* sp = ts + (size_t)(ty - TOAST_Y) * TOAST_W + (tx0 - TOAST_X);
    for (int i = 0; i < tx1 - tx0; ++i) if (sp[i] != toastKey) d[i] = sp[i];
  }
}

// Upscales 1 row of the 3D (n pixels) to 2n pixels. PAIR=true writes BOTH output rows (d32 and e32) in the same loop:
// reads the 3D row once and doesn't need the memcpy from the 1st to the 2nd row.
template<bool PAIR>
static inline void layerUpRow(uint32_t* __restrict d32, uint32_t* __restrict e32, const uint16_t* sp, int n) {
  int i = 0;
  if (((uintptr_t)sp & 3) == 0) {                         // reads 2 3D pixels at a time
    const uint32_t* s32 = (const uint32_t*)sp;
    for (; i + 1 < n; i += 2) {
      const uint32_t p = *s32++;
      const uint32_t a = p & 0xFFFFu, b = p >> 16;
      const uint32_t da = a | (a << 16), db = b | (b << 16);
      d32[i] = da; d32[i + 1] = db;
      if (PAIR) { e32[i] = da; e32[i + 1] = db; }
    }
  }
  for (; i < n; ++i) {
    const uint32_t p = sp[i], dp = p | (p << 16);
    d32[i] = dp;
    if (PAIR) e32[i] = dp;
  }
}

// 3D background (lw x lh, upscaled 2x) on screen rows [y0, y0+rows) x columns [x0, x0+w) of block 'out' (w columns per row).
static void layerBlock(uint16_t* out, const uint16_t* ls, int lw, int lh, int x0, int y0, int w, int rows) {
  const bool fast = ((x0 | w) & 1) == 0 && x0 + w <= 2 * lw;   // x and w even: each 3D pixel becomes one 32-bit word
  int r = 0;
  while (r < rows) {
    int sy = (y0 + r) >> 1;
    if (sy >= lh) sy = lh - 1;
    int sy1 = (y0 + r + 1) >> 1;
    if (sy1 >= lh) sy1 = lh - 1;
    const bool pair = (r + 1 < rows) && (sy1 == sy);          // the 2 output rows come from the same 3D row
    uint16_t* d = out + (size_t)r * w;
    const uint16_t* sr = ls + (size_t)sy * lw;
    if (fast) {
      const uint16_t* sp = sr + (x0 >> 1);
      if (pair) layerUpRow<true>((uint32_t*)d, (uint32_t*)(d + w), sp, w >> 1);
      else      layerUpRow<false>((uint32_t*)d, nullptr, sp, w >> 1);
    } else {
      for (int i = 0; i < w; ++i) {
        int px = (x0 + i) >> 1;
        if (px >= lw) px = lw - 1;
        d[i] = sr[px];
      }
      if (pair) memcpy(d + w, d, (size_t)w * 2);
    }
    r += pair ? 2 : 1;
  }
}

// HUD over the background: pixels != 0 (black = transparent, as in sprites) of the 2D buffer inside dirty rectangle 'h'.
// Reads 2 pixels at a time (the HUD is almost all transparent and comes from PSRAM): an all-zero pair is skipped, an all-opaque pair is one 32-bit write.
static void hudOverlay(uint16_t* out, const uint16_t* fs, int stride, int x0, int y0, int w, int rows, const IRect& h) {
  const int ya = h.y > y0 ? (int)h.y : y0;
  const int yb = (h.y + h.h) < (y0 + rows) ? (int)(h.y + h.h) : (y0 + rows);
  const int xa = h.x > x0 ? (int)h.x : x0;
  const int xb = (h.x + h.w) < (x0 + w) ? (int)(h.x + h.w) : (x0 + w);
  if (yb <= ya || xb <= xa) return;
  const int n = xb - xa;
  for (int yy = ya; yy < yb; ++yy) {
    const uint16_t* sp = fs + (size_t)yy * stride + xa;
    uint16_t* d = out + (size_t)(yy - y0) * w + (xa - x0);
    int i = 0;
    if (((uintptr_t)sp & 2) && n > 0) { const uint16_t c = sp[0]; if (c) d[0] = c; i = 1; }
    for (; i + 1 < n; i += 2) {
      const uint32_t v = *(const uint32_t*)(sp + i);
      if (v == 0) continue;
      const uint16_t lo = (uint16_t)v, hi = (uint16_t)(v >> 16);
      if (lo && hi && (((uintptr_t)(d + i) & 2) == 0)) *(uint32_t*)(d + i) = v;
      else { if (lo) d[i] = lo; if (hi) d[i + 1] = hi; }
    }
    for (; i < n; ++i) { const uint16_t c = sp[i]; if (c) d[i] = c; }
  }
}

// THE CALLER MUST HOLD gPresentMutex. Sends rectangles rs[0..nr) of buffer 'idx' to the panel.
// The 16 bpp sprite stores RGB565 with swapped bytes = panel format, so it's direct DMA (no conversion at all).
// All rectangles go in the SAME transaction and the pipeline (copy the next block while DMA runs) still
// applies across rectangles: only the 1st window of each rectangle waits for the previous DMA to finish.
static void presentRects(int idx, const IRect* rs, int nr, int li) {
  if (nr <= 0 || !gDmaBuf[0] || !gDmaBuf[1]) return;
  gBlitWaiter = xTaskGetCurrentTaskHandle();

  const uint16_t* src = (const uint16_t*)frameBufs[idx]->getBuffer();
  const int stride = frameBufs[idx]->width();
  const bool toast = toastActive;
  const uint16_t* lsrc = nullptr;           // 3D background layer (li >= 0): the 2D buffer only has the HUD
  int lw = 0, lh = 0;
  if (li >= 0) lsrc = r3dLayerPtr(li, &lw, &lh);
  const DirtyList* hud = lsrc ? &bufDirty[idx] : nullptr;   // where the HUD was drawn in this buffer

  tft.startWrite();
  int cur = 0;
  int64_t tPrev = 0, usPrev = 0;     // when the previous DMA started / how long it should take
  for (int k = 0; k < nr; ++k) {
    int x = rs[k].x, y = rs[k].y, w = rs[k].w, h = rs[k].h;
    clampRectToScreen(x, y, w, h);
    if (w <= 0 || h <= 0) continue;

    int rowsPer = DMA_CHUNK_PIXELS / w;
    if (rowsPer < 1) rowsPer = 1;
    const bool fullW = (w == stride);   // full-width rectangle: rows are contiguous in PSRAM

    for (int r0 = 0; r0 < h; r0 += rowsPer) {
      const int rows = min(rowsPer, h - r0);
      uint16_t* out = gDmaBuf[cur];
      const uint16_t* s = src + (size_t)(y + r0) * stride + x;
      if (lsrc) {
        layerBlock(out, lsrc, lw, lh, x, y + r0, w, rows);
        for (int k2 = 0; k2 < hud->n; ++k2) hudOverlay(out, src, stride, x, y + r0, w, rows, hud->r[k2]);
      } else if (fullW) {
        memcpy(out, s, (size_t)rows * w * 2);                 // 1 big memcpy instead of 1 per row
      } else {
        for (int r = 0; r < rows; ++r)
          memcpy(out + (size_t)r * w, s + (size_t)r * stride, (size_t)w * 2);
      }
      if (toast) compositeToast(out, x, y + r0, w, rows);

      if (tPrev) blitSleepUntil(tPrev + usPrev);     // sleeps while the previous block's DMA runs
      const int64_t t1 = esp_timer_get_time();
      if (r0 == 0) {                                 // 1st block of the rectangle: opens the new window
        if (tPrev) tft.waitDMA();                    // the window can only change after the previous DMA finishes
        tft.setAddrWindow(x, y, w, h);
      }
      const int pixels = rows * w;
      tft.writePixelsDMA((const lgfx::swap565_t*)out, pixels);   // (waits for the rest of the previous block)
      const int64_t t2 = esp_timer_get_time();
      if (tPrev && r0 > 0) {                         // self-adjusts the wake margin ("normal" blocks only)
        const int64_t blocked = t2 - t1;
        if (blocked < 40)       { if (gBlitMarginUs < 1200) gBlitMarginUs += 100; }   // woke up late: SPI sat idle
        else if (blocked > 450) { if (gBlitMarginUs > 120)  gBlitMarginUs -= 30;  }   // woke up early: spinning for nothing
      }
      tPrev = t2;
      usPrev = ((int64_t)pixels * 16 * 1000000) / SPI_WRITE_HZ;   // 16 bits per pixel
      cur ^= 1;
    }
  }
  if (tPrev) blitSleepUntil(tPrev + usPrev);
  tft.waitDMA();
  tft.endWrite();
}

static inline void presentRect(int idx, int x, int y, int w, int h, int li) {
  IRect r;
  r.x = (int16_t)x; r.y = (int16_t)y; r.w = (int16_t)w; r.h = (int16_t)h;
  presentRects(idx, &r, 1, li);
}

// Waits for the blit queue to drain (the kernel uses this before drawing directly on the panel)
static void displayWaitIdle() {
  const uint32_t t0 = millis();
  while ((gJobsPending.load() > 0 || gR3DPending.load() > 0) && (millis() - t0) < 300) vTaskDelay(1);
}

static void blitTask(void*) {
  for (;;) {
    PresentJob j;
    xQueueReceive(gFullQ, &j, portMAX_DELAY);
    xSemaphoreTake(gPresentMutex, portMAX_DELAY);
    presentRects(j.idx, j.r, j.n, j.layer);
    xSemaphoreGive(gPresentMutex);
    if (j.layer >= 0) r3dReleaseBuf(j.layer);   // the 3D background has been read: the buffer returns to the 3D pool
    gJobsPending--;
    int idx = j.idx;
    xQueueSend(gFreeQ, &idx, portMAX_DELAY);   // returns the buffer to Lua
  }
}

// Called by Display_UpdateScreen: sends the current buffer's rectangles and (async mode) takes the next free buffer.
static void displaySubmit(const DirtyList& pl) {
  if (gR3DPending.load() > 0) {                    // 3D frame still in flight: the HUD must go AFTER it
    const uint32_t t0 = millis();
    while (gR3DPending.load() > 0 && (millis() - t0) < 300) vTaskDelay(1);
  }
  const int idx = gDrawIdx;
  gLastShownIdx = idx;
  const int li = gLayerSrcIdx;                     // 3D layer of this frame (ownership passes to the job)
  gLayerSrcIdx = -1;
  gLastLayerIdx = li;
  if (gAsync) {
    PresentJob j;
    j.idx = (int16_t)idx; j.n = (int16_t)pl.n; j.layer = (int16_t)li;
    for (int i = 0; i < pl.n; i++) j.r[i] = pl.r[i];
    gJobsPending++;
    xQueueSend(gFullQ, &j, portMAX_DELAY);
    int nxt = 0;
    xQueueReceive(gFreeQ, &nxt, portMAX_DELAY);   // if the blit is behind, this is where Lua waits for SPI
    gDrawIdx = nxt;
    gDrawFrame = frameBufs[nxt];
  } else {
    xSemaphoreTake(gPresentMutex, portMAX_DELAY);
    presentRects(idx, pl.r, pl.n, li);
    xSemaphoreGive(gPresentMutex);
    if (li >= 0) r3dReleaseBuf(li);
  }
}

// Starts the engine after boot (boot screen sprites are already freed, leaving PSRAM for the 2nd frame buffer).
static void displayEngineBegin() {
  const int W = tft.width(), H = tft.height();

  gDmaBuf[0] = (uint16_t*)heap_caps_malloc((size_t)DMA_CHUNK_PIXELS * 2, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
  gDmaBuf[1] = (uint16_t*)heap_caps_malloc((size_t)DMA_CHUNK_PIXELS * 2, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
  if (!gDmaBuf[0] || !gDmaBuf[1]) {
    tft.setTextColor(TFT_WHITE);
    tft.setTextSize(1.5);
    tft.setCursor(5, 5);
    tft.print("ERR 0x013 - Couldn't allocate DMA buffers.");
    while (1);
  }

  gPresentMutex = xSemaphoreCreateMutex();

  // pre-rendered toast: 200x26 (~10 KB). Lives in PSRAM: it is only read (in blocks) while the toast is on screen,
  // which frees ~10 KB of internal RAM for the 3D buffers.
  toastSpr.setPsram(true);
  toastSpr.setColorDepth(16);
  gToastOk = (toastSpr.createSprite(TOAST_W, TOAST_H) != nullptr);
  if (!gToastOk) Serial.println("WARN: no memory for toast (notifications disabled)");

  gAsync = false;
#if ASYNC_PRESENT
  frameBuf1.setPsram(true);
  frameBuf1.setColorDepth(16);
  if (frameBuf1.createSprite(W, H)) gAsync = true;
  else Serial.println("WARN: no PSRAM for 2nd frame buffer; presenting in sync mode");
#endif

  frameBuf0.fillScreen(TFT_BLACK);
  if (gAsync) frameBuf1.fillScreen(TFT_BLACK);
  bufDirty[0] = DirtyList();
  bufDirty[1] = DirtyList();
  frameDirtyAccum = DirtyList();
  frameDirtyPrev = DirtyList();
  gPendClear = DirtyList();
  gCmdN = 0; gCmdPrevN = 0; gCmdOverflow = false; gCmdPrevValid = false; gClearedSinceUpdate = false;
  frameEverPushed = false;               // the 1st update sends the whole screen (the screen still shows the boot)
  gDrawIdx = 0;
  gDrawFrame = &frameBuf0;
  gLastShownIdx = -1;

#if BLIT_SLEEP
  esp_timer_create_args_t ta = {};
  ta.callback = blitTimerCb;
  ta.name = "blit";
  if (esp_timer_create(&ta, &gBlitTimer) != ESP_OK) gBlitTimer = nullptr;   // no timer => busy-wait
#endif

  if (gAsync) {
    gFreeQ = xQueueCreate(2, sizeof(int));
    gFullQ = xQueueCreate(2, sizeof(PresentJob));
    int one = 1;
    xQueueSend(gFreeQ, &one, 0);          // buffer 0 is Lua's; 1 starts free
    xTaskCreatePinnedToCore(blitTask, "BLIT", 5120, NULL, 2, NULL, 0);
  }

  Serial.printf("Display engine: %s | DMA %d px x2 (internal RAM) | SPI %d MHz | blit sleep %d\n",
                gAsync ? "async, 2 frame buffers" : "sync, 1 frame buffer",
                DMA_CHUNK_PIXELS, SPI_WRITE_HZ / 1000000, (int)BLIT_SLEEP);
}

// TIME SYNC
void syncTime(const char* ssid, const char* password) {

  if (ssid != nullptr && password != nullptr &&
      strlen(ssid) > 0 && strlen(password) > 0) {

    WiFi.begin(ssid, password);
    Serial.println("Wifi Begin");

    unsigned long startAttemptTime = millis();

    while (WiFi.status() != WL_CONNECTED) {
      if (millis() - startAttemptTime > 60000) {
        Serial.println("ERR 0x005 - WiFi timeout");
        goto WIFI_FAIL;
      }
      delay(300);
    }

    Serial.println("Wifi Connected");

    configTime(gmtOffset_sec, daylightOffset_sec, ntpServer);

    struct tm timeinfo;
    startAttemptTime = millis();

    while (!getLocalTime(&timeinfo)) {
      if (millis() - startAttemptTime > 60000) {
        Serial.println("ERR 0x006 - NTP timeout");
        goto WIFI_FAIL;
      }
      delay(100);
    }

    Serial.println("Time Synchronized");

    otaBootCheck();   // 1st OTA check: here there is still enough internal RAM for TLS

    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);
    return;
  }

WIFI_FAIL:

  tft.print("ERR 0x004 - Couldn't start WIFI and configure time. Using 1/1/1970 - 00:00:00");
  Serial.println("ERR 0x004 - Couldn't start WIFI and configure time. Using 1/1/1970 - 00:00:00");

  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  delay(3000);
}

static size_t luaHeapUsed = 0;
volatile bool luaRequestExit = false;

// ===== Alocador Lua usando PSRAM =====
void* lua_psram_alloc(void* ud, void* ptr, size_t osize, size_t nsize) {
  (void)ud;
  (void)osize; // we NO LONGER trust this

  const size_t HEADER_SIZE = sizeof(size_t);

  // =========================
  // FREE
  // =========================
  if (nsize == 0) {
    if (ptr) {
      uint8_t* realPtr = (uint8_t*)ptr - HEADER_SIZE;
      size_t storedSize = *((size_t*)realPtr);

      if (luaHeapUsed >= storedSize)
        luaHeapUsed -= storedSize;
      else
        luaHeapUsed = 0;

      heap_caps_free(realPtr);
    }
    return NULL;
  }

  // =========================
  // REALLOC
  // =========================
  if (ptr) {
    uint8_t* realPtr = (uint8_t*)ptr - HEADER_SIZE;
    size_t oldSize = *((size_t*)realPtr);

    size_t futureUsed = luaHeapUsed - oldSize + nsize;

    if (futureUsed > LUA_HEAP_LIMIT) {
      Serial.println("ERR: Lua HEAP LIMIT REACHED");
      return NULL;
    }

    uint8_t* newRealPtr = (uint8_t*)heap_caps_realloc(realPtr, nsize + HEADER_SIZE,
                  MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);

    if (!newRealPtr) return NULL;

    *((size_t*)newRealPtr) = nsize;
    luaHeapUsed = futureUsed;

    return newRealPtr + HEADER_SIZE;
  }

  // =========================
  // MALLOC
  // =========================
  if (luaHeapUsed + nsize > LUA_HEAP_LIMIT) {
    Serial.println("ERR: Lua HEAP LIMIT REACHED");
    return NULL;
  }

  uint8_t* realPtr = (uint8_t*)heap_caps_malloc(
    nsize + HEADER_SIZE,
    MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT
  );

  if (!realPtr) return NULL;

  *((size_t*)realPtr) = nsize;
  luaHeapUsed += nsize;

  return realPtr + HEADER_SIZE;
}

// KERNEL FUNCTIONS
bool saveBiosPreferences() {

  if (SD.exists("/boot/boot.json")) {
    SD.remove("/boot/boot.json");
  }

  File file = SD.open("/boot/boot.json", FILE_WRITE);
  if (!file) {
    Serial.println("ERR 0x101 - Couldn't open boot.json for writing.");
    return false;
  }

  if (serializeJson(BiosConfiguration, file) == 0) {
    Serial.println("ERR 0x102 - Failed to write boot.json.");
    file.close();
    return false;
  }

  file.close();
  Serial.println("Saved boot.json");
  return true;
}

bool saveSystemPreferences() {

  if (SD.exists("/usr/sys/general.json")) {
    SD.remove("/usr/sys/general.json");
  }

  File file = SD.open("/usr/sys/general.json", FILE_WRITE);
  if (!file) {
    Serial.println("ERR 0x201 - Couldn't open general.json for writing.");
    return false;
  }

  if (serializeJson(SystemConfiguration, file) == 0) {
    Serial.println("ERR 0x202 - Failed to write general.json.");
    file.close();
    return false;
  }

  file.close();
  Serial.println("Saved system.json");
  return true;
}

bool saveUserPreferences() {

  if (SD.exists("/usr/sys/user.json")) {
    SD.remove("/usr/sys/user.json");
  }

  File file = SD.open("/usr/sys/user.json", FILE_WRITE);
  if (!file) {
    Serial.println("ERR 0x301 - Couldn't open user.json for writing.");
    return false;
  }

  if (serializeJson(UserConfiguration, file) == 0) {
    Serial.println("ERR 0x302 - Failed to write user.json.");
    file.close();
    return false;
  }

  file.close();
  Serial.println("Saved user.json");
  return true;
}

struct RowSpan { int16_t x0, x1, solid; };   // per sprite row: extent of non-key pixels (x1 < x0 = empty row)

// Copies n pixels with color key 0x0000 (pixel 0 = transparent). When source and destination share the same 16-bit alignment,
// processes 2 pixels at a time (an all-transparent pair is skipped, an all-opaque pair is one 32-bit write).
static inline void blitKeyedRow(const uint16_t* sp, uint16_t* dp, int n) {
  int i = 0;
  if ((((uintptr_t)sp ^ (uintptr_t)dp) & 2) == 0) {
    if (((uintptr_t)dp & 2) && n > 0) { const uint16_t c = sp[0]; if (c) dp[0] = c; i = 1; }
    for (; i + 1 < n; i += 2) {
      const uint32_t v = *(const uint32_t*)(sp + i);
      if (v == 0) continue;
      if ((v & 0xFFFFu) && (v >> 16)) *(uint32_t*)(dp + i) = v;
      else {
        if (v & 0xFFFFu) dp[i] = (uint16_t)v;
        if (v >> 16) dp[i + 1] = (uint16_t)(v >> 16);
      }
    }
  }
  for (; i < n; ++i) { const uint16_t c = sp[i]; if (c) dp[i] = c; }
}

struct Sprite {
  LGFX_Sprite spr;
  RowSpan* rows = nullptr;   // computed once on load: the blit skips empty rows and copies solid runs with memcpy
  bool opaque = false;       // no key pixel: covers the whole rectangle (allows skipping the clear)
  uint32_t serial = 0;

  float rotation = 0.0f;   // degrees
  int width = 0;
  int height = 0;

  Sprite() : spr(&tft) {
    spr.setColorDepth(16);
  }

  bool load(const char* caminho, int largura, int altura) {
    width = largura;
    height = altura;

    spr.setPsram(true);

    if (!spr.createSprite(largura, altura)) {
      tft.setTextColor(TFT_WHITE);
      tft.setCursor(5, 5);
      tft.printf("ERR 0x007 - Sprite creation failed at %s", caminho);
      while (1);
    }

    File f = SD.open(caminho);
    if (!f) {
      tft.setTextColor(TFT_WHITE);
      tft.setCursor(5, 5);
      tft.printf("ERR 0x008 - Couldn't open file at %s", caminho);
      while (1);
    }

    size_t tamanho = f.size();
    uint8_t* buffer = (uint8_t*)psramFirstAlloc(tamanho);
    if (!buffer) {
      tft.setTextColor(TFT_WHITE);
      tft.setCursor(5, 5);
      tft.printf("ERR 0x009 - Malloc failed");
      f.close();
      while (1);
    }

    f.read(buffer, tamanho);
    f.close();

    spr.drawPng(buffer, tamanho, 0, 0);
    free(buffer);
    serial = ++gSpriteSerial;
    analyze();

    return true;
  }

  ~Sprite() { freeRows(); }

  void freeRows() {
    if (rows) { heap_caps_free(rows); rows = nullptr; }
    opaque = false;
  }

  // frees pixels and row table (use instead of spr.deleteSprite())
  void freeAll() {
    freeRows();
    spr.deleteSprite();
  }

  void analyze() {
    freeRows();
    const uint16_t* s = (const uint16_t*)spr.getBuffer();
    if (!s || width <= 0 || height <= 0) return;
    RowSpan* rs = (RowSpan*)heap_caps_malloc(sizeof(RowSpan) * (size_t)height, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!rs) rs = (RowSpan*)heap_caps_malloc(sizeof(RowSpan) * (size_t)height, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!rs) return;
    const int stride = (int)spr.width();
    bool all = true;
    for (int y = 0; y < height; ++y) {
      const uint16_t* row = s + (size_t)y * stride;
      int x0 = -1, x1 = -1, cnt = 0;
      for (int x = 0; x < width; ++x) {
        if (row[x]) { if (x0 < 0) x0 = x; x1 = x; ++cnt; }
      }
      if (x0 < 0) {
        rs[y].x0 = 0; rs[y].x1 = -1; rs[y].solid = 0;
        all = false;
      } else {
        const bool solid = (cnt == x1 - x0 + 1);
        rs[y].x0 = (int16_t)x0; rs[y].x1 = (int16_t)x1; rs[y].solid = solid ? 1 : 0;
        if (!(solid && x0 == 0 && x1 == width - 1)) all = false;
      }
    }
    rows = rs;
    opaque = all;
  }

  void setRotation(float graus) {
    rotation = graus;
  }

  // 16 bpp -> 16 bpp with color key 0x0000, directly on the buffers (same format: byte-swapped RGB565; black = 0
  // in both), without going through LovyanGFX's generic pipeline. Clips manually against the frame.
  void blitKeyed(int x, int y) {
    const uint16_t* s = (const uint16_t*)spr.getBuffer();
    uint16_t* d = (uint16_t*)frame.getBuffer();
    if (!s || !d) { spr.pushSprite(&frame, x, y, 0x0000); return; }

    const int fw = (int)frame.width(), fh = (int)frame.height();
    const int sstride = (int)spr.width();
    const int sx0 = x < 0 ? -x : 0, sy0 = y < 0 ? -y : 0;
    const int sx1 = (x + width > fw) ? (fw - x) : width;
    const int sy1 = (y + height > fh) ? (fh - y) : height;
    if (sx1 <= sx0 || sy1 <= sy0) return;

    if (rows) {
      if (opaque && x == 0 && width == fw && sstride == fw) {     // opaque and frame-wide: just 1 memcpy
        memcpy(d + (size_t)(y + sy0) * fw, s + (size_t)sy0 * sstride, (size_t)(sy1 - sy0) * fw * 2);
        return;
      }
      for (int sy = sy0; sy < sy1; ++sy) {
        const RowSpan& rs = rows[sy];
        if (rs.x1 < rs.x0) continue;                              // fully transparent row
        const int a = rs.x0 > sx0 ? rs.x0 : sx0;
        const int b = (rs.x1 + 1) < sx1 ? (rs.x1 + 1) : sx1;
        if (b <= a) continue;
        const uint16_t* sp = s + (size_t)sy * sstride + a;
        uint16_t* dp = d + (size_t)(y + sy) * fw + (x + a);
        const int n = b - a;
        if (rs.solid) {
          memcpy(dp, sp, (size_t)n * 2);
        } else {
          blitKeyedRow(sp, dp, n);
        }
      }
      return;
    }

    const int n = sx1 - sx0;
    for (int sy = sy0; sy < sy1; ++sy) {
      const uint16_t* sp = s + (size_t)sy * sstride + sx0;
      uint16_t* dp = d + (size_t)(y + sy) * fw + (x + sx0);
      blitKeyedRow(sp, dp, n);
    }
  }

  void draw(int x, int y) {
    uint32_t hh = hmix(0x53505201u, serial);
    hh = hmix(hh, spr.getBuffer() ? 1u : 0u);
    hh = hmix(hh, (uint32_t)x); hh = hmix(hh, (uint32_t)y); hh = hmixf(hh, rotation);

    if (rotation == 0.0f) {
      if (opaque) flushClearUnless(x, y, width, height); else flushClear();
      blitKeyed(x, y);
      cmdRecord(hh, x, y, width, height);
      return;
    }

    flushClear();

    spr.setPivot(width / 2, height / 2);
    frame.setPivot(x + width / 2, y + height / 2);

    spr.pushRotateZoom(&frame, rotation, 1.0f, 1.0f, 0x0000);

    // With rotation the sprite may take up more area than the original width x height.
    // Marks with a safety margin, using the diagonal as the side of the square
    // that encloses any rotation angle.
    int diag = (int)ceilf(sqrtf((float)(width * width + height * height)));
    int cx = x + width / 2;
    int cy = y + height / 2;
    cmdRecord(hh, cx - diag / 2, cy - diag / 2, diag, diag);
  }
};

// TIME
typedef struct {
    time_t timestamp;
} LuaTime;

// ===== EXPORTED FUNCTIONS =====
//int l_teste(lua_State* L) {
//  int numero = luaL_checkinteger(L, 1);
//  Serial.printf("[Lua] Teste: %d (core %d)\n", numero, xPortGetCoreID());
//  return 0;
//}

// ===== PROGRAM SWITCH (OS_StartProgram and HOME key) =====
// Any task requests the switch with requestProgramSwitch(); the Lua task unwinds the current program ("program switch" error
// on any API call / on every instruction), destroys the VM and starts the next path in a new VM.
#define LUA_PROGRAM_PATH_MAX 160
static char gNextProgramPath[LUA_PROGRAM_PATH_MAX];
static volatile bool gNextProgramReq = false;
static volatile bool gCurrentIsHome = false;     // sys.lua is running (script has not finished yet)
static portMUX_TYPE gProgMux = portMUX_INITIALIZER_UNLOCKED;

// While a switch is pending, EVERY Lua instruction raises an error: this way not even a pcall() in the program
// can "swallow" the shutdown request — the stack unwinds up to the task's luaL_dostring.
static void luaStartProgramHook(lua_State* L, lua_Debug* ar) {
  (void)ar;
  if (gNextProgramReq) luaL_error(L, "program switch");
}

// ONLY the Lua task calls this (the hook is installed on the VM's own thread, never from another core)
static int luaAbortForSwitch(lua_State* L) {
  lua_sethook(L, luaStartProgramHook, LUA_MASKCOUNT, 1);
  return luaL_error(L, "program switch");
}

// Cooperative abort point: called at the start of the APIs every program uses (screen, keyboard, sleep, 3D)
static inline void luaSwitchCheck(lua_State* L) {
  if (gNextProgramReq) luaAbortForSwitch(L);
}

// Any task may call
static void requestProgramSwitch(const char* path) {
  portENTER_CRITICAL(&gProgMux);
  strlcpy(gNextProgramPath, path, sizeof(gNextProgramPath));
  gNextProgramReq = true;
  portEXIT_CRITICAL(&gProgMux);
}

int l_endProgram(lua_State* L) {
  Serial.println("[Lua] Requesting VM shutdown");
  luaRequestExit = true;
  return 0;
}

int l_clearScreen(lua_State* L) {
  luaSwitchCheck(L);
  // Lazy: only records the regions that must go back to black (those of the buffer from 2 frames ago + those already drawn in this
  // cycle). The memset runs on the 1st draw that doesn't fully cover them, or in Display_UpdateScreen.
  DirtyList& old = bufDirty[gDrawIdx];
  for (int i = 0; i < old.n; i++) dlAdd(gPendClear, old.r[i]);
  for (int i = 0; i < frameDirtyAccum.n; i++) dlAdd(gPendClear, frameDirtyAccum.r[i]);

  old.n = 0;
  frameDirtyAccum.n = 0;  // starts accumulating whatever is drawn in this new frame

  gCmdN = 0;              // starts the new frame's command list
  gCmdOverflow = false;
  gClearedSinceUpdate = true;
  return 0;
}

// ===== FRAMERATE LIMIT (OS_SetMaxFramerate) =====
// 0 = unlimited (default on each new Lua VM). When > 0, Display_UpdateScreen waits the remaining time
// to complete the minimum interval between two frames.
static volatile uint32_t gFrameIntervalUs = 0;   // 0 = no limit
static uint32_t gLastFrameStartUs = 0;

// OS_SetMaxFramerate(frames) - limits frames per second (frames <= 0 removes the limit)
int l_OS_SetMaxFramerate(lua_State* L) {
  lua_Integer fps = luaL_checkinteger(L, 1);
  if (fps <= 0) {
    gFrameIntervalUs = 0;
  } else {
    if (fps > 1000000) fps = 1000000;
    uint32_t iv = (uint32_t)(1000000LL / fps);
    if (iv == 0) iv = 1;
    gFrameIntervalUs = iv;
    gLastFrameStartUs = micros() - iv;   // the next frame doesn't wait: only the following ones are spaced out
  }
  return 0;
}

// Waits (in short slices, so HOME / OS_StartProgram don't get stuck) until the frame interval is complete
static void frameLimitWait(lua_State* L) {
  const uint32_t iv = gFrameIntervalUs;
  if (iv == 0) return;
  for (;;) {
    const uint32_t el = micros() - gLastFrameStartUs;
    if (el >= iv) break;
    const uint32_t left = iv - el;
    luaSwitchCheck(L);
    if (left >= 1500) {
      uint32_t ms = left / 1000;
      if (ms > 10) ms = 10;
      vTaskDelay(pdMS_TO_TICKS(ms));
    } else {
      delayMicroseconds(left);
    }
  }
  gLastFrameStartUs = micros();
}

int l_updateScreen(lua_State* L){
  luaSwitchCheck(L);      // HOME / OS_StartProgram pending: don't even send one more frame of the exiting program
  frameLimitWait(L);      // OS_SetMaxFramerate: holds the frame until the minimum interval is complete (no-op if unlimited)
  flushClear();           // the buffer must be black outside what was drawn before going to the panel

  DirtyList push;
  const bool diffMode = frameEverPushed && gClearedSinceUpdate && !gCmdOverflow && gCmdPrevValid;

  if (diffMode) {
    // Only what changed: for each command that differs from the previous frame (same index), the old rectangle + the new one.
    const int n = gCmdN > gCmdPrevN ? gCmdN : gCmdPrevN;
    for (int i = 0; i < n; i++) {
      const bool hc = i < gCmdN, hp = i < gCmdPrevN;
      if (hc && hp && gCmdCur[i].h == gCmdPrev[i].h &&
          gCmdCur[i].r.x == gCmdPrev[i].r.x && gCmdCur[i].r.y == gCmdPrev[i].r.y &&
          gCmdCur[i].r.w == gCmdPrev[i].r.w && gCmdCur[i].r.h == gCmdPrev[i].r.h) continue;
      if (hp && gCmdPrev[i].r.w > 0) dlAdd(push, gCmdPrev[i].r);
      if (hc && gCmdCur[i].r.w > 0)  dlAdd(push, gCmdCur[i].r);
    }
  } else {
    // Old rule: the panel shows the previous frame (black outside it), so send the union of both.
    push = frameDirtyPrev;
    for (int i = 0; i < frameDirtyAccum.n; i++) dlAdd(push, frameDirtyAccum.r[i]);

    if (!frameEverPushed) {
      // First update after boot: sends the whole screen once to sync the display.
      push.n = 1;
      push.r[0].x = 0; push.r[0].y = 0;
      push.r[0].w = (int16_t)tft.width(); push.r[0].h = (int16_t)tft.height();
    }
  }

  // After this send, panel == render of this frame's commands (if there was a clear and the list didn't overflow)
  gCmdPrevValid = gClearedSinceUpdate && !gCmdOverflow;
  { CmdRec* t = gCmdCur; gCmdCur = gCmdPrev; gCmdPrev = t; }
  gCmdPrevN = gCmdN;
  gCmdN = 0;
  gCmdOverflow = false;
  gClearedSinceUpdate = false;

  bufDirty[gDrawIdx] = frameDirtyAccum;   // what remains drawn in THIS buffer (its next clear erases it)
  frameDirtyPrev = frameDirtyAccum;
  frameDirtyAccum.n = 0;

  // With a 3D layer (or right after a frame that had one): the background changes at every pixel => full screen
  const bool layerNow = (gLayerSrcIdx >= 0);
  if (layerNow || gLayerPrevShown) {
    push.n = 1;
    push.r[0].x = 0; push.r[0].y = 0;
    push.r[0].w = (int16_t)tft.width(); push.r[0].h = (int16_t)tft.height();
  }
  gLayerPrevShown = layerNow ? 1 : 0;

  if (push.n > 0) {
    frameEverPushed = true;
    displaySubmit(push);          // async mode: swaps the draw buffer
  } else {
    vTaskDelay(1);                // identical frame: nothing goes to SPI, yields the CPU instead of spinning
  }

  // Frame complete and screen in sync: safe moment for the kernel to pause the Lua task
  kernelLuaCheckpoint();
  return 0;
}

// ===== SHAPES: Display_DrawRect / Display_DrawElipse / Display_DrawArc =====
// Rasterized as scanlines directly into 'frame' (no anti-aliasing) and reported to the
// dirty-rect tracker. Colors are Lua tables {r, g, b} (0-255).

static inline int shpMin(int a, int b) { return a < b ? a : b; }
static inline int shpMax(int a, int b) { return a > b ? a : b; }
static inline int shpClamp(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

static inline int shapeArgInt(lua_State* L, int idx) {
  return (int)lroundf((float)luaL_checknumber(L, idx));
}

// true if there is an options table at this position (nil/missing = no options)
static bool shapeHasOpts(lua_State* L, int idx) {
  if (lua_isnoneornil(L, idx)) return false;
  luaL_checktype(L, idx, LUA_TTABLE);
  return true;
}

// Reads opts[field] = {r, g, b}. 'idx' must be an absolute (positive) index.
static bool shapeReadColor(lua_State* L, int idx, const char* field, uint16_t& out) {
  lua_getfield(L, idx, field);
  if (!lua_istable(L, -1)) {
    lua_pop(L, 1);
    return false;
  }
  int c[3] = {0, 0, 0};
  for (int i = 0; i < 3; i++) {
    lua_rawgeti(L, -1, i + 1);
    c[i] = shpClamp((int)lua_tonumber(L, -1), 0, 255);
    lua_pop(L, 1);
  }
  lua_pop(L, 1);
  out = tft.color565(c[0], c[1], c[2]);
  return true;
}

static int shapeReadInt(lua_State* L, int idx, const char* field, int def) {
  lua_getfield(L, idx, field);
  int v = def;
  if (lua_isnumber(L, -1)) v = (int)lroundf((float)lua_tonumber(L, -1));
  lua_pop(L, 1);
  return v;
}

static bool shapeReadBool(lua_State* L, int idx, const char* field, bool def) {
  lua_getfield(L, idx, field);
  bool v = lua_isnil(L, -1) ? def : (lua_toboolean(L, -1) != 0);
  lua_pop(L, 1);
  return v;
}

static inline uint32_t hmixStyle(uint32_t h, const ShapeStyle& st) {
  h = hmix(h, (st.hasFill ? 1u : 0u) | (st.hasBorder ? 2u : 0u));
  h = hmix(h, st.fill); h = hmix(h, st.border); h = hmix(h, (uint32_t)st.bw);
  return h;
}

// defaultFill: true = with no color in the options, fills with white;
//              false = with no color in the options, uses a 1 px white border
static void shapeReadStyle(lua_State* L, int idx, bool hasOpts, int maxBorder, bool defaultFill, ShapeStyle& st) {
  st = ShapeStyle();
  if (hasOpts) {
    st.hasFill = shapeReadColor(L, idx, "fill", st.fill);
    st.hasBorder = shapeReadColor(L, idx, "border", st.border);
    if (st.hasBorder) {
      st.bw = shpClamp(shapeReadInt(L, idx, "borderWidth", 1), 0, maxBorder);
      if (st.bw == 0) st.hasBorder = false;
    }
  }
  // No color option at all: default white
  if (!st.hasFill && !st.hasBorder) {
    if (defaultFill) {
      st.hasFill = true;
      st.fill = tft.color565(255, 255, 255);
    } else {
      st.hasBorder = true;
      st.border = tft.color565(255, 255, 255);
      st.bw = 1;
    }
  }
}

// Direct fill into the 16 bpp buffer (swapped bytes = panel format), without going through LovyanGFX's
// generic pipeline (color conversion + clipping + startWrite/endWrite on EVERY scanline). Writes 2 pixels at a time.
static inline void rawFillSpan(uint16_t* p, int n, uint16_t raw) {
  if (n <= 0) return;
  if ((uintptr_t)p & 2) { *p++ = raw; --n; }
  const uint32_t v = ((uint32_t)raw << 16) | raw;
  uint32_t* q = (uint32_t*)p;
  for (int m = n >> 1; m > 0; --m) *q++ = v;
  if (n & 1) *(uint16_t*)q = raw;
}

static void shapeFillRectRaw(int x, int y, int w, int h, uint16_t color) {
  uint16_t* b = (uint16_t*)frame.getBuffer();
  if (!b) return;
  const int fw = (int)frame.width(), fh = (int)frame.height();
  if (x < 0) { w += x; x = 0; }
  if (y < 0) { h += y; y = 0; }
  if (x + w > fw) w = fw - x;
  if (y + h > fh) h = fh - y;
  if (w <= 0 || h <= 0) return;
  const uint16_t raw = __builtin_bswap16(color);
  if (w == fw) { rawFillSpan(b + (size_t)y * fw, w * h, raw); return; }   // full width: contiguous rows
  for (int j = 0; j < h; ++j) rawFillSpan(b + (size_t)(y + j) * fw + x, w, raw);
}

static inline void shapeHLine(int x1, int x2, int y, uint16_t color) {
  if (x2 < x1) return;
  uint16_t* b = (uint16_t*)frame.getBuffer();
  if (!b) return;
  const int fw = (int)frame.width(), fh = (int)frame.height();
  if (y < 0 || y >= fh) return;
  if (x1 < 0) x1 = 0;
  if (x2 >= fw) x2 = fw - 1;
  if (x2 < x1) return;
  rawFillSpan(b + (size_t)y * fw + x1, x2 - x1 + 1, __builtin_bswap16(color));
}

// ----- Rectangle (per-corner radii: 0=TL, 1=TR, 2=BR, 3=BL) -----
// Interval [l, r] (local coords) covered by row j of a w x h rectangle with rounded corners
static void shapeRectRowSpan(int w, int h, const int rad[4], int j, int& l, int& r) {
  l = 0;
  r = w - 1;
  const float jc = j + 0.5f;

  for (int k = 0; k < 4; k++) {
    int rd = rad[k];
    if (rd <= 0) continue;

    float dy;
    if (k == 0 || k == 1) {            // top corners
      if (j >= rd) continue;
      dy = rd - jc;
    } else {                           // bottom corners
      if (j < h - rd) continue;
      dy = jc - (h - rd);
    }

    float dx2 = (float)rd * rd - dy * dy;
    float dx = dx2 > 0 ? sqrtf(dx2) : 0.0f;
    int inset = (int)ceilf(rd - 0.5f - dx);
    if (inset < 0) inset = 0;

    if (k == 0 || k == 3) l = shpMax(l, inset);        // TL, BL
    else                  r = shpMin(r, w - 1 - inset); // TR, BR
  }
}

static void shapeDrawRoundedRect(int x, int y, int w, int h, int rad[4], const ShapeStyle& st) {
  const int maxR = shpMin(w, h) / 2;
  for (int k = 0; k < 4; k++) rad[k] = shpClamp(rad[k], 0, maxR);

  const int bw = st.hasBorder ? st.bw : 0;
  const int iw = w - 2 * bw;
  const int ih = h - 2 * bw;

  int irad[4];
  const int imaxR = shpMax(0, shpMin(iw, ih) / 2);
  for (int k = 0; k < 4; k++) irad[k] = shpClamp(rad[k] - bw, 0, imaxR);

  // No rounded corners (the common UI case): LovyanGFX fillRect instead of 1 drawFastHLine per row
  if (rad[0] == 0 && rad[1] == 0 && rad[2] == 0 && rad[3] == 0 && (bw == 0 || st.hasFill)) {
    if (bw == 0) {
      shapeFillRectRaw(x, y, w, h, st.fill);
    } else {
      shapeFillRectRaw(x, y, w, h, st.border);
      if (iw > 0 && ih > 0) shapeFillRectRaw(x + bw, y + bw, iw, ih, st.fill);
    }
    return;
  }

  const int fh = (int)frame.height();
  const int j0 = shpMax(0, -y);
  const int j1 = shpMin(h, fh - y);

  for (int j = j0; j < j1; j++) {
    int ol, orr;
    shapeRectRowSpan(w, h, rad, j, ol, orr);
    ol += x;
    orr += x;
    const int py = y + j;

    if (bw == 0) {
      shapeHLine(ol, orr, py, st.fill);
      continue;
    }

    const int jin = j - bw;
    bool hasInner = (iw > 0 && ih > 0 && jin >= 0 && jin < ih);
    int il = 0, ir = 0;
    if (hasInner) {
      shapeRectRowSpan(iw, ih, irad, jin, il, ir);
      il = shpMax(il + x + bw, ol);
      ir = shpMin(ir + x + bw, orr);
      if (ir < il) hasInner = false;
    }

    if (!hasInner) {
      shapeHLine(ol, orr, py, st.border);
    } else {
      shapeHLine(ol, il - 1, py, st.border);
      shapeHLine(ir + 1, orr, py, st.border);
      if (st.hasFill) shapeHLine(il, ir, py, st.fill);
    }
  }
}

// ----- Elipse (centro cx,cy; ocupa [cx-rx, cx+rx) x [cy-ry, cy+ry)) -----
static bool shapeEllipseRowSpan(int rx, int ry, int j, int& l, int& r) {
  const float py = (j + 0.5f) - ry;
  const float t = 1.0f - (py * py) / ((float)ry * ry);
  if (t < 0.0f) return false;
  const float half = rx * sqrtf(t);
  l = (int)ceilf(rx - 0.5f - half);
  r = (int)floorf(rx - 0.5f + half);
  return r >= l;
}

static void shapeDrawEllipse(int cx, int cy, int rx, int ry, const ShapeStyle& st) {
  const int bw = st.hasBorder ? st.bw : 0;
  const int left = cx - rx;
  const int top = cy - ry;
  const int irx = rx - bw;
  const int iry = ry - bw;

  const int fh = (int)frame.height();
  const int j0 = shpMax(0, -top);
  const int j1 = shpMin(2 * ry, fh - top);

  for (int j = j0; j < j1; j++) {
    int ol, orr;
    if (!shapeEllipseRowSpan(rx, ry, j, ol, orr)) continue;
    ol += left;
    orr += left;
    const int py = top + j;

    if (bw == 0) {
      shapeHLine(ol, orr, py, st.fill);
      continue;
    }

    const int jin = j - bw;
    bool hasInner = (irx > 0 && iry > 0 && jin >= 0 && jin < 2 * iry);
    int il = 0, ir = 0;
    if (hasInner) {
      hasInner = shapeEllipseRowSpan(irx, iry, jin, il, ir);
      if (hasInner) {
        il = shpMax(il + left + bw, ol);
        ir = shpMin(ir + left + bw, orr);
        if (ir < il) hasInner = false;
      }
    }

    if (!hasInner) {
      shapeHLine(ol, orr, py, st.border);
    } else {
      shapeHLine(ol, il - 1, py, st.border);
      shapeHLine(ir + 1, orr, py, st.border);
      if (st.hasFill) shapeHLine(il, ir, py, st.fill);
    }
  }
}

// ----- Arc -----
// Angles in degrees, clockwise, 0° = 12 o'clock (top), 90° = 3 o'clock...
// Ring between rin and R (rin = 0 becomes a "pie slice"). Center at the pixel corner (cx, cy).
static void shapeDrawArc(int cx, int cy, int R, int rin, float startDeg, float sweepDeg, bool full, uint16_t color) {
  const float a0 = startDeg * SHAPE_DEG2RAD;
  const float a1 = (startDeg + sweepDeg) * SHAPE_DEG2RAD;
  const float sx = sinf(a0), sy = -cosf(a0);   // start direction (screen y grows downward)
  const float ex = sinf(a1), ey = -cosf(a1);   // end direction
  const bool small = (sweepDeg <= 180.0f);

  const float R2 = (float)R * R;
  const float rin2 = (float)rin * rin;
  const int fw = (int)frame.width();
  const int fh = (int)frame.height();

  const int y0 = shpMax(cy - R, 0);
  const int y1 = shpMin(cy + R, fh);

  for (int y = y0; y < y1; y++) {
    const float py = y + 0.5f - cy;
    const float t = R2 - py * py;
    if (t <= 0.0f) continue;

    const float half = sqrtf(t);
    const int xs = shpMax((int)ceilf(cx - 0.5f - half), 0);
    const int xe = shpMin((int)floorf(cx - 0.5f + half), fw - 1);
    if (xe < xs) continue;

    // Scans [xa, xb], drawing only the spans that fall within the angle
    auto scan = [&](int xa, int xb) {
      int run = -1;
      for (int x = xa; x <= xb; x++) {
        const float px = x + 0.5f - cx;
        bool in = true;
        if (!full) {
          const float cs = sx * py - sy * px;   // cross product (start, point)
          const float ce = px * ey - py * ex;   // cross product (point, end)
          in = small ? (cs >= 0.0f && ce >= 0.0f) : !(cs < 0.0f && ce < 0.0f);
        }
        if (in) {
          if (run < 0) run = x;
        } else if (run >= 0) {
          shapeHLine(run, x - 1, y, color);
          run = -1;
        }
      }
      if (run >= 0) shapeHLine(run, xb, y, color);
    };

    if (rin > 0 && py * py < rin2) {
      // Skips the hole in the middle of the ring
      const float hh = sqrtf(rin2 - py * py);
      const int hs = (int)floorf(cx - 0.5f - hh) + 1;
      const int he = (int)ceilf(cx - 0.5f + hh) - 1;
      scan(xs, shpMin(hs - 1, xe));
      scan(shpMax(he + 1, xs), xe);
    } else {
      scan(xs, xe);
    }
  }
}

// Display_DrawRect(x, y, w, h [, opts])
// opts: fill={r,g,b}, border={r,g,b}, borderWidth=n (default 1),
//       radius=n (all corners), radiusTL / radiusTR / radiusBR / radiusBL (per corner)
// No fill and no border: fills with white. A large radius (>= min(w,h)/2) makes a "pill".
int l_drawRect(lua_State* L) {
  const int x = shapeArgInt(L, 1);
  const int y = shapeArgInt(L, 2);
  const int w = shapeArgInt(L, 3);
  const int h = shapeArgInt(L, 4);
  const bool hasOpts = shapeHasOpts(L, 5);

  if (w <= 0 || h <= 0) return 0;

  ShapeStyle st;
  shapeReadStyle(L, 5, hasOpts, shpMin(w, h) / 2, true, st);

  int rad[4] = {0, 0, 0, 0};
  if (hasOpts) {
    const int base = shapeReadInt(L, 5, "radius", 0);
    rad[0] = shapeReadInt(L, 5, "radiusTL", base);
    rad[1] = shapeReadInt(L, 5, "radiusTR", base);
    rad[2] = shapeReadInt(L, 5, "radiusBR", base);
    rad[3] = shapeReadInt(L, 5, "radiusBL", base);
  }

  uint32_t hh = hmix(0x52454354u, (uint32_t)x);
  hh = hmix(hh, (uint32_t)y); hh = hmix(hh, (uint32_t)w); hh = hmix(hh, (uint32_t)h);
  hh = hmixStyle(hh, st);
  for (int k = 0; k < 4; k++) hh = hmix(hh, (uint32_t)rad[k]);

  flushClear();
  shapeDrawRoundedRect(x, y, w, h, rad, st);
  cmdRecord(hh, x, y, w, h);
  return 0;
}

// Display_DrawElipse(cx, cy, rx, ry [, opts])   (cx, cy = center)
// opts: fill={r,g,b}, border={r,g,b}, borderWidth=n (default 1)
// rx == ry draws a circle.
int l_drawElipse(lua_State* L) {
  const int cx = shapeArgInt(L, 1);
  const int cy = shapeArgInt(L, 2);
  const int rx = shapeArgInt(L, 3);
  const int ry = shapeArgInt(L, 4);
  const bool hasOpts = shapeHasOpts(L, 5);

  if (rx <= 0 || ry <= 0) return 0;

  ShapeStyle st;
  shapeReadStyle(L, 5, hasOpts, shpMin(rx, ry), true, st);

  uint32_t hh = hmix(0x454C4950u, (uint32_t)cx);
  hh = hmix(hh, (uint32_t)cy); hh = hmix(hh, (uint32_t)rx); hh = hmix(hh, (uint32_t)ry);
  hh = hmixStyle(hh, st);

  flushClear();
  shapeDrawEllipse(cx, cy, rx, ry, st);
  cmdRecord(hh, cx - rx, cy - ry, 2 * rx, 2 * ry);
  return 0;
}

// Display_DrawArc(cx, cy, radius, startAngle, endAngle [, opts])
// Angles in degrees, always clockwise from startAngle to endAngle; 0° = top.
// |end - start| >= 360 draws the full ring.
// opts: color={r,g,b} (default white), thickness=n (default 1, inward from radius),
//       pie=true (slice filled to the center), roundCaps=true (rounded ends),
//       track={r,g,b} (full ring drawn behind, progress bar style)
int l_drawArc(lua_State* L) {
  const int cx = shapeArgInt(L, 1);
  const int cy = shapeArgInt(L, 2);
  const int R = shapeArgInt(L, 3);
  const float startDeg = (float)luaL_checknumber(L, 4);
  const float endDeg = (float)luaL_checknumber(L, 5);
  const bool hasOpts = shapeHasOpts(L, 6);

  if (R <= 0) return 0;

  uint16_t color = tft.color565(255, 255, 255);
  uint16_t trackColor = 0;
  bool hasTrack = false;
  int thick = 1;
  bool pie = false, caps = false;

  if (hasOpts) {
    shapeReadColor(L, 6, "color", color);
    hasTrack = shapeReadColor(L, 6, "track", trackColor);
    thick = shapeReadInt(L, 6, "thickness", 1);
    pie = shapeReadBool(L, 6, "pie", false);
    caps = shapeReadBool(L, 6, "roundCaps", false);
  }

  thick = shpClamp(thick, 1, R);
  const int rin = pie ? 0 : (R - thick);

  const float diff = endDeg - startDeg;
  const bool full = fabsf(diff) >= 360.0f;
  float sweep = fmodf(diff, 360.0f);
  if (sweep < 0.0f) sweep += 360.0f;

  uint32_t hh = hmix(0x41524331u, (uint32_t)cx);
  hh = hmix(hh, (uint32_t)cy); hh = hmix(hh, (uint32_t)R);
  hh = hmixf(hh, startDeg); hh = hmixf(hh, endDeg);
  hh = hmix(hh, color); hh = hmix(hh, trackColor); hh = hmix(hh, hasTrack ? 1u : 0u);
  hh = hmix(hh, (uint32_t)thick); hh = hmix(hh, (pie ? 1u : 0u) | (caps ? 2u : 0u));

  flushClear();
  if (hasTrack) shapeDrawArc(cx, cy, R, rin, 0.0f, 360.0f, true, trackColor);

  if (full || sweep > 0.0f) {
    shapeDrawArc(cx, cy, R, rin, startDeg, full ? 360.0f : sweep, full, color);

    if (caps && !pie && !full && thick >= 3) {
      const float mid = (R + rin) * 0.5f;
      const int capR = (thick - 1) / 2;
      for (int k = 0; k < 2; k++) {
        const float a = (startDeg + (k ? sweep : 0.0f)) * SHAPE_DEG2RAD;
        const int px = (int)lroundf(cx + mid * sinf(a) - 0.5f);
        const int py = (int)lroundf(cy - mid * cosf(a) - 0.5f);
        frame.fillCircle(px, py, capR, color);
      }
    }
  }

  cmdRecord(hh, cx - R, cy - R, 2 * R, 2 * R);
  return 0;
}

// ----- Lines and polygons -----
// Line and vertex coordinates are pixel coordinates (the pixel center is used).

// Filled disc with float center/radius (used for rounded caps and joins)
static void shapeFillDisc(float cx, float cy, float r, uint16_t color) {
  const int fw = (int)frame.width();
  const int fh = (int)frame.height();
  const int y0 = shpMax((int)floorf(cy - r), 0);
  const int y1 = shpMin((int)ceilf(cy + r), fh - 1);
  const float r2 = r * r;

  for (int y = y0; y <= y1; y++) {
    const float dy = y + 0.5f - cy;
    const float t = r2 - dy * dy;
    if (t < 0.0f) continue;
    const float half = sqrtf(t);
    const int xa = shpMax((int)ceilf(cx - 0.5f - half), 0);
    const int xb = shpMin((int)floorf(cx - 0.5f + half), fw - 1);
    shapeHLine(xa, xb, y, color);
  }
}

// Fills any polygon (concave too, even-odd rule) with float vertices
static void shapeFillPolyF(const float* px, const float* py, int n, uint16_t color) {
  if (n < 3 || n > SHAPE_POLY_MAX) return;

  const int fw = (int)frame.width();
  const int fh = (int)frame.height();

  float ymin = py[0], ymax = py[0];
  for (int i = 1; i < n; i++) {
    if (py[i] < ymin) ymin = py[i];
    if (py[i] > ymax) ymax = py[i];
  }

  const int y0 = shpMax((int)floorf(ymin), 0);
  const int y1 = shpMin((int)ceilf(ymax), fh - 1);

  float xs[SHAPE_POLY_MAX];

  for (int y = y0; y <= y1; y++) {
    const float yc = y + 0.5f;
    int cnt = 0;

    for (int i = 0; i < n; i++) {
      const int j = (i + 1 == n) ? 0 : i + 1;
      const float ya = py[i], yb = py[j];
      if ((ya <= yc) != (yb <= yc)) {
        if (cnt < SHAPE_POLY_MAX) {
          xs[cnt++] = px[i] + (yc - ya) * (px[j] - px[i]) / (yb - ya);
        }
      }
    }

    // sorts (few elements: insertion)
    for (int a = 1; a < cnt; a++) {
      float v = xs[a];
      int b = a - 1;
      while (b >= 0 && xs[b] > v) { xs[b + 1] = xs[b]; b--; }
      xs[b + 1] = v;
    }

    for (int k = 0; k + 1 < cnt; k += 2) {
      const int xa = shpMax((int)ceilf(xs[k] - 0.5f), 0);
      const int xb = shpMin((int)ceilf(xs[k + 1] - 0.5f) - 1, fw - 1);
      shapeHLine(xa, xb, y, color);
    }
  }
}

// Rotated rectangle representing a thick segment (h = half thickness).
// ext0/ext1 extend the ends along the segment direction.
static void shapeStrokeQuad(float x0, float y0, float x1, float y1, float h, float ext0, float ext1, uint16_t color) {
  const float dx = x1 - x0, dy = y1 - y0;
  const float len = sqrtf(dx * dx + dy * dy);
  if (len < 1e-4f) return;

  const float ux = dx / len, uy = dy / len;
  x0 -= ux * ext0;
  y0 -= uy * ext0;
  x1 += ux * ext1;
  y1 += uy * ext1;

  const float nx = -uy * h, ny = ux * h;
  const float qx[4] = {x0 + nx, x1 + nx, x1 - nx, x0 - nx};
  const float qy[4] = {y0 + ny, y1 + ny, y1 - ny, y0 - ny};
  shapeFillPolyF(qx, qy, 4, color);
}

// Segment with thickness and optionally rounded ends
static void shapeStrokeSegment(float x0, float y0, float x1, float y1, int thick, bool roundCaps, bool extend, uint16_t color) {
  const bool rounded = roundCaps && thick >= 3;
  const float h = thick * 0.5f;

  if (thick <= 1 && !rounded) {
    frame.drawLine((int)floorf(x0), (int)floorf(y0), (int)floorf(x1), (int)floorf(y1), color);
    return;
  }

  const float dx = x1 - x0, dy = y1 - y0;
  if (dx * dx + dy * dy < 1e-6f) {   // point
    shapeFillDisc(x0, y0, h, color);
    return;
  }

  const float ext = (extend && !rounded) ? 0.5f : 0.0f;
  shapeStrokeQuad(x0, y0, x1, y1, h, ext, ext, color);

  if (rounded) {
    shapeFillDisc(x0, y0, h, color);
    shapeFillDisc(x1, y1, h, color);
  }
}

// Join between two thick segments meeting at vertex (vx, vy)
static void shapeStrokeJoin(float ax, float ay, float vx, float vy, float bx, float by, float h, int join, uint16_t color) {
  float d1x = vx - ax, d1y = vy - ay;
  float d2x = bx - vx, d2y = by - vy;
  const float l1 = sqrtf(d1x * d1x + d1y * d1y);
  const float l2 = sqrtf(d2x * d2x + d2y * d2y);
  if (l1 < 1e-4f || l2 < 1e-4f) return;

  d1x /= l1; d1y /= l1;
  d2x /= l2; d2y /= l2;

  const float cross = d1x * d2y - d1y * d2x;
  const float dot = d1x * d2x + d1y * d2y;
  if (fabsf(cross) < 1e-3f) return;   // straight: no gap to fill

  if (join == SHAPE_JOIN_ROUND) {
    shapeFillDisc(vx, vy, h, color);
    return;
  }

  // Outer side of the curve
  const float side = (cross > 0.0f) ? -1.0f : 1.0f;
  const float o1x = -d1y * side * h, o1y = d1x * side * h;
  const float o2x = -d2y * side * h, o2y = d2x * side * h;

  float qx[4], qy[4];
  int m = 0;
  qx[m] = vx;       qy[m] = vy;       m++;
  qx[m] = vx + o1x; qy[m] = vy + o1y; m++;

  // Corner tip (limited: at very sharp angles it becomes a bevel)
  if (join == SHAPE_JOIN_MITER && (1.0f + dot) >= 0.2222f) {
    const float k = 1.0f / (1.0f + dot);
    qx[m] = vx + (o1x + o2x) * k;
    qy[m] = vy + (o1y + o2y) * k;
    m++;
  }

  qx[m] = vx + o2x; qy[m] = vy + o2y; m++;
  shapeFillPolyF(qx, qy, m, color);
}

static void shapeStrokePolygon(const float* px, const float* py, int n, bool closed, int bw, int join, bool roundCaps, uint16_t color) {
  const float h = bw * 0.5f;
  const bool rounded = roundCaps && bw >= 3;
  const int edges = closed ? n : n - 1;

  for (int e = 0; e < edges; e++) {
    const int i = e;
    const int j = (e + 1) % n;
    const float ext0 = (!closed && e == 0 && !rounded) ? 0.5f : 0.0f;
    const float ext1 = (!closed && e == edges - 1 && !rounded) ? 0.5f : 0.0f;
    shapeStrokeQuad(px[i], py[i], px[j], py[j], h, ext0, ext1, color);
  }

  const int vStart = closed ? 0 : 1;
  const int vEnd = closed ? n : n - 1;
  for (int v = vStart; v < vEnd; v++) {
    const int p = (v - 1 + n) % n;
    const int q = (v + 1) % n;
    shapeStrokeJoin(px[p], py[p], px[v], py[v], px[q], py[q], h, join, color);
  }

  if (!closed && rounded) {
    shapeFillDisc(px[0], py[0], h, color);
    shapeFillDisc(px[n - 1], py[n - 1], h, color);
  }
}

static void shapeDrawPolygon(const int* xs, const int* ys, int n, bool closed, const ShapeStyle& st, int join, bool roundCaps) {
  float px[SHAPE_POLY_MAX], py[SHAPE_POLY_MAX];
  for (int i = 0; i < n; i++) {
    px[i] = xs[i] + 0.5f;
    py[i] = ys[i] + 0.5f;
  }

  if (st.hasFill) shapeFillPolyF(px, py, n, st.fill);

  if (st.hasBorder) {
    if (st.bw <= 1) {
      const int edges = closed ? n : n - 1;
      for (int e = 0; e < edges; e++) {
        const int j = (e + 1) % n;
        frame.drawLine(xs[e], ys[e], xs[j], ys[j], st.border);
      }
    } else {
      shapeStrokePolygon(px, py, n, closed, st.bw, join, roundCaps, st.border);
    }
  }
}

// Reads points from a Lua table: {{x,y}, {x,y}, ...} or {x1,y1, x2,y2, ...}
static int shapeReadPoints(lua_State* L, int idx, int* xs, int* ys, int maxN) {
  luaL_checktype(L, idx, LUA_TTABLE);
  const int len = (int)luaL_len(L, idx);
  if (len <= 0) return 0;

  lua_rawgeti(L, idx, 1);
  const bool nested = lua_istable(L, -1);
  lua_pop(L, 1);

  int n = 0;
  if (nested) {
    if (len > maxN) luaL_error(L, "polygon has too many points (max %d)", maxN);
    for (int i = 1; i <= len; i++) {
      lua_rawgeti(L, idx, i);
      luaL_checktype(L, -1, LUA_TTABLE);
      lua_rawgeti(L, -1, 1);
      lua_rawgeti(L, -2, 2);
      xs[n] = (int)lroundf((float)lua_tonumber(L, -2));
      ys[n] = (int)lroundf((float)lua_tonumber(L, -1));
      lua_pop(L, 3);
      n++;
    }
  } else {
    if (len / 2 > maxN) luaL_error(L, "polygon has too many points (max %d)", maxN);
    for (int i = 1; i + 1 <= len; i += 2) {
      lua_rawgeti(L, idx, i);
      lua_rawgeti(L, idx, i + 1);
      xs[n] = (int)lroundf((float)lua_tonumber(L, -2));
      ys[n] = (int)lroundf((float)lua_tonumber(L, -1));
      lua_pop(L, 2);
      n++;
    }
  }
  return n;
}

static int shapeReadJoin(lua_State* L, int idx) {
  int join = SHAPE_JOIN_MITER;
  lua_getfield(L, idx, "join");
  if (lua_type(L, -1) == LUA_TSTRING) {
    const char* s = lua_tostring(L, -1);
    if (strcmp(s, "round") == 0) join = SHAPE_JOIN_ROUND;
    else if (strcmp(s, "bevel") == 0) join = SHAPE_JOIN_BEVEL;
  }
  lua_pop(L, 1);
  return join;
}

// Display_DrawPoligon(points [, opts])
// points: {{x,y}, {x,y}, ...} or {x1,y1, x2,y2, ...}  (up to SHAPE_POLY_MAX = 64 vertices)
// opts: fill={r,g,b}, border={r,g,b}, borderWidth=n (default 1, centered on the edge),
//       join="miter"|"bevel"|"round" (thick border corners, default "miter"),
//       closed=false (open polyline), roundCaps=true (round ends if open)
// No fill and no border: a closed polygon is filled white; an open one becomes a white line.
int l_drawPoligon(lua_State* L) {
  int xs[SHAPE_POLY_MAX], ys[SHAPE_POLY_MAX];
  int n = shapeReadPoints(L, 1, xs, ys, SHAPE_POLY_MAX);
  const bool hasOpts = shapeHasOpts(L, 2);

  // Removes consecutive repeated vertices
  int m = 0;
  for (int i = 0; i < n; i++) {
    if (m == 0 || xs[i] != xs[m - 1] || ys[i] != ys[m - 1]) {
      xs[m] = xs[i];
      ys[m] = ys[i];
      m++;
    }
  }
  n = m;

  bool closed = hasOpts ? shapeReadBool(L, 2, "closed", true) : true;
  if (closed && n > 1 && xs[0] == xs[n - 1] && ys[0] == ys[n - 1]) n--;
  if (n < 2) return 0;
  if (n == 2) closed = false;

  ShapeStyle st;
  shapeReadStyle(L, 2, hasOpts, 64, closed, st);

  int join = SHAPE_JOIN_MITER;
  bool roundCaps = false;
  if (hasOpts) {
    join = shapeReadJoin(L, 2);
    roundCaps = shapeReadBool(L, 2, "roundCaps", false);
  }

  uint32_t hh = hmix(0x504F4C59u, (uint32_t)n);
  for (int i = 0; i < n; i++) { hh = hmix(hh, (uint32_t)xs[i]); hh = hmix(hh, (uint32_t)ys[i]); }
  hh = hmix(hh, (closed ? 1u : 0u) | (roundCaps ? 2u : 0u));
  hh = hmix(hh, (uint32_t)join);
  hh = hmixStyle(hh, st);

  flushClear();
  shapeDrawPolygon(xs, ys, n, closed, st, join, roundCaps);

  int minX = xs[0], maxX = xs[0], minY = ys[0], maxY = ys[0];
  for (int i = 1; i < n; i++) {
    minX = shpMin(minX, xs[i]);
    maxX = shpMax(maxX, xs[i]);
    minY = shpMin(minY, ys[i]);
    maxY = shpMax(maxY, ys[i]);
  }
  const int pad = st.hasBorder ? (st.bw * 2 + 2) : 1;   // slack for thickness and corner tips
  cmdRecord(hh, minX - pad, minY - pad, (maxX - minX + 1) + 2 * pad, (maxY - minY + 1) + 2 * pad);
  return 0;
}

// Display_DrawLine(x1, y1, x2, y2 [, opts])
// opts: color={r,g,b} (default white), thickness=n (default 1), roundCaps=true (round ends),
//       dash=n (dash length, enables dashing), gap=n (space between dashes, default = dash)
// Tip: dash=1 + large gap + roundCaps + thickness>=3 makes a dotted line.
int l_drawLine(lua_State* L) {
  const int x1 = shapeArgInt(L, 1);
  const int y1 = shapeArgInt(L, 2);
  const int x2 = shapeArgInt(L, 3);
  const int y2 = shapeArgInt(L, 4);
  const bool hasOpts = shapeHasOpts(L, 5);

  uint16_t color = tft.color565(255, 255, 255);
  int thick = 1, dash = 0, gap = -1;
  bool caps = false;

  if (hasOpts) {
    shapeReadColor(L, 5, "color", color);
    thick = shapeReadInt(L, 5, "thickness", 1);
    caps = shapeReadBool(L, 5, "roundCaps", false);
    dash = shapeReadInt(L, 5, "dash", 0);
    gap = shapeReadInt(L, 5, "gap", -1);
  }
  thick = shpClamp(thick, 1, 255);

  uint32_t hh = hmix(0x4C494E45u, (uint32_t)x1);
  hh = hmix(hh, (uint32_t)y1); hh = hmix(hh, (uint32_t)x2); hh = hmix(hh, (uint32_t)y2);
  hh = hmix(hh, color); hh = hmix(hh, (uint32_t)thick); hh = hmix(hh, caps ? 1u : 0u);
  hh = hmix(hh, (uint32_t)dash); hh = hmix(hh, (uint32_t)gap);

  flushClear();

  const float ax = x1 + 0.5f, ay = y1 + 0.5f;
  const float bx = x2 + 0.5f, by = y2 + 0.5f;

  if (dash <= 0) {
    shapeStrokeSegment(ax, ay, bx, by, thick, caps, true, color);
  } else {
    if (gap < 0) gap = dash;
    const float dx = bx - ax, dy = by - ay;
    const float len = sqrtf(dx * dx + dy * dy);

    if (len < 1e-4f) {
      shapeStrokeSegment(ax, ay, bx, by, thick, caps, false, color);
    } else {
      const float ux = dx / len, uy = dy / len;
      const float period = (float)(dash + gap);
      // At 1 px thickness drawLine includes both ends, so the dash is 1 px shorter
      const float dashLen = (thick <= 1) ? (float)(dash - 1) : (float)dash;

      for (float pos = 0.0f; pos < len; pos += period) {
        const float e = fminf(pos + dashLen, len);
        shapeStrokeSegment(ax + ux * pos, ay + uy * pos, ax + ux * e, ay + uy * e, thick, caps, false, color);
      }
    }
  }

  const int pad = thick / 2 + 2;
  const int minX = shpMin(x1, x2), minY = shpMin(y1, y2);
  const int w = (x1 > x2 ? x1 - x2 : x2 - x1) + 1;
  const int h = (y1 > y2 ? y1 - y2 : y2 - y1) + 1;
  cmdRecord(hh, minX - pad, minY - pad, w + 2 * pad, h + 2 * pad);
  return 0;
}

// Sprites
static Sprite* checkSprite(lua_State* L, int index) {
  return (Sprite*)luaL_checkudata(L, index, LUA_SPRITE_DEFINITION);
}

int l_sprite_free(lua_State* L) {
  Sprite* spr = checkSprite(L, 1);
  spr->freeAll();   // frees internal sprite + row table
  return 0;
}

int l_sprite_constructor(lua_State* L) {
  const char* path = luaL_checkstring(L, 2);
  int w = luaL_checkinteger(L, 3);
  int h = luaL_checkinteger(L, 4);

  Sprite* spr = (Sprite*)lua_newuserdata(L, sizeof(Sprite));
  new (spr) Sprite();

  if (!spr->load(path, w, h)) {
    return luaL_error(L, "Sprite load failed");
  }

  luaL_getmetatable(L, LUA_SPRITE_DEFINITION);
  lua_setmetatable(L, -2);

  return 1;
}

int l_sprite_draw(lua_State* L) {
  Sprite* spr = checkSprite(L, 1);
  int x = luaL_checkinteger(L, 2);
  int y = luaL_checkinteger(L, 3);

  spr->draw(x, y);
  return 0;
}

int l_sprite_gc(lua_State* L) {
  Sprite* spr = checkSprite(L, 1);
  spr->~Sprite();
  return 0;
}

void registerSprite(lua_State* L) {

  // creates the userdata metatable
  luaL_newmetatable(L, LUA_SPRITE_DEFINITION);

  // __gc
  lua_pushcfunction(L, l_sprite_gc);
  lua_setfield(L, -2, "__gc");

  // methods
  lua_newtable(L);

  lua_pushcfunction(L, l_sprite_draw);
  lua_setfield(L, -2, "draw");

  lua_pushcfunction(L, l_sprite_free);
  lua_setfield(L, -2, "free");

  lua_setfield(L, -2, "__index");

  lua_pop(L, 1);

  // ===== Tabela global Sprite =====
  lua_newtable(L);

  // table metatable to support __call
  lua_newtable(L);
  lua_pushcfunction(L, l_sprite_constructor);
  lua_setfield(L, -2, "__call");
  lua_setmetatable(L, -2);

  lua_setglobal(L, "Sprite");
}

// OS FUNCTIONS
int l_getFreeMemory(lua_State* L){
  lua_pushinteger(L, ESP.getFreePsram());
  return 1; // number of returned values
}

int l_getMemorySize(lua_State* L){
  lua_pushinteger(L, ESP.getPsramSize());
  return 1;
}

int l_getFreeHeapMemory(lua_State* L){
  lua_pushinteger(L, ESP.getFreeHeap());
  return 1; // number of returned values
}

int l_getHeapMemorySize(lua_State* L){
  lua_pushinteger(L, ESP.getHeapSize());
  return 1;
}

int l_getCpuTemperature(lua_State* L){
    lua_pushnumber(L, temperatureRead());
    return 1;
}

int l_getLuaHeapUsage(lua_State* L){
  lua_pushnumber(L, luaHeapUsed);
  return 1;
}

int l_getUserUsername(lua_State* L){
  const char* username = UserConfiguration["username"];
  lua_pushstring(L, username);
  return 1;
}

int l_getUserPassword(lua_State* L){
  const char* password = UserConfiguration["password"];
  lua_pushstring(L, password);
  return 1;
}

// MOUSE SUPPORT
// ===== MOUSE BLUETOOTH (BLE HID) =====
#define BLE_MOUSE_DEBUG 0              // 1 = prints on Serial the bytes the mouse sends
#define BLE_FORCE_BOOT_PROTOCOL 0      // 1 = requests the simple "boot" format (some mice don't accept it)
#define BLE_MOUSE_NAME ""              // optional: part of the mouse name to force the choice

portMUX_TYPE mouseMux = portMUX_INITIALIZER_UNLOCKED;

int  mouseX = 240;                 // starts at the center (480x320)
int  mouseY = 160;
bool mouseBtn1 = false;            // left
bool mouseBtn2 = false;            // right
int  mouseScroll = 0;              // accumulated since the last read
int  mouseDX = 0;                  // raw movement accumulated since the last read (no screen limit)
int  mouseDY = 0;
volatile bool mouseConnected = false;

static NimBLEClient* bleClient = nullptr;
static NimBLEAddress bleTargetAddr;
static volatile bool bleFound = false;
static volatile bool bleDisconnected = false;

volatile bool bluetoothEnabled = false;   // initial Bluetooth state (true = same as previous behavior)
static bool bleStackUp = false;
static std::string bleTargetName;
static char bleConnectedName[48] = "";   // name of the connected device (safe copy for Lua)

// Blacklist: devices refused with "N". Only cleared when Bluetooth is turned off/on.
static std::vector<std::string> bleBlacklist;
static SemaphoreHandle_t bleBlacklistMutex = nullptr;

static bool bleIsBlacklisted(const std::string& addr) {
  bool found = false;
  if (bleBlacklistMutex && xSemaphoreTake(bleBlacklistMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
    for (auto& a : bleBlacklist) {
      if (a == addr) { found = true; break; }
    }
    xSemaphoreGive(bleBlacklistMutex);
  }
  return found;
}

static void bleBlacklistAdd(const std::string& addr) {
  if (bleBlacklistMutex && xSemaphoreTake(bleBlacklistMutex, portMAX_DELAY) == pdTRUE) {
    bleBlacklist.push_back(addr);
    xSemaphoreGive(bleBlacklistMutex);
  }
}

static void bleBlacklistClear() {
  if (bleBlacklistMutex && xSemaphoreTake(bleBlacklistMutex, portMAX_DELAY) == pdTRUE) {
    bleBlacklist.clear();
    xSemaphoreGive(bleBlacklistMutex);
  }
}

// A mouse report arrives
static void bleMouseNotify(NimBLERemoteCharacteristic* chr, uint8_t* d, size_t len, bool isNotify) {
#if BLE_MOUSE_DEBUG
  Serial.printf("[BLE] report (%s) len %d:", chr->getUUID().toString().c_str(), (int)len);
  for (size_t i = 0; i < len; i++) Serial.printf(" %02X", d[i]);
  Serial.println();
#endif

  int btn = 0, dx = 0, dy = 0, wh = 0;

  if (len == 3 || len == 4) {
    // Boot protocol: [buttons][dx][dy][wheel]
    btn = d[0];
    dx = (int8_t)d[1];
    dy = (int8_t)d[2];
    if (len == 4) wh = (int8_t)d[3];
  } else if (len == 6 || len == 7) {
    // Common 16-bit format: [buttons][x lo][x hi][y lo][y hi][wheel]...
    btn = d[0];
    dx = (int16_t)(d[1] | (d[2] << 8));
    dy = (int16_t)(d[3] | (d[4] << 8));
    wh = (int8_t)d[5];
  } else {
    return;   // unknown format: only the log above
  }

  portENTER_CRITICAL(&mouseMux);

  mouseBtn1 = (btn & 0x01) != 0;
  mouseBtn2 = (btn & 0x02) != 0;

  mouseX += dx;
  mouseY += dy;   // positive y = down, same as the screen

  if (mouseX < 0) mouseX = 0;
  if (mouseY < 0) mouseY = 0;
  if (mouseX > tft.width()  - 1) mouseX = tft.width()  - 1;
  if (mouseY > tft.height() - 1) mouseY = tft.height() - 1;

  mouseScroll += wh;
  mouseDX += dx;
  mouseDY += dy;

  portEXIT_CRITICAL(&mouseMux);
}

class MouseClientCb : public NimBLEClientCallbacks {
  void onDisconnect(NimBLEClient* c, int reason) override {
    bleDisconnected = true;
  }
};
static MouseClientCb bleClientCb;

class MouseScanCb : public NimBLEScanCallbacks {
  void onResult(const NimBLEAdvertisedDevice* dev) override {
    // Mouse already connected (or BT off): stop searching and updating
    if (bleFound || mouseConnected || !bluetoothEnabled) return;

    std::string name = dev->getName();
    bool hasHid = dev->isAdvertisingService(NimBLEUUID((uint16_t)0x1812));
    uint16_t app = dev->haveAppearance() ? dev->getAppearance() : 0;

    bool match = false;
    if (strlen(BLE_MOUSE_NAME) > 0) {
      match = (name.find(BLE_MOUSE_NAME) != std::string::npos);
    } else {
      // Mouse by appearance, or any HID that isn't a keyboard
      match = (app == 0x03C2) || (app == 0x03C0) || (hasHid && app != 0x03C1);
    }
    if (!match) return;

    // Previously refused (N): ignore until Bluetooth is turned off and on
    std::string addr = dev->getAddress().toString();
    if (bleIsBlacklisted(addr)) return;

    bleTargetAddr = dev->getAddress();
    bleTargetName = name;
    bleFound = true;
    Serial.printf("[BLE] Mouse candidate: '%s' (%s)\n", name.c_str(), addr.c_str());
    NimBLEDevice::getScan()->stop();
  }
};
static MouseScanCb bleScanCb;

static bool bleConnectMouse() {
  if (!bleClient) {
    bleClient = NimBLEDevice::createClient();
    bleClient->setClientCallbacks(&bleClientCb, false);
    bleClient->setConnectTimeout(8000);   // ms
  }

  bleDisconnected = false;

  if (!bleClient->connect(bleTargetAddr)) {
    Serial.println("[BLE] Connect failed");
    return false;
  }

  // Pairing/encryption (HID requires it). The pairing is saved in NVS.
  if (!bleClient->secureConnection()) {
    Serial.println("[BLE] Secure connection failed");
    bleClient->disconnect();
    return false;
  }

  NimBLERemoteService* hid = bleClient->getService(NimBLEUUID((uint16_t)0x1812));
  if (!hid) {
    Serial.println("[BLE] HID service not found");
    bleClient->disconnect();
    return false;
  }

#if BLE_FORCE_BOOT_PROTOCOL
  // Requests the "boot protocol" (simple 3-4 byte format)
  NimBLERemoteCharacteristic* proto = hid->getCharacteristic(NimBLEUUID((uint16_t)0x2A4E));
  if (proto && proto->canWriteNoResponse()) {
    uint8_t boot = 0;
    proto->writeValue(&boot, 1, false);
  }
#endif

  // Subscribes to the boot report (0x2A33) and all normal reports (0x2A4D)
  int subs = 0;
  for (auto chr : hid->getCharacteristics(true)) {
    NimBLEUUID u = chr->getUUID();
    if (u == NimBLEUUID((uint16_t)0x2A33) || u == NimBLEUUID((uint16_t)0x2A4D)) {
      if (chr->canNotify() && chr->subscribe(true, bleMouseNotify)) {
        subs++;
        Serial.printf("[BLE] subscribed to %s\n", u.toString().c_str());
      }
    }
  }

  if (subs == 0) {
    Serial.println("[BLE] No report characteristic to subscribe");
    bleClient->disconnect();
    return false;
  }

  portENTER_CRITICAL(&mouseMux);
  mouseScroll = 0;
  portEXIT_CRITICAL(&mouseMux);

  strlcpy(bleConnectedName, bleTargetName.empty() ? "Mouse" : bleTargetName.c_str(), sizeof(bleConnectedName));
  mouseConnected = true;
  Serial.println("[BLE] Mouse connected");
  return true;
}

static void bleStackStart() {
  NimBLEDevice::init("RazorOS");
  NimBLEDevice::setSecurityAuth(true, false, true);               // bonding, no MITM, Secure Connections
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);      // "Just Works"

  NimBLEScan* scan = NimBLEDevice::getScan();
  scan->setScanCallbacks(&bleScanCb, false);
  scan->setActiveScan(false);   // passive: much lighter on the radio shared with Wi-Fi
  scan->setInterval(160);
  scan->setWindow(30);          // ~19% duty cycle (was 99%: it killed the Wi-Fi scan)

  bleClient = nullptr;
  bleDisconnected = false;
  bleFound = false;
  bleStackUp = true;
  Serial.println("[BLE] Bluetooth ON");
}

static void bleStackStop() {
  NimBLEScan* scan = NimBLEDevice::getScan();
  if (scan->isScanning()) scan->stop();
  if (bleClient && bleClient->isConnected()) bleClient->disconnect();

  mouseConnected = false;
  portENTER_CRITICAL(&mouseMux);
  mouseBtn1 = false;
  mouseBtn2 = false;
  mouseScroll = 0;
  portEXIT_CRITICAL(&mouseMux);

  NimBLEDevice::deinit(true);   // frees client/scan; the pairing (bond) stays in NVS
  bleClient = nullptr;
  bleFound = false;
  bleStackUp = false;
  Serial.println("[BLE] Bluetooth OFF");
}

// Background task: turns the BLE stack on/off, searches for a mouse, asks the user, connects and reconnects if it drops
static void bleMouseTask(void* arg) {
  for (;;) {
    // ----- Bluetooth desligado -----
    if (!bluetoothEnabled) {
      if (bleStackUp) bleStackStop();
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }
    if (!bleStackUp) bleStackStart();

    // ----- Mouse connected: do NOT search or update the device list -----
    if (mouseConnected) {
      if (bleDisconnected || !bleClient || !bleClient->isConnected()) {
        mouseConnected = false;
        portENTER_CRITICAL(&mouseMux);
        mouseBtn1 = false;
        mouseBtn2 = false;
        mouseScroll = 0;
        portEXIT_CRITICAL(&mouseMux);
        Serial.println("[BLE] Mouse disconnected");
      }
      vTaskDelay(pdMS_TO_TICKS(200));
      continue;
    }

    // ----- Procurando -----
    NimBLEScan* scan = NimBLEDevice::getScan();
    bleFound = false;
    scan->start(5000, false);                // 5 s, non-blocking

    uint32_t t0 = millis();
    while (!bleFound && bluetoothEnabled && (millis() - t0) < 6000) vTaskDelay(pdMS_TO_TICKS(50));
    scan->stop();

    if (!bluetoothEnabled) continue;         // the top of the loop shuts down the stack

    if (bleFound) {
      std::string addr = bleTargetAddr.toString();
      std::string name = bleTargetName;

      // The kernel pauses Lua and shows the dialog; it only returns when the user presses Y or N
      bool wants = kernelAskConnectBluetooth(name.c_str(), addr.c_str());
      if (!bluetoothEnabled) continue;

      if (wants) {
        if (!bleConnectMouse()) {
          vTaskDelay(pdMS_TO_TICKS(10000));  // failed: wait before offering again
        }
      } else {
        bleBlacklistAdd(addr);
        Serial.printf("[BLE] %s blacklisted until Bluetooth is toggled\n", addr.c_str());
      }
    }
    vTaskDelay(pdMS_TO_TICKS(500));
  }
}

void bleMouseBegin() {
  if (!bleBlacklistMutex) bleBlacklistMutex = xSemaphoreCreateMutex();
  xTaskCreatePinnedToCore(bleMouseTask, "BLE_MOUSE", 8192, NULL, 1, NULL, 0);
  Serial.println("BLE Mouse task started");
}

// OS_UpdateMouseTask()
// No longer needed (BLE runs in its own task), but it stays exported
// so Lua apps that already call this function don't break.
int l_OS_UpdateMouseTask(lua_State* L) {
  return 0;
}

// OS_HasMouseConnected() -> boolean
int l_OS_HasMouseConnected(lua_State* L) {
  lua_pushboolean(L, mouseConnected);
  return 1;
}

// OS_GetMousePosition() -> { x, y }
int l_OS_GetMousePosition(lua_State* L) {
  portENTER_CRITICAL(&mouseMux);
  int x = mouseX;
  int y = mouseY;
  portEXIT_CRITICAL(&mouseMux);

  lua_createtable(L, 2, 0);
  lua_pushinteger(L, x);
  lua_rawseti(L, -2, 1);
  lua_pushinteger(L, y);
  lua_rawseti(L, -2, 2);
  return 1;
}

// OS_IsMouse1Pressed() -> boolean (left)
int l_OS_IsMouse1Pressed(lua_State* L) {
  portENTER_CRITICAL(&mouseMux);
  bool b = mouseBtn1;
  portEXIT_CRITICAL(&mouseMux);
  lua_pushboolean(L, b);
  return 1;
}

// OS_IsMouse2Pressed() -> boolean (right)
int l_OS_IsMouse2Pressed(lua_State* L) {
  portENTER_CRITICAL(&mouseMux);
  bool b = mouseBtn2;
  portEXIT_CRITICAL(&mouseMux);
  lua_pushboolean(L, b);
  return 1;
}

// OS_GetMouseDelta() -> dx, dy (raw movement accumulated since the last call; reset on read)
// Unlike OS_GetMousePosition, it doesn't stop at the screen edges: ideal for a free camera.
int l_OS_GetMouseDelta(lua_State* L) {
  portENTER_CRITICAL(&mouseMux);
  int dx = mouseDX, dy = mouseDY;
  mouseDX = 0;
  mouseDY = 0;
  portEXIT_CRITICAL(&mouseMux);
  lua_pushinteger(L, dx);
  lua_pushinteger(L, dy);
  return 2;
}

// OS_GetMouseScrollDelta() -> integer (accumulated since the last call; reset on read)
int l_OS_GetMouseScrollDelta(lua_State* L) {
  portENTER_CRITICAL(&mouseMux);
  int s = mouseScroll;
  mouseScroll = 0;
  portEXIT_CRITICAL(&mouseMux);
  lua_pushinteger(L, s);
  return 1;
}

// ===== KEYBOARD (3x10 matrix + 2 pages; the 2nd changes with CAPSLOCK) =====
// KB_ROWS / KB_COLS are now #defines at the top of the file (see "KEYBOARD MATRIX SIZE")

const int kbRowPins[KB_ROWS] = {8, 21, 41};                           // Y1..Y3 (INPUT_PULLUP)
const int kbColPins[KB_COLS] = {48, 45, 17, 16, 40, 18, 42, 39, 47, 7}; // X1..X10

// Names exactly as returned by OS_GetPressedKey ("" = no key)
// Table 0: page 1
// Table 1: page 2
// Table 2: page 2 with CAPSLOCK active
const char* const kbLayout[3][KB_ROWS][KB_COLS] = {
  {
    {"Q", "W", "E", "R", "T", "Y", "U", "I", "O", "P"},
    {"A", "S", "D", "F", "G", "H", "J", "K", "L", "RETURN"},
    {"Z", "X", "C", "V", "SPACE", "B", "N", "M", "FUNCTION", "ENTER"}
  },
  {
    {"1", "2", "3", "4", "5", "6", "7", "8", "9", "0"},
    {"CAPSLOCK", "!", "?", "+", "-", "*", "=", "~", ":", "RETURN"},
    {"%", "/", "\"", "(", ")", "^", ",", ".", "fun", "ENTER"}
  },
  {
    {"ESC", "F1", "F2", "F3", "F4", "F5", "F6", "F7", "F8", "F9"},
    {"CAPSLOCK", "@", "$", "", "", "", "WifiToggle", "BluetoothToggle", "", "RETURN"},
    {"HOME", "", "", "[", "]", "<", ">", "", "fun", "ENTER"}
  }
};

bool kbMatrix[KB_ROWS][KB_COLS];       // [row][column], true = pressed
volatile uint8_t kbLayer = 0;                   // current page (0 or 1)
volatile bool kbCapsLock = false;               // CAPSLOCK active -> uppercase letters
volatile uint32_t kbDelayMs = KB_DEFAULT_DELAY_MS;     // delay global anti-flood (ms)
uint32_t kbLastAcceptMs = 0;
bool kbTimerStarted = false;
SemaphoreHandle_t kbScanMutex = nullptr;   // Lua and the kernel task scan the same matrix

// Layer actually used in kbLayout:
// page 0 -> table 0
// page 1 -> table 1, or table 2 if CAPSLOCK is active
uint8_t keyboardEffectiveLayer() {
  if (kbLayer == 1 && kbCapsLock) return 2;
  return kbLayer;
}

// Keys that belong to the kernel (they never reach Lua)
static inline bool kernelIsReservedKey(const char* name) {
  return strcmp(name, KEY_WIFI_TOGGLE) == 0 || strcmp(name, KEY_BLUETOOTH_TOGGLE) == 0;
}

void keyboardInit() {
  if (!kbScanMutex) kbScanMutex = xSemaphoreCreateMutex();
  for (int l = 0; l < KB_ROWS; l++) pinMode(kbRowPins[l], INPUT_PULLUP);
  // Columns start in high impedance
  for (int c = 0; c < KB_COLS; c++) pinMode(kbColPins[c], INPUT);
}

// true when the anti-flood timer has finished (or was never started)
bool keyboardTimerReady() {
  if (!kbTimerStarted) return true;
  return (uint32_t)(millis() - kbLastAcceptMs) >= kbDelayMs;
}

void keyboardStartTimer() {
  kbLastAcceptMs = millis();
  kbTimerStarted = true;
}

// Scans the matrix into 'm' (mutex-protected: Lua and kernel may scan at the same time)
void keyboardScanInto(bool m[KB_ROWS][KB_COLS]) {
  if (kbScanMutex) xSemaphoreTake(kbScanMutex, portMAX_DELAY);

  for (int c = 0; c < KB_COLS; c++) {
    pinMode(kbColPins[c], OUTPUT);
    digitalWrite(kbColPins[c], LOW);
    delayMicroseconds(5);

    for (int l = 0; l < KB_ROWS; l++) {
      m[l][c] = (digitalRead(kbRowPins[l]) == LOW);
    }

    pinMode(kbColPins[c], INPUT);
  }

  if (kbScanMutex) xSemaphoreGive(kbScanMutex);
}

void keyboardScan() {
  // An app often calls OS_IsKeyPressed/OS_GetPressedKey several times per frame: each call scanned the whole
  // matrix (10 columns x pinMode/digitalWrite/5us). Reuses the last scan for up to 1.5 ms.
  static uint32_t lastScanUs = 0;
  static bool haveScan = false;
  const uint32_t now = (uint32_t)esp_timer_get_time();
  if (haveScan && (uint32_t)(now - lastScanUs) < 1500u) return;
  keyboardScanInto(kbMatrix);
  lastScanUs = (uint32_t)esp_timer_get_time();
  haveScan = true;
}

// Physical position of the FUNCTION key (the same on all pages)
bool keyboardIsFunctionCell(int layer, int l, int c) {
  (void)layer;
  return (l == 2 && c == 8);
}

// true if FUNCTION (or CAPSLOCK, on page 2) is pressed: the key is consumed and not
// reported to Lua. The kernel task (kernelTask) is what switches the page / toggles CAPSLOCK,
// as it scans the keyboard all the time, even when the Lua app doesn't read the keyboard.
bool keyboardHandleFunction() {
  for (int c = 0; c < KB_COLS; c++) {
    if (keyboardIsFunctionCell(kbLayer, 2, c) && kbMatrix[2][c]) return true;
  }
  if (kbLayer == 1 && kbMatrix[1][0]) return true;
  return false;
}

// Letters are lowercase by default; uppercase with CAPSLOCK active.
// Keys that aren't a single letter (numbers, symbols, RETURN, F1...) stay as they are.
const char* keyboardApplyCase(const char* name, char* buf) {
  if (name[0] != '\0' && name[1] == '\0' && isalpha((unsigned char)name[0])) {
    buf[0] = kbCapsLock ? toupper((unsigned char)name[0]) : tolower((unsigned char)name[0]);
    buf[1] = '\0';
    return buf;
  }
  return name;
}

// OS_SetKeyboardDelay(ms) - global delay (in ms) between accepted keys
int l_OS_SetKeyboardDelay(lua_State* L) {
  lua_Integer ms = luaL_checkinteger(L, 1);
  if (ms < 0) ms = 0;
  kbDelayMs = (uint32_t)ms;
  return 0;
}

// OS_GetPressedKey() -> string | nil
// Returns the name of the pressed key (only one) or nil if none / timer running.
int l_OS_GetPressedKey(lua_State* L) {
  kernelLuaCheckpoint();
  luaSwitchCheck(L);

  if (!keyboardTimerReady()) {
    lua_pushnil(L);
    return 1;
  }

  keyboardScan();

  if (keyboardHandleFunction()) {
    lua_pushnil(L);
    return 1;
  }

  for (int l = 0; l < KB_ROWS; l++) {
    for (int c = 0; c < KB_COLS; c++) {
      const char* name = kbLayout[keyboardEffectiveLayer()][l][c];
      if (name[0] != '\0' && kbMatrix[l][c] && !kernelIsReservedKey(name)) {
        keyboardStartTimer();
        char caseBuf[2];
        lua_pushstring(L, keyboardApplyCase(name, caseBuf));
        return 1;
      }
    }
  }

  lua_pushnil(L);
  return 1;
}

// OS_IsKeyPressed(key) -> boolean
// true if the requested key is pressed (and the anti-flood timer allowed the read).
// The timer is only restarted when the requested key is the one detected.
int l_OS_IsKeyPressed(lua_State* L) {
  const char* key = luaL_checkstring(L, 1);

  kernelLuaCheckpoint();
  luaSwitchCheck(L);

  if (!keyboardTimerReady()) {
    lua_pushboolean(L, 0);
    return 1;
  }

  keyboardScan();

  if (keyboardHandleFunction()) {
    lua_pushboolean(L, 0);
    return 1;
  }

  for (int l = 0; l < KB_ROWS; l++) {
    for (int c = 0; c < KB_COLS; c++) {
      const char* name = kbLayout[keyboardEffectiveLayer()][l][c];
      if (name[0] != '\0' && kbMatrix[l][c] && !kernelIsReservedKey(name) && strcasecmp(name, key) == 0) {
        keyboardStartTimer();
        lua_pushboolean(L, 1);
        return 1;
      }
    }
  }

  lua_pushboolean(L, 0);
  return 1;
}

// ===== KERNEL SERVICES: Lua pause, notification, BT dialog, Wi-Fi/BT toggles =====
static TaskHandle_t luaTaskHandle = nullptr;
static volatile bool luaTaskAlive = false;
static volatile bool luaPauseReq = false;
static volatile bool luaParked = false;

// Called by the Lua task at safe points (without holding SPI/SD). If the kernel asked for a pause, blocks here.
void kernelLuaCheckpoint() {
  if (!luaPauseReq) return;
  if (xTaskGetCurrentTaskHandle() != luaTaskHandle) return;

  luaParked = true;
  while (luaPauseReq) vTaskDelay(pdMS_TO_TICKS(5));
  luaParked = false;
}

static void kernelPauseLua() {
  luaPauseReq = true;
  if (!luaTaskAlive) return;

  // Waits for Lua to reach the next checkpoint (doesn't hang forever if Lua is in a long computation)
  uint32_t t0 = millis();
  while (!luaParked && (millis() - t0) < 400) vTaskDelay(pdMS_TO_TICKS(2));
}

static void kernelResumeLua() {
  luaPauseReq = false;
  uint32_t t0 = millis();
  while (luaParked && (millis() - t0) < 50) vTaskDelay(pdMS_TO_TICKS(1));
}

// ----- Kernel access to the display -----
// The display is now written by the blit task. To draw on it directly, the kernel pauses Lua, waits for the blit queue
// to drain and takes gPresentMutex.
static void kernelDisplayBegin() {
  kernelPauseLua();
  displayWaitIdle();
  if (gPresentMutex) xSemaphoreTake(gPresentMutex, portMAX_DELAY);
}

static void kernelDisplayEnd() {
  if (gPresentMutex) xSemaphoreGive(gPresentMutex);
  kernelResumeLua();
}

// Repaints a region from the last frame sent by Lua (with the toast on top, if active)
static void kernelRepaint(int x, int y, int w, int h) {
  presentRect(gLastShownIdx >= 0 ? gLastShownIdx : 0, x, y, w, h, gLastLayerIdx);
}

// ----- Quick notification (toast) -----
// Rendered once into a small sprite; presentRect() composites it into the DMA blocks (rounded corners = color key).
static char toastText[40] = "";
static volatile uint32_t toastUntilMs = 0;

static void renderToastSprite() {
  const uint16_t bg = tft.color565(25, 25, 25);
  toastSpr.fillScreen(tft.color565(255, 0, 255));                 // cor-chave (transparente)
  toastKey = ((const uint16_t*)toastSpr.getBuffer())[0];
  toastSpr.fillRoundRect(0, 0, TOAST_W, TOAST_H, 6, bg);
  toastSpr.drawRoundRect(0, 0, TOAST_W, TOAST_H, 6, TFT_WHITE);
  toastSpr.setFont(&fonts::Font2);
  toastSpr.setTextSize(1);
  toastSpr.setTextColor(TFT_WHITE, bg);
  toastSpr.setTextDatum(textdatum_t::middle_center);
  toastSpr.drawString(toastText, TOAST_W / 2, TOAST_H / 2);
}

void kernelShowToast(const char* msg) {
  if (!gToastOk) return;
  kernelDisplayBegin();
  strlcpy(toastText, msg, sizeof(toastText));
  renderToastSprite();
  toastUntilMs = millis() + TOAST_DURATION_MS;
  toastActive = true;
  kernelRepaint(TOAST_X, TOAST_Y, TOAST_W, TOAST_H);
  kernelDisplayEnd();
}

// Removes the notification: restores the area from Lua's last frame
static void kernelHideToast() {
  kernelDisplayBegin();
  toastActive = false;
  kernelRepaint(TOAST_X, TOAST_Y, TOAST_W, TOAST_H);
  kernelDisplayEnd();
}

// ----- Wi-Fi (manager: background scanning, connection and time sync) -----
volatile bool wifiEnabled = false;   // syncTime() already leaves Wi-Fi off after boot

#define WIFI_CONNECT_TIMEOUT_MS 20000   // maximum time trying to connect
#define WIFI_FAILED_SHOW_MS 3000        // how long the "failed" status stays visible to Lua
#define WIFI_SCAN_INTERVAL_MS 8000      // interval between scans (while someone is requesting the list)
#define WIFI_SCAN_KEEPALIVE_MS 15000    // keeps scanning for this long after the last OS_GetFoundWifiNetworks call
#define WIFI_SCAN_TIMEOUT_MS 10000
#define WIFI_MAX_NETWORKS 24
// ----- OTA: shared state (the implementation is near setup()) -----
static volatile bool gBootComplete = false;   // setup() finished
static volatile bool gOtaActive = false;      // update in progress: the kernel owns the display
static volatile bool gOtaVmClosed = false;    // a task Lua fechou a VM e parou
static volatile bool otaChecked = false;      // GitHub answered on this connection (no need to check again)
static volatile bool otaBusy = false;         // check task running
static volatile bool otaKernelCheckReq = false; // asks kernelTask to run the check (without creating a new task)
static volatile uint32_t otaRetryMs = 0;      // next attempt after a failure
static volatile uint8_t otaFails = 0;         // failures on this connection (gives up at 3)
static volatile bool otaLuaRunReq = false;      // asks the Lua task (VM closed) to run the check
static volatile bool otaClosedCheckReq = false; // check failed for lack of RAM: redo it with the Lua VM closed
static volatile int otaAskState = 0;          // 0 = nothing, 1 = new release available (popup pending)
static char otaTag[24], otaDeclined[24], otaFwUrl[256], otaZipUrl[256];
static size_t otaFwSize = 0, otaZipSize = 0;
static const char* volatile gOtaStatus = "";
static volatile int gOtaProgress = 0;
static void otaMaybeCheck();
static void kernelRunOtaDialog();
static void kernelOtaClosedCheck();
static void otaCheckRun();

#define WIFI_TIME_RETRY_MS 15000        // wait between time sync attempts

// Saved credentials (copy of SystemConfiguration["Wifi"]). The JSON is only updated and written
// in wifiFlushPendingSave(), which runs in the Lua task (the same one that uses the SD for the other saves).
static char wifiSavedSsid[33] = "";
static char wifiSavedPass[65] = "";
static volatile bool wifiSavePending = false;

static volatile bool wifiConnecting = false;
static volatile bool wifiFailed = false;
static volatile uint32_t wifiFailedAtMs = 0;
static volatile bool wifiTimeSynced = false;

static volatile bool wifiScanStarted = false;
static volatile bool wifiScanning = false;
static volatile bool wifiScanNow = false;
static volatile uint32_t wifiScanKeepUntilMs = 0;

static volatile bool wifiConnReq = false;     // connection request coming from Lua
static char wifiReqSsid[33] = "";
static char wifiReqPass[65] = "";

static std::vector<std::string> wifiNetworks;           // SSIDs from the last scan (strongest first)
static SemaphoreHandle_t wifiNetMutex = nullptr;        // protects wifiNetworks
static SemaphoreHandle_t wifiDrvMutex = nullptr;        // protects short calls to the driver (WiFi.*)

static inline void wifiLock()   { if (wifiDrvMutex) xSemaphoreTake(wifiDrvMutex, portMAX_DELAY); }
static inline void wifiUnlock() { if (wifiDrvMutex) xSemaphoreGive(wifiDrvMutex); }

#define WIFI_AUTOCONNECT_MS 12000   // time given to the saved network to connect before allowing scan/retry
#define WIFI_RECONNECT_MS 15000     // interval between new attempts on the saved network
static volatile uint32_t wifiLastBeginMs = 0;

// Call with the driver lock held
static void wifiBeginSaved() {
  if (wifiSavedSsid[0] != '\0') {
    WiFi.begin(wifiSavedSsid, wifiSavedPass[0] ? wifiSavedPass : nullptr);   // non-blocking
    wifiLastBeginMs = millis();
    Serial.printf("[WIFI] Auto-connecting to saved '%s'\n", wifiSavedSsid);
  }
}

static void wifiApply(bool on) {
  wifiLock();
  if (on) {
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.persistent(false);
    wifiEnabled = true;
    wifiFailed = false;
    wifiTimeSynced = false;
    wifiScanNow = true;
    wifiBeginSaved();          // connects automatically to the network saved in SystemConfiguration
    Serial.println("[WIFI] ON");
  } else {
    wifiEnabled = false;       // before tearing down the driver: the Wi-Fi task sees this and abandons what it was doing
    wifiConnReq = false;
    wifiConnecting = false;
    wifiFailed = false;
    wifiTimeSynced = false;
    if (wifiScanStarted) esp_wifi_scan_stop();
    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);
    Serial.println("[WIFI] OFF");
  }
  wifiUnlock();

  if (!on && wifiNetMutex && xSemaphoreTake(wifiNetMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
    wifiNetworks.clear();
    xSemaphoreGive(wifiNetMutex);
  }
}

// Updates the system JSON with the credentials that worked and writes it to the SD.
// Runs in the Lua task context (called by OS_GetWifiStatus).
static void wifiFlushPendingSave() {
  if (!wifiSavePending) return;
  wifiSavePending = false;

  // explicit const char*: ArduinoJson stores the pointer (no copy), so the JSON always
  // reflects the buffer and the document doesn't keep filling up with each new connection
  SystemConfiguration["Wifi"]["ssid"] = (const char*)wifiSavedSsid;
  SystemConfiguration["Wifi"]["password"] = (const char*)wifiSavedPass;
  saveSystemPreferences();
}

static void wifiCollectScanResults(int n) {
  std::vector<std::pair<int, std::string>> found;   // (rssi, ssid)

  for (int i = 0; i < n; i++) {
    String s = WiFi.SSID(i);
    if (s.length() == 0) continue;   // hidden network
    const int rssi = WiFi.RSSI(i);

    bool dup = false;
    for (auto& f : found) {
      if (f.second == s.c_str()) {
        if (rssi > f.first) f.first = rssi;
        dup = true;
        break;
      }
    }
    if (!dup) found.push_back(std::make_pair(rssi, std::string(s.c_str())));
  }

  std::sort(found.begin(), found.end(),
            [](const std::pair<int, std::string>& a, const std::pair<int, std::string>& b) { return a.first > b.first; });
  if (found.size() > WIFI_MAX_NETWORKS) found.resize(WIFI_MAX_NETWORKS);

  if (wifiNetMutex && xSemaphoreTake(wifiNetMutex, portMAX_DELAY) == pdTRUE) {
    wifiNetworks.clear();
    for (auto& f : found) wifiNetworks.push_back(f.second);
    xSemaphoreGive(wifiNetMutex);
  }
  Serial.printf("[WIFI] Scan: %d networks\n", (int)found.size());
}

// Connects (blocks only the Wi-Fi task). On success, stores the credentials and schedules the save;
// the time is then synchronized by the task loop.
static void wifiConnectNow(const char* ssid, const char* pass) {
  Serial.printf("[WIFI] Connecting to '%s'\n", ssid);

  wifiLock();
  if (wifiScanStarted) {
    esp_wifi_scan_stop();
    WiFi.scanDelete();
    wifiScanStarted = false;
    wifiScanning = false;
  }
  if (!wifiEnabled) {
    WiFi.mode(WIFI_STA);
    wifiEnabled = true;
  }
  wifiFailed = false;
  wifiTimeSynced = false;
  WiFi.disconnect();
  WiFi.begin(ssid, pass[0] ? pass : nullptr);
  wifiUnlock();

  const uint32_t t0 = millis();
  bool ok = false;
  while ((millis() - t0) < WIFI_CONNECT_TIMEOUT_MS) {
    if (!wifiEnabled) break;      // desligaram o Wi-Fi
    if (wifiConnReq) break;       // another request came in: abandon this one
    const wl_status_t st = WiFi.status();
    if (st == WL_CONNECTED) { ok = true; break; }
    if ((millis() - t0) > 1500 && (st == WL_CONNECT_FAILED || st == WL_NO_SSID_AVAIL)) break;
    vTaskDelay(pdMS_TO_TICKS(100));
  }

  if (!wifiEnabled || wifiConnReq) return;   // the next request (or the shutdown) takes care of the state

  if (ok) {
    strlcpy(wifiSavedSsid, ssid, sizeof(wifiSavedSsid));
    strlcpy(wifiSavedPass, pass, sizeof(wifiSavedPass));
    wifiSavePending = true;
    Serial.println("[WIFI] Connected");
  } else {
    Serial.println("[WIFI] Connection failed");
    wifiFailedAtMs = millis();
    wifiFailed = true;
    // Goes back to the previously saved network
    wifiLock();
    WiFi.disconnect();
    wifiBeginSaved();
    wifiUnlock();
  }
  wifiConnecting = false;
}

static void wifiTask(void* arg) {
  uint32_t lastScanMs = 0, scanStartMs = 0, nextTimeSyncMs = 0;

  for (;;) {
    // ----- connection request -----
    if (wifiConnReq) {
      char ssid[33], pass[65];
      strlcpy(ssid, wifiReqSsid, sizeof(ssid));
      strlcpy(pass, wifiReqPass, sizeof(pass));
      wifiConnReq = false;
      wifiConnectNow(ssid, pass);
      continue;
    }

    const uint32_t now = millis();

    // ----- scan (only while someone is requesting the list) -----
    const bool wifiLinked = (WiFi.status() == WL_CONNECTED);
    const bool haveSaved = (wifiSavedSsid[0] != '\0');
    // While the saved network is trying to connect, don't scan (the scan would kill the attempt)
    const bool inAttempt = wifiEnabled && haveSaved && !wifiLinked && !wifiConnecting && !wifiScanStarted &&
                           (now - wifiLastBeginMs) < WIFI_AUTOCONNECT_MS;
    // Connected to a network: do NOT scan anymore (the list keeps the last result)
    const bool wantScan = wifiEnabled && !wifiConnecting && !inAttempt && !wifiLinked && (int32_t)(wifiScanKeepUntilMs - now) > 0;

    // ----- stays connected to the saved network: if it dropped / didn't connect, try again -----
    if (wifiEnabled && haveSaved && !wifiLinked && !wifiConnecting && !wifiScanStarted && !inAttempt &&
        (now - wifiLastBeginMs) >= WIFI_RECONNECT_MS) {
      wifiLock();
      WiFi.disconnect(false);
      wifiBeginSaved();
      wifiUnlock();
    }

    if (wifiScanStarted) {
      if (!wifiEnabled) {
        wifiScanStarted = false;
        wifiScanning = false;
      } else {
        const int n = WiFi.scanComplete();
        if (n == WIFI_SCAN_RUNNING) {
          if ((now - scanStartMs) > WIFI_SCAN_TIMEOUT_MS) {
            wifiLock();
            esp_wifi_scan_stop();
            WiFi.scanDelete();
            wifiUnlock();
            wifiScanStarted = false;
            wifiScanning = false;
          }
        } else {
          if (n >= 0) wifiCollectScanResults(n);
          wifiLock();
          WiFi.scanDelete();
          if (!wifiConnecting && WiFi.status() != WL_CONNECTED) wifiBeginSaved();
          wifiUnlock();
          wifiScanStarted = false;
          wifiScanning = false;
        }
      }
    } else if (wantScan && (wifiScanNow || (now - lastScanMs) >= WIFI_SCAN_INTERVAL_MS)) {
      wifiScanNow = false;
      lastScanMs = now;
      wifiLock();
      WiFi.scanDelete();
      if (WiFi.status() != WL_CONNECTED) WiFi.disconnect(false);   // cancels a pending "connecting" that kills the scan
      const int r = WiFi.scanNetworks(true, false);   // asynchronous, no hidden networks
      wifiUnlock();
      Serial.printf("[WIFI] scanNetworks -> %d\n", r);
      if (r == WIFI_SCAN_RUNNING || r >= 0) {
        wifiScanStarted = true;
        wifiScanning = true;
        scanStartMs = now;
      } else {
        lastScanMs = now - WIFI_SCAN_INTERVAL_MS + 1000;   // failed: try again in ~1 s
      }
    }

    // ----- time: syncs whenever it connects -----
    if (wifiEnabled && !wifiConnecting) {
      if (WiFi.status() == WL_CONNECTED) {
        if (!wifiTimeSynced && (int32_t)(now - nextTimeSyncMs) >= 0) {
          configTime(gmtOffset_sec, daylightOffset_sec, ntpServer);
          struct tm ti;
          if (getLocalTime(&ti, 5000)) {
            wifiTimeSynced = true;
            Serial.println("[WIFI] Time synchronized");
          } else {
            nextTimeSyncMs = millis() + WIFI_TIME_RETRY_MS;
            Serial.println("[WIFI] NTP sync failed, retrying later");
          }
        }
      } else {
        wifiTimeSynced = false;
      }
    }

    // ----- OTA: 1 check per connection, only after NTP (TLS needs the time) -----
    if (wifiTimeSynced && WiFi.status() == WL_CONNECTED) otaMaybeCheck();
    else { otaChecked = false; otaFails = 0; }

    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

void wifiManagerBegin() {
  if (!wifiDrvMutex) wifiDrvMutex = xSemaphoreCreateMutex();
  if (!wifiNetMutex) wifiNetMutex = xSemaphoreCreateMutex();

  const char* ssid = SystemConfiguration["Wifi"]["ssid"] | "";
  const char* pass = SystemConfiguration["Wifi"]["password"] | "";
  strlcpy(wifiSavedSsid, ssid, sizeof(wifiSavedSsid));
  strlcpy(wifiSavedPass, pass, sizeof(wifiSavedPass));

  xTaskCreatePinnedToCore(wifiTask, "WIFI_MGR", 8192, NULL, 1, NULL, 0);
  Serial.println("Wifi manager task started");
}

static void bluetoothApply(bool on) {
  // Turning on or off always clears the blacklist (new chance to authorize refused devices)
  bleBlacklistClear();
  if (!on) mouseConnected = false;
  bluetoothEnabled = on;   // the BLE task turns the stack and the search on/off
}

int l_OS_IsWifiEnabled(lua_State* L) {
  lua_pushboolean(L, wifiEnabled);
  return 1;
}

// OS_GetConnectedBluetoothName() -> string | nil
int l_OS_GetConnectedBluetoothName(lua_State* L) {
  if (bluetoothEnabled && mouseConnected) lua_pushstring(L, bleConnectedName);
  else lua_pushnil(L);
  return 1;
}

int l_OS_IsBluetoothEnabled(lua_State* L) {
  lua_pushboolean(L, bluetoothEnabled);
  return 1;
}

// OS_EnableWifi() / OS_DisableWifi()
// Only acts if the state actually changes. Shows no toast: the toast pauses the Lua task
// and would wait for its own checkpoint (it would stall ~400 ms if called from here).
int l_OS_EnableWifi(lua_State* L) {
  if (!wifiEnabled) wifiApply(true);
  return 0;
}

int l_OS_DisableWifi(lua_State* L) {
  if (wifiEnabled) wifiApply(false);
  return 0;
}

// OS_EnableBluetooth() / OS_DisableBluetooth()
// Only acts if the state changes (bluetoothApply also clears the blacklist of refused mice).
int l_OS_EnableBluetooth(lua_State* L) {
  if (!bluetoothEnabled) bluetoothApply(true);
  return 0;
}

int l_OS_DisableBluetooth(lua_State* L) {
  if (bluetoothEnabled) bluetoothApply(false);
  return 0;
}

// OS_GetFoundWifiNetworks() -> { "ssid1", "ssid2", ... }
// List (SSIDs only, no duplicates, strongest signal first) from the last scan.
// As long as it is called every so often, the kernel keeps scanning in the background;
// after ~15 s without calls it stops scanning. Empty if Wi-Fi is off.
int l_OS_GetFoundWifiNetworks(lua_State* L) {
  const uint32_t now = millis();
  if ((int32_t)(wifiScanKeepUntilMs - now) <= 0) wifiScanNow = true;   // nobody was asking: scan now
  wifiScanKeepUntilMs = now + WIFI_SCAN_KEEPALIVE_MS;

  // Copy under the mutex and only then touch the Lua stack (a Lua memory error must not leave the mutex locked)
  std::vector<std::string> copy;
  if (wifiNetMutex && xSemaphoreTake(wifiNetMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
    copy = wifiNetworks;
    xSemaphoreGive(wifiNetMutex);
  }

  // Connected and not scanning: ensure the current network appears in the list
  if (wifiEnabled && !wifiConnecting && WiFi.status() == WL_CONNECTED) {
    std::string cur = WiFi.SSID().c_str();
    bool has = false;
    for (auto& e : copy) if (e == cur) { has = true; break; }
    if (!has && !cur.empty()) copy.insert(copy.begin(), cur);
  }

  lua_createtable(L, (int)copy.size(), 0);
  for (size_t i = 0; i < copy.size(); i++) {
    lua_pushstring(L, copy[i].c_str());
    lua_rawseti(L, -2, (lua_Integer)(i + 1));
  }
  return 1;
}

// OS_ConnectWifi(ssid [, password])
// Turns Wi-Fi on if needed, connects (in background), and on success saves ssid/password to
// SystemConfiguration["Wifi"] (general.json) and syncs the time. Track it with OS_GetWifiStatus().
int l_OS_ConnectWifi(lua_State* L) {
  const char* ssid = luaL_checkstring(L, 1);
  const char* pass = luaL_optstring(L, 2, "");
  if (ssid[0] == '\0') return 0;

  strlcpy(wifiReqSsid, ssid, sizeof(wifiReqSsid));
  strlcpy(wifiReqPass, pass, sizeof(wifiReqPass));
  wifiFailed = false;
  wifiConnecting = true;    // takes effect before the task wakes up, so Lua doesn't read a stale status
  wifiConnReq = true;
  return 0;
}

// OS_GetWifiStatus() -> "off" | "idle" | "connecting" | "connected" | "failed"
// "failed" shows for ~3 s after an OS_ConnectWifi attempt that didn't work.
// This is also where new credentials are written to the SD (must be called from time to time).
int l_OS_GetWifiStatus(lua_State* L) {
  wifiFlushPendingSave();

  const char* s;
  if (!wifiEnabled) s = "off";
  else if (wifiConnecting) s = "connecting";
  else if (wifiFailed && (uint32_t)(millis() - wifiFailedAtMs) < WIFI_FAILED_SHOW_MS) s = "failed";
  else if (WiFi.status() == WL_CONNECTED) s = "connected";
  else s = "idle";

  lua_pushstring(L, s);
  return 1;
}

// OS_GetConnectedWifiSSID() -> string | nil
int l_OS_GetConnectedWifiSSID(lua_State* L) {
  if (wifiEnabled && !wifiConnecting && WiFi.status() == WL_CONNECTED) {
    lua_pushstring(L, WiFi.SSID().c_str());
  } else {
    lua_pushnil(L);
  }
  return 1;
}

// OS_ForgetWifi()
// Disconnects from the current network and forgets the saved credentials (ssid/password in SystemConfiguration["Wifi"]).
// Wi-Fi stays on (without reconnecting automatically) and scanning works again.
int l_OS_ForgetWifi(lua_State* L) {
  wifiConnReq = false;
  wifiConnecting = false;
  wifiFailed = false;
  wifiTimeSynced = false;

  wifiLock();
  if (wifiScanStarted) {
    esp_wifi_scan_stop();
    WiFi.scanDelete();
    wifiScanStarted = false;
    wifiScanning = false;
  }
  WiFi.disconnect(false);
  wifiSavedSsid[0] = '\0';
  wifiSavedPass[0] = '\0';
  wifiUnlock();

  wifiSavePending = true;
  wifiFlushPendingSave();   // writes to the SD now (this function runs in the Lua task)
  wifiScanNow = true;
  Serial.println("[WIFI] Network forgotten");
  return 0;
}

// OS_IsWifiScanning() -> boolean
int l_OS_IsWifiScanning(lua_State* L) {
  lua_pushboolean(L, wifiScanning);
  return 1;
}

// ----- "Connect to mouse?" dialog (Y / N) -----
static volatile int bleAskState = 0;   // 0 = nothing, 1 = question pending, 2 = Y, 3 = N
static char bleAskName[40] = "";
static char bleAskAddr[20] = "";

// Called by the BLE task: blocks until the kernel receives Y or N
bool kernelAskConnectBluetooth(const char* name, const char* addr) {
  strlcpy(bleAskName, (name && name[0]) ? name : "(no name)", sizeof(bleAskName));
  strlcpy(bleAskAddr, addr ? addr : "", sizeof(bleAskAddr));
  bleAskState = 1;
  while (bleAskState == 1) vTaskDelay(pdMS_TO_TICKS(20));
  bool yes = (bleAskState == 2);
  bleAskState = 0;
  return yes;
}

// Reads the physical position of the Y/N keys on page 1 (works on any page/CAPSLOCK)
static bool kbKeyDownLayer0(bool m[][KB_COLS], const char* key) {
  for (int l = 0; l < KB_ROWS; l++) {
    for (int c = 0; c < KB_COLS; c++) {
      if (strcasecmp(kbLayout[0][l][c], key) == 0) return m[l][c];
    }
  }
  return false;
}

static bool kernelWaitSN() {
  bool m[KB_ROWS][KB_COLS];
  bool answer = false;
  bool armed = false;   // only accepts Y/N after seeing both released (avoids answering with an already-pressed key)

  for (;;) {
    keyboardScanInto(m);
    bool s = kbKeyDownLayer0(m, "Y");
    bool n = kbKeyDownLayer0(m, "N");

    if (!s && !n) {
      armed = true;
    } else if (armed) {
      answer = s;   // Y = yes, N = no
      break;
    }
    vTaskDelay(pdMS_TO_TICKS(15));
  }

  // Waits for the key to be released so it doesn't leak to Lua when it resumes
  uint32_t t0 = millis();
  while ((millis() - t0) < 1500) {
    keyboardScanInto(m);
    if (!kbKeyDownLayer0(m, "Y") && !kbKeyDownLayer0(m, "N")) break;
    vTaskDelay(pdMS_TO_TICKS(15));
  }

  return answer;
}

static void drawBluetoothDialog(const char* name, const char* addr) {
  const int W = 380, H = 130;
  const int x = (tft.width() - W) / 2;
  const int y = (tft.height() - H) / 2;
  const int cx = x + W / 2;
  uint16_t bg = tft.color565(20, 20, 20);

  tft.fillRoundRect(x, y, W, H, 8, bg);
  tft.drawRoundRect(x, y, W, H, 8, TFT_WHITE);
  tft.setFont(&fonts::Font2);
  tft.setTextSize(1);
  tft.setTextColor(TFT_WHITE, bg);
  tft.setTextDatum(textdatum_t::top_center);
  tft.drawString("Found Bluetooth Mouse", cx, y + 12);
  tft.drawString("Connect to this device?", cx, y + 32);
  tft.drawString(name, cx, y + 58);
  tft.drawString(addr, cx, y + 76);
  tft.drawString("[Y] Yes        [N] No", cx, y + 102);
}

static void kernelRunBluetoothDialog() {
  char name[40], addr[20];
  strlcpy(name, bleAskName, sizeof(name));
  strlcpy(addr, bleAskAddr, sizeof(addr));

  kernelDisplayBegin();     // pauses Lua, drains the blit and holds the display until the dialog ends
  toastActive = false;
  drawBluetoothDialog(name, addr);

  const bool answer = kernelWaitSN();

  // Restores the whole screen from Lua's last frame
  kernelRepaint(0, 0, tft.width(), tft.height());
  kernelDisplayEnd();
  bleAskState = answer ? 2 : 3;
}

// ----- HOME: back to /sys/src/sys.lua -----
static volatile uint32_t gHomeWatchMs = 0;   // 0 = no pending HOME request; otherwise, when it was (re)armed

static void kernelGoHome() {
#if !HOME_RELOAD_IF_ALREADY_HOME
  if (gCurrentIsHome && !gNextProgramReq) return;   // already in sys.lua
#endif
  Serial.println("[Kernel] HOME -> " HOME_PROGRAM_PATH);
  requestProgramSwitch(HOME_PROGRAM_PATH);
  gHomeWatchMs = millis() | 1;
}

// ----- Kernel task: WifiToggle/BluetoothToggle/HOME keys, toast and dialog -----
static void kernelTask(void* arg) {
  bool m[KB_ROWS][KB_COLS];
  bool wifiHeld = false, btHeld = false, homeHeld = false;
  bool funcHeld = false, capsHeld = false;
  bool wifiUsed = false, btUsed = false;
  uint32_t wifiLastMs = 0, btLastMs = 0;
#if KERNEL_KEY_DEBUG
  bool dbgPrev[KB_ROWS][KB_COLS] = {};
#endif

  for (;;) {
    if (bleAskState == 1) {
      kernelRunBluetoothDialog();
    } else if (otaAskState == 1 && gLastShownIdx >= 0) {
      kernelRunOtaDialog();
    } else if (otaClosedCheckReq && gCurrentIsHome && gLastShownIdx >= 0 && !gOtaActive) {
      kernelOtaClosedCheck();
    } else if (otaKernelCheckReq) {
      // OTA check with Lua running, on kernelTask's stack (HOME/toggles don't respond while it lasts: ~1-3 s)
      otaKernelCheckReq = false;
      if (!gOtaActive) otaCheckRun(); else otaBusy = false;
    }

    if (toastActive && (int32_t)(millis() - toastUntilMs) >= 0) {
      kernelHideToast();
    }

    keyboardScanInto(m);

    // FUNCTION: toggles page 1 <-> 2 | CAPSLOCK (page 2 only): toggles uppercase.
    // One action per press (edge detection), regardless of whether the Lua app is reading the keyboard.
    bool funcDown = false;
    for (int c = 0; c < KB_COLS; c++) {
      if (keyboardIsFunctionCell(kbLayer, 2, c) && m[2][c]) funcDown = true;
    }
    if (funcDown && !funcHeld) kbLayer = (kbLayer + 1) % 2;
    funcHeld = funcDown;

    bool capsDown = (kbLayer == 1) && m[1][0];
    if (capsDown && !capsHeld) kbCapsLock = !kbCapsLock;
    capsHeld = capsDown;

    const uint8_t layer = keyboardEffectiveLayer();
    bool wifiDown = false, btDown = false, homeDown = false;

    for (int l = 0; l < KB_ROWS; l++) {
      for (int c = 0; c < KB_COLS; c++) {
        if (!m[l][c]) continue;
        const char* name = kbLayout[layer][l][c];
#if KERNEL_KEY_DEBUG
        // Prints each new key the kernel sees (shows which layer it thinks it is on)
        if (!dbgPrev[l][c]) {
          Serial.printf("[KERNEL KEY] cell(%d,%d) layer=%d kbLayer=%d caps=%d name='%s'\n",
                        l, c, layer, (int)kbLayer, (int)kbCapsLock, name);
        }
#endif
        if (strcmp(name, KEY_WIFI_TOGGLE) == 0) wifiDown = true;
        else if (strcmp(name, KEY_BLUETOOTH_TOGGLE) == 0) btDown = true;
        else if (strcmp(name, KEY_HOME) == 0) homeDown = true;
      }
    }

#if KERNEL_KEY_DEBUG
    memcpy(dbgPrev, m, sizeof(dbgPrev));
#endif
    uint32_t now = millis();

    // Each key: 1 action per press and a 2 s timer between uses
    if (wifiDown && !wifiHeld && (!wifiUsed || (now - wifiLastMs) >= TOGGLE_KEY_COOLDOWN_MS)) {
      wifiUsed = true;
      wifiLastMs = now;
      bool on = !wifiEnabled;
      wifiApply(on);
      kernelShowToast(on ? "Wi-Fi activated" : "Wi-Fi deactivated");
    }
    wifiHeld = wifiDown;

    if (btDown && !btHeld && (!btUsed || (now - btLastMs) >= TOGGLE_KEY_COOLDOWN_MS)) {
      btUsed = true;
      btLastMs = now;
      bool on = !bluetoothEnabled;
      bluetoothApply(on);
      kernelShowToast(on ? "Bluetooth activated" : "Bluetooth deactivated");
    }
    btHeld = btDown;

    // HOME: one action per press (edge). No 2 s timer: going back home must always respond.
    if (homeDown && !homeHeld) kernelGoHome();
    homeHeld = homeDown;

#if HOME_FORCE_RESTART_MS > 0
    // Last resort: if the program didn't unwind (Lua loop calling no API), restart. Boot brings up sys.lua.
    if (gHomeWatchMs) {
      if (!gNextProgramReq) {
        gHomeWatchMs = 0;                               // the Lua task has already picked up the request
      } else if (!luaTaskAlive || luaPauseReq) {
        gHomeWatchMs = millis() | 1;                    // VM idle or paused by the kernel: not a hang yet
      } else if ((uint32_t)(millis() - gHomeWatchMs) >= HOME_FORCE_RESTART_MS) {
        Serial.println("[Kernel] HOME: program didn't answer. Restarting kernel.");
        Serial.flush();
        esp_restart();
      }
    }
#endif

    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

void kernelServicesBegin() {
  xTaskCreatePinnedToCore(kernelTask, "KERNEL", KERNEL_TASK_STACK, NULL, 2, NULL, 0);
  Serial.println("Kernel services task started");
}

int l_OS_Sleep(lua_State* L){
  kernelLuaCheckpoint();
  lua_Integer ms = luaL_checkinteger(L, 1);
  if (ms < 0) ms = 0;
  // Sleeps in 10 ms slices: HOME / OS_StartProgram don't wait for a long sleep to end
  const uint32_t t0 = millis();
  while (!gNextProgramReq) {
    const uint32_t el = millis() - t0;
    if (el >= (uint32_t)ms) break;
    const uint32_t left = (uint32_t)ms - el;
    delay(left < 10 ? left : 10);
  }
  kernelLuaCheckpoint();
  luaSwitchCheck(L);
  return 0;
}

int l_OS_Restart(lua_State* L){
  esp_restart();
  return 0;
}

// ===== OS_StartProgram(path) =====
// Closes the current Lua program (the whole VM is destroyed and the kernel state it left behind is cleared, see
// programUnloadKernelState) and opens the program at `path` in a new VM.
// If the file doesn't exist, returns nil, "message" and the current program keeps running.
// On success it does NOT return: the current program's execution is aborted and the Lua task switches programs.
int l_OS_StartProgram(lua_State* L){
  Serial.println("[Kernel] Starting Another Program");
  const char* path = luaL_checkstring(L, 1);
  size_t len = strlen(path);
  if (len == 0 || len >= LUA_PROGRAM_PATH_MAX) {
    lua_pushnil(L);
    lua_pushstring(L, "invalid path");
    return 2;
  }

  // ensures the leading slash (SD.open requires an absolute path)
  char full[LUA_PROGRAM_PATH_MAX];
  if (path[0] == '/') snprintf(full, sizeof(full), "%s", path);
  else snprintf(full, sizeof(full), "/%s", path);

  kernelLuaCheckpoint();
  if (!SD.exists(full)) {
    lua_pushnil(L);
    lua_pushfstring(L, "file not found: %s", full);
    return 2;
  }

  Serial.printf("[Lua] OS_StartProgram -> %s\n", full);
  requestProgramSwitch(full);
  return luaAbortForSwitch(L);   // unwinds the current program
}

int l_OS_GetKernelVersion(lua_State* L){
  lua_pushstring(L, KERNEL_VERSION);
  return 1;
}

int l_OS_SetBiosConfigIntegerKey(lua_State* L){
    const char* key = luaL_checkstring(L, 1);
    int val = luaL_checkinteger(L, 2);

    BiosConfiguration[key] = val;

    return 0;
}

int l_OS_SetBiosConfigStringKey(lua_State* L){
    const char* key = luaL_checkstring(L, 1);
    const char* val = luaL_checkstring(L, 2);

    BiosConfiguration[key] = val;

    return 0;
}

int l_OS_SetSystemConfigIntegerKey(lua_State* L){
    const char* key = luaL_checkstring(L, 1);
    int val = luaL_checkinteger(L, 2);

    SystemConfiguration[key] = val;

    return 0;
}

int l_OS_SetSystemConfigStringKey(lua_State* L){
    const char* key = luaL_checkstring(L, 1);
    const char* val = luaL_checkstring(L, 2);

    SystemConfiguration[key] = val;

    return 0;
}

int l_OS_SetUserConfigIntegerKey(lua_State* L){
    const char* key = luaL_checkstring(L, 1);
    int val = luaL_checkinteger(L, 2);

    UserConfiguration[key] = val;

    return 0;
}

int l_OS_SetUserConfigStringKey(lua_State* L){
    const char* key = luaL_checkstring(L, 1);
    const char* val = luaL_checkstring(L, 2);

    UserConfiguration[key] = val;

    return 0;
}

int l_OS_SaveBiosConfig(lua_State* L){
  saveBiosPreferences();
  return 0;
}

int l_OS_SaveSystemConfig(lua_State* L){
  saveSystemPreferences();
  return 0;
}

int l_OS_SaveUserConfig(lua_State* L){
  saveUserPreferences();
  return 0;
}

int l_time_toString(lua_State* L) {
    LuaTime* t = (LuaTime*)luaL_checkudata(L, 1, "LuaTime");
    const char* format = luaL_optstring(L, 2, "%d/%m/%Y %H:%M:%S");

    struct tm* tm_info = localtime(&t->timestamp);

    char buffer[64];
    strftime(buffer, sizeof(buffer), format, tm_info);

    lua_pushstring(L, buffer);
    return 1;
}

int l_getTime(lua_State* L) {

    LuaTime* t = (LuaTime*)lua_newuserdata(L, sizeof(LuaTime));
    t->timestamp = time(nullptr);

    luaL_getmetatable(L, "LuaTime");
    lua_setmetatable(L, -2);

    return 1;
}

void registerTime(lua_State* L) {

    luaL_newmetatable(L, "LuaTime");

    lua_pushvalue(L, -1);
    lua_setfield(L, -2, "__index");

    lua_pushcfunction(L, l_time_toString);
    lua_setfield(L, -2, "toString");

    lua_pop(L, 1);
}

struct Font {

#pragma pack(push, 1)
    struct Glyph {
        uint32_t code;
        uint16_t atlas_x;
        uint16_t atlas_y;
        uint16_t w;
        uint16_t h;
        int16_t  xOff;
        int16_t  yOff;
        uint16_t advance;
    };
#pragma pack(pop)

    uint8_t* data = nullptr;
    size_t size = 0;

    uint16_t fontSize = 0;
    uint16_t ascent = 0;
    uint16_t glyphCount = 0;
    uint16_t atlasW = 0;
    uint16_t atlasH = 0;

    Glyph* glyphs = nullptr;
    Glyph* lut[256] = {};          // code (0..255) -> glyph, built on load (avoids a linear search per character)
    uint8_t* bitmap = nullptr;

    Font(const char* path){
        load(path);
    }

    bool load(const char* path){

        File f = SD.open(path, FILE_READ);
        if(!f){
            Serial.println("0x010 - Font open error");
            return false;
        }

        size = f.size();

        data = (uint8_t*)heap_caps_malloc(
            size,
            MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT
        );

        if(!data){
            Serial.println("0x011 - Font alloc error");
            f.close();
            return false;
        }

        f.read(data, size);
        f.close();

        uint8_t* ptr = data;

        if(memcmp(ptr, "FNT1", 4) != 0){
            Serial.println("0x012 - Invalid font format");
            return false;
        }

        ptr += 4;

        fontSize   = *(uint16_t*)ptr; ptr += 2;
        ascent     = *(uint16_t*)ptr; ptr += 2;
        glyphCount = *(uint16_t*)ptr; ptr += 2;
        atlasW     = *(uint16_t*)ptr; ptr += 2;
        atlasH     = *(uint16_t*)ptr; ptr += 2;

        glyphs = (Glyph*)ptr;
        ptr += sizeof(Glyph) * glyphCount;

        uint32_t bitmapSize = *(uint32_t*)ptr;
        ptr += 4;

        bitmap = ptr;

        for (int i = 0; i < 256; i++) lut[i] = nullptr;
        for (int i = 0; i < glyphCount; i++) {
            const uint32_t cd = glyphs[i].code;
            if (cd < 256 && !lut[cd]) lut[cd] = &glyphs[i];
        }

        //Serial.printf("Font loaded: %d glyphs | sizeof(Glyph)=%d\n",
        //              glyphCount, sizeof(Glyph));

        return true;
    }

    Glyph* findGlyph(uint32_t code){
        if(code < 256) return lut[code];
        for(int i = 0; i < glyphCount; i++){
            if(glyphs[i].code == code)
                return &glyphs[i];
        }
        return nullptr;
    }

    // Writes directly into the sprite buffer (16 bpp, swapped bytes = panel format), clipping manually, instead of one
    // drawPixel() per pixel; the per-pixel float division became a per-column table (1 division per glyph column/row).
    // The dirty rect is reported once at the end, with the union of the glyph cells.
    void drawString(LGFX_Sprite &spr,
                    const char* text,
                    int x,
                    int y,
                    int pts,
                    int r,
                    int g,
                    int b){

        uint32_t hh = hmix(0x464E5401u, (uint32_t)(uintptr_t)this);
        hh = hmix(hh, (uint32_t)(uintptr_t)data); hh = hmix(hh, fontSize); hh = hmix(hh, glyphCount);
        hh = hmixStr(hh, text);
        hh = hmix(hh, (uint32_t)x); hh = hmix(hh, (uint32_t)y); hh = hmix(hh, (uint32_t)pts);
        hh = hmix(hh, ((uint32_t)(r & 255) << 16) | ((uint32_t)(g & 255) << 8) | (uint32_t)(b & 255));

        if(!data || fontSize == 0 || pts <= 0) { cmdRecord(hh, 0, 0, 0, 0); return; }

        uint16_t* const dst = (uint16_t*)spr.getBuffer();
        if(!dst) { cmdRecord(hh, 0, 0, 0, 0); return; }
        flushClear();
        const int sw = spr.width(), sh = spr.height();
        const uint16_t raw = __builtin_bswap16((uint16_t)tft.color565(r, g, b));
        const float scale = (float)pts / (float)fontSize;

        enum { GLYPH_COL_MAX = 256 };
        uint16_t colMap[GLYPH_COL_MAX];

        int cursorX = x;
        int dx1 = 0x7FFFFFFF, dy1 = 0x7FFFFFFF, dx2 = -1, dy2 = -1;

        while(*text){

            const uint8_t c = *text++;
            const Glyph* gptr = findGlyph(c);

            if(!gptr){
                cursorX += pts / 2;
                continue;
            }

            const int drawX = cursorX + (int)(gptr->xOff * scale);
            const int drawY = y + (int)((ascent + gptr->yOff) * scale);

            int scaledW = (int)(gptr->w * scale);
            const int scaledH = (int)(gptr->h * scale);
            if(scaledW > GLYPH_COL_MAX) scaledW = GLYPH_COL_MAX;

            // clip against the sprite
            const int sx0 = drawX < 0 ? -drawX : 0;
            const int sx1 = (drawX + scaledW > sw) ? (sw - drawX) : scaledW;
            const int sy0 = drawY < 0 ? -drawY : 0;
            const int sy1 = (drawY + scaledH > sh) ? (sh - drawY) : scaledH;

            if(sx1 > sx0 && sy1 > sy0){
                for(int sx = sx0; sx < sx1; ++sx)
                    colMap[sx] = (uint16_t)(gptr->atlas_x + (sx * (int)fontSize) / pts);

                for(int sy = sy0; sy < sy1; ++sy){
                    const uint8_t* arow = bitmap + (size_t)(gptr->atlas_y + (sy * (int)fontSize) / pts) * atlasW;
                    uint16_t* drow = dst + (size_t)(drawY + sy) * sw + drawX;
                    for(int sx = sx0; sx < sx1; ++sx){
                        if(arow[colMap[sx]] > 128) drow[sx] = raw;
                    }
                }

                if(drawX + sx0 < dx1) dx1 = drawX + sx0;
                if(drawX + sx1 - 1 > dx2) dx2 = drawX + sx1 - 1;
                if(drawY + sy0 < dy1) dy1 = drawY + sy0;
                if(drawY + sy1 - 1 > dy2) dy2 = drawY + sy1 - 1;
            }

            cursorX += (int)(gptr->advance * scale);
        }

        if(dx2 >= dx1 && dy2 >= dy1){
            cmdRecord(hh, dx1, dy1, dx2 - dx1 + 1, dy2 - dy1 + 1);
        } else {
            cmdRecord(hh, 0, 0, 0, 0);
        }
    }

    // Width (px) that drawString() will take with this text and size
    int measure(const char* text, int pts){
        if(!data || fontSize == 0) return 0;

        float scale = (float)pts / (float)fontSize;
        int w = 0;

        while(*text){
            uint8_t c = *text++;
            Glyph* gptr = findGlyph(c);

            if(!gptr){
                w += pts / 2;
                continue;
            }

            w += (int)(gptr->advance * scale);
        }
        return w;
    }

    void freeMemory(){
        if(data){
            heap_caps_free(data);
            data = nullptr;
            size = 0;
        }
    }

    ~Font(){
        freeMemory();
    }
};

int l_font_constructor(lua_State* L){

    const char* path = luaL_checkstring(L, 2);

    Font* font = (Font*)lua_newuserdata(L, sizeof(Font));
    new (font) Font(path);

    if(!font->data){
        return luaL_error(L, "Font load failed");
    }

    luaL_getmetatable(L, "Font");
    lua_setmetatable(L, -2);

    return 1;
}

int l_font_draw(lua_State* L){

    Font* font = (Font*)luaL_checkudata(L, 1, "Font");

    const char* text = luaL_checkstring(L, 2);
    int x = luaL_checkinteger(L, 3);
    int y = luaL_checkinteger(L, 4);
    int pts = luaL_checkinteger(L, 5);
    int r = luaL_checkinteger(L, 6);
    int g = luaL_checkinteger(L, 7);
    int b = luaL_checkinteger(L, 8);

    font->drawString(frame, text, x, y, pts, r, g, b);

    return 0;
}

// font:getTextWidth(text, pts) -> integer
int l_font_measure(lua_State* L){

    Font* font = (Font*)luaL_checkudata(L, 1, "Font");
    const char* text = luaL_checkstring(L, 2);
    int pts = (int)luaL_checknumber(L, 3);

    lua_pushinteger(L, font->measure(text, pts));
    return 1;
}

int l_font_gc(lua_State* L){

    Font* font = (Font*)luaL_checkudata(L, 1, "Font");
    font->freeMemory();

    return 0;
}

void registerFont(lua_State* L){
    // metatable of the instances
    luaL_newmetatable(L, "Font");               // [mt]

    lua_pushcfunction(L, l_font_gc);
    lua_setfield(L, -2, "__gc");                // mt.__gc

    lua_newtable(L);                            // [mt, idx]
    lua_pushcfunction(L, l_font_draw);
    lua_setfield(L, -2, "drawString");
    lua_pushcfunction(L, l_font_measure);
    lua_setfield(L, -2, "getTextWidth");
    lua_setfield(L, -2, "__index");             // mt.__index = idx   -> [mt]
    lua_pop(L, 1);                              // []

    // global Font table with __call
    lua_newtable(L);                            // [Font]
    lua_newtable(L);                            // [Font, meta]
    lua_pushcfunction(L, l_font_constructor);
    lua_setfield(L, -2, "__call");              // meta.__call = ctor
    lua_setmetatable(L, -2);                    // setmetatable(Font, meta) -> [Font]
    lua_setglobal(L, "Font");                   // []
}

// ===== R3D ENGINE + LUA BINDINGS (inlined) =====
// =============================================================================
// R3D Engine - extracted from 3d_models.ino, adapted for RazorOS firmware
// Do NOT define LGFX/tft here: uses the global `tft` from firmware.ino
// =============================================================================
#ifndef R3D_ENGINE_INCLUDED
#define R3D_ENGINE_INCLUDED

#include <stdarg.h>
#include <stdio.h>
#include <math.h>
#include <cstdint>
#include <esp_heap_caps.h>
#include <esp_timer.h>

#pragma GCC optimize ("O3")

// ---- engine config & types (from 3d_models) ----
#ifndef HOT_IRAM
#define HOT_IRAM 1
#endif
#if HOT_IRAM
#define HOT IRAM_ATTR
#else
#define HOT
#endif
// tiny helpers: forcing inline guarantees they NEVER become a call to a copy in flash
#define FORCE_INLINE static inline __attribute__((always_inline))

// ============================ CONFIG ============================
#define RENDER_DIV    2     // internal resolution = screen / RENDER_DIV (the blit assumes 2 => 240x160)
#define CHUNK_HR      4     // internal rows per DMA block (4 => 8 screen rows = 480*8 px, fits in the 15 KB DMA blocks)
#define INTERNAL_RESERVE (40 * 1024) // internal RAM that is never consumed by the buffers
#define R3D_INTERNAL_RESERVE (48 * 1024) // internal RAM that ALWAYS remains after allocating 3D z/colors (Wi-Fi/BLE need it when turning on)
#define R3D_Z_RESERVE (16 * 1024)        // smaller reserve just for the z-buffer: it has absolute priority on internal RAM
#define R3D_COLORA_RESERVE (10 * 1024)   // color A (main 3D buffer): priority right after the z-buffer
#define R3D_FREE_ON_EXIT 1  // 1 = on leaving the 3D program, tears down the 3D tasks and returns z/colors (~225 KB) to the heap
#define FORCE_PSRAM   0     // 0 = "hot" buffers (z, colors) try internal RAM and fall back to PSRAM on their own
                            // 1 = everything in PSRAM (old behavior, much slower)
#define SPAN_N        64    // longer spans reduce setup/reciprocals; UV with a slightly coarser approximation
#define SPAN_FAR      128    // long spans on slightly slanted surfaces
static_assert(SPAN_N >= 1 && SPAN_N <= SPAN_FAR, "SPAN_N must be between 1 and SPAN_FAR");
#ifndef RENDER_DUALCORE
#define RENDER_DUALCORE 0   // strictly sequential 3D raster: no worker/atomic band scheduler
#endif                      // the worker runs on core 0 with priority 1 (below blit/kernel): only uses the slack they leave
#ifndef RENDER_BANDS
#define RENDER_BANDS  1     // single-core: one band, without duplicating prepare/projection
#endif
                            // (each band reprojects meshlets; fewer bands reduce duplicated work, more bands improve balancing)

// ---- NEW: optimizations (all can be disabled to compare FPS) ----
#ifndef AFFINE_TOL
#define AFFINE_TOL    1.0f  // a triangle with nearly constant 1/w uses AFFINE texturing (zero divisions per span).
#endif
                            // max texture error ≈ AFFINE_TOL/4 texel. 0 disables it (back to 100% perspective)
#ifndef ML_MAXV
#define ML_MAXV       64    // vertices per meshlet (local indices fit in 1 byte => ≤ 255)
#endif
#ifndef ML_MAXT
#define ML_MAXT       126   // triangles per meshlet
#endif
#ifndef ML_SORT
#define ML_SORT       1     // sorts meshlets front->back each frame (early-z). 0 = file order
#endif
#ifndef BLIT_SLEEP
#define BLIT_SLEEP    1     // 1 = the blit SLEEPS while DMA runs (frees core 0 for the raster worker)
#endif
#ifndef SPI_WRITE_HZ
#define SPI_WRITE_HZ  80000000
#endif
#ifndef FAST_RCP
#define FAST_RCP      1     // 1 = reciprocal by Newton instead of division (the ESP32-S3 has no hardware float division)
#endif
// ---- Nintendo 64 style texture filter (3-point bilinear) ----
#ifndef TEX_TILED
#define TEX_TILED     0     // 0 = row-major: simple indexing and better locality for horizontally sweeping UVs; 1 = tiled 4x4 A/B
#endif                      // touches ~1 line per 4 pixels instead of ~1 per pixel (row-by-row reading is only good if u advances along the row). 0 = linear (A/B)
#ifndef TEX_FILTER
#define TEX_FILTER    1     // 1 = filters MAGNIFIED textures (the Ocarina of Time "soft blur"). 0 = point sampling (original, bit-exact)
#endif
#ifndef TEXFILTER_MAXSTEP
#define TEXFILTER_MAXSTEP 1.0f  // only filters where the texture advances <= this many texels per pixel (1.0 = magnified / 1:1). Smaller = cheaper
#endif
#ifndef TEXFILTER_MIN_RUN
#define TEXFILTER_MIN_RUN 0     // OPTIONAL (approximation): spans with fewer pixels than this use point sampling (skips building the cell, which
#endif                          // costs ~4 pixels of work). 0 = off = identical image. E.g. 2 or 3 speeds up models with many small triangles
#if TEXFILTER_MIN_RUN > 0
#define FILT_RUN_OK(n) ((n) >= TEXFILTER_MIN_RUN)
#else
#define FILT_RUN_OK(n) true
#endif
#ifndef TEX_BYTESWAPPED
#define TEX_BYTESWAPPED 1   // textures in byte-swapped RGB565 (panel format, like the color buffer). Weird colors => 0
#endif
// ---- PRE-COMPUTED filter (no real-time filtering) ----
// On model load: reads the original texture -> generates a version (1<<TEX_BAKE_SHIFT)x larger on each axis with the N64
// 3-point bilinear already applied -> DELETES the original -> the model then uses ONLY the filtered one (in PSRAM). The raster only point-samples it
// (1 read per pixel, zero filter multiplications). TEX_FILTER = 0 disables the bake (original textures, point sampling).
// Textures used by any color-keyed meshlet are NOT filtered (it would blend the black color key into the edges): they stay original.
#ifndef TEX_BAKE_SHIFT
#define TEX_BAKE_SHIFT 1    // factor = 1<<SHIFT per axis (2 => 4x4 sub-samples per texel, takes 16x the texture). 1 = 2x2 (4x), 2 = 4x4 (16x), 3 = 8x8 (64x), max 4
#endif
#ifndef TEX_BAKE_MAX_DIM
#define TEX_BAKE_MAX_DIM 256   // max side (texels) of the pre-filtered texture: a large texture is barely magnified, so it uses a smaller factor (less PSRAM, fewer cache misses)
#endif
#ifndef TEX_BAKE_MAX_BYTES
#define TEX_BAKE_MAX_BYTES (512 * 1024)   // cap per pre-filtered texture: if exceeded, tries a smaller factor (SHIFT-1 ... 1)
#endif
#ifndef TEX_BAKE_PSRAM_RESERVE
#define TEX_BAKE_PSRAM_RESERVE (1024 * 1024)   // PSRAM that ALWAYS remains after generating the filtered textures (Lua/buffers use the rest)
#endif
static_assert(TEX_BAKE_SHIFT >= 1 && TEX_BAKE_SHIFT <= 4, "TEX_BAKE_SHIFT must be between 1 and 4");
#define TEX_BAKE_ON TEX_FILTER
static int32_t gFiltLim = (int32_t)(TEXFILTER_MAXSTEP * 65536.0f);   // NO EFFECT since the bake (the filter is no longer computed in real time); kept so Render3D_SetFilter doesn't break scripts
#define FILT_LIM gFiltLim
#ifndef R3D_FPS_OVERLAY
#define R3D_FPS_OVERLAY 0   // 1 = draws "FPS:xx.x" in the corner of the 3D frame (in the blit task)
#endif
#ifndef COLORB_INTERNAL
#define COLORB_INTERNAL 1   // 1 = 2nd color buffer in internal RAM (default). 0 = PSRAM: frees ~75 KB of internal RAM for promoteTextures()
#endif                      // (color writes are sequential = the PSRAM cache forgives; texture is random access = it doesn't). Test both!
#ifndef MODEL_DEFAULT_CULL
#define MODEL_DEFAULT_CULL CULL_POS_AREA  // default face culling for models (CULL_NONE = double-sided). If the model shows up "inside out": setCull("neg")
#endif
#ifndef MODEL_SINGLE_SIDED_DEFAULT
#define MODEL_SINGLE_SIDED_DEFAULT 1      // 1 = ignores the "double-sided" flag (RZM_DOUBLE) of the file's meshlets. model:setDoubleSided(true) honors it again
#endif
#ifndef MODEL_FORCE_PSRAM
#define MODEL_FORCE_PSRAM 1  // 1 = ALL model data (vertices, skin vertices, textures, bones, keyframes, pose/anim, per-frame arrays)
#endif                       // stays only in PSRAM: no allocFast(hot) and no promoteFrameData/promoteTextures moving it to internal RAM. 0 = old behavior
#ifndef PROMOTE_TEXTURES
#define PROMOTE_TEXTURES (!MODEL_FORCE_PSRAM)  // promotes the most used textures to internal RAM, respecting PROMOTE_RESERVE
#endif
#ifndef PROMOTE_RESERVE
#define PROMOTE_RESERVE (32 * 1024)   // internal RAM that ALWAYS remains after promoting textures/per-frame arrays
#endif
// ---- 3D engine optimizations: culling and occlusion (all can be toggled at runtime: Render3D_SetOpt("hiz", false)) ----
#ifndef OPT_MODEL_CULL
#define OPT_MODEL_CULL 1    // discards the WHOLE MODEL if its AABB is outside the frustum (skips the loop over all meshlets)
#endif
#ifndef OPT_CONE
#define OPT_CONE       1    // BLOCK backface culling: normal cone per meshlet (only static models with culling on)
#endif
#ifndef OPT_HIZ
#define OPT_HIZ        0    // per-band Hi-Z: z-buffer minimum per 8x8 tile, rebuilt mid-frame
#endif
#ifndef OPT_HIZ_TRI
#define OPT_HIZ_TRI    0    // Hi-Z disabled: build cost higher than the benefit in this scene
#endif
#ifndef OPT_HIZ_SPAN
#define OPT_HIZ_SPAN   0    // Hi-Z disabled: sequential raster without per-tile tests
#endif
#ifndef OPT_FAR_CULL
#define OPT_FAR_CULL   0    // far plane (camera.farZ) per meshlet. OFF by default: a large sky disappears if it goes past far
#endif
#ifndef OPT_SMALL_CULL
#define OPT_SMALL_CULL 0    // discards meshlets whose projected box has < SMALL_CULL_PX pixels (changes the look: may "flicker")
#endif
#ifndef SMALL_CULL_PX
#define SMALL_CULL_PX  1.0f
#endif
#ifndef HIZ_REFRESH
#define HIZ_REFRESH    16   // rebuilds the Hi-Z every N drawn meshlets (and at the start of each model)
#endif
#define HIZ_SHIFT      3    // 8x8 pixel tile
#ifndef HIZ_RUN_MIN
#define HIZ_RUN_MIN    24   // spans with more than HIZ_RUN_MIN+1 pixels also skip occluded tiles in the middle (only with hizSpan)
#endif
#ifndef HIZ_REFRESH_MAX
#define HIZ_REFRESH_MAX 96  // cap of the adaptive Hi-Z rebuild interval (a scene without occlusion doesn't pay for the scan)
#endif
#define HIZ_MARGIN     3    // slack (in 16-bit z units) for rcpf/interpolation rounding error: only occludes when certain
// 3D PROFILER: 0 = off (default: zero cost, nothing is compiled/printed). 1 = prints on Serial once per second.
// THIS is the only definition with a default value (there used to be another, later, with default 0: the first, =1, won and the profiler never turned off).
#ifndef R3D_PROFILE
#define R3D_PROFILE 0   // diagnostics: now measures clear and draw separately; turn off for production FPS
#endif
static_assert(ML_MAXV >= 3 && ML_MAXV <= 255, "ML_MAXV: local indices are uint8_t");
static_assert(ML_MAXT >= 1 && ML_MAXT <= 255, "ML_MAXT must fit in uint8_t");

// ---- skinning / animation (.rzobj v4) ----
#ifndef MAX_BONES
#define MAX_BONES     48    // bones per model (must match MAX_BONES in glb_to_rzobj.py)
#endif
#ifndef MAX_CLIPS
#define MAX_CLIPS     32    // animation clips per model
#endif

// ---- orbit camera
#define ORBIT_SPEED   1.0f    // rad/s  (1.0 => full turn in ~6.28 s, at any FPS)
#define ORBIT_RADIUS  3.0f
#define DT_MAX        0.100f  // s: clamps dt so a hiccup (loading, 1st frame) doesn't "teleport" the camera
#define DT_MIN        0.0001f

// ---- SD card ----
#ifndef SD_CS
#define SD_CS 4
#endif
#ifndef SD_SCK
#define SD_SCK 14
#endif
#ifndef SD_MOSI
#define SD_MOSI 13
#endif
#ifndef SD_MISO
#define SD_MISO 12
#endif
#ifndef SD_FREQ
#define SD_FREQ 25000000
#endif
#ifndef TFT_CS_PIN
#define TFT_CS_PIN 10
#endif

#define FILE_GANON    "/ganondorf.rzobj"
#define FILE_LINK     "/link_anim.rzobj"
#define FILE_SKY      "/field.rzobj"

// Types BEFORE any function: Arduino inserts prototypes before the file's 1st function.
// Vec3, Mat4, Model forward: already defined at top of firmware (Arduino prototypes)

enum { CULL_NONE = 0, CULL_POS_AREA = 1, CULL_NEG_AREA = -1 };

struct SV { float x, y, iw, u, v; };   // iw = 1/w (inverted view depth); iw < 0 => behind near

struct R3DOpt { bool modelCull, cone, hiz, hizTri, hizSpan, farCull, smallCull; };
static R3DOpt gOpt = { OPT_MODEL_CULL != 0, OPT_CONE != 0, OPT_HIZ != 0, OPT_HIZ_TRI != 0, OPT_HIZ_SPAN != 0,
                       OPT_FAR_CULL != 0, OPT_SMALL_CULL != 0 };
// counters (only with R3D_PROFILE 1). [0] Lua task core, [1] worker, [2] prepare() (serial)
struct R3DStats { uint32_t ml, frustum, cone, model, hizMl, hizTri, hizBuild, drawn, small; };
static R3DStats gStat[3];
#if R3D_PROFILE
#define R3D_STAT(p, f) ((p)->f++)
#else
#define R3D_STAT(p, f) ((void)0)
#endif

struct Target {
  int W, H;
  int y0, y1;          // row band [y0,y1) that THIS caller may write
  HiZ* hz;             // this band's Hi-Z (nullptr = off)
  R3DStats* st;        // contadores deste contexto
  uint16_t *color;     // RGB565, bytes already swapped (panel format)
  uint16_t *depth;     // 16 bits of scaled 1/w; 0 = infinity
  SV *sv;              // projected vertices of the current meshlet (ML_MAXV entries, internal RAM)
  uint8_t *oc;         // frustum outcode of each vertex (bit0 L, 1 R, 2 B, 3 T, 4 near)
  float nearW;
  float depthScale;    // 60000 * near  (max 1/w = 1/near)
};

struct __attribute__((packed)) RzHeader {
  char     magic[4];
  uint16_t version;
  uint16_t flags;
  uint32_t vertCount;
  uint32_t indexCount;
  uint16_t meshCount;
  uint16_t texCount;
  uint8_t  reserved[12];
};
struct __attribute__((packed)) RzMesh {
  uint32_t indexStart;
  uint32_t indexCount;
  int16_t  texIndex;
  uint16_t flags;
  char     name[20];
};
struct __attribute__((packed)) RzTexEntry {
  uint16_t w, h;
  uint8_t  wrap;
  uint8_t  reserved[3];
};
#define RZ_UV     1
#define RZ_IDX32  4
#define RZM_DOUBLE 1
#define RZM_KEY    2
#define RZ_SKIN    8

// Skin block structures (v4). Natural layout (not packed): sizes match the file and float access is aligned.
struct RzSkinHdr   { uint16_t boneCount, clipCount; uint32_t reserved; float root[12]; };                      // 56 B
struct SkBone      { int16_t parent; uint16_t pad; float t[3]; float q[4]; float s[3]; float inv[12]; };        // 92 B
struct RzClipEntry { char name[20]; uint16_t nFrames; uint16_t flags; float duration; };                       // 28 B
struct AKey        { float t[3]; int16_t q[4]; float s[3]; };                                                  // 32 B
static_assert(sizeof(RzSkinHdr) == 56 && sizeof(SkBone) == 92 && sizeof(RzClipEntry) == 28 && sizeof(AKey) == 32,
              "skin block layout differs from .rzobj v4");
struct AnimClip    { char name[20]; uint16_t nFrames; uint16_t flags; float duration; AKey* keys; };

// Meshlet = up to ML_MAXV vertices / ML_MAXT contiguous triangles of ONE sub-mesh, with its own AABB.
// Vertices (pos+uv) live in a contiguous pool and triangles use 1-byte LOCAL indices:
// fine culling by frustum and by row band, and sequential PSRAM reads.
struct Vtx { float x, y, z, u, v; };
struct Meshlet {
  float    c[3], h[3];     // AABB center and half-extent (model space)
  uint32_t vOff;           // 1st vertex in vpool
  uint32_t tOff;           // 1st triangle in tpool (3 bytes per triangle)
  uint8_t  nv, nt;
  int16_t  tex;
  uint16_t flags;
  int8_t   ca[3];          // normal cone axis (x127), model space
  uint8_t  cc;             // cone cutoff x255 (slack already included). 255 = no usable cone (normals too spread out)
};
struct TexData { uint16_t* data; int w, h; bool repeat; uint8_t bs; };   // data = FINAL texture: bs > 0 => already filtered, (w<<bs) x (h<<bs) texels (the original was deleted); bs = 0 => original. w,h = ORIGINAL dimensions (UV)

// @@SKIN_STRUCTS_BEGIN
// ---- lazy skinning: STATIC per-meshlet data (shared between instances) ----
// "Rigid" meshlet = all vertices bound to ONE bone with weight 255 (or all static, bone = 255): its pose is a single
// matrix => exact AABB by transforming the bind box, weightless skinning and backface cone (in bone space).
// "Mixed" meshlet: one bind box PER influencing BONE (SkBox). Since each skinned vertex is a convex combination
// (weights sum to 255) of P_k * p, it lies within the union of boxes P_k * box_k => conservative AABB WITHOUT touching vertices.
static_assert(MAX_BONES <= 63, "per-meshlet bone mask is uint64_t (slot MAX_BONES = static)");
struct SkMl  { float bc[3], bh[3]; uint16_t nb; uint8_t rigid, bone; uint32_t boxOff; };   // 32 B  (bc/bh = AABB in bind pose)
struct SkBox { float c[3], h[3]; uint8_t bone; uint8_t pad[3]; };                          // 28 B  (bone 255 = static vertices)
static_assert(sizeof(SkMl) == 32 && sizeof(SkBox) == 28, "SkMl/SkBox layout");

// box (c,h) transformed by the 3x4 affine matrix P: exact center and half-extent |A|*h (AABB of the rotated box)
FORCE_INLINE void skXformBox(const float* P, const float* c, const float* h, float* oc, float* oh) {
  oc[0] = P[0]*c[0] + P[1]*c[1] + P[2]*c[2]  + P[3];
  oc[1] = P[4]*c[0] + P[5]*c[1] + P[6]*c[2]  + P[7];
  oc[2] = P[8]*c[0] + P[9]*c[1] + P[10]*c[2] + P[11];
  oh[0] = fabsf(P[0])*h[0] + fabsf(P[1])*h[1] + fabsf(P[2])*h[2];
  oh[1] = fabsf(P[4])*h[0] + fabsf(P[5])*h[1] + fabsf(P[6])*h[2];
  oh[2] = fabsf(P[8])*h[0] + fabsf(P[9])*h[1] + fabsf(P[10])*h[2];
}

// Normalizes the 4 weights of ONE vertex (sk[0..3] bones, sk[4..7] weights): bones outside the skeleton -> 0, zero weights packed
// toward the start, sum EXACTLY 255 (the AABB's conservativeness depends on it). All weights zero => static.
static void normalizeSkinWeights(uint8_t* sk, int boneCnt) {
  int bi[4], w[4], m = 0, sum = 0;
  for (int k = 0; k < 4; ++k) if (sk[4 + k]) { bi[m] = (sk[k] >= boneCnt) ? 0 : sk[k]; w[m] = sk[4 + k]; sum += w[m]; ++m; }
  if (m == 0) { memset(sk, 0, 8); return; }
  if (sum != 255) {
    int acc = 0, big = 0;
    for (int k = 0; k < m; ++k) { w[k] = (w[k] * 255 + sum / 2) / sum; acc += w[k]; if (w[k] > w[big]) big = k; }
    w[big] += 255 - acc;
    int n2 = 0;
    for (int k = 0; k < m; ++k) if (w[k] > 0) { bi[n2] = bi[k]; w[n2] = w[k]; ++n2; }
    m = n2;
  }
  for (int k = 0; k < 4; ++k) { sk[k] = (uint8_t)(k < m ? bi[k] : 0); sk[4 + k] = (uint8_t)(k < m ? w[k] : 0); }
}

// Block backface: true if ALL faces of the meshlet face away from the camera. (c,h) and (ex,ey,ez) in the SAME space as the
// cone (ca/cc were measured in bind pose); sg = ±1/127 according to projection handedness (see Model::prepare).
FORCE_INLINE bool coneBackfacing(const int8_t* ca, unsigned cc, const float* c, const float* h, float ex, float ey, float ez, float sg) {
  const float vx = c[0] - ex, vy = c[1] - ey, vz = c[2] - ez;
  const float D = (vx*(float)ca[0] + vy*(float)ca[1] + vz*(float)ca[2]) * sg - (h[0] + h[1] + h[2]) * 1.01f;
  if (D <= 0.0f) return false;
  const float cut = (float)cc * (1.0f / 255.0f);
  return D * D > cut * cut * (vx*vx + vy*vy + vz*vz);
}

// Rigid meshlet on bone b: projecting the meshlet with matrix P=pose[b] is equivalent to the bind pose with the camera at P^-1*eye
// and orientation multiplied by sign(det A) (e3' = e3 * det A). Computes (local eye, local sg) for ALL bones; sg = 0 => singular
// bone (no cone). out[b] = { ex, ey, ez, sg }.
static void skBoneEyes(const float* pose, int boneCnt, const float* eye, float coneSgn, float (*out)[4]) {
  for (int b = 0; b < boneCnt; ++b) {
    const float* P = pose + 12 * b;
    const float a00 = P[0], a01 = P[1], a02 = P[2], a10 = P[4], a11 = P[5], a12 = P[6], a20 = P[8], a21 = P[9], a22 = P[10];
    const float c00 = a11*a22 - a12*a21, c01 = a12*a20 - a10*a22, c02 = a10*a21 - a11*a20;
    const float det = a00*c00 + a01*c01 + a02*c02;
    if (fabsf(det) < 1e-12f) { out[b][0] = out[b][1] = out[b][2] = out[b][3] = 0.0f; continue; }
    const float c10 = a02*a21 - a01*a22, c11 = a00*a22 - a02*a20, c12 = a01*a20 - a00*a21;
    const float c20 = a01*a12 - a02*a11, c21 = a02*a10 - a00*a12, c22 = a00*a11 - a01*a10;
    const float id = 1.0f / det;
    const float dx = eye[0] - P[3], dy = eye[1] - P[7], dz = eye[2] - P[11];
    out[b][0] = (c00*dx + c10*dy + c20*dz) * id;      // A^-1 = adj/det: row i = column i of the cofactors
    out[b][1] = (c01*dx + c11*dy + c21*dz) * id;
    out[b][2] = (c02*dx + c12*dy + c22*dz) * id;
    out[b][3] = (det > 0.0f) ? coneSgn : -coneSgn;
  }
}
// @@SKIN_STRUCTS_END

// meshlet builder context (type declared here: Arduino generates prototypes before the 1st function)
struct MeshletBuild {
  const float* pos; const float* uv; const uint32_t* idx; uint32_t V;
  uint16_t* map;                      // global id -> local index (0xFFFF = not in the current meshlet)
  Meshlet* ml; Vtx* vp; uint8_t* tp;  // nullptr in the counting pass
  const uint8_t* sk; uint8_t* sp;     // per-vertex weights (8 B: 4 bones + 4 weights) input / output (sp only in the 2nd pass)
  uint32_t nMl, nV, nT;               // emitted totals
  uint32_t used[ML_MAXV];             // global ids of the meshlet being built
  uint8_t  ltri[ML_MAXT * 3];         // local triangles of the meshlet being built
  uint32_t nu, nt;
  int tex; uint16_t flags;
};


// Use firmware global: extern LGFX tft; (already defined in firmware.ino)
extern LGFX tft;

static char   gErr[768];
static size_t gErrLen = 0;
static void errf(const char* fmt, ...) {
  char tmp[160];
  va_list ap; va_start(ap, fmt);
  vsnprintf(tmp, sizeof(tmp), fmt, ap);
  va_end(ap);
  Serial.printf("[ERROR] %s\n", tmp);
  size_t n = strlen(tmp);
  if (gErrLen + n + 2 < sizeof(gErr)) {
    memcpy(gErr + gErrLen, tmp, n);
    gErrLen += n;
    gErr[gErrLen++] = '\n';
    gErr[gErrLen] = 0;
  }
}

// Allocator. hot=true  -> buffers accessed pixel by pixel (z, color): tries internal RAM first.
//           hot=false -> SD data (vertices, textures): always PSRAM, to avoid spending internal RAM.
static void* allocFast(size_t bytes, const char* name, bool hot) {
  void* p = nullptr;
  const char* where = "internal RAM";
#if !FORCE_PSRAM
  if (!MODEL_FORCE_PSRAM && hot && heap_caps_get_free_size(MALLOC_CAP_INTERNAL) > bytes + INTERNAL_RESERVE)
    p = heap_caps_malloc(bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
#endif
  if (!p) { p = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT); where = "PSRAM"; }
  Serial.printf("  %-14s %7u B -> %s\n", name, (unsigned)bytes, p ? where : "FAILED!");
  if (!p) errf("out of memory: %s (%u B)", name, (unsigned)bytes);
  return p;
}

// temporary buffer (only during load): frees itself on any function exit
struct Scoped {
  void* p = nullptr;
  ~Scoped() { release(); }
  void release() { if (p) { heap_caps_free(p); p = nullptr; } }
};

static bool readAll(File &f, void* dst, size_t n) {
  uint8_t* p = (uint8_t*)dst;
  while (n) {
    size_t chunk = n > 16384 ? 16384 : n;
    int r = f.read(p, chunk);
    if (r <= 0) return false;
    p += r; n -= (size_t)r;
  }
  return true;
}

// ---------------- 3D math ----------------

inline Mat4 matIdentity(){ Mat4 I={}; for(int i=0;i<4;i++) for(int j=0;j<4;j++) I.m[i][j]=(i==j)?1.0f:0.0f; return I; }
inline Mat4 matTranslation(float tx,float ty,float tz){ Mat4 M=matIdentity(); M.m[0][3]=tx; M.m[1][3]=ty; M.m[2][3]=tz; return M; }
inline Mat4 matScale(float sx,float sy,float sz){ Mat4 M={}; M.m[0][0]=sx; M.m[1][1]=sy; M.m[2][2]=sz; M.m[3][3]=1.0f; return M; }
inline Mat4 matRotX(float a){ Mat4 M=matIdentity(); float c=cosf(a), s=sinf(a); M.m[1][1]=c; M.m[1][2]=-s; M.m[2][1]=s; M.m[2][2]=c; return M; }
inline Mat4 matRotY(float a){ Mat4 M=matIdentity(); float c=cosf(a), s=sinf(a); M.m[0][0]=c; M.m[0][2]=s; M.m[2][0]=-s; M.m[2][2]=c; return M; }
inline Mat4 matRotZ(float a){ Mat4 M=matIdentity(); float c=cosf(a), s=sinf(a); M.m[0][0]=c; M.m[0][1]=-s; M.m[1][0]=s; M.m[1][1]=c; return M; }
inline Mat4 matMul(const Mat4 &A,const Mat4 &B){ Mat4 R={}; for(int i=0;i<4;i++) for(int j=0;j<4;j++){ float s=0; for(int k=0;k<4;k++) s+=A.m[i][k]*B.m[k][j]; R.m[i][j]=s; } return R; }

// ---- skinning helpers (3x4 affine matrices, row-major, implicit last row 0 0 0 1) ----
static float gBoneEye[MAX_BONES][4];  // prepare() scratch: camera in each bone's space (serial, 1 model at a time)
static float gWorld[MAX_BONES][12];   // pose computation scratch: only the loop() flow uses it (updateAnim runs outside the frame)

// O = A * B (O must not alias A or B)
FORCE_INLINE void mul34(const float* A, const float* B, float* O) {
  for (int r = 0; r < 3; ++r) {
    const float a0 = A[4*r], a1 = A[4*r+1], a2 = A[4*r+2], a3 = A[4*r+3];
    O[4*r  ] = a0*B[0] + a1*B[4] + a2*B[8];
    O[4*r+1] = a0*B[1] + a1*B[5] + a2*B[9];
    O[4*r+2] = a0*B[2] + a1*B[6] + a2*B[10];
    O[4*r+3] = a0*B[3] + a1*B[7] + a2*B[11] + a3;
  }
}
// 1/sqrt(x) without sqrtf or division (the S3 does both in software): bit-trick guess + 1 Newton, relative error ~5e-6
// (more than enough to normalize quaternions). Only for finite x > 0.
FORCE_INLINE float rsqrtf1(float x) {
#if FAST_RCP
  union { float f; uint32_t i; } u; u.f = x; u.i = 0x5F375A86u - (u.i >> 1);
  const float y = u.f;
  return y * (1.5f - 0.5f * x * y * y);
#else
  return 1.0f / sqrtf(x);
#endif
}
FORCE_INLINE void qnorm4(float* q) {
  const float l = q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3];
  if (l < 1e-12f) { q[0] = q[1] = q[2] = 0.0f; q[3] = 1.0f; return; }
  const float k = rsqrtf1(l);
  q[0] *= k; q[1] *= k; q[2] *= k; q[3] *= k;
}

Mat4 lookAt(const Vec3 &eye,const Vec3 &center,const Vec3 &up){
  Vec3 f={center.x-eye.x, center.y-eye.y, center.z-eye.z};
  float fl=sqrtf(f.x*f.x+f.y*f.y+f.z*f.z); if(fl==0) fl=1; f.x/=fl; f.y/=fl; f.z/=fl;
  Vec3 upn=up; float ul=sqrtf(upn.x*upn.x+upn.y*upn.y+upn.z*upn.z); if(ul==0) ul=1; upn.x/=ul; upn.y/=ul; upn.z/=ul;
  Vec3 s={ f.y*upn.z - f.z*upn.y, f.z*upn.x - f.x*upn.z, f.x*upn.y - f.y*upn.x };
  float sl = sqrtf(s.x*s.x+s.y*s.y+s.z*s.z); if(sl==0) sl=1; s.x/=sl; s.y/=sl; s.z/=sl;
  Vec3 u={ s.y*f.z - s.z*f.y, s.z*f.x - s.x*f.z, s.x*f.y - s.y*f.x };
  Mat4 M = matIdentity();
  M.m[0][0]=s.x; M.m[0][1]=s.y; M.m[0][2]=s.z; M.m[0][3]=-(s.x*eye.x + s.y*eye.y + s.z*eye.z);
  M.m[1][0]=u.x; M.m[1][1]=u.y; M.m[1][2]=u.z; M.m[1][3]=-(u.x*eye.x + u.y*eye.y + u.z*eye.z);
  M.m[2][0]=-f.x; M.m[2][1]=-f.y; M.m[2][2]=-f.z; M.m[2][3]=(f.x*eye.x + f.y*eye.y + f.z*eye.z);
  M.m[3][0]=0; M.m[3][1]=0; M.m[3][2]=0; M.m[3][3]=1;
  return M;
}

Mat4 perspective(float fovY,float aspect,float zn,float zf){
  float f = 1.0f / tanf(fovY * 0.5f);
  Mat4 P={};
  P.m[0][0] = f / aspect;
  P.m[1][1] = f;
  P.m[2][2] = (zf + zn) / (zn - zf);
  P.m[2][3] = (2.0f * zf * zn) / (zn - zf);
  P.m[3][2] = -1.0f;
  return P;
}

// ==== RASTER BEGIN ==========================================================
//  - z-buffer stores 1/w (larger = closer), cleared with 0.
//  - perspective-correct texturing every SPAN_N pixels (chained segments: 1 exact point per segment).
//  - NEW: triangles with nearly constant 1/w use AFFINE u,v interpolation (no division per span).
//  - REPEAT wrap (power of 2, index by shift) or CLAMP; color key 0x0000.
//  - triangles crossing near are clipped.
//  - all drawing respects the row band [T.y0, T.y1), allowing 2 cores on the same frame.

#define ZFRAC 12

static float INV_N[SPAN_FAR + 1];   // 1/n; filled in setup() by initInvTable()
static void initInvTable() {
  INV_N[0] = 0.0f;
  for (int i = 1; i <= SPAN_FAR; ++i) INV_N[i] = 1.0f / (float)i;
}

FORCE_INLINE int ceilToInt(float f) { int i = (int)f; return (f > (float)i) ? i + 1 : i; }
// floor without calling libm (valid for |f| < 2^30; here the values are texture coordinates)
FORCE_INLINE float floorFast(float f) { const int i = (int)f; return (float)(i - (f < (float)i)); }
// 1/x without division: initial guess by bit trick + 2 (rcpf) or 3 (rcpf3) Newton iterations.
// max relative error: 6.6e-6 (2 it) / 1.5e-7 (3 it). Only for finite x != 0 (all uses below guarantee this).
FORCE_INLINE float rcpf(float x) {
#if FAST_RCP
  union { float f; uint32_t i; } u; u.f = x; u.i = 0x7EF311C7u - u.i;
  float y = u.f;
  y = y * (2.0f - x * y);
  y = y * (2.0f - x * y);
  return y;
#else
  return 1.0f / x;
#endif
}
FORCE_INLINE float rcpf3(float x) {
#if FAST_RCP
  union { float f; uint32_t i; } u; u.f = x; u.i = 0x7EF311C7u - u.i;
  float y = u.f;
  y = y * (2.0f - x * y);
  y = y * (2.0f - x * y);
  y = y * (2.0f - x * y);
  return y;
#else
  return 1.0f / x;
#endif
}
// EXACT 1/n for power-of-2 n (builds the exponent directly)
FORCE_INLINE float pow2Inv(int n) { union { uint32_t i; float f; } u; u.i = (uint32_t)(127 - __builtin_ctz((unsigned)n)) << 23; return u.f; }
FORCE_INLINE float min3f(float a, float b, float c) { float m = a < b ? a : b; return m < c ? m : c; }
FORCE_INLINE float max3f(float a, float b, float c) { float m = a > b ? a : b; return m > c ? m : c; }

// ---- texture layout ----
// A texel's index = texRow(y) + texCol(x) (separable). TEX_TILED: 4x4 blocks (tile = 16 texels * 2 B = 32 B), tiles in row order,
// width in tiles = tpr = (tw+3)>>2 (the excess width/height is filled with 0 on load and never read: clamp/wrap use the real tw/th).
#if TEX_TILED
FORCE_INLINE int texRowOff(int y, int tw, int tws, int tpr, bool rep) { (void)tw; (void)tws; (void)rep; return (((y >> 2) * tpr) << 4) + ((y & 3) << 2); }
FORCE_INLINE int texColOff(int x) { return ((x >> 2) << 4) + (x & 3); }
#else
FORCE_INLINE int texRowOff(int y, int tw, int tws, int tpr, bool rep) { (void)tpr; return rep ? (y << tws) : y * tw; }
FORCE_INLINE int texColOff(int x) { return x; }
#endif
// bytes the texture occupies in memory (including block padding)
static inline size_t texBytes(int w, int h) {
#if TEX_TILED
  return (size_t)((w + 3) >> 2) * (size_t)((h + 3) >> 2) * 32;
#else
  return (size_t)w * (size_t)h * 2;
#endif
}
// Column/row offsets of an integer coordinate (mask wrap for REPEAT, clamp otherwise)
template<bool REP> FORCE_INLINE int texColAt(int x, int twm) {
  if (REP) return texColOff(x & twm);
  return texColOff(x < 0 ? 0 : (x > twm ? twm : x));
}
template<bool REP> FORCE_INLINE int texRowAt(int y, int thm, int tw, int tws, int tpr) {
  if (REP) return texRowOff(y & thm, tw, tws, tpr, true);
  return texRowOff(y < 0 ? 0 : (y > thm ? thm : y), tw, tws, tpr, false);
}

template<bool REP>
FORCE_INLINE uint16_t texel(const uint16_t* __restrict tex, int tx, int ty, int tw, int tws, int tpr, int twm, int thm) {
  return tex[texRowAt<REP>(ty, thm, tw, tws, tpr) + texColAt<REP>(tx, twm)];
}

// ---- N64 3-point bilinear ----
// Instead of 4 texels, uses the 3 of the cell TRIANGLE where the sample falls (top-left if fu+fv<1, otherwise bottom-right):
//   fu+fv <  1:  t00 + fu*(t10-t00) + fv*(t01-t00)      weights (1-fu-fv, fu, fv)
//   fu+fv >= 1:  t11 + (1-fu)*(t01-t11) + (1-fv)*(t10-t11)  weights (fu+fv-1, 1-fu, 1-fv)
// This is what gives Ocarina its "blurry with diagonals" look. The sample is at the texel CENTER (u-0.5), as on the N64.
// 5-bit weights (sum to 32) and all 3 channels blended at once: each channel becomes a field in 32 bits with headroom for the product.
//
// Field layout (chosen so there is NO need to undo the panel byte swap, neither per texel nor per pixel):
//   R in 0..4 (product by weight occupies 0..9) | G in 10..15 (10..20) | B in 21..25 (21..30)  -> no product spills into its neighbor.
// The panel texel (swapped bytes) has G split into 0..2 and 13..15; both pieces land in 10..12 and 13..15 of the field with 2 shifts.
// Result is BIT-EXACT with the previous version (same weights, same per-channel truncation), just with far fewer instructions.
#define FX_MASK 0x03E0FC1Fu
FORCE_INLINE uint32_t ex565(uint32_t s) {
#if TEX_BYTESWAPPED
  return ((s >> 3) | (s << 13)) & FX_MASK;                 // panel texel (swapped bytes) -> fields
#else
  return ((s >> 11) | (s << 5) | (s << 21)) & FX_MASK;     // native RGB565 -> fields
#endif
}
// weighted sum (weights sum to 32) -> texel in panel format. Each channel's result is in the HIGH 5/6 bits of the product
// (bits 5..9 / 15..20 / 26..30): one shift + one mask per half already puts them in their final place, without building native RGB565 first.
FORCE_INLINE uint16_t fxPack(uint32_t sum) {
#if TEX_BYTESWAPPED
  return (uint16_t)(((sum >> 2) & 0xE0F8u) | ((sum >> 18) & 0x1F07u));
#else
  return (uint16_t)((sum >> 26) | ((sum >> 10) & 0x07E0u) | ((sum << 6) & 0xF800u));
#endif
}
// ---- cell cache version (used by the span loops) ----
// With a MAGNIFIED texture (<= 1 texel per pixel) several consecutive pixels fall in the same 2x2 cell (x0,y0). We keep the 4 texels
// already expanded (ex565) and only reload when the cell changes: the result is IDENTICAL to the uncached filter, but saves PSRAM/internal
// reads + per-pixel expansions on most pixels. u,v arrive ALREADY with the half-texel offset (-0x8000)
// applied once at the start of the segment (integer arithmetic: u += du is linear, so adding before or after gives the same value).
// The cell depends only on the RAW (x0,y0) (wrap/clamp are applied on read), so the same TexCell can carry across the segments of a
// span (see fillSpan): if the next segment's start point falls in the same or a neighboring cell, nothing is reloaded.
// (struct TexCell is defined at the top of the file, with the R3D types: Arduino generates prototypes before it)

// full load of cell (x0,y0)
template<bool REP>
FORCE_INLINE void cellLoad(const uint16_t* __restrict tex, int x0, int y0, int tw, int tws, int tpr, int twm, int thm, TexCell& c) {
  c.cx0 = texColAt<REP>(x0, twm);               c.cx1 = texColAt<REP>(x0 + 1, twm);
  c.r0  = texRowAt<REP>(y0, thm, tw, tws, tpr); c.r1  = texRowAt<REP>(y0 + 1, thm, tw, tws, tpr);
  c.e00 = ex565(tex[c.r0 + c.cx0]); c.e10 = ex565(tex[c.r0 + c.cx1]);
  c.e01 = ex565(tex[c.r1 + c.cx0]); c.e11 = ex565(tex[c.r1 + c.cx1]);
  c.x0 = x0; c.y0 = y0;
}

// Moves the cell to (x0,y0). A magnified texture advances <= 1 texel/pixel: each axis changes by at most 1 per pixel. Each axis is handled
// SEPARATELY (the diagonal, common with rotated UVs, becomes "one step in x + one step in y" instead of a full reload): the new
// cell reuses the already expanded texels and only computes/reads/expands what is new. (initial cell = sentinel 0x7FFFFFFF, and jumps
// larger than 1, e.g. Render3D_SetFilter with maxStep > 1, fall into a full reload)
template<bool REP>
FORCE_INLINE void cellMove(const uint16_t* __restrict tex, int x0, int y0, int tw, int tws, int tpr, int twm, int thm, TexCell& c) {
  const uint32_t dx = (uint32_t)x0 - (uint32_t)c.x0, dy = (uint32_t)y0 - (uint32_t)c.y0;
  if (dx != 0u) {
    if (dx == 1u) {
      c.cx0 = c.cx1; c.cx1 = texColAt<REP>(x0 + 1, twm);
      c.e00 = c.e10; c.e01 = c.e11;
      c.e10 = ex565(tex[c.r0 + c.cx1]); c.e11 = ex565(tex[c.r1 + c.cx1]);
    } else if (dx == 0xFFFFFFFFu) {
      c.cx1 = c.cx0; c.cx0 = texColAt<REP>(x0, twm);
      c.e10 = c.e00; c.e11 = c.e01;
      c.e00 = ex565(tex[c.r0 + c.cx0]); c.e01 = ex565(tex[c.r1 + c.cx0]);
    } else { cellLoad<REP>(tex, x0, y0, tw, tws, tpr, twm, thm, c); return; }
  }
  if (dy != 0u) {
    if (dy == 1u) {
      c.r0 = c.r1; c.r1 = texRowAt<REP>(y0 + 1, thm, tw, tws, tpr);
      c.e00 = c.e01; c.e10 = c.e11;
      c.e01 = ex565(tex[c.r1 + c.cx0]); c.e11 = ex565(tex[c.r1 + c.cx1]);
    } else if (dy == 0xFFFFFFFFu) {
      c.r1 = c.r0; c.r0 = texRowAt<REP>(y0, thm, tw, tws, tpr);
      c.e01 = c.e00; c.e11 = c.e10;
      c.e00 = ex565(tex[c.r0 + c.cx0]); c.e10 = ex565(tex[c.r0 + c.cx1]);
    } else { cellLoad<REP>(tex, x0, y0, tw, tws, tpr, twm, thm, c); return; }
  }
  c.x0 = x0; c.y0 = y0;
}

template<bool REP>
FORCE_INLINE uint16_t texel3c(const uint16_t* __restrict tex, int32_t u, int32_t v, int tw, int tws, int tpr, int twm, int thm, TexCell& c) {
  const int x0 = u >> 16, y0 = v >> 16;
  if (x0 != c.x0 || y0 != c.y0) cellMove<REP>(tex, x0, y0, tw, tws, tpr, twm, thm, c);
  const uint32_t fu = ((uint32_t)u >> 11) & 31u, fv = ((uint32_t)v >> 11) & 31u;
  const uint32_t s = fu + fv;
  uint32_t sum;
  if (s < 32u) sum = c.e00 * (32u - s)  + c.e10 * fu          + c.e01 * fv;           // top-left triangle
  else         sum = c.e11 * (s - 32u)  + c.e01 * (32u - fu)  + c.e10 * (32u - fv);   // bottom-right triangle
  return fxPack(sum);
}

#if TEX_BAKE_ON
// ---- filter BAKE ----
// Generates the pre-filtered texture: (tw<<bs) x (th<<bs) texels, each = result of the 3-point bilinear (texel3c, the SAME code as the
// real-time filter) sampled at the sub-cell CENTER. Baked texel X covers u in [X/K, (X+1)/K) (K = 1<<bs), center u_c = (X + 0.5)/K, and the filter
// uses u_c - 0.5 (texel center, as on the N64) = N/(2K) with N = 2X+1-K. In 16.16 fixed point: u = N * 2^(15-bs) (exact for bs <= 4), so
// x0 = N >> (bs+1) and fu (5 bits) come straight out of texel3c. Wrap (REPEAT) / clamp follow the texture mode, so the edges come out right.
// At run time it is enough to POINT sample at (u >> (16-bs), v >> (16-bs)): see fillSpan.
template<bool REP>
static uint16_t* bakeTex(const uint16_t* tex, int tw, int th, int bs) {
  const int ftw = tw << bs, fth = th << bs;
  const size_t bytes = texBytes(ftw, fth);
  uint16_t* out = (uint16_t*)heap_caps_aligned_alloc(32, bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!out) return nullptr;
  memset(out, 0, bytes);                                   // 4x4 block padding (never read)
  const int twm = tw - 1, thm = th - 1;
  const int tws = REP ? __builtin_ctz((unsigned)tw) : 0, tpr = (tw + 3) >> 2;
  const int ftws = REP ? tws + bs : 0, ftpr = (ftw + 3) >> 2;
  const int K = 1 << bs, unit = 1 << (15 - bs);
  TexCell cell; cell.x0 = cell.y0 = 0x7FFFFFFF;
  for (int Y = 0; Y < fth; ++Y) {
    const int32_t v = (int32_t)(2 * Y + 1 - K) * unit;
    const int ro = texRowOff(Y, ftw, ftws, ftpr, REP);
    for (int X = 0; X < ftw; ++X) {
      const int32_t u = (int32_t)(2 * X + 1 - K) * unit;
      out[ro + texColOff(X)] = texel3c<REP>(tex, u, v, tw, tws, tpr, twm, thm, cell);   // the 2x2 cell is reused between neighboring sub-texels
    }
  }
  return out;
}
static uint16_t* bakeFilteredTexture(const uint16_t* tex, int tw, int th, bool rep, int bs) {
  return rep ? bakeTex<true>(tex, tw, th, bs) : bakeTex<false>(tex, tw, th, bs);
}
#endif

#ifndef BAKED_SAMPLE_CACHE
#define BAKED_SAMPLE_CACHE 0  // fast path: direct index, no per-pixel cache branches
#endif

// ---- reading the pre-filtered texture: a segment of n pixels (u,v linear in 16.16 ORIGINAL TEXELS, du/dv per pixel) ----
// Per pixel: 1 z test + 1 index + 1 read. What was removed from the hot loop:
//  - REPEAT (pot): mask wrap and 4x4 block index with only shifts/ANDs (no multiplication: width in blocks = power of 2);
//  - clamp: the segment ends are tested ONCE; u,v are linear, so if both ends fit in the texture all pixels fit
//    and the loop runs WITHOUT clamp (only segments crossing the edge pay the 4 comparisons per pixel).
template<bool REP>
FORCE_INLINE int bkIndex(int x, int y, int bkws, int bkpr, int bkw) {
#if TEX_TILED
  (void)bkw;
  if (REP) return ((y & ~3) << bkws) + ((y & 3) << 2) + ((x & ~3) << 2) + (x & 3);          // x,y already masked; (y>>2)*tpr*16 == (y&~3)<<ws
  return (((y >> 2) * bkpr) << 4) + ((y & 3) << 2) + ((x >> 2) << 4) + (x & 3);
#else
  (void)bkpr;
  if (REP) return (y << bkws) + x;
  return y * bkw + x;
#endif
}
// Caches the 4x4 tile base: UV changes texel on almost every pixel, but walks through few
// contiguous tiles. The cache avoids recomputing the tile multiplication/offset on each texel.
template<bool REP>
FORCE_INLINE int bkIndexCached(int x, int y, int bkws, int bkpr, int bkw, int& cacheTileX, int& cacheTileY, int& cacheBase) {
#if TEX_TILED
  const int tx = x >> 2, ty = y >> 2;
  if (tx != cacheTileX || ty != cacheTileY) {
    cacheBase = ((ty * bkpr + tx) << 4);
    cacheTileX = tx; cacheTileY = ty;
  }
  return cacheBase + ((y & 3) << 2) + (x & 3);
#else
  (void)cacheTileX; (void)cacheTileY; (void)cacheBase;
  return bkIndex<REP>(x, y, bkws, bkpr, bkw);
#endif
}
template<bool REP>
FORCE_INLINE void bakedRun(uint16_t* __restrict crow, uint16_t* __restrict zrow, int x, int n, int32_t& z, const int32_t dz,
                           int32_t u, int32_t v, const int32_t du, const int32_t dv,
                           const uint16_t* __restrict ftex, int tw, int th, int tws, int fbs)
{
  const int bkw = tw << fbs, bkh = th << fbs;
  const int bkwm = bkw - 1, bkhm = bkh - 1;
  const int bkws = REP ? tws + fbs : 0;
  const int bkpr = (bkw + 3) >> 2;
  const int sh = 16 - fbs;

  // Z is stored quantized to 16 bits. Comparing the quantized incoming depth
  // is exactly equivalent to comparing z against (zbuf << ZFRAC), for positive z.
  // This avoids a 32-bit shift of the stored depth on every pixel.
  if (REP) {
#define R3D_REPEAT_PIXEL() do { \
      const uint16_t zi = (uint16_t)(z >> ZFRAC); \
      if (zi >= zrow[x]) { \
        const int tx = (u >> sh) & bkwm; \
        const int ty = (v >> sh) & bkhm; \
        crow[x] = ftex[bkIndex<true>(tx, ty, bkws, bkpr, bkw)]; \
        zrow[x] = zi; \
      } \
      ++x; z += dz; u += du; v += dv; \
    } while (0)
    int i = 0;
    for (; i + 7 < n; i += 8) {
      R3D_REPEAT_PIXEL(); R3D_REPEAT_PIXEL(); R3D_REPEAT_PIXEL(); R3D_REPEAT_PIXEL();
      R3D_REPEAT_PIXEL(); R3D_REPEAT_PIXEL(); R3D_REPEAT_PIXEL(); R3D_REPEAT_PIXEL();
    }
    for (; i < n; ++i) R3D_REPEAT_PIXEL();
#undef R3D_REPEAT_PIXEL
    return;
  }

  // Clamp path: prove the whole span is inside the texture once. The UVs are
  // monotonic in each axis across a span, so endpoint bounds are sufficient.
  const int xa = u >> sh;
  const int xb = (int)(((int64_t)u + (int64_t)du * (n - 1)) >> sh);
  const int ya = v >> sh;
  const int yb = (int)(((int64_t)v + (int64_t)dv * (n - 1)) >> sh);
  const int xlo = xa < xb ? xa : xb, xhi = xa < xb ? xb : xa;
  const int ylo = ya < yb ? ya : yb, yhi = ya < yb ? yb : ya;

  if (xlo >= 0 && xhi <= bkwm && ylo >= 0 && yhi <= bkhm) {
#define R3D_CLAMP_IN_PIXEL() do { \
      const uint16_t zi = (uint16_t)(z >> ZFRAC); \
      if (zi >= zrow[x]) { \
        crow[x] = ftex[bkIndex<false>(u >> sh, v >> sh, bkws, bkpr, bkw)]; \
        zrow[x] = zi; \
      } \
      ++x; z += dz; u += du; v += dv; \
    } while (0)
    int i = 0;
    for (; i + 7 < n; i += 8) {
      R3D_CLAMP_IN_PIXEL(); R3D_CLAMP_IN_PIXEL(); R3D_CLAMP_IN_PIXEL(); R3D_CLAMP_IN_PIXEL();
      R3D_CLAMP_IN_PIXEL(); R3D_CLAMP_IN_PIXEL(); R3D_CLAMP_IN_PIXEL(); R3D_CLAMP_IN_PIXEL();
    }
    for (; i < n; ++i) R3D_CLAMP_IN_PIXEL();
#undef R3D_CLAMP_IN_PIXEL
    return;
  }

#define R3D_CLAMP_EDGE_PIXEL() do { \
    const uint16_t zi = (uint16_t)(z >> ZFRAC); \
    if (zi >= zrow[x]) { \
      int tx = u >> sh, ty = v >> sh; \
      tx = tx < 0 ? 0 : (tx > bkwm ? bkwm : tx); \
      ty = ty < 0 ? 0 : (ty > bkhm ? bkhm : ty); \
      crow[x] = ftex[bkIndex<false>(tx, ty, bkws, bkpr, bkw)]; \
      zrow[x] = zi; \
    } \
    ++x; z += dz; u += du; v += dv; \
  } while (0)
  for (int i = 0; i < n; ++i) R3D_CLAMP_EDGE_PIXEL();
#undef R3D_CLAMP_EDGE_PIXEL
}

// AFF: uw/vw/duw/dvw already come in TEXELS (u,v linear on screen); otherwise they are u/w, v/w (perspective).
template<bool TEX, bool AFF, bool REP, bool KEY>
FORCE_INLINE void fillSpan(uint16_t* __restrict crow, uint16_t* __restrict zrow, int xs, int xe,
                     float iw, float diw, float uw, float duw, float vw, float dvw,
                     const uint16_t* __restrict tex, int tw, int th, float dScale, int fbs)   // fbs: the texture comes already filtered (tw<<fbs x th<<fbs); 0 = original
{
  const float zf = dScale * (float)(1 << ZFRAC);
  int32_t z = (int32_t)(iw * zf);
  const int32_t dz = (int32_t)(diw * zf);

  if (!TEX) {
    int x = xs, n = xe - xs + 1;
#define ZONLY_PIXEL() do { \
      const uint16_t zi = (uint16_t)(z >> ZFRAC); \
      if (zi >= zrow[x]) { \
        crow[x] = 0xFFFF; zrow[x] = zi; \
      } \
      ++x; z += dz; \
    } while (0)
    int i = 0;
    for (; i + 7 < n; i += 8) { \
      ZONLY_PIXEL(); ZONLY_PIXEL(); ZONLY_PIXEL(); ZONLY_PIXEL(); \
      ZONLY_PIXEL(); ZONLY_PIXEL(); ZONLY_PIXEL(); ZONLY_PIXEL(); \
    }
    for (; i < n; ++i) ZONLY_PIXEL();
#undef ZONLY_PIXEL
    return;
  }

  const int twm = tw - 1, thm = th - 1;
  const int tws = REP ? __builtin_ctz((unsigned)tw) : 0;
  const int tpr = (tw + 3) >> 2;          // width in 4x4 blocks (only used with TEX_TILED)
  (void)twm; (void)thm; (void)tpr; (void)fbs;

  if (AFF) {
    int32_t u = (int32_t)(uw * 65536.0f), v = (int32_t)(vw * 65536.0f);
    const int32_t du = (int32_t)(duw * 65536.0f), dv = (int32_t)(dvw * 65536.0f);
    if (!KEY) {   // texture (already filtered by the bake): point sampling, no filter computation
      bakedRun<REP>(crow, zrow, xs, xe - xs + 1, z, dz, u, v, du, dv, tex, tw, th, tws, fbs);
      return;
    }
    for (int x = xs; x <= xe; ++x) {   // color key: original texture (never filtered)
      if ((uint16_t)(z >> ZFRAC) >= zrow[x]) {
        const uint16_t c = texel<REP>(tex, u >> 16, v >> 16, tw, tws, tpr, twm, thm);
        if (c != 0) { crow[x] = c; zrow[x] = (uint16_t)(z >> ZFRAC); }
      }
      z += dz; u += du; v += dv;
    }
    return;
  }

  const float ftw = (float)tw, fth = (float)th;
  const float ftwi = REP ? pow2Inv(tw) : 0.0f, fthi = REP ? pow2Inv(th) : 0.0f;
  // exact (u,v) point at the 1st pixel; then each segment ends at an exact point that becomes the start of the next
  float rw = rcpf(iw > 1e-7f ? iw : 1e-7f);
  float ucR = uw * rw, vcR = vw * rw;
  int x = xs;
  while (x <= xe) {
    // adaptive segment: if 1/w changes less than ~6% over SPAN_FAR pixels, linearly interpolating u,v is nearly exact
    int n = xe - x + 1;
    // Accepts a moderately larger 1/w variation on the long span. UV is corrected
    // at the endpoints and interpolated in fixed point inside; this reduces rcpf/setup.
    const int lim = (fabsf(diw) * (float)SPAN_FAR < 0.08f * iw) ? SPAN_FAR : SPAN_N;
    int steps;
    if (n <= lim) steps = n - 1;        // last segment: ends at the LAST pixel (always inside the triangle)
    else { n = lim; steps = lim; }      // intermediate: ends at the 1st pixel of the next segment
    const float iwE = iw + diw * (float)steps;
    rw = rcpf(iwE > 1e-7f ? iwE : 1e-7f);
    const float unR = (uw + duw * (float)steps) * rw, vnR = (vw + dvw * (float)steps) * rw;
    float uc = ucR, vc = vcR, un = unR, vn = vnR;
    if (REP) {   // brings the coordinates near the origin: 16.16 fixed point doesn't overflow
      const float fu = floorFast(uc * ftwi) * ftw, fv = floorFast(vc * fthi) * fth;
      uc -= fu; un -= fu; vc -= fv; vn -= fv;
    }
    const float inv = INV_N[steps] * 65536.0f;
    int32_t u = (int32_t)(uc * 65536.0f), v = (int32_t)(vc * 65536.0f);
    const int32_t du = (int32_t)((un - uc) * inv), dv = (int32_t)((vn - vc) * inv);

    if (!KEY) {
      bakedRun<REP>(crow, zrow, x, n, z, dz, u, v, du, dv, tex, tw, th, tws, fbs);
      x += n;
    } else {
      for (int i = 0; i < n; ++i, ++x) {
        const int zi = z >> ZFRAC;
        if (zi >= (int)zrow[x]) {
          const uint16_t c = texel<REP>(tex, u >> 16, v >> 16, tw, tws, tpr, twm, thm);
          if (c != 0) { crow[x] = c; zrow[x] = (uint16_t)zi; }
        }
        z += dz; u += du; v += dv;
      }
    }
    iw = iwE; uw += duw * (float)n; vw += dvw * (float)n;   // (only used if there is a next segment, where steps == n)
    ucR = unR; vcR = vnR;
  }
}

// Triangle constants (same on all rows) live in a struct on rasterTri's stack: the per-row call
// passes only 6 arguments (Xtensa: a2..a7), instead of 14 with 8 of them pushed and reread. xs/xe are packed.
struct SpanTri { float diw, duw, dvw, dScale; const uint16_t* tex; int tw, th; uintptr_t zd; int fbs; };   // zd = depth - color (bytes, with wrap)
typedef void (*SpanFn)(uint16_t* crow, int xsxe, float iw, float uw, float vw, const SpanTri* t);
// index: bit3 TEX | bit2 AFFINE | bit1 REPEAT | bit0 KEY
#define SPAN_THUNK(F)                                                                                        \
  static void HOT spanThunk##F(uint16_t* c, int xx, float iw, float uw, float vw, const SpanTri* t)          \
  { fillSpan<((F)&8)!=0,((F)&4)!=0,((F)&2)!=0,((F)&1)!=0>(c, (uint16_t*)((uintptr_t)c + t->zd),  \
        xx & 0xFFFF, xx >> 16, iw, t->diw, uw, t->duw, vw, t->dvw, t->tex, t->tw, t->th, t->dScale, t->fbs); }
SPAN_THUNK(0)  SPAN_THUNK(8)  SPAN_THUNK(9)  SPAN_THUNK(10) SPAN_THUNK(11)
SPAN_THUNK(12) SPAN_THUNK(13) SPAN_THUNK(14) SPAN_THUNK(15)

// without texture (bit3 = 0) AFFINE/REPEAT/KEY are ignored and rasterTri only produces fi == 0: entries 1..7 reuse variant 0
// index: bit3 TEX | bit2 AFFINE | bit1 REPEAT | bit0 KEY.  (the filter is already in the texture itself: see bake on load)
static const SpanFn SPAN_FNS[16] = {
  spanThunk0,  spanThunk0,  spanThunk0,  spanThunk0,  spanThunk0,  spanThunk0,  spanThunk0,  spanThunk0,
  spanThunk8,  spanThunk9,  spanThunk10, spanThunk11, spanThunk12, spanThunk13, spanThunk14, spanThunk15
};

// fi: bit3 TEX | bit1 REPEAT | bit0 KEY  (bit2 AFFINE is decided here, per triangle)
static void HOT rasterTri(const Target &T, int fi, int cull, const uint16_t* tdata, int tw, int th,
                      int fbs, const SV &a, const SV &b, const SV &c, float areaHint, bool areaValid)
{
  const int W = T.W;
  const float fW = (float)W;
  const float x0 = a.x, y0 = a.y, x1 = b.x, y1 = b.y, x2 = c.x, y2 = c.y;

  float minx = x0 < x1 ? x0 : x1; if (x2 < minx) minx = x2;
  float maxx = x0 > x1 ? x0 : x1; if (x2 > maxx) maxx = x2;
  float miny = y0 < y1 ? y0 : y1; if (y2 < miny) miny = y2;
  float maxy = y0 > y1 ? y0 : y1; if (y2 > maxy) maxy = y2;
  if (maxx < 0.0f || minx >= fW || maxy < (float)T.y0 || miny >= (float)T.y1) return;
  // No pixel center inside the box (in x or in y) => no span: same criterion (ceil(v-0.5)) as the loops below,
  // so the result is identical, but sub-pixel triangles (common at 240x160) exit before the area, sorting and gradients.
  if (ceilToInt(maxy - 0.5f) <= ceilToInt(miny - 0.5f) || ceilToInt(maxx - 0.5f) <= ceilToInt(minx - 0.5f)) return;

  const float ax = x1 - x0, ay = y1 - y0, bx = x2 - x0, by = y2 - y0;
  // Reuses the area computed in draw for backface culling; clipped triangles
  // use new vertices and compute the area here.
  const float area = areaValid ? areaHint : (ax*by - bx*ay);
  if (area > -1e-3f && area < 1e-3f) return;
  if (cull == CULL_POS_AREA && area > 0.0f) return;
  if (cull == CULL_NEG_AREA && area < 0.0f) return;
  // Sorts the vertices by y and finds the covered rows BEFORE building the gradients:
  // triangles covering no pixel center (very common at 240x160) exit here, cheaply.
  float xt=x0, yt=y0, xm=x1, ym=y1, xb=x2, yb=y2;
  if (yt > ym) { std::swap(xt,xm); std::swap(yt,ym); }
  if (ym > yb) { std::swap(xm,xb); std::swap(ym,yb); }
  if (yt > ym) { std::swap(xt,xm); std::swap(yt,ym); }

  int yStart = ceilToInt(yt - 0.5f);
  int yEnd   = ceilToInt(yb - 0.5f) - 1;
  const int nRows = yEnd - yStart + 1;          // rows of the WHOLE triangle (independent of the band => same decision in every band)
  if (yStart < T.y0) yStart = T.y0;
  if (yEnd > T.y1 - 1) yEnd = T.y1 - 1;
  if (yEnd < yStart) return;

  const float invA = rcpf3(area);
  // Shared geometric coefficients: instead of repeating (delta*edge
  // +/- delta*edge)*invA for each attribute, folds the inverse area once
  // into the four coefficients and uses two MUL + ADD per gradient.
  const float gx1 = by * invA, gx2 = -ay * invA;
  const float gy1 = -bx * invA, gy2 = ax * invA;

  // a.iw/b.iw/c.iw = 1/w already computed in projection
  const float i0 = a.iw, i1 = b.iw, i2 = c.iw;
  const float di1 = i1 - i0, di2 = i2 - i0;
  const float diwdx = di1*gx1 + di2*gx2, diwdy = di1*gy1 + di2*gy2;

  float uw0 = 0, vw0 = 0, duwdx = 0, duwdy = 0, dvwdx = 0, dvwdy = 0;
  if (fi & 8) {
    const float su = (float)tw, sv = (float)th;
    bool aff = false;
    if (AFFINE_TOL > 0.0f && nRows >= 3) {   // (constant: branch removed if AFFINE_TOL=0) a 1-2 row triangle doesn't pay for the test
      // If 1/w barely varies over the triangle, u,v are (almost) linear on screen: the affine version's error is
      // ≈ (texture extent in texels) * (relative 1/w variation) / 4. We limit this to AFFINE_TOL/4 texel.
      const float U0 = a.u * su, V0 = a.v * sv, U1 = b.u * su, V1 = b.v * sv, U2 = c.u * su, V2 = c.v * sv;
      const float imin = min3f(i0, i1, i2), imax = max3f(i0, i1, i2);
      const float eu = max3f(fabsf(U1-U0), fabsf(U2-U0), fabsf(U2-U1));
      const float ev = max3f(fabsf(V1-V0), fabsf(V2-V0), fabsf(V2-V1));
      const float ext = eu > ev ? eu : ev;
      if ((imax - imin) * ext <= AFFINE_TOL * imin && ext < 8000.0f) {
        float oU = 0.0f, oV = 0.0f;
        bool ok = true;
        if (fi & 2) {     // REPEAT (tw,th powers of 2): moves the triangle near the origin; wrapping is by mask
          oU = floorFast(min3f(U0, U1, U2) * pow2Inv(tw)) * su;
          oV = floorFast(min3f(V0, V1, V2) * pow2Inv(th)) * sv;
        } else {          // CLAMP: absolute coordinates must fit in 16.16 fixed point
          ok = max3f(fabsf(U0), fabsf(U1), fabsf(U2)) < 30000.0f && max3f(fabsf(V0), fabsf(V1), fabsf(V2)) < 30000.0f;
        }
        if (ok) {
          const float dU1 = U1-U0, dU2 = U2-U0, dV1 = V1-V0, dV2 = V2-V0;
          duwdx = dU1*gx1 + dU2*gx2;  duwdy = dU1*gy1 + dU2*gy2;
          dvwdx = dV1*gx1 + dV2*gx2;  dvwdy = dV1*gy1 + dV2*gy2;
          uw0 = U0 - oU; vw0 = V0 - oV;
          aff = true;
        }
      }
    }
    if (aff) {
      fi |= 4;
    } else {
      uw0 = a.u * su * i0; vw0 = a.v * sv * i0;
      const float uw1 = b.u * su * i1, vw1 = b.v * sv * i1;
      const float uw2 = c.u * su * i2, vw2 = c.v * sv * i2;
      const float dU1 = uw1-uw0, dU2 = uw2-uw0, dV1 = vw1-vw0, dV2 = vw2-vw0;
      duwdx = dU1*gx1 + dU2*gx2;  duwdy = dU1*gy1 + dU2*gy2;
      dvwdx = dV1*gx1 + dV2*gx2;  dvwdy = dV1*gy1 + dV2*gy2;
    }
  }

  const float slopeL  = (xb - xt) * rcpf3(yb - yt);
  const float slopeTM = (ym > yt) ? (xm - xt) * rcpf3(ym - yt) : 0.0f;
  const float slopeMB = (yb > ym) ? (xb - xm) * rcpf3(yb - ym) : 0.0f;
  const SpanFn fn = SPAN_FNS[fi & 15];
  SpanTri st;
  st.diw = diwdx; st.duw = duwdx; st.dvw = dvwdx; st.dScale = T.depthScale;
  st.tex = tdata; st.tw = tw; st.th = th; st.fbs = fbs;
  st.zd = (uintptr_t)T.depth - (uintptr_t)T.color;

  // per-row Hi-Z: trims the span ends that fall in tiles where EVERY pixel is already closer than the triangle
  HiZ* const hz = (T.hz && gOpt.hizSpan && T.hz->valid) ? T.hz : nullptr;

  // Edge stepping: computes the starting positions only once and advances by addition
  // on each scanline. Avoids repeated float multiplications per row.
  float yc = (float)yStart + 0.5f;
  const float fyStart = yc - y0;
  float xLong = xt + slopeL * (yc - yt);
  float xTopMid = xt + slopeTM * (yc - yt);
  float xMidBot = xm + slopeMB * (yc - ym);

  // Attribute bases on the Y axis, evaluated at x=x0 and at the center of the first
  // scanline. Inside the loop they advance by addition; each span only applies delta-X.
  // This removes duwdy*fy/dvwdy*fy/diwdy*fy from every span call (including
  // the sub-spans created by Hi-Z), without changing the linear interpolation.
  float rowIw = i0 + diwdy * fyStart;
  float rowUw = uw0 + duwdy * fyStart;
  float rowVw = vw0 + dvwdy * fyStart;
  for (int y = yStart; y <= yEnd; ++y, yc += 1.0f,
       xLong += slopeL, xTopMid += slopeTM, xMidBot += slopeMB,
       rowIw += diwdy, rowUw += duwdy, rowVw += dvwdy) {
    const float xa = xLong;
    const float xe2 = (yc < ym) ? xTopMid : xMidBot;
    const float xl = xa < xe2 ? xa : xe2;
    const float xr = xa < xe2 ? xe2 : xa;

    int xs = ceilToInt(xl - 0.5f);
    int xe = ceilToInt(xr - 0.5f) - 1;
    if (xs < 0) xs = 0;
    if (xe > W - 1) xe = W - 1;
    if (xe < xs) continue;

    if (hz) {
      // 1/w is linear along the row: the span's maximum z is at one of the ends
      const float iwA = rowIw + diwdx * (((float)xs + 0.5f) - x0);
      const float iwB = iwA + diwdx * (float)(xe - xs);
      const int zt = (int)((iwA > iwB ? iwA : iwB) * T.depthScale) + HIZ_MARGIN;
      const uint16_t* hrow = hz->t + (size_t)((y - hz->y0) >> HIZ_SHIFT) * hz->tw;
      const int oxs = xs, oxe = xe;
      while (xs <= xe && (int)hrow[xs >> HIZ_SHIFT] > zt) xs = ((xs >> HIZ_SHIFT) + 1) << HIZ_SHIFT;
      while (xe >= xs && (int)hrow[xe >> HIZ_SHIFT] > zt) xe = ((xe >> HIZ_SHIFT) << HIZ_SHIFT) - 1;
      if (xs != oxs || xe != oxe) hz->hits++;      // Hi-Z is paying off: keep the rebuild interval short
      if (xe < xs) continue;
      if (xe - xs >= HIZ_RUN_MIN) {
        // long span: also skips occluded tiles in the MIDDLE (e.g. floor behind a character). Each visible segment becomes a call
        // to the filler, which restarts exactly at the segment's 1st pixel (u,v,1/w are linear on screen).
        int x = xs;
        while (x <= xe) {
          if ((int)hrow[x >> HIZ_SHIFT] > zt) { x = ((x >> HIZ_SHIFT) + 1) << HIZ_SHIFT; continue; }
          int tx = (x >> HIZ_SHIFT) + 1;
          while ((tx << HIZ_SHIFT) <= xe && (int)hrow[tx] <= zt) ++tx;
          int e2 = (tx << HIZ_SHIFT) - 1;
          if (e2 > xe) e2 = xe;
          const float fxr = ((float)x + 0.5f) - x0;
          fn(T.color + y * W, x | (e2 << 16),
             rowIw + diwdx*fxr,
             rowUw + duwdx*fxr,
             rowVw + dvwdx*fxr, &st);
          x = e2 + 1;
        }
        continue;
      }
    }

    const float fx = ((float)xs + 0.5f) - x0;
    fn(T.color + y * W, xs | (xe << 16),
       rowIw + diwdx*fx,
       rowUw + duwdx*fx,
       rowVw + dvwdx*fx, &st);
  }
}

// ---- Hi-Z (per-tile occlusion) ----
// Rebuilds the z minimum per 8x8 tile of this context's band rows (only reads the z-buffer of its OWN band).
// A tile that already has an empty pixel (0) stays 0 and skips the rest: at frame start almost everything is 0 and the scan is cheap.
static void HOT hizBuild(const Target& T, HiZ& h) {
  const int W = T.W, tw = h.tw;
  const int trows = ((h.y1 - h.y0) + (1 << HIZ_SHIFT) - 1) >> HIZ_SHIFT;
  for (int ty = 0; ty < trows; ++ty) {
    uint16_t* o = h.t + (size_t)ty * tw;
    for (int i = 0; i < tw; ++i) o[i] = 0xFFFF;
    const int ya = h.y0 + (ty << HIZ_SHIFT);
    const int yb = (ya + 8 < h.y1) ? ya + 8 : h.y1;
    for (int y = ya; y < yb; ++y) {
      const uint16_t* z = T.depth + (size_t)y * W;
      for (int tx = 0; tx < tw; ++tx) {
        uint32_t m = o[tx];
        if (!m) continue;
        const int xa = tx << HIZ_SHIFT;
        if (xa + 8 <= W) {                                   // whole tile: 4 32-bit reads (xa multiple of 8, W even => aligned)
          const uint32_t* z32 = (const uint32_t*)(z + xa);
          for (int k = 0; k < 4; ++k) {
            const uint32_t v = z32[k];
            const uint32_t lo = v & 0xFFFFu, hi = v >> 16;
            if (lo < m) m = lo;
            if (hi < m) m = hi;
          }
        } else {
          for (int x = xa; x < W; ++x) if (z[x] < m) m = z[x];
        }
        o[tx] = (uint16_t)m;
      }
    }
  }
  // adaptive interval: if nothing was occluded since the last scan, it was wasted work => space it out; if it occluded, tighten
  if (h.valid) {
    if (h.hits == 0) { h.refresh += (h.refresh >> 1) + 1; if (h.refresh > HIZ_REFRESH_MAX) h.refresh = HIZ_REFRESH_MAX; }
    else             { h.refresh -= (h.refresh >> 1);     if (h.refresh < HIZ_REFRESH)     h.refresh = HIZ_REFRESH; }
  }
  h.hits = 0;
  h.since = 0;
  h.valid = true;
}

// true => ALL pixels of rectangle [minx,maxx]x[miny,maxy] already have z > zmax, i.e. nothing with z <= zmax passes the z test.
// zmax = z of the NEAREST point of what is to be drawn (+ HIZ_MARGIN). Rectangle in pixel coordinates; ±1 pixel of slack.
FORCE_INLINE bool hizHidden(const HiZ& h, int W, float minx, float maxx, float miny, float maxy, int zmax) {
  float x0 = minx - 1.0f, x1 = maxx + 1.0f, y0 = miny - 1.0f, y1 = maxy + 1.0f;
  if (x0 < 0.0f) x0 = 0.0f;
  if (x1 > (float)(W - 1)) x1 = (float)(W - 1);
  if (y0 < (float)h.y0) y0 = (float)h.y0;
  if (y1 > (float)(h.y1 - 1)) y1 = (float)(h.y1 - 1);
  if (!(x1 >= x0) || !(y1 >= y0)) return false;              // (also catches NaN) off screen/band: let the rest decide
  const int tx0 = (int)x0 >> HIZ_SHIFT, tx1 = (int)x1 >> HIZ_SHIFT;
  const int ty0 = ((int)y0 - h.y0) >> HIZ_SHIFT, ty1 = ((int)y1 - h.y0) >> HIZ_SHIFT;
  for (int ty = ty0; ty <= ty1; ++ty) {
    const uint16_t* row = h.t + (size_t)ty * h.tw;
    for (int tx = tx0; tx <= tx1; ++tx) if ((int)row[tx] <= zmax) return false;
  }
  return true;
}

// Screen rectangle and smallest w of the AABB of a meshlet that is ENTIRELY in front of near (vflag == 2).
// MVP rows X, Y, W applied to the center + per-axis offsets; 8 corners.
FORCE_INLINE bool boxRect(const float (*M)[4], const float* bcx, const float* bhx, float fW, float fH,
                          float& minx, float& maxx, float& miny, float& maxy, float& wmin) {
  float bw[3], dx[3][3];          // [row 0=X,1=Y,2=W] base and per-axis offset
  const int rows[3] = { 0, 1, 3 };
  for (int r = 0; r < 3; ++r) {
    const float* m = M[rows[r]];
    bw[r] = m[0]*bcx[0] + m[1]*bcx[1] + m[2]*bcx[2] + m[3];
    dx[r][0] = m[0]*bhx[0]; dx[r][1] = m[1]*bhx[1]; dx[r][2] = m[2]*bhx[2];
  }
  wmin = bw[2] - fabsf(dx[2][0]) - fabsf(dx[2][1]) - fabsf(dx[2][2]);
  if (wmin < 1e-4f) return false;
  minx = miny = 1e30f; maxx = maxy = -1e30f;
  for (int i = 0; i < 8; ++i) {
    const float a = (i & 1) ? 1.0f : -1.0f, b = (i & 2) ? 1.0f : -1.0f, c = (i & 4) ? 1.0f : -1.0f;
    const float w  = bw[2] + a*dx[2][0] + b*dx[2][1] + c*dx[2][2];
    const float cx = bw[0] + a*dx[0][0] + b*dx[0][1] + c*dx[0][2];
    const float cy = bw[1] + a*dx[1][0] + b*dx[1][1] + c*dx[1][2];
    const float inv = rcpf(w > 1e-4f ? w : 1e-4f);
    const float x = (cx * inv * 0.5f + 0.5f) * fW, y = (0.5f - cy * inv * 0.5f) * fH;
    if (x < minx) minx = x;
    if (x > maxx) maxx = x;
    if (y < miny) miny = y;
    if (y > maxy) maxy = y;
  }
  return true;
}

// ---- meshlet builder (runs on load, 2 passes: 1st counts, 2nd writes) ----
static void mbFlush(MeshletBuild& b) {
  if (b.nt == 0) return;
  if (b.ml) {
    Meshlet& m = b.ml[b.nMl];
    Vtx* out = b.vp + b.nV;
    float mn[3] = { 1e30f, 1e30f, 1e30f }, mx[3] = { -1e30f, -1e30f, -1e30f };
    for (uint32_t i = 0; i < b.nu; ++i) {
      const uint32_t id = b.used[i];
      const float* p = b.pos + 3 * (size_t)id;
      out[i].x = p[0]; out[i].y = p[1]; out[i].z = p[2];
      out[i].u = b.uv ? b.uv[2 * (size_t)id]     : 0.0f;
      out[i].v = b.uv ? b.uv[2 * (size_t)id + 1] : 0.0f;
      if (b.sp) {
        uint8_t* d = b.sp + 8 * (size_t)(b.nV + i);
        if (b.sk) memcpy(d, b.sk + 8 * (size_t)id, 8); else memset(d, 0, 8);
      }
      for (int a = 0; a < 3; ++a) { if (p[a] < mn[a]) mn[a] = p[a]; if (p[a] > mx[a]) mx[a] = p[a]; }
    }
    for (int a = 0; a < 3; ++a) { m.c[a] = 0.5f * (mn[a] + mx[a]); m.h[a] = 0.5f * (mx[a] - mn[a]); }
    m.vOff = b.nV; m.tOff = b.nT; m.nv = (uint8_t)b.nu; m.nt = (uint8_t)b.nt;
    m.tex = (int16_t)b.tex; m.flags = b.flags;

    // ---- normal cone (block backface culling; see Model::prepare) ----
    // axis = mean of unit face normals (winding (B-A)x(C-A), same as the rasterizer); cutoff = sin(max angle)
    // measured against the axis ALREADY quantized to int8, rounded up with 1% slack (the test in prepare uses the quantized axis)
    m.ca[0] = m.ca[1] = m.ca[2] = 0; m.cc = 255;
    {
      float nx[ML_MAXT], ny[ML_MAXT], nz[ML_MAXT];
      int nn = 0;
      float sx = 0.0f, sy = 0.0f, sz = 0.0f;
      for (uint32_t t = 0; t < b.nt; ++t) {
        const Vtx& p0 = out[b.ltri[3 * t]]; const Vtx& p1 = out[b.ltri[3 * t + 1]]; const Vtx& p2 = out[b.ltri[3 * t + 2]];
        const float ex = p1.x - p0.x, ey = p1.y - p0.y, ez = p1.z - p0.z;
        const float fx = p2.x - p0.x, fy = p2.y - p0.y, fz = p2.z - p0.z;
        float cx = ey * fz - ez * fy, cy = ez * fx - ex * fz, cz = ex * fy - ey * fx;
        const float l2 = cx * cx + cy * cy + cz * cz;
        if (l2 < 1e-20f) continue;                         // degenerate: the rasterizer discards it too
        const float il = 1.0f / sqrtf(l2);
        cx *= il; cy *= il; cz *= il;
        nx[nn] = cx; ny[nn] = cy; nz[nn] = cz; ++nn;
        sx += cx; sy += cy; sz += cz;
      }
      const float sl = sqrtf(sx * sx + sy * sy + sz * sz);
      if (nn > 0 && sl > 1e-4f) {
        int q[3] = { (int)lroundf(sx / sl * 127.0f), (int)lroundf(sy / sl * 127.0f), (int)lroundf(sz / sl * 127.0f) };
        const float ql = sqrtf((float)(q[0] * q[0] + q[1] * q[1] + q[2] * q[2]));
        if (ql > 100.0f) {
          const float ax = q[0] / ql, ay = q[1] / ql, az = q[2] / ql;     // unit axis actually stored
          float mindp = 1.0f;
          for (int i = 0; i < nn; ++i) { const float d = nx[i] * ax + ny[i] * ay + nz[i] * az; if (d < mindp) mindp = d; }
          if (mindp > 0.1f) {
            const float cut = sqrtf(fmaxf(0.0f, 1.0f - mindp * mindp)) * 1.01f;   // 1.01: |int8 axis| can exceed 127 by ~0.8%
            const int cq = (int)ceilf(cut * 255.0f);
            if (cq < 255) { m.ca[0] = (int8_t)q[0]; m.ca[1] = (int8_t)q[1]; m.ca[2] = (int8_t)q[2]; m.cc = (uint8_t)cq; }
          }
        }
      }
    }
    memcpy(b.tp + 3 * (size_t)b.nT, b.ltri, 3 * (size_t)b.nt);
  }
  for (uint32_t i = 0; i < b.nu; ++i) b.map[b.used[i]] = 0xFFFF;
  b.nMl++; b.nV += b.nu; b.nT += b.nt;
  b.nu = 0; b.nt = 0;
}

static void mbRun(MeshletBuild& b, const RzMesh* rm, uint32_t meshCount) {
  b.nMl = b.nV = b.nT = b.nu = b.nt = 0;
  for (uint32_t mi = 0; mi < meshCount; ++mi) {
    b.tex = rm[mi].texIndex; b.flags = rm[mi].flags;
    const uint32_t s = rm[mi].indexStart, e = s + (rm[mi].indexCount / 3) * 3;
    for (uint32_t k = s; k < e; k += 3) {
      const uint32_t id[3] = { b.idx[k], b.idx[k + 1], b.idx[k + 2] };
      if (id[0] >= b.V || id[1] >= b.V || id[2] >= b.V) continue;
      uint32_t need = 0;
      for (int a = 0; a < 3; ++a) {
        if (b.map[id[a]] != 0xFFFF) continue;
        bool dup = false;
        for (int q = 0; q < a; ++q) if (id[q] == id[a]) dup = true;
        if (!dup) ++need;
      }
      if (b.nu + need > ML_MAXV || b.nt >= ML_MAXT) mbFlush(b);
      for (int a = 0; a < 3; ++a) {
        uint16_t &mp = b.map[id[a]];
        if (mp == 0xFFFF) { mp = (uint16_t)b.nu; b.used[b.nu++] = id[a]; }
        b.ltri[3 * b.nt + a] = (uint8_t)mp;
      }
      ++b.nt;
    }
    mbFlush(b);     // a meshlet never mixes sub-meshes (own texture/flags)
  }
}

// tries to move a block from PSRAM to internal RAM (only if PROMOTE_RESERVE remains afterwards). Returns the new pointer (or the old one).
static void* moveInternal(void* p, size_t bytes) {
  if (!p || !bytes) return p;
#if MODEL_FORCE_PSRAM
  return p;   // model data always stays in PSRAM
#endif
  if (heap_caps_get_free_size(MALLOC_CAP_INTERNAL) <= bytes + PROMOTE_RESERVE) return p;
  void* q = heap_caps_malloc(bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  if (!q) return p;
  memcpy(q, p, bytes);
  heap_caps_free(p);
  return q;
}

struct Model {
  int vertCount;
  int triCount;
  Meshlet* ml;
  Vtx* vpool;
  uint8_t* tpool;
  int mlCount;
  TexData* texs;
  int texCount;
  int cull;
  bool filtering = true;   // false => this model/instance's texture is point sampled (no effect if TEX_FILTER = 0)
  uint16_t* order;         // meshlets front -> back (persistent: insertion sort nearly O(n) across frames)
  float* skey;             // depth of each meshlet in this frame
  uint8_t* vflag;          // per meshlet, this frame: 0 = outside the frustum, 1 = inside, 2 = inside and entirely in front of near
  uint16_t* vis;           // meshlets visible in the frustum, in draw order; bit15 = "entirely in front of near"
  int visCount;
  float bc[3] = {0, 0, 0}, bh[3] = {0, 0, 0};   // AABB of the whole model (center / half-extent), union of the meshlet AABBs
  bool boundsDirty = true;                      // recompute bc/bh (load, and on each new pose for skinned models)
  Model* baseOf = nullptr;                      // instance => base model (the face configuration belongs to the MODEL, applies to all instances)
  bool singleSided = MODEL_SINGLE_SIDED_DEFAULT != 0;   // true => ignores the meshlets' RZM_DOUBLE (only the base model stores the value)
  bool ignoreDouble() const { return baseOf ? baseOf->singleSided : singleSided; }

  // ---- skinning / animation (only used if the .rzobj is v4 with a skeleton) ----
  Vtx*      vdraw = nullptr;     // vertices that draw() reads: vpool (static model) or vskin (skinned)
  Vtx*      vskin = nullptr;     // copy of vpool; POSITIONS are recomputed when the pose changes (u,v stay)
  uint8_t*  vsk   = nullptr;     // per vpool vertex: 4 bone indices + 4 weights (u8, sum to 255; weight[0]==0 => static)
  int       poolV = 0;           // number of vpool vertices
  SkBone*   bones = nullptr;
  int       boneCount = 0;
  float     rootM[12];           // parent matrix of the skeleton roots (3x4)
  AnimClip* clips = nullptr;
  int       clipCount = 0;
  AKey*     keyPool = nullptr;
  float*    animMem = nullptr;   // single block: cur | from | out (10 floats per bone: t[3] q[4] s[3]) | pose (12 floats per bone)
  float*    cur = nullptr;       // local TRS sampled from the current clip
  float*    from = nullptr;      // local TRS displayed when the crossfade started
  float*    out = nullptr;       // displayed local TRS (crossfade result)
  float*    pose = nullptr;      // per-bone skin matrices: world * invBind
  SkMl*     skm = nullptr;       // per meshlet: bind box / rigid / per-bone boxes (SHARED with instances)
  SkBox*    skBoxes = nullptr;   // pool of per-bone boxes of the mixed meshlets (shared)
  uint32_t* mlVer = nullptr;     // per meshlet (PER INSTANCE): pose version vskin was computed with; != poseVer => stale vskin
  uint32_t  poseVer = 1;         // increments on each new pose (applyPose)
  int       skinPending = 0;     // meshlets visible this frame with stale vskin (prepare); 0 => no skinning work
  int       animClip = -1;
  float     animT = 0.0f, animSpeed = 1.0f;
  bool      animLoop = true, animPlay = false, blending = false;
  bool      poseDirty = false;   // updateAnim postponed the pose while the instance was hidden (isVisible = false)
  float     blendT = 0.0f, blendDur = 0.0f;

  // ---- instances ----
  // An instance is a "clone" Model: it shares (read-only) vertices, triangles, textures, skeleton and clips
  // with the original model and has only what changes per instance: transform, animation state, skinned vertices,
  // meshlet AABBs (own copy if skinned) and the visibility/order lists.
  bool isClone = false;
  bool ownMl   = false;          // ml is an own copy (skinned model) and must be freed
  bool isVisible = true;         // false => draw() ignores this model/instance

  Vec3 position;
  Vec3 rotation;
  Vec3 scale;

  Model()
    : vertCount(0), triCount(0),
      ml(nullptr), vpool(nullptr), tpool(nullptr), mlCount(0),
      texs(nullptr), texCount(0), cull(MODEL_DEFAULT_CULL),
      order(nullptr), skey(nullptr), vflag(nullptr), vis(nullptr), visCount(0),
      position({0,0,0}), rotation({0,0,0}), scale({1,1,1})
  {}

  bool loaded() const { return ml != nullptr; }

  // Frees EVERYTHING the model occupies (meshlets, vertices, triangles, order, textures) and leaves it inert:
  // prepare()/draw() become no-ops, so load/unload can be called again whenever you want.
  // SAFETY: only call outside a frame in progress (e.g. in loop(), before renderScene, or inside
  // loop itself after xQueueReceive) — both cores read these buffers during the render.
  void unload() {
    if (isClone) { unloadClone(); return; }
    visCount = 0;                      // 1st: any draw/prepare now exits early
    mlCount = 0;
    boundsDirty = true;
    if (texs) {
      for (int i = 0; i < texCount; ++i) if (texs[i].data) heap_caps_free(texs[i].data);
      heap_caps_free(texs);
    }
    if (ml)     heap_caps_free(ml);
    if (vpool)  heap_caps_free(vpool);
    if (tpool)  heap_caps_free(tpool);
    if (order)  heap_caps_free(order);
    if (skey)   heap_caps_free(skey);
    if (vis)    heap_caps_free(vis);
    if (vflag)  heap_caps_free(vflag);
    texs = nullptr; texCount = 0;
    ml = nullptr; vpool = nullptr; tpool = nullptr;
    order = nullptr; skey = nullptr; vis = nullptr; vflag = nullptr;
    vertCount = 0; triCount = 0;

    // skinning / animation
    animPlay = false; blending = false; animClip = -1; animT = 0.0f;
    if (vskin)   heap_caps_free(vskin);
    if (vsk)     heap_caps_free(vsk);
    if (skm)     heap_caps_free(skm);
    if (skBoxes) heap_caps_free(skBoxes);
    if (mlVer)   heap_caps_free(mlVer);
    skm = nullptr; skBoxes = nullptr; mlVer = nullptr; skinPending = 0; poseVer = 1;
    if (bones)   heap_caps_free(bones);
    if (clips)   heap_caps_free(clips);
    if (keyPool) heap_caps_free(keyPool);
    if (animMem) heap_caps_free(animMem);
    vskin = nullptr; vsk = nullptr; vdraw = nullptr; poolV = 0;
    bones = nullptr; boneCount = 0; clips = nullptr; clipCount = 0; keyPool = nullptr;
    animMem = nullptr; cur = from = out = pose = nullptr;
  }

  // Frees only what belongs to the instance; shared data stays with the original model.
  void unloadClone() {
    visCount = 0;
    mlCount = 0;
    if (ownMl && ml) heap_caps_free(ml);
    if (order)   heap_caps_free(order);
    if (skey)    heap_caps_free(skey);
    if (vis)     heap_caps_free(vis);
    if (vflag)   heap_caps_free(vflag);
    if (vskin)   heap_caps_free(vskin);
    if (animMem) heap_caps_free(animMem);
    if (mlVer)   heap_caps_free(mlVer);
    mlVer = nullptr; skm = nullptr; skBoxes = nullptr; skinPending = 0; poseVer = 1;
    ml = nullptr; ownMl = false;
    order = nullptr; skey = nullptr; vis = nullptr; vflag = nullptr;
    vskin = nullptr; animMem = nullptr; cur = from = out = pose = nullptr;
    vpool = nullptr; tpool = nullptr; vsk = nullptr; vdraw = nullptr; poolV = 0;
    texs = nullptr; texCount = 0;
    bones = nullptr; boneCount = 0; clips = nullptr; clipCount = 0; keyPool = nullptr;
    animPlay = false; blending = false; animClip = -1; animT = 0.0f;
    vertCount = 0; triCount = 0;
    isClone = false;
    baseOf = nullptr;
  }

  // Becomes an instance of model `s` (which must be loaded and not be an instance itself).
  // Only allocates the per-instance state. Call promoteFrameData() afterwards to move the small arrays to internal RAM.
  bool cloneFrom(const Model& s) {
    if (!s.loaded() || s.isClone) return false;
    isClone = true;
    baseOf = const_cast<Model*>(&s);
    boundsDirty = true;
    vertCount = s.vertCount; triCount = s.triCount; cull = s.cull; filtering = s.filtering;
    vpool = s.vpool; tpool = s.tpool; mlCount = s.mlCount; poolV = s.poolV;
    texs = s.texs; texCount = s.texCount;
    vsk = s.vsk; bones = s.bones; boneCount = s.boneCount;
    memcpy(rootM, s.rootM, sizeof(rootM));
    clips = s.clips; clipCount = s.clipCount; keyPool = s.keyPool;
    position = {0, 0, 0}; rotation = {0, 0, 0}; scale = {1, 1, 1};
    isVisible = true;

    const size_t n = (size_t)mlCount;
    if (s.vskin) {
      // skinned: meshlet AABBs and vertices change with the pose => own copy
      ml = (Meshlet*)allocFast(sizeof(Meshlet) * n, "meshlets (inst)", false);
      if (!ml) { unloadClone(); return false; }
      ownMl = true;
      memcpy(ml, s.ml, sizeof(Meshlet) * n);
      vskin = (Vtx*)allocFast(sizeof(Vtx) * (size_t)poolV, "skin vertices (inst)", false);
      if (!vskin) { unloadClone(); return false; }
      memcpy(vskin, s.vpool, sizeof(Vtx) * (size_t)poolV);
      vdraw = vskin;
      skm = s.skm; skBoxes = s.skBoxes;
      mlVer = (uint32_t*)allocFast(sizeof(uint32_t) * n, "skin version (inst)", false);
      if (!mlVer) { unloadClone(); return false; }
      memset(mlVer, 0, sizeof(uint32_t) * n);
      poseVer = 1;
      animMem = (float*)allocFast(sizeof(float) * (size_t)boneCount * (10 * 3 + 12), "pose/anim (inst)", true);
      if (!animMem) { unloadClone(); return false; }
      cur = animMem; from = cur + 10 * boneCount; out = from + 10 * boneCount; pose = out + 10 * boneCount;
    } else {
      ml = s.ml;                      // static: everything read-only, shared
      vdraw = s.vdraw;
    }

    order = (uint16_t*)allocFast(sizeof(uint16_t) * n, "order (inst)", false);
    skey  = (float*)   allocFast(sizeof(float)    * n, "z keys (inst)", false);
    vis   = (uint16_t*)allocFast(sizeof(uint16_t) * n, "visible (inst)", false);
    vflag = (uint8_t*) allocFast(n,                    "vis. flags (inst)", false);
    if (!vis || !vflag) { unloadClone(); return false; }
    if (!order || !skey) {
      if (order) heap_caps_free(order);
      if (skey)  heap_caps_free(skey);
      order = nullptr; skey = nullptr;
    } else {
      for (int i = 0; i < mlCount; ++i) order[i] = (uint16_t)i;
    }

    if (boneCount > 0) rebindPose();  // rest pose on the instance
    return true;
  }

  // Loads from SD. If something was already loaded, unloads it first; if the load fails, leaves no garbage allocated.
  bool loadRzobj(const char* path) {
    unload();
    const bool ok = loadImpl(path);
    if (!ok) unload();
    return ok;
  }

  bool loadImpl(const char* path) {
    File f = SD.open(path, FILE_READ);
    if (!f) { errf("couldn't open %s (is it on the SD?)", path); return false; }

    RzHeader h;
    if (!readAll(f, &h, sizeof(h)) || memcmp(h.magic, "RZOB", 4) != 0 || (h.version != 3 && h.version != 4)) {
      errf("invalid header in %s (version != 3? reconvert the .glb)", path);
      f.close(); return false;
    }
    if (h.vertCount == 0 || h.indexCount < 3 || h.meshCount == 0) { f.close(); return false; }
    Serial.printf("Loading %s: %u verts, %u tris, %u sub-meshes, %u textures\n", path,
                  (unsigned)h.vertCount, (unsigned)(h.indexCount / 3),
                  (unsigned)h.meshCount, (unsigned)h.texCount);

    // ---- raw data (temporary: becomes meshlets and is freed before the textures) ----
    Scoped sPos, sUv, sIdx, sMesh, sMap, sSk;
    const float* rawUv = nullptr;
    float* rawPos = (float*)(sPos.p = allocFast((size_t)h.vertCount * 12, "vertices (tmp)", false));
    if (!rawPos || !readAll(f, rawPos, (size_t)h.vertCount * 12)) { f.close(); return false; }

    if (h.flags & RZ_UV) {
      float* u = (float*)(sUv.p = allocFast((size_t)h.vertCount * 8, "uvs (tmp)", false));
      if (!u || !readAll(f, u, (size_t)h.vertCount * 8)) { f.close(); return false; }
      rawUv = u;
    }

    uint32_t* rawIdx = (uint32_t*)(sIdx.p = allocFast((size_t)h.indexCount * 4, "indices (tmp)", false));
    if (!rawIdx) { f.close(); return false; }
    if (h.flags & RZ_IDX32) {
      if (!readAll(f, rawIdx, (size_t)h.indexCount * 4)) { f.close(); return false; }
    } else {
      uint16_t tmp[1024];
      uint32_t done = 0;
      while (done < h.indexCount) {
        uint32_t n = h.indexCount - done; if (n > 1024) n = 1024;
        if (!readAll(f, tmp, n * 2)) { f.close(); return false; }
        for (uint32_t i = 0; i < n; ++i) rawIdx[done + i] = tmp[i];
        done += n;
      }
    }

    // v4 with skin: 4 bones + 4 weights per vertex, right after the indices
    const uint8_t* rawSk = nullptr;
    if (h.version >= 4 && (h.flags & RZ_SKIN)) {
      uint8_t* k = (uint8_t*)(sSk.p = allocFast((size_t)h.vertCount * 8, "weights (tmp)", false));
      if (!k || !readAll(f, k, (size_t)h.vertCount * 8)) { f.close(); return false; }
      rawSk = k;
    }

    RzMesh* rm = (RzMesh*)(sMesh.p = allocFast(sizeof(RzMesh) * h.meshCount, "submeshes (tmp)", false));
    if (!rm) { f.close(); return false; }
    for (uint32_t i = 0; i < h.meshCount; ++i) {
      if (!readAll(f, &rm[i], sizeof(RzMesh))) { f.close(); return false; }
      if ((uint64_t)rm[i].indexStart + rm[i].indexCount > h.indexCount) {
        errf("%s: submesh %u out of indices pool", path, (unsigned)i);
        f.close(); return false;
      }
    }

    // ---- meshlets ----
    uint16_t* map = (uint16_t*)(sMap.p = allocFast((size_t)h.vertCount * 2, "map (tmp)", false));
    if (!map) { f.close(); return false; }
    memset(map, 0xFF, (size_t)h.vertCount * 2);

    MeshletBuild b = {};
    b.pos = rawPos; b.uv = rawUv; b.idx = rawIdx; b.V = h.vertCount; b.map = map;
    mbRun(b, rm, h.meshCount);                         // pass 1: count only
    if (b.nMl == 0) { errf("%s: no valid triangles", path); f.close(); return false; }
    if (b.nMl > 32767) { errf("%s: too many meshlets (%u)", path, (unsigned)b.nMl); f.close(); return false; }
    const uint32_t nMl = b.nMl, nV = b.nV, nT = b.nT;

    ml     = (Meshlet*)allocFast(sizeof(Meshlet) * (size_t)nMl, "meshlets", false);
    vpool  = (Vtx*)    allocFast(sizeof(Vtx) * (size_t)nV,       "vertices", false);
    tpool  = (uint8_t*)allocFast(3 * (size_t)nT + 4,             "triangles", false);
    if (!ml || !vpool || !tpool) { f.close(); return false; }
    b.ml = ml; b.vp = vpool; b.tp = tpool;
    if (rawSk) {
      vsk   = (uint8_t*)allocFast(8 * (size_t)nV,             "weights",         false);
      vskin = (Vtx*)    allocFast(sizeof(Vtx) * (size_t)nV,   "skin vertices", false);
      if (!vsk || !vskin) { f.close(); return false; }
      b.sk = rawSk; b.sp = vsk;
    }
    mbRun(b, rm, h.meshCount);                         // pass 2: write
    mlCount = (int)nMl;
    poolV = (int)nV;
    if (vskin) memcpy(vskin, vpool, sizeof(Vtx) * (size_t)nV);   // u,v copied once; on each pose only the positions change
    vdraw = vskin ? vskin : vpool;
    Serial.printf("  %u meshlets, %u vertices (%.2fx of original), %u triangles\n", (unsigned)nMl, (unsigned)nV,
                  (double)nV / (double)h.vertCount, (unsigned)nT);

    sPos.release(); sUv.release(); sIdx.release(); sMesh.release(); sMap.release(); sSk.release();

    // draw order / visible list (internal RAM if it fits; otherwise PSRAM)
    order = (uint16_t*)allocFast(sizeof(uint16_t) * (size_t)mlCount, "order", false);
    skey  = (float*)   allocFast(sizeof(float)    * (size_t)mlCount, "z keys", false);
    vis   = (uint16_t*)allocFast(sizeof(uint16_t) * (size_t)mlCount, "visible", false);
    vflag = (uint8_t*) allocFast((size_t)mlCount,                    "vis. flags", false);
    if (!vis || !vflag) { f.close(); return false; }
    if (!order || !skey) { order = nullptr; skey = nullptr; }
    else for (int i = 0; i < mlCount; ++i) order[i] = (uint16_t)i;

    if (h.texCount > 0) {
      texs = (TexData*)allocFast(sizeof(TexData) * h.texCount, "texture table", false);
      if (!texs) { f.close(); return false; }
      for (uint32_t i = 0; i < h.texCount; ++i) {
        RzTexEntry te;
        if (!readAll(f, &te, sizeof(te))) { f.close(); return false; }
        const bool pow2 = te.w && te.h && !(te.w & (te.w - 1)) && !(te.h & (te.h - 1));
        texs[i].w = te.w; texs[i].h = te.h; texs[i].data = nullptr;
        texs[i].repeat = pow2;
        texs[i].bs = 0;
      }
      texCount = (int)h.texCount;
      for (int i = 0; i < texCount; ++i) {
        const int tw_ = texs[i].w, th_ = texs[i].h;
        const size_t lin = (size_t)tw_ * th_ * 2;
#if TEX_TILED
        // the file is row by row: read into a temporary buffer and rearrange into 4x4 blocks (padding = 0)
        const size_t bytes = texBytes(tw_, th_);
        // 32 B aligned: each 4x4 block (32 B) falls entirely within one cache line (unaligned it would cross 2 lines)
        texs[i].data = (uint16_t*)heap_caps_aligned_alloc(32, bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!texs[i].data) { errf("out of memory: texture (%u B)", (unsigned)bytes); f.close(); return false; }
        {
          Scoped sTmp;
          uint16_t* src = (uint16_t*)(sTmp.p = allocFast(lin, "texture (tmp)", false));
          if (!src || !readAll(f, src, lin)) { f.close(); return false; }
          memset(texs[i].data, 0, bytes);
          const int tpr_ = (tw_ + 3) >> 2;
          for (int y = 0; y < th_; ++y) {
            const int ro = (((y >> 2) * tpr_) << 4) + ((y & 3) << 2);
            const uint16_t* sr = src + (size_t)y * tw_;
            for (int x = 0; x < tw_; ++x) texs[i].data[ro + ((x >> 2) << 4) + (x & 3)] = sr[x];
          }
        }
#else
        texs[i].data = (uint16_t*)allocFast(lin, "texture", false);
        if (!texs[i].data || !readAll(f, texs[i].data, lin)) { f.close(); return false; }
#endif
      }
#if TEX_BAKE_ON
      // 2nd pass (after ALL originals are loaded): original -> generates the filtered version -> DELETES the original -> the model uses only the filtered one.
      // Does not filter textures used by a color-keyed meshlet (they stay original) or not used at all.
      {
        size_t bakedBytes = 0, freedBytes = 0; int baked = 0;
        for (int i = 0; i < texCount; ++i) {
          TexData& t = texs[i];
          if (!t.data || t.w <= 0 || t.h <= 0) continue;
          bool used = false, hasKey = false;
          for (int m = 0; m < mlCount; ++m) if (ml[m].tex == i) { used = true; if (ml[m].flags & RZM_KEY) { hasKey = true; break; } }
          if (!used || hasKey) continue;
          int bs0 = TEX_BAKE_SHIFT;                                  // adaptive factor: 32x32 -> 4x, 64x64 -> 4x, 128x128 -> 2x ...
          const int mx = t.w > t.h ? t.w : t.h;
          while (bs0 > 1 && (mx << bs0) > TEX_BAKE_MAX_DIM) --bs0;
          bool ok = false;
          for (int bs = bs0; bs >= 1 && !ok; --bs) {
            const size_t fb = texBytes(t.w << bs, t.h << bs);
            if (fb > (size_t)TEX_BAKE_MAX_BYTES) continue;
            if (heap_caps_get_free_size(MALLOC_CAP_SPIRAM) < fb + (size_t)TEX_BAKE_PSRAM_RESERVE) continue;
            uint16_t* nd = bakeFilteredTexture(t.data, t.w, t.h, t.repeat, bs);
            if (!nd) continue;
            freedBytes += texBytes(t.w, t.h);
            heap_caps_free(t.data);                                  // the original is gone: only the filtered one exists
            t.data = nd; t.bs = (uint8_t)bs; bakedBytes += fb; ++baked; ok = true;
          }
          if (!ok) Serial.printf("  WARN: texture %d (%dx%d): no PSRAM for the prebaked filter, keeping original (point sampling)\n", i, t.w, t.h);
        }
        Serial.printf("  filtered textures (baked): %d, %u B in PSRAM (originals discarded: %u B)\n", baked, (unsigned)bakedBytes, (unsigned)freedBytes);
      }
#endif
    }

    // skin block (bones, clips, keyframes): after the textures
    if (rawSk && !loadSkin(f)) { f.close(); return false; }
    if (rawSk && !buildSkinInfo()) { f.close(); return false; }   // bind boxes / rigid meshlets (needs vsk + boneCount)

    f.close();
    vertCount = (int)h.vertCount;
    triCount  = (int)(h.indexCount / 3);
    if (boneCount > 0) rebindPose();       // rest pose: positions vskin and the meshlet AABBs
    return true;
  }

  // ---------------------------------------------------------------------------------------------------------------
  //  Skinning + animation
  //  Per frame (only if the pose changed): local TRS of each bone (sampled from the clip, with crossfade) -> world matrix
  //  (hierarchy) -> pose = world * invBind (~10 bones: negligible) -> each vertex becomes the weighted sum of up to 4
  //  bones, written to vskin. The meshlet AABBs are recomputed along with it, so frustum culling and z-order remain
  //  exact in the current pose. The raster doesn't change: draw() only reads vdraw. Everything runs in the loop() flow, OUTSIDE the frame
  //  (both cores only read these buffers during renderScene), so there is no lock.
  // ---------------------------------------------------------------------------------------------------------------
  bool loadSkin(File &f) {
    RzSkinHdr sh;
    if (!readAll(f, &sh, sizeof(sh))) return false;
    if (sh.boneCount == 0 || sh.boneCount > MAX_BONES || sh.clipCount > MAX_CLIPS) {
      errf("invalid skeleton: %u bones (max %d), %u clips (max %d)", (unsigned)sh.boneCount, MAX_BONES,
           (unsigned)sh.clipCount, MAX_CLIPS);
      return false;
    }
    const int bc = (int)sh.boneCount;
    memcpy(rootM, sh.root, sizeof(rootM));

    bones = (SkBone*)allocFast(sizeof(SkBone) * (size_t)bc, "bones", false);
    if (!bones || !readAll(f, bones, sizeof(SkBone) * (size_t)bc)) return false;
    for (int i = 0; i < bc; ++i)
      if (bones[i].parent >= i) { errf("bone %d: parent (%d) must come before child", i, (int)bones[i].parent); return false; }

    animMem = (float*)allocFast(sizeof(float) * (size_t)bc * (10 * 3 + 12), "pose/anim", true);
    if (!animMem) return false;
    cur = animMem; from = cur + 10 * bc; out = from + 10 * bc; pose = out + 10 * bc;
    boneCount = bc;

    if (sh.clipCount) {
      clips = (AnimClip*)allocFast(sizeof(AnimClip) * (size_t)sh.clipCount, "clips", false);
      if (!clips) return false;
      size_t totalKeys = 0;
      for (int i = 0; i < (int)sh.clipCount; ++i) {
        RzClipEntry e;
        if (!readAll(f, &e, sizeof(e))) return false;
        if (e.nFrames == 0) { errf("clip %d with no keyframes", i); return false; }
        memcpy(clips[i].name, e.name, sizeof(e.name));
        clips[i].name[sizeof(clips[i].name) - 1] = 0;
        clips[i].nFrames = e.nFrames; clips[i].flags = e.flags; clips[i].duration = e.duration;
        clips[i].keys = nullptr;
        totalKeys += (size_t)e.nFrames * (size_t)bc;
      }
      keyPool = (AKey*)allocFast(totalKeys * sizeof(AKey), "keyframes", false);
      if (!keyPool || !readAll(f, keyPool, totalKeys * sizeof(AKey))) return false;
      AKey* p = keyPool;
      for (int i = 0; i < (int)sh.clipCount; ++i) { clips[i].keys = p; p += (size_t)clips[i].nFrames * (size_t)bc; }
      clipCount = (int)sh.clipCount;
    }
    Serial.printf("  skeleton: %d bones, %d clips\n", boneCount, clipCount);
    for (int i = 0; i < clipCount; ++i)
      Serial.printf("    [%d] %-19s %.2f s, %u frames\n", i, clips[i].name, (double)clips[i].duration, (unsigned)clips[i].nFrames);
    return true;
  }

  // ---- queries ----
  bool        skinned() const        { return boneCount > 0; }
  int         animCount() const      { return clipCount; }
  const char* animName(int i) const  { return (i >= 0 && i < clipCount) ? clips[i].name : nullptr; }
  float       animDuration(int i) const { return (i >= 0 && i < clipCount) ? clips[i].duration : 0.0f; }
  int         findAnim(const char* name) const {
    for (int i = 0; i < clipCount; ++i) if (strcmp(clips[i].name, name) == 0) return i;
    return -1;
  }
  bool  animPlaying() const  { return animPlay; }                       // false when a non-looping clip has reached the end
  int   currentAnim() const  { return animClip; }                       // -1 = none (after stopAnim)
  float animTime() const     { return animT; }

  // Plays clip `clip`. loop=false: freezes on the last frame and animPlaying() becomes false. speed < 0 plays backwards.
  // blendSec > 0: crossfade from the pose that was on screen (0 = hard cut). Call from outside a frame (e.g. setup/loop).
  bool playAnim(int clip, bool loop = true, float speed = 1.0f, float blendSec = 0.15f) {
    if (!pose || clip < 0 || clip >= clipCount) return false;
    if (blendSec > 0.0f) {
      memcpy(from, out, sizeof(float) * 10 * (size_t)boneCount);
      blending = true; blendT = 0.0f; blendDur = blendSec;
    } else {
      blending = false;
    }
    animClip = clip; animLoop = loop; animSpeed = speed; animPlay = true;
    animT = (speed < 0.0f) ? clips[clip].duration : 0.0f;
    sampleClip(clips[clip], animT, cur);
    return true;
  }
  bool playAnim(const char* name, bool loop = true, float speed = 1.0f, float blendSec = 0.15f) {
    return playAnim(findAnim(name), loop, speed, blendSec);
  }

  // Stops the animation. resetPose=true returns to bind pose (the .glb rest pose); false freezes at the current pose.
  void stopAnim(bool resetPose = true) {
    animPlay = false; blending = false; animClip = -1; animT = 0.0f;
    if (resetPose) rebindPose();
  }

  // Advances the animation clock by dt seconds and, if anything changed, redoes the pose and vertices. Zero cost when everything is still.
  // Call once per frame BEFORE renderScene() (e.g. in loop(), right after computing dt).
  void updateAnim(float dt) {
    if (!pose || (!animPlay && !blending && !poseDirty)) return;
    const int n = 10 * boneCount;
    const bool wasPlaying = animPlay;
    // 1) clock (cheap): always advances, even with the instance hidden
    if (animPlay) {
      const AnimClip& c = clips[animClip];
      const float d = c.duration;
      animT += dt * animSpeed;
      if (d <= 0.0f) {                                   // 1-frame clip: fixed pose
        animT = 0.0f; animPlay = false;
      } else if (animLoop) {
        if (animT >= d || animT < 0.0f) { animT = fmodf(animT, d); if (animT < 0.0f) animT += d; }
      } else if (animSpeed >= 0.0f ? (animT >= d) : (animT <= 0.0f)) {
        animT = (animSpeed >= 0.0f) ? d : 0.0f; animPlay = false;   // end: holds the last frame
      }
    }
    if (blending) blendT += dt;

    // 2) hidden instance: nothing will be drawn, so postpone sampling + pose + AABBs (the expensive part) until it is visible again
    if (!isVisible) { poseDirty = true; return; }

    // 3) sampling + blending + pose
    if ((wasPlaying || poseDirty) && animClip >= 0) sampleClip(clips[animClip], animT, cur);
    if (blending) {
      const float a = (blendDur > 0.0f) ? blendT / blendDur : 1.0f;
      if (a >= 1.0f) { blending = false; memcpy(out, cur, sizeof(float) * (size_t)n); }
      else blendLocal(a);
    } else {
      memcpy(out, cur, sizeof(float) * (size_t)n);
    }
    applyPose();
  }

  // returns to bind pose (the skeleton's rest TRS) and updates vertices/AABBs
  void rebindPose() {
    if (!pose) return;
    for (int b = 0; b < boneCount; ++b) {
      float* L = cur + 10 * b;
      memcpy(L,     bones[b].t, 3 * sizeof(float));
      memcpy(L + 3, bones[b].q, 4 * sizeof(float));
      memcpy(L + 7, bones[b].s, 3 * sizeof(float));
    }
    memcpy(out,  cur, sizeof(float) * 10 * (size_t)boneCount);
    memcpy(from, cur, sizeof(float) * 10 * (size_t)boneCount);
    applyPose();
  }

  // samples the clip at time t (s): lerp between 2 neighboring frames (t, s: lerp; q: nlerp along the short path)
  void sampleClip(const AnimClip& c, float t, float* o) const {
    const int bc = boneCount;
    int f0 = 0, f1 = 0;
    float a = 0.0f;
    if (c.nFrames > 1 && c.duration > 0.0f) {
      float fr = t * (float)(c.nFrames - 1) / c.duration;
      if (fr < 0.0f) fr = 0.0f;
      f0 = (int)fr; a = fr - (float)f0;
      if (f0 >= (int)c.nFrames - 1) { f0 = (int)c.nFrames - 1; f1 = f0; a = 0.0f; }
      else f1 = f0 + 1;
    }
    const AKey* k0 = c.keys + (size_t)f0 * bc;
    const AKey* k1 = c.keys + (size_t)f1 * bc;
    const float qs = 1.0f / 32767.0f;
    for (int b = 0; b < bc; ++b) {
      const AKey &A = k0[b], &B = k1[b];
      float* O = o + 10 * b;
      for (int k = 0; k < 3; ++k) O[k] = A.t[k] + (B.t[k] - A.t[k]) * a;
      float qa[4], qb[4], d = 0.0f;
      for (int k = 0; k < 4; ++k) { qa[k] = (float)A.q[k] * qs; qb[k] = (float)B.q[k] * qs; d += qa[k] * qb[k]; }
      const float sg = (d < 0.0f) ? -1.0f : 1.0f, wa = 1.0f - a, wb = sg * a;
      for (int k = 0; k < 4; ++k) O[3 + k] = qa[k] * wa + qb[k] * wb;
      qnorm4(O + 3);
      for (int k = 0; k < 3; ++k) O[7 + k] = A.s[k] + (B.s[k] - A.s[k]) * a;
    }
  }

  // out = blend(from, cur, a) bone by bone
  void blendLocal(float a) {
    for (int b = 0; b < boneCount; ++b) {
      const float *A = from + 10 * b, *B = cur + 10 * b;
      float* O = out + 10 * b;
      for (int k = 0; k < 3; ++k) { O[k] = A[k] + (B[k] - A[k]) * a; O[7 + k] = A[7 + k] + (B[7 + k] - A[7 + k]) * a; }
      const float d = A[3]*B[3] + A[4]*B[4] + A[5]*B[5] + A[6]*B[6];
      const float sg = (d < 0.0f) ? -1.0f : 1.0f;
      for (int k = 0; k < 4; ++k) O[3 + k] = A[3 + k] * (1.0f - a) + sg * B[3 + k] * a;
      qnorm4(O + 3);
    }
  }

  // local TRS (out) -> pose matrices
  void buildPose() {
    for (int b = 0; b < boneCount; ++b) {
      const float* L = out + 10 * b;
      const float x = L[3], y = L[4], z = L[5], w = L[6];
      const float xx = x*x, yy = y*y, zz = z*z, xy = x*y, xz = x*z, yz = y*z, wx = w*x, wy = w*y, wz = w*z;
      const float sx = L[7], sy = L[8], sz = L[9];
      float m[12];
      m[0] = (1.0f - 2.0f*(yy + zz)) * sx; m[1] = 2.0f*(xy - wz) * sy;          m[2]  = 2.0f*(xz + wy) * sz;          m[3]  = L[0];
      m[4] = 2.0f*(xy + wz) * sx;          m[5] = (1.0f - 2.0f*(xx + zz)) * sy; m[6]  = 2.0f*(yz - wx) * sz;          m[7]  = L[1];
      m[8] = 2.0f*(xz - wy) * sx;          m[9] = 2.0f*(yz + wx) * sy;          m[10] = (1.0f - 2.0f*(xx + yy)) * sz; m[11] = L[2];
      const float* P = (bones[b].parent >= 0) ? gWorld[bones[b].parent] : rootM;
      mul34(P, m, gWorld[b]);
      mul34(gWorld[b], bones[b].inv, pose + 12 * b);
    }
  }

  // @@SKIN_CLASS_BEGIN
  // ---- LAZY per-meshlet skinning ----
  // Before: on each new pose ALL vertices (visible or not) were skinned, on a single core, and each meshlet's AABB came from
  // 6 comparisons per vertex. Now:
  //  1) applyPose() only builds the matrices (few bones) and each meshlet's conservative AABB from the bind boxes
  //     (updateSkinBounds): frustum/z-order/Hi-Z already work without any skinned vertex;
  //  2) prepare() counts how many VISIBLE meshlets have stale vskin (mlVer != poseVer);
  //  3) the skinning phase (r3dRenderTo) splits those meshlets between the 2 cores BEFORE the bands (skinMeshlet).
  // An off-screen meshlet / one from another model costs nothing; a still pose costs nothing.
  bool buildSkinInfo() {
    if (!vsk || boneCount <= 0 || mlCount <= 0) return true;
    const int n = mlCount;
    skm   = (SkMl*)    allocFast(sizeof(SkMl) * (size_t)n,      "skin meshlets", false);
    mlVer = (uint32_t*)allocFast(sizeof(uint32_t) * (size_t)n,  "skin version",   false);
    if (!skm || !mlVer) return false;
    memset(mlVer, 0, sizeof(uint32_t) * (size_t)n);
    uint64_t* masks = (uint64_t*)allocFast(sizeof(uint64_t) * (size_t)n, "skin masks (tmp)", false);
    if (!masks) return false;
    uint32_t totalBoxes = 0;
    for (int i = 0; i < n; ++i) {                       // step 1: normalize weights, bind box, classify
      const Meshlet& s = ml[i];
      const Vtx* src = vpool + s.vOff;
      uint8_t* sk = vsk + 8 * (size_t)s.vOff;
      float mn[3] = { 1e30f, 1e30f, 1e30f }, mx[3] = { -1e30f, -1e30f, -1e30f };
      uint64_t mask = 0;
      int code = -1;                                     // -1 empty | 0..254 rigid on the bone | 255 all static | -2 mixed
      for (int j = 0; j < s.nv; ++j, sk += 8) {
        normalizeSkinWeights(sk, boneCount);
        const Vtx& p = src[j];
        if (p.x < mn[0]) mn[0] = p.x;
        if (p.x > mx[0]) mx[0] = p.x;
        if (p.y < mn[1]) mn[1] = p.y;
        if (p.y > mx[1]) mx[1] = p.y;
        if (p.z < mn[2]) mn[2] = p.z;
        if (p.z > mx[2]) mx[2] = p.z;
        int c;
        if (!sk[4])             { c = 255; mask |= 1ull << MAX_BONES; }
        else if (sk[4] == 255)  { c = sk[0]; mask |= 1ull << sk[0]; }
        else { c = -2; for (int k = 0; k < 4; ++k) if (sk[4 + k]) mask |= 1ull << sk[k]; }
        if (code == -1) code = c; else if (code != c) code = -2;
      }
      SkMl& k = skm[i];
      for (int a = 0; a < 3; ++a) { k.bc[a] = 0.5f * (mn[a] + mx[a]); k.bh[a] = 0.5f * (mx[a] - mn[a]); }
      k.rigid = (code >= 0) ? 1 : 0;
      k.bone  = (code >= 0) ? (uint8_t)code : 0;
      k.nb    = k.rigid ? 0 : (uint16_t)__builtin_popcountll(mask);
      k.boxOff = totalBoxes;
      masks[i] = mask;
      totalBoxes += k.nb;
    }
    if (totalBoxes) {
      skBoxes = (SkBox*)allocFast(sizeof(SkBox) * (size_t)totalBoxes, "skin boxes", false);
      if (!skBoxes) { heap_caps_free(masks); return false; }
    }
    for (int i = 0; i < n; ++i) {                       // step 2: one bind box per bone, only for mixed meshlets
      const SkMl& k = skm[i];
      if (k.rigid) continue;
      const Meshlet& s = ml[i];
      const Vtx* src = vpool + s.vOff;
      const uint8_t* sk = vsk + 8 * (size_t)s.vOff;
      float bmn[MAX_BONES + 1][3], bmx[MAX_BONES + 1][3];
      for (int b = 0; b <= MAX_BONES; ++b) for (int a = 0; a < 3; ++a) { bmn[b][a] = 1e30f; bmx[b][a] = -1e30f; }
      for (int j = 0; j < s.nv; ++j, sk += 8) {
        const Vtx& p = src[j];
        const float v[3] = { p.x, p.y, p.z };
        for (int q = 0; q < 4; ++q) {
          int slot;
          if (!sk[4]) { if (q) break; slot = MAX_BONES; }
          else { if (!sk[4 + q]) break; slot = sk[q]; }
          for (int a = 0; a < 3; ++a) { if (v[a] < bmn[slot][a]) bmn[slot][a] = v[a]; if (v[a] > bmx[slot][a]) bmx[slot][a] = v[a]; }
        }
      }
      SkBox* o = skBoxes + k.boxOff;
      for (int b = 0; b <= MAX_BONES; ++b) {
        if (!((masks[i] >> b) & 1ull)) continue;
        for (int a = 0; a < 3; ++a) { o->c[a] = 0.5f * (bmn[b][a] + bmx[b][a]); o->h[a] = 0.5f * (bmx[b][a] - bmn[b][a]); }
        o->bone = (b == MAX_BONES) ? 255 : (uint8_t)b;
        o->pad[0] = o->pad[1] = o->pad[2] = 0;
        ++o;
      }
    }
    heap_caps_free(masks);
    int rig = 0; for (int i = 0; i < n; ++i) rig += skm[i].rigid;
    Serial.printf("  skin: %d of %d meshlets rigid (weightless skinning + backface cone), %u per-bone boxes\n", rig, n, (unsigned)totalBoxes);
    return true;
  }

  // conservative AABB of each meshlet in the current pose, WITHOUT looking at vertices (see the SkMl comment).
  void updateSkinBounds() {
    if (!skm || !pose) return;
    for (int i = 0; i < mlCount; ++i) {
      const SkMl& k = skm[i];
      Meshlet& s = ml[i];
      if (k.rigid) {
        if (k.bone == 255) { for (int a = 0; a < 3; ++a) { s.c[a] = k.bc[a]; s.h[a] = k.bh[a]; } }
        else skXformBox(pose + 12 * (size_t)k.bone, k.bc, k.bh, s.c, s.h);
        continue;
      }
      float mn[3] = { 1e30f, 1e30f, 1e30f }, mx[3] = { -1e30f, -1e30f, -1e30f };
      const SkBox* bx = skBoxes + k.boxOff;
      for (int e = 0; e < (int)k.nb; ++e, ++bx) {
        float c[3], h[3];
        if (bx->bone == 255) { for (int a = 0; a < 3; ++a) { c[a] = bx->c[a]; h[a] = bx->h[a]; } }
        else skXformBox(pose + 12 * (size_t)bx->bone, bx->c, bx->h, c, h);
        for (int a = 0; a < 3; ++a) {
          const float lo = c[a] - h[a], hi = c[a] + h[a];
          if (lo < mn[a]) mn[a] = lo;
          if (hi > mx[a]) mx[a] = hi;
        }
      }
      for (int a = 0; a < 3; ++a) { s.c[a] = 0.5f * (mn[a] + mx[a]); s.h[a] = 0.5f * (mx[a] - mn[a]); }
    }
  }

  void applyPose() {
    poseDirty = false;
    buildPose();
    updateSkinBounds();
    if (++poseVer == 0) { poseVer = 1; if (mlVer) memset(mlVer, 0, sizeof(uint32_t) * (size_t)mlCount); }
    boundsDirty = true;      // meshlet AABBs changed => the model AABB too
  }

  void skinMeshlet(int id);                              // defined after the class (IRAM, see Model::draw)
  // item `vi` of the visible list: skins the meshlet if its vskin is stale. Called by both cores (each meshlet by only 1).
  void skinVisible(int vi) {
    const int id = vis[vi] & 0x7FFF;
    if (mlVer[id] != poseVer) skinMeshlet(id);
  }
  // @@SKIN_CLASS_END

  // model AABB = union of the meshlet AABBs (1 pass over the headers; only runs again if the pose changed)
  void computeBounds() {
    float mn[3] = { 1e30f, 1e30f, 1e30f }, mx[3] = { -1e30f, -1e30f, -1e30f };
    for (int i = 0; i < mlCount; ++i) {
      const Meshlet& s = ml[i];
      for (int a = 0; a < 3; ++a) {
        const float lo = s.c[a] - s.h[a], hi = s.c[a] + s.h[a];
        if (lo < mn[a]) mn[a] = lo;
        if (hi > mx[a]) mx[a] = hi;
      }
    }
    for (int a = 0; a < 3; ++a) { bc[a] = 0.5f * (mn[a] + mx[a]); bh[a] = 0.5f * (mx[a] - mn[a]); }
    boundsDirty = false;
  }


  Mat4 getModelMatrix() const {
    // = T * Rz * Ry * Rx * S, expanded by hand (before: 6 4x4 matMul + 3 rotation matrices per model per frame)
    const float cx = cosf(rotation.x), sx = sinf(rotation.x);
    const float cy = cosf(rotation.y), sy = sinf(rotation.y);
    const float cz = cosf(rotation.z), sz = sinf(rotation.z);
    const float r00 = cz * cy,  r01 = cz * sy * sx - sz * cx,  r02 = cz * sy * cx + sz * sx;
    const float r10 = sz * cy,  r11 = sz * sy * sx + cz * cx,  r12 = sz * sy * cx - cz * sx;
    const float r20 = -sy,      r21 = cy * sx,                 r22 = cy * cx;
    Mat4 M;
    M.m[0][0] = r00 * scale.x; M.m[0][1] = r01 * scale.y; M.m[0][2] = r02 * scale.z; M.m[0][3] = position.x;
    M.m[1][0] = r10 * scale.x; M.m[1][1] = r11 * scale.y; M.m[1][2] = r12 * scale.z; M.m[1][3] = position.y;
    M.m[2][0] = r20 * scale.x; M.m[2][1] = r21 * scale.y; M.m[2][2] = r22 * scale.z; M.m[2][3] = position.z;
    M.m[3][0] = 0.0f; M.m[3][1] = 0.0f; M.m[3][2] = 0.0f; M.m[3][3] = 1.0f;
    return M;
  }

  // SERIAL step of the master (before releasing the bands): discards meshlets outside the frustum, sorts front->back
  // and publishes the `vis` list. Both cores only READ `vis`; each band still does its own row test.
  // Front->back = early-z: what comes behind fails the z test without sampling texture.
  // The headers (PSRAM) are read ONCE, sequentially; the sort and building `vis` only touch small arrays
  // (internal RAM, see promoteFrameData). Insertion sort over the previous frame's order (~O(n)); with a shift
  // budget: if exceeded (camera "teleported"), falls back to std::sort.
  // Extras (all with a switch in gOpt):
  //  - MODEL cull: model AABB against the frustum before looking at any meshlet;
  //  - far: discards meshlets beyond farW (farW <= 0 or gOpt.farCull = false disables);
  //  - normal cone: if ALL faces of the meshlet face away from the camera, the whole meshlet is gone (not even 1 vertex is projected).
  void prepare(const Mat4 &MVP, float nearW, float farW = 0.0f) {
    visCount = 0;
    skinPending = 0;
    if (mlCount <= 0 || !vis || !vflag) return;
    const float (*M)[4] = MVP.m;
    const bool doSort = (ML_SORT != 0) && order && skey && mlCount > 1;
    R3DStats* const sp = &gStat[2];
    (void)sp;

    // frustum planes in the form p·(x,y,z,1) >= 0 (= inside): left, right, bottom, top, near
    float P[5][4], A[5][3];
    for (int k = 0; k < 4; ++k) {
      P[0][k] = M[3][k] + M[0][k];
      P[1][k] = M[3][k] - M[0][k];
      P[2][k] = M[3][k] + M[1][k];
      P[3][k] = M[3][k] - M[1][k];
      P[4][k] = M[3][k];
    }
    P[4][3] -= nearW;
    for (int p = 0; p < 5; ++p) for (int k = 0; k < 3; ++k) A[p][k] = fabsf(P[p][k]);

    const bool farOn = gOpt.farCull && farW > 0.0f;
    const float aw0 = fabsf(M[3][0]), aw1 = fabsf(M[3][1]), aw2 = fabsf(M[3][2]);

    // ---- whole-model cull ----
    if (gOpt.modelCull) {
      if (boundsDirty) computeBounds();
      bool out = false;
      for (int p = 0; p < 5 && !out; ++p) {
        const float d = P[p][0]*bc[0] + P[p][1]*bc[1] + P[p][2]*bc[2] + P[p][3];
        const float e = A[p][0]*bh[0] + A[p][1]*bh[1] + A[p][2]*bh[2];
        if (d + e < 0.0f) out = true;
      }
      if (!out && farOn) {
        const float wc = M[3][0]*bc[0] + M[3][1]*bc[1] + M[3][2]*bc[2] + M[3][3];
        if (farW - wc + (aw0*bh[0] + aw1*bh[1] + aw2*bh[2]) < 0.0f) out = true;
      }
      if (out) { R3D_STAT(sp, model); return; }
    }

    // ---- block backface: camera position in model space, from the MVP ----
    // The camera is the point the MVP sends to x=y=w=0: null vector of rows X, Y, W (cofactors). The sign of e[3] carries the
    // projection "handedness" (includes negative scale/mirroring in the model): screen area > 0  <=>  sign(e3) * n·(A - camera) > 0
    // (n = (B-A)x(C-A), A = triangle vertex). Verified numerically (20 thousand random triangles/cameras/models).
    const bool noDbl = ignoreDouble();
    bool coneOn = gOpt.cone && cull != CULL_NONE;   // skinned: only RIGID meshlets use the cone (camera in bone space)
    float eye[3] = { 0, 0, 0 }, coneSgn = 0.0f;
    if (coneOn) {
      const float* X = M[0]; const float* Y = M[1]; const float* W = M[3];
      #define DET3(a0,a1,a2,b0,b1,b2,c0,c1,c2) ((a0)*((b1)*(c2)-(b2)*(c1)) - (a1)*((b0)*(c2)-(b2)*(c0)) + (a2)*((b0)*(c1)-(b1)*(c0)))
      const float e0 =  DET3(X[1],X[2],X[3], Y[1],Y[2],Y[3], W[1],W[2],W[3]);
      const float e1 = -DET3(X[0],X[2],X[3], Y[0],Y[2],Y[3], W[0],W[2],W[3]);
      const float e2 =  DET3(X[0],X[1],X[3], Y[0],Y[1],Y[3], W[0],W[1],W[3]);
      const float e3 = -DET3(X[0],X[1],X[2], Y[0],Y[1],Y[2], W[0],W[1],W[2]);
      #undef DET3
      if (fabsf(e3) < 1e-12f) {
        coneOn = false;
      } else {
        const float ie = 1.0f / e3;
        eye[0] = e0 * ie; eye[1] = e1 * ie; eye[2] = e2 * ie;
        const float q = (e3 > 0.0f) ? 1.0f : -1.0f;
        // culled <=> (POS mode: q*t > 0 ; NEG mode: q*t < 0), t = n·(A - camera). The cone tests "t has sign coneSgn for all faces"
        coneSgn = ((cull == CULL_POS_AREA) ? q : -q) * (1.0f / 127.0f);
      }
    }
    const bool skCone = coneOn && skm && pose && boneCount > 0;
    if (skCone) skBoneEyes(pose, boneCount, eye, coneSgn, gBoneEye);

    // sequential pass: depth key + frustum test of each meshlet
    for (int i = 0; i < mlCount; ++i) {
      const Meshlet &s = ml[i];
      if (doSort) skey[i] = M[3][0]*s.c[0] + M[3][1]*s.c[1] + M[3][2]*s.c[2] + M[3][3];   // w = view depth
      R3D_STAT(sp, ml);
      // AABB outside a plane <=> the LARGEST value of p·X in the box is < 0 (= all 8 corners outside the same plane)
      uint8_t f = 1;
      float dN = 0.0f, eN = 0.0f;
      for (int p = 0; p < 5; ++p) {
        const float d = P[p][0]*s.c[0] + P[p][1]*s.c[1] + P[p][2]*s.c[2] + P[p][3];
        const float e = A[p][0]*s.h[0] + A[p][1]*s.h[1] + A[p][2]*s.h[2];
        if (d + e < 0.0f) { f = 0; break; }
        dN = d; eN = e;                         // on the last step (p=4) these are the near plane values
      }
      if (!f) { R3D_STAT(sp, frustum); vflag[i] = 0; continue; }
      if (farOn) {
        const float wc = M[3][0]*s.c[0] + M[3][1]*s.c[1] + M[3][2]*s.c[2] + M[3][3];
        if (farW - wc + (aw0*s.h[0] + aw1*s.h[1] + aw2*s.h[2]) < 0.0f) { R3D_STAT(sp, frustum); vflag[i] = 0; continue; }
      }
      if (coneOn && s.cc < 255 && (noDbl || !(s.flags & RZM_DOUBLE))) {
        // all backfaces <=> dot(v, axis) >= cutoff*|v| + radius   (v = center - camera; radius = sum of half-extents, >= sphere)
        if (!skCone) {
          if (coneBackfacing(s.ca, s.cc, s.c, s.h, eye[0], eye[1], eye[2], coneSgn)) { R3D_STAT(sp, cone); vflag[i] = 0; continue; }
        } else {
          const SkMl& k = skm[i];                  // skinned: rigid meshlet only; the cone lives in bind pose => camera in bone space
          if (k.rigid) {
            if (k.bone == 255) {
              if (coneBackfacing(s.ca, s.cc, k.bc, k.bh, eye[0], eye[1], eye[2], coneSgn)) { R3D_STAT(sp, cone); vflag[i] = 0; continue; }
            } else {
              const float* be = gBoneEye[k.bone];
              if (be[3] != 0.0f && coneBackfacing(s.ca, s.cc, k.bc, k.bh, be[0], be[1], be[2], be[3])) { R3D_STAT(sp, cone); vflag[i] = 0; continue; }
            }
          }
        }
      }
      if ((dN - eN) >= 0.0f) f = 2;             // SMALLEST w in the box >= near: the box projection is reliable
      vflag[i] = f;
    }

    if (doSort) {
      int budget = 16 * mlCount;
      bool bail = false;
      for (int i = 1; i < mlCount && !bail; ++i) {
        const uint16_t o = order[i];
        const float k = skey[o];
        int j = i - 1;
        while (j >= 0 && skey[order[j]] > k) {
          order[j + 1] = order[j]; --j;
          if (--budget < 0) { bail = true; break; }
        }
        order[j + 1] = o;
      }
      if (bail) {
        const float* kk = skey;
        std::sort(order, order + mlCount, [kk](uint16_t a, uint16_t b) { return kk[a] < kk[b]; });
      }
    }

    int n = 0, stale = 0;
    const uint32_t* const mv = mlVer;             // nullptr => static model
    for (int i = 0; i < mlCount; ++i) {
      const int id = order ? order[i] : i;
      const uint8_t f = vflag[id];
      if (f) {
        vis[n++] = (uint16_t)(id | (f == 2 ? 0x8000 : 0));
        if (mv && mv[id] != poseVer) ++stale;
      }
    }
    visCount = n;
    skinPending = stale;
  }

  // After the big buffers (z, colors, DMA) and the tasks exist: moves to internal RAM the arrays that the
  // master and the bands touch all the time (small), if there is room. Call once per model, in setup().
  void promoteFrameData() {
    if (mlCount <= 0) return;
#if MODEL_FORCE_PSRAM
    Serial.printf("  per-frame arrays (%d meshlets) + skin vertices (%d): PSRAM (MODEL_FORCE_PSRAM)\n", mlCount, poolV);
    return;
#endif
    const size_t n = (size_t)mlCount;
    uint16_t* v0 = vis;
    vflag = (uint8_t*) moveInternal(vflag, n);
    vis   = (uint16_t*)moveInternal(vis,   2 * n);
    if (order && skey) {
      order = (uint16_t*)moveInternal(order, 2 * n);
      skey  = (float*)   moveInternal(skey,  4 * n);
    }
    Serial.printf("  per-frame arrays (%u meshlets): %s\n", (unsigned)n, (vis != v0) ? "internal RAM" : "PSRAM (no space)");
    if (vskin && poolV > 0) {                       // skinned vertices: read by all bands every frame
      Vtx* v1 = vskin;
      vskin = (Vtx*)moveInternal(vskin, sizeof(Vtx) * (size_t)poolV);
      vdraw = vskin;
      Serial.printf("  skin vertices (%d): %s\n", poolV, (vskin != v1) ? "internal RAM" : "PSRAM");
    }
  }

  // Moves textures to internal RAM, from the "densest" (triangles using it / bytes) to the least, while
  // PROMOTE_RESERVE remains. The PSRAM data cache is small; a texture in internal RAM suffers no misses.
  void promoteTextures() {
#if !PROMOTE_TEXTURES
    Serial.printf("  textures: all in PSRAM (%d)\n", texCount);
    return;                       // disabled: textures stay in PSRAM
#endif
    if (!texs || texCount <= 0 || mlCount <= 0) return;
    uint32_t* use = (uint32_t*)heap_caps_malloc(sizeof(uint32_t) * (size_t)texCount, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!use) return;
    memset(use, 0, sizeof(uint32_t) * (size_t)texCount);
    for (int i = 0; i < mlCount; ++i) if (ml[i].tex >= 0 && ml[i].tex < texCount) use[ml[i].tex] += ml[i].nt;
    int moved = 0; size_t movedBytes = 0;
    for (;;) {
      int best = -1; float bestScore = 0.0f;
      for (int i = 0; i < texCount; ++i) {
        if (!use[i] || !texs[i].data) continue;
        const size_t hb = texBytes(texs[i].w << texs[i].bs, texs[i].h << texs[i].bs);   // actual size (filtered = larger)
        const float sc = (float)use[i] / (float)hb;
        if (sc > bestScore) { bestScore = sc; best = i; }
      }
      if (best < 0) break;
      uint16_t*& blk = texs[best].data;
      const size_t bytes = texBytes(texs[best].w << texs[best].bs, texs[best].h << texs[best].bs);
      use[best] = 0;                                   // don't try again, whether it fits or not
      uint16_t* q = (uint16_t*)moveInternal(blk, bytes);
      if (q != blk) { blk = q; ++moved; movedBytes += bytes; }
    }
    heap_caps_free(use);
    Serial.printf("  textures in internal RAM: %d of %d (%u B)\n", moved, texCount, (unsigned)movedBytes);
  }

  // defined AFTER the class: a member function defined inside the class is implicitly inline (COMDAT section) and, in IRAM,
  // the linker places the float literals AFTER the code => "dangerous relocation: l32r: literal placed after use".
  void draw(const Mat4 &MVP, const Target &T) const;
};

// @@SKIN_OUTCLASS_BEGIN
// Skins ONE meshlet (positions only; vskin's u,v stay). Outside the class for the same reason as draw(): code in IRAM.
//  - static rigid: nothing to do (vskin already has the bind pose);
//  - rigid on one bone: 1 matrix in registers for the whole meshlet, no weight read;
//  - mixed: per vertex, path for 0 / 1 / 2..4 influences (most vertices of a character have 1 or 2).
void HOT Model::skinMeshlet(int id) {
  const SkMl& k = skm[id];
  if (k.rigid && k.bone == 255) { mlVer[id] = poseVer; return; }
  const Meshlet& s = ml[id];
  const Vtx* __restrict src = vpool + s.vOff;
  Vtx* __restrict dst = vskin + s.vOff;
  const int nv = s.nv;
  if (k.rigid) {
    const float* P = pose + 12 * (size_t)k.bone;
    const float p0 = P[0], p1 = P[1], p2 = P[2],  p3 = P[3];
    const float p4 = P[4], p5 = P[5], p6 = P[6],  p7 = P[7];
    const float p8 = P[8], p9 = P[9], p10 = P[10], p11 = P[11];
    for (int j = 0; j < nv; ++j) {
      const float x = src[j].x, y = src[j].y, z = src[j].z;
      dst[j].x = p0*x + p1*y + p2*z  + p3;
      dst[j].y = p4*x + p5*y + p6*z  + p7;
      dst[j].z = p8*x + p9*y + p10*z + p11;
    }
  } else {
    const uint8_t* sk = vsk + 8 * (size_t)s.vOff;
    const float k255 = 1.0f / 255.0f;
    for (int j = 0; j < nv; ++j, sk += 8) {
      const float x = src[j].x, y = src[j].y, z = src[j].z;
      const unsigned w0 = sk[4];
      if (!w0) { dst[j].x = x; dst[j].y = y; dst[j].z = z; continue; }     // static vertex
      const float* P = pose + 12 * (size_t)sk[0];                           // bone indices already validated in buildSkinInfo
      float ox, oy, oz;
      if (w0 == 255) {                                                      // 1 influence: no multiplication by weight
        ox = P[0]*x + P[1]*y + P[2]*z  + P[3];
        oy = P[4]*x + P[5]*y + P[6]*z  + P[7];
        oz = P[8]*x + P[9]*y + P[10]*z + P[11];
      } else if (!sk[6]) {                                                  // 2 influences (most common case at joints): lerp, no loop
        const float* Q = pose + 12 * (size_t)sk[1];                         // weights sum to 255 (normalizeSkinWeights) => w1 = 1 - w0
        const float w = (float)w0 * k255;
        const float qx = Q[0]*x + Q[1]*y + Q[2]*z  + Q[3];
        const float qy = Q[4]*x + Q[5]*y + Q[6]*z  + Q[7];
        const float qz = Q[8]*x + Q[9]*y + Q[10]*z + Q[11];
        ox = qx + w * ((P[0]*x + P[1]*y + P[2]*z  + P[3]) - qx);
        oy = qy + w * ((P[4]*x + P[5]*y + P[6]*z  + P[7]) - qy);
        oz = qz + w * ((P[8]*x + P[9]*y + P[10]*z + P[11]) - qz);
      } else {
        const float w = (float)w0 * k255;
        ox = w * (P[0]*x + P[1]*y + P[2]*z  + P[3]);
        oy = w * (P[4]*x + P[5]*y + P[6]*z  + P[7]);
        oz = w * (P[8]*x + P[9]*y + P[10]*z + P[11]);
        for (int q = 1; q < 4; ++q) {                                       // zero weights are already packed at the end
          const unsigned wt = sk[4 + q];
          if (!wt) break;
          const float* Q = pose + 12 * (size_t)sk[q];
          const float ww = (float)wt * k255;
          ox += ww * (Q[0]*x + Q[1]*y + Q[2]*z  + Q[3]);
          oy += ww * (Q[4]*x + Q[5]*y + Q[6]*z  + Q[7]);
          oz += ww * (Q[8]*x + Q[9]*y + Q[10]*z + Q[11]);
        }
      }
      dst[j].x = ox; dst[j].y = oy; dst[j].z = oz;
    }
  }
  mlVer[id] = poseVer;
}
// @@SKIN_OUTCLASS_END

void HOT Model::draw(const Mat4 &MVP, const Target &T) const
  {
    if (visCount <= 0 || !ml) return;

    const float fW = (float)T.W, fH = (float)T.H;
    const float halfW = fW * 0.5f, halfH = fH * 0.5f;
    const float fy0 = (float)T.y0, fy1 = (float)T.y1;
    SV *sv = T.sv;
    uint8_t *oc = T.oc;
    const float (*M)[4] = MVP.m;
    const float nearW = T.nearW;

    // "above the band" / "below the band" planes (1 row margin). A point with w>0 is on row
    // syc = (0.5 - cy/w*0.5)*H; syc >= fy1+1  <=>  cy - kb*w <= 0 ;  syc < fy0-1  <=>  cy - ka*w > 0.
    const float ka = 1.0f - 2.0f * (fy0 - 1.0f) / fH;
    const float kb = 1.0f - 2.0f * (fy1 + 1.0f) / fH;
    float pa[4], pb[4];
    for (int k = 0; k < 4; ++k) { pa[k] = M[1][k] - ka * M[3][k]; pb[k] = M[1][k] - kb * M[3][k]; }
    const float apa0 = fabsf(pa[0]), apa1 = fabsf(pa[1]), apa2 = fabsf(pa[2]);
    const float apb0 = fabsf(pb[0]), apb1 = fabsf(pb[1]), apb2 = fabsf(pb[2]);

    // Hi-Z: what previous models (and meshlets closer than this one) already wrote in the band becomes an occluder
    HiZ* const hzs = T.hz;
    R3DStats* const st = T.st;
    (void)st;
    const bool hizTri = hzs && gOpt.hizTri;
    const bool noDbl = ignoreDouble();
    const bool smallOn = gOpt.smallCull;
    if (hzs && hzs->since >= 4) { hizBuild(T, *hzs); R3D_STAT(st, hizBuild); }

    // whole model behind what has already been drawn in this band (e.g. scenery/sky behind a large character): skip everything
    if (hzs && hzs->valid && !boundsDirty) {
      float mx0, mx1, my0, my1, mw;
      if (boxRect(M, bc, bh, fW, fH, mx0, mx1, my0, my1, mw) && mw >= nearW) {
        const int zmax = (int)(rcpf(mw) * T.depthScale) + HIZ_MARGIN;
        if (hizHidden(*hzs, T.W, mx0, mx1, my0, my1, zmax)) { hzs->hits++; R3D_STAT(st, hizMl); return; }
      }
    }

    for (int vi = 0; vi < visCount; ++vi) {
      const uint16_t e = vis[vi];
      const Meshlet &s = ml[e & 0x7FFF];

      // ---- discards the meshlet if its projection doesn't touch this caller's row band ----
      if (e & 0x8000) {
        const float cx = s.c[0], cy = s.c[1], cz = s.c[2], hx = s.h[0], hy = s.h[1], hz = s.h[2];
        const float da = pa[0]*cx + pa[1]*cy + pa[2]*cz + pa[3];
        if (da - (apa0*hx + apa1*hy + apa2*hz) > 0.0f) continue;     // all above
        const float db = pb[0]*cx + pb[1]*cy + pb[2]*cz + pb[3];
        if (db + (apb0*hx + apb1*hy + apb2*hz) <= 0.0f) continue;    // all below
      }

      // ---- whole-meshlet occlusion (Hi-Z) / tiny meshlet ----
      if (hzs && hzs->since >= hzs->refresh) { hizBuild(T, *hzs); R3D_STAT(st, hizBuild); }
      if ((e & 0x8000) && ((hzs && hzs->valid) || smallOn)) {
        float rx0, rx1, ry0, ry1, wmin;
        if (boxRect(M, s.c, s.h, fW, fH, rx0, rx1, ry0, ry1, wmin)) {
          if (smallOn && (rx1 - rx0) < SMALL_CULL_PX && (ry1 - ry0) < SMALL_CULL_PX) { R3D_STAT(st, small); continue; }
          if (hzs && hzs->valid) {
            const int zmax = (int)(rcpf(wmin) * T.depthScale) + HIZ_MARGIN;   // z of the nearest point of the box
            if (hizHidden(*hzs, T.W, rx0, rx1, ry0, ry1, zmax)) { hzs->hits++; R3D_STAT(st, hizMl); continue; }
          }
        }
      }
      if (hzs) hzs->since++;
      R3D_STAT(st, drawn);

      const Vtx* vb = vdraw + s.vOff;
      const uint8_t* tp = tpool + 3 * (size_t)s.tOff;
      const int nv = s.nv, nt = s.nt;

      // ---- projects the meshlet vertices (≤ ML_MAXV, results in internal RAM) ----
      for (int j = 0; j < nv; ++j) {
        const Vtx &p = vb[j];
        const float x = p.x, y = p.y, z = p.z;
        const float w  = M[3][0]*x + M[3][1]*y + M[3][2]*z + M[3][3];
        const float cx = M[0][0]*x + M[0][1]*y + M[0][2]*z + M[0][3];
        const float cy = M[1][0]*x + M[1][1]*y + M[1][2]*z + M[1][3];
        // vertex outcode against the 5 frustum planes, in clip space (also valid behind the camera)
        unsigned code = 0;
        if (cx < -w) code |= 1;
        if (cx >  w) code |= 2;
        if (cy < -w) code |= 4;
        if (cy >  w) code |= 8;
        if (w < nearW) code |= 16;
        oc[j] = (uint8_t)code;
        SV &o = sv[j];
        if (w < nearW) { o.iw = -1.0f; continue; }
        const float inv = rcpf(w);
        o.x = (cx * inv + 1.0f) * halfW;
        o.y = (1.0f - cy * inv) * halfH;
        o.iw = inv;                         // 1/w (positive); -1 = behind near
        o.u = p.u; o.v = p.v;
      }

      const TexData* td = (s.tex >= 0 && s.tex < texCount) ? &texs[s.tex] : nullptr;
      const bool tex = (td && td->data);
      const bool key = tex && (s.flags & RZM_KEY);
      const bool rep = tex && td->repeat;
      const int fi = (tex ? 8 : 0) | (rep ? 2 : 0) | (key ? 1 : 0);
      const int fbs = tex ? (int)td->bs : 0;                   // texture already filtered by the bake on load (0 = original)
      const uint16_t* tdata = tex ? td->data : nullptr;
      const int tw = tex ? td->w : 1, th = tex ? td->h : 1;
      const int cullMode = ((s.flags & RZM_DOUBLE) && !noDbl) ? CULL_NONE : cull;

      for (int ti = 0; ti < nt; ++ti, tp += 3) {
        const int l0 = tp[0], l1 = tp[1], l2 = tp[2];

        // ---- PER-TRIANGLE frustum culling ----
        // All 3 vertices outside the SAME plane => the whole triangle is outside. A single byte AND.
        if (oc[l0] & oc[l1] & oc[l2]) continue;

        const SV &A = sv[l0], &B = sv[l1], &C = sv[l2];

        if (A.iw >= 0.0f && B.iw >= 0.0f && C.iw >= 0.0f) {
          // (screen left/right/top/bottom were already handled by the outcode; only this core's band remains)
          if (max3f(A.y, B.y, C.y) < fy0 || min3f(A.y, B.y, C.y) >= fy1) continue;
          float areaHint = 0.0f;
          const bool areaValid = (cullMode != CULL_NONE);
          if (areaValid) {
            areaHint = (B.x - A.x) * (C.y - A.y) - (C.x - A.x) * (B.y - A.y);
            if (cullMode == CULL_POS_AREA && areaHint > 0.0f) continue;
            if (cullMode == CULL_NEG_AREA && areaHint < 0.0f) continue;
          }
          if (hizTri && hzs->valid) {
            // per-triangle Hi-Z: if its NEAREST point (largest 1/w) is already behind everything covering its tiles, don't even build gradients.
            // Only worth it for small triangles: on a large one the test rarely succeeds and rasterTri already trims spans per row.
            const float mnx = min3f(A.x, B.x, C.x), mxx = max3f(A.x, B.x, C.x);
            const float mny = min3f(A.y, B.y, C.y), mxy = max3f(A.y, B.y, C.y);
            if ((mxx - mnx) < 32.0f && (mxy - mny) < 32.0f) {
              const int zt = (int)(max3f(A.iw, B.iw, C.iw) * T.depthScale) + HIZ_MARGIN;
              if (hizHidden(*hzs, T.W, mnx, mxx, mny, mxy, zt)) { hzs->hits++; R3D_STAT(st, hizTri); continue; }
            }
          }
          rasterTri(T, fi, CULL_NONE, tdata, tw, th, fbs, A, B, C, areaHint, areaValid);
          continue;
        }
        if (A.iw < 0.0f && B.iw < 0.0f && C.iw < 0.0f) continue;

        // ---- clipping against the near plane (w >= nearW) ----
        struct CV { float cx, cy, w, u, v; };
        const int lid[3] = { l0, l1, l2 };
        CV in[3];
        for (int k = 0; k < 3; ++k) {
          const Vtx &p = vb[lid[k]];
          in[k].cx = M[0][0]*p.x + M[0][1]*p.y + M[0][2]*p.z + M[0][3];
          in[k].cy = M[1][0]*p.x + M[1][1]*p.y + M[1][2]*p.z + M[1][3];
          in[k].w  = M[3][0]*p.x + M[3][1]*p.y + M[3][2]*p.z + M[3][3];
          in[k].u  = p.u;
          in[k].v  = p.v;
        }
        CV poly[4]; int n = 0;
        for (int k = 0; k < 3; ++k) {
          const CV &a = in[k], &b = in[(k + 1) % 3];
          const float da = a.w - nearW, db = b.w - nearW;
          if (da >= 0.0f) poly[n++] = a;
          if ((da >= 0.0f) != (db >= 0.0f)) {
            const float t = da / (da - db);
            poly[n].cx = a.cx + (b.cx - a.cx) * t;
            poly[n].cy = a.cy + (b.cy - a.cy) * t;
            poly[n].w  = nearW;
            poly[n].u  = a.u + (b.u - a.u) * t;
            poly[n].v  = a.v + (b.v - a.v) * t;
            ++n;
          }
        }
        if (n < 3) continue;
        SV pv[4];
        for (int k = 0; k < n; ++k) {
          const float inv = rcpf(poly[k].w);
          pv[k].x = (poly[k].cx * inv + 1.0f) * halfW;
          pv[k].y = (1.0f - poly[k].cy * inv) * halfH;
          pv[k].iw = inv; pv[k].u = poly[k].u; pv[k].v = poly[k].v;
        }
        for (int k = 1; k + 1 < n; ++k)
          rasterTri(T, fi, cullMode, tdata, tw, th, fbs, pv[0], pv[k], pv[k + 1], 0.0f, false);
      }
    }
  }
// ==== RASTER END ============================================================

struct Camera {
  Vec3 position;
  Vec3 target;
  Vec3 up;
  float fov;
  float nearZ;
  float farZ;

  float yaw;
  float pitch;

  Camera() {
    position = {0.0f, 0.0f, -3.0f};
    target   = {0.0f, 0.0f, 0.0f};
    up       = {0.0f, 1.0f, 0.0f};
    fov      = 60.0f * (3.14159265f/180.0f);
    nearZ    = 0.3f;
    farZ     = 100.0f;
    yaw      = 0.0f;
    pitch    = 0.0f;
  }

  void orbitate(float radius) {
    position.x = target.x + radius * cosf(pitch) * sinf(yaw);
    position.y = target.y + radius * sinf(pitch);
    position.z = target.z + radius * cosf(pitch) * cosf(yaw);
  }

  void freecam(){
    Vec3 front;
    front.x = cosf(pitch) * sinf(yaw);
    front.y = sinf(pitch);
    front.z = cosf(pitch) * cosf(yaw);

    target.x = position.x + front.x;
    target.y = position.y + front.y;
    target.z = position.z + front.z;
  }

  void move(const Vec3 &delta) {
    position.x += delta.x;
    position.y += delta.y;
    position.z += delta.z;
  }

  void rotate(float deltaYaw, float deltaPitch) {
    yaw   += deltaYaw;
    pitch += deltaPitch;
    if(pitch >  1.57f) pitch =  1.57f;
    if(pitch < -1.57f) pitch = -1.57f;
  }

  Mat4 getViewMatrix() const {
    return lookAt(position, target, up);
  }
};

// ---------------- Globals & buffers ----------------
int SCR_W, SCR_H;
int HR_W, HR_H;

static uint16_t *colorBuf[2] = {nullptr, nullptr};
static uint16_t *zBuf = nullptr;
static uint16_t *dmaBuf[2] = {nullptr, nullptr};
// projection scratch for ONE meshlet per raster context (0 = loop core, 1 = worker): static internal RAM
static SV      gSV[2][ML_MAXV];
static uint8_t gOC[2][ML_MAXV];
// Hi-Z per raster context (0 = loop core, 1 = worker): header + tiles (allocated in r3dInit, small)
static HiZ      gHiz[2];
static uint16_t* gHizMem[2] = {nullptr, nullptr};

static QueueHandle_t freeQ, fullQ;

Camera camera;

unsigned long lastTime = 0;
float dt = 0;
static volatile float gShownFps = 0.0f;
static char gFpsTxt[24] = "FPS: --";
static uint32_t renderUsAcc = 0, renderFrames = 0, prepUsAcc = 0, waitUsAcc = 0;
static unsigned long lastPrint = 0;
static int64_t gLastUs = 0;        // 64-bit clock (32-bit micros() wraps around every ~71 min)

// ---------------- render: bands distributed across the cores ----------------
// The frame is split into RENDER_BANDS horizontal bands. Each core takes the next free band
// (atomic counter), clears its rows and draws the whole scene only on those rows.
// A core busy with the blit => the other simply takes more bands (automatic balancing).
#define R3D_MAX_DRAW 32       // models/instances drawn per frame (draw queue)
struct FrameJob {
  uint16_t* color;
  float nearW, depthScale;
  int n;
  Model* model[R3D_MAX_DRAW];
  Mat4 mvp[R3D_MAX_DRAW];
};
static FrameJob gJob;
static int gBands = RENDER_BANDS;     // bands of the current frame: RENDER_BANDS with worker, 1 without (bands only serve to split between cores)
static std::atomic<int> gNextBand(0);
static std::atomic<int> gBandsDone(0);
static TaskHandle_t gMasterTask = nullptr;
static TaskHandle_t gWorkerTask = nullptr;

// ---- PROFILER (R3D_PROFILE 1): prints on Serial, once per second, where each 3D frame's time goes ----
// (the default value of R3D_PROFILE is defined only ONCE, with the other rasterizer options)
#if R3D_PROFILE
static std::atomic<int> gProfBands[2];          // bands drawn per context (0 = Lua task, 1 = core 0 worker)
static uint32_t gProfPrepUs = 0;                // prepare(): frustum + meshlet sort (serial, Lua task only)
static uint32_t gProfClearUs = 0, gProfDrawUs = 0; // framebuffer/z clear vs model drawing (single-core)
#endif

// ---- SKINNING phase (before the bands) ----
// Only VISIBLE meshlets with stale vskin are included. Both cores take chunks of SKIN_CHUNK items (atomic counter, same
// balancing as the bands); the master only releases the bands when all items are done. The worker acts on the STAGE, not
// on the notification count: a late/merged notification never desynchronizes the protocol.
#define SKIN_CHUNK 4
enum { STAGE_IDLE = 0, STAGE_SKIN = 1, STAGE_BANDS = 2 };
static std::atomic<int> gStage(STAGE_IDLE);
static std::atomic<int> gSkinNext(1 << 28);   // starts CLOSED (>= any total)
static std::atomic<int> gSkinDone(0);
static std::atomic<int> gSkinTotal(0);
static int gSkinOff[R3D_MAX_DRAW + 1];        // prefix: item k belongs to model j if gSkinOff[j] <= k < gSkinOff[j+1]

static void skinRun() {
#if !RENDER_DUALCORE
  // Single-core path: no atomic fetch-add or chunking for the nonexistent worker.
  const int tot = gSkinTotal.load();
  int j = 0;
  for (int it = 0; it < tot; ++it) {
    while (gSkinOff[j + 1] <= it) ++j;
    gJob.model[j]->skinVisible(it - gSkinOff[j]);
  }
  gSkinDone.store(tot);
#else
  for (;;) {
    const int k = gSkinNext.fetch_add(SKIN_CHUNK);
    const int tot = gSkinTotal.load();
    if (k >= tot) break;
    const int kEnd = (k + SKIN_CHUNK < tot) ? (k + SKIN_CHUNK) : tot;
    int j = 0;
    for (int it = k; it < kEnd; ++it) {
      while (gSkinOff[j + 1] <= it) ++j;
      gJob.model[j]->skinVisible(it - gSkinOff[j]);
    }
    gSkinDone.fetch_add(kEnd - k);
  }
#endif
}

static void renderBands(int ctx) {
#if !RENDER_DUALCORE
  const int b = 0; // single-core: scheduler/atomics removed from the frame path
  (void)ctx;
#if R3D_PROFILE
  gProfBands[0]++;
#endif
#else
  for (;;) {
    const int b = gNextBand.fetch_add(1);
    if (b >= gBands) break;
#if R3D_PROFILE
    gProfBands[ctx]++;
#endif
#endif

    // gJob is only read AFTER claiming a band (the master publishes gJob before zeroing the counter)
    Target T;
    T.W = HR_W; T.H = HR_H;
    T.y0 = (b * HR_H) / gBands;
    T.y1 = ((b + 1) * HR_H) / gBands;
    T.color = gJob.color; T.depth = zBuf;
    T.sv = gSV[ctx]; T.oc = gOC[ctx];
    T.nearW = gJob.nearW;
    T.depthScale = gJob.depthScale;
    T.st = &gStat[ctx];
    T.hz = nullptr;
    if (gOpt.hiz && gHizMem[ctx]) {       // this band's Hi-Z: starts invalid (empty z-buffer) and only takes effect once there are occluders
      HiZ& H = gHiz[ctx];
      H.t = gHizMem[ctx]; H.tw = (HR_W + (1 << HIZ_SHIFT) - 1) >> HIZ_SHIFT;
      H.y0 = T.y0; H.y1 = T.y1; H.since = 0; H.hits = 0; H.valid = false;
      if (H.refresh < HIZ_REFRESH) H.refresh = HIZ_REFRESH;   // adaptive: persists across frames
      T.hz = &H;
    }

    // separate clear in the profiler to distinguish memory bandwidth from fill rate.
#if R3D_PROFILE
    const int64_t tClear0 = esp_timer_get_time();
#endif
    const size_t off = (size_t)T.y0 * HR_W, cnt = (size_t)(T.y1 - T.y0) * HR_W;
    memset(zBuf + off, 0x00, cnt * 2);
    memset(T.color + off, 0x00, cnt * 2);
#if R3D_PROFILE
    gProfClearUs += (uint32_t)(esp_timer_get_time() - tClear0);
    const int64_t tDraw0 = esp_timer_get_time();
#endif
    // models first, sky last: sky pixels behind a model fail the z test without sampling texture
    for (int i = 0; i < gJob.n; ++i) gJob.model[i]->draw(gJob.mvp[i], T);
#if R3D_PROFILE
    gProfDrawUs += (uint32_t)(esp_timer_get_time() - tDraw0);
#endif

#if RENDER_DUALCORE
    if (gBandsDone.fetch_add(1) + 1 == gBands) xTaskNotifyGive(gMasterTask);
  }
#else
  (void)b;
#endif
}

#if RENDER_DUALCORE
static void rasterWorker(void*) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    for (;;) {
      const int st = gStage.load();
      if (st == STAGE_SKIN) {
        skinRun();
        while (gStage.load() == STAGE_SKIN) { __asm__ __volatile__("nop"); }   // the master releases the bands when the last chunk is done
        continue;
      }
      if (st == STAGE_BANDS) renderBands(1);
      break;                                                                    // STAGE_IDLE: late notification, nothing to do
    }
  }
}
#endif

// renderScene replaced by r3dRenderTo

// ---------------- blit (core 0) ----------------
// LovyanGFX waits for the previous DMA in a BUSY-WAIT (tight loop). Since transferring a whole frame
// takes ~30 ms (480*320*16 bits at 80 MHz), the blit task (priority 2) spent almost all its time spinning on core 0
// and the raster worker (priority 1) hardly ever ran. Now the blit SLEEPS on a high-resolution timer until
// slightly before the estimated end of the DMA and only spins the remainder. The margin self-adjusts.
static TaskHandle_t gR3DBlitTask = nullptr;
static esp_timer_handle_t gR3DBlitTimer = nullptr;
static int gR3DBlitMarginUs = 250;

static void r3dBlitTimerCb(void*) { xTaskNotifyGive(gR3DBlitTask); }

static inline void r3dBlitSleepUntil(int64_t deadlineUs) {
#if BLIT_SLEEP
  if (!gR3DBlitTimer) return;
  const int64_t d = deadlineUs - (int64_t)gR3DBlitMarginUs - esp_timer_get_time();
  if (d > 150 && esp_timer_start_once(gR3DBlitTimer, (uint64_t)d) == ESP_OK)
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
#else
  (void)deadlineUs;
#endif
}

// 2x scale. Reads 2 pixels at a time (32 bits) and writes both output rows in the same loop.
static void HOT r3dBlitFrame(const uint16_t* src) {
  tft.startWrite();
  tft.setAddrWindow(0, 0, SCR_W, SCR_H);
  int cur = 0;
  int64_t tPrev = 0, usPrev = 0;     // when the previous DMA started / how long it should take
  for (int y0 = 0; y0 < HR_H; y0 += CHUNK_HR) {
    const int rows = std::min(CHUNK_HR, HR_H - y0);
    uint32_t* out = (uint32_t*)dmaBuf[cur];
    for (int r = 0; r < rows; ++r) {
      const uint32_t* s2 = (const uint32_t*)(src + (size_t)(y0 + r) * HR_W);   // even HR_W => 4-byte aligned
      uint32_t* l0 = out + (size_t)(2*r) * HR_W;
      uint32_t* l1 = l0 + HR_W;
      for (int x = 0; x < HR_W / 2; ++x) {
        const uint32_t p = s2[x];
        const uint32_t a = p & 0xFFFFu, b = p >> 16;
        const uint32_t da = a | (a << 16), db = b | (b << 16);
        l0[2*x] = da; l0[2*x+1] = db;
        l1[2*x] = da; l1[2*x+1] = db;
      }
    }
    if (tPrev) r3dBlitSleepUntil(tPrev + usPrev);       // sleeps while the previous block's DMA runs
    const int64_t t1 = esp_timer_get_time();
    const int pixels = rows * 2 * SCR_W;
    tft.writePixelsDMA((const lgfx::swap565_t*)dmaBuf[cur], pixels);   // (waits for the rest of the previous block)
    const int64_t t2 = esp_timer_get_time();
    if (tPrev) {                                      // self-adjusts the wake margin
      const int64_t blocked = t2 - t1;
      if (blocked < 40)       { if (gR3DBlitMarginUs < 1200) gR3DBlitMarginUs += 100; }   // woke up late: SPI sat idle
      else if (blocked > 450) { if (gR3DBlitMarginUs > 120)  gR3DBlitMarginUs -= 30;  }   // woke up too early: spinning for nothing
    }
    tPrev = t2;
    usPrev = ((int64_t)pixels * 16 * 1000000) / SPI_WRITE_HZ;      // 16 bits per pixel
    cur ^= 1;
  }
  if (tPrev) r3dBlitSleepUntil(tPrev + usPrev);          // same for the last block; the caller's waitDMA() spins the rest
}

// ---- FPS overlay drawn ON the frame (3x5 font), instead of tft.print() between frames ----
// tft.print() after each frame opened its own SPI transaction (window + 1 DMA/glyph): ~0.3-0.5 ms of idle bus
// per frame, right at the bottleneck (SPI), and the text flickered because the next frame overwrote it.
#if R3D_FPS_OVERLAY
static const uint8_t GLY[16][5] = {
  {7,5,5,5,7},{2,6,2,2,7},{7,1,7,4,7},{7,1,7,1,7},{5,5,7,1,1},{7,4,7,1,7},{7,4,7,5,7},{7,1,1,1,1},{7,5,7,5,7},{7,5,7,1,7},  // 0-9
  {7,4,6,4,4},{7,5,7,4,4},{3,4,2,1,6},{0,2,0,2,0},{0,0,0,0,2},{0,0,0,0,0}                                                     // F P S : . ' '
};
static void drawFpsOverlay(uint16_t* buf, const char* s) {
  int n = 0;
  while (s[n] && n < 14) ++n;
  if (n == 0 || (n * 4 + 3) > HR_W || HR_H < 9) return;
  for (int y = 0; y < 7; ++y) memset(buf + (size_t)(1 + y) * HR_W + 1, 0, (size_t)(n * 4 + 1) * 2);   // black background
  int px = 2;
  for (int i = 0; i < n; ++i, px += 4) {
    const char ch = s[i];
    const int g = (ch >= '0' && ch <= '9') ? ch - '0' : ch == 'F' ? 10 : ch == 'P' ? 11 : ch == 'S' ? 12 : ch == ':' ? 13 : ch == '.' ? 14 : 15;
    for (int r = 0; r < 5; ++r) {
      const unsigned bits = GLY[g][r];
      uint16_t* row = buf + (size_t)(2 + r) * HR_W + px;
      if (bits & 4) row[0] = 0xFFFF;
      if (bits & 2) row[1] = 0xFFFF;
      if (bits & 1) row[2] = 0xFFFF;
    }
  }
}
#endif

static void r3dBlitTask(void*) {
  gR3DBlitTask = xTaskGetCurrentTaskHandle();
#if BLIT_SLEEP
  esp_timer_create_args_t ta = {};
  ta.callback = r3dBlitTimerCb;
  ta.name = "blit3d";
  if (esp_timer_create(&ta, &gR3DBlitTimer) != ESP_OK) gR3DBlitTimer = nullptr;   // no timer => back to busy-wait
#endif
  uint32_t frames = 0;
  unsigned long t0 = millis();
  for (;;) {
    int idx;
    xQueueReceive(fullQ, &idx, portMAX_DELAY);
    xSemaphoreTake(gPresentMutex, portMAX_DELAY);   // the panel is shared with the 2D screen engine and the kernel
#if R3D_FPS_OVERLAY
    drawFpsOverlay(colorBuf[idx], gFpsTxt);      // the buffer is ours until we return it to freeQ
#endif
    r3dBlitFrame(colorBuf[idx]);
    xQueueSend(freeQ, &idx, portMAX_DELAY);      // r3dBlitFrame has already copied everything to the DMA buffers: Lua can reuse the frame
    tft.waitDMA();
    tft.endWrite();
    xSemaphoreGive(gPresentMutex);
    gR3DPending--;

    frames++;
    unsigned long now = millis();
    if (now - t0 >= 1000) {
      gShownFps = frames * 1000.0f / (now - t0);
#if R3D_FPS_OVERLAY
      snprintf(gFpsTxt, sizeof(gFpsTxt), "FPS:%.1f", (double)gShownFps);   // formats once per second, not per frame
#endif
      frames = 0; t0 = now;
    }
  }
}

// SD loading is done by Model::loadRzobj via Lua (firmware already mounted SD)

// ---------------- setup / loop ----------------

// ---- R3D public control API (called from Lua bindings) ----
static bool gR3DReady = false;
static bool gR3DAsync = false;      // true = 2 color buffers + 3D blit task (raster of frame N+1 during the SPI of N)
static int  gR3DHeld = -1;         // 3D color buffer held by Lua (Render3D(false) not yet followed by Composite3DToFrame)
static int  gR3DLast = 0;           // color buffer of the LAST rendered frame (Composite3DToFrame reads from here)
static Model* gR3DQueue[R3D_MAX_DRAW];
static int gR3DQueueN = 0;

static void r3dReleaseBuf(int idx) {
  if (freeQ && idx >= 0 && idx < 2) xQueueSend(freeQ, &idx, 0);
}
static const uint16_t* r3dLayerPtr(int idx, int* w, int* h) {
  if (idx < 0 || idx > 1 || !colorBuf[idx]) return nullptr;
  *w = HR_W; *h = HR_H;
  return colorBuf[idx];
}
// returns to the pool the buffer Lua held without using (Render3D(false) without Composite3DToFrame)
static void r3dDropHeld() {
  if (gR3DHeld >= 0) { r3dReleaseBuf(gR3DHeld); gR3DHeld = -1; }
}
// a new app must not inherit buffers held by the previous one
static void r3dResetLayers() {
  r3dDropHeld();
  if (gLayerSrcIdx >= 0) { r3dReleaseBuf(gLayerSrcIdx); gLayerSrcIdx = -1; }
  gLastLayerIdx = -1;
}

static bool gR3DOwnDma = false;    // dmaBuf[] is ours (not the 2D engine's gDmaBuf pair) => free on shutdown

// "Hot" 3D buffer: internal RAM if R3D_INTERNAL_RESERVE remains after it (and there is a contiguous block), otherwise PSRAM.
static void* r3dAllocBuf(size_t bytes, const char* name, size_t reserve) {
  void* p = nullptr;
  const char* where = "internal RAM";
#if !FORCE_PSRAM
  const uint32_t caps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
  if (heap_caps_get_free_size(caps) >= bytes + reserve &&
      heap_caps_get_largest_free_block(caps) >= bytes)
    p = heap_caps_malloc(bytes, caps);
#endif
  if (!p) { p = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT); where = "PSRAM"; }
  Serial.printf("  %-14s %7u B -> %s\n", name, (unsigned)bytes, p ? where : "FAILED!");
  return p;
}

static void r3dFreeBuffers() {
  if (colorBuf[1] && colorBuf[1] != colorBuf[0]) heap_caps_free(colorBuf[1]);
  if (colorBuf[0]) heap_caps_free(colorBuf[0]);
  if (zBuf)        heap_caps_free(zBuf);
  for (int i = 0; i < 2; ++i) { if (gHizMem[i]) heap_caps_free(gHizMem[i]); gHizMem[i] = nullptr; }
  colorBuf[0] = colorBuf[1] = nullptr;
  zBuf = nullptr;
  if (gR3DOwnDma) {
    if (dmaBuf[0]) heap_caps_free(dmaBuf[0]);
    if (dmaBuf[1]) heap_caps_free(dmaBuf[1]);
    gR3DOwnDma = false;
  }
  dmaBuf[0] = dmaBuf[1] = nullptr;
}

static bool r3dInit(int renderDiv, bool dualCore) {
  if (gR3DReady) { r3dResetLayers(); return true; }
  Serial.printf("[R3D] init div=%d dual=%d free heap=%u free psram=%u\n",
                renderDiv, (int)dualCore,
                (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getFreePsram());

  SCR_W = tft.width();
  SCR_H = tft.height();
  HR_W = SCR_W / (renderDiv > 0 ? renderDiv : RENDER_DIV);
  HR_H = SCR_H / (renderDiv > 0 ? renderDiv : RENDER_DIV);
  if (HR_W < 8 || HR_H < 8) {
    Serial.println("[R3D] bad resolution");
    return false;
  }

  initInvTable();

  const size_t total = (size_t)HR_W * HR_H;
  const size_t dmaBytes = (size_t)CHUNK_HR * 2 * SCR_W * 2;
  // DMA scratch must be internal. z / colors are the "hot" buffers (touched per pixel): they go to INTERNAL RAM when it fits.
  // The 2D screen engine's DMA blocks (same size, internal RAM) work here too: panel access is already
  // serialized by gPresentMutex, so another 30 KB of internal RAM isn't needed.
  gR3DOwnDma = false;
  if (gDmaBuf[0] && gDmaBuf[1] && dmaBytes <= (size_t)DMA_CHUNK_PIXELS * 2) {
    dmaBuf[0] = gDmaBuf[0];
    dmaBuf[1] = gDmaBuf[1];
  } else {
    dmaBuf[0] = (uint16_t*)heap_caps_malloc(dmaBytes, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    dmaBuf[1] = (uint16_t*)heap_caps_malloc(dmaBytes, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    gR3DOwnDma = true;
  }
  Serial.printf("[R3D] internal RAM before buffers: free=%u largest block=%u\n",
                (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
  // Internal RAM priority: z-buffer (read + write per pixel) > color A > color B (2nd frame of the async blit).
  // Each one falls back to PSRAM on its own if it doesn't fit.
  zBuf        = (uint16_t*)r3dAllocBuf(total * 2, "r3d zbuffer", R3D_Z_RESERVE);
  colorBuf[0] = (uint16_t*)r3dAllocBuf(total * 2, "r3d color A", R3D_COLORA_RESERVE);
  colorBuf[1] = (uint16_t*)r3dAllocBuf(total * 2, "r3d color B", R3D_INTERNAL_RESERVE);   // 2nd frame: enables the async blit
  if (!colorBuf[1]) colorBuf[1] = colorBuf[0];   // no memory: falls back to the synchronous path (1 buffer)
#if OPT_HIZ
  {   // Hi-Z only if explicitly compiled; default OFF for this renderer
    const size_t hizBytes = (size_t)((HR_W + 7) >> HIZ_SHIFT) * (size_t)(((HR_H + 7) >> HIZ_SHIFT) + 1) * 2;
    for (int i = 0; i < 2; ++i) gHizMem[i] = (uint16_t*)heap_caps_malloc(hizBytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    Serial.printf("  %-14s %7u B x2 -> %s\n", "r3d hi-z", (unsigned)hizBytes, (gHizMem[0] && gHizMem[1]) ? "internal RAM" : "FAILED (Hi-Z off)");
    if (!gHizMem[0] || !gHizMem[1]) { for (int i = 0; i < 2; ++i) { if (gHizMem[i]) heap_caps_free(gHizMem[i]); gHizMem[i] = nullptr; } }
  }
#else
  gOpt.hiz = gOpt.hizTri = gOpt.hizSpan = false;
  Serial.println("  r3d hi-z       disabled (no allocation)");
#endif
  if (!zBuf || !colorBuf[0] || !dmaBuf[0] || !dmaBuf[1]) {
    Serial.println("[R3D] buffer alloc FAILED");
    errf("r3dInit: buffer alloc failed");
    r3dFreeBuffers();
    return false;
  }

  freeQ = xQueueCreate(2, sizeof(int));
  fullQ = xQueueCreate(2, sizeof(int));
  gR3DAsync = false;
  if (freeQ && fullQ && colorBuf[1] != colorBuf[0] && gPresentMutex) {
    for (int i = 0; i < 2; ++i) xQueueSend(freeQ, &i, 0);
    gR3DAsync = (xTaskCreatePinnedToCore(r3dBlitTask, "R3DBLIT", 4096, nullptr, 2, nullptr, 0) == pdPASS);
    if (!gR3DAsync) Serial.println("[R3D] WARN: blit task not created, sync present");
  }

  gMasterTask = xTaskGetCurrentTaskHandle();
  gWorkerTask = nullptr;
#if RENDER_DUALCORE
  if (dualCore) {
    BaseType_t ok = xTaskCreatePinnedToCore(rasterWorker, "r3d_raster", 8192, nullptr, 1, &gWorkerTask, 0);
    if (ok != pdPASS) {
      Serial.println("[R3D] WARN: raster worker not created, single-core");
      gWorkerTask = nullptr;
    }
  }
#endif
  gR3DReady = true;
  gLastUs = esp_timer_get_time();
#if R3D_PROFILE
  Serial.println("[R3D PROF] profiler ON (prints once per second while 3D frames are rendered)");
#else
  Serial.println("[R3D PROF] profiler OFF (set R3D_PROFILE to 1)");
#endif
  Serial.printf("[R3D] ready %dx%d -> %dx%d bands=%d rasterDual=%d asyncBlit=%d heap=%u psram=%u\n",
                HR_W, HR_H, SCR_W, SCR_H, 1, (int)(gWorkerTask != nullptr), (int)gR3DAsync,
                (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getFreePsram());
  return true;
}

// Returns to the heap everything r3dInit took (z + 2 colors ~225 KB, blit/raster stacks). Called when the 3D program exits:
// a 2D program (home, apps) doesn't need them and Wi-Fi/BLE get internal RAM back. A new Init3DRenderer() recreates everything.
static void r3dShutdown() {
#if R3D_FREE_ON_EXIT
  if (!gR3DReady) return;
  const uint32_t t0 = millis();
  while (gR3DPending.load() > 0 && (millis() - t0) < 500) vTaskDelay(1);
  if (gR3DPending.load() > 0) { Serial.println("[R3D] shutdown skipped: a frame is still in flight"); return; }

  if (gPresentMutex) xSemaphoreTake(gPresentMutex, portMAX_DELAY);   // no 2D/toast blit reading the 3D layers now
  gLastLayerIdx = -1;
  gLayerSrcIdx = -1;
  gLayerPrevShown = 0;

  // tasks: both are blocked (queue / notification) because there is no frame in flight and the master only returns after the bands
  if (gWorkerTask) { vTaskDelete(gWorkerTask); gWorkerTask = nullptr; }
  if (gR3DBlitTask) { vTaskDelete(gR3DBlitTask); gR3DBlitTask = nullptr; }
  if (gR3DBlitTimer) { esp_timer_stop(gR3DBlitTimer); esp_timer_delete(gR3DBlitTimer); gR3DBlitTimer = nullptr; }
  if (freeQ) { vQueueDelete(freeQ); freeQ = nullptr; }
  if (fullQ) { vQueueDelete(fullQ); fullQ = nullptr; }
  gR3DAsync = false;
  gR3DHeld = -1;
  gR3DLast = 0;
  gR3DQueueN = 0;

  r3dFreeBuffers();
  gR3DReady = false;
  if (gPresentMutex) xSemaphoreGive(gPresentMutex);
  Serial.printf("[R3D] shutdown: internal free=%u largest=%u\n",
                (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
#endif
}

static void r3dQueueClear() { gR3DQueueN = 0; }
static bool r3dQueueModel(Model* m) {
  if (!m || !m->loaded() || gR3DQueueN >= R3D_MAX_DRAW) return false;
  gR3DQueue[gR3DQueueN++] = m;
  return true;
}

// Renders queued models into colorBuf[idx], using current camera
static void r3dRenderTo(uint16_t* color) {
  gMasterTask = xTaskGetCurrentTaskHandle();  // notify must reach the task that waits below
  gSkinNext.store(1 << 28);                   // closes the skinning phase before touching gJob (a late worker grabs nothing)
  Mat4 view = camera.getViewMatrix();
  Mat4 proj = perspective(camera.fov, (float)HR_W/(float)HR_H, camera.nearZ, camera.farZ);
  Mat4 VP = matMul(proj, view);

  gJob.color = color;
  gJob.nearW = camera.nearZ;
  gJob.depthScale = 60000.0f * camera.nearZ;
  int n = 0;
  for (int i = 0; i < gR3DQueueN && n < R3D_MAX_DRAW; ++i) {
    gJob.model[n] = gR3DQueue[i];
    gJob.mvp[n] = matMul(VP, gR3DQueue[i]->getModelMatrix());
    n++;
  }
    gJob.n = n;

#if R3D_PROFILE
  const int64_t tPrep0 = esp_timer_get_time();
#endif
  for (int i = 0; i < n; ++i) gJob.model[i]->prepare(gJob.mvp[i], camera.nearZ, camera.farZ);
#if R3D_PROFILE
  gProfPrepUs += (uint32_t)(esp_timer_get_time() - tPrep0);
#endif

  // ---- skinning phase: vskin of visible meshlets whose pose changed (a model repeated in the queue counts only once) ----
  int skinTot = 0;
  for (int i = 0; i < n; ++i) {
    gSkinOff[i] = skinTot;
    bool dup = false;
    for (int q = 0; q < i; ++q) if (gJob.model[q] == gJob.model[i]) { dup = true; break; }
    if (!dup && gJob.model[i]->skinPending > 0) skinTot += gJob.model[i]->visCount;
  }
  gSkinOff[n] = skinTot;
  gSkinTotal.store(skinTot);
  gSkinDone.store(0);
  bool workerWoken = false;
  if (skinTot > 0) {
    gSkinNext.store(0);                        // open
#if RENDER_DUALCORE
    if (gWorkerTask) {
      gStage.store(STAGE_SKIN);
      xTaskNotifyGive(gWorkerTask);
      workerWoken = true;
    }
#endif
    skinRun();
    if (workerWoken) while (gSkinDone.load() < skinTot) { __asm__ __volatile__("nop"); }   // waits for the chunk the worker still holds
    gSkinNext.store(1 << 28);
  }

  gBands = gWorkerTask ? RENDER_BANDS : 1;   // published before releasing the counter
  gBandsDone.store(0);
  gNextBand.store(0);
  gStage.store(STAGE_BANDS);
#if RENDER_DUALCORE
  if (gWorkerTask && !workerWoken) xTaskNotifyGive(gWorkerTask);
#endif
  renderBands(0);
#if RENDER_DUALCORE
  ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
#endif
  gStage.store(STAGE_IDLE);
}

static void r3dPresent(uint16_t* color) {
  r3dBlitFrame(color);
  tft.waitDMA();
  tft.endWrite();
}

#endif // R3D_ENGINE_INCLUDED


// =============================================================================
// R3D Lua bindings for RazorOS
// Include AFTER R3D_Engine.inc and AFTER lua headers / registerApis helpers
// =============================================================================

#define LUA_MODEL3D_MT "Model3D"
#define LUA_CAMERA3D_MT "Camera3D"
#define LUA_MODEL3D_INST_MT "Model3DInstance"
#define LUA_MODEL3D_INSTLIST_MT "Model3DInstances"
#define R3D_MAX_INSTANCES 32

// ---- Model3D userdata: owns a heap Model* so large object is not on Lua stack ----
struct LuaModel3D {
  Model* model;
  Model* inst[R3D_MAX_INSTANCES];   // instances created with :createInstance() (0-based Lua index = index here)
  int instCount;
};

// model.instances[i] -> reference to an instance (keeps the owner Model3D alive via uservalue)
struct LuaModelInst {
  LuaModel3D* parent;
  int index;
};

// model.instances -> lista (suporta [i] 0-based e #)
struct LuaInstList {
  LuaModel3D* parent;
};


static int r3d_stricmp(const char* a, const char* b) {
  while (*a && *b) {
    char ca = *a, cb = *b;
    if (ca >= 'A' && ca <= 'Z') ca = (char)(ca - 'A' + 'a');
    if (cb >= 'A' && cb <= 'Z') cb = (char)(cb - 'A' + 'a');
    if (ca != cb) return (int)(unsigned char)ca - (int)(unsigned char)cb;
    ++a; ++b;
  }
  return (int)(unsigned char)*a - (int)(unsigned char)*b;
}

LuaModel3D* checkModel3D(lua_State* L, int idx) {
  return (LuaModel3D*)luaL_checkudata(L, idx, LUA_MODEL3D_MT);
}

// Accepts a Model3D OR an instance (the same methods serve both)
Model* checkModelPtr(lua_State* L, int idx) {
  LuaModelInst* r = (LuaModelInst*)luaL_testudata(L, idx, LUA_MODEL3D_INST_MT);
  if (r) {
    Model* im = (r->parent && r->index >= 0 && r->index < r->parent->instCount) ? r->parent->inst[r->index] : nullptr;
    if (!im) luaL_error(L, "Model3D instance no longer exists");
    return im;
  }
  LuaModel3D* u = checkModel3D(L, idx);
  if (!u->model) luaL_error(L, "Model3D is unloaded");
  return u->model;
}

// Frees all instances of a Model3D (must happen before unloading/reloading the base model,
// because they point to its data). Also removes from the draw queue any that remained there.
static void model3dDestroyInstances(LuaModel3D* u) {
  for (int i = 0; i < u->instCount; ++i) {
    Model* m = u->inst[i];
    if (!m) continue;
    int k = 0;
    for (int q = 0; q < gR3DQueueN; ++q) if (gR3DQueue[q] != m) gR3DQueue[k++] = gR3DQueue[q];
    gR3DQueueN = k;
    m->unload();
    m->~Model();
    heap_caps_free(m);
    u->inst[i] = nullptr;
  }
  u->instCount = 0;
}

// Who receives the operation: an instance => only it; Model3D with instances => all; Model3D without instances => itself.
static int model3dTargets(lua_State* L, int idx, Model** out) {
  if (luaL_testudata(L, idx, LUA_MODEL3D_INST_MT)) { out[0] = checkModelPtr(L, idx); return 1; }
  LuaModel3D* u = checkModel3D(L, idx);
  if (!u->model) luaL_error(L, "Model3D is unloaded");
  if (u->instCount > 0) {
    int n = 0;
    for (int i = 0; i < u->instCount; ++i) if (u->inst[i]) out[n++] = u->inst[i];
    return n;
  }
  out[0] = u->model;
  return 1;
}

// {x, y, z} -> Vec3 (missing fields stay as they are in `v`)
static void model3dReadVec3(lua_State* L, int idx, Vec3& v) {
  luaL_checktype(L, idx, LUA_TTABLE);
  float* c[3] = { &v.x, &v.y, &v.z };
  for (int i = 0; i < 3; ++i) {
    lua_rawgeti(L, idx, i + 1);
    if (lua_isnumber(L, -1)) *c[i] = (float)lua_tonumber(L, -1);
    lua_pop(L, 1);
  }
}

static void model3dPushInstanceRef(lua_State* L, int parentIdx, int index) {
  parentIdx = lua_absindex(L, parentIdx);
  LuaModelInst* r = (LuaModelInst*)lua_newuserdatauv(L, sizeof(LuaModelInst), 1);
  r->parent = (LuaModel3D*)lua_touserdata(L, parentIdx);
  r->index = index;
  lua_pushvalue(L, parentIdx);
  lua_setiuservalue(L, -2, 1);          // the instance keeps the owner Model3D alive
  luaL_setmetatable(L, LUA_MODEL3D_INST_MT);
}

// Model3D(path)  or  Model3D() then :load(path)
int l_model3d_new(lua_State* L) {
  LuaModel3D* u = (LuaModel3D*)lua_newuserdata(L, sizeof(LuaModel3D));
  memset(u, 0, sizeof(LuaModel3D));      // model = nullptr, instCount = 0, inst[] = nullptr
  luaL_getmetatable(L, LUA_MODEL3D_MT);
  lua_setmetatable(L, -2);

  void* mem = heap_caps_malloc(sizeof(Model), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!mem) return luaL_error(L, "Model3D: out of memory");
  u->model = new (mem) Model();

  if (lua_gettop(L) >= 2 && lua_isstring(L, 2)) {
    const char* path = lua_tostring(L, 2);
    Serial.printf("[R3D] loading %s ...\n", path);
    // SPI bus shared with TFT: hold present mutex + TFT CS high while reading SD
    if (gPresentMutex) xSemaphoreTake(gPresentMutex, portMAX_DELAY);
    pinMode(10, OUTPUT);
    digitalWrite(10, HIGH);
    bool ok = u->model->loadRzobj(path);
    if (gPresentMutex) xSemaphoreGive(gPresentMutex);
    if (!ok) {
      return luaL_error(L, "Model3D load failed: %s", path);
    }
    Serial.printf("[R3D] loaded %s, promoting...\n", path);
    u->model->promoteFrameData();
    u->model->promoteTextures();
    Serial.printf("[R3D] ready %s\n", path);
  }
  return 1;
}

int l_model3d_load(lua_State* L) {
  LuaModel3D* u = checkModel3D(L, 1);
  const char* path = luaL_checkstring(L, 2);
  if (!u->model) {
    void* mem = heap_caps_malloc(sizeof(Model), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!mem) return luaL_error(L, "Model3D: out of memory");
    u->model = new (mem) Model();
  }
  model3dDestroyInstances(u);            // instances point to the old model's data
  Serial.printf("[R3D] loading %s ...\n", path);
  if (gPresentMutex) xSemaphoreTake(gPresentMutex, portMAX_DELAY);
  pinMode(10, OUTPUT);
  digitalWrite(10, HIGH);
  bool ok = u->model->loadRzobj(path);
  if (gPresentMutex) xSemaphoreGive(gPresentMutex);
  if (!ok) {
    lua_pushboolean(L, 0);
    return 1;
  }
  u->model->promoteFrameData();
  u->model->promoteTextures();
  Serial.printf("[R3D] ready %s\n", path);
  lua_pushboolean(L, 1);
  return 1;
}

int l_model3d_unload(lua_State* L) {
  LuaModel3D* u = checkModel3D(L, 1);
  model3dDestroyInstances(u);
  if (u->model) {
    u->model->unload();
  }
  return 0;
}

int l_model3d_gc(lua_State* L) {
  LuaModel3D* u = checkModel3D(L, 1);
  model3dDestroyInstances(u);
  if (u->model) {
    u->model->unload();
    u->model->~Model();
    heap_caps_free(u->model);
    u->model = nullptr;
  }
  return 0;
}

int l_model3d_loaded(lua_State* L) {
  LuaModel3D* u = checkModel3D(L, 1);
  lua_pushboolean(L, u->model && u->model->loaded());
  return 1;
}

int l_model3d_setPosition(lua_State* L) {
  Model* m = checkModelPtr(L, 1);
  m->position.x = (float)luaL_checknumber(L, 2);
  m->position.y = (float)luaL_checknumber(L, 3);
  m->position.z = (float)luaL_checknumber(L, 4);
  return 0;
}

int l_model3d_getPosition(lua_State* L) {
  Model* m = checkModelPtr(L, 1);
  lua_pushnumber(L, m->position.x);
  lua_pushnumber(L, m->position.y);
  lua_pushnumber(L, m->position.z);
  return 3;
}

int l_model3d_setRotation(lua_State* L) {
  Model* m = checkModelPtr(L, 1);
  m->rotation.x = (float)luaL_checknumber(L, 2);
  m->rotation.y = (float)luaL_checknumber(L, 3);
  m->rotation.z = (float)luaL_checknumber(L, 4);
  return 0;
}

int l_model3d_getRotation(lua_State* L) {
  Model* m = checkModelPtr(L, 1);
  lua_pushnumber(L, m->rotation.x);
  lua_pushnumber(L, m->rotation.y);
  lua_pushnumber(L, m->rotation.z);
  return 3;
}

int l_model3d_setScale(lua_State* L) {
  Model* m = checkModelPtr(L, 1);
  if (lua_gettop(L) >= 4) {
    m->scale.x = (float)luaL_checknumber(L, 2);
    m->scale.y = (float)luaL_checknumber(L, 3);
    m->scale.z = (float)luaL_checknumber(L, 4);
  } else {
    float s = (float)luaL_checknumber(L, 2);
    m->scale = {s, s, s};
  }
  return 0;
}

int l_model3d_getScale(lua_State* L) {
  Model* m = checkModelPtr(L, 1);
  lua_pushnumber(L, m->scale.x);
  lua_pushnumber(L, m->scale.y);
  lua_pushnumber(L, m->scale.z);
  return 3;
}

// setCull("none"|"pos"|"neg") or integer 0/1/-1
// On a Model3D with instances it applies to ALL; on an instance (model.instances[i]) it applies only to it.
int l_model3d_setCull(lua_State* L) {
  Model* t[R3D_MAX_INSTANCES + 1];
  const int n = model3dTargets(L, 1, t);
  int cull;
  if (lua_isstring(L, 2)) {
    const char* s = lua_tostring(L, 2);
    if (!r3d_stricmp(s, "none")) cull = CULL_NONE;
    else if (!r3d_stricmp(s, "pos")) cull = CULL_POS_AREA;
    else if (!r3d_stricmp(s, "neg")) cull = CULL_NEG_AREA;
    else return luaL_error(L, "setCull: use none/pos/neg");
  } else {
    cull = (int)luaL_checkinteger(L, 2);
  }
  // the base model also stores the value: instances created later inherit it
  if (!luaL_testudata(L, 1, LUA_MODEL3D_INST_MT)) checkModelPtr(L, 1)->cull = cull;
  for (int i = 0; i < n; ++i) t[i]->cull = cull;
  return 0;
}

// SetFiltering(true|false): NO EFFECT since the bake. The filter is now stored in the texture itself (the original is deleted on load),
// so it can no longer be toggled in real time. Kept only so old scripts don't break. To disable: TEX_FILTER 0.
int l_model3d_setFiltering(lua_State* L) {
  Model* t[R3D_MAX_INSTANCES + 1];
  const int n = model3dTargets(L, 1, t);
  luaL_checktype(L, 2, LUA_TBOOLEAN);
  const bool on = lua_toboolean(L, 2) != 0;
  // the base model also stores the value: instances created later inherit it
  if (!luaL_testudata(L, 1, LUA_MODEL3D_INST_MT)) checkModelPtr(L, 1)->filtering = on;
  for (int i = 0; i < n; ++i) t[i]->filtering = on;
  return 0;
}

// setDoubleSided(true|false): applies to the WHOLE model (base + all instances, even if called on an instance).
//   false (default) = everything single-sided: setCull() culling applies to all meshlets, ignoring the file's double-sided flag.
//   true           = meshlets the file marks as double-sided (foliage, planes) are drawn on both sides again.
// Without an argument it only queries. Returns the PREVIOUS value.
int l_model3d_setDoubleSided(lua_State* L) {
  Model* m = checkModelPtr(L, 1);
  Model* b = m->baseOf ? m->baseOf : m;
  const bool old = !b->singleSided;
  if (!lua_isnoneornil(L, 2)) b->singleSided = (lua_toboolean(L, 2) == 0);
  lua_pushboolean(L, old);
  return 1;
}

int l_model3d_playAnim(lua_State* L) {
  Model* t[R3D_MAX_INSTANCES + 1];
  const int n = model3dTargets(L, 1, t);
  bool loop   = lua_isnoneornil(L, 3) ? true : lua_toboolean(L, 3);
  float speed = (float)luaL_optnumber(L, 4, 1.0);
  float blend = (float)luaL_optnumber(L, 5, 0.15);

  const bool byName = (lua_type(L, 2) == LUA_TSTRING);
  const char* name = byName ? lua_tostring(L, 2) : nullptr;
  const int clip = byName ? 0 : (int)luaL_checkinteger(L, 2);

  bool ok = (n > 0);
  for (int i = 0; i < n; ++i) {
    const bool r = byName ? t[i]->playAnim(name, loop, speed, blend) : t[i]->playAnim(clip, loop, speed, blend);
    ok = ok && r;
  }
  lua_pushboolean(L, ok);
  return 1;
}

int l_model3d_stopAnim(lua_State* L) {
  Model* t[R3D_MAX_INSTANCES + 1];
  const int n = model3dTargets(L, 1, t);
  bool reset = lua_isnoneornil(L, 2) ? true : lua_toboolean(L, 2);
  for (int i = 0; i < n; ++i) t[i]->stopAnim(reset);
  return 0;
}

int l_model3d_updateAnim(lua_State* L) {
  Model* t[R3D_MAX_INSTANCES + 1];
  const int n = model3dTargets(L, 1, t);
  float dt = (float)luaL_checknumber(L, 2);
  for (int i = 0; i < n; ++i) t[i]->updateAnim(dt);
  return 0;
}

// true if any (instance) is playing
int l_model3d_isPlaying(lua_State* L) {
  Model* t[R3D_MAX_INSTANCES + 1];
  const int n = model3dTargets(L, 1, t);
  bool any = false;
  for (int i = 0; i < n; ++i) any = any || t[i]->animPlaying();
  lua_pushboolean(L, any);
  return 1;
}

int l_model3d_currentAnim(lua_State* L) {
  Model* m = checkModelPtr(L, 1);
  lua_pushinteger(L, m->currentAnim());
  return 1;
}

int l_model3d_animCount(lua_State* L) {
  Model* m = checkModelPtr(L, 1);
  lua_pushinteger(L, m->animCount());
  return 1;
}

int l_model3d_animName(lua_State* L) {
  Model* m = checkModelPtr(L, 1);
  int i = (int)luaL_checkinteger(L, 2);
  const char* n = m->animName(i);
  if (n) lua_pushstring(L, n); else lua_pushnil(L);
  return 1;
}

int l_model3d_findAnim(lua_State* L) {
  Model* m = checkModelPtr(L, 1);
  lua_pushinteger(L, m->findAnim(luaL_checkstring(L, 2)));
  return 1;
}

int l_model3d_skinned(lua_State* L) {
  Model* m = checkModelPtr(L, 1);
  lua_pushboolean(L, m->skinned());
  return 1;
}

// Queues model for the next Render3D()
// On a Model3D with instances draws all visible ones; on an instance draws only it (if visible).
int l_model3d_draw(lua_State* L) {
  Model* t[R3D_MAX_INSTANCES + 1];
  const int n = model3dTargets(L, 1, t);
  if (!gR3DReady) return luaL_error(L, "Init3DRenderer() first");
  // A Model3D with no instance draws nothing (the base model only holds the shared data)
  LuaModel3D* owner = (LuaModel3D*)luaL_testudata(L, 1, LUA_MODEL3D_MT);
  if (owner && owner->instCount == 0) {
    lua_pushboolean(L, 0);
    return 1;
  }
  bool any = false;
  for (int i = 0; i < n; ++i) {
    if (t[i]->isVisible) any = r3dQueueModel(t[i]) || any;
  }
  lua_pushboolean(L, any);
  return 1;
}

// model:createInstance(position, scale) -> instance
//   position = {x, y, z}  (default: base model position)
//   scale    = {sx, sy, sz} or a number (uniform scale)  (default: base model scale)
// The instance inherits the base model's cull. Access: model.instances[0], model.instances[1], ... (#model.instances = count)
int l_model3d_createInstance(lua_State* L) {
  LuaModel3D* u = checkModel3D(L, 1);
  if (!u->model || !u->model->loaded()) return luaL_error(L, "createInstance: model not loaded");
  if (u->instCount >= R3D_MAX_INSTANCES) return luaL_error(L, "createInstance: too many instances (max %d)", R3D_MAX_INSTANCES);

  Vec3 pos = u->model->position;
  Vec3 scl = u->model->scale;
  if (!lua_isnoneornil(L, 2)) model3dReadVec3(L, 2, pos);
  if (!lua_isnoneornil(L, 3)) {
    if (lua_istable(L, 3)) model3dReadVec3(L, 3, scl);
    else { const float s = (float)luaL_checknumber(L, 3); scl = {s, s, s}; }
  }

  void* mem = heap_caps_malloc(sizeof(Model), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!mem) return luaL_error(L, "createInstance: out of memory");
  Model* m = new (mem) Model();
  if (!m->cloneFrom(*u->model)) {
    m->~Model();
    heap_caps_free(mem);
    return luaL_error(L, "createInstance: out of memory");
  }
  m->position = pos;
  m->scale = scl;
  m->promoteFrameData();

  const int index = u->instCount;
  u->inst[u->instCount++] = m;
  model3dPushInstanceRef(L, 1, index);
  return 1;
}

// model:clearInstances()  - removes all instances (the base model stays loaded)
int l_model3d_clearInstances(lua_State* L) {
  LuaModel3D* u = checkModel3D(L, 1);
  model3dDestroyInstances(u);
  return 0;
}

// model:getInstanceCount()
int l_model3d_getInstanceCount(lua_State* L) {
  LuaModel3D* u = checkModel3D(L, 1);
  lua_pushinteger(L, u->instCount);
  return 1;
}

// ---- metamethods ----
// Model3D.__index: "instances" returns the list; the rest comes from the methods table (upvalue 1)
static int l_model3d_index(lua_State* L) {
  LuaModel3D* u = checkModel3D(L, 1);
  if (lua_type(L, 2) == LUA_TSTRING && u->model && (!strcmp(lua_tostring(L, 2), "visible") || !strcmp(lua_tostring(L, 2), "isVisible"))) {
    lua_pushboolean(L, u->model->isVisible);
    return 1;
  }
  if (lua_type(L, 2) == LUA_TSTRING && strcmp(lua_tostring(L, 2), "instances") == 0) {
    lua_getiuservalue(L, 1, 1);                 // list cached in the userdata itself
    if (lua_type(L, -1) != LUA_TUSERDATA) {
      lua_pop(L, 1);
      LuaInstList* l = (LuaInstList*)lua_newuserdatauv(L, sizeof(LuaInstList), 1);
      l->parent = u;
      lua_pushvalue(L, 1);
      lua_setiuservalue(L, -2, 1);              // keeps the Model3D alive (the cycle is collected normally by the GC)
      luaL_setmetatable(L, LUA_MODEL3D_INSTLIST_MT);
      lua_pushvalue(L, -1);
      lua_setiuservalue(L, 1, 1);
    }
    return 1;
  }
  lua_pushvalue(L, 2);
  lua_gettable(L, lua_upvalueindex(1));
  return 1;
}

// Model3D.visible = bool: shows/hides the base AND all its instances (visibility never affects physics colliders)
static int l_model3d_newindex(lua_State* L) {
  LuaModel3D* u = checkModel3D(L, 1);
  const char* k = luaL_checkstring(L, 2);
  if (strcmp(k, "visible") && strcmp(k, "isVisible")) return luaL_error(L, "Model3D has no writable field '%s'", k);
  luaL_checkany(L, 3);
  const bool v = lua_toboolean(L, 3) != 0;
  if (u->model) u->model->isVisible = v;
  for (int i = 0; i < u->instCount; ++i) if (u->inst[i]) u->inst[i]->isVisible = v;
  return 0;
}

// instances[i] (0-based) -> instance | nil
static int l_instlist_index(lua_State* L) {
  LuaInstList* l = (LuaInstList*)luaL_checkudata(L, 1, LUA_MODEL3D_INSTLIST_MT);
  if (lua_type(L, 2) == LUA_TNUMBER) {
    int isnum = 0;
    const lua_Integer i = lua_tointegerx(L, 2, &isnum);
    if (isnum && i >= 0 && i < l->parent->instCount && l->parent->inst[i]) {
      // the owner userdata is the list's uservalue
      lua_getiuservalue(L, 1, 1);
      model3dPushInstanceRef(L, -1, (int)i);
      return 1;
    }
  }
  lua_pushnil(L);
  return 1;
}

// #instances
static int l_instlist_len(lua_State* L) {
  LuaInstList* l = (LuaInstList*)luaL_checkudata(L, 1, LUA_MODEL3D_INSTLIST_MT);
  lua_pushinteger(L, l->parent->instCount);
  return 1;
}

// instance.isVisible / methods
static int l_inst_index(lua_State* L) {
  Model* m = checkModelPtr(L, 1);
  if (lua_type(L, 2) == LUA_TSTRING && (strcmp(lua_tostring(L, 2), "isVisible") == 0 || strcmp(lua_tostring(L, 2), "visible") == 0)) {
    lua_pushboolean(L, m->isVisible);
    return 1;
  }
  lua_pushvalue(L, 2);
  lua_gettable(L, lua_upvalueindex(1));
  return 1;
}

// instance.isVisible = true/false
static int l_inst_newindex(lua_State* L) {
  Model* m = checkModelPtr(L, 1);
  const char* k = luaL_checkstring(L, 2);
  if (strcmp(k, "isVisible") == 0 || strcmp(k, "visible") == 0) {
    luaL_checkany(L, 3);
    m->isVisible = lua_toboolean(L, 3) != 0;
    return 0;
  }
  return luaL_error(L, "Model3D instance has no writable field '%s'", k);
}

void registerModel3D(lua_State* L) {
  luaL_newmetatable(L, "Model3D");

  lua_pushcfunction(L, l_model3d_gc);
  lua_setfield(L, -2, "__gc");

  lua_newtable(L);
  lua_pushcfunction(L, l_model3d_load);        lua_setfield(L, -2, "load");
  lua_pushcfunction(L, l_model3d_unload);      lua_setfield(L, -2, "unload");
  lua_pushcfunction(L, l_model3d_loaded);      lua_setfield(L, -2, "loaded");
  lua_pushcfunction(L, l_model3d_setPosition); lua_setfield(L, -2, "setPosition");
  lua_pushcfunction(L, l_model3d_getPosition); lua_setfield(L, -2, "getPosition");
  lua_pushcfunction(L, l_model3d_setRotation); lua_setfield(L, -2, "setRotation");
  lua_pushcfunction(L, l_model3d_getRotation); lua_setfield(L, -2, "getRotation");
  lua_pushcfunction(L, l_model3d_setScale);    lua_setfield(L, -2, "setScale");
  lua_pushcfunction(L, l_model3d_getScale);    lua_setfield(L, -2, "getScale");
  lua_pushcfunction(L, l_model3d_setCull);     lua_setfield(L, -2, "setCull");
  lua_pushcfunction(L, l_model3d_setDoubleSided); lua_setfield(L, -2, "setDoubleSided");
  lua_pushcfunction(L, l_model3d_setFiltering); lua_setfield(L, -2, "SetFiltering");
  lua_pushcfunction(L, l_model3d_playAnim);    lua_setfield(L, -2, "playAnim");
  lua_pushcfunction(L, l_model3d_stopAnim);    lua_setfield(L, -2, "stopAnim");
  lua_pushcfunction(L, l_model3d_updateAnim);  lua_setfield(L, -2, "updateAnim");
  lua_pushcfunction(L, l_model3d_isPlaying);   lua_setfield(L, -2, "isPlaying");
  lua_pushcfunction(L, l_model3d_currentAnim); lua_setfield(L, -2, "currentAnim");
  lua_pushcfunction(L, l_model3d_animCount);   lua_setfield(L, -2, "animCount");
  lua_pushcfunction(L, l_model3d_animName);    lua_setfield(L, -2, "animName");
  lua_pushcfunction(L, l_model3d_findAnim);    lua_setfield(L, -2, "findAnim");
  lua_pushcfunction(L, l_model3d_skinned);     lua_setfield(L, -2, "skinned");
  lua_pushcfunction(L, l_model3d_draw);        lua_setfield(L, -2, "draw");
  lua_pushcfunction(L, l_model3d_createInstance);   lua_setfield(L, -2, "createInstance");
  lua_pushcfunction(L, l_model3d_clearInstances);   lua_setfield(L, -2, "clearInstances");
  lua_pushcfunction(L, l_model3d_getInstanceCount); lua_setfield(L, -2, "getInstanceCount");
  // stack: [Model3D mt, methods]
  lua_pushvalue(L, -1);                              // [mt, methods, methods]
  lua_pushcclosure(L, l_model3d_index, 1);           // [mt, methods, index_fn]  (methods = upvalue)
  lua_setfield(L, -3, "__index");                    // mt.__index = index_fn -> [mt, methods]
  lua_pushcfunction(L, l_model3d_newindex);
  lua_setfield(L, -3, "__newindex");

  // instances metatable: same methods + isVisible property
  luaL_newmetatable(L, LUA_MODEL3D_INST_MT);         // [mt, methods, imt]
  lua_pushvalue(L, -2);                              // [mt, methods, imt, methods]
  lua_pushcclosure(L, l_inst_index, 1);              // [mt, methods, imt, fn]
  lua_setfield(L, -2, "__index");
  lua_pushcfunction(L, l_inst_newindex);
  lua_setfield(L, -2, "__newindex");
  lua_pop(L, 1);                                     // [mt, methods]

  // metatable of the model.instances list
  luaL_newmetatable(L, LUA_MODEL3D_INSTLIST_MT);
  lua_pushcfunction(L, l_instlist_index);
  lua_setfield(L, -2, "__index");
  lua_pushcfunction(L, l_instlist_len);
  lua_setfield(L, -2, "__len");
  lua_pop(L, 1);

  lua_pop(L, 2);                                     // []

  lua_newtable(L);
  lua_newtable(L);
  lua_pushcfunction(L, l_model3d_new);
  lua_setfield(L, -2, "__call");
  lua_setmetatable(L, -2);
  lua_setglobal(L, "Model3D");
  Serial.printf("[R3D] Registered Model3D Api top=%d\n", lua_gettop(L)); Serial.flush();
}

// ---- Camera (singleton exposed as table of functions + optional userdata) ----
int l_Init3DRenderer(lua_State* L) {
  int div = 2, bands = 6;
  bool dual = false;  // fixed single-core: don't split raster/skinning between cores
  if (lua_istable(L, 1)) {
    lua_getfield(L, 1, "renderDiv"); if (lua_isnumber(L, -1)) div = (int)lua_tointeger(L, -1); lua_pop(L, 1);
    lua_getfield(L, 1, "bands"); if (lua_isnumber(L, -1)) bands = (int)lua_tointeger(L, -1); lua_pop(L, 1);
    lua_getfield(L, 1, "dualCore"); if (!lua_isnil(L, -1)) dual = lua_toboolean(L, -1); lua_pop(L, 1);
  }
  (void)bands; // compile-time RENDER_BANDS; documented for future dynamic use
  bool ok = r3dInit(div, dual);
  lua_pushboolean(L, ok);
  return 1;
}

int l_Camera3D_setPosition(lua_State* L) {
  camera.position.x = (float)luaL_checknumber(L, 1);
  camera.position.y = (float)luaL_checknumber(L, 2);
  camera.position.z = (float)luaL_checknumber(L, 3);
  return 0;
}
int l_Camera3D_getPosition(lua_State* L) {
  lua_pushnumber(L, camera.position.x);
  lua_pushnumber(L, camera.position.y);
  lua_pushnumber(L, camera.position.z);
  return 3;
}
int l_Camera3D_setTarget(lua_State* L) {
  camera.target.x = (float)luaL_checknumber(L, 1);
  camera.target.y = (float)luaL_checknumber(L, 2);
  camera.target.z = (float)luaL_checknumber(L, 3);
  return 0;
}
int l_Camera3D_getTarget(lua_State* L) {
  lua_pushnumber(L, camera.target.x);
  lua_pushnumber(L, camera.target.y);
  lua_pushnumber(L, camera.target.z);
  return 3;
}
int l_Camera3D_setFov(lua_State* L) {
  // degrees
  camera.fov = (float)luaL_checknumber(L, 1) * (3.14159265f / 180.0f);
  return 0;
}
int l_Camera3D_setNearFar(lua_State* L) {
  camera.nearZ = (float)luaL_checknumber(L, 1);
  camera.farZ = (float)luaL_checknumber(L, 2);
  return 0;
}
int l_Camera3D_setYawPitch(lua_State* L) {
  camera.yaw = (float)luaL_checknumber(L, 1);
  camera.pitch = (float)luaL_checknumber(L, 2);
  if (camera.pitch > 1.57f) camera.pitch = 1.57f;
  if (camera.pitch < -1.57f) camera.pitch = -1.57f;
  return 0;
}
int l_Camera3D_getYawPitch(lua_State* L) {
  lua_pushnumber(L, camera.yaw);
  lua_pushnumber(L, camera.pitch);
  return 2;
}
int l_Camera3D_rotate(lua_State* L) {
  camera.rotate((float)luaL_checknumber(L, 1), (float)luaL_optnumber(L, 2, 0.0));
  return 0;
}
int l_Camera3D_orbit(lua_State* L) {
  camera.orbitate((float)luaL_checknumber(L, 1));
  return 0;
}
int l_Camera3D_freecam(lua_State* L) {
  camera.freecam();
  return 0;
}
int l_Camera3D_move(lua_State* L) {
  Vec3 d{(float)luaL_checknumber(L, 1), (float)luaL_checknumber(L, 2), (float)luaL_checknumber(L, 3)};
  camera.move(d);
  return 0;
}

// Begin3DFrame: clear draw queue
int l_Begin3DFrame(lua_State* L) {
  luaSwitchCheck(L);
  if (!gR3DReady) return luaL_error(L, "Init3DRenderer() first");
  r3dQueueClear();
  return 0;
}

#if R3D_PROFILE
// Accumulates 1 frame (pA = Render3D entry, pB = buffer obtained, pC = raster done) and prints once per second. Valid for async and sync.
static void r3dProfFrame(int64_t pA, int64_t pB, int64_t pC) {
  static int64_t pEndPrev = 0, pAcc[4] = {0, 0, 0, 0}, pT0 = 0;   // [0] Lua logic between frames, [1] buffer wait, [2] raster, [3] frames
  if (pEndPrev) pAcc[0] += pA - pEndPrev;
  pAcc[1] += pB - pA; pAcc[2] += pC - pB; pAcc[3]++;
  pEndPrev = pC;
  if (!pT0) pT0 = pC;
  if (pC - pT0 < 1000000) return;
  const double n = (double)pAcc[3], bw = (double)(gProfBands[0].load() + gProfBands[1].load());
  Serial.printf("[R3D PROF] %.1f fps | lua %.2f ms, SPI wait %.2f, raster %.2f (prepare %.2f, clear %.2f, draw %.2f) | worker %.0f%%\n",
                n * 1e6 / (double)(pC - pT0), pAcc[0] / n / 1000.0, pAcc[1] / n / 1000.0, pAcc[2] / n / 1000.0,
                (double)gProfPrepUs / n / 1000.0, (double)gProfClearUs / n / 1000.0, (double)gProfDrawUs / n / 1000.0,
                bw > 0 ? 100.0 * gProfBands[1].load() / bw : 0.0);
  R3DStats a = {};
  for (int i = 0; i < 3; ++i) {
    a.ml += gStat[i].ml; a.frustum += gStat[i].frustum; a.cone += gStat[i].cone; a.model += gStat[i].model;
    a.hizMl += gStat[i].hizMl; a.hizTri += gStat[i].hizTri; a.hizBuild += gStat[i].hizBuild;
    a.drawn += gStat[i].drawn; a.small += gStat[i].small;
  }
  Serial.printf("[R3D OPT] per frame: meshlets %.0f | model culled %.2f | frustum %.0f | cone %.0f | meshlet-bands drawn %.0f, hiz %.0f, small %.0f | tri hiz %.0f | hiz builds %.0f\n",
                a.ml / n, a.model / n, a.frustum / n, a.cone / n, a.drawn / n, a.hizMl / n, a.small / n, a.hizTri / n, a.hizBuild / n);
  memset(gStat, 0, sizeof(gStat));
  pAcc[0] = pAcc[1] = pAcc[2] = pAcc[3] = 0; pT0 = pC; gProfPrepUs = gProfClearUs = gProfDrawUs = 0;
  gProfBands[0] = 0; gProfBands[1] = 0;
}
#endif

// Render3D(): rasterize all models queued via :draw(), present full-screen via DMA blit
// Optional: Render3D(false) skips present (leaves pixels in internal buffer)
int l_Render3D(lua_State* L) {
  luaSwitchCheck(L);
  if (!gR3DReady) return luaL_error(L, "Init3DRenderer() first");
  bool doPresent = lua_isnoneornil(L, 1) ? true : lua_toboolean(L, 1);

  if (gR3DAsync) {
    r3dDropHeld();
    // Takes a free color buffer (if both are busy, SPI is the bottleneck and this is where Lua waits),
    // rasterizes into it and hands it to the blit task: the next frame already starts rasterizing during the transfer.
    int idx = 0;
#if R3D_PROFILE
    const int64_t pA = esp_timer_get_time();
#endif
    xQueueReceive(freeQ, &idx, portMAX_DELAY);
#if R3D_PROFILE
    const int64_t pB = esp_timer_get_time();
#endif
    r3dRenderTo(colorBuf[idx]);
#if R3D_PROFILE
    r3dProfFrame(pA, pB, esp_timer_get_time());
#endif
    gR3DLast = idx;
    if (doPresent) {
      gR3DPending++;
      xQueueSend(fullQ, &idx, portMAX_DELAY);
    } else {
      gR3DHeld = idx;   // no send: stays with Lua until Composite3DToFrame (becomes a layer) or the next Render3D
    }
    r3dQueueClear();
    return 0;
  }

  uint16_t* color = colorBuf[0];
#if R3D_PROFILE
  const int64_t pA = esp_timer_get_time();
#endif
  r3dRenderTo(color);
#if R3D_PROFILE
  { const int64_t pC = esp_timer_get_time(); r3dProfFrame(pA, pA, pC); }
#endif
  gR3DLast = 0;

  if (doPresent) {
    if (gPresentMutex) xSemaphoreTake(gPresentMutex, portMAX_DELAY);
    r3dPresent(color);
    if (gPresentMutex) xSemaphoreGive(gPresentMutex);
  }
  r3dQueueClear();
  return 0;
}

// Composite3DToFrame(): scale internal 3D buffer into the current Lua frame sprite (for HUD overlays)
int l_Composite3DToFrame(lua_State* L) {
  if (!gR3DReady) return luaL_error(L, "Init3DRenderer() first");
  uint16_t* dst = (uint16_t*)frame.getBuffer();
  if (!dst) return 0;
  const int dw = frame.width(), dh = frame.height();

  // Fast path: the 3D becomes the frame's background layer, copying nothing (the screen engine upscales on send)
  if (gR3DAsync && gR3DHeld >= 0 && HR_W * 2 == dw && HR_H * 2 == dh) {
    if (gLayerSrcIdx >= 0) r3dReleaseBuf(gLayerSrcIdx);    // previous layer that never got sent
    gLayerSrcIdx = gR3DHeld;
    gR3DHeld = -1;
    static uint32_t layerSerial = 0;                       // content changes on every call => the diff never skips the frame
    if (gCmdN < CMD_MAX) {
      gCmdCur[gCmdN].h = hmix(0x33445202u, ++layerSerial);
      gCmdCur[gCmdN].r.x = 0; gCmdCur[gCmdN].r.y = 0; gCmdCur[gCmdN].r.w = (int16_t)dw; gCmdCur[gCmdN].r.h = (int16_t)dh;
      gCmdN++;
    } else gCmdOverflow = true;                            // (doesn't go into the HUD dirty list: the 2D buffer only holds the HUD)
    return 0;
  }

  const uint16_t* src = colorBuf[gR3DLast];

  // Assumes RENDER_DIV==2: each internal pixel becomes a 2x2 block. Covers [0,cw) x [0,ch) entirely (opaque).
  const int cw = (HR_W * 2 < dw) ? HR_W * 2 : dw;
  const int ch = (HR_H * 2 < dh) ? HR_H * 2 : dh;
  flushClearUnless(0, 0, cw, ch);          // opaque: if it covers the pending clear, discard it; otherwise clear BEFORE (don't erase the 3D afterwards)

  const int cols = cw >> 1;                // complete output pairs; odd cw => last single column (below)
  for (int y = 0; y < HR_H && (y * 2) < dh; ++y) {
    const uint16_t* srow = src + (size_t)y * HR_W;
    uint16_t* d0 = dst + (size_t)(y * 2) * dw;
    uint16_t* d1 = d0 + dw;
    const bool two = (y * 2 + 1) < dh;
    // even dw (480) => d0 and d1 4-byte aligned: 1 32-bit write per internal pixel (before: 4 of 16 bits)
    if ((dw & 1) == 0) {
      uint32_t* w0 = (uint32_t*)d0;
      uint32_t* w1 = (uint32_t*)d1;
      for (int x = 0; x < cols; ++x) {
        const uint32_t p = srow[x];
        const uint32_t pp = p | (p << 16);
        w0[x] = pp;
        if (two) w1[x] = pp;
      }
    } else {
      for (int x = 0; x < cols; ++x) {
        const uint16_t p = srow[x];
        d0[x * 2] = p; d0[x * 2 + 1] = p;
        if (two) { d1[x * 2] = p; d1[x * 2 + 1] = p; }
      }
    }
  }

  // The content changes on every call: unique hash => the command diff always resends the whole rectangle
  static uint32_t compSerial = 0;
  cmdRecord(hmix(0x33445201u, ++compSerial), 0, 0, cw, ch);
  return 0;
}


// Print Lua panic message before abort (default panic is abort() with no text)
static int r3d_lua_panic(lua_State* L) {
  const char* msg = lua_tostring(L, -1);
  Serial.printf("LUA PANIC: %s\n", msg ? msg : "(null)");
  Serial.flush();
  return 0; // lua still aborts after this returns in some builds; we also abort explicitly
}

// Render3D_SetOpt(name, enabled) -> previous value. Toggles the optimizations at runtime (to compare FPS and check the image):
//   "modelcull" whole-model AABB | "cone" block backface | "hiz" per-tile occlusion | "hiztri" per-triangle Hi-Z
//   "hizspan" per-row Hi-Z | "farcull" far plane (careful with a large sky) | "smallcull" meshlets < 1 px (changes the look)
// Render3D_SetOpt(name) without a 2nd argument only queries.
int l_Render3DSetOpt(lua_State* L) {
  const char* n = luaL_checkstring(L, 1);
  bool* p = nullptr;
  if      (!strcmp(n, "modelcull")) p = &gOpt.modelCull;
  else if (!strcmp(n, "cone"))      p = &gOpt.cone;
  else if (!strcmp(n, "hiz"))       p = &gOpt.hiz;
  else if (!strcmp(n, "hiztri"))    p = &gOpt.hizTri;
  else if (!strcmp(n, "hizspan"))   p = &gOpt.hizSpan;
  else if (!strcmp(n, "farcull"))   p = &gOpt.farCull;
  else if (!strcmp(n, "smallcull")) p = &gOpt.smallCull;
  else return luaL_error(L, "unknown option '%s' (modelcull, cone, hiz, hiztri, hizspan, farcull, smallcull)", n);
  const bool old = *p;
  if (!lua_isnoneornil(L, 2)) {
    const bool requested = lua_toboolean(L, 2) != 0;
    // Hi-Z was disabled in this build: the profiler showed rebuild cost
    // without enough rejection. Queries still work; trying to enable doesn't activate it.
    if (!strcmp(n, "hiz") || !strcmp(n, "hiztri") || !strcmp(n, "hizspan")) *p = false;
    else *p = requested;
  }
  lua_pushboolean(L, old);
  return 1;
}

// Render3D_SetFilter([maxStep]) -> previous value. NO EFFECT since the bake (the filter is no longer computed in real time);
// kept only so old scripts don't break.
int l_Render3DSetFilter(lua_State* L) {
  const float old = (gFiltLim < 0) ? 0.0f : (float)gFiltLim / 65536.0f;
  if (!lua_isnoneornil(L, 1)) {
    const float m = (float)luaL_checknumber(L, 1);
    gFiltLim = (m <= 0.0f) ? -1 : (int32_t)(m * 65536.0f);   // -1: no |du| passes the test => never filters
  }
  lua_pushnumber(L, old);
  return 1;
}

// ===== PHYSICS ===================================================================
#ifndef PHYS_PROFILE
#define PHYS_PROFILE 0   // 1 = prints broadphase/narrowphase/solver cost once per second on Serial
#endif
#define PHYS_ALLOC(n) heap_caps_calloc(1, (n), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)
// "Hot" arrays (the contact lists, ~46 KB, touched by every solver iteration). Default: PSRAM like everything else, because internal RAM
// is budgeted for Wi-Fi/BLE/TLS (OTA_TLS_MIN_FREE) and the 3D buffers. PHYS_CONTACTS_INTERNAL=1 puts them in internal RAM when
// PHYS_INTERNAL_RESERVE bytes would still remain (falls back to PSRAM on its own).
#ifndef PHYS_CONTACTS_INTERNAL
#define PHYS_CONTACTS_INTERNAL 0
#endif
#ifndef PHYS_INTERNAL_RESERVE
#define PHYS_INTERNAL_RESERVE (96 * 1024)
#endif
#if PHYS_CONTACTS_INTERNAL
static inline void* physAllocHot(size_t n) {
  void* p = nullptr;
  if (heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) > n + PHYS_INTERNAL_RESERVE &&
      heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) >= n)
    p = heap_caps_calloc(1, n, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  return p ? p : PHYS_ALLOC(n);
}
#define PHYS_ALLOC_HOT(n) physAllocHot(n)
#else
#define PHYS_ALLOC_HOT(n) PHYS_ALLOC(n)
#endif
#define PHYS_FREE(p)  heap_caps_free(p)
#define PHYS_NOW()    esp_timer_get_time()
#define PHYS_YIELD()  vTaskDelay(1)      // mesh grid build: lets the idle task / watchdog breathe
// PHYS_CORE_BEGIN ============================================================
// Rigid-body physics: no Lua, no hardware. Needs Vec3 {x,y,z} and PHYS_ALLOC/PHYS_FREE/PHYS_NOW/PHYS_YIELD.
// Shapes: round (sphere = capsule with no segment), box, plane, static triangle mesh (uniform grid).
// shortcut: no CCD (fast thin-wall tunnelling), no islands. Broadphase is sweep-and-prune on x over per-substep CACHED AABBs (plain pair loop below PHYS_SAP_MIN_BODIES or on candidate-buffer overflow);
// pairs are sorted back into (i,j) order so the warm start and event diffs behave exactly as before. The solver runs on a dense copy of the
// contact bodies' velocities/inertia (written back once per substep).
#define PHYS_FIXED_DT 0.016666667f
#define PHYS_MAX_STEPS 3
#define PHYS_MAX_CONTACTS 256
#define PHYS_MAX_PAIRS 128
#define PHYS_EVENTS 64
#ifndef PHYS_MAX_MESH_TRIS
#define PHYS_MAX_MESH_TRIS 6000
#endif
#define PHYS_SAP_MIN_BODIES 24   // below this many bodies the plain pair loop is cheaper than sweep-and-prune + sort
#ifndef PHYS_PAIR_CAP
#define PHYS_PAIR_CAP 4096       // candidate pairs buffered per substep by the sweep (overflow => this substep falls back to the O(n^2) loop)
#endif
#define PHYS_SLEEP_TIME 0.5f
#define PHYS_SLEEP_V2 0.02f
// ---- camera-distance savings (defaults; all can be changed at runtime from Lua, see Physics_SetMeshCull / Physics_SetAutoFreeze) ----
// Mesh colliders: triangles farther than PHYS_MESH_CULL_RADIUS (world units, ~metres) from the camera are skipped by the narrowphase.
// Rigid bodies: farther than PHYS_AUTOFREEZE_RADIUS from the camera they are frozen (no integration, no gravity, immovable); they thaw
// again once closer than PHYS_AUTOFREEZE_RADIUS * PHYS_AUTOFREEZE_HYST (hysteresis: no flicker on the border).
// The cull radius is larger than the freeze radius on purpose: a body that is still simulated never loses the terrain under it.
#ifndef PHYS_MESH_CULL_RADIUS
#define PHYS_MESH_CULL_RADIUS 60.0f
#endif
#ifndef PHYS_AUTOFREEZE_RADIUS
#define PHYS_AUTOFREEZE_RADIUS 50.0f
#endif
#ifndef PHYS_AUTOFREEZE_HYST
#define PHYS_AUTOFREEZE_HYST 0.9f
#endif

namespace phys {
typedef Vec3 V;
static inline V operator+(V a, V b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
static inline V operator-(V a, V b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
static inline V operator-(V a) { return {-a.x, -a.y, -a.z}; }
static inline V operator*(V a, float s) { return {a.x * s, a.y * s, a.z * s}; }
static inline float dot(V a, V b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline V cross(V a, V b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
static inline float len(V a) { return sqrtf(dot(a, a)); }
static inline V norm(V a) { float l = len(a); return l > 1e-12f ? a * (1.0f / l) : V{0, 1, 0}; }
// fminf/fmaxf are libm calls on Xtensa (NaN handling); a < b ? a : b is a compare + conditional move. Same result for every non-NaN input.
static inline float minf(float a, float b) { return b < a ? b : a; }
static inline float maxf(float a, float b) { return b > a ? b : a; }
static inline float clampf(float x, float a, float b) { return x < a ? a : (x > b ? b : x); }
static inline float& at(V& v, int i) { return (&v.x)[i]; }
static inline float at(const V& v, int i) { return (&v.x)[i]; }

struct Q { float x, y, z, w; };
static inline Q qmul(Q a, Q b) {
  return {a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y, a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
          a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w, a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}
static inline Q qconj(Q a) { return {-a.x, -a.y, -a.z, a.w}; }
static inline Q qnorm(Q a) {
  float l = sqrtf(a.x * a.x + a.y * a.y + a.z * a.z + a.w * a.w);
  if (l < 1e-12f) return {0, 0, 0, 1};
  l = 1.0f / l; return {a.x * l, a.y * l, a.z * l, a.w * l};
}
static inline V qrot(Q q, V v) { V u{q.x, q.y, q.z}; V t = cross(u, v) * 2.0f; return v + t * q.w + cross(u, t); }
// same convention as Model::getModelMatrix: R = Rz * Ry * Rx
static Q qFromEuler(V e) {
  Q x{sinf(e.x * .5f), 0, 0, cosf(e.x * .5f)}, y{0, sinf(e.y * .5f), 0, cosf(e.y * .5f)}, z{0, 0, sinf(e.z * .5f), cosf(e.z * .5f)};
  return qmul(z, qmul(y, x));
}
static V qToEuler(Q q) {
  const float r20 = 2 * (q.x * q.z - q.w * q.y), r21 = 2 * (q.y * q.z + q.w * q.x), r22 = 1 - 2 * (q.x * q.x + q.y * q.y);
  const float r10 = 2 * (q.x * q.y + q.w * q.z), r00 = 1 - 2 * (q.y * q.y + q.z * q.z);
  V e; e.y = asinf(clampf(-r20, -1, 1));
  if (fabsf(r20) < 0.99999f) { e.x = atan2f(r21, r22); e.z = atan2f(r10, r00); }
  else { e.x = atan2f(-2 * (q.y * q.z - q.w * q.x), 1 - 2 * (q.x * q.x + q.z * q.z)); e.z = 0; }  // gimbal lock
  return e;
}

enum { ROUND = 0, BOX = 1, PLANE = 2, MESH = 3 };

struct Mesh {
  float* tri = nullptr; int n = 0;              // 9 floats per triangle, WORLD space
  uint32_t *cs = nullptr, *ct = nullptr;        // grid: cell -> triangle ids (CSR)
  uint32_t* mark = nullptr; uint32_t stamp = 0;
  int g[3] = {1, 1, 1}; V mn{0, 0, 0}, mx{0, 0, 0}; float cell = 1, inv = 1; bool single = false;
};

struct Body {
  bool used = false, isStatic = false, kin = false, asleep = false;
  bool frozen = false;                           // auto-frozen by camera distance: behaves like a static body until the camera comes back
  bool onlyTrigger = false;                      // sensor: detects overlaps (events / touching) but is never solid: no impulses, no wake-ups
  bool noFreeze = false;                         // opt-out of auto-freeze AND of mesh triangle culling (e.g. the player)
  uint8_t type = ROUND; uint32_t gen = 0, layer = 1;
  V p{0, 0, 0}, v{0, 0, 0}, w{0, 0, 0}, pPrev{0, 0, 0}, force{0, 0, 0}; Q q{0, 0, 0, 1}, qPrev{0, 0, 0, 1};
  float invMass = 0; V invI{0, 0, 0};
  V off{0, 0, 0};                                // collider offset (local)
  float r = 0.5f, hs = 0;                        // round: radius, half segment length (along local Y)
  V half{0.5f, 0.5f, 0.5f};                      // box half extents
  V pn{0, 1, 0}; float pd = 0;                   // plane N.x = d
  Mesh* mesh = nullptr;
  float e = 0.3f, mu = 0.5f, sleepT = 0;
  bool lockP[3] = {false, false, false}, lockR[3] = {false, false, false}, lockRLocal = false;
};

struct Contact { int a, b; int sa, sb; V rA, rB; V n, p; float d, jn, jt0, jt1, kn, kt0, kt1, bias; V t0, t1; float mu; bool trig; };   // mu = sqrt(muA*muB), set in prepareContact; trig = a sensor is involved: reported, never solved; sa/sb = dense solver slots of a/b; rA/rB = contact point relative to each body (fixed during the iterations)
struct Pair { int a, b; float imp; V p; };
struct Ev { uint8_t kind; int a, b; V p; float imp; };   // kind: 0 begin, 1 end
struct Hit { int body, tri; V p, n; float t; };

struct BPBox { V mn, mx; };
struct SB;
struct World {
  Body* B; int nB;
  Contact *C, *P; int nC, nP;                    // C = this substep's contacts, P = previous substep's (pointers are swapped, never copied)
  Pair cur[PHYS_MAX_PAIRS], last[PHYS_MAX_PAIRS]; int nCur, nLast;
  Ev ev[PHYS_EVENTS]; int evHead, evN;
  V g; float acc; int iters, subs, cpp; int64_t budgetUs;
  // camera-distance savings (cam is refreshed by Physics_Step; hasCam=false => both features are inactive)
  V cam; bool hasCam;
  bool cullOn; float cullR;                      // mesh triangle culling
  bool freezeOn; float freezeR, freezeHyst; int nFrozen;   // body auto-freeze
  float (*Iw)[9];                                // world-space inverse inertia, computed lazily (see iwOf)
  uint32_t* iwStamp; uint32_t iwId;              // Iw[i] is valid for this substep iff iwStamp[i] == iwId
  struct SB* sb; int* sbOf; int nSb;             // dense solver bodies: v, w, inverse mass, world inverse inertia of the bodies that appear in contacts
  int* ord; uint8_t* inOrd; int nOrd;            // sweep-and-prune: bodies sorted by AABB min-x (persistent => insertion sort is ~O(n))
  uint32_t* pk;                                  // candidate pair keys (i << 16 | j) of the current substep
  BPBox* bp; uint8_t* inact;                     // per-substep broadphase cache: AABB of each body / "cannot move" flag (static, asleep, frozen)
  uint64_t usBroad, usNarrow, usSolve;
};
static World* W = nullptr;

// ---------------------------------------------------------------- shapes
struct Rd { V a, b; float r; };
struct Bx { V c, ax[3], h; };
static inline V wc(const Body& b) { return b.p + qrot(b.q, b.off); }
static Rd roundOf(const Body& b) { V c = wc(b), ax = qrot(b.q, V{0, 1, 0}) * b.hs; return {c - ax, c + ax, b.r}; }
static Bx boxOf(const Body& b) {
  Bx x; x.c = wc(b); x.h = b.half;
  x.ax[0] = qrot(b.q, V{1, 0, 0}); x.ax[1] = qrot(b.q, V{0, 1, 0}); x.ax[2] = qrot(b.q, V{0, 0, 1}); return x;
}
static V boxLocal(const Bx& x, V p) { V d = p - x.c; return {dot(d, x.ax[0]), dot(d, x.ax[1]), dot(d, x.ax[2])}; }
static V boxWorld(const Bx& x, V l) { return x.c + x.ax[0] * l.x + x.ax[1] * l.y + x.ax[2] * l.z; }
static V boxClamp(const Bx& x, V l) { return {clampf(l.x, -x.h.x, x.h.x), clampf(l.y, -x.h.y, x.h.y), clampf(l.z, -x.h.z, x.h.z)}; }
static void boxVerts(const Bx& x, V* o) {
  for (int i = 0; i < 8; ++i) o[i] = boxWorld(x, V{(i & 1) ? x.h.x : -x.h.x, (i & 2) ? x.h.y : -x.h.y, (i & 4) ? x.h.z : -x.h.z});
}

static void bodyAABB(const Body& b, V& mn, V& mx) {
  if (b.type == ROUND) {
    Rd s = roundOf(b);
    mn = {minf(s.a.x, s.b.x) - s.r, minf(s.a.y, s.b.y) - s.r, minf(s.a.z, s.b.z) - s.r};
    mx = {maxf(s.a.x, s.b.x) + s.r, maxf(s.a.y, s.b.y) + s.r, maxf(s.a.z, s.b.z) + s.r};
  } else if (b.type == BOX) {
    Bx x = boxOf(b); V e{0, 0, 0};
    for (int i = 0; i < 3; ++i) for (int k = 0; k < 3; ++k) at(e, k) += fabsf(at(x.ax[i], k)) * at(x.h, i);
    mn = x.c - e; mx = x.c + e;
  } else if (b.type == MESH) { mn = b.mesh->mn; mx = b.mesh->mx; }
  else { mn = {-1e9f, -1e9f, -1e9f}; mx = {1e9f, 1e9f, 1e9f}; }
}

// inertia from the shape alone (the offset does not move the centre of mass: the body point is the CoM)
static void setMass(Body& b, float mass) {
  if (b.isStatic || mass <= 0) { b.invMass = 0; b.invI = {0, 0, 0}; return; }
  b.invMass = 1.0f / mass;
  if (b.type == BOX) {
    V h = b.half;
    b.invI = {3.0f / (mass * (h.y * h.y + h.z * h.z)), 3.0f / (mass * (h.x * h.x + h.z * h.z)), 3.0f / (mass * (h.x * h.x + h.y * h.y))};
  } else {  // sphere / capsule ~ solid cylinder of the same total height
    float r = b.r, H = 2 * (b.hs + r), ixz = mass * (3 * r * r + H * H) / 12.0f, iy = 0.5f * mass * r * r;
    if (b.hs == 0) ixz = iy = 0.4f * mass * r * r;
    b.invI = {1.0f / ixz, 1.0f / iy, 1.0f / ixz};
  }
}

static void freeMesh(Mesh* m) {
  if (!m) return;
  PHYS_FREE(m->tri); PHYS_FREE(m->cs); PHYS_FREE(m->ct); PHYS_FREE(m->mark); PHYS_FREE(m);
}

// Builds the grid over `n` world-space triangles (9 floats each, already owned by m). Yields every 512 triangles.
static bool meshBuildGrid(Mesh* m) {
  const int n = m->n; V mn{1e30f, 1e30f, 1e30f}, mx{-1e30f, -1e30f, -1e30f};
  for (int i = 0; i < n * 3; ++i) {
    for (int k = 0; k < 3; ++k) { float c = m->tri[i * 3 + k]; if (c < at(mn, k)) at(mn, k) = c; if (c > at(mx, k)) at(mx, k) = c; }
  }
  m->mn = mn; m->mx = mx;
  V ex = mx - mn; float me = maxf(ex.x, maxf(ex.y, ex.z)); if (me < 1e-3f) me = 1e-3f;
  float cell = me / 16.0f; long cells;
  for (;;) {
    cells = 1; for (int k = 0; k < 3; ++k) { m->g[k] = (int)(at(ex, k) / cell) + 1; cells *= m->g[k]; }
    if (cells <= 4L * n + 64) break;
    cell *= 1.5f;
  }
  m->cell = cell; m->inv = 1.0f / cell;   // multiply instead of divide in the hot grid lookups (monotonic: build and query agree)
  m->cs = (uint32_t*)PHYS_ALLOC((size_t)(cells + 1) * 4); m->mark = (uint32_t*)PHYS_ALLOC((size_t)n * 4);
  if (!m->cs || !m->mark) return false;
  memset(m->cs, 0, (size_t)(cells + 1) * 4); memset(m->mark, 0, (size_t)n * 4);
  auto range = [&](int t, int* lo, int* hi) {
    for (int k = 0; k < 3; ++k) {
      float a = minf(m->tri[t * 9 + k], minf(m->tri[t * 9 + 3 + k], m->tri[t * 9 + 6 + k]));
      float b = maxf(m->tri[t * 9 + k], maxf(m->tri[t * 9 + 3 + k], m->tri[t * 9 + 6 + k]));
      lo[k] = (int)((a - at(mn, k)) * m->inv); hi[k] = (int)((b - at(mn, k)) * m->inv);
      if (hi[k] >= m->g[k]) hi[k] = m->g[k] - 1;
    }
  };
  for (int pass = 0; pass < 2; ++pass) {
    if (pass == 1) {
      uint32_t s = 0; for (long c = 0; c <= cells; ++c) { uint32_t k = m->cs[c]; m->cs[c] = s; s += k; }
      m->ct = (uint32_t*)PHYS_ALLOC((size_t)s * 4 + 4); if (!m->ct) return false;
    }
    uint32_t* fill = nullptr;
    if (pass == 1) { fill = (uint32_t*)PHYS_ALLOC((size_t)cells * 4); if (!fill) return false; memcpy(fill, m->cs, (size_t)cells * 4); }
    for (int t = 0; t < n; ++t) {
      int lo[3], hi[3]; range(t, lo, hi);
      for (int z = lo[2]; z <= hi[2]; ++z) for (int y = lo[1]; y <= hi[1]; ++y) for (int x = lo[0]; x <= hi[0]; ++x) {
        long c = ((long)z * m->g[1] + y) * m->g[0] + x;
        if (pass == 0) m->cs[c]++; else m->ct[fill[c]++] = (uint32_t)t;
      }
      if ((t & 511) == 511) PHYS_YIELD();
    }
    if (pass == 1) PHYS_FREE(fill);
  }
  return true;
}

// calls f(triId) once per triangle whose cells overlap [lo,hi]; f returns false to stop
template <class F> static void meshQuery(Mesh* m, V lo, V hi, F f) {
  int a[3], b[3];
  for (int k = 0; k < 3; ++k) {
    a[k] = (int)floorf((at(lo, k) - at(m->mn, k)) * m->inv); b[k] = (int)floorf((at(hi, k) - at(m->mn, k)) * m->inv);
    if (a[k] < 0) a[k] = 0; if (b[k] >= m->g[k]) b[k] = m->g[k] - 1; if (a[k] > b[k]) return;
  }
  if (a[0] == b[0] && a[1] == b[1] && a[2] == b[2]) {   // one cell: each triangle is listed once => no dedupe needed
    const long c = ((long)a[2] * m->g[1] + a[1]) * m->g[0] + a[0];
    for (uint32_t i = m->cs[c], e = m->cs[c + 1]; i < e; ++i) if (!f((int)m->ct[i])) return;
    return;
  }
  ++m->stamp;
  for (int z = a[2]; z <= b[2]; ++z) for (int y = a[1]; y <= b[1]; ++y) for (int x = a[0]; x <= b[0]; ++x) {
    long c = ((long)z * m->g[1] + y) * m->g[0] + x;
    for (uint32_t i = m->cs[c]; i < m->cs[c + 1]; ++i) {
      uint32_t t = m->ct[i]; if (m->mark[t] == m->stamp) continue; m->mark[t] = m->stamp;
      if (!f((int)t)) return;
    }
  }
}

// ---------------------------------------------------------------- narrowphase
static V closestTri(V p, V a, V b, V c) {
  V ab = b - a, ac = c - a, ap = p - a; float d1 = dot(ab, ap), d2 = dot(ac, ap);
  if (d1 <= 0 && d2 <= 0) return a;
  V bp = p - b; float d3 = dot(ab, bp), d4 = dot(ac, bp);
  if (d3 >= 0 && d4 <= d3) return b;
  float vc = d1 * d4 - d3 * d2;
  if (vc <= 0 && d1 >= 0 && d3 <= 0) return a + ab * (d1 / (d1 - d3));
  V cp = p - c; float d5 = dot(ab, cp), d6 = dot(ac, cp);
  if (d6 >= 0 && d5 <= d6) return c;
  float vb = d5 * d2 - d1 * d6;
  if (vb <= 0 && d2 >= 0 && d6 <= 0) return a + ac * (d2 / (d2 - d6));
  float va = d3 * d6 - d5 * d4;
  if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0) return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));
  float den = 1.0f / (va + vb + vc); return a + ab * (vb * den) + ac * (vc * den);
}
static void closestSegSeg(V p1, V q1, V p2, V q2, V& c1, V& c2) {
  V d1 = q1 - p1, d2 = q2 - p2, r = p1 - p2; float a = dot(d1, d1), e = dot(d2, d2), f = dot(d2, r), s, t;
  if (a <= 1e-8f && e <= 1e-8f) { c1 = p1; c2 = p2; return; }
  if (a <= 1e-8f) { s = 0; t = clampf(f / e, 0, 1); }
  else {
    float c = dot(d1, r);
    if (e <= 1e-8f) { t = 0; s = clampf(-c / a, 0, 1); }
    else {
      float b = dot(d1, d2), den = a * e - b * b;
      s = den > 1e-8f ? clampf((b * f - c * e) / den, 0, 1) : 0; t = (b * s + f) / e;
      if (t < 0) { t = 0; s = clampf(-c / a, 0, 1); } else if (t > 1) { t = 1; s = clampf((b - c) / a, 0, 1); }
    }
  }
  c1 = p1 + d1 * s; c2 = p2 + d2 * t;
}

static void addC(int a, int b, V n, V p, float d, int start) {
  if (d <= 0) return;
  for (int i = start; i < W->nC; ++i) {   // merge near-duplicates (shared triangle edges, box corners)
    Contact& c = W->C[i]; V dp = c.p - p;
    if (dot(c.n, n) > 0.9f && dot(dp, dp) < 0.0225f) { if (d > c.d) { c.n = n; c.p = p; c.d = d; } return; }
  }
  if (W->nC >= PHYS_MAX_CONTACTS) return;
  Contact& c = W->C[W->nC++]; memset(&c, 0, sizeof(c)); c.a = a; c.b = b; c.n = n; c.p = p; c.d = d;
}
static void trimC(int start) {   // keep only the deepest `cpp` contacts of the pair
  while (W->nC - start > W->cpp) {
    int w = start; for (int i = start + 1; i < W->nC; ++i) if (W->C[i].d < W->C[w].d) w = i;
    W->C[w] = W->C[--W->nC];
  }
}

static void roundRound(int ia, int ib) {
  Rd A = roundOf(W->B[ia]), B = roundOf(W->B[ib]); V c1, c2; closestSegSeg(A.a, A.b, B.a, B.b, c1, c2);
  V d = c2 - c1; float dist = len(d), rr = A.r + B.r; if (dist >= rr) return;
  V n = dist > 1e-6f ? d * (1.0f / dist) : V{0, 1, 0};
  addC(ia, ib, n, (c1 + n * A.r + c2 - n * B.r) * 0.5f, rr - dist, W->nC);
}

// Minimum of a unimodal f on [0,1] by golden-section search: 1 new evaluation per iteration (ternary needs 2), so `it` iterations shrink
// the bracket by 0.618^it for it+2 evaluations. Returns the middle of the final bracket.
template <class F> static float goldenMin(F f, int it) {
  const float gr = 0.61803398875f;
  float lo = 0, hi = 1, x1 = hi - gr * (hi - lo), x2 = lo + gr * (hi - lo), f1 = f(x1), f2 = f(x2);
  for (int i = 0; i < it; ++i) {
    if (f1 < f2) { hi = x2; x2 = x1; f2 = f1; x1 = hi - gr * (hi - lo); f1 = f(x1); }
    else         { lo = x1; x1 = x2; f1 = f2; x2 = lo + gr * (hi - lo); f2 = f(x2); }
  }
  return (lo + hi) * 0.5f;
}

static void roundBox(int ia, int ib) {
  Rd s = roundOf(W->B[ia]); Bx x = boxOf(W->B[ib]); V la = boxLocal(x, s.a), lb = boxLocal(x, s.b);
  auto d2f = [&](V l) { V c = boxClamp(x, l) - l; return dot(c, c); };
  float u = 0.5f;
  if (dot(lb - la, lb - la) > 1e-8f)   // distance to a convex set is convex along the segment
    u = goldenMin([&](float t) { return d2f(la + (lb - la) * t); }, 12);   // 12 golden ~ 14 ternary, half the evaluations
  V l = la + (lb - la) * u, cl = boxClamp(x, l), dv = l - cl; float d2 = dot(dv, dv);
  if (d2 >= s.r * s.r) return;
  V nl, pw; float depth;
  if (d2 > 1e-10f) { float dd = sqrtf(d2); nl = dv * (1.0f / dd); depth = s.r - dd; pw = boxWorld(x, cl); }
  else {   // centre inside the box: leave through the nearest face
    float m = 1e9f; int k = 0; float sg = 1;
    for (int i = 0; i < 3; ++i) { float pen = at(x.h, i) - fabsf(at(l, i)); if (pen < m) { m = pen; k = i; sg = at(l, i) < 0 ? -1.0f : 1.0f; } }
    nl = {0, 0, 0}; at(nl, k) = sg; depth = s.r + m; pw = boxWorld(x, l);
  }
  V nw = x.ax[0] * nl.x + x.ax[1] * nl.y + x.ax[2] * nl.z;   // box -> round
  addC(ia, ib, -nw, pw, depth, W->nC);
}

static void roundPlane(int ia, int ib) {
  Rd s = roundOf(W->B[ia]); const Body& P = W->B[ib]; int st = W->nC; V pts[2] = {s.a, s.b};
  for (int i = 0; i < (W->B[ia].hs > 0 ? 2 : 1); ++i) {
    float sd = dot(P.pn, pts[i]) - P.pd;
    if (sd < s.r) addC(ia, ib, -P.pn, pts[i] - P.pn * sd, s.r - sd, st);
  }
}
static void boxPlane(int ia, int ib) {
  Bx x = boxOf(W->B[ia]); const Body& P = W->B[ib]; V vt[8]; boxVerts(x, vt); int st = W->nC;
  for (int i = 0; i < 8; ++i) { float sd = dot(P.pn, vt[i]) - P.pd; if (sd < 0) addC(ia, ib, -P.pn, vt[i] - P.pn * sd, -sd, st); }
  trimC(st);
}

static bool insideBox(const Bx& x, V p, float m) {
  V l = boxLocal(x, p); return fabsf(l.x) <= x.h.x + m && fabsf(l.y) <= x.h.y + m && fabsf(l.z) <= x.h.z + m;
}
static float radOn(const Bx& x, V n) { return x.h.x * fabsf(dot(n, x.ax[0])) + x.h.y * fabsf(dot(n, x.ax[1])) + x.h.z * fabsf(dot(n, x.ax[2])); }

static void boxBox(int ia, int ib) {
  Bx A = boxOf(W->B[ia]), B = boxOf(W->B[ib]); V d = B.c - A.c, best{0, 1, 0}; float bestOv = 0, bestScore = 1e9f;
  for (int k = 0; k < 15; ++k) {
    V n;
    if (k < 3) n = A.ax[k]; else if (k < 6) n = B.ax[k - 3];
    else { n = cross(A.ax[(k - 6) / 3], B.ax[(k - 6) % 3]); if (dot(n, n) < 1e-6f) continue; n = norm(n); }
    float ov = radOn(A, n) + radOn(B, n) - fabsf(dot(d, n));
    if (ov <= 0) return;
    float score = k < 6 ? ov : ov * 1.1f + 0.005f;     // prefer face axes: edge axes jitter
    if (score < bestScore) { bestScore = score; bestOv = ov; best = dot(d, n) < 0 ? -n : n; }
  }
  V n = best; int st = W->nC; V vt[8];
  float minB = dot(B.c, n) - radOn(B, n), maxA = dot(A.c, n) + radOn(A, n);
  boxVerts(A, vt); for (int i = 0; i < 8; ++i) if (insideBox(B, vt[i], 0.02f)) addC(ia, ib, n, vt[i], dot(vt[i], n) - minB, st);
  boxVerts(B, vt); for (int i = 0; i < 8; ++i) if (insideBox(A, vt[i], 0.02f)) addC(ia, ib, n, vt[i], maxA - dot(vt[i], n), st);
  if (W->nC == st) {   // edge-edge: no corner inside the other box
    V sa = A.c, sb = B.c;
    for (int i = 0; i < 3; ++i) { sa = sa + A.ax[i] * (dot(n, A.ax[i]) >= 0 ? at(A.h, i) : -at(A.h, i)); sb = sb - B.ax[i] * (dot(n, B.ax[i]) >= 0 ? at(B.h, i) : -at(B.h, i)); }
    addC(ia, ib, n, (sa + sb) * 0.5f, bestOv, st);
  }
  trimC(st);
}

static void roundTri(int ia, int ib, const float* t, const Mesh* m, const Rd& s, int st) {
  V a{t[0], t[1], t[2]}, b{t[3], t[4], t[5]}, c{t[6], t[7], t[8]}, N = cross(b - a, c - a); float nl = len(N);
  if (nl < 1e-9f) return;
  N = N * (1.0f / nl);   // front face = counter-clockwise, as the rasteriser's default culling
  // Early out: the distance from any point to the triangle is >= its distance to the triangle's plane, and the plane distance is linear
  // along the segment. Both ends at least r away on the same side => no contact, skipping the golden-section search (12 closestTri calls).
  const float da = dot(s.a - a, N), db = dot(s.b - a, N);
  if ((da >= s.r && db >= s.r) || (da <= -s.r && db <= -s.r)) return;
  V sd = s.b - s.a; float u = 0.5f;
  auto d2f = [&](float uu) { V p = s.a + sd * uu, d = p - closestTri(p, a, b, c); return dot(d, d); };
  if (dot(sd, sd) > 1e-8f) u = goldenMin(d2f, 10);   // 10 golden ~ 12 ternary (0.0081 vs 0.0077 of the segment), 12 evaluations instead of 24
  V P = s.a + sd * u, cq = closestTri(P, a, b, c), dv = P - cq; float d2 = dot(dv, dv), side = dot(P - a, N);
  if (d2 >= s.r * s.r || (m->single && side < 0)) return;
  V nrm; float depth;
  if (d2 > 1e-10f) { float dd = sqrtf(d2); nrm = dv * (1.0f / dd); depth = s.r - dd; }
  else { nrm = side >= 0 ? N : -N; depth = s.r; }
  addC(ia, ib, -nrm, cq, depth, st);
}

static void boxTri(int ia, int ib, const float* t, const Mesh* m, const Bx& X, const V* vt, int st) {
  V a{t[0], t[1], t[2]}, b{t[3], t[4], t[5]}, c{t[6], t[7], t[8]}, N = cross(b - a, c - a); float nl = len(N);
  if (nl < 1e-9f) return;
  N = N * (1.0f / nl);
  if (m->single && dot(X.c - a, N) < 0) return;
  V e[3] = {b - a, c - b, a - c}, bn{0, 1, 0}; float bestOv = 0, bestScore = 1e9f; int bestK = 0;
  for (int k = 0; k < 13; ++k) {
    V n;
    if (k == 0) n = N; else if (k < 4) n = X.ax[k - 1];
    else { n = cross(X.ax[(k - 4) / 3], e[(k - 4) % 3]); if (dot(n, n) < 1e-10f) continue; n = norm(n); }
    float cb = dot(X.c, n), rb = radOn(X, n), t0 = dot(a, n), t1 = dot(b, n), t2 = dot(c, n);
    float tmin = minf(t0, minf(t1, t2)), tmax = maxf(t0, maxf(t1, t2));
    float o1 = cb + rb - tmin, o2 = tmax - (cb - rb);   // o1: tri lies on +n side, o2: on -n side
    if (o1 <= 0 || o2 <= 0) return;
    float ov = minf(o1, o2), score = k < 4 ? ov : ov * 1.1f + 0.005f;
    if (score < bestScore) { bestScore = score; bestOv = ov; bestK = k; bn = o1 < o2 ? n : -n; }
  }
  // bn points box -> triangle; contacts = box corners that reach deepest along bn
  float sup = -1e30f; for (int i = 0; i < 8; ++i) sup = maxf(sup, dot(vt[i], bn));
  float tmin = minf(dot(a, bn), minf(dot(b, bn), dot(c, bn)));
  for (int i = 0; i < 8; ++i) {
    if (dot(vt[i], bn) < sup - 0.02f) continue;
    if (bestK == 0) {   // face contact: only corners that really sit over this triangle (no ghost hits past its edge)
      V q = vt[i] - N * dot(vt[i] - a, N); V c1 = closestTri(q, a, b, c) - q;
      if (dot(c1, c1) > 1e-6f) continue;
    }
    addC(ia, ib, bn, vt[i], dot(vt[i], bn) - tmin, st);
  }
  (void)bestOv;
}

// true if the triangle's AABB does not touch [lo,hi]. A contact needs real penetration, so such a triangle can never touch the body
// (the grid cells are coarse and return many triangles that are nowhere near it: this is much cheaper than the capsule search / SAT).
static inline bool triOutsideBox(const float* t, const V& lo, const V& hi) {
  for (int k = 0; k < 3; ++k) {
    const float mn = minf(t[k], minf(t[3 + k], t[6 + k])), mx = maxf(t[k], maxf(t[3 + k], t[6 + k]));
    if (mn > at(hi, k) || mx < at(lo, k)) return true;
  }
  return false;
}

static void bodyVsMesh(int ia, int ib) {
  Body& A = W->B[ia]; Mesh* m = W->B[ib].mesh; V lo = W->bp[ia].mn, hi = W->bp[ia].mx; int st = W->nC;   // AABB cached by subStep
  // Camera-distance culling: triangles whose AABB is farther than R from the camera are ignored. The grid query box is clipped to the
  // camera's cube first (so far cells are never even visited); the per-triangle test is sphere-vs-AABB, which keeps huge triangles
  // (a floor under the camera) alive even when their centroid is far away.
  // Bodies that opt out of auto-freeze (noFreeze) and kinematic bodies are never culled: they may legitimately be far from the camera.
  // With auto-freeze on, R is raised to freezeR + the body's own extent: any body still being simulated keeps every triangle it touches.
  float R2 = 0; const bool cull = W->hasCam && W->cullOn && !A.noFreeze && !A.kin;
  if (cull) {
    float R = W->cullR; if (W->freezeOn) R = maxf(R, W->freezeR + 0.5f * len(hi - lo));
    R2 = R * R;
    for (int k = 0; k < 3; ++k) {
      const float c = at(W->cam, k);
      if (at(lo, k) < c - R) at(lo, k) = c - R;
      if (at(hi, k) > c + R) at(hi, k) = c + R;
      if (at(lo, k) > at(hi, k)) return;   // body box completely outside the camera's range: nothing to test
    }
  }
  // One pass over the triangle's bounds serves both tests: the body's box (grid cells are coarse) and the camera sphere.
  // true = skip the triangle.
  auto skipTri = [&](const float* t) {
    float d2 = 0;
    for (int k = 0; k < 3; ++k) {
      const float mn = minf(t[k], minf(t[3 + k], t[6 + k])), mx = maxf(t[k], maxf(t[3 + k], t[6 + k]));
      if (mn > at(hi, k) || mx < at(lo, k)) return true;
      if (cull) { const float c = at(W->cam, k), d = c < mn ? mn - c : (c > mx ? c - mx : 0.0f); d2 += d * d; }
    }
    return cull && d2 > R2;
  };
  if (A.type == ROUND) {
    Rd s = roundOf(A);
    meshQuery(m, lo, hi, [&](int t) { const float* f = m->tri + t * 9; if (skipTri(f)) return true; roundTri(ia, ib, f, m, s, st); return true; });
  } else {
    Bx X = boxOf(A); V vt[8]; boxVerts(X, vt);
    meshQuery(m, lo, hi, [&](int t) { const float* f = m->tri + t * 9; if (skipTri(f)) return true; boxTri(ia, ib, f, m, X, vt, st); return true; });
  }
  trimC(st);
}

static void wakeBody(Body& b) { b.asleep = false; b.sleepT = 0; }
static inline float speed2(const Body& b) { return dot(b.v, b.v) + dot(b.w, b.w) * 0.25f; }

// Shape dispatch only (no sleeping / trigger logic): appends the contacts of the pair to W->C.
static void narrow(int ia, int ib) {
  Body *A = &W->B[ia], *B = &W->B[ib];
  if (A->type > B->type) { int t = ia; ia = ib; ib = t; A = &W->B[ia]; B = &W->B[ib]; }
  const int st = W->nC;
  switch (A->type * 4 + B->type) {
    case ROUND * 4 + ROUND: roundRound(ia, ib); break;
    case ROUND * 4 + BOX: roundBox(ia, ib); break;
    case ROUND * 4 + PLANE: roundPlane(ia, ib); break;
    case ROUND * 4 + MESH: case BOX * 4 + MESH: bodyVsMesh(ia, ib); break;
    case BOX * 4 + BOX: boxBox(ia, ib); break;
    case BOX * 4 + PLANE: boxPlane(ia, ib); break;
    default: break;   // plane/mesh vs plane/mesh: both static
  }
  trimC(st);
}
static void collide(int ia, int ib) {
  Body *A = &W->B[ia], *B = &W->B[ib];
  const bool trig = A->onlyTrigger || B->onlyTrigger;
  if (A->type > B->type) { int t = ia; ia = ib; ib = t; A = &W->B[ia]; B = &W->B[ib]; }
  const bool pa = A->isStatic || A->asleep || A->frozen, pb = B->isStatic || B->asleep || B->frozen;   // frozen: immovable, never woken
  if (trig) {
    // a sensor must keep reporting a sleeping body inside it, so only static/frozen pairs are skipped; and it never wakes anybody
    if ((A->isStatic || A->frozen) && (B->isStatic || B->frozen)) return;
  } else {
    if (pa && pb) return;
    if (A->asleep && !B->isStatic && speed2(*B) > PHYS_SLEEP_V2) wakeBody(*A);
    if (B->asleep && !A->isStatic && speed2(*A) > PHYS_SLEEP_V2) wakeBody(*B);
    if (A->asleep && B->asleep) return;
  }
  const int st = W->nC;
  narrow(ia, ib);
  if (trig) for (int i = st; i < W->nC; ++i) W->C[i].trig = true;
}
// True when the two bodies overlap right now (shapes in contact, penetration > 0). Works for solid and trigger bodies, awake or asleep,
// independent of step timing: it runs the narrowphase on the current poses into the free tail of the contact array and discards it.
static bool touching(int ia, int ib) {
  if (!W || ia == ib || ia < 0 || ib < 0 || ia >= W->nB || ib >= W->nB || !W->B[ia].used || !W->B[ib].used) return false;
  const Body &A = W->B[ia], &B = W->B[ib];
  if (A.type >= PLANE && B.type >= PLANE) return false;
  V amn, amx, bmn, bmx; bodyAABB(A, amn, amx); bodyAABB(B, bmn, bmx);
  if (amn.x > bmx.x || bmn.x > amx.x || amn.y > bmx.y || bmn.y > amx.y || amn.z > bmx.z || bmn.z > amx.z) return false;
  const int st = W->nC;
  if (st >= PHYS_MAX_CONTACTS) {   // scratch space exhausted (extreme scene): fall back to the pair list of the last substep
    for (int k = 0; k < W->nLast; ++k) if ((W->last[k].a == ia && W->last[k].b == ib) || (W->last[k].a == ib && W->last[k].b == ia)) return true;
    return false;
  }
  narrow(ia, ib);
  const bool hit = W->nC > st; W->nC = st; return hit;
}

// ---------------------------------------------------------------- solver
static void invInertiaWorld(const Body& b, float* o) {
  // invMass == 0 (static, kinematic, mass <= 0) always has invI == 0 too, so the matrix is zero: skip the maths
  if (b.frozen || b.invMass == 0) { for (int i = 0; i < 9; ++i) o[i] = 0.0f; return; }
  V iv = b.invI;
  // the 3 rotated axes straight from the quaternion (same result as 3 qrot calls, with the products shared)
  const float x = b.q.x, y = b.q.y, z = b.q.z, w = b.q.w;
  const float xx = x * x, yy = y * y, zz = z * z, xy = x * y, xz = x * z, yz = y * z, wx = w * x, wy = w * y, wz = w * z;
  const V ax[3] = {V{1 - 2 * (yy + zz), 2 * (xy + wz), 2 * (xz - wy)},
                   V{2 * (xy - wz), 1 - 2 * (xx + zz), 2 * (yz + wx)},
                   V{2 * (xz + wy), 2 * (yz - wx), 1 - 2 * (xx + yy)}};
  if (b.lockRLocal) for (int k = 0; k < 3; ++k) if (b.lockR[k]) at(iv, k) = 0;
  for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) {
    float s = 0; for (int k = 0; k < 3; ++k) s += at(ax[k], r) * at(iv, k) * at(ax[k], c);
    o[r * 3 + c] = (!b.lockRLocal && (b.lockR[r] || b.lockR[c])) ? 0.0f : s;
  }
}
// Iw[i] on demand: only bodies that actually appear in a contact pay for it (before: every body, every substep). The orientation does not
// change between the start of the substep and the integration at its end, so the value equals the old eager one.
static const float* iwOf(int i) {
  if (W->iwStamp[i] != W->iwId) { invInertiaWorld(W->B[i], W->Iw[i]); W->iwStamp[i] = W->iwId; }
  return W->Iw[i];
}
static inline V mulI(const float* m, V v) { return {m[0] * v.x + m[1] * v.y + m[2] * v.z, m[3] * v.x + m[4] * v.y + m[5] * v.z, m[6] * v.x + m[7] * v.y + m[8] * v.z}; }
static inline V invMassV(const Body& b) { float m = b.frozen ? 0.0f : b.invMass; return {b.lockP[0] ? 0 : m, b.lockP[1] ? 0 : m, b.lockP[2] ? 0 : m}; }
static inline V mulc(V a, V b) { return {a.x * b.x, a.y * b.y, a.z * b.z}; }

// Dense solver body. Body is a ~250 B struct in PSRAM; the iterations only need these 80 B, packed next to each other for the few bodies that
// really are in contact. v/w are copied in when the body first shows up in a contact and written back once after the last iteration.
struct SB { V v, w, im; float Iw[9]; int body, dyn; };
static inline V velAtS(const SB& b, V r) { return b.v + cross(b.w, r); }
static int solverSlot(int i) {
  int s = W->sbOf[i]; if (s >= 0) return s;
  s = W->nSb++; W->sbOf[i] = s;
  const Body& b = W->B[i]; SB& x = W->sb[s];
  x.v = b.v; x.w = b.w; x.body = i;
  x.dyn = (b.invMass != 0 && !b.frozen) ? 1 : 0;
  // frozen / invMass == 0: im and Iw are exactly zero, so applying an impulse adds 0 (same as the old early return)
  x.im = invMassV(b); memcpy(x.Iw, iwOf(i), sizeof(x.Iw));
  return s;
}
static inline void applyImpS(SB& b, V J, V r, float sgn) {
  b.v = b.v + mulc(b.im, J) * sgn; b.w = b.w + mulI(b.Iw, cross(r, J)) * sgn;
}

static void prepareContact(Contact& c, float h) {
  Body &A = W->B[c.a], &B = W->B[c.b]; V rA = c.p - A.p, rB = c.p - B.p, n = c.n;
  c.sa = solverSlot(c.a); c.sb = solverSlot(c.b); c.rA = rA; c.rB = rB;
  SB &SA = W->sb[c.sa], &SBb = W->sb[c.sb];
  V t0 = fabsf(n.x) > 0.7f ? cross(n, V{0, 1, 0}) : cross(n, V{1, 0, 0}); c.t0 = norm(t0); c.t1 = cross(n, c.t0);
  const float *IwA = SA.Iw, *IwB = SBb.Iw; const V ia = SA.im, ib = SBb.im;
  c.mu = sqrtf(A.mu * B.mu);   // was recomputed on every solver iteration
  auto eff = [&](V d) {
    V ra = cross(rA, d), rb = cross(rB, d);
    return dot(d, mulc(d, ia)) + dot(d, mulc(d, ib)) + dot(cross(mulI(IwA, ra), rA), d) + dot(cross(mulI(IwB, rb), rB), d);
  };
  float kn = eff(n), k0 = eff(c.t0), k1 = eff(c.t1);
  c.kn = kn > 1e-9f ? 1.0f / kn : 0; c.kt0 = k0 > 1e-9f ? 1.0f / k0 : 0; c.kt1 = k1 > 1e-9f ? 1.0f / k1 : 0;
  float vn = dot(velAtS(SBb, rB) - velAtS(SA, rA), n), e = maxf(A.e, B.e);
  float bias = minf(0.2f / h * maxf(c.d - 0.005f, 0), 3.0f);
  c.bias = (vn < -1.0f) ? maxf(bias, -e * vn) : bias;
  V J = n * c.jn + c.t0 * c.jt0 + c.t1 * c.jt1;   // warm start
  applyImpS(SA, J, rA, -1); applyImpS(SBb, J, rB, +1);
}
static void solveContact(Contact& c) {
  if (c.kn == 0) return;
  SB &A = W->sb[c.sa], &B = W->sb[c.sb]; const V rA = c.rA, rB = c.rB;
  float vn = dot(velAtS(B, rB) - velAtS(A, rA), c.n), l = c.kn * (c.bias - vn), old = c.jn;
  c.jn = maxf(old + l, 0); l = c.jn - old; V J = c.n * l; applyImpS(A, J, rA, -1); applyImpS(B, J, rB, +1);
  float lim = c.mu * c.jn;
  V dv = velAtS(B, rB) - velAtS(A, rA);
  float o0 = c.jt0, o1 = c.jt1;
  c.jt0 = clampf(o0 - c.kt0 * dot(dv, c.t0), -lim, lim);
  V J0 = c.t0 * (c.jt0 - o0); applyImpS(A, J0, rA, -1); applyImpS(B, J0, rB, +1);
  dv = velAtS(B, rB) - velAtS(A, rA);
  c.jt1 = clampf(o1 - c.kt1 * dot(dv, c.t1), -lim, lim);
  V J1 = c.t1 * (c.jt1 - o1); applyImpS(A, J1, rA, -1); applyImpS(B, J1, rB, +1);
}

static void pushEvent(uint8_t kind, const Pair& p) {
  if (W->evN >= PHYS_EVENTS) return;
  Ev& e = W->ev[(W->evHead + W->evN++) % PHYS_EVENTS]; e = {kind, p.a, p.b, p.p, p.imp};
}
static void updateEvents() {
  W->nCur = 0;
  for (int i = 0; i < W->nC; ++i) {
    Contact& c = W->C[i];
    // contacts of one pair are contiguous (pairs are generated in (i,j) order), so the pair is almost always the last entry: O(1) hit
    int k = W->nCur - 1;
    if (k < 0 || !(W->cur[k].a == c.a && W->cur[k].b == c.b)) {
      k = 0; while (k < W->nCur && !(W->cur[k].a == c.a && W->cur[k].b == c.b)) ++k;
      if (k == W->nCur) { if (k >= PHYS_MAX_PAIRS) continue; W->cur[k] = {c.a, c.b, 0, c.p}; W->nCur++; }
    }
    W->cur[k].imp += c.jn; W->cur[k].p = c.p;
  }
  // steady state (same pairs in the same order as last substep): no begin/end events possible, skip the two quadratic diffs
  bool same = (W->nCur == W->nLast);
  for (int i = 0; same && i < W->nCur; ++i) same = (W->cur[i].a == W->last[i].a && W->cur[i].b == W->last[i].b);
  if (!same) {
    for (int i = 0; i < W->nCur; ++i) {
      int k = 0; while (k < W->nLast && !(W->last[k].a == W->cur[i].a && W->last[k].b == W->cur[i].b)) ++k;
      if (k == W->nLast) pushEvent(0, W->cur[i]);
    }
    for (int i = 0; i < W->nLast; ++i) {
      int k = 0; while (k < W->nCur && !(W->cur[k].a == W->last[i].a && W->cur[k].b == W->last[i].b)) ++k;
      if (k == W->nCur && W->B[W->last[i].a].used && W->B[W->last[i].b].used) pushEvent(1, W->last[i]);
    }
  }
  memcpy(W->last, W->cur, sizeof(Pair) * W->nCur); W->nLast = W->nCur;
}

static void subStep(float h) {
  Body* B = W->B; const int n = W->nB;
  const float damp = 1.0f / (1.0f + 0.5f * h);   // angular damping: one division per substep, not per body
  for (int i = 0; i < n; ++i) {
    Body& b = B[i]; if (!b.used || b.isStatic || b.kin || b.asleep || b.frozen || b.invMass == 0) continue;
    V a = W->g + b.force * b.invMass;
    for (int k = 0; k < 3; ++k) if (!b.lockP[k]) at(b.v, k) += at(a, k) * h;
    b.w = b.w * damp;
  }
  int64_t t0 = PHYS_NOW();
  { Contact* t = W->C; W->C = W->P; W->P = t; }   // swap instead of copying ~22KB of contacts
  W->nP = W->nC; W->nC = 0;
  if (++W->iwId == 0) { memset(W->iwStamp, 0, sizeof(uint32_t) * W->nB); W->iwId = 1; }   // invalidate the lazy Iw cache
  W->nSb = 0; memset(W->sbOf, 0xFF, sizeof(int) * W->nB);                                   // forget last substep's solver slots
  // one AABB per body per substep (before: recomputed for every (i,j) pair) + "both inactive" flag
  for (int i = 0; i < n; ++i) {
    if (!B[i].used) continue;
    bodyAABB(B[i], W->bp[i].mn, W->bp[i].mx);
    W->inact[i] = ((B[i].isStatic || B[i].asleep || B[i].frozen) && !B[i].onlyTrigger) ? 1 : 0;
  }
  // pair test + narrowphase for (i,j), i < j. Identical to the old loop body: the "inactive" flags are re-read here because collide() can wake a body.
  auto visit = [&](int i, int j) {
    if (W->inact[i] && W->inact[j]) return;   // collide() would return immediately (also covers plane/mesh vs plane/mesh: always static)
    collide(i, j);
    W->inact[i] = ((B[i].isStatic || B[i].asleep || B[i].frozen) && !B[i].onlyTrigger) ? 1 : 0;   // collide() may have woken either body
    W->inact[j] = ((B[j].isStatic || B[j].asleep || B[j].frozen) && !B[j].onlyTrigger) ? 1 : 0;
  };
  auto bruteForce = [&]() {
    for (int i = 0; i < n; ++i) {
      if (!B[i].used) continue;
      for (int j = i + 1; j < n; ++j) {
        if (!B[j].used) continue;
        if (W->inact[i] && W->inact[j]) continue;
        const V &amn = W->bp[i].mn, &amx = W->bp[i].mx, &bmn = W->bp[j].mn, &bmx = W->bp[j].mx;
        if (amn.x > bmx.x || bmn.x > amx.x || amn.y > bmx.y || bmn.y > amx.y || amn.z > bmx.z || bmn.z > amx.z) continue;
        visit(i, j);
      }
    }
  };
  // keep the persistent order list in sync with the used slots (removed bodies dropped, new ones appended)
  { int w = 0; for (int k = 0; k < W->nOrd; ++k) { const int i = W->ord[k]; if (B[i].used) W->ord[w++] = i; else W->inOrd[i] = 0; } W->nOrd = w; }
  for (int i = 0; i < n; ++i) if (B[i].used && !W->inOrd[i]) { W->ord[W->nOrd++] = i; W->inOrd[i] = 1; }
  if (W->nOrd < PHYS_SAP_MIN_BODIES) bruteForce();
  else {
    // sweep and prune on x: insertion sort by min-x (the order barely changes between substeps, so this is ~O(n))...
    int* const ord = W->ord; const BPBox* const bp = W->bp; const int no = W->nOrd;
    for (int a = 1; a < no; ++a) {
      const int v = ord[a]; const float key = bp[v].mn.x; int b = a - 1;
      while (b >= 0 && bp[ord[b]].mn.x > key) { ord[b + 1] = ord[b]; --b; }
      ord[b + 1] = v;
    }
    // ...then every body only meets the ones whose x interval starts inside its own. Pairs where both bodies are permanently immovable
    // (static / frozen: collide() returns for them whatever happens) never leave the sweep.
    int np = 0; bool over = false;
    for (int a = 0; a < no && !over; ++a) {
      const int i = ord[a]; const V &amn = bp[i].mn, &amx = bp[i].mx; const bool pi = B[i].isStatic || B[i].frozen;
      for (int b = a + 1; b < no; ++b) {
        const int j = ord[b]; const V &bmn = bp[j].mn, &bmx = bp[j].mx;
        if (bmn.x > amx.x) break;
        if (amn.y > bmx.y || bmn.y > amx.y || amn.z > bmx.z || bmn.z > amx.z) continue;
        if (pi && (B[j].isStatic || B[j].frozen)) continue;
        if (np >= PHYS_PAIR_CAP) { over = true; break; }
        W->pk[np++] = i < j ? ((uint32_t)i << 16) | (uint32_t)j : ((uint32_t)j << 16) | (uint32_t)i;
      }
    }
    if (over) bruteForce();
    else {
      // contacts MUST come out grouped by pair in ascending (i,j): the warm-start merge walk and updateEvents() depend on it
      std::sort(W->pk, W->pk + np);
      for (int k = 0; k < np; ++k) visit((int)(W->pk[k] >> 16), (int)(W->pk[k] & 0xFFFFu));
    }
  }
  int64_t t1 = PHYS_NOW(); W->usBroad += (uint64_t)(t1 - t0);
  // warm start: contacts of both arrays are grouped by pair in ascending (a,b) order... but collide() may swap a/b by shape type,
  // so the key is the unordered pair; the merge-walk only needs the previous array to be grouped the same way. A miss only loses warm start.
  const uint32_t nBu = (uint32_t)W->nB; int pk = 0;
  auto keyOf = [nBu](const Contact& c) { uint32_t lo = (uint32_t)(c.a < c.b ? c.a : c.b), hi = (uint32_t)(c.a < c.b ? c.b : c.a); return lo * nBu + hi; };
  for (int i = 0; i < W->nC; ++i) {
    Contact& c = W->C[i]; const uint32_t key = keyOf(c);
    while (pk < W->nP && keyOf(W->P[pk]) < key) ++pk;
    for (int k = pk; k < W->nP && keyOf(W->P[k]) == key; ++k) {
      Contact& o = W->P[k]; V d = o.p - c.p;
      if (o.a == c.a && o.b == c.b && dot(d, d) < 0.01f) { c.jn = o.jn; c.jt0 = o.jt0; c.jt1 = o.jt1; break; }
    }
    if (!c.trig) prepareContact(c, h);   // sensor contacts are only reported (events / touching), never solved
  }
  for (int it = 0; it < W->iters; ++it) for (int i = 0; i < W->nC; ++i) if (!W->C[i].trig) solveContact(W->C[i]);
  for (int s = 0; s < W->nSb; ++s) { const SB& x = W->sb[s]; if (x.dyn) { Body& b = B[x.body]; b.v = x.v; b.w = x.w; } }   // dense -> Body, once
  W->usSolve += (uint64_t)(PHYS_NOW() - t1);
  for (int i = 0; i < n; ++i) {
    Body& b = B[i]; if (!b.used || b.isStatic || b.asleep || b.frozen) continue;
    for (int k = 0; k < 3; ++k) {
      if (b.lockP[k]) at(b.v, k) = 0;
      if (b.lockR[k] && !b.lockRLocal) at(b.w, k) = 0;
    }
    if (b.lockRLocal) { Q qi = qconj(b.q); V wl = qrot(qi, b.w); for (int k = 0; k < 3; ++k) if (b.lockR[k]) at(wl, k) = 0; b.w = qrot(b.q, wl); }
    b.p = b.p + b.v * h;
    Q dq = qmul(Q{b.w.x, b.w.y, b.w.z, 0}, b.q);
    b.q = qnorm(Q{b.q.x + 0.5f * h * dq.x, b.q.y + 0.5f * h * dq.y, b.q.z + 0.5f * h * dq.z, b.q.w + 0.5f * h * dq.w});
    if (!b.kin) {
      if (speed2(b) < PHYS_SLEEP_V2) { b.sleepT += h; if (b.sleepT > PHYS_SLEEP_TIME) { b.asleep = true; b.v = b.w = V{0, 0, 0}; } }
      else b.sleepT = 0;
    }
  }
  updateEvents();
}

// Freezes bodies farther than freezeR from the camera and thaws them below freezeR * freezeHyst. Runs once per stepWorld (cheap: O(bodies)).
// Static, kinematic (bound "toBody") and noFreeze bodies are never touched. Turning the feature off (or losing the camera) thaws everything.
static void freezeBody(Body& b) { b.frozen = true; b.v = b.w = V{0, 0, 0}; b.force = V{0, 0, 0}; b.pPrev = b.p; b.qPrev = b.q; }
static void thawBody(Body& b) { b.frozen = false; wakeBody(b); }
static void updateAutoFreeze() {
  const bool on = W->freezeOn && W->hasCam;
  const float R2 = W->freezeR * W->freezeR, U = W->freezeR * W->freezeHyst, U2 = U * U;
  W->nFrozen = 0;
  for (int i = 0; i < W->nB; ++i) {
    Body& b = W->B[i]; if (!b.used) continue;
    if (!on || b.isStatic || b.kin || b.noFreeze) { if (b.frozen) thawBody(b); continue; }
    const V d = b.p - W->cam; const float d2 = dot(d, d);
    if (!b.frozen) { if (d2 > R2) freezeBody(b); }
    else if (d2 <= U2) thawBody(b);
    if (b.frozen) ++W->nFrozen;
  }
}

static int stepWorld(float dt) {
  if (!W) return 0;
  updateAutoFreeze();
  W->acc += clampf(dt, 0, 0.25f); int n = 0; const int64_t t0 = PHYS_NOW();
  while (W->acc >= PHYS_FIXED_DT && n < PHYS_MAX_STEPS) {
    for (int i = 0; i < W->nB; ++i) { W->B[i].pPrev = W->B[i].p; W->B[i].qPrev = W->B[i].q; }
    for (int s = 0; s < W->subs; ++s) subStep(PHYS_FIXED_DT / W->subs);
    for (int i = 0; i < W->nB; ++i) W->B[i].force = {0, 0, 0};
    W->acc -= PHYS_FIXED_DT; ++n;
    if (W->budgetUs > 0 && PHYS_NOW() - t0 > W->budgetUs) { W->acc = 0; break; }   // governor: drop the backlog
  }
  if (W->acc >= PHYS_FIXED_DT) W->acc = fmodf(W->acc, PHYS_FIXED_DT);
  return n;
}

// ---------------------------------------------------------------- world / bodies
static void setQuality(int level) {   // 0 low, 1 medium, 2 high
  static const int it[3] = {3, 4, 6}, sb[3] = {1, 1, 3}, cp[3] = {3, 4, 8};
  W->iters = it[level]; W->subs = sb[level]; W->cpp = cp[level];
}
static void shutdown() {
  if (!W) return;
  for (int i = 0; i < W->nB; ++i) if (W->B[i].used) freeMesh(W->B[i].mesh);
  PHYS_FREE(W->B); PHYS_FREE(W->Iw); PHYS_FREE(W->C); PHYS_FREE(W->P);
  PHYS_FREE(W->iwStamp); PHYS_FREE(W->bp); PHYS_FREE(W->inact);
  PHYS_FREE(W->sb); PHYS_FREE(W->sbOf); PHYS_FREE(W->ord); PHYS_FREE(W->inOrd); PHYS_FREE(W->pk); PHYS_FREE(W); W = nullptr;
}
static bool init(int maxBodies, V g, int quality) {
  shutdown();
  W = (World*)PHYS_ALLOC(sizeof(World)); if (!W) return false;
  memset(W, 0, sizeof(World));
  W->B = (Body*)PHYS_ALLOC(sizeof(Body) * maxBodies); W->Iw = (float(*)[9])PHYS_ALLOC(sizeof(float) * 9 * maxBodies);
  W->C = (Contact*)PHYS_ALLOC_HOT(sizeof(Contact) * PHYS_MAX_CONTACTS);
  W->P = (Contact*)PHYS_ALLOC_HOT(sizeof(Contact) * PHYS_MAX_CONTACTS);
  W->iwStamp = (uint32_t*)PHYS_ALLOC(sizeof(uint32_t) * maxBodies);
  W->bp = (BPBox*)PHYS_ALLOC(sizeof(BPBox) * maxBodies);
  W->inact = (uint8_t*)PHYS_ALLOC(maxBodies);
  W->sb = (SB*)PHYS_ALLOC_HOT(sizeof(SB) * maxBodies); W->sbOf = (int*)PHYS_ALLOC(sizeof(int) * maxBodies);
  W->ord = (int*)PHYS_ALLOC(sizeof(int) * maxBodies); W->inOrd = (uint8_t*)PHYS_ALLOC(maxBodies); W->pk = (uint32_t*)PHYS_ALLOC(sizeof(uint32_t) * PHYS_PAIR_CAP);
  if (!W->B || !W->Iw || !W->C || !W->P || !W->iwStamp || !W->bp || !W->inact || !W->sb || !W->sbOf || !W->ord || !W->inOrd || !W->pk) { shutdown(); return false; }
  for (int i = 0; i < maxBodies; ++i) new (&W->B[i]) Body();
  W->nB = maxBodies; W->g = g; setQuality(quality);
  W->hasCam = false; W->cullOn = true; W->cullR = PHYS_MESH_CULL_RADIUS;
  W->freezeOn = true; W->freezeR = PHYS_AUTOFREEZE_RADIUS; W->freezeHyst = PHYS_AUTOFREEZE_HYST;
  return true;
}
static int addBody(const Body& proto) {
  for (int i = 0; i < W->nB; ++i) if (!W->B[i].used) {
    uint32_t gen = W->B[i].gen + 1; W->B[i] = proto; W->B[i].used = true; W->B[i].gen = gen;
    W->B[i].pPrev = W->B[i].p; W->B[i].qPrev = W->B[i].q; return i;
  }
  return -1;
}
static void dropContacts(int i) {   // teleport: forget the warm-start impulses of body i
  for (int k = 0; k < W->nC; ++k) if (W->C[k].a == i || W->C[k].b == i) W->C[k].jn = W->C[k].jt0 = W->C[k].jt1 = 0;
}
static void removeBody(int i) {
  Body& b = W->B[i]; if (!b.used) return;
  freeMesh(b.mesh); uint32_t gen = b.gen; b = Body(); b.gen = gen;
  for (int k = 0; k < W->nC; ++k) if (W->C[k].a == i || W->C[k].b == i) { W->C[k] = W->C[--W->nC]; --k; }
  W->nP = 0;
}

// ---------------------------------------------------------------- raycast
static bool rayBody(const Body& b, V o, V d, float maxT, float& t, V& n, int& tri) {
  tri = -1;
  if (b.type == PLANE) {
    float dn = dot(b.pn, d); if (dn >= -1e-8f) return false;
    t = (b.pd - dot(b.pn, o)) / dn; n = b.pn; return t >= 0 && t <= maxT;
  }
  if (b.type == BOX) {
    Bx x = boxOf(b); V lo = boxLocal(x, o), ld{dot(d, x.ax[0]), dot(d, x.ax[1]), dot(d, x.ax[2])};
    float t0 = 0, t1 = maxT; int ax = -1; float sg = 1;
    for (int i = 0; i < 3; ++i) {
      float oi = at(lo, i), di = at(ld, i), hi = at(x.h, i);
      if (fabsf(di) < 1e-9f) { if (fabsf(oi) > hi) return false; continue; }
      float ta = (-hi - oi) / di, tb = (hi - oi) / di, s = -1; if (ta > tb) { float k = ta; ta = tb; tb = k; s = 1; }
      if (ta > t0) { t0 = ta; ax = i; sg = s; }
      if (tb < t1) t1 = tb;
      if (t0 > t1) return false;
    }
    if (ax < 0) return false;   // origin inside the box
    t = t0; n = x.ax[ax] * sg; return true;
  }
  if (b.type == ROUND) {
    V c = wc(b); Q qi = qconj(b.q); V lo = qrot(qi, o - c), ld = qrot(qi, d); float best = 1e30f; V bn{0, 1, 0};
    auto sphere = [&](V ctr) {
      V m = lo - ctr; float bb = dot(m, ld), cc = dot(m, m) - b.r * b.r, disc = bb * bb - cc;   // ld is unit
      if (cc > 0 && disc >= 0) { float s = -bb - sqrtf(disc); if (s >= 0 && s < best) { best = s; bn = norm((lo + ld * s) - ctr); } }
    };
    sphere(V{0, b.hs, 0}); sphere(V{0, -b.hs, 0});
    float A = ld.x * ld.x + ld.z * ld.z, Bq = lo.x * ld.x + lo.z * ld.z, C = lo.x * lo.x + lo.z * lo.z - b.r * b.r;
    if (A > 1e-9f && C > 0) {
      float disc = Bq * Bq - A * C;
      if (disc >= 0) { float s = (-Bq - sqrtf(disc)) / A; V p = lo + ld * s; if (s >= 0 && s < best && fabsf(p.y) <= b.hs) { best = s; bn = norm(V{p.x, 0, p.z}); } }
    }
    if (best > maxT) return false;
    t = best; n = qrot(b.q, bn); return true;
  }
  // mesh: walk the grid cells under the segment's bounding box
  Mesh* m = b.mesh; V e = o + d * maxT, lo{minf(o.x, e.x), minf(o.y, e.y), minf(o.z, e.z)}, hi{maxf(o.x, e.x), maxf(o.y, e.y), maxf(o.z, e.z)};
  float best = maxT + 1; bool hit = false;
  meshQuery(m, lo, hi, [&](int ti) {
    const float* f = m->tri + ti * 9; V a{f[0], f[1], f[2]}, bb{f[3], f[4], f[5]}, c{f[6], f[7], f[8]};
    V e1 = bb - a, e2 = c - a, pv = cross(d, e2); float det = dot(e1, pv);
    if (fabsf(det) < 1e-9f) return true;
    float inv = 1.0f / det; V tv = o - a; float u = dot(tv, pv) * inv; if (u < 0 || u > 1) return true;
    V qv = cross(tv, e1); float v = dot(d, qv) * inv; if (v < 0 || u + v > 1) return true;
    float s = dot(e2, qv) * inv; if (s < 0 || s >= best) return true;
    V N = norm(cross(e1, e2)); if (m->single && dot(N, d) > 0) return true;
    best = s; hit = true; n = dot(N, d) > 0 ? -N : N; tri = ti; return true;
  });
  if (hit) t = best;
  return hit;
}
static bool raycast(V o, V d, float maxT, uint32_t mask, int ignore, Hit& h) {
  d = norm(d); h.body = -1; float best = maxT;
  for (int i = 0; i < W->nB; ++i) {
    const Body& b = W->B[i]; if (!b.used || i == ignore || !(b.layer & mask)) continue;
    float t; V n; int tri;
    if (rayBody(b, o, d, best, t, n, tri) && t <= best) { best = t; h.body = i; h.t = t; h.n = n; h.tri = tri; }
  }
  if (h.body >= 0) h.p = o + d * h.t;
  return h.body >= 0;
}
} // namespace phys
// PHYS_CORE_END ==============================================================
// ===== PHYSICS Lua API (the engine itself is the block just above) =====================================
// Everything below lives in namespace physlua: the Arduino prototype generator hoists prototypes of global functions to the top
// of the sketch (before phys:: / PhysBind exist) and would break the build; namespaced functions are left alone.
namespace physlua {
// Globals Physics_*, userdata RigidBody. Physics never calls Lua from inside the step: events are queued (Physics_PollEvents).
using phys::operator+; using phys::operator-; using phys::operator*;   // Vec3 lives in the global namespace: ADL cannot find them
#define LUA_RIGIDBODY_MT "RigidBody"
#define PHYS_MAX_BODIES 256
#define PHYS_WEAK_KEY "phys_bodies"      // registry: weak table idx+1 -> RigidBody userdata (events/raycast hand back the same object)

struct LuaBody { int idx; uint32_t gen, world; };
struct PhysBind {
  int ref = LUA_NOREF;                   // registry ref to the Model3D / instance userdata (keeps it alive)
  phys::V off{0, 0, 0}, scale{1, 1, 1}; phys::Q rot{0, 0, 0, 1};
  bool hasScale = false, local = true, syncPos = true, syncRot = true, interp = true, toBody = false;
  float mass = 0;                        // restored by unbind() after a "toBody" bind
};
static PhysBind* gPhysBinds = nullptr;
static uint32_t gPhysWorld = 0;
static bool gPhysDebug = false;

static void physUnbind(lua_State* L, int i) {
  PhysBind& bd = gPhysBinds[i];
  if (bd.ref != LUA_NOREF) luaL_unref(L, LUA_REGISTRYINDEX, bd.ref);
  if (bd.toBody && phys::W) { phys::Body& b = phys::W->B[i]; b.kin = false; phys::setMass(b, bd.mass); }
  bd = PhysBind();
}
static void physShutdown() {            // called after lua_close(): the registry refs died with the VM
  phys::shutdown(); PHYS_FREE(gPhysBinds); gPhysBinds = nullptr;
}

static phys::Body& physBody(lua_State* L, int arg, int* idx = nullptr) {
  LuaBody* u = (LuaBody*)luaL_checkudata(L, arg, LUA_RIGIDBODY_MT);
  if (!phys::W || u->world != gPhysWorld || u->idx < 0 || !phys::W->B[u->idx].used || phys::W->B[u->idx].gen != u->gen)
    luaL_error(L, "RigidBody was removed");
  if (idx) *idx = u->idx;
  return phys::W->B[u->idx];
}
static void physNeedWorld(lua_State* L) { if (!phys::W) luaL_error(L, "Physics_Init() first"); }

// ---- argument helpers ----
static bool physVec(lua_State* L, int t, const char* key, phys::V& o) {
  lua_getfield(L, t, key); bool ok = lua_istable(L, -1);
  if (ok) { lua_rawgeti(L, -1, 1); lua_rawgeti(L, -2, 2); lua_rawgeti(L, -3, 3);
    o = {(float)luaL_checknumber(L, -3), (float)luaL_checknumber(L, -2), (float)luaL_checknumber(L, -1)}; lua_pop(L, 3); }
  lua_pop(L, 1); return ok;
}
static float physNum(lua_State* L, int t, const char* key, float def) {
  lua_getfield(L, t, key); float v = lua_isnumber(L, -1) ? (float)lua_tonumber(L, -1) : def; lua_pop(L, 1); return v;
}
static bool physBool(lua_State* L, int t, const char* key, bool def) {
  lua_getfield(L, t, key); bool v = lua_isnil(L, -1) ? def : lua_toboolean(L, -1) != 0; lua_pop(L, 1); return v;
}
static bool physBool3(lua_State* L, int t, const char* key, bool* o) {   // {true,false,true}
  lua_getfield(L, t, key); bool ok = lua_istable(L, -1);
  if (ok) for (int i = 0; i < 3; ++i) { lua_rawgeti(L, -1, i + 1); o[i] = lua_toboolean(L, -1) != 0; lua_pop(L, 1); }
  lua_pop(L, 1); return ok;
}
static phys::V physArgV(lua_State* L, int a) { return {(float)luaL_checknumber(L, a), (float)luaL_checknumber(L, a + 1), (float)luaL_checknumber(L, a + 2)}; }

// ---- mesh collider: private world-space copy of the model's triangles ----
static phys::Mesh* physBuildMesh(lua_State* L, int arg, phys::V size, phys::V pos, bool single) {
  Model* m = checkModelPtr(L, arg);
  if (!m->loaded()) luaL_error(L, "Physics_NewBody: model is not loaded");
  int n = 0; for (int i = 0; i < m->mlCount; ++i) n += m->ml[i].nt;
  if (n <= 0) luaL_error(L, "Physics_NewBody: model has no triangles");
  if (n > PHYS_MAX_MESH_TRIS) luaL_error(L, "Physics_NewBody: mesh has %d triangles (max %d)", n, (int)PHYS_MAX_MESH_TRIS);
  phys::Mesh* ms = (phys::Mesh*)PHYS_ALLOC(sizeof(phys::Mesh));
  if (ms) { new (ms) phys::Mesh(); ms->tri = (float*)PHYS_ALLOC((size_t)n * 36); }
  if (!ms || !ms->tri) { phys::freeMesh(ms); luaL_error(L, "Physics_NewBody: out of memory"); }
  const Mat4 M = matMul(m->getModelMatrix(), matScale(size.x, size.y, size.z));
  float* o = ms->tri;
  for (int i = 0; i < m->mlCount; ++i) {
    const Meshlet& s = m->ml[i]; const Vtx* vb = m->vpool + s.vOff; const uint8_t* tp = m->tpool + 3 * (size_t)s.tOff;
    for (int t = 0; t < s.nt; ++t) for (int k = 0; k < 3; ++k) {
      const Vtx& v = vb[tp[t * 3 + k]];
      for (int r = 0; r < 3; ++r) *o++ = M.m[r][0] * v.x + M.m[r][1] * v.y + M.m[r][2] * v.z + M.m[r][3] + (&pos.x)[r];
    }
  }
  ms->n = n; ms->single = single;
  if (!phys::meshBuildGrid(ms)) { phys::freeMesh(ms); luaL_error(L, "Physics_NewBody: out of memory building mesh grid"); }
  return ms;
}

// ---- Physics_Init{ maxBodies, gravity, quality } ----
static int physQualityArg(lua_State* L, const char* s) {
  if (!strcmp(s, "low")) return 0; if (!strcmp(s, "medium")) return 1; if (!strcmp(s, "high")) return 2;
  return luaL_error(L, "quality must be \"low\", \"medium\" or \"high\"");
}
static int l_Physics_Init(lua_State* L) {
  int maxB = 64; phys::V g{0, -9.8f, 0}; int q = 1;
  bool cfgCull = true, cfgFreeze = true; float cfgCullR = PHYS_MESH_CULL_RADIUS, cfgFreezeR = PHYS_AUTOFREEZE_RADIUS, cfgHyst = PHYS_AUTOFREEZE_HYST;
  if (lua_istable(L, 1)) {
    maxB = (int)physNum(L, 1, "maxBodies", 64); physVec(L, 1, "gravity", g);
    lua_getfield(L, 1, "quality"); if (lua_isstring(L, -1)) q = physQualityArg(L, lua_tostring(L, -1)); lua_pop(L, 1);
    cfgCull = physBool(L, 1, "meshCull", true); cfgCullR = physNum(L, 1, "meshCullRadius", PHYS_MESH_CULL_RADIUS);
    cfgFreeze = physBool(L, 1, "autoFreeze", true); cfgFreezeR = physNum(L, 1, "autoFreezeRadius", PHYS_AUTOFREEZE_RADIUS);
    cfgHyst = physNum(L, 1, "autoFreezeHysteresis", PHYS_AUTOFREEZE_HYST);
    if (cfgCullR <= 0 || cfgFreezeR <= 0) return luaL_error(L, "Physics_Init: meshCullRadius / autoFreezeRadius must be > 0");
    cfgHyst = phys::clampf(cfgHyst, 0.5f, 1.0f);
  }
  if (maxB < 1 || maxB > PHYS_MAX_BODIES) return luaL_error(L, "maxBodies must be 1..%d", PHYS_MAX_BODIES);
  if (phys::W) { for (int i = 0; i < phys::W->nB; ++i) physUnbind(L, i); }
  PHYS_FREE(gPhysBinds); gPhysBinds = nullptr;
  if (!phys::init(maxB, g, q)) return luaL_error(L, "Physics_Init: out of memory");
  phys::W->cullOn = cfgCull; phys::W->cullR = cfgCullR; phys::W->freezeOn = cfgFreeze; phys::W->freezeR = cfgFreezeR; phys::W->freezeHyst = cfgHyst;
  gPhysBinds = (PhysBind*)PHYS_ALLOC(sizeof(PhysBind) * maxB);
  if (!gPhysBinds) { phys::shutdown(); return luaL_error(L, "Physics_Init: out of memory"); }
  for (int i = 0; i < maxB; ++i) new (&gPhysBinds[i]) PhysBind();
  ++gPhysWorld;
  lua_newtable(L); lua_newtable(L); lua_pushstring(L, "v"); lua_setfield(L, -2, "__mode"); lua_setmetatable(L, -2);
  lua_setfield(L, LUA_REGISTRYINDEX, PHYS_WEAK_KEY);
  return 0;
}
static int l_Physics_SetGravity(lua_State* L) {
  physNeedWorld(L); phys::W->g = physArgV(L, 1);
  for (int i = 0; i < phys::W->nB; ++i) phys::wakeBody(phys::W->B[i]);
  return 0;
}
static int l_Physics_SetQuality(lua_State* L) { physNeedWorld(L); phys::setQuality(physQualityArg(L, luaL_checkstring(L, 1))); return 0; }
static int l_Physics_SetBudget(lua_State* L) { physNeedWorld(L); phys::W->budgetUs = (int64_t)luaL_checkinteger(L, 1); return 0; }
// Physics_SetMeshCull(enabled [, radius]) -> previous enabled
//   Mesh colliders ignore triangles farther than `radius` (default PHYS_MESH_CULL_RADIUS) from the camera. Radius <= 0 keeps the current one.
//   With auto-freeze on, the effective radius is never smaller than autoFreezeRadius + the body's size, so simulated bodies keep their ground.
//   With auto-freeze OFF, a body beyond the radius no longer collides with meshes (it falls through): keep both on, or exempt the body.
static int l_Physics_SetMeshCull(lua_State* L) {
  physNeedWorld(L); const bool old = phys::W->cullOn;
  phys::W->cullOn = lua_toboolean(L, 1) != 0;
  const float r = (float)luaL_optnumber(L, 2, 0.0); if (r > 0) phys::W->cullR = r;
  lua_pushboolean(L, old); return 1;
}
// Physics_GetMeshCull() -> enabled, radius
static int l_Physics_GetMeshCull(lua_State* L) { physNeedWorld(L); lua_pushboolean(L, phys::W->cullOn); lua_pushnumber(L, phys::W->cullR); return 2; }
// Physics_SetAutoFreeze(enabled [, radius [, hysteresis]]) -> previous enabled
//   Dynamic bodies farther than `radius` from the camera are frozen (no gravity / integration, immovable) and thaw again below
//   radius * hysteresis (0.5..1, default 0.9). Radius <= 0 / hysteresis nil keep the current values. Disabling thaws every frozen body.
//   Static, kinematic ("toBody") and body:setAutoFreeze(false) bodies are never frozen. Inactive until Init3DRenderer() (needs a camera).
static int l_Physics_SetAutoFreeze(lua_State* L) {
  physNeedWorld(L); const bool old = phys::W->freezeOn;
  phys::W->freezeOn = lua_toboolean(L, 1) != 0;
  const float r = (float)luaL_optnumber(L, 2, 0.0); if (r > 0) phys::W->freezeR = r;
  if (!lua_isnoneornil(L, 3)) phys::W->freezeHyst = phys::clampf((float)luaL_checknumber(L, 3), 0.5f, 1.0f);
  if (!phys::W->freezeOn) phys::updateAutoFreeze();   // thaw now, not on the next step
  lua_pushboolean(L, old); return 1;
}
// Physics_GetAutoFreeze() -> enabled, radius, hysteresis, frozenCount (as of the last Physics_Step)
static int l_Physics_GetAutoFreeze(lua_State* L) {
  physNeedWorld(L); lua_pushboolean(L, phys::W->freezeOn); lua_pushnumber(L, phys::W->freezeR); lua_pushnumber(L, phys::W->freezeHyst);
  lua_pushinteger(L, phys::W->nFrozen); return 4;
}
static int l_Physics_DebugDraw(lua_State* L) { gPhysDebug = lua_isnoneornil(L, 1) ? true : lua_toboolean(L, 1) != 0; return 0; }

// ---- Physics_NewBody{...} ----
static int l_Physics_NewBody(lua_State* L) {
  luaL_checktype(L, 1, LUA_TTABLE); physNeedWorld(L);
  phys::Body b; phys::V v{0, 0, 0}, size{1, 1, 1}; bool isStatic = physBool(L, 1, "static", false);
  lua_getfield(L, 1, "shape");
  if (lua_isstring(L, -1)) {
    const char* s = lua_tostring(L, -1);
    if (!strcmp(s, "sphere")) { b.type = phys::ROUND; b.r = physNum(L, 1, "radius", 0.5f); b.hs = 0; }
    else if (!strcmp(s, "capsule")) {
      b.type = phys::ROUND; b.r = physNum(L, 1, "radius", 0.5f); b.hs = fmaxf(0.0f, physNum(L, 1, "height", 2 * b.r) * 0.5f - b.r);
    } else if (!strcmp(s, "box")) { b.type = phys::BOX; physVec(L, 1, "size", size); b.half = size * 0.5f; }
    else if (!strcmp(s, "plane")) {
      b.type = phys::PLANE; isStatic = true; phys::V n{0, 1, 0}; physVec(L, 1, "normal", n); b.pn = phys::norm(n); b.pd = physNum(L, 1, "offset", 0);
    } else return luaL_error(L, "Physics_NewBody: unknown shape '%s'", s);
    if (b.r <= 0 || b.half.x <= 0 || b.half.y <= 0 || b.half.z <= 0) return luaL_error(L, "Physics_NewBody: dimensions must be > 0");
  } else if (lua_isuserdata(L, -1)) {
    if (!isStatic) return luaL_error(L, "Physics_NewBody: a mesh collider must be static=true");
    phys::V pos{0, 0, 0}; physVec(L, 1, "size", size); physVec(L, 1, "pos", pos);
    b.type = phys::MESH; b.mesh = physBuildMesh(L, lua_absindex(L, -1), size, pos, physBool(L, 1, "singleSided", false));
  } else return luaL_error(L, "Physics_NewBody: shape must be a string or a Model3D");
  lua_pop(L, 1);
  b.isStatic = isStatic; b.layer = (uint32_t)physNum(L, 1, "layer", isStatic ? 1.0f : 2.0f);
  b.e = physNum(L, 1, "restitution", 0.3f); b.mu = physNum(L, 1, "friction", 0.5f);
  if (b.type != phys::MESH && physVec(L, 1, "pos", v)) b.p = v;
  if (physVec(L, 1, "rot", v)) b.q = phys::qFromEuler(v);
  physVec(L, 1, "shapeOffset", b.off);
  b.onlyTrigger = physBool(L, 1, "onlyTrigger", false);
  physBool3(L, 1, "lockPos", b.lockP); physBool3(L, 1, "lockRot", b.lockR);
  phys::setMass(b, physNum(L, 1, "mass", 1.0f));
  int i = phys::addBody(b);
  if (i < 0) { phys::freeMesh(b.mesh); return luaL_error(L, "Physics_NewBody: too many bodies"); }
  gPhysBinds[i] = PhysBind();
  LuaBody* u = (LuaBody*)lua_newuserdata(L, sizeof(LuaBody));
  u->idx = i; u->gen = phys::W->B[i].gen; u->world = gPhysWorld; luaL_setmetatable(L, LUA_RIGIDBODY_MT);
  lua_getfield(L, LUA_REGISTRYINDEX, PHYS_WEAK_KEY); lua_pushvalue(L, -2); lua_rawseti(L, -2, i + 1); lua_pop(L, 1);
  return 1;
}

// ---- body methods ----
static int l_body_gc(lua_State* L) {
  LuaBody* u = (LuaBody*)luaL_checkudata(L, 1, LUA_RIGIDBODY_MT);
  if (phys::W && gPhysBinds && u->world == gPhysWorld && u->idx >= 0 && phys::W->B[u->idx].used && phys::W->B[u->idx].gen == u->gen) {
    physUnbind(L, u->idx); phys::removeBody(u->idx);
  }
  u->idx = -1; return 0;
}
static int l_body_remove(lua_State* L) { int i; physBody(L, 1, &i); physUnbind(L, i); phys::removeBody(i); ((LuaBody*)lua_touserdata(L, 1))->idx = -1; return 0; }
static int l_body_setPosition(lua_State* L) {
  int i; phys::Body& b = physBody(L, 1, &i); b.p = b.pPrev = physArgV(L, 2); phys::wakeBody(b); phys::dropContacts(i); return 0;
}
static int l_body_setRotation(lua_State* L) {
  int i; phys::Body& b = physBody(L, 1, &i); b.q = b.qPrev = phys::qFromEuler(physArgV(L, 2)); phys::wakeBody(b); phys::dropContacts(i); return 0;
}
static int l_body_setVelocity(lua_State* L) {
  phys::Body& b = physBody(L, 1); b.v = physArgV(L, 2);
  for (int k = 0; k < 3; ++k) if (b.lockP[k]) (&b.v.x)[k] = 0;
  phys::wakeBody(b); return 0;
}
static int l_body_applyForce(lua_State* L) {
  phys::Body& b = physBody(L, 1); if (b.invMass == 0) return 0;
  b.force = b.force + physArgV(L, 2); phys::wakeBody(b); return 0;
}
static int l_body_applyImpulse(lua_State* L) {
  phys::Body& b = physBody(L, 1); if (b.invMass == 0) return 0;
  b.v = b.v + phys::mulc(phys::invMassV(b), physArgV(L, 2)); phys::wakeBody(b); return 0;
}
static int l_body_getPosition(lua_State* L) { phys::Body& b = physBody(L, 1); lua_pushnumber(L, b.p.x); lua_pushnumber(L, b.p.y); lua_pushnumber(L, b.p.z); return 3; }
static int l_body_getVelocity(lua_State* L) { phys::Body& b = physBody(L, 1); lua_pushnumber(L, b.v.x); lua_pushnumber(L, b.v.y); lua_pushnumber(L, b.v.z); return 3; }
static int l_body_getRotation(lua_State* L) {
  phys::V e = phys::qToEuler(physBody(L, 1).q); lua_pushnumber(L, e.x); lua_pushnumber(L, e.y); lua_pushnumber(L, e.z); return 3;
}
// body:setAutoFreeze(enabled): false exempts this body from auto-freeze and from mesh triangle culling (player, camera target...)
static int l_body_setAutoFreeze(lua_State* L) {
  phys::Body& b = physBody(L, 1); b.noFreeze = !lua_toboolean(L, 2);
  if (b.noFreeze && b.frozen) phys::thawBody(b);
  return 0;
}
static int l_body_getAutoFreeze(lua_State* L) { lua_pushboolean(L, !physBody(L, 1).noFreeze); return 1; }
// body:setTrigger(bool) / body:isTrigger(): onlyTrigger bodies are sensors: they report overlaps (Physics_PollEvents, touching) but are never solid
static int l_body_setTrigger(lua_State* L) { physBody(L, 1).onlyTrigger = lua_toboolean(L, 2) != 0; return 0; }
static int l_body_isTrigger(lua_State* L) { lua_pushboolean(L, physBody(L, 1).onlyTrigger); return 1; }
// Physics_Touching(a, b) / a:isTouching(b): true while the two rigidbodies overlap (solid or trigger, awake or asleep)
static int l_Physics_Touching(lua_State* L) {
  int ia, ib; physBody(L, 1, &ia); physBody(L, 2, &ib);
  lua_pushboolean(L, phys::touching(ia, ib)); return 1;
}
static int l_body_isFrozen(lua_State* L) { lua_pushboolean(L, physBody(L, 1).frozen); return 1; }
static int l_body_sleep(lua_State* L) { phys::Body& b = physBody(L, 1); if (!b.kin) { b.asleep = true; b.v = b.w = phys::V{0, 0, 0}; } return 0; }
static int l_body_wake(lua_State* L) { phys::wakeBody(physBody(L, 1)); return 0; }

// ---- locks ----
static int l_body_setLockPosition(lua_State* L) {
  phys::Body& b = physBody(L, 1); for (int k = 0; k < 3; ++k) b.lockP[k] = lua_toboolean(L, 2 + k) != 0; phys::wakeBody(b); return 0;
}
static int l_body_setLockRotation(lua_State* L) {
  phys::Body& b = physBody(L, 1); for (int k = 0; k < 3; ++k) b.lockR[k] = lua_toboolean(L, 2 + k) != 0; phys::wakeBody(b); return 0;
}
static int l_body_setLockRotationSpace(lua_State* L) {
  phys::Body& b = physBody(L, 1); const char* s = luaL_checkstring(L, 2);
  if (strcmp(s, "world") && strcmp(s, "local")) return luaL_error(L, "space must be \"world\" or \"local\"");
  b.lockRLocal = !strcmp(s, "local"); phys::wakeBody(b); return 0;
}
static void physSetAllLocks(phys::Body& b, bool p, bool r) { for (int k = 0; k < 3; ++k) b.lockP[k] = p, b.lockR[k] = r; phys::wakeBody(b); }
static int l_body_setLocks(lua_State* L) {
  phys::Body& b = physBody(L, 1);
  if (lua_isstring(L, 2)) {
    const char* s = lua_tostring(L, 2); physSetAllLocks(b, false, false);
    if (!strcmp(s, "upright")) b.lockR[0] = b.lockR[2] = true;
    else if (!strcmp(s, "2d_xy")) { b.lockP[2] = true; b.lockR[0] = b.lockR[1] = true; }
    else if (!strcmp(s, "2d_xz")) { b.lockP[1] = true; b.lockR[0] = b.lockR[2] = true; }
    else if (!strcmp(s, "pivot")) { for (int k = 0; k < 3; ++k) b.lockP[k] = true; }
    else if (strcmp(s, "none")) return luaL_error(L, "unknown lock preset '%s'", s);
  } else { luaL_checktype(L, 2, LUA_TTABLE); physBool3(L, 2, "pos", b.lockP); physBool3(L, 2, "rot", b.lockR); phys::wakeBody(b); }
  return 0;
}
static int l_body_lockAll(lua_State* L) { physSetAllLocks(physBody(L, 1), true, true); return 0; }
static int l_body_unlockAll(lua_State* L) { physSetAllLocks(physBody(L, 1), false, false); return 0; }

// ---- bind: body <-> Model3D / instance ----
// Targets: instance -> itself; Model3D with instances -> all of them; Model3D without instances -> itself (same rule as Model3D methods).
// Non-throwing: a stale model (unloaded / instance cleared) is skipped.
static int physTargets(lua_State* L, int ref, Model** out) {
  int n = 0; lua_rawgeti(L, LUA_REGISTRYINDEX, ref);
  if (LuaModelInst* r = (LuaModelInst*)luaL_testudata(L, -1, LUA_MODEL3D_INST_MT)) {
    if (r->parent && r->index >= 0 && r->index < r->parent->instCount && r->parent->inst[r->index]) out[n++] = r->parent->inst[r->index];
  } else if (LuaModel3D* u = (LuaModel3D*)luaL_testudata(L, -1, LUA_MODEL3D_MT)) {
    if (u->model && u->model->loaded()) {
      for (int i = 0; i < u->instCount; ++i) if (u->inst[i]) out[n++] = u->inst[i];
      if (!n) out[n++] = u->model;
    }
  }
  lua_pop(L, 1); return n;
}
static int l_body_bind(lua_State* L) {
  int i; phys::Body& b = physBody(L, 1, &i);
  if (!luaL_testudata(L, 2, LUA_MODEL3D_MT) && !luaL_testudata(L, 2, LUA_MODEL3D_INST_MT)) return luaL_error(L, "bind: expected a Model3D or instance");
  physUnbind(L, i);
  PhysBind& bd = gPhysBinds[i]; bd = PhysBind();
  lua_pushvalue(L, 2); bd.ref = luaL_ref(L, LUA_REGISTRYINDEX);
  phys::V v; bool keep = false;
  if (lua_istable(L, 3)) {
    if (physVec(L, 3, "offset", v)) bd.off = v;
    if (physVec(L, 3, "rotation", v)) bd.rot = phys::qFromEuler(v);
    if (physVec(L, 3, "scale", v)) { bd.scale = v; bd.hasScale = true; }
    lua_getfield(L, 3, "space"); if (lua_isstring(L, -1)) bd.local = strcmp(lua_tostring(L, -1), "world") != 0; lua_pop(L, 1);
    lua_getfield(L, 3, "mode"); if (lua_isstring(L, -1)) bd.toBody = !strcmp(lua_tostring(L, -1), "toBody"); lua_pop(L, 1);
    bd.syncPos = physBool(L, 3, "syncPos", true); bd.syncRot = physBool(L, 3, "syncRot", true);
    bd.interp = physBool(L, 3, "interpolate", true); keep = physBool(L, 3, "keepCurrent", false);
  }
  Model* t[R3D_MAX_INSTANCES + 1];
  if (keep && physTargets(L, bd.ref, t) > 0) {   // deduce the offsets from the model's current pose
    phys::Q qm = phys::qFromEuler(t[0]->rotation); phys::V d = phys::V{t[0]->position.x, t[0]->position.y, t[0]->position.z} - b.p;
    bd.rot = phys::qmul(phys::qconj(b.q), qm); bd.off = bd.local ? phys::qrot(phys::qconj(b.q), d) : d;
  }
  if (bd.toBody) { bd.mass = b.invMass > 0 ? 1.0f / b.invMass : 0; b.kin = true; b.invMass = 0; b.invI = {0, 0, 0}; b.asleep = false; }
  return 0;
}
static int l_body_unbind(lua_State* L) { int i; physBody(L, 1, &i); physUnbind(L, i); return 0; }
static PhysBind& physBindOf(lua_State* L) {
  int i; physBody(L, 1, &i); if (gPhysBinds[i].ref == LUA_NOREF) luaL_error(L, "RigidBody is not bound"); return gPhysBinds[i];
}
static int l_body_setBindOffset(lua_State* L) { physBindOf(L).off = physArgV(L, 2); return 0; }
static int l_body_setBindRotation(lua_State* L) { physBindOf(L).rot = phys::qFromEuler(physArgV(L, 2)); return 0; }
static int l_body_setBindScale(lua_State* L) { PhysBind& b = physBindOf(L); b.scale = physArgV(L, 2); b.hasScale = true; return 0; }
static int l_body_setBindSpace(lua_State* L) {
  PhysBind& b = physBindOf(L); const char* s = luaL_checkstring(L, 2);
  if (strcmp(s, "world") && strcmp(s, "local")) return luaL_error(L, "space must be \"world\" or \"local\"");
  b.local = !strcmp(s, "local"); return 0;
}
static int l_body_setBindFlags(lua_State* L) {
  PhysBind& b = physBindOf(L); luaL_checktype(L, 2, LUA_TTABLE);
  b.syncPos = physBool(L, 2, "syncPos", b.syncPos); b.syncRot = physBool(L, 2, "syncRot", b.syncRot); b.interp = physBool(L, 2, "interpolate", b.interp); return 0;
}

// "toBody": the model drives the body, which becomes kinematic: velocity = how far the model moved over the real frame time.
static void physPreStep(lua_State* L, float dt) {
  if (dt < 1e-5f) return;
  Model* t[R3D_MAX_INSTANCES + 1];
  for (int i = 0; i < phys::W->nB; ++i) {
    PhysBind& bd = gPhysBinds[i]; phys::Body& b = phys::W->B[i];
    if (!b.used || bd.ref == LUA_NOREF || !bd.toBody || physTargets(L, bd.ref, t) == 0) continue;
    phys::Q qt = phys::qmul(phys::qFromEuler(t[0]->rotation), phys::qconj(bd.rot));
    phys::V pm{t[0]->position.x, t[0]->position.y, t[0]->position.z}, pt = pm - (bd.local ? phys::qrot(qt, bd.off) : bd.off);
    b.v = bd.syncPos ? (pt - b.p) * (1.0f / dt) : phys::V{0, 0, 0};
    b.w = phys::V{0, 0, 0};
    if (bd.syncRot) {
      phys::Q dq = phys::qmul(qt, phys::qconj(b.q)); if (dq.w < 0) dq = {-dq.x, -dq.y, -dq.z, -dq.w};
      float s = sqrtf(dq.x * dq.x + dq.y * dq.y + dq.z * dq.z);
      if (s > 1e-6f) b.w = phys::V{dq.x, dq.y, dq.z} * (2.0f * atan2f(s, dq.w) / (s * dt));
    }
  }
}
static void physPostStep(lua_State* L) {
  const float alpha = phys::W->acc / PHYS_FIXED_DT; Model* t[R3D_MAX_INSTANCES + 1];
  for (int i = 0; i < phys::W->nB; ++i) {
    PhysBind& bd = gPhysBinds[i]; phys::Body& b = phys::W->B[i];
    if (!b.used || bd.ref == LUA_NOREF || bd.toBody) continue;
    const int n = physTargets(L, bd.ref, t); if (!n) continue;
    phys::V p = b.p; phys::Q q = b.q;
    if (bd.interp) {
      p = b.pPrev + (b.p - b.pPrev) * alpha;
      phys::Q a = b.qPrev; if (a.x * q.x + a.y * q.y + a.z * q.z + a.w * q.w < 0) a = {-a.x, -a.y, -a.z, -a.w};
      q = phys::qnorm({a.x + (q.x - a.x) * alpha, a.y + (q.y - a.y) * alpha, a.z + (q.z - a.z) * alpha, a.w + (q.w - a.w) * alpha});
    }
    const phys::V po = p + (bd.local ? phys::qrot(q, bd.off) : bd.off), eu = phys::qToEuler(phys::qmul(q, bd.rot));
    for (int k = 0; k < n; ++k) {
      if (bd.syncPos) t[k]->position = {po.x, po.y, po.z};
      if (bd.syncRot) t[k]->rotation = {eu.x, eu.y, eu.z};
      if (bd.hasScale) t[k]->scale = {bd.scale.x, bd.scale.y, bd.scale.z};
    }
  }
}

// ---- step / events / raycast ----
static int l_Physics_Step(lua_State* L) {
  luaSwitchCheck(L); physNeedWorld(L);
  const float dt = (float)luaL_checknumber(L, 1);
  phys::W->hasCam = gR3DReady;   // camera-distance features need the 3D renderer's camera
  phys::W->cam = phys::V{camera.position.x, camera.position.y, camera.position.z};
  physPreStep(L, dt);
#if PHYS_PROFILE
  static int64_t t0 = 0; static int frames = 0; if (!t0) t0 = esp_timer_get_time();
#endif
  lua_pushinteger(L, phys::stepWorld(dt));
  physPostStep(L);
#if PHYS_PROFILE
  ++frames;
  if (esp_timer_get_time() - t0 > 1000000) {
    Serial.printf("[PHYS] %d frames/s | broadphase+narrow %u us, solve %u us (total over the second)\n", frames,
                  (unsigned)phys::W->usBroad, (unsigned)phys::W->usSolve);
    phys::W->usBroad = phys::W->usSolve = 0; frames = 0; t0 = esp_timer_get_time();
  }
#endif
  return 1;
}
// Physics_PollEvents(function(kind, a, b, x, y, z, impulse) ... end); kind = "begin" | "end"
static int l_Physics_PollEvents(lua_State* L) {
  luaL_checktype(L, 1, LUA_TFUNCTION); physNeedWorld(L);
  lua_getfield(L, LUA_REGISTRYINDEX, PHYS_WEAK_KEY); const int T = lua_gettop(L);
  while (phys::W->evN > 0) {
    phys::Ev e = phys::W->ev[phys::W->evHead]; phys::W->evHead = (phys::W->evHead + 1) % PHYS_EVENTS; --phys::W->evN;
    lua_pushvalue(L, 1); lua_pushstring(L, e.kind ? "end" : "begin"); lua_rawgeti(L, T, e.a + 1); lua_rawgeti(L, T, e.b + 1);
    if (lua_isnil(L, -1) || lua_isnil(L, -2)) { lua_settop(L, T); continue; }   // a body was garbage-collected meanwhile
    lua_pushnumber(L, e.p.x); lua_pushnumber(L, e.p.y); lua_pushnumber(L, e.p.z); lua_pushnumber(L, e.imp);
    lua_call(L, 7, 0);
  }
  return 0;
}
// Physics_Raycast(ox,oy,oz, dx,dy,dz [, maxDist [, mask [, out | ignoreBody ...]]])
// -> hit, body, px,py,pz, nx,ny,nz, dist, tri(nil unless mesh)   or fills the reusable `out` table and returns hit
static int l_Physics_Raycast(lua_State* L) {
  physNeedWorld(L);
  const phys::V o = physArgV(L, 1), d = physArgV(L, 4);
  const float maxT = (float)luaL_optnumber(L, 7, 1000.0); const uint32_t mask = (uint32_t)luaL_optinteger(L, 8, 0xFFFFFFFFll);
  int out = 0, ignore = -1;
  for (int a = 9; a <= 10; ++a) { if (lua_istable(L, a)) out = a; else if (luaL_testudata(L, a, LUA_RIGIDBODY_MT)) physBody(L, a, &ignore); }
  phys::Hit h;
  if (!phys::raycast(o, d, maxT, mask, ignore, h)) { lua_pushboolean(L, 0); return 1; }
  lua_getfield(L, LUA_REGISTRYINDEX, PHYS_WEAK_KEY); lua_rawgeti(L, -1, h.body + 1); lua_remove(L, -2);   // [body]
  if (out) {
    lua_pushvalue(L, -1); lua_setfield(L, out, "body"); lua_pop(L, 1);
    const char* k[7] = {"x", "y", "z", "nx", "ny", "nz", "dist"}; const float v[7] = {h.p.x, h.p.y, h.p.z, h.n.x, h.n.y, h.n.z, h.t};
    for (int i = 0; i < 7; ++i) { lua_pushnumber(L, v[i]); lua_setfield(L, out, k[i]); }
    if (h.tri >= 0) lua_pushinteger(L, h.tri); else lua_pushnil(L);
    lua_setfield(L, out, "tri"); lua_pushboolean(L, 1); return 1;
  }
  lua_pushboolean(L, 1); lua_insert(L, -2);                                                                  // [true, body]
  lua_pushnumber(L, h.p.x); lua_pushnumber(L, h.p.y); lua_pushnumber(L, h.p.z);
  lua_pushnumber(L, h.n.x); lua_pushnumber(L, h.n.y); lua_pushnumber(L, h.n.z); lua_pushnumber(L, h.t);
  if (h.tri >= 0) lua_pushinteger(L, h.tri); else lua_pushnil(L);
  return 10;
}
// Physics_ScreenToRay(sx, sy) -> ox,oy,oz, dx,dy,dz   (screen pixels, current camera)
static int l_Physics_ScreenToRay(lua_State* L) {
  const float sx = (float)luaL_checknumber(L, 1), sy = (float)luaL_checknumber(L, 2);
  if (!gR3DReady) return luaL_error(L, "Init3DRenderer() first");
  const phys::V pos{camera.position.x, camera.position.y, camera.position.z};
  const phys::V f = phys::norm(phys::V{camera.target.x, camera.target.y, camera.target.z} - pos);
  const phys::V s = phys::norm(phys::cross(f, phys::V{camera.up.x, camera.up.y, camera.up.z})), u = phys::cross(s, f);
  const float th = tanf(camera.fov * 0.5f), nx = 2.0f * sx / SCR_W - 1.0f, ny = 1.0f - 2.0f * sy / SCR_H;
  const phys::V d = phys::norm(f + s * (nx * th * ((float)HR_W / HR_H)) + u * (ny * th));
  lua_pushnumber(L, pos.x); lua_pushnumber(L, pos.y); lua_pushnumber(L, pos.z);
  lua_pushnumber(L, d.x); lua_pushnumber(L, d.y); lua_pushnumber(L, d.z); return 6;
}

// ---- debug overlay: runs at the end of Composite3DToFrame so the 2D lines land on top of the 3D layer ----
// shortcut: round shapes and meshes show their AABB (boxes show real edges); lines are white.
static void physDebugDraw(lua_State* L) {
  if (!gPhysDebug || !phys::W || !gR3DReady) return;
  const Mat4 VP = matMul(perspective(camera.fov, (float)HR_W / HR_H, camera.nearZ, camera.farZ), camera.getViewMatrix());
  int budget = 300;
  auto line = [&](phys::V a, phys::V b) {
    float P[2][3]; const phys::V pt[2] = {a, b};
    for (int i = 0; i < 2; ++i) {
      const float cx = VP.m[0][0] * pt[i].x + VP.m[0][1] * pt[i].y + VP.m[0][2] * pt[i].z + VP.m[0][3];
      const float cy = VP.m[1][0] * pt[i].x + VP.m[1][1] * pt[i].y + VP.m[1][2] * pt[i].z + VP.m[1][3];
      const float w = VP.m[3][0] * pt[i].x + VP.m[3][1] * pt[i].y + VP.m[3][2] * pt[i].z + VP.m[3][3];
      if (w < camera.nearZ) return;
      P[i][0] = (cx / w + 1.0f) * 0.5f * SCR_W; P[i][1] = (1.0f - cy / w) * 0.5f * SCR_H;
    }
    if (budget-- <= 0) return;
    lua_pushcfunction(L, l_drawLine);
    for (int i = 0; i < 2; ++i) { lua_pushinteger(L, (lua_Integer)P[i][0]); lua_pushinteger(L, (lua_Integer)P[i][1]); }
    lua_call(L, 4, 0);
  };
  static const int E[12][2] = {{0, 1}, {2, 3}, {4, 5}, {6, 7}, {0, 2}, {1, 3}, {4, 6}, {5, 7}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
  for (int i = 0; i < phys::W->nB; ++i) {
    const phys::Body& b = phys::W->B[i]; if (!b.used || b.type == phys::PLANE) continue;
    phys::V vt[8];
    if (b.type == phys::BOX) phys::boxVerts(phys::boxOf(b), vt);
    else { phys::V mn, mx; phys::bodyAABB(b, mn, mx); for (int k = 0; k < 8; ++k) vt[k] = {(k & 1) ? mx.x : mn.x, (k & 2) ? mx.y : mn.y, (k & 4) ? mx.z : mn.z}; }
    for (int e = 0; e < 12; ++e) line(vt[E[e][0]], vt[E[e][1]]);
  }
  for (int i = 0; i < phys::W->nC; ++i) {   // contact points: a small 3D cross
    const phys::Contact& c = phys::W->C[i]; const float s = 0.08f;
    line(c.p - phys::V{s, 0, 0}, c.p + phys::V{s, 0, 0}); line(c.p - phys::V{0, s, 0}, c.p + phys::V{0, s, 0});
  }
}
static int l_Composite3DToFrame_dbg(lua_State* L) { const int r = l_Composite3DToFrame(L); physDebugDraw(L); return r; }

static void registerPhysics(lua_State* L) {
  luaL_newmetatable(L, LUA_RIGIDBODY_MT);
  lua_pushcfunction(L, l_body_gc); lua_setfield(L, -2, "__gc");
  lua_newtable(L);
  static const luaL_Reg M[] = {
    {"setPosition", l_body_setPosition}, {"setRotation", l_body_setRotation}, {"setVelocity", l_body_setVelocity},
    {"applyForce", l_body_applyForce}, {"applyImpulse", l_body_applyImpulse}, {"getPosition", l_body_getPosition},
    {"getVelocity", l_body_getVelocity}, {"getRotation", l_body_getRotation}, {"sleep", l_body_sleep}, {"wake", l_body_wake},
    {"remove", l_body_remove}, {"bind", l_body_bind}, {"unbind", l_body_unbind}, {"setBindOffset", l_body_setBindOffset},
    {"setBindRotation", l_body_setBindRotation}, {"setBindScale", l_body_setBindScale}, {"setBindSpace", l_body_setBindSpace},
    {"setBindFlags", l_body_setBindFlags}, {"setLockPosition", l_body_setLockPosition}, {"setLockRotation", l_body_setLockRotation},
    {"setLockRotationSpace", l_body_setLockRotationSpace}, {"setLocks", l_body_setLocks}, {"lockAll", l_body_lockAll},
    {"unlockAll", l_body_unlockAll}, {"setAutoFreeze", l_body_setAutoFreeze}, {"getAutoFreeze", l_body_getAutoFreeze},
    {"isFrozen", l_body_isFrozen}, {"setTrigger", l_body_setTrigger}, {"isTrigger", l_body_isTrigger},
    {"isTouching", l_Physics_Touching}, {nullptr, nullptr}};
  luaL_setfuncs(L, M, 0); lua_setfield(L, -2, "__index"); lua_pop(L, 1);
  lua_register(L, "Physics_Init", l_Physics_Init); lua_register(L, "Physics_Step", l_Physics_Step);
  lua_register(L, "Physics_SetGravity", l_Physics_SetGravity); lua_register(L, "Physics_NewBody", l_Physics_NewBody);
  lua_register(L, "Physics_Raycast", l_Physics_Raycast); lua_register(L, "Physics_ScreenToRay", l_Physics_ScreenToRay);
  lua_register(L, "Physics_Touching", l_Physics_Touching); lua_register(L, "Physics_PollEvents", l_Physics_PollEvents); lua_register(L, "Physics_DebugDraw", l_Physics_DebugDraw);
  lua_register(L, "Physics_SetQuality", l_Physics_SetQuality); lua_register(L, "Physics_SetBudget", l_Physics_SetBudget);
  lua_register(L, "Physics_SetMeshCull", l_Physics_SetMeshCull); lua_register(L, "Physics_GetMeshCull", l_Physics_GetMeshCull);
  lua_register(L, "Physics_SetAutoFreeze", l_Physics_SetAutoFreeze); lua_register(L, "Physics_GetAutoFreeze", l_Physics_GetAutoFreeze);
  lua_register(L, "Composite3DToFrame", l_Composite3DToFrame_dbg);   // same name, now also draws the debug overlay
  lua_pushinteger(L, 1); lua_setglobal(L, "MASK_WORLD"); lua_pushinteger(L, 2); lua_setglobal(L, "MASK_BODY");
  lua_pushinteger(L, 3); lua_setglobal(L, "MASK_ALL");
}
} // namespace physlua
// ===== end PHYSICS Lua API ========================================================

void registerR3D(lua_State* L) {
  Serial.println("[R3D] registering Model3D"); Serial.flush();
  registerModel3D(L);
  Serial.println("[R3D] registering globals"); Serial.flush();

  lua_register(L, "Init3DRenderer", l_Init3DRenderer);
  lua_register(L, "Begin3DFrame", l_Begin3DFrame);
  lua_register(L, "Render3D", l_Render3D);
  lua_register(L, "Render3D_SetOpt", l_Render3DSetOpt);
  lua_register(L, "Render3D_SetFilter", l_Render3DSetFilter);
  lua_register(L, "Composite3DToFrame", l_Composite3DToFrame);

  lua_register(L, "Camera3D_SetPosition", l_Camera3D_setPosition);
  lua_register(L, "Camera3D_GetPosition", l_Camera3D_getPosition);
  lua_register(L, "Camera3D_SetTarget", l_Camera3D_setTarget);
  lua_register(L, "Camera3D_GetTarget", l_Camera3D_getTarget);
  lua_register(L, "Camera3D_SetFov", l_Camera3D_setFov);
  lua_register(L, "Camera3D_SetNearFar", l_Camera3D_setNearFar);
  lua_register(L, "Camera3D_SetYawPitch", l_Camera3D_setYawPitch);
  lua_register(L, "Camera3D_GetYawPitch", l_Camera3D_getYawPitch);
  lua_register(L, "Camera3D_Rotate", l_Camera3D_rotate);
  lua_register(L, "Camera3D_Orbit", l_Camera3D_orbit);
  lua_register(L, "Camera3D_Freecam", l_Camera3D_freecam);
  lua_register(L, "Camera3D_Move", l_Camera3D_move);
  physlua::registerPhysics(L);   // after Composite3DToFrame: it wraps it with the debug overlay
  Serial.println("[R3D] Registered APIs"); Serial.flush();
}

void PrintMemReport(){
  Serial.println("=====================");
  Serial.printf("[KERNEL] Memory Report");
  Serial.printf("\n");
  if (ESP.getPsramSize() > 0) {
    Serial.printf("PSRAM Length: %.2f MB\n", ESP.getPsramSize() / 1048576.0);
    Serial.printf("Available PSRAM: %.2f MB\n", ESP.getFreePsram() / 1048576.0);
  } else {
    Serial.println("PSRAM not found.");
  }
  Serial.println("=== RAM ===");
  Serial.printf("RAM Length (Heap): %.2f MB\n", ESP.getHeapSize() / 1048576.0);
  Serial.printf("Available RAM: %.2f MB\n", ESP.getFreeHeap() / 1048576.0);

  Serial.println("=====================");
}

int l_OS_PrintMemReport(lua_State* L){
  PrintMemReport();
  return 0;
}

// ===== RESGISTER EXPORTED FUNCTIONS =====
void registerApis(lua_State* L) {
  //lua_register(L, "teste", l_teste);
  lua_register(L, "endProgram", l_endProgram);
  lua_register(L, "OS_PrintMemReport", l_OS_PrintMemReport);
  lua_register(L, LUA_CLEAR_SCREEN_DEFINITION, l_clearScreen);
  lua_register(L, LUA_UPDATE_SCREEN_DEFINITION, l_updateScreen);
  lua_register(L, LUA_GET_FREE_MEMORY_DEFINITION, l_getFreeMemory);
  lua_register(L, LUA_GET_MEMORY_SIZE_DEFINITION, l_getMemorySize);
  lua_register(L, LUA_GET_FREE_HEAP_MEMORY_DEFINITION, l_getFreeHeapMemory);
  lua_register(L, LUA_GET_HEAP_MEMORY_SIZE_DEFINITION, l_getHeapMemorySize);
  lua_register(L, LUA_GET_CPU_TEMPERATURE_DEFINITION, l_getCpuTemperature);
  lua_register(L, LUA_GET_LUA_HEAP_USAGE_DEFINITION, l_getLuaHeapUsage);
  lua_register(L, LUA_GET_TIME_DEFINITION, l_getTime);
  lua_register(L, LUA_GET_USER_USERNAME_DEFINITION, l_getUserUsername);
  lua_register(L, LUA_GET_USER_PASSWORD_DEFINITION, l_getUserPassword);
  lua_register(L, LUA_OS_SLEEP_DEFINITION, l_OS_Sleep);
  lua_register(L, LUA_OS_RESTART_DEFINITION, l_OS_Restart);
  lua_register(L, LUA_OS_START_PROGRAM_DEFINITION, l_OS_StartProgram);
  lua_register(L, LUA_OS_GET_KERNEL_VERSION_DEFINITION, l_OS_GetKernelVersion);
  lua_register(L, LUA_OS_SET_KEYBOARD_DELAY_DEFINITION, l_OS_SetKeyboardDelay);
  lua_register(L, LUA_OS_SET_MAX_FRAMERATE_DEFINITION, l_OS_SetMaxFramerate);
  lua_register(L, LUA_OS_GET_PRESSED_KEY_DEFINITION, l_OS_GetPressedKey);
  lua_register(L, LUA_OS_IS_KEY_PRESSED_DEFINITION, l_OS_IsKeyPressed);
  lua_register(L, LUA_OS_SAVE_BIOS_CONFIGURATION_DEFINITION, l_OS_SaveBiosConfig);
  lua_register(L, LUA_OS_SAVE_SYSTEM_CONFIGURATION_DEFINITION, l_OS_SaveSystemConfig);
  lua_register(L, LUA_OS_SAVE_USER_CONFIGURATION_DEFINITION, l_OS_SaveUserConfig);
  lua_register(L, LUA_OS_SET_BIOS_CONFIG_INTEGER_KEY, l_OS_SetBiosConfigIntegerKey);
  lua_register(L, LUA_OS_SET_BIOS_CONFIG_STRING_KEY, l_OS_SetBiosConfigStringKey);
  lua_register(L, LUA_OS_SET_SYSTEM_CONFIG_INTEGER_KEY, l_OS_SetSystemConfigIntegerKey);
  lua_register(L, LUA_OS_SET_SYSTEM_CONFIG_STRING_KEY, l_OS_SetSystemConfigStringKey);
  lua_register(L, LUA_OS_SET_USER_CONFIG_INTEGER_KEY, l_OS_SetUserConfigIntegerKey);
  lua_register(L, LUA_OS_SET_USER_CONFIG_STRING_KEY, l_OS_SetUserConfigStringKey);
  
  //#define STACKCHK(tag) do { Serial.printf("[LUA] %s top=%d\n", tag, lua_gettop(L)); Serial.flush(); } while(0)
  
  registerTime(L); //STACKCHK("time");
  registerSprite(L); //STACKCHK("spr");
  registerFont(L); //STACKCHK("font");
  lua_register(L, LUA_OS_HAS_MOUSE_CONNECTED_DEFINITION, l_OS_HasMouseConnected);
  lua_register(L, LUA_OS_GET_MOUSE_POSITION_DEFINITION, l_OS_GetMousePosition);
  lua_register(L, LUA_OS_IS_MOUSE1_PRESSED_DEFINITION, l_OS_IsMouse1Pressed);
  lua_register(L, LUA_OS_IS_MOUSE2_PRESSED_DEFINITION, l_OS_IsMouse2Pressed);
  lua_register(L, LUA_OS_GET_MOUSE_SCROLL_DELTA_DEFINITION, l_OS_GetMouseScrollDelta);
  lua_register(L, LUA_OS_GET_MOUSE_DELTA_DEFINITION, l_OS_GetMouseDelta);
  lua_register(L, LUA_OS_UPDATE_MOUSE_TASK_DEFINITION, l_OS_UpdateMouseTask);
  lua_register(L, LUA_OS_IS_WIFI_ENABLED_DEFINITION, l_OS_IsWifiEnabled);
  lua_register(L, LUA_OS_IS_BLUETOOTH_ENABLED_DEFINITION, l_OS_IsBluetoothEnabled);
  lua_register(L, LUA_OS_ENABLE_WIFI_DEFINITION, l_OS_EnableWifi);
  lua_register(L, LUA_OS_DISABLE_WIFI_DEFINITION, l_OS_DisableWifi);
  lua_register(L, LUA_OS_ENABLE_BLUETOOTH_DEFINITION, l_OS_EnableBluetooth);
  lua_register(L, LUA_OS_GET_CONNECTED_BLUETOOTH_NAME_DEFINITION, l_OS_GetConnectedBluetoothName);
  lua_register(L, LUA_OS_DISABLE_BLUETOOTH_DEFINITION, l_OS_DisableBluetooth);
  lua_register(L, LUA_DISPLAY_DRAW_RECT_DEFINITION, l_drawRect);
  lua_register(L, LUA_DISPLAY_DRAW_ELIPSE_DEFINITION, l_drawElipse);
  lua_register(L, LUA_DISPLAY_DRAW_ARC_DEFINITION, l_drawArc);
  lua_register(L, LUA_DISPLAY_DRAW_POLIGON_DEFINITION, l_drawPoligon);
  lua_register(L, LUA_DISPLAY_DRAW_LINE_DEFINITION, l_drawLine);
  lua_register(L, LUA_OS_GET_FOUND_WIFI_NETWORKS_DEFINITION, l_OS_GetFoundWifiNetworks);
  lua_register(L, LUA_OS_FORGET_WIFI_DEFINITION, l_OS_ForgetWifi);
  lua_register(L, LUA_OS_CONNECT_WIFI_DEFINITION, l_OS_ConnectWifi);
  lua_register(L, LUA_OS_GET_WIFI_STATUS_DEFINITION, l_OS_GetWifiStatus);
  lua_register(L, LUA_OS_GET_CONNECTED_WIFI_SSID_DEFINITION, l_OS_GetConnectedWifiSSID);
  lua_register(L, LUA_OS_IS_WIFI_SCANNING_DEFINITION, l_OS_IsWifiScanning);
  registerR3D(L);
  Serial.println("[LUA] registered R3D"); Serial.flush();
}

// ===== COMPLETE PROGRAM UNLOAD =====
// lua_close() destroys everything that lives INSIDE the VM: variables, tables, closures, and (via __gc) Sprite, Font, Model3D with
// all instances and open files. This function cleans up what the program left OUTSIDE the VM, in the kernel, so the next
// program starts as after a boot. Runs in the Lua task, AFTER lua_close().
static void programUnloadKernelState() {
  // --- 3D: model queue, held color buffers / pending layer and camera ---
  r3dQueueClear();
  r3dResetLayers();
  r3dShutdown();
  physlua::physShutdown();
  camera = Camera();

  // --- 2D screen: black frame buffers and all dirty-rect / command diff tracking reset ---
  // (the diff compares command hashes, and Font's hash uses the data pointer: a new Font may land at the address
  //  of an old one; resetting the tracking guarantees nothing from the previous program is reused)
  if (gPresentMutex) xSemaphoreTake(gPresentMutex, portMAX_DELAY);
  for (int i = 0; i < 2; ++i) {
    LGFX_Sprite* b = frameBufs[i];
    uint8_t* px = (uint8_t*)b->getBuffer();
    if (px) memset(px, 0, (size_t)b->width() * (size_t)b->height() * 2);
    bufDirty[i].n = 0;
  }
  frameDirtyAccum.n = 0;
  frameDirtyPrev.n = 0;
  gPendClear.n = 0;
  gCmdN = 0; gCmdPrevN = 0;
  gCmdOverflow = false;
  gCmdPrevValid = false;
  gClearedSinceUpdate = false;
  gLayerPrevShown = 0;
  gLastShownIdx = -1;
  frameEverPushed = false;     // the next program's 1st update sends the whole screen
  if (gPresentMutex) xSemaphoreGive(gPresentMutex);

  // --- Keyboard: the previous program's configuration doesn't apply to the next one ---
  kbDelayMs = KB_DEFAULT_DELAY_MS;
  kbTimerStarted = false;
  kbLastAcceptMs = 0;
  kbLayer = 0;
  kbCapsLock = false;

  // Waits for the keys to be released: the one that caused the switch (HOME, ENTER...) must not leak into the new program
  bool m[KB_ROWS][KB_COLS];
  const uint32_t t0 = millis();
  while ((millis() - t0) < 1000) {
    keyboardScanInto(m);
    bool any = false;
    for (int l = 0; l < KB_ROWS && !any; l++)
      for (int c = 0; c < KB_COLS; c++) if (m[l][c]) { any = true; break; }
    if (!any) break;
    vTaskDelay(pdMS_TO_TICKS(15));
  }
}

// ===== Lua Task (Core 1) =====
// Runs ONE Lua program in its own VM. Returns true if the program called OS_StartProgram() (then the task
// destroys the VM and calls again with the new path), false if the task should end.
static bool runLuaProgram(const char* scriptPath) {
  luaHeapUsed = 0;
  gFrameIntervalUs = 0;        // each new Lua VM starts with unlimited framerate
  gLastFrameStartUs = 0;

  Serial.println("[LUA] Starting lua_newstate..."); Serial.flush();
  lua_State* L = lua_newstate(lua_psram_alloc, NULL, esp_random());
  if (!L) {
    Serial.println("ERR: Couldn't create LUA VM");
    Serial.flush();
    return false;
  }
  Serial.println("[LUA] newstate Created"); Serial.flush();

  luaL_openlibs(L);
  lua_atpanic(L, r3d_lua_panic);

  Serial.println("[LUA] registering apis..."); Serial.flush();
  registerApis(L);

  Serial.printf("[LUA] opening program at %s\n", scriptPath); Serial.flush();
  File f = SD.open(scriptPath);
  if (!f) {
    Serial.printf("ERR: %s not found\n", scriptPath);
    Serial.flush();
    lua_close(L);
    return false;
  }

  size_t size = f.size();
  Serial.printf("[LUA] script size=%u\n", (unsigned)size); Serial.flush();
  char* buffer = (char*)psramFirstAlloc(size + 1);
  if (!buffer) {
    Serial.println("ERR: No RAM available for script");
    Serial.flush();
    f.close();
    lua_close(L);
    return false;
  }

  f.readBytes(buffer, size);
  buffer[size] = '\0';
  f.close();
  Serial.println("[LUA] No errors found on script. Running."); Serial.flush();

  luaTaskHandle = xTaskGetCurrentTaskHandle();
  luaTaskAlive = true;

  // RUNS BEFORE FREEING
  if (luaL_dostring(L, buffer) != LUA_OK) {
    if (!gNextProgramReq) {   // a program switch also exits as an "error": it isn't a real failure
      Serial.printf("LUA ERROR: %s\n", lua_tostring(L, -1));
      Serial.flush();
    }
  }

  luaTaskAlive = false;
  gCurrentIsHome = false;
  free(buffer);

  // LOOP (the program ended on its own: the VM stays alive until someone asks to exit or switch programs)
  while (!luaRequestExit && !gNextProgramReq) {
    vTaskDelay(10 / portTICK_PERIOD_MS);
  }

  const bool switching = gNextProgramReq;
  lua_sethook(L, NULL, 0, 0);
  luaRequestExit = false;

  Serial.printf("[LUA] stack: size=%u B, min free (high-water)=%u B\n",
                (unsigned)LUA_TASK_STACK, (unsigned)uxTaskGetStackHighWaterMark(NULL));

  const uint32_t psramBefore = (uint32_t)ESP.getFreePsram();
  const uint32_t heapBefore  = (uint32_t)ESP.getFreeHeap();

  // Before destroying the VM: no model in the 3D queue and no frame in flight using the buffers
  r3dQueueClear();
  displayWaitIdle();

  lua_close(L);                 // runs the __gc methods (Model3D, sprites, fonts...) and returns the VM memory
  programUnloadKernelState();   // clears what the program left outside the VM (3D, screen, keyboard)

  Serial.printf("[LUA] VM Shutdown: lua heap residual=%u, psram %u -> %u, heap %u -> %u\n",
                (unsigned)luaHeapUsed, (unsigned)psramBefore, (unsigned)ESP.getFreePsram(),
                (unsigned)heapBefore, (unsigned)ESP.getFreeHeap());
  if (luaHeapUsed != 0) Serial.println("[LUA] WARN: VM memory did not return to zero after lua_close");
  return switching;
}

void taskLuaApp(void* arg) {
  Serial.printf("== Lua Task Started at Core: %d ==\n", xPortGetCoreID());
  Serial.printf("[LUA] free heap=%u psram=%u\n", (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getFreePsram());
  Serial.flush();

  static char path[LUA_PROGRAM_PATH_MAX];
  snprintf(path, sizeof(path), "%s", HOME_PROGRAM_PATH);   // programa inicial

  gNextProgramReq = false;
  for (;;) {
    if (strcmp(path, OTA_SENTINEL) == 0) {   // the previous VM has already been destroyed and the PSRAM returned
      gOtaVmClosed = true;
      while (!gNextProgramReq) {                  // OTA: never reached (ends in restart); check: the kernel requests HOME
        if (otaLuaRunReq) { otaCheckRun(); otaLuaRunReq = false; }
        vTaskDelay(pdMS_TO_TICKS(20));
      }
      portENTER_CRITICAL(&gProgMux);
      strlcpy(path, gNextProgramPath, sizeof(path));
      gNextProgramReq = false;
      portEXIT_CRITICAL(&gProgMux);
      gOtaVmClosed = false;
      continue;
    }
    gCurrentIsHome = (strcmp(path, HOME_PROGRAM_PATH) == 0);
    const bool switching = runLuaProgram(path);
    gCurrentIsHome = false;

    if (!switching) {
      // The program ended (endProgram) or failed to start. The task does NOT die: it stays alive waiting for a request
      // (HOME), otherwise the kernel would have no way back to sys.lua.
      Serial.println("[LUA] no program running, waiting for HOME");
      while (!gNextProgramReq) vTaskDelay(pdMS_TO_TICKS(20));
    }

    // program switch: takes the new path and starts a new VM
    portENTER_CRITICAL(&gProgMux);
    strlcpy(path, gNextProgramPath, sizeof(path));
    gNextProgramReq = false;
    portEXIT_CRITICAL(&gProgMux);
    Serial.printf("[LUA] starting program %s (free heap=%u psram=%u)\n",
                  path, (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getFreePsram());
  }
}

// Boot
Sprite* boot_bg = new Sprite();
Sprite* boot_loadingicon = new Sprite();

TaskHandle_t bootTaskHandle = NULL;
bool bootTaskExit = false;

void taskDrawBootImages(void* arg) {
  while (bootTaskExit != true) {
    boot_loadingicon->rotation += 8;

    boot_bg->draw(0,0);
    boot_loadingicon->draw(204,118);

    frame.pushSprite(0, 0);

    vTaskDelay(pdMS_TO_TICKS(16));
  }

  vTaskDelete(bootTaskHandle);
}

// ===================================================================================================
// OTA via GitHub Releases
// wifiTask -> otaCheckTask (finds a newer release) -> Y/N popup -> kernel closes the Lua VM and takes the display ->
// otaWorker downloads to /update on the SD, writes the flash and restarts -> on the next boot otaBootApply() extracts the zip.
// ===================================================================================================

// "v0.5.13" / "ALPHA 0.5.13" / "0.5.13" -> numero comparavel
static long otaVer(const char* s) {
  while (*s && (*s < '0' || *s > '9')) s++;
  int a = 0, b = 0, c = 0;
  sscanf(s, "%d.%d.%d", &a, &b, &c);
  return a * 1000000L + b * 1000L + c;
}

// HTTP destination: buffer (JSON) or SD file. Global (not a parameter) so it doesn't depend on a type
// declared before the prototypes the IDE generates.
struct OtaSink { uint8_t* buf; size_t cap, len; File* file; size_t total; int p0, p1; bool bad; };
static OtaSink gSink;

static esp_err_t otaEvt(esp_http_client_event_t* e) {
  // the redirect bodies (301/302) also arrive here: only the final 200 matters
  if (e->event_id != HTTP_EVENT_ON_DATA || esp_http_client_get_status_code(e->client) != 200) return ESP_OK;
  if (gSink.file) {
    if (gSink.file->write((const uint8_t*)e->data, e->data_len) != (size_t)e->data_len) { gSink.bad = true; return ESP_FAIL; }
  } else {
    if (gSink.len + e->data_len > gSink.cap) { gSink.bad = true; return ESP_FAIL; }
    memcpy(gSink.buf + gSink.len, e->data, e->data_len);
  }
  gSink.len += e->data_len;
  if (gSink.total) gOtaProgress = gSink.p0 + (int)((uint64_t)gSink.len * (gSink.p1 - gSink.p0) / gSink.total);
  return ESP_OK;
}

// GET with TLS validated by the CA bundle; follows redirects (the GitHub download goes to the CDN)
static bool otaGet(const char* url) {
  esp_http_client_config_t cfg = {};
  cfg.url = url;
  cfg.event_handler = otaEvt;
  cfg.crt_bundle_attach = esp_crt_bundle_attach;
  cfg.user_agent = "RazorOS";            // o GitHub exige User-Agent
  cfg.timeout_ms = 20000;
  cfg.buffer_size = gSink.file ? 4096 : 1024;      // download: the signed CDN URL is long; check: saves internal RAM
  cfg.buffer_size_tx = gSink.file ? 2048 : 512;
  cfg.max_redirection_count = 5;
  esp_http_client_handle_t c = esp_http_client_init(&cfg);
  if (!c) return false;
  const esp_err_t err = esp_http_client_perform(c);
  const int code = esp_http_client_get_status_code(c);
  esp_http_client_cleanup(c);
  Serial.printf("[OTA] GET err=%d http=%d bytes=%u\n", (int)err, code, (unsigned)gSink.len);
  return err == ESP_OK && code == 200 && !gSink.bad;
}

static bool otaDownload(const char* url, const char* path, size_t expect, int p0, int p1) {
  File f = SD.open(path, FILE_WRITE);
  if (!f) return false;
  gSink = OtaSink();
  gSink.file = &f; gSink.total = expect; gSink.p0 = p0; gSink.p1 = p1;
  const bool ok = otaGet(url);
  f.close();
  return ok && (expect == 0 || gSink.len == expect);   // size different from the announced one = truncated download
}

// Short task: queries the latest release and, if it is newer than the current one, raises otaAskState
static void otaCheckRun() {
  uint8_t* body = (uint8_t*)heap_caps_malloc(OTA_JSON_MAX + 1, MALLOC_CAP_SPIRAM);
  bool answered = false;   // the API answered 200 (even without a new version)
  Serial.printf("[OTA] checking %s (internal RAM: free %u, largest block %u)\n", OTA_API_URL,
                (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
  if (body) {
    gSink = OtaSink();
    gSink.buf = body; gSink.cap = OTA_JSON_MAX;
    if (otaGet(OTA_API_URL)) {
      answered = true;
      body[gSink.len] = 0;
      StaticJsonDocument<192> flt;   // keeps only what matters
      flt["tag_name"] = true;
      flt["assets"][0]["name"] = true;
      flt["assets"][0]["size"] = true;
      flt["assets"][0]["browser_download_url"] = true;
      DynamicJsonDocument doc(4096);
      const DeserializationError je = deserializeJson(doc, (char*)body, DeserializationOption::Filter(flt));
      if (je) Serial.printf("[OTA] invalid JSON: %s\n", je.c_str());
      else {
        const char* tag = doc["tag_name"] | "";
        char fw[256] = "", zp[256] = "";
        size_t fwSz = 0, zipSz = 0;
        for (JsonObject a : doc["assets"].as<JsonArray>()) {
          const char* n = a["name"] | "";
          if (!strcmp(n, OTA_FW_ASSET)) { strlcpy(fw, a["browser_download_url"] | "", sizeof(fw)); fwSz = a["size"] | 0; }
          else if (!strcmp(n, OTA_ZIP_ASSET)) { strlcpy(zp, a["browser_download_url"] | "", sizeof(zp)); zipSz = a["size"] | 0; }
        }
        Serial.printf("[OTA] release %s (current %s)\n", tag, KERNEL_VERSION);
        if (fw[0] && otaVer(tag) > otaVer(KERNEL_VERSION) && strcmp(tag, otaDeclined) != 0 && otaAskState == 0) {
          strlcpy(otaTag, tag, sizeof(otaTag));
          strlcpy(otaFwUrl, fw, sizeof(otaFwUrl));
          strlcpy(otaZipUrl, zp, sizeof(otaZipUrl));
          otaFwSize = fwSz; otaZipSize = zipSz;
          otaAskState = 1;   // last: the kernel only reads the fields above after this
        }
      }
    }
  }
  if (body) free(body);
  otaChecked = answered;
  if (!answered) { otaFails++; otaRetryMs = millis() + 90000; Serial.printf("[OTA] check failed (%u/3), retrying in 90 s\n", (unsigned)otaFails);
    if (gBootComplete && !gOtaActive && otaFails < 3) otaClosedCheckReq = true;   // failed with Lua running: redo with the VM closed
  }
  otaBusy = false;
}

static void otaCheckTask(void*) {
  otaCheckRun();
  vTaskDelete(NULL);
}

static void otaMaybeCheck() {
  // only after boot and Lua's 1st frame: the popup never appears over an empty screen
  if (otaChecked || otaBusy || otaFails >= 3 || gOtaActive || !gBootComplete || gLastShownIdx < 0) return;
  if (otaClosedCheckReq) return;   // a check with the VM closed is already pending (the kernel runs it when in sys.lua)
  if ((int32_t)(millis() - otaRetryMs) < 0) return;
  // With the Lua VM open, internal RAM can't hold TLS (mbedtls_ssl_setup fails with ALLOC_FAILED, -0x7F00): don't try
  // and don't even spend the task's 12 KB stack; go straight to the check with the VM closed (kernelOtaClosedCheck).
  if (heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) < OTA_TLS_MIN_FREE) {
    Serial.printf("[OTA] not enough internal RAM for TLS with Lua running (%u B free): checking with the VM closed\n",
                  (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    otaClosedCheckReq = true;
    return;
  }
  // No new task (12 KB of stack in internal RAM): kernelTask itself runs otaCheckRun() (see kernelTask)
  otaBusy = true;
  otaKernelCheckReq = true;
}

// Called by syncTime() at boot: runs the check and waits (up to 30 s) with Wi-Fi still on.
// The popup only appears later, when Lua draws the 1st frame.
static void otaBootCheck() {
  otaBusy = true;
  if (xTaskCreatePinnedToCore(otaCheckTask, "OTA_CHECK", 12288, NULL, 1, NULL, 0) != pdPASS) { otaBusy = false; return; }
  for (int i = 0; i < 600 && otaBusy; i++) delay(50);
}

// ----- Progress screen (draws directly on tft: only the kernel touches the panel during OTA) -----
static void otaDrawProgress(const char* st, int pct) {
  static char lastSt[40] = "";
  static int lastPct = -9;
  if (pct < 0) pct = 0;
  if (pct > 100) pct = 100;
  if (pct == lastPct && !strcmp(st, lastSt)) return;
  lastPct = pct;
  strlcpy(lastSt, st, sizeof(lastSt));

  const int bx = 60, by = 170, bw = 360, bh = 16, fillW = bw * pct / 100;
  tft.setFont(&fonts::Font2);
  tft.setTextSize(1);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setTextDatum(textdatum_t::top_center);
  tft.drawString("RazorOS", 240, 90);
  tft.fillRect(0, 125, 480, 24, TFT_BLACK);
  tft.drawString(st, 240, 128);
  tft.drawRect(bx - 1, by - 1, bw + 2, bh + 2, TFT_WHITE);
  tft.fillRect(bx, by, fillW, bh, TFT_GREEN);
  tft.fillRect(bx + fillW, by, bw - fillW, bh, TFT_BLACK);
  char b[8];
  snprintf(b, sizeof(b), "%d%%", pct);
  tft.fillRect(0, 195, 480, 24, TFT_BLACK);
  tft.drawString(b, 240, 198);
}

static void otaCleanUpdateDir() {
  SD.remove("/update/state.json");
  SD.remove("/update/fw.bin");
  SD.remove("/update/sd.zip");
  SD.rmdir("/update");
}

// Any failure: cleans the SD and restarts (boot returns to sys.lua and nothing was changed in flash)
static void otaFail(const char* why) {
  Serial.printf("[OTA] FAILED: %s\n", why);
  Update.abort();
  otaCleanUpdateDir();
  gOtaStatus = "Update failed";
  vTaskDelay(pdMS_TO_TICKS(3000));
  esp_restart();
}

static void otaWorker(void*) {
  const bool hasZip = otaZipUrl[0] != 0;
  SD.mkdir("/update");

  gOtaStatus = "Connecting to Wi-Fi";
  if (!wifiEnabled) wifiApply(true);   // boot leaves Wi-Fi off until Lua turns it on: connects to the saved network
  for (int i = 0; i < 450 && WiFi.status() != WL_CONNECTED; i++) vTaskDelay(pdMS_TO_TICKS(100));
  if (WiFi.status() != WL_CONNECTED) {
    Serial.printf("[OTA] Wi-Fi status=%d, saved network='%s'\n", (int)WiFi.status(), wifiSavedSsid);
    otaFail("no Wi-Fi");
  }

  gOtaStatus = "Downloading firmware";
  if (!otaDownload(otaFwUrl, "/update/fw.bin", otaFwSize, 0, hasZip ? 70 : 100)) otaFail("firmware download");
  if (hasZip) {
    gOtaStatus = "Downloading SD files";
    if (!otaDownload(otaZipUrl, "/update/sd.zip", otaZipSize, 70, 100)) otaFail("zip download");
  }

  // Writes to flash from the SD (without depending on the network at the critical moment)
  gOtaStatus = "Installing";
  gOtaProgress = 0;
  File f = SD.open("/update/fw.bin");
  if (!f) otaFail("open fw.bin");
  const size_t sz = f.size();
  if (!Update.begin(sz, U_FLASH)) otaFail("Update.begin (OTA partition, or .bin too large)");
  uint8_t* buf = (uint8_t*)heap_caps_malloc(4096, MALLOC_CAP_SPIRAM);
  if (!buf) otaFail("out of RAM");
  size_t done = 0, n;
  while ((n = f.read(buf, 4096)) > 0) {
    if (Update.write(buf, n) != n) otaFail("Update.write");
    done += n;
    gOtaProgress = (int)((uint64_t)done * 100 / sz);
  }
  f.close();
  if (!Update.end(true)) otaFail("Update.end (invalid image)");

  // Only now is the new firmware active: mark the zip for the next boot to extract
  if (hasZip) {
    File s = SD.open("/update/state.json", FILE_WRITE);
    if (s) { s.print("{\"sd_pending\":true}"); s.close(); }
  }
  gOtaStatus = "Restarting";
  gOtaProgress = 100;
  vTaskDelay(pdMS_TO_TICKS(1000));
  esp_restart();
}

// With Lua running, TLS doesn't fit in internal RAM (the VM holds ~120 KB). On the home screen, the kernel closes the VM for a few
// seconds, checks and returns to sys.lua (or opens the popup, if there is a new version).
static void kernelOtaClosedCheck() {
  otaClosedCheckReq = false;
  gOtaActive = true;                        // bloqueia outras checagens
  requestProgramSwitch(OTA_SENTINEL);
  const uint32_t t0 = millis();
  while (!gOtaVmClosed && (millis() - t0) < 8000) vTaskDelay(pdMS_TO_TICKS(20));
  if (!gOtaVmClosed) esp_restart();         // the program didn't unwind: same last resort as HOME
  // Bluetooth stays on. Without creating the check task (12 KB of internal stack), runs the check on the stack
  // of the Lua task, which is idle waiting for the next program (see taskLuaApp).
  otaLuaRunReq = true;
  const uint32_t tc = millis();
  while (otaLuaRunReq && (millis() - tc) < 40000) vTaskDelay(pdMS_TO_TICKS(50));
  if (!otaChecked) otaFails = 3;            // failed again: give up until Wi-Fi reconnects
  if (otaAskState == 1) kernelRunOtaDialog();   // Y doesn't return (installs and restarts); N comes back here
  gOtaActive = false;
  requestProgramSwitch(HOME_PROGRAM_PATH);  // reabre o sys.lua
}

// ----- "Update available" popup + display takeover -----
static void kernelRunOtaDialog() {
  kernelDisplayBegin();
  toastActive = false;

  const int W = 380, H = 130;
  const int x = (tft.width() - W) / 2, y = (tft.height() - H) / 2, cx = x + W / 2;
  const uint16_t bg = tft.color565(20, 20, 20);
  char line[56];
  snprintf(line, sizeof(line), "%s -> %s", KERNEL_VERSION, otaTag);
  tft.fillRoundRect(x, y, W, H, 8, bg);
  tft.drawRoundRect(x, y, W, H, 8, TFT_WHITE);
  tft.setFont(&fonts::Font2);
  tft.setTextSize(1);
  tft.setTextColor(TFT_WHITE, bg);
  tft.setTextDatum(textdatum_t::top_center);
  tft.drawString("Update available", cx, y + 14);
  tft.drawString(line, cx, y + 44);
  tft.drawString("Download and install now?", cx, y + 68);
  tft.drawString("[Y] Update        [N] Later", cx, y + 102);

  if (!kernelWaitSN()) {
    strlcpy(otaDeclined, otaTag, sizeof(otaDeclined));   // don't ask again for this version until the next boot
    kernelRepaint(0, 0, tft.width(), tft.height());
    kernelDisplayEnd();
    otaAskState = 0;
    return;
  }

  // Y: releases the display just so Lua can wake up and unwind, closes the VM and takes the display again
  gOtaActive = true;
  kernelDisplayEnd();
  requestProgramSwitch(OTA_SENTINEL);
  const uint32_t t0 = millis();
  while (!gOtaVmClosed && (millis() - t0) < 8000) vTaskDelay(pdMS_TO_TICKS(20));
  if (!gOtaVmClosed) esp_restart();      // the program didn't unwind: same last resort as HOME

  bluetoothApply(false);                 // frees internal RAM for TLS (the BLE mouse doesn't matter here)
  WiFi.setSleep(false);
  vTaskDelay(pdMS_TO_TICKS(1000));       // the BLE stack takes a moment to release the memory

  kernelDisplayBegin();                  // NEVER returned: the kernel is the sole owner of the panel until restart
  tft.fillScreen(TFT_BLACK);
  gOtaStatus = "Preparando";
  gOtaProgress = 0;
  xTaskCreatePinnedToCore(otaWorker, "OTA_WORKER", 12288, NULL, 1, NULL, 1);
  for (;;) {                             // this loop replaces kernelTask's loop: HOME/Wi-Fi/BT are ignored
    otaDrawProgress(gOtaStatus, gOtaProgress);
    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

// ----- Configuration JSON merge (ArduinoJson v6) -----
// Copies to 'dst' only the keys that don't exist. Returns true if it added anything.
static bool jsonMergeMissing(JsonObject dst, JsonObjectConst src) {
  bool changed = false;
  for (JsonPairConst kv : src) {
    const char* key = kv.key().c_str();
    if (!dst.containsKey(key)) {
      dst[String(key)] = kv.value();          // copia profunda; String copia a chave
      changed = true;
    } else {
      JsonVariant d = dst[key];
      if (d.is<JsonObject>() && kv.value().is<JsonObjectConst>())
        changed |= jsonMergeMissing(d.as<JsonObject>(), kv.value().as<JsonObjectConst>());
      // any other case: the key exists, keep the SD value
    }
  }
  return changed;
}

// 1 = merged/created, 0 = nothing to change, <0 = error (the SD file stays intact)
static int jsonMergeFile(const char* path, const char* defaultsJson) {
  String tmp = String(path) + ".upd_tmp";
  // power loss between remove and rename (below): only the already validated temporary file was left
  if (!SD.exists(path) && SD.exists(tmp.c_str())) SD.rename(tmp.c_str(), path);

  DynamicJsonDocument def(JSON_MERGE_CAP);
  if (deserializeJson(def, defaultsJson)) return -1;      // const char* => strings copiadas

  if (!SD.exists(path)) {                                  // new file: create it as it came
    File f = SD.open(path, FILE_WRITE);
    if (!f) return -4;
    serializeJson(def, f); f.close();
    return 1;
  }

  DynamicJsonDocument cur(JSON_MERGE_CAP);
  File f = SD.open(path);
  DeserializationError err = deserializeJson(cur, f);
  f.close();
  if (err || !cur.is<JsonObject>()) return -2;             // corrupted: don't touch

  if (!jsonMergeMissing(cur.as<JsonObject>(), def.as<JsonObject>())) return 0;
  if (cur.overflowed()) return -3;

  File w = SD.open(tmp.c_str(), FILE_WRITE);
  if (!w) return -4;
  size_t n = serializeJson(cur, w);
  w.close();
  if (n == 0) { SD.remove(tmp.c_str()); return -4; }

  DynamicJsonDocument chk(JSON_MERGE_CAP);                 // checks that the result can be read back before swapping
  File r = SD.open(tmp.c_str());
  err = deserializeJson(chk, r);
  r.close();
  if (err) { SD.remove(tmp.c_str()); return -5; }

  SD.remove(path);
  SD.rename(tmp.c_str(), path);
  return 1;
}

// ----- Extraction of razoros_microsd.zip (on the boot after the OTA) -----
static File gZf;
static void* zOpen(const char* fn, int32_t* sz) { gZf = SD.open(fn); if (!gZf) return nullptr; *sz = gZf.size(); return &gZf; }
static void zClose(void* p) { (void)p; gZf.close(); }
static int32_t zRead(void* p, uint8_t* b, int32_t n) { (void)p; return gZf.read(b, n); }
// 3rd argument = offset origin (SEEK_SET/SEEK_CUR/SEEK_END), as in fseek
static int32_t zSeek(void* p, int32_t pos, int whence) {
  (void)p;
  if (whence == SEEK_CUR) pos += (int32_t)gZf.position();
  else if (whence == SEEK_END) pos += (int32_t)gZf.size();
  return gZf.seek(pos);
}

// true = entry handled (or deliberately ignored); false = read/write error
static bool otaExtractEntry(UNZIP& z, const char* name, uint32_t size, uint8_t* buf) {
  if (name[0] == '/' || strstr(name, "..")) return true;   // caminho suspeito: ignora
  char path[140];
  snprintf(path, sizeof(path), "/%s", name);
  const size_t L = strlen(path);
  for (size_t i = 1; i < L; i++) if (path[i] == '/') { path[i] = 0; SD.mkdir(path); path[i] = '/'; }
  if (path[L - 1] == '/') return true;                     // folder entry

  const bool usr = !strncmp(path, "/usr/", 5);
  const bool json = L > 5 && !strcmp(path + L - 5, ".json");
  if (usr && !json && SD.exists(path)) return true;        // user data is never overwritten

  if (z.openCurrentFile() != UNZ_OK) return false;
  bool ok = true;
  if (json && (usr || !strncmp(path, "/boot/", 6))) {      // configuration: key merge
    char* def = (size < JSON_MERGE_CAP) ? (char*)heap_caps_malloc(size + 1, MALLOC_CAP_SPIRAM) : nullptr;
    if (def) {
      uint32_t got = 0;
      int n;
      while (got < size && (n = z.readCurrentFile((uint8_t*)def + got, size - got)) > 0) got += n;
      def[got] = 0;
      Serial.printf("[OTA] merge %s -> %d\n", path, jsonMergeFile(path, def));   // a merge error doesn't abort
      free(def);
    } else {
      ok = false;
    }
  } else {
    char tmp[150];
    snprintf(tmp, sizeof(tmp), "%s.upd_tmp", path);
    File w = SD.open(tmp, FILE_WRITE);
    ok = (bool)w;
    int n;
    while (ok && (n = z.readCurrentFile(buf, 4096)) > 0) ok = (w.write(buf, n) == (size_t)n);
    if (w) w.close();
    if (ok) { SD.remove(path); ok = SD.rename(tmp, path); }
    else SD.remove(tmp);
  }
  z.closeCurrentFile();
  return ok;
}

static bool otaExtractZip() {
  UNZIP* z = new UNZIP;   // ~41 KB (includes the inflate dictionary): goes to PSRAM and is freed at the end
  uint8_t* buf = (uint8_t*)heap_caps_malloc(4096, MALLOC_CAP_SPIRAM);
  bool ok = false;
  if (z && buf && z->openZIP("/update/sd.zip", zOpen, zClose, zRead, zSeek) == UNZ_OK) {
    unz_file_info fi;
    char name[128];
    uint32_t total = 0, done = 0;
    for (int rc = z->gotoFirstFile(); rc == UNZ_OK; rc = z->gotoNextFile())
      if (z->getFileInfo(&fi, name, sizeof(name), NULL, 0, NULL, 0) == UNZ_OK) total += fi.uncompressed_size;
    ok = true;
    for (int rc = z->gotoFirstFile(); rc == UNZ_OK; rc = z->gotoNextFile()) {
      if (z->getFileInfo(&fi, name, sizeof(name), NULL, 0, NULL, 0) != UNZ_OK) { ok = false; break; }
      otaDrawProgress("Updating SD files", total ? (int)((uint64_t)done * 100 / total) : 100);
      if (!otaExtractEntry(*z, name, fi.uncompressed_size, buf)) { Serial.printf("[OTA] error in %s\n", name); ok = false; break; }
      done += fi.uncompressed_size;
    }
    z->closeZIP();
  }
  if (buf) free(buf);
  delete z;
  return ok;
}

// Called in setup(), right after starting the SD
static void otaBootApply() {
  if (!SD.exists("/update")) return;
  if (SD.exists("/update/state.json") && SD.exists("/update/sd.zip")) {
    tft.fillScreen(TFT_BLACK);
    otaDrawProgress("Updating SD files", 0);
    // shortcut: if extraction fails, clean up and continue booting (don't retry); upgrade: retry up to N times
    Serial.printf("[OTA] zip extraction: %s\n", otaExtractZip() ? "ok" : "FAILED");
  }
  otaCleanUpdateDir();   // also deletes leftovers from interrupted downloads
}

// ===== Kernel (Core 0) =====
void setup() {
  esp_task_wdt_deinit();

  Serial.begin(115200);

  Serial.printf("\n\n====== RazorOS ======\n");

  Serial.printf("Starting Kernel at core %d\n", xPortGetCoreID());

  if (!psramFound()) {
    Serial.println("PSRAM NOT FOUND!");
    return;
  }

  PrintMemReport();

  // SCREEN START
  tft.init();
  tft.setRotation(1);
  tft.fillScreen(TFT_BLACK);
  tft.setColorDepth(16);
  tft.setBrightness(255);
  tft.setSwapBytes(true);
  Serial.printf("Screen Started\n");

  // SD BEGIN
  if (!SD.begin(SD_CS)) {
    tft.setTextColor(TFT_WHITE);
    tft.setTextSize(1.5);
    tft.setCursor(5, 5);
    tft.print("ERR 0x001 - Couldn't initialize SD card module.");
    while (1);
  }
  Serial.printf("Started SD module\n");

  otaBootApply();   // finishes a pending update (extracts the zip from the SD) before reading the configs

  // LOAD BIOS CONFIG
  File biosConfigFile = SD.open("/boot/boot.json");
  if (!biosConfigFile){
    tft.setTextColor(TFT_WHITE);
    tft.setTextSize(1.5);
    tft.setCursor(5, 5);
    tft.print("ERR 0x003 - Couldn't open bios settings boot.json.");
  }
  DeserializationError error = deserializeJson(BiosConfiguration, biosConfigFile);

  if (error) {
    Serial.print("Parse error: ");
    Serial.println(error.c_str());
    biosConfigFile.close();
    return;
  }

  biosConfigFile.close();
  Serial.printf("Loaded /boot/boot.json configs\n");

  // CREATING SCREEN FRAME
  frame.setPsram(true);
  frame.setColorDepth(16);
  if (!frame.createSprite(tft.width(), tft.height())) {
    tft.setTextColor(TFT_WHITE);
    tft.setTextSize(1.5);
    tft.setCursor(5, 5);
    tft.print("ERR 0x002 - Couldn't create drawing frame.");
    while (1);
  }
  Serial.printf("Screen Frame created\n");

  // Colors Test
  if (BiosConfiguration["TestScreenColorsWhenStartingUp"] == true){
    Serial.printf("Testing screen colors\n");
    tft.fillScreen(tft.color565(255, 0, 255));
    delay(1000);
    tft.fillScreen(tft.color565(0, 255, 0));
    delay(1000);
    tft.fillScreen(tft.color565(0, 0, 255));
    delay(1000);
    tft.fillScreen(TFT_BLACK);
  }

  // DRAW BOOT IMAGES
  boot_bg->load("/boot/img/boot_bg.png", 480, 320);
  boot_loadingicon->load("/boot/img/boot_loading.png", 72, 72);
  xTaskCreatePinnedToCore(
    taskDrawBootImages,
    "DrawBootImages",
    BOOT_TASK_STACK,
    NULL,
    2,
    &bootTaskHandle,
    1
  );

  // LOAD SYSTEM CONFIGS
  File generalConfigFile = SD.open("/usr/sys/general.json");
  if (!generalConfigFile) {
    tft.setTextColor(TFT_WHITE);
    tft.setTextSize(1.5);
    tft.setCursor(5, 5);
    tft.print("ERR 0x003 - Couldn't open system settings general.json.");
    while (1);
  }

  DeserializationError _error = deserializeJson(SystemConfiguration, generalConfigFile);

  if (_error) {
    Serial.print("Parse error: ");
    Serial.println(_error.c_str());
    generalConfigFile.close();
    return;
  }

  generalConfigFile.close();
  Serial.printf("Loaded /usr/sys/general.json configs\n");

  const char* ssid = SystemConfiguration["Wifi"]["ssid"];
  const char* password = SystemConfiguration["Wifi"]["password"];

  Serial.println("Synchronizing Time");
  gmtOffset_sec = int(SystemConfiguration["Time"]["timezone"]) * 3600;
  syncTime(ssid, password);
  //struct tm timeinfo;
  //getLocalTime(&timeinfo);
  //Serial.println(&timeinfo, "%d/%m/%Y %H:%M:%S");

  //vTaskDelete(bootTaskHandle);
  //bootTaskHandle = NULL;
  bootTaskExit = true;
  delay(2000);
  bootTaskExit = false;

  // Frees the boot screen sprites (~310 KB of PSRAM, never used again) and starts the presentation engine
  // (DMA buffers in internal RAM, 2nd frame buffer, blit task).
  boot_bg->freeAll();
  boot_loadingicon->freeAll();
  displayEngineBegin();

  // LOAD USER
  // LOAD BIOS CONFIG
  File userConfigFile = SD.open("/usr/sys/user.json");
  if (!userConfigFile){
    tft.setTextColor(TFT_WHITE);
    tft.setTextSize(1.5);
    tft.setCursor(5, 5);
    tft.print("ERR 0x003 - Couldn't open user settings user.json.");
  }
  DeserializationError _errorUser = deserializeJson(UserConfiguration, userConfigFile);

  if (_errorUser) {
    Serial.print("Parse error: ");
    Serial.println(_errorUser.c_str());
    userConfigFile.close();
    return;
  }

  userConfigFile.close();
  Serial.printf("Loaded /usr/sys/user.json user configs\n");

  // EXAMPLE
  //BiosConfiguration["TestScreenColorsWhenStartingUp"] = true;
  //UserConfiguration["username"] = "rsfiscina";
  //SystemConfiguration["Time"]["timezone"] = -4;
  //saveBiosPreferences();
  //saveUserPreferences();
  //saveSystemPreferences();

  // ONLY IF APP PRESENT:
  keyboardInit();
  Serial.printf("Keyboard Started\n");

  bleMouseBegin();
  Serial.printf("BLE Mouse Started\n");

  wifiManagerBegin();
  Serial.printf("Wifi Manager Started\n");

  kernelServicesBegin();
  Serial.printf("Kernel Services Started\n");
  gBootComplete = true;

  Serial.printf("Starting LUA VM\n");

  xTaskCreatePinnedToCore(
    taskLuaApp,
    "LUA_APP",
    LUA_TASK_STACK,
    NULL,
    2,
    NULL,
    1
  );

  delay(2000);
  PrintMemReport();
}

void loop() {
  // KERNEL
  // Everything runs in its own tasks: the Arduino loopTask (8 KB of internal RAM stack) is no longer needed.
  vTaskDelete(NULL);
}