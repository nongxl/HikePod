/**
 * @file main.cpp
 * @brief HikePod - Outdoor Navigation for M5Stack Cardputer
 * 
 * Note: The "GPS Info" display logic and satellite calculation routines 
 * are ported/derived from the "Cardputer-GPS-Info" project by alcor55.
 * Original project: https://github.com/alcor55/Cardputer-GPS-Info
 * 
 * @author HikePod Contributors
 * @license PolyForm Noncommercial License 1.0.0
 */

#include <M5Cardputer.h>
#include <TinyGPSPlus.h>
#include <SD.h>
#include <FS.h>
#include <vector>
#include <algorithm>
#include <M5GFX.h>
#include <WiFi.h>
#include "WiFiManager.h"
#include "USB.h"
#include "USBMSC.h"
#include "IME/IME.h"
#include "I18n.h"


// 创建独立的 SPI 对象
SPIClass sdSPI;

// 模块定义
#include "GNSSModule.h"
#include "KMLParser.h"
#include "RenderEngine.h"
#include "InteractionManager.h"
#include "TrackingManager.h"
#include "SatData.h"
#include "GPSModuleImages.h"

// 离屏渲染精灵对象
M5Canvas canvas(&M5Cardputer.Display);

// 安全推屏辅助函数：M5GFX 0.3.x 的 canvas.pushSprite() 默认强制启用 use_dma=true，
// 在 Arduino-ESP32 3.3.x (ESP-IDF 5.5.4) 下与 SD SPI 共用 GDMA 通道会导致推屏崩溃重启；
// 此处显式传递 use_dma=false 绕过 DMA 冲突，保持色深与调色板完全一致
inline void pushCanvasToDisplay() {
  void* buf = canvas.getBuffer();
  if (!buf) return;
  lgfx::pixelcopy_t p(buf, M5Cardputer.Display.getColorDepth(), canvas.getColorDepth(),
                      M5Cardputer.Display.hasPalette(), canvas.getPalette(), lgfx::pixelcopy_t::NON_TRANSP);
  M5Cardputer.Display.pushImage(0, 0, canvas.width(), canvas.height(), &p, false);
}

// 语言适配字体助手
inline void setUiFont() {
  if (I18n::getInstance().isChinese()) {
    canvas.setFont(&fonts::efontCN_12);
  } else {
    canvas.setFont(&fonts::Font0);
  }
}

// GPS 硬件模块类型
enum GPSModuleType {
  GPS_MOD_CAP_LORA1262 = 0, // Cap LoRa-1262 (RX:15, TX:13)
  GPS_MOD_UNIT_V11 = 1,     // Unit GPS v1.1 (RX:1, TX:2)
  GPS_MOD_CUSTOM = 2        // 自定义引脚
};
GPSModuleType currentGpsModule = GPS_MOD_CAP_LORA1262;
bool gpsModuleMenuOpen = false;
int gpsModuleMenuSelection = 0;
void drawGPSModuleSelectionMenu(bool should_I);

// 全局对象
GNSSModule gnssModule;
KMLParser* kmlParser = nullptr;
RenderEngine renderEngine;
InteractionManager interactionManager;
TrackingManager trackingManager;
WiFiManager wifiManager;

// 卫星数据存储
std::vector<SatData> satellites;

// GSV序列状态
struct GSVSequenceState {
    String system;
    int totalMsgs = 0;
    int lastMsgNum = 0;
    std::vector<int> currentVisible;
};

GSVSequenceState gsvStates[5];
int gsvCount = 0;

// 函数声明
void setSystemTimeFromGPS();
void drawSatelliteDataTab();
void drawSkyPlot();
void initGPSSerial(bool should_I);
void nmeaDispatcher(const String &nmeaLine);
void parseGSV(const String &line);
void parseGSA(const String &line);
GSVSequenceState* getGSVState(const String& system);
void storeSatellite(const SatData &sat);
void serialGPSRead();
void updateScreen(bool force = false);
void drawHeader();
void drawStatus();
void handleControls(bool keyboardChanged, bool keyboardPressed, Keyboard_Class::KeysState keys);
void handleKeys(bool keyboardChanged, bool keyboardPressed, Keyboard_Class::KeysState keys);
void handleGPSInfoKeys(bool keyboardChanged, bool keyboardPressed, Keyboard_Class::KeysState keys);
void showGPSNoFixAlert();
void showKMLFullAlert();
void showNotTrackingAlert();
void drawHikePodHelpMenu(bool should_I);
void drawSettingsMenu(bool should_I);
void drawConfig(bool should_I);
void drawHelp(bool should_I);
void drawInfo(bool should_I);
void drawHttpServerWindow(bool should_I);
void enterUsbMscMode();
void drawWaypointInputDialog(bool should_I);
void drawTextInputDialog(bool should_I);
void showStatusToast(const String& msg);
void showNotTrackingAlert();
bool initSDCard();
// void initHttpServer(); // 移除旧函数
// void stopHttpServer(); // 移除旧函数

// SD卡状态
bool sdInitialized = false;
bool hasRoute = false;

// 地图浏览与跟随状态
static bool hasUserPanned = false;  // 跟踪用户是否已手动平移操作过地图
static bool initialPositionSet = false;  // 跟踪是否已设置初始位置

// 当前位置
Location currentLocation;

// 轨迹数据
std::vector<Location> routePoints;

// 内存池信息（用于绘制完整路径）
const Location* pointPool = nullptr;
int totalPoints = 0;

// 电量历史数据，用于绘制电量消耗曲线
std::vector<int> batteryHistory;
const int MAX_BATTERY_HISTORY = 360; // 最多存储360个数据点（6小时，每分钟一次）
unsigned long lastBatteryRecordTime = 0;
const unsigned long BATTERY_RECORD_INTERVAL = 60000; // 每分钟记录一次电量

// 全局统一电量缓存与获取函数（单例数据源，2秒硬件检测缓存）
int getSystemBatteryLevel() {
  static int cachedBattery = -1;
  static unsigned long lastBatteryCheckTime = 0;
  unsigned long now = millis();
  
  if (cachedBattery < 0 || now - lastBatteryCheckTime > 2000) {
    cachedBattery = M5Cardputer.Power.getBatteryLevel();
    cachedBattery = constrain(cachedBattery, 0, 100);
    lastBatteryCheckTime = now;
    
    // 实时同步刷新历史数组最新点
    if (!batteryHistory.empty()) {
      batteryHistory.back() = cachedBattery;
    }
  }
  return cachedBattery;
}

// 屏幕尺寸
const int SCREEN_WIDTH = 240;
const int SCREEN_HEIGHT = 135;

// 亮度控制
int screenBrightness = 64; // 默认降低亮度到64（0-255）
const int BRIGHTNESS_MIN = 10; // 最小亮度
const int BRIGHTNESS_MAX = 255; // 最大亮度
const int BRIGHTNESS_STEP = 16; // 亮度调节步长

// 息屏控制
unsigned long lastActivityTime = 0; // 上次活动时间
unsigned long SCREEN_TIMEOUT = 30000; // 30秒无操作息屏，可在设置中调整
bool isScreenOff = false; // 屏幕是否关闭
unsigned long screenOffTime = 0; // 屏幕关闭的时间
const unsigned long GNSS_STANDBY_DELAY = 10000; // 息屏10秒后让GNSS进入待机模式
bool lastGNSSStandbyState = false; // 跟踪上次的GNSS待机状态（用于日志输出）

// 系统时间控制
bool systemTimeSetFromGPS = false; // 系统时间是否已从GPS设置

// 定位频率控制
unsigned long lastGPSUpdateTime = 0; // 上次GPS更新时间
unsigned long GPS_UPDATE_INTERVAL_NORMAL = 2000; // 正常模式下的GPS更新间隔（2秒）
unsigned long GPS_UPDATE_INTERVAL_SCREEN_OFF = 10000; // 息屏模式下的GPS更新间隔（10秒）
const unsigned long GPS_UPDATE_INTERVAL_SEARCH = 500; // 搜星模式下的GPS更新间隔（500毫秒，更高刷新率）
bool isGNSSSearching = true; // GNSS是否正在搜索定位

// 省电菜单控制
int powerMenuSelection = 0; // 当前选中的省电选项
const int POWER_MENU_OPTIONS = 3; // 省电选项数量

// 新设置菜单控制
bool settingsMenuOpen = false; // 设置菜单是否打开
bool gpsNoFixAlertVisible = false; // GPS未定位提示信息框是否可见
bool kmlFullAlertVisible = false; // KML点数达到上限提示信息框是否可见
bool notTrackingAlertVisible = false; // 未在记录中提示信息框是否可见
bool helpMenuVisible = false; // 帮助菜单是否可见
int settingsMenuSelection = 0; // 当前选中的设置选项
int settingsMenuScrollOffset = 0; // 设置菜单滚动视口起始项索引
const int SETTINGS_VISIBLE_ITEMS = 4; // 设置菜单可视项数量
const int SETTINGS_MENU_OPTIONS = 8; // 设置选项数量（文件 + 亮度 + 超时 + 2个频率 + POI开关 + GPS模块 + 语言）
String currentKmlFile = ""; // 当前加载的 KML 文件名
int showPOIsMode = 2;      // 关键点显示模式 (0:OFF, 1:ON, 2:AUTO)
void saveGPSModuleConfig(GPSModuleType mod, int rx, int tx, int baud = 115200);
void saveCommonSettings();
void saveVerticalExaggeration(float v);

// 动态合并 KML 文件中的预置 POI 与 Tracking 过程中实时记录的 Waypoint POI
static std::vector<POI> activePOIList;
static int lastKmlPoiCount = -1;
static size_t lastTrackingWpCount = 0;
static const POI* lastKmlPoiPtr = nullptr;

const POI* getActivePOIPool(int& outCount) {
  const POI* kmlPois = kmlParser ? kmlParser->getPOIPool() : nullptr;
  int kmlCount = kmlParser ? kmlParser->getPOICount() : 0;
  const std::vector<TrackWaypoint>& waypoints = trackingManager.getWaypoints();

  if (waypoints.empty()) {
    outCount = kmlCount;
    return kmlPois;
  }

  if (kmlCount != lastKmlPoiCount || waypoints.size() != lastTrackingWpCount || kmlPois != lastKmlPoiPtr) {
    activePOIList.clear();
    activePOIList.reserve(kmlCount + waypoints.size());
    if (kmlPois && kmlCount > 0) {
      activePOIList.insert(activePOIList.end(), kmlPois, kmlPois + kmlCount);
    }
    for (const auto& wp : waypoints) {
      POI p;
      p.name = wp.name;
      p.loc = wp.loc;
      activePOIList.push_back(p);
    }
    lastKmlPoiCount = kmlCount;
    lastTrackingWpCount = waypoints.size();
    lastKmlPoiPtr = kmlPois;
  }

  outCount = (int)activePOIList.size();
  return activePOIList.data();
}

void renderMap() {
  int poiCount = 0;
  const POI* poiPool = getActivePOIPool(poiCount);
  renderEngine.setSatellites(&satellites);
  renderEngine.render(routePoints, currentLocation, trackingManager.getTrackPoints(),
                      sdInitialized, hasRoute, pointPool, totalPoints,
                      poiPool, poiCount, showPOIsMode);
}

// WiFi KML 管理窗口显示标志
bool httpServerMenuOpen = false;
// WebServer server(80); // 已移除
// String httpStatusMsg = ""; // 已移除

// USB MSC 文件传输模式标志与对象（Arduino-ESP32 3.x 下禁止全局静态构造 USBMSC，避免开机注册未初始化的 MSC 接口导致串口枚举异常）
bool usbMscModeOpen = false;
USBMSC* msc = nullptr;
static uint32_t usbReadCount = 0;
static uint32_t usbWriteCount = 0;
static uint64_t mscCardSizeMB = 0;

// 通用文本输入法弹窗状态
enum InputDialogType {
  INPUT_NONE = 0,
  INPUT_WAYPOINT_POI,        // 按 i 插入途经点
  INPUT_TRACKING_FILENAME,   // 按 t 开始记录自定义轨迹名
  INPUT_RENAME_KML           // 列表按 r 重命名 KML
};
InputDialogType currentInputType = INPUT_NONE;
bool inputDialogOpen = false;
#define waypointInputOpen inputDialogOpen
String inputDialogText = "";
#define waypointInputText inputDialogText
String inputDialogTitle = "";
String inputDialogOriginalFile = ""; // 重命名时的原文件名
unsigned long statusToastTime = 0;
String statusToastText = "";

void openTextInputDialog(InputDialogType type, const String& title, const String& defaultText = "", const String& origFile = "");
void showStatusToast(const String& msg) {
  statusToastText = msg;
  statusToastTime = millis();
}

// 模式定义
enum AppMode {
  MODE_HIKEPOD,    // 徒步路线模式
  MODE_GPS_INFO    // GPS信息模式
};

// 当前模式
AppMode currentMode = MODE_HIKEPOD;

// 当前视图模式
ViewMode currentViewMode = MODE_2D;

// 模式切换标志
bool modeChanged = false;
bool viewModeChanged = false;

// BMI270姿态传感器相关
bool imuInitialized = false;
double currentPitch = 0.0;
double currentRoll = 0.0;
double lastPitch = 0.0;
double lastRoll = 0.0;
const double IMU_FILTER_ALPHA = 0.1; // 低通滤波器系数

// BMI270相关函数
void initBMI270() {
  // 使用M5Unified内置的IMU支持
  imuInitialized = M5.Imu.begin();
  
  if (imuInitialized) {
    Serial.println("BMI270 IMU initialized successfully");
  } else {
    Serial.println("BMI270 IMU initialization failed");
  }
}

void readBMI270Data() {
  if (!imuInitialized) return;
  
  // 使用M5Unified内置的IMU更新
  auto imu_update = M5.Imu.update();
  if (imu_update) {
    // 获取IMU数据
    auto imu_data = M5.Imu.getImuData();
    
    // 使用加速度数据计算pitch和roll
    // M5Cardputer坐标系：
    // X轴：屏幕水平向右
    // Y轴：屏幕垂直向上  
    // Z轴：屏幕向外（面向用户）
    // 
    // Pitch: 绕X轴旋转（前后倾斜）- Y和Z加速度变化
    // Roll: 绕Y轴旋转（左右倾斜）- X和Z加速度变化
    currentPitch = atan2(imu_data.accel.y, imu_data.accel.z);
    currentRoll = atan2(-imu_data.accel.x, sqrt(imu_data.accel.y * imu_data.accel.y + imu_data.accel.z * imu_data.accel.z));
  }
}

void updateOrientation() {
  if (!imuInitialized) return;
  // 功耗优化：息屏期间或处于 2D 视图时无需相机倾角，跳过 I2C 读取与姿态解算
  if (isScreenOff || currentViewMode != MODE_3D) return;
  
  readBMI270Data();
  
  double filteredPitch = lastPitch * (1.0 - IMU_FILTER_ALPHA * 2) + currentPitch * IMU_FILTER_ALPHA * 2;
  double filteredRoll = lastRoll * (1.0 - IMU_FILTER_ALPHA * 2) + currentRoll * IMU_FILTER_ALPHA * 2;
  
  double maxChange = 0.15;
  if (fabs(filteredPitch - lastPitch) > maxChange) {
    filteredPitch = lastPitch + (filteredPitch > lastPitch ? maxChange : -maxChange);
  }
  if (fabs(filteredRoll - lastRoll) > maxChange) {
    filteredRoll = lastRoll + (filteredRoll > lastRoll ? maxChange : -maxChange);
  }
  
  lastPitch = filteredPitch;
  lastRoll = filteredRoll;
  
  if (currentViewMode == MODE_3D) {
    auto imu_data = M5.Imu.getImuData();
    double accelX = imu_data.accel.x / 9.8;
    double accelY = imu_data.accel.y / 9.8;
    renderEngine.updateCameraOrientation(filteredPitch, filteredRoll, accelX, accelY);
  } else {
    renderEngine.setOrientation(filteredPitch, filteredRoll);
  }
}

// 文件选择菜单相关变量
bool fileSelectionMenuOpen = false;
int selectedFileIndex = 0;
std::vector<String> kmlFileList;
bool menuJustOpened = false; // 用于跟踪文件选择菜单是否刚刚打开
unsigned long lastFileMenuActionTime = 0; // 文件选择菜单操作时间戳，防止 Enter 穿透

// Cardputer_GPS_Info 相关变量

// 串口和菜单状态
bool gpsSerial = false;
bool debugSerial = false;
bool nmeaSerial = false;
bool satListSerial = false;
bool hidePlotId = true;
bool hidePlotSystem = true;
bool openMenu = false;
bool helpMenu = false;
bool infoMenu = false;
bool configsMenu = false;
int configsMenuSel = 0;
String configsTmp[3] = {"", "", ""};  // 0 Rx, 1 Tx, 2 Baud.

// GPS引脚和波特率 (v1.1 将在 setup 中动态分配以避免键盘冲突)
int gpsRxPin = -1; 
int gpsTxPin = -1; 
// 将GPS波特率从9600修改为115200，以匹配模块默认波特率
int gpsBaud = 115200;

// GPS状态
enum GPSState { GPS_OFF, GPS_ON, GPS_ERR };
GPSState gpsSerialState = GPS_OFF;
const unsigned long GPS_TIMEOUT = 120000; // 增加到120秒，适应GPS模块长时间运行需求
unsigned long lastValidGpsMillis = 0;

int detectedAltModule = -1; // 嗅探到的备选GPS模块类型(-1: 未检测到)
bool gpsDetectedDialogOpen = false;
bool gpsDetectedDialogDismissed = false;
void probeAlternateGpsModule();
void drawGPSModuleDetectedDialog(bool should_I);


// 新增函数：列出HikePod文件夹中的.kml文件
std::vector<String> listKMLFiles() {
  std::vector<String> kmlFiles;
  
  if (sdInitialized) {
    if (SD.exists("/HikePod")) {
      File hikePodDir = SD.open("/HikePod");
      if (hikePodDir) {
        while (true) {
          File entry = hikePodDir.openNextFile();
          if (!entry) {
            break;
          }
          if (!entry.isDirectory()) {
            String fileName = entry.name();
            if (fileName.endsWith(".kml")) {
              kmlFiles.push_back(fileName);
              Serial.println("Found KML file: " + fileName);
            }
          }
          entry.close();
        }
        hikePodDir.close();
      } else {
        Serial.println("Failed to open HikePod directory");
      }
    } else {
      Serial.println("HikePod directory does not exist");
    }
  } else {
    Serial.println("SD card not initialized");
  }
  
  return kmlFiles;
}

// 新增函数：显示文件选择菜单
void drawFileSelectionMenu() {
  // 设置菜单状态为打开
  openMenu = true;
  // 白色背景
  canvas.fillScreen(TFT_WHITE);
  
  // 绘制菜单标题
  canvas.setTextColor(TFT_BLUE, TFT_WHITE);
  canvas.setFont(&fonts::efontCN_12);
  canvas.setTextDatum(TL_DATUM);
  canvas.setCursor(10, 10);
  canvas.println(I18n::t(T_FILE_SELECT_TITLE));
  
  // 绘制分隔线
  canvas.drawLine(10, 25, SCREEN_WIDTH - 10, 25, TFT_BLACK);
  
  // 绘制文件列表
  int yPos = 32;
  int rowHeight = 20; // 增加行高以适应中文字体并留出间距
  int maxVisibleFiles = 5; // 配合行高减少显示行数，防止超出屏幕
  int startIndex = 0;
  
  int totalItems = (int)kmlFileList.size();
  if (totalItems <= maxVisibleFiles) {
    startIndex = 0;
  } else {
    int cursorOffset = maxVisibleFiles / 2;
    if (selectedFileIndex < cursorOffset) {
      startIndex = 0;
    } else if (selectedFileIndex >= totalItems - cursorOffset) {
      startIndex = totalItems - maxVisibleFiles;
    } else {
      startIndex = selectedFileIndex - cursorOffset;
    }
  }
  
  for (size_t i = startIndex; i < kmlFileList.size() && i < startIndex + maxVisibleFiles; i++) {
    if (i == selectedFileIndex) {
      // 绘制选中项 - 使用蓝色高亮，高度增加到 20 以覆盖整行
      canvas.fillRect(5, yPos - 4, SCREEN_WIDTH - 25, rowHeight, TFT_BLUE);
      canvas.setTextColor(TFT_WHITE, TFT_BLUE);
    } else {
      canvas.setTextColor(TFT_BLACK, TFT_WHITE);
    }
    
    canvas.setCursor(10, yPos);
    canvas.println(kmlFileList[i]);
    yPos += rowHeight; 
  }
  
  // 绘制滚动条
  if (kmlFileList.size() > maxVisibleFiles) {
    int scrollbarX = SCREEN_WIDTH - 8;
    int scrollbarY = 32;
    int scrollbarHeight = maxVisibleFiles * rowHeight;
    int scrollbarWidth = 4;
    
    // 绘制滚动条背景
    canvas.fillRect(scrollbarX, scrollbarY, scrollbarWidth, scrollbarHeight, 0xC618);
    
    // 计算滚动条滑块
    float total = kmlFileList.size();
    float visible = maxVisibleFiles;
    float scrollRatio = (float)startIndex / (total - visible);
    float thumbHeight = (visible / total) * scrollbarHeight;
    float thumbY = scrollbarY + scrollRatio * (scrollbarHeight - thumbHeight);
    
    canvas.fillRect(scrollbarX, thumbY, scrollbarWidth, thumbHeight, 0x7BEF);
  }
  
  // 底部操作提示
  setUiFont();
  canvas.setTextColor(TFT_DARKGRAY, TFT_WHITE);
  canvas.setCursor(10, SCREEN_HEIGHT - (I18n::getInstance().isChinese() ? 13 : 11));
  canvas.print(I18n::t(T_FILE_SELECT_HINT));

  pushCanvasToDisplay();
}

// KML 加载动态进度与数据渲染回调
void onKMLProgressUpdate(int percent, int pointsLoaded, size_t bytesRead, size_t totalBytes, void* userData) {
  const char* fName = userData ? (const char*)userData : "KML";
  
  // 保持 HikePod 标志性的纯白底色、1px 黑色单线边框窗口
  int winX = 15, winY = 12;
  int winW = SCREEN_WIDTH - 30; // 210 像素
  int winH = SCREEN_HEIGHT - 24; // 111 像素
  
  canvas.fillRect(winX, winY, winW, winH, TFT_WHITE);
  canvas.drawRect(winX, winY, winW, winH, TFT_BLACK);
  
  // 动态旋转指示微动画 (| / - \)
  static const char spinnerChars[] = "|/-\\";
  static int spinnerIdx = 0;
  spinnerIdx = (spinnerIdx + 1) % 4;
  
  // 标题
  canvas.setFont(&fonts::efontCN_12);
  canvas.setTextColor(TFT_BLACK, TFT_WHITE);
  canvas.setCursor(winX + 10, winY + 8);
  canvas.printf("正在加载路线... %c", spinnerChars[spinnerIdx]);
  
  // 文件名（支持中文字体 efontCN_12 并按窗口宽度安全截断）
  canvas.setFont(&fonts::efontCN_12);
  canvas.setTextColor(0x52AA, TFT_WHITE); // 灰蓝色
  canvas.setCursor(winX + 10, winY + 25);
  
  String dispFileName = String(fName);
  int maxTextW = winW - 20; // 窗口左右各留 10px 边距
  if (canvas.textWidth(dispFileName) > maxTextW) {
    while (dispFileName.length() > 0 && canvas.textWidth(dispFileName + "...") > maxTextW) {
      // 逐字节安全回退，遇到 UTF-8 多字节字符的连续字节 (0x80~0xBF) 时持续向前回退
      do {
        dispFileName.remove(dispFileName.length() - 1);
      } while (dispFileName.length() > 0 && ((uint8_t)dispFileName[dispFileName.length() - 1] & 0xC0) == 0x80);
    }
    dispFileName += "...";
  }
  canvas.print(dispFileName);
  
  // 动态进度条
  int barX = winX + 10;
  int barY = winY + 44;
  int barW = winW - 20; // 190 像素
  int barH = 10;
  canvas.drawRect(barX, barY, barW, barH, TFT_BLACK);
  canvas.fillRect(barX + 1, barY + 1, barW - 2, barH - 2, 0xF7BE); // 浅灰背景
  
  int fillW = ((barW - 2) * percent) / 100;
  if (fillW > 0) {
    canvas.fillRect(barX + 1, barY + 1, fillW, barH - 2, TFT_BLACK); // 黑色填充进度条
  }
  
  // 动态数据指标
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(TFT_BLACK, TFT_WHITE);
  
  // 行1: 进度百分比与提取到的点数
  canvas.setCursor(barX, winY + 60);
  canvas.printf("Progress: %d%%", percent);
  canvas.setCursor(barX + 95, winY + 60);
  canvas.printf("Points: %d", pointsLoaded);
  
  // 行2: 已读文件字节大小
  canvas.setCursor(barX, winY + 74);
  if (totalBytes > 0) {
    canvas.printf("Read: %dKB / %dKB", (int)(bytesRead / 1024), (int)(totalBytes / 1024));
  } else {
    canvas.printf("Read: %dKB", (int)(bytesRead / 1024));
  }
  
  // 行3: 独立显示剩余堆内存状态
  canvas.setCursor(barX, winY + 88);
  canvas.printf("Mem: %dKB", (int)(esp_get_free_heap_size() / 1024));
  
  // 立即推送到屏幕
  pushCanvasToDisplay();
}

// 新增函数：加载选中的KML文件
void loadSelectedKMLFile(const String& fileName) {
  String filePath = "/HikePod/" + fileName;
  Serial.println("Loading KML file: " + filePath);
  
  // 在加载新 KML 前，强制清理 3D 渲染占用的内存并回到 2D 模式，确保内存池分配有足够空间
  renderEngine.releaseWorldPoints();
  if (currentViewMode == MODE_3D) {
    currentViewMode = MODE_2D;
    setCpuFrequencyMhz(160);
    renderEngine.setViewMode(MODE_2D);
    renderEngine.render(routePoints, currentLocation, trackingManager.getTrackPoints(), sdInitialized, hasRoute, nullptr, 0, nullptr, 0, showPOIsMode);
    pushCanvasToDisplay();
  }
  
  // 保存当前加载的文件名
  currentKmlFile = fileName;
  
  // 绘制初始加载进度窗口（杜绝黑屏死机感）
  onKMLProgressUpdate(0, 0, 0, 0, (void*)fileName.c_str());
  
  // 动态分配内存以节省启动时的栈空间
  if (kmlParser) {
    delete kmlParser;
    kmlParser = nullptr;
    pointPool = nullptr;
  }
  Serial.printf("[KML] Before alloc: Free Heap=%d, Max Alloc Block=%d\n", (int)ESP.getFreeHeap(), (int)ESP.getMaxAllocHeap());
  kmlParser = new (std::nothrow) KMLParser();
  
  if (!kmlParser || kmlParser->getPointPool() == nullptr) {
    Serial.println("Failed to allocate memory for KML parser");
    canvas.fillScreen(TFT_BLACK);
    canvas.setTextColor(TFT_RED, TFT_BLACK);
    canvas.drawCenterString("Memory Error!", SCREEN_WIDTH/2, SCREEN_HEIGHT/2);
    pushCanvasToDisplay();
    delay(2000);
    hasRoute = false;
    return;
  }
  
  if (kmlParser->parseFile(filePath.c_str(), onKMLProgressUpdate, (void*)fileName.c_str())) {
    int pointCount = kmlParser->getPointCount();
    if (pointCount > 0) {
      hasRoute = true;
      Serial.println("KML file loaded successfully with " + String(pointCount) + " points");
      
      // 检查是否达到点数上限
      if (kmlParser->isMemoryFull()) {
        Serial.println("KML file hit memory limit, showing alert");
        showKMLFullAlert();
      }
      
      // 获取起点坐标并传递给RenderEngine
      Location startPoint = kmlParser->getStartPoint();
      renderEngine.setStartPoint(startPoint);
      Serial.printf("KML start point: Lat=%.6f, Lng=%.6f\n", startPoint.latitude, startPoint.longitude);
      
      // 更新内存池信息
      pointPool = kmlParser->getPointPool();
      totalPoints = pointCount;
      
      // 通知RenderEngine重新构建3D世界坐标
      renderEngine.invalidateWorldPoints();
      
      // 计算边界框
      if (totalPoints > 0) {
        renderEngine.calculateBoundingBoxFromPool(pointPool, totalPoints);
        renderEngine.autoFitToRoute();
        
        // 重置用户手动平移和初始定位状态，确保新路线自动居中且视野自适应
        hasUserPanned = false;
        initialPositionSet = false;
        
        // 同步缩放级别和平移到交互管理器，确保后续按键逻辑同步
        interactionManager.setZoomLevel(renderEngine.getZoomLevel());
        int px, py;
        renderEngine.getPanOffset(px, py);
        interactionManager.setPanOffset(px, py);
        
        Serial.println("Bounding box calculation and auto-fit completed, InteractionManager synced");
      }
      
      // 只获取少量点用于显示，避免栈溢出
      routePoints.clear();
      int pointsToAdd = min(pointCount, 100); // 只添加100个点
      for (int i = 0; i < pointsToAdd; i++) {
        routePoints.push_back(pointPool[i]);
      }
      Serial.println("Added " + String(routePoints.size()) + " points to routePoints for display");
    } else {
      Serial.println("KML file parsed but no route points found");
      hasRoute = false;
    }
  } else {
    Serial.println("Failed to parse KML file");
    hasRoute = false;
  }
  
  // 关闭文件选择菜单
  fileSelectionMenuOpen = false;
  
  // 重新渲染界面
  renderMap();
  pushCanvasToDisplay();
}

// 从GPS获取时间并设置系统时间
void setSystemTimeFromGPS() {
  if (systemTimeSetFromGPS) {
    return; // 已经设置过，不需要重复设置
  }
  
  // 检查GPS日期和时间是否有效
  if (gnssModule.isDateValid() && gnssModule.isTimeValid()) {
    if (currentLocation.isValid) {
      gnssModule.calculateTimezoneFromLocation();
    }
    
    struct tm timeinfo;
    timeinfo.tm_year = gnssModule.getLocalYear() - 1900;
    timeinfo.tm_mon = gnssModule.getLocalMonth() - 1;
    timeinfo.tm_mday = gnssModule.getLocalDay();
    timeinfo.tm_hour = gnssModule.getLocalHour();
    timeinfo.tm_min = gnssModule.getLocalMinute();
    timeinfo.tm_sec = gnssModule.getLocalSecond();
    timeinfo.tm_isdst = 0;
    
    time_t t = mktime(&timeinfo);
    struct timeval tv = { .tv_sec = t, .tv_usec = 0 };
    settimeofday(&tv, nullptr);
    
    systemTimeSetFromGPS = true;
    Serial.printf("[Time] System time set from GPS (UTC%+d): %04d-%02d-%02d %02d:%02d:%02d\n",
                 gnssModule.getTimezoneOffset(),
                 gnssModule.getLocalYear(), gnssModule.getLocalMonth(), gnssModule.getLocalDay(),
                 gnssModule.getLocalHour(), gnssModule.getLocalMinute(), gnssModule.getLocalSecond());
  }
}

void initHttpServer() {
  wifiManager.begin([]() {
    // 释放路径点内存以确保 WiFi 启动空间
    if (kmlParser) {
      delete kmlParser;
      kmlParser = nullptr;
      pointPool = nullptr;
      totalPoints = 0;
      renderEngine.releaseWorldPoints();
      Serial.println("Memory released for WiFi startup");
    }
  });
}

void stopHttpServer() {
  wifiManager.stop();
  httpServerMenuOpen = false;
  
  // 增加延迟和 yield 确保 WiFi 栈有足够时间清理堆内存和控制块
  Serial.println("WiFi stopped, waiting for resource cleanup...");
  for (int i = 0; i < 6; i++) {
    delay(200);
    yield();
  }
  
  // WiFi 关闭后，如果之前有加载 KML，则自动重载
  if (currentKmlFile != "" && !kmlParser) {
    Serial.println("Reloading KML after WiFi: " + currentKmlFile);
    loadSelectedKMLFile(currentKmlFile);
  } else if (currentKmlFile != "") {
    Serial.println("KML already loaded, skipping reload.");
  }
}

bool initSDCard() {
  #define SD_SCK 40
  #define SD_MISO 39
  #define SD_MOSI 14
  #define SD_CS 12
  
  Serial.println("Initializing SPI for SD card...");
  sdSPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);

  // 优先尝试 20MHz 高速 SPI，失败则阶梯降级到 10MHz、4MHz (参考 cardputer_Camera 提速策略)
  bool sdMounted = false;
  if (SD.begin(SD_CS, sdSPI, 20000000)) {
    sdMounted = true;
    Serial.println("SD card mounted at 20MHz SPI");
  } else if (SD.begin(SD_CS, sdSPI, 10000000)) {
    sdMounted = true;
    Serial.println("SD card mounted at 10MHz SPI");
  } else if (SD.begin(SD_CS, sdSPI, 4000000)) {
    sdMounted = true;
    Serial.println("SD card mounted at 4MHz SPI");
  }

  if (sdMounted) {
    if (SD.cardType() != CARD_NONE) {
      sdInitialized = true;
      Serial.println("SD card initialized successfully with independent SPI");
      return true;
    }
  }
  
  // 备用 SPI 初始化
  Serial.println("Attempting fallback to default SPI...");
  SPI.begin(SD_SCK, SD_MISO, SD_MOSI);
  if (SD.begin(SD_CS, SPI, 20000000) || SD.begin(SD_CS, SPI, 10000000) || SD.begin(SD_CS)) {
    if (SD.cardType() != CARD_NONE) {
      sdInitialized = true;
      Serial.println("SD card initialized successfully with default SPI fallback");
      return true;
    }
  }
  
  sdInitialized = false;
  Serial.println("SD card initialization failed");
  return false;
}

static int32_t onUsbMscRead(uint32_t lba, uint32_t offset, void* buffer, uint32_t bufsize) {
  if (!sdInitialized) return -1;
  uint32_t sector_count = bufsize / 512;
  for (uint32_t i = 0; i < sector_count; i++) {
    if (!SD.readRAW((uint8_t*)buffer + i * 512, lba + i)) {
      return -1;
    }
  }
  return bufsize;
}

static int32_t onUsbMscWrite(uint32_t lba, uint32_t offset, uint8_t* buffer, uint32_t bufsize) {
  if (!sdInitialized) return -1;
  uint32_t sector_count = bufsize / 512;
  for (uint32_t i = 0; i < sector_count; i++) {
    if (!SD.writeRAW(buffer + i * 512, lba + i)) {
      return -1;
    }
  }
  return bufsize;
}

void enterUsbMscMode() {
  if (!sdInitialized) {
    showStatusToast(I18n::t(T_TOAST_SD_NOT_READY));
    return;
  }

  usbMscModeOpen = true;

  // 1. 如果当前正在记录轨迹，先安全停止并保存
  if (trackingManager.isTracking()) {
    trackingManager.stopTracking();
    renderEngine.setTrackingState(false);
  }

  // 2. 释放可能占用的路径点内存以释放系统资源
  if (kmlParser) {
    delete kmlParser;
    kmlParser = nullptr;
    pointPool = nullptr;
    totalPoints = 0;
    renderEngine.releaseWorldPoints();
  }

  // 3. 绘制 USB 传输界面 (统一 1 像素黑色单线边框，左对齐标题)
  canvas.fillRect(10, 10, SCREEN_WIDTH - 20, SCREEN_HEIGHT - 20, TFT_WHITE);
  canvas.drawRect(10, 10, SCREEN_WIDTH - 20, SCREEN_HEIGHT - 20, TFT_BLACK);

  setUiFont();
  canvas.setTextColor(TFT_BLUE, TFT_WHITE);
  canvas.setTextSize(1);
  canvas.setCursor(20, 18);
  canvas.print(I18n::t(T_USB_TITLE));

  uint64_t cardSizeMB = SD.cardSize() / (1024 * 1024);
  canvas.setTextColor(TFT_BLACK, TFT_WHITE);
  canvas.setCursor(20, 36);
  canvas.printf("%s%llu MB", I18n::t(T_USB_SD_CARD), cardSizeMB);

  canvas.setCursor(20, 52);
  canvas.setTextColor(TFT_DARKGREEN, TFT_WHITE);
  canvas.print(I18n::t(T_USB_STATUS_MOUNTED));

  canvas.setTextColor(TFT_BLACK, TFT_WHITE);
  canvas.setCursor(20, 70);
  canvas.print(I18n::t(T_USB_HINT_1));
  canvas.setCursor(20, 86);
  canvas.setTextColor(TFT_RED, TFT_WHITE);
  canvas.print(I18n::t(T_USB_HINT_2));

  canvas.setCursor(20, 106);
  canvas.setTextColor(TFT_DARKGRAY, TFT_WHITE);
  canvas.print(I18n::t(T_USB_EXIT_HINT));

  pushCanvasToDisplay();

  // 4. 等待 'u' 键释放，防止重复判定
  while (M5Cardputer.Keyboard.isKeyPressed('u')) {
    M5Cardputer.update();
    delay(10);
  }

  // 5. 启动 USB MSC (按需构造，避免开机静态注册未初始化的 MSC 接口破坏串口枚举)
  if (!msc) {
    msc = new USBMSC();
  }
  msc->onRead(onUsbMscRead);
  msc->onWrite(onUsbMscWrite);
  msc->mediaPresent(true);

  uint64_t csize = SD.cardSize();
  uint32_t sectors = (csize > 0) ? (csize / 512) : 1;
  msc->begin(sectors, 512);
  USB.begin();
  Serial.printf("[USB] Mass Storage started: %u sectors\n", sectors);

  // 6. 专有阻塞等待循环，专供 PC 端访问 SD 卡，避免任何后台任务与息屏休眠
  bool exitUsb = false;
  while (!exitUsb) {
    M5Cardputer.update();
    if (M5Cardputer.Keyboard.isKeyPressed('u') || M5Cardputer.Keyboard.isKeyPressed('`')) {
      exitUsb = true;
    }
    delay(50);
  }

  // 等待按键释放防抖
  while (M5Cardputer.Keyboard.isKeyPressed('u') || M5Cardputer.Keyboard.isKeyPressed('`')) {
    M5Cardputer.update();
    delay(10);
  }

  // 7. 停止 USB MSC 并重新挂载 SD 卡
  if (msc) {
    msc->mediaPresent(false);
    msc->end();
  }

  SD.end();
  delay(200);
  initSDCard();

  if (currentKmlFile != "" && sdInitialized) {
    loadSelectedKMLFile(currentKmlFile);
  }

  usbMscModeOpen = false;
  lastActivityTime = millis(); // 刷新活动时间，防止退出后立即息屏
  Serial.println("[USB] Mass Storage stopped. SD card remounted.");

  // 重新渲染主界面
  renderMap();
  pushCanvasToDisplay();
}


void setup() {
  // 首先初始化串口通信用于调试
  Serial.begin(115200);
  Serial.println("Starting HikePod setup...");

  // 初始化 i18n 国际化模块 (从 NVS 读取语言设置，默认英文)
  I18n::getInstance().begin();
  Serial.printf("Language initialized: %s\n", I18n::getInstance().isChinese() ? "Chinese" : "English");
  
  // 初始化M5Cardputer（功耗优化：显式禁用未使用的扬声器功放与麦克风，降低静态漏电）
  Serial.println("Initializing M5Cardputer...");
  auto cfg = M5.config();
  cfg.internal_spk = false;
  cfg.internal_mic = false;
  M5Cardputer.begin(cfg, true);  // 启用键盘 - Cardputer ADV正确方式

  // 功耗优化：开机彻底关闭 WiFi 射频调制解调器
  WiFi.mode(WIFI_OFF);

  // 从 NVS 加载用户保存的设置与硬件模块配置
  Preferences prefs;
  if (prefs.begin("hikepod", true)) {
    // 1. GPS 硬件模块
    uint8_t savedMod = prefs.getUChar("gps_mod", 0xFF);
    if (savedMod != 0xFF && savedMod <= 2) {
      currentGpsModule = (GPSModuleType)savedMod;
      gpsRxPin = prefs.getInt("gps_rx", -1);
      gpsTxPin = prefs.getInt("gps_tx", -1);
      gpsBaud = prefs.getInt("gps_baud", 115200);
      if (gpsBaud <= 0) gpsBaud = 115200;
      // 纠正历史版本中 Unit GPS 误将 TX 设为 0 (BOOT 引脚) 的错误
      if (currentGpsModule == GPS_MOD_UNIT_V11 && gpsTxPin == 0) {
        gpsTxPin = 2;
      }
      Serial.printf("[NVS] Loaded GPS module: %d, RX: %d, TX: %d, Baud: %d\n", currentGpsModule, gpsRxPin, gpsTxPin, gpsBaud);
    }
    // 2. 屏幕亮度
    if (prefs.isKey("brightness")) {
      screenBrightness = prefs.getUChar("brightness", 64);
      screenBrightness = constrain(screenBrightness, BRIGHTNESS_MIN, BRIGHTNESS_MAX);
      Serial.printf("[NVS] Loaded screenBrightness: %d\n", screenBrightness);
    }
    // 3. 屏幕超时时间
    if (prefs.isKey("scr_timeout")) {
      SCREEN_TIMEOUT = prefs.getULong("scr_timeout", 30000);
      SCREEN_TIMEOUT = min(SCREEN_TIMEOUT, 600000UL);
      Serial.printf("[NVS] Loaded SCREEN_TIMEOUT: %lu\n", SCREEN_TIMEOUT);
    }
    // 4. 正常 GPS 更新频率
    if (prefs.isKey("gps_int_norm")) {
      GPS_UPDATE_INTERVAL_NORMAL = prefs.getULong("gps_int_norm", 2000);
      GPS_UPDATE_INTERVAL_NORMAL = constrain(GPS_UPDATE_INTERVAL_NORMAL, 500UL, 10000UL);
      Serial.printf("[NVS] Loaded GPS_UPDATE_INTERVAL_NORMAL: %lu\n", GPS_UPDATE_INTERVAL_NORMAL);
    }
    // 5. 息屏 GPS 更新频率
    if (prefs.isKey("gps_int_off")) {
      GPS_UPDATE_INTERVAL_SCREEN_OFF = prefs.getULong("gps_int_off", 10000);
      GPS_UPDATE_INTERVAL_SCREEN_OFF = constrain(GPS_UPDATE_INTERVAL_SCREEN_OFF, 1000UL, 30000UL);
      Serial.printf("[NVS] Loaded GPS_UPDATE_INTERVAL_SCREEN_OFF: %lu\n", GPS_UPDATE_INTERVAL_SCREEN_OFF);
    }
    // 6. 关键点显示模式 (0:OFF, 1:ON, 2:AUTO)
    if (prefs.isKey("show_pois")) {
      uint8_t sp = prefs.getUChar("show_pois", 2);
      showPOIsMode = (sp <= 2) ? sp : 2;
      Serial.printf("[NVS] Loaded showPOIsMode: %d\n", showPOIsMode);
    }
    // 清理历史残留的 last_kml 键，防止开机自动加载
    if (prefs.isKey("last_kml")) {
      prefs.end();
      if (prefs.begin("hikepod", false)) {
        prefs.remove("last_kml");
        prefs.end();
      }
      prefs.begin("hikepod", true);
    }
    prefs.end();
  }

  // 若尚未保存过配置，根据硬件型号自动适配默认模块与引脚
  if (gpsRxPin == -1 || gpsTxPin == -1) {
    if (M5.getBoard() == m5::board_t::board_M5Cardputer) {
      currentGpsModule = GPS_MOD_UNIT_V11;
      gpsRxPin = 1; // Cardputer v1.1 从 Grove 口插入 GPS v1.1 模块 (RX=1, TX=2)
      gpsTxPin = 2;
      gpsBaud = 115200;
      Serial.println("Cardputer v1.1 detected: Default Grove Unit GPS v1.1 (RX:1 / TX:2)");
    } else {
      currentGpsModule = GPS_MOD_CAP_LORA1262;
      gpsRxPin = 15; // Cardputer ADV 内部 / Cap LoRa-1262 (RX=15, TX=13)
      gpsTxPin = 13;
      gpsBaud = 115200;
      Serial.println("Cardputer ADV detected: Default Cap LoRa-1262 (RX:15 / TX:13)");
    }
  }
  
  // 增加启动延迟以稳定电源和 I2C 总线，并清空初始可能的随机按键输入（解决幽灵按键问题）
  delay(300);
  for (int i = 0; i < 10; i++) {
    M5Cardputer.update();
    delay(10);
  }
  
  M5Cardputer.Display.setBrightness(screenBrightness);
  Serial.printf("Screen brightness set to: %d\n", screenBrightness);
  
  // 初始化离屏渲染画布
  canvas.createSprite(SCREEN_WIDTH, SCREEN_HEIGHT);
  
  // 初始化电量历史数据，添加初始数据点
  int initialBattery = getSystemBatteryLevel();
  batteryHistory.push_back(initialBattery);
  lastBatteryRecordTime = millis();
  Serial.printf("Initial battery level: %d%% (history size: %d)\n", initialBattery, batteryHistory.size());
  
  lastValidGpsMillis = millis();
  lastActivityTime = millis(); // 初始化上次活动时间
  
  // 初始化SD卡（使用独立的SPI对象）
  
  // 永久禁用LoRa模块的SPI通信，因为项目不需要LoRa功能
  // 警告：Cardputer v1.1 的矩阵键盘直接使用 GPIO (包含 5, 6, 8)，必须只在 ADV 版本执行此操作
  // 关键修正：Cardputer ADV 的内部 I2C 是 SDA=G8, SCL=G9，电池 ADC 是 G10！
  // CAP-LoRa-1262 官方引脚映射为 NSS=G5, RST=G3, DIO1(IRQ)=G4, BUSY=G6（绝不可拉低 G8，否则会锁死内部 I2C 导致键盘与 IMU 崩溃！）
  if (M5.getBoard() == m5::board_t::board_M5CardputerADV) {
    #define LORA_CS   5
    #define LORA_RST  3
    #define LORA_IRQ  4
    #define LORA_BUSY 6

    pinMode(LORA_CS, OUTPUT);
    digitalWrite(LORA_CS, HIGH); // 拉高 NSS 禁用 LoRa SPI 通信
    pinMode(LORA_RST, OUTPUT);
    digitalWrite(LORA_RST, LOW); // 拉低真正 RST 引脚 (G3) 保持 SX1262 复位低功耗状态
    pinMode(LORA_IRQ, INPUT);
    pinMode(LORA_BUSY, INPUT);
    Serial.println("Disabled CAP-LoRa-1262 pins (CS=5, RST=3, IRQ=4, BUSY=6) on Cardputer ADV");
  }
  
  // 优先初始化SD卡（使用独立的SPI对象）
  Serial.println("Attempting SD card initialization...");
  sdInitialized = false;
  hasRoute = false;
  
  if (initSDCard()) {
    Serial.println("SD card mounted successfully.");
    if (!SD.exists("/HikePod")) {
      SD.mkdir("/HikePod");
      Serial.println("Created /HikePod directory");
    }
  } else {
    Serial.println("SD card initialization failed");
  }

  // 初始化中文输入法 (词库直接内存映射自 Flash)
  IME::getInstance().begin();
  IME::getInstance().setActive(false);
  
  // 初始化空路线
  routePoints.clear();
  hasRoute = false;
  Serial.println("Initialized with empty route - KML file will be loaded via 'c' key");
  
  // 初始化内存池信息
  pointPool = nullptr;
  totalPoints = 0;
  
  Serial.println("HikePod GPS Info Mode Started");
  
  // 初始化渲染引擎
  renderEngine.begin(SCREEN_WIDTH, SCREEN_HEIGHT);
  renderEngine.setCanvas(&canvas);  // 设置canvas用于离屏渲染
  renderEngine.setGNSSModule(&gnssModule);  // 设置GNSS模块引用
  
  Serial.println("=== HikePod: efont (Solution A) balanced for Chinese support");

  // 初始化BMI270姿态传感器
  Serial.println("Initializing BMI270 IMU...");
  initBMI270();
  
  // 初始化交互管理器
    interactionManager.begin();
    
    // 初始化跟踪管理器
    trackingManager.begin();
    trackingManager.setGNSSModule(&gnssModule);
    
    // 初始化GPS串口状态
    gpsSerialState = GPS_OFF;
    
    // GPS模块将在用户按下s键时通过initGPSSerial函数初始化
    // 这样可以避免状态不一致的问题
    
    // 恢复 3D 垂直放大系数
    if (prefs.begin("hikepod", true)) {
      if (prefs.isKey("v_exag")) {
        float savedVExag = prefs.getFloat("v_exag", 1.5f);
        renderEngine.setVerticalExaggeration(savedVExag);
        Serial.printf("[NVS] Loaded vertical exaggeration: %.1f\n", savedVExag);
      }
      prefs.end();
    }
    
  // 默认开启GPS
  Serial.println("Initializing GPS module...");
  initGPSSerial(true);
  gpsSerial = true;
  gpsSerialState = GPS_ON;
  Serial.println("GPS module initialized and started");

  // 初始化屏幕（确保默认 MODE_HIKEPOD 开机立刻渲染首帧，避免 2D 按需渲染模式下黑屏）
  if (currentMode == MODE_GPS_INFO) {
    canvas.fillScreen(TFT_BLACK);
    drawHeader();
    drawStatus();
    drawSatelliteDataTab();
    drawSkyPlot();
    pushCanvasToDisplay();  // 一次性刷新到屏幕
  } else {
    renderMap();
    pushCanvasToDisplay();
  }

  // 功耗优化：全部外设与首帧初始化稳定后再降频至 160MHz（相比 240MHz 功耗下降 ~30%）
  setCpuFrequencyMhz(160);
  Serial.printf("CPU Frequency set to %d MHz\n", getCpuFrequencyMhz());
}

void loop() {
  bool needRender = false; // 本轮循环是否需要渲染动画/重绘

  // 流式非阻塞消费 GPS 串口 FIFO 数据，保证硬件缓冲区实时清空，彻底消除溢出中断风暴和突发卡顿
  if (gpsSerial && !gnssModule.isInStandbyMode() && gnssModule.available() > 0) {
    serialGPSRead();
  }

  // 备选 GPS 模块嗅探（当当前模块无数据时自动探测另一个预设模块是否有数据）
  probeAlternateGpsModule();

  // 更新Cardputer状态（键盘、按钮、传感器等）
  M5Cardputer.update();
  
  // 处理 HTTP 服务器请求
  wifiManager.handle();
  
  // 更新BMI270姿态传感器数据
  updateOrientation();
  
  // 功耗优化：息屏期间跳过 70+ 按键轮询与去抖状态机，仅做极简任意键唤醒检测
  static bool ignoreKeysUntilRelease = false;
  Keyboard_Class::KeysState keys;
  keys.reset();
  bool keyboardChanged = false;
  bool keyboardPressed = false;

  if (isScreenOff) {
    if (M5Cardputer.Keyboard.isPressed()) {
      lastActivityTime = millis();
      setCpuFrequencyMhz(currentViewMode == MODE_3D ? 240 : 160);
      M5Cardputer.Display.wakeup();         // 唤醒液晶面板控制器 (ST7789 SLPOUT)
      M5Cardputer.Display.setBrightness(screenBrightness);
      isScreenOff = false;
      ignoreKeysUntilRelease = true;        // 防止唤醒按键穿透误触发地图功能
      Serial.printf("Screen turned on (wakeup + %dMHz)\n", getCpuFrequencyMhz());
      // 唤醒后恢复息屏前的画面：若有菜单或弹窗打开则直接重推原 canvas，不覆盖用户当前界面
      if (currentMode == MODE_HIKEPOD) {
        bool hasOverlayUI = openMenu || settingsMenuOpen || fileSelectionMenuOpen ||
                            gpsModuleMenuOpen || helpMenuVisible || httpServerMenuOpen ||
                            inputDialogOpen || gpsNoFixAlertVisible || kmlFullAlertVisible ||
                            notTrackingAlertVisible || gpsDetectedDialogOpen;
        if (!hasOverlayUI) {
          renderMap();
        }
        pushCanvasToDisplay();
      } else {
        if (configsMenu) {
          pushCanvasToDisplay();
        } else {
          updateScreen(false);
        }
      }
    }
  } else if (ignoreKeysUntilRelease) {
    // 等待唤醒用的那个按键松开后再恢复正常按键响应
    if (!M5Cardputer.Keyboard.isPressed()) {
      ignoreKeysUntilRelease = false;
    }
  } else {
    // 检查键盘状态变化（工业级时间去抖与连发过滤器：彻底解决微动按键触点弹跳连击与误触）
    bool rawEnter = M5Cardputer.Keyboard.isKeyPressed(0x28);
    bool rawDel   = M5Cardputer.Keyboard.isKeyPressed(0x2a);
    bool rawTab   = M5Cardputer.Keyboard.isKeyPressed(0x2b);

    const char check_chars[] = "hvcwsiop[]=-_ t;.,/`abcdefghijklmnopqrstuvwxyz0123456789";
    const char shift_chars[] = "~!@#$%^&*()_{}:\"<>?|+";

    // 按键去抖与长按状态结构
    struct KeyDebounceState {
      bool isDown = false;
      uint32_t pressTime = 0;
      uint32_t lastTriggerTime = 0;
      uint32_t releaseTime = 0;
    };
    static KeyDebounceState charStates[128];
    static KeyDebounceState enterState, delState, tabState;

    uint32_t now = millis();
    const uint32_t DEBOUNCE_MS = 35;       // 机械触点去抖时间窗：消除 5~30ms 触点回弹产生的假断开和假重按
    const uint32_t REPEAT_DELAY_MS = 450;  // 初始长按延迟：单击敲击在 450ms 内绝对只触发一次
    const uint32_t REPEAT_RATE_MS = 110;   // 连击触发周期：持续按住超过 450ms 后平滑连发

    auto processKey = [&](bool isPhysicallyDown, KeyDebounceState& state, bool allowRepeat) -> bool {
      if (isPhysicallyDown) {
        if (!state.isDown) {
          // 新按下：必须距上次释放超过去抖时间窗，防止按键抖动
          if (now - state.releaseTime >= DEBOUNCE_MS) {
            state.isDown = true;
            state.pressTime = now;
            state.lastTriggerTime = now;
            return true; // 触发按键事件
          }
        } else if (allowRepeat) {
          // 持续按住连发检测
          if (now - state.pressTime >= REPEAT_DELAY_MS) {
            if (now - state.lastTriggerTime >= REPEAT_RATE_MS) {
              state.lastTriggerTime = now;
              return true; // 连发触发
            }
          }
        }
      } else {
        if (state.isDown) {
          state.isDown = false;
          state.releaseTime = now;
        }
      }
      return false;
    };

    // Enter 绝不连发，防止按键穿透
    if (processKey(rawEnter, enterState, false)) {
      keys.enter = true;
      keyboardChanged = true;
    }
    // Del 允许连发，长按方便快速删除
    if (processKey(rawDel, delState, true)) {
      keys.del = true;
      keyboardChanged = true;
    }
    // Tab 不连发
    if (processKey(rawTab, tabState, false)) {
      keys.tab = true;
      keyboardChanged = true;
    }

    // 扫描字符键
    for (size_t i = 0; i < sizeof(check_chars) - 1; i++) {
      char c = check_chars[i];
      if (c >= 0 && c < 128) {
        bool isDown = M5Cardputer.Keyboard.isKeyPressed(c);
        // 方向键、空格键与地图缩放键（-/=）允许长按连按，普通字母敲击单次触发
        bool allowRepeat = (c == ';' || c == '.' || c == ',' || c == '/' || c == ' ' || c == '-' || c == '=');
        if (processKey(isDown, charStates[(uint8_t)c], allowRepeat)) {
          keys.word.push_back(c);
          keyboardChanged = true;
        }
      }
    }

    // 扫描 Shift 字符
    for (size_t i = 0; i < sizeof(shift_chars) - 1; i++) {
      char c = shift_chars[i];
      if (c >= 0 && c < 128) {
        // 核心防护：KEY_TAB 的 HID Usage 键码为 0x2b (即 ASCII 43 '+')
        // 当按下物理 Tab 键时，绝对不能被 isKeyPressed('+') 误捕获为加号
        if (c == '+' && rawTab) {
          continue;
        }
        bool isDown = M5Cardputer.Keyboard.isKeyPressed(c);
        // Shift 组合缩放键（+/-）允许长按连发
        bool allowRepeat = (c == '+' || c == '_');
        if (processKey(isDown, charStates[(uint8_t)c], allowRepeat)) {
          keys.word.push_back(c);
          keyboardChanged = true;
        }
      }
    }

    keyboardPressed = (keys.word.size() > 0 || keys.enter || keys.del || keys.tab);

    // 有按键活动时立即恢复活跃主频，保证操作响应丝滑
    if (keyboardChanged || keyboardPressed) {
      lastActivityTime = millis();
      uint32_t targetFreq = (currentViewMode == MODE_3D) ? 240 : 160;
      if (getCpuFrequencyMhz() < targetFreq) {
        setCpuFrequencyMhz(targetFreq);
      }
    }

    // 处理键盘输入控制逻辑
    handleControls(keyboardChanged, keyboardPressed, keys);
  }
  
  // 检查是否需要息屏
  if (SCREEN_TIMEOUT > 0 && !isScreenOff && millis() - lastActivityTime > SCREEN_TIMEOUT) {
    M5Cardputer.Display.setBrightness(0); // 关闭屏幕背光
    M5Cardputer.Display.sleep();          // 功耗优化：硬件液晶面板休眠 (ST7789 SLPIN)
    setCpuFrequencyMhz(80);               // 功耗优化：息屏降频至 80MHz 极大降低底噪功耗
    isScreenOff = true;
    screenOffTime = millis(); // 记录屏幕关闭时间
    Serial.println("Screen turned off (sleep + 80MHz)");
  }
  
  // 动态控制 GNSS NMEA 语句精简模式（仅 GPS Info 或调试抽屉打开时输出 GSV/GSA，常规徒步只留 GGA+RMC 省电）
  if (gpsSerial && gnssModule.isModuleInitialized() && !gnssModule.isInStandbyMode()) {
    bool needFullNmea = (currentMode == MODE_GPS_INFO) ||
                        (currentMode == MODE_HIKEPOD && renderEngine.getDebugVisible());
    if (gnssModule.isNmeaMinimalMode() == needFullNmea) {
      gnssModule.setNmeaMinimalMode(!needFullNmea);
    }
  }
  
  // 息屏10秒后让GNSS模块进入待机模式
  // 但是如果GNSS正在搜索卫星或正在tracking，即使屏幕关闭了，也不应该让GNSS模块进入待机模式
  if (isScreenOff && millis() - screenOffTime > GNSS_STANDBY_DELAY && !isGNSSSearching && !trackingManager.isTracking()) {
    if (!gnssModule.isInStandbyMode()) {
      gnssModule.enterStandbyMode();
      gnssModule.setStandbyMode(true);
    }
  }
  
  // 屏幕打开时，退出GNSS待机模式
  if (!isScreenOff && gnssModule.isInStandbyMode()) {
    gnssModule.exitStandbyMode();
    gnssModule.setStandbyMode(false);
  }
  
  // 定期记录电量数据，用于绘制电量消耗曲线
  unsigned long currentTime = millis();
  if (currentTime - lastBatteryRecordTime > BATTERY_RECORD_INTERVAL) {
    int currentBattery = getSystemBatteryLevel();
    batteryHistory.push_back(currentBattery);
    
    // 限制历史数据点数量
    if (batteryHistory.size() > MAX_BATTERY_HISTORY) {
      batteryHistory.erase(batteryHistory.begin());
    }
    
    lastBatteryRecordTime = currentTime;
    Serial.printf("Battery level recorded: %d%% (history size: %d)\n", currentBattery, batteryHistory.size());
    // 低电量保护：电量 <= 15% 时强制将轨迹缓冲区落盘，防止意外断电丢失数据
    if (currentBattery <= 15 && trackingManager.isTracking()) {
      trackingManager.flushBuffer();
    }
  }
  
  // 根据当前模式执行不同功能
  if (currentMode == MODE_HIKEPOD && !httpServerMenuOpen && !usbMscModeOpen && !waypointInputOpen) {
    // 将交互控制逻辑完全交由 handleControls 处理
    interactionManager.update(keyboardChanged, keyboardPressed, keys);
    
    // 检查是否需要重绘
    needRender = false;
    
    static Location prevLocation; // 用于跟踪GPS位置变化
    static bool prevLocationInitialized = false;  // 跟踪prevLocation是否已初始化
    
    if (!prevLocationInitialized) {
      prevLocation.latitude = 0;
      prevLocation.longitude = 0;
      prevLocation.altitude = 0;
      prevLocation.isValid = false;
      prevLocationInitialized = true;
    }
    
    // 根据GNSS搜索状态、屏幕状态和待机模式控制GPS更新频率
    unsigned long currentTime = millis();
    unsigned long gpsInterval;
    
    bool inStandbyMode = gnssModule.isInStandbyMode();
    if (inStandbyMode) {
      // 待机模式下保持1秒更新，保证记录精度
      gpsInterval = 1000;
    } else {
      // 正常工作模式：检查GNSS定位状态与屏幕状态
      if (isGNSSSearching) {
        // 搜星阶段（未定位）：使用高频快速搜星
        gpsInterval = GPS_UPDATE_INTERVAL_SEARCH;
      } else {
        // 已定位阶段：息屏与亮屏动态区分更新频率
        gpsInterval = isScreenOff ? GPS_UPDATE_INTERVAL_SCREEN_OFF : GPS_UPDATE_INTERVAL_NORMAL;
      }
    }
    
    // 检查是否到达更新时间
    static unsigned long lastGpsProcessTime = 0;
    if (currentTime - lastGpsProcessTime >= gpsInterval) {
      lastGpsProcessTime = currentTime;
      
      // 更新定位点锁定的动画状态（如果处于锁定状态）
      if (renderEngine.isLocationLockedState()) {
        needRender = true;
      }
      
      // 获取GNSS流式解析的最新位置数据
      if (!inStandbyMode) {
        Location newLoc = gnssModule.getCurrentLocation();
        if (newLoc.isValid != currentLocation.isValid ||
            fabs(newLoc.latitude - currentLocation.latitude) > 1e-6f ||
            fabs(newLoc.longitude - currentLocation.longitude) > 1e-6f ||
            fabs(newLoc.course - currentLocation.course) > 1.0f ||
            fabs(newLoc.speed - currentLocation.speed) > 0.2f) {
          needRender = true;
        }
        currentLocation = newLoc;
        
        // 如果获取到GPS时间，设置系统时间
        if (!systemTimeSetFromGPS) {
          setSystemTimeFromGPS();
        }
        
        // 如果GPS位置有效，确保时区已计算
        if (currentLocation.isValid) {
          gnssModule.calculateTimezoneFromLocation();
        }
        
        // 如果正在跟踪，更新轨迹记录
        if (trackingManager.isTracking()) {
          trackingManager.updateTracking(currentLocation);
        }
        
        // 检查是否获取到定位，如果获取到则结束搜索模式
        if (isGNSSSearching && currentLocation.isValid) {
          isGNSSSearching = false;
          Serial.println("GNSS acquired fix, switching to normal update interval");
        }
      }
    }
    
    // 检查用户是否进行了手动操作（缩放或平移）
    bool userInteracted = interactionManager.isZoomChanged() || interactionManager.isPanChanged();
    
    // 检查空格键是否被按下（一键切换/恢复定位居中跟随状态）
    if (interactionManager.isSpaceKeyPressed()) {
      bool currentLocked = renderEngine.isLocationLockedState();
      bool newLocked = !currentLocked;
      renderEngine.setLocationLocked(newLocked);
      hasUserPanned = !newLocked;
      
      if (newLocked) {
        if (currentLocation.isValid) {
          if (currentViewMode == MODE_2D) {
            renderEngine.centerOnLocation(currentLocation.latitude, currentLocation.longitude);
            interactionManager.setPanOffset(0, 0);
          } else if (currentViewMode == MODE_3D) {
            renderEngine.center3DOnLocation(currentLocation);
          }
          showStatusToast(I18n::t(T_TOAST_FOLLOW_ON));
          Serial.println("[Location] Follow locked ON");
        } else {
          if (!routePoints.empty()) {
            Location startPoint = routePoints[0];
            if (currentViewMode == MODE_2D) {
              renderEngine.centerOnLocation(startPoint.latitude, startPoint.longitude);
              interactionManager.setPanOffset(0, 0);
            }
          }
          showStatusToast(I18n::t(T_ALERT_GPS_NO_FIX_1));
          Serial.println("[Location] Follow ON (Waiting GPS)");
        }
      } else {
        showStatusToast(I18n::t(T_TOAST_FOLLOW_OFF));
        Serial.println("[Location] Follow OFF (Free Pan Mode)");
      }
      
      needRender = true;
      interactionManager.resetSpaceKeyPressed();
    }
    
    // 检查t键是否被按下，用于启动/停止tracking模式
    if (interactionManager.isTKeyPressed()) {
      if (trackingManager.isTracking()) {
        // 停止tracking
        trackingManager.stopTracking();
        renderEngine.setTrackingState(false);
        showStatusToast(I18n::t(T_TOAST_TRACK_SAVED));
        Serial.println("[Tracking] Tracking stopped");
      } else {
        // 检查GPS定位是否有效
        if (!currentLocation.isValid) {
          // GPS未定位，显示提示信息框
          showGPSNoFixAlert();
        } else {
          // 呼出输入法弹窗，输入自定义轨迹名称（确认后自动拼接时间戳）
          openTextInputDialog(INPUT_TRACKING_FILENAME, I18n::t(T_DIALOG_TRACK_TITLE), "Track");
        }
      }
      
      // 重置t键标志
      interactionManager.resetTKeyPressed();
    }
    
    // 更新海拔图的用户操作状态
    bool debugAction = (renderEngine.getDebugVisible() || renderEngine.getDebugPosition() > -100);
    // 只将实际的键盘输入视为用户操作，而不是将动画视为用户操作
    // 这样可以确保在动画结束后，海拔图能够自动恢复显示
    bool actualUserInput = keyboardChanged && keyboardPressed;
    renderEngine.updateUserAction(actualUserInput || debugAction);
    
    if (userInteracted) {
      // 获取缩放级别和平移偏移
      int zoom = interactionManager.getZoomLevel();
      int panX, panY;
      interactionManager.getPanOffset(panX, panY);
      
      // 检查是否是缩放操作
      if (interactionManager.isZoomChanged()) {
        // 缩放操作：根据锁定状态选择缩放中心
        float centerLat, centerLng;
        
        if (renderEngine.isLocationLockedState() && currentLocation.isValid) {
          // 如果定位已锁定，以当前位置为缩放中心
          centerLat = currentLocation.latitude;
          centerLng = currentLocation.longitude;
        } else {
          // 否则以屏幕中心为缩放中心
          renderEngine.screenToLatLng(SCREEN_WIDTH / 2, SCREEN_HEIGHT / 2, centerLat, centerLng);
        }
        
        // 使用zoomAroundPoint方法进行缩放
        renderEngine.zoomAroundPoint(centerLat, centerLng, zoom);
        
        // 如果定位处于锁定跟随状态，缩放后依然居中在当前定位
        if (renderEngine.isLocationLockedState() && currentLocation.isValid) {
          renderEngine.centerOnLocation(currentLocation.latitude, currentLocation.longitude);
          interactionManager.setPanOffset(0, 0);
        } else {
          // 同步平移偏移量和缩放级别到InteractionManager
          renderEngine.getPanOffset(panX, panY);
          interactionManager.setPanOffset(panX, panY);
        }
        // 同步缩放级别
        int currentZoom = renderEngine.getZoomLevel();
        interactionManager.setZoomLevel(currentZoom);
        
        static bool zoomAppliedLogged = false;
        if (!zoomAppliedLogged) {
          Serial.printf("[ZOOM DEBUG] Zoomed to level %d around point (%.6f, %.6f)\n", zoom, centerLat, centerLng);
          zoomAppliedLogged = true;
        }
      } else if (interactionManager.isPanChanged()) {
        // 平移操作：用户手动方向键平移，进入自由浏览模式
        hasUserPanned = true;
        renderEngine.setLocationLocked(false);
        renderEngine.setPanOffset(panX, panY);
        
        static bool panAppliedLogged = false;
        if (!panAppliedLogged) {
          Serial.printf("[PAN DEBUG] Applied pan: X=%d, Y=%d\n", panX, panY);
          panAppliedLogged = true;
        }
      }
      
      needRender = true;
    }
    
    // 如果还没有设置初始位置，不管是GPS还是路线，都尝试居中
    if (!initialPositionSet) {
      if (currentLocation.isValid) {
        if (currentViewMode == MODE_2D) {
          renderEngine.centerOnLocation(currentLocation.latitude, currentLocation.longitude);
          interactionManager.setPanOffset(0, 0);
        } else if (currentViewMode == MODE_3D) {
          renderEngine.center3DOnLocation(currentLocation);
        }
        hasUserPanned = false;
        initialPositionSet = true;
        Serial.println("[PAN DEBUG] Initial position set to GPS location");
      } else if (!routePoints.empty()) {
        Location startPoint = routePoints[0];
        if (currentViewMode == MODE_2D) {
          renderEngine.centerOnLocation(startPoint.latitude, startPoint.longitude);
          interactionManager.setPanOffset(0, 0);
        }
        initialPositionSet = true;
        Serial.println("[PAN DEBUG] Initial position set to route start point");
      }
    }
    // 徒步移动过程中实时跟随：只要处于锁定跟随状态且定位有效，无论是2D还是3D模式，始终保持定位焦点在屏幕中心！
    else if (renderEngine.isLocationLockedState() && currentLocation.isValid) {
      if (currentViewMode == MODE_2D) {
        renderEngine.centerOnLocation(currentLocation.latitude, currentLocation.longitude);
        interactionManager.setPanOffset(0, 0);
      } else if (currentViewMode == MODE_3D) {
        renderEngine.center3DOnLocation(currentLocation);
      }
    }
    
    // 更新之前的位置
    if (currentLocation.isValid) {
      prevLocation = currentLocation;
    }
    
    // 处理文件选择菜单
    if (fileSelectionMenuOpen) {
      if (inputDialogOpen) {
        return; // 输入法弹窗打开时优先处理，不拦截文件选择按键
      }
      // 确保openMenu为true，这样键盘输入会被正确处理
      openMenu = true;
      
      // 禁用其他菜单的处理，确保文件选择菜单的输入优先
      settingsMenuOpen = false;
      
      // 静态标志，用于跟踪是否已经输出了菜单打开的日志
      static bool menuOpenLogOutput = false;
      
      // 检查是否需要输出菜单打开的日志
      if (!menuOpenLogOutput) {
        Serial.println("File selection menu is open, waiting for user input");
        menuOpenLogOutput = true;
      }
      
      if (keyboardChanged && keyboardPressed) {
        Serial.println("Keyboard input received in file selection menu");
        
        // 处理导航键与重命名键
        bool hasNavigationKey = false;
        for(auto key : keys.word) {
          Serial.printf("Key pressed: %c (ASCII: %d)\n", key, key);
          if (key == ';') { // 上箭头
            if (selectedFileIndex > 0) {
              selectedFileIndex--;
              drawFileSelectionMenu();
              Serial.printf("Selected file index: %d, file: %s\n", selectedFileIndex, kmlFileList[selectedFileIndex].c_str());
            }
            hasNavigationKey = true;
          } else if (key == '.') { // 下箭头
            if (selectedFileIndex < (int)kmlFileList.size() - 1) {
              selectedFileIndex++;
              drawFileSelectionMenu();
              Serial.printf("Selected file index: %d, file: %s\n", selectedFileIndex, kmlFileList[selectedFileIndex].c_str());
            }
            hasNavigationKey = true;
          } else if (key == 'r') { // 重命名选中文件
            if (selectedFileIndex >= 0 && selectedFileIndex < (int)kmlFileList.size()) {
              String orig = kmlFileList[selectedFileIndex];
              String defName = orig;
              if (defName.endsWith(".kml") || defName.endsWith(".KML")) {
                defName = defName.substring(0, defName.length() - 4);
              }
              openTextInputDialog(INPUT_RENAME_KML, I18n::t(T_DIALOG_RENAME_TITLE), defName, orig);
              hasNavigationKey = true;
            }
          } else if (key == 8 || key == '`') { // 退格键或 Esc 键作为取消退出（ASCII码8 或 `）
            // 取消
            Serial.println("Cancel/Esc key pressed in file selection menu");
            fileSelectionMenuOpen = false;
            openMenu = false;
            lastFileMenuActionTime = millis();
            renderMap();
            pushCanvasToDisplay();
            Serial.println("File selection menu closed by cancel");
            hasNavigationKey = true;
            // 重置菜单打开日志标志
            menuOpenLogOutput = false;
          }
        }
        
        // 处理回车键 - 只有当没有导航键被按下时才处理
        if (keys.enter && !hasNavigationKey) {
          if (menuJustOpened || millis() - lastFileMenuActionTime < 400) {
            // 忽略刚打开或刚从重命名对话框返回时的Enter键按下事件，彻底防止穿透加载文件
            Serial.println("Ignoring Enter key press in file selection menu (debounce / just opened)");
            menuJustOpened = false;
          } else {
            Serial.println("Enter key pressed, selecting file");
            // 选择文件
            if (selectedFileIndex < (int)kmlFileList.size()) {
              Serial.printf("User selected file: %s\n", kmlFileList[selectedFileIndex].c_str());
              loadSelectedKMLFile(kmlFileList[selectedFileIndex]);
              // 关闭文件选择菜单
              fileSelectionMenuOpen = false;
              openMenu = false;
              lastFileMenuActionTime = millis();
              // 重新渲染界面
              renderMap();
              pushCanvasToDisplay();
              Serial.println("File selection menu closed after selecting file");
              // 重置菜单打开日志标志
              menuOpenLogOutput = false;
            }
          }
        }
      }
      return; // 文件选择菜单打开时，直接返回，不执行后续处理
    } else {
      // 当文件选择菜单关闭时，重置菜单打开日志标志
      static bool menuOpenLogOutput = false;
      menuOpenLogOutput = false;
    }
    
    // 相机平滑阻尼过渡更新：如果相机正在进行阻尼平滑动画，持续触发重绘
    if (currentViewMode == MODE_3D) {
      if (renderEngine.update3DCameraTransition()) {
        needRender = true;
      }
    } else if (currentViewMode == MODE_2D) {
      if (renderEngine.update2DCameraTransition()) {
        needRender = true;
        // 如果处于自由平移模式，同步更新后的 panOffset 到 interactionManager
        if (!renderEngine.isLocationLockedState()) {
          int px, py;
          renderEngine.getPanOffset(px, py);
          interactionManager.setPanOffset(px, py);
        }
      }
    }
    
    // 控制刷新率：
    // - 3D 模式：保持 30 FPS (33ms) 流畅体感与阻尼动画
    // - 2D 模式：事件驱动按需渲染（静止时 0~1 FPS，消除每秒 10 次的无效全屏重绘与 SPI 推屏）
    // - 息屏状态：彻底熔断
    static unsigned long lastRenderTime = 0;
    static int lastRenderedMinute = -1;
    static bool wasToastVisible = false;

    bool toastActive = (millis() - statusToastTime < 2500 && statusToastText.length() > 0);
    if (toastActive != wasToastVisible) {
      needRender = true; // Toast 出现或刚到期消失时重绘
      wasToastVisible = toastActive;
    }

    if (gnssModule.isTimeValid()) {
      int curMin = gnssModule.getLocalMinute();
      if (curMin != lastRenderedMinute) {
        needRender = true; // 顶部时钟分钟变化时重绘
        lastRenderedMinute = curMin;
      }
    }

    bool debugDrawerAnimating = (renderEngine.getDebugPosition() > -100 && renderEngine.getDebugPosition() < 0);
    static bool firstFrameRendered = false;
    bool shouldRenderFrame = false;
    if (!isScreenOff) {
      if (!firstFrameRendered) {
        shouldRenderFrame = true;
      } else if (currentViewMode == MODE_3D) {
        shouldRenderFrame = (needRender || currentTime - lastRenderTime > 33);
      } else {
        // 2D 模式按需渲染：仅在有事件/动画、或调试抽屉动画中(33ms)、或调试抽屉常驻刷新(1000ms)时绘制
        if (needRender) {
          shouldRenderFrame = true;
        } else if (debugDrawerAnimating && currentTime - lastRenderTime > 33) {
          shouldRenderFrame = true;
        } else if (renderEngine.getDebugVisible() && currentTime - lastRenderTime > 1000) {
          shouldRenderFrame = true;
        }
      }
    }

    if (shouldRenderFrame) {
      if (!openMenu && !gpsNoFixAlertVisible && !kmlFullAlertVisible && !notTrackingAlertVisible && !helpMenuVisible) { // 只有在没有菜单打开且没有提示信息框时才渲染
        // 渲染界面，传递内存池信息以绘制完整路径和已记录的轨迹
        renderMap();
        if (toastActive) {
          canvas.setFont(&fonts::efontCN_12);
          int w = canvas.textWidth(statusToastText.c_str());
          int x = (SCREEN_WIDTH - w) / 2;
          int y = SCREEN_HEIGHT - 18;
          canvas.setTextColor(TFT_BLACK);
          canvas.setCursor(x, y);
          canvas.print(statusToastText);
          canvas.setFont(&fonts::Font0); // 必须立即恢复默认Font0，严防字体状态残留污染下一帧
          canvas.setTextDatum(TL_DATUM);
        }
        pushCanvasToDisplay();  // 推送至屏幕
        lastRenderTime = currentTime;
        firstFrameRendered = true;
      }
    }
  } else if (currentMode == MODE_GPS_INFO && !httpServerMenuOpen && !usbMscModeOpen) {
    // 处理GPS Info模式特定的键盘输入
    // 如果配置菜单打开，使用handleKeys处理菜单输入；否则使用handleGPSInfoKeys处理常规输入
    if (configsMenu) {
      handleKeys(keyboardChanged, keyboardPressed, keys);  // 处理配置菜单的键盘输入
    } else {
      handleGPSInfoKeys(keyboardChanged, keyboardPressed, keys);  // 处理常规GPS Info模式的键盘输入，包括菜单关闭
    }
    
    // 控制屏幕刷新率 - 当配置菜单打开时，不执行常规屏幕更新以避免干扰菜单显示
    static unsigned long lastUpdateTime = 0;
    const unsigned long UPDATE_INTERVAL = 100; // 提高刷新率以改善用户体验
    unsigned long currentTime = millis();
    if (currentTime - lastUpdateTime > UPDATE_INTERVAL && !configsMenu) {
      // 根据GNSS搜索状态和屏幕状态控制GPS更新频率
      unsigned long gpsInterval;
      
      if (isGNSSSearching) {
        gpsInterval = GPS_UPDATE_INTERVAL_SEARCH; // 搜索模式使用更高频率
      } else {
        gpsInterval = isScreenOff ? GPS_UPDATE_INTERVAL_SCREEN_OFF : GPS_UPDATE_INTERVAL_NORMAL;
      }
      
      if (currentTime - lastGPSUpdateTime > gpsInterval) {
        // 更新currentLocation（从gnssModule获取最新位置）
        currentLocation = gnssModule.getCurrentLocation();
        lastGPSUpdateTime = currentTime;
        
        // 检查是否获取到定位，如果获取到则结束搜索模式
        if (isGNSSSearching && currentLocation.isValid) {
          isGNSSSearching = false;
          Serial.println("GNSS acquired fix, switching to normal update interval");
        }
      }
      
      // 更新屏幕显示 - 只有在配置菜单关闭时才更新
      if (!isScreenOff) {
        updateScreen(false);
      }
      
      lastUpdateTime = currentTime;
    }
  }
  
  // 处理模式切换
  if (modeChanged) {
    canvas.fillScreen(TFT_BLACK);
    if (currentMode == MODE_HIKEPOD) {
      // 渲染界面，传递内存池信息以绘制完整路径和已记录的轨迹
      renderMap();
      pushCanvasToDisplay();  // 推送至屏幕
      renderEngine.reset3DView(); // 切换模式时重置 3D 视图到默认姿态与缩放
    } else {
      // 切换到 GPS Info 模式，强制完全刷新一次
      updateScreen(true);
    }
    modeChanged = false;
  }
  
  // 功耗优化：自适应低功耗休眠，让出 CPU 进 FreeRTOS Tickless Idle
  if (isScreenOff) {
    // 息屏待机状态：休眠 60ms，CPU 占用率骤降，按键扫描与后台 GPS 依然精准灵敏
    delay(60);
  } else if (keyboardChanged || keyboardPressed || (currentMode == MODE_HIKEPOD && needRender)) {
    // 交互操作或平滑动画进行中：微量延时 2ms（3D模式满帧流畅）或 6ms（2D模式），保持极致丝滑手感
    delay(currentViewMode == MODE_3D ? 2 : 6);
  } else {
    // 亮屏无操作静止状态：3D模式延时 4ms 保持敏捷体感响应，2D模式延时 20ms 节能
    delay(currentViewMode == MODE_3D ? 4 : 20);
  }
  
  // 确保键盘响应，即使在复杂操作之间也让出控制权
  yield();
}


void drawHttpServerWindow(bool should_I) {
  if (should_I) {
    if (!httpServerMenuOpen) {
      initHttpServer();
      httpServerMenuOpen = true;
    }
    openMenu = true;

    // 绘制窗口
    canvas.fillRect(10, 10, SCREEN_WIDTH - 20, SCREEN_HEIGHT - 20, TFT_WHITE);
    canvas.drawRect(10, 10, SCREEN_WIDTH - 20, SCREEN_HEIGHT - 20, TFT_BLACK);
    
    setUiFont();
    canvas.setTextColor(TFT_BLUE, TFT_WHITE);
    canvas.setTextSize(1);
    canvas.setCursor(20, 18);
    canvas.print(I18n::t(T_WIFI_TITLE));
    
    canvas.setTextColor(TFT_BLACK, TFT_WHITE);
    canvas.setCursor(25, 35);
    String deviceId = String((uint32_t)ESP.getEfuseMac(), HEX).substring(0, 4);
    canvas.printf("SSID: HikePod_%s", deviceId.c_str());
    
    canvas.setCursor(25, 48);
    canvas.print("Password: (None)");
    
    canvas.setCursor(25, 65);
    canvas.setTextColor(TFT_RED, TFT_WHITE);
    canvas.setFont(&fonts::efontCN_12);
    canvas.println(wifiManager.getStatusMsg());
    
    canvas.setTextColor(TFT_BLACK, TFT_WHITE);
    canvas.setCursor(25, 82);
    canvas.println(I18n::getInstance().isChinese() ? "连接 WiFi 并访问 IP 地址以管理 KML" : "Connect to WiFi & Visit IP to manage KML");
    
    canvas.setCursor(20, 106);
    canvas.setTextColor(TFT_DARKGRAY, TFT_WHITE);
    canvas.println(I18n::t(T_WIFI_HINT_EXIT));
    
    pushCanvasToDisplay();
  } else {
    stopHttpServer();
    httpServerMenuOpen = false;
    openMenu = false;
    // 渲染地图
    renderMap();
    pushCanvasToDisplay();
  }
}


void openTextInputDialog(InputDialogType type, const String& title, const String& defaultText, const String& origFile) {
  currentInputType = type;
  inputDialogTitle = title;
  inputDialogText = defaultText;
  inputDialogOriginalFile = origFile;
  openMenu = true;
  inputDialogOpen = true;

  IME& ime = IME::getInstance();
  ime.setActive(true);
  ime.reset();
  
  drawTextInputDialog(true);
}

void drawTextInputDialog(bool should_I) {
  if (should_I) {
    openMenu = true;
    inputDialogOpen = true;

    // 绘制统一风格窗口：(10, 10, SCREEN_WIDTH - 20, SCREEN_HEIGHT - 20)，1 像素黑色单线边框
    canvas.fillRect(10, 10, SCREEN_WIDTH - 20, SCREEN_HEIGHT - 20, TFT_WHITE);
    canvas.drawRect(10, 10, SCREEN_WIDTH - 20, SCREEN_HEIGHT - 20, TFT_BLACK);

    // 标题居左对齐 (20, 18)
    setUiFont();
    canvas.setTextColor(TFT_BLUE, TFT_WHITE);
    canvas.setTextSize(1);
    canvas.setCursor(20, 18);
    canvas.print(inputDialogTitle.length() > 0 ? inputDialogTitle.c_str() : "Input");

    // 右上角输入法模式指示器 (拼 / EN)
    IME& ime = IME::getInstance();
    canvas.setFont(&fonts::Font0);
    if (ime.active()) {
      canvas.setTextColor(TFT_DARKGREEN, TFT_WHITE);
      canvas.setCursor(185, 20);
      canvas.print("[ZH/Pin]");
    } else {
      canvas.setTextColor(TFT_DARKGRAY, TFT_WHITE);
      canvas.setCursor(195, 20);
      canvas.print("[EN]");
    }

    // 输入框背景 (浅灰矩形)
    canvas.fillRect(20, 34, SCREEN_WIDTH - 40, 24, 0xF7BE);
    canvas.drawRect(20, 34, SCREEN_WIDTH - 40, 24, TFT_BLACK);

    // 绘制已输入的文字（使用支持中文的 efontCN_12）
    canvas.setFont(&fonts::efontCN_12);
    canvas.setCursor(24, 40);
    if (inputDialogText.length() > 0) {
      canvas.setTextColor(TFT_BLACK, 0xF7BE);
      canvas.print(inputDialogText);
    } else {
      canvas.setTextColor(TFT_DARKGRAY, 0xF7BE);
      if (currentInputType == INPUT_WAYPOINT_POI) {
        canvas.print("Type name or 1-8...");
      } else {
        canvas.print("Type file name...");
      }
    }

    // 绘制拼音拼写状态 vs 快捷预设提示
    if (ime.active() && ime.composing()) {
      // 拼写栏：> pinyin
      canvas.setFont(&fonts::Font0);
      canvas.setTextColor(TFT_BLUE, TFT_WHITE);
      canvas.setCursor(20, 64);
      canvas.printf("> %s", ime.composition().c_str());

      // 候选字列表
      canvas.setFont(&fonts::efontCN_12);
      const auto& cands = ime.candidates();
      int startX = 20;
      for (size_t i = 0; i < cands.size(); i++) {
        canvas.setTextColor(TFT_BLUE, TFT_WHITE);
        canvas.setCursor(startX, 80);
        canvas.printf("%d", (int)(i + 1));
        canvas.setTextColor(TFT_BLACK, TFT_WHITE);
        canvas.setCursor(startX + 8, 80);
        canvas.print(cands[i].c_str());
        startX += 22;
        if (startX > SCREEN_WIDTH - 30) break;
      }
      
      canvas.setFont(&fonts::Font0);
      canvas.setTextColor(TFT_DARKGRAY, TFT_WHITE);
      canvas.setCursor(20, 102);
      canvas.print("[1-9] Pick | [Spc] 1st | [;/.] Page");
    } else {
      if (currentInputType == INPUT_WAYPOINT_POI) {
        setUiFont();
        canvas.setTextColor(TFT_DARKGREEN, TFT_WHITE);
        canvas.setCursor(20, 64);
        canvas.print(I18n::t(T_DIALOG_POI_QUICK_1));
        canvas.setCursor(20, 78);
        canvas.print(I18n::t(T_DIALOG_POI_QUICK_2));

        setUiFont();
        canvas.setTextColor(TFT_DARKGRAY, TFT_WHITE);
        canvas.setCursor(20, 102);
        canvas.print(I18n::t(T_DIALOG_SAVE_HINT));
      } else if (currentInputType == INPUT_TRACKING_FILENAME) {
        setUiFont();
        canvas.setTextColor(TFT_DARKGREEN, TFT_WHITE);
        canvas.setCursor(20, 64);
        canvas.print(I18n::t(T_DIALOG_TRACK_HINT_1));
        canvas.setCursor(20, 78);
        canvas.print(I18n::t(T_DIALOG_TRACK_HINT_2));

        setUiFont();
        canvas.setTextColor(TFT_DARKGRAY, TFT_WHITE);
        canvas.setCursor(20, 102);
        canvas.print(I18n::t(T_DIALOG_START_HINT));
      } else { // INPUT_RENAME_KML
        setUiFont();
        canvas.setTextColor(TFT_DARKGREEN, TFT_WHITE);
        canvas.setCursor(20, 64);
        canvas.print(I18n::t(T_DIALOG_RENAME_HINT_1));
        canvas.setCursor(20, 78);
        canvas.print(I18n::t(T_DIALOG_RENAME_HINT_2));

        setUiFont();
        canvas.setTextColor(TFT_DARKGRAY, TFT_WHITE);
        canvas.setCursor(20, 102);
        canvas.print(I18n::t(T_DIALOG_RENAME_HINT_3));
      }
    }

    pushCanvasToDisplay();
  } else {
    inputDialogOpen = false;
    currentInputType = INPUT_NONE;
    openMenu = false;
    IME::getInstance().setActive(false);
    // 如果是从文件列表打开的重命名，退出时重绘文件列表
    if (fileSelectionMenuOpen) {
      menuJustOpened = true;
      lastFileMenuActionTime = millis();
      drawFileSelectionMenu();
    } else {
      renderMap();
      pushCanvasToDisplay();
    }
  }
}

void drawWaypointInputDialog(bool should_I) {
  if (should_I) {
    openTextInputDialog(INPUT_WAYPOINT_POI, "Insert Waypoint (POI)", "");
  } else {
    drawTextInputDialog(false);
  }
}

void showGPSNoFixAlert() {
  gpsNoFixAlertVisible = true;
  
  // 绘制提示信息框
  canvas.fillRect(40, 48, SCREEN_WIDTH - 80, 44, TFT_WHITE);
  canvas.drawRect(40, 48, SCREEN_WIDTH - 80, 44, TFT_BLACK);
  setUiFont();
  canvas.setTextColor(TFT_BLACK, TFT_WHITE);
  canvas.setTextSize(1);
  
  // 显示提示信息
  canvas.setCursor(48, 62);
  canvas.println(I18n::t(T_ALERT_GPS_NO_FIX_1));
  canvas.setCursor(SCREEN_WIDTH - 65, 78);
  canvas.setTextColor(TFT_WHITE , TFT_BLACK);
  canvas.println("ok");
  
  pushCanvasToDisplay();
}

void showKMLFullAlert() {
  kmlFullAlertVisible = true;
  
  // 绘制提示信息框 (参考 GPS no fix 样式)
  canvas.fillRect(30, 42, SCREEN_WIDTH - 60, 52, TFT_WHITE);
  canvas.drawRect(30, 42, SCREEN_WIDTH - 60, 52, TFT_BLACK);
  setUiFont();
  canvas.setTextColor(TFT_BLACK, TFT_WHITE);
  canvas.setTextSize(1);
  
  // 显示提示信息
  canvas.setCursor(38, 52);
  canvas.println(I18n::t(T_ALERT_KML_LIMIT_1));
  canvas.setCursor(38, 66);
  canvas.println(I18n::t(T_ALERT_KML_LIMIT_2));
  
  canvas.setCursor(SCREEN_WIDTH - 55, 80);
  canvas.setTextColor(TFT_WHITE , TFT_BLACK);
  canvas.println("ok");
  
  pushCanvasToDisplay();
}

void showNotTrackingAlert() {
  notTrackingAlertVisible = true;
  
  // 绘制提示信息框 (参考 GPS no fix 样式)
  canvas.fillRect(30, 42, SCREEN_WIDTH - 60, 52, TFT_WHITE);
  canvas.drawRect(30, 42, SCREEN_WIDTH - 60, 52, TFT_BLACK);
  setUiFont();
  canvas.setTextColor(TFT_BLACK, TFT_WHITE);
  canvas.setTextSize(1);
  
  // 显示提示信息
  canvas.setCursor(38, 52);
  canvas.println(I18n::t(T_ALERT_NOT_TRACKING_1));
  canvas.setCursor(38, 66);
  canvas.println(I18n::t(T_ALERT_NOT_TRACKING_2));
  
  canvas.setCursor(SCREEN_WIDTH - 55, 80);
  canvas.setTextColor(TFT_WHITE, TFT_BLACK);
  canvas.println("ok");
  
  pushCanvasToDisplay();
}

void drawHikePodHelpMenu(bool should_I) {
  if (should_I == true) {
    openMenu = true;
    helpMenuVisible = true;
    
    // 绘制帮助菜单边框，风格与c设置菜单统一
    canvas.fillRect(10, 10, SCREEN_WIDTH - 20, SCREEN_HEIGHT - 20, TFT_WHITE);
    canvas.drawRect(10, 10, SCREEN_WIDTH - 20, SCREEN_HEIGHT - 20, TFT_BLACK);
    
    // 显示帮助标题（统一在边框内 (20, 18) 居左对齐）
    setUiFont();
    canvas.setTextColor(TFT_BLUE, TFT_WHITE);
    canvas.setTextSize(1);
    canvas.setCursor(20, 18);
    canvas.print(I18n::t(T_HELP_TITLE));
    
    struct HelpItem {
      const char* key;
      const char* desc;
    };
    
    const HelpItem leftCol[] = {
      {"[h]", I18n::t(T_HELP_THIS)},
      {"[c]", I18n::t(T_HELP_SETTINGS)},
      {"[v]", I18n::t(T_HELP_VIEW)},
      {"[Spc]", I18n::t(T_HELP_LOCK)},
      {"[t]", I18n::t(T_HELP_TRACK)},
      {"[i]", I18n::t(T_HELP_INSERT_POI)},
      {"[s]", I18n::t(T_HELP_TOGGLE_GPS)}
    };
    
    const HelpItem rightCol[] = {
      {"[u]", I18n::t(T_HELP_USB_DISK)},
      {"[w]", I18n::t(T_HELP_WIFI)},
      {"[+/-]", I18n::t(T_HELP_ZOOM)},
      {"[[/]]", I18n::t(T_HELP_VERT_SCALE)},
      {"[`]", I18n::t(T_HELP_DEBUG)},
      {"[Arr]", I18n::t(T_HELP_PAN)}
    };
    
    // 中间纵向浅灰分割线
    canvas.drawFastVLine(120, 30, 92, TFT_LIGHTGRAY);
    
    int yStart = 31;
    int yStep = 13;
    
    // 绘制左列
    for (int i = 0; i < 7; i++) {
      int y = yStart + i * yStep;
      canvas.setTextColor(TFT_BLUE, TFT_WHITE);
      canvas.setCursor(18, y);
      canvas.print(leftCol[i].key);
      canvas.setTextColor(TFT_BLACK, TFT_WHITE);
      canvas.setCursor(54, y);
      canvas.print(leftCol[i].desc);
    }
    
    // 绘制右列
    for (int i = 0; i < 6; i++) {
      int y = yStart + i * yStep;
      canvas.setTextColor(TFT_BLUE, TFT_WHITE);
      canvas.setCursor(124, y);
      canvas.print(rightCol[i].key);
      canvas.setTextColor(TFT_BLACK, TFT_WHITE);
      canvas.setCursor(160, y);
      canvas.print(rightCol[i].desc);
    }
    
    pushCanvasToDisplay();
  } else {
    openMenu = false;
    helpMenuVisible = false;
    // 重新渲染界面
    renderMap();
    pushCanvasToDisplay();
  }
}

void drawSettingsMenu(bool should_I) {
  if (should_I == true) {
    openMenu = true;
    settingsMenuOpen = true;

    // 自动修正视口偏移，确保选中项在可视区域内
    if (settingsMenuSelection < settingsMenuScrollOffset) {
      settingsMenuScrollOffset = settingsMenuSelection;
    } else if (settingsMenuSelection >= settingsMenuScrollOffset + SETTINGS_VISIBLE_ITEMS) {
      settingsMenuScrollOffset = settingsMenuSelection - SETTINGS_VISIBLE_ITEMS + 1;
    }
    if (settingsMenuScrollOffset < 0) settingsMenuScrollOffset = 0;
    if (settingsMenuScrollOffset > SETTINGS_MENU_OPTIONS - SETTINGS_VISIBLE_ITEMS) {
      settingsMenuScrollOffset = max(0, SETTINGS_MENU_OPTIONS - SETTINGS_VISIBLE_ITEMS);
    }

    // 白色背景与外框 (扩大至 224x123，留出充足内边距)
    canvas.fillRect(8, 6, SCREEN_WIDTH - 16, SCREEN_HEIGHT - 12, TFT_WHITE);
    canvas.drawRect(8, 6, SCREEN_WIDTH - 16, SCREEN_HEIGHT - 12, TFT_BLACK);
    
    // 显示标题栏 (下移至 y=13，与顶边留出安全内边距)
    setUiFont();
    canvas.setTextColor(TFT_BLUE, TFT_WHITE);
    canvas.setCursor(16, 13);
    canvas.print(I18n::t(T_SETTINGS_TITLE));
    canvas.drawFastHLine(10, 27, 220, 0xD6BA); // 标题分割线
    
    // 绘制可视选项 (SETTINGS_VISIBLE_ITEMS 项)
    const int itemStartY = 30;
    const int itemHeight = 13;
    for (int i = 0; i < SETTINGS_VISIBLE_ITEMS; i++) {
      int itemIdx = settingsMenuScrollOffset + i;
      if (itemIdx >= SETTINGS_MENU_OPTIONS) break;
      int curY = itemStartY + i * itemHeight;
      bool isSelected = (settingsMenuSelection == itemIdx);

      setUiFont();
      canvas.setTextColor(isSelected ? TFT_BLUE : TFT_BLACK, TFT_WHITE);
      canvas.setCursor(16, curY);

      switch (itemIdx) {
        case 0: // 选择 KML 文件
          canvas.print(I18n::t(T_SETTINGS_SELECT_KML));
          break;
        case 1: // 屏幕亮度
          canvas.print(I18n::t(T_SETTINGS_BRIGHTNESS));
          canvas.setTextColor(TFT_BLACK, TFT_WHITE);
          canvas.print(String(screenBrightness));
          break;
        case 2: // 屏幕超时时间
          canvas.print(I18n::t(T_SETTINGS_TIMEOUT));
          canvas.setTextColor(TFT_BLACK, TFT_WHITE);
          if (SCREEN_TIMEOUT == 0) {
            canvas.print(I18n::t(T_SETTINGS_TIMEOUT_NEVER));
          } else if (SCREEN_TIMEOUT < 60000) {
            canvas.print(String(SCREEN_TIMEOUT / 1000) + "s");
          } else {
            int mins = SCREEN_TIMEOUT / 60000;
            int secs = (SCREEN_TIMEOUT % 60000) / 1000;
            if (secs == 0) {
              canvas.print(String(mins) + "m");
            } else {
              canvas.print(String(mins) + "m " + String(secs) + "s");
            }
          }
          break;
        case 3: // 正常 GPS 更新频率
          canvas.print(I18n::t(T_SETTINGS_GPS_INT));
          canvas.setTextColor(TFT_BLACK, TFT_WHITE);
          canvas.print(String(GPS_UPDATE_INTERVAL_NORMAL / 1000) + "s");
          break;
        case 4: // 息屏 GPS 更新频率
          canvas.print(I18n::t(T_SETTINGS_SCROFF_GPS));
          canvas.setTextColor(TFT_BLACK, TFT_WHITE);
          canvas.print(String(GPS_UPDATE_INTERVAL_SCREEN_OFF / 1000) + "s");
          break;
        case 5: // 关键点显示模式
          canvas.print(I18n::t(T_SETTINGS_SHOW_POIS));
          canvas.setTextColor(TFT_BLACK, TFT_WHITE);
          if (showPOIsMode == 0) canvas.print("OFF");
          else if (showPOIsMode == 1) canvas.print("ON");
          else canvas.print("AUTO");
          break;
        case 6: // GPS 模块设置
          canvas.print(I18n::t(T_SETTINGS_GPS_MODULE));
          canvas.setTextColor(TFT_BLACK, TFT_WHITE);
          if (currentGpsModule == GPS_MOD_CAP_LORA1262) canvas.print("LoRa-1262");
          else if (currentGpsModule == GPS_MOD_UNIT_V11) canvas.print("GPS v1.1");
          else canvas.print("Custom");
          break;
        case 7: // 语言设置
          canvas.print(I18n::t(T_SETTINGS_LANGUAGE));
          canvas.setTextColor(TFT_BLACK, TFT_WHITE);
          canvas.print(I18n::getInstance().isChinese() ? I18n::t(T_LANG_NAME_ZH) : I18n::t(T_LANG_NAME_EN));
          break;
      }
    }

    // 绘制右侧滚动条
    const int trackX = 222;
    const int trackY = 30;
    const int trackW = 3;
    const int trackH = 50;
    // 轨道背景槽
    canvas.fillRoundRect(trackX, trackY, trackW, trackH, 1, 0xDEFB);
    // 滑块
    int maxOffset = SETTINGS_MENU_OPTIONS - SETTINGS_VISIBLE_ITEMS;
    int thumbH = (trackH * SETTINGS_VISIBLE_ITEMS) / SETTINGS_MENU_OPTIONS;
    int thumbY = trackY;
    if (maxOffset > 0) {
      thumbY = trackY + ((trackH - thumbH) * settingsMenuScrollOffset) / maxOffset;
    }
    canvas.fillRoundRect(trackX, thumbY, trackW, thumbH, 1, TFT_BLUE);

    // 分割线 (菜单列表与电量图表之间)
    canvas.drawFastHLine(10, 83, 220, 0xEF7D);

    // 绘制电量消耗曲线
    if (batteryHistory.size() >= 1) {
      // 绘制前先获取最新统一实时电量，并同步至折线图终点
      int currentRealBattery = getSystemBatteryLevel();
      batteryHistory.back() = currentRealBattery;

      setUiFont();
      canvas.setTextColor(TFT_BLUE, TFT_WHITE);
      canvas.setCursor(16, 85);
      canvas.print(I18n::t(T_SETTINGS_BATTERY_TITLE));
      
      // 电量曲线配置
      const int CHART_HEIGHT = 18;
      const int CHART_WIDTH = SCREEN_WIDTH - 64; // 为左右两侧文字留出空间
      const int CHART_X = 40;
      const int CHART_Y = 98;
      
      // 计算电量范围
      int minBattery = 100;
      int maxBattery = 0;
      for (int bat : batteryHistory) {
        if (bat < minBattery) minBattery = bat;
        if (bat > maxBattery) maxBattery = bat;
      }
      
      int batteryRange = maxBattery - minBattery;
      if (batteryRange < 10) {
        minBattery = max(0, minBattery - 5);
        maxBattery = min(100, maxBattery + 5);
        batteryRange = 10;
      } else {
        minBattery = max(0, static_cast<int>(minBattery - batteryRange * 0.15));
        maxBattery = min(100, static_cast<int>(maxBattery + batteryRange * 0.15));
        batteryRange = maxBattery - minBattery;
      }
      
      if (batteryRange < 10) {
        batteryRange = 10;
        if (minBattery == maxBattery) {
          minBattery = max(0, minBattery - 5);
          maxBattery = min(100, maxBattery + 5);
        }
      }
      
      // 绘制电量折线
      int lastX = -1;
      int lastY = -1;
      int lastBattery = -1;
      
      for (size_t i = 0; i < batteryHistory.size(); i++) {
        int battery = batteryHistory[i];
        int x = CHART_X + 5 + (int)((double)i / (MAX_BATTERY_HISTORY - 1) * (CHART_WIDTH - 10));
        int batY = CHART_Y + CHART_HEIGHT - 5 - (int)((battery - minBattery) / (double)batteryRange * (CHART_HEIGHT - 10));
        
        if (batteryHistory.size() > 1 && lastX != -1 && lastY != -1) {
          int avgBattery = (lastBattery + battery) / 2;
          uint16_t lineColor = (avgBattery >= 20) ? TFT_BLUE : TFT_RED;
          canvas.drawLine(lastX, lastY, x, batY, lineColor);
        }
        
        lastX = x;
        lastY = batY;
        lastBattery = battery;
      }
      
      // 在曲线最左侧显示开始值
      if (batteryHistory.size() >= 1) {
        int startBattery = batteryHistory[0];
        int startX = CHART_X + 5;
        int startY = CHART_Y + CHART_HEIGHT - 5 - (int)((startBattery - minBattery) / (double)batteryRange * (CHART_HEIGHT - 10));
        canvas.setFont(&fonts::Font0);
        canvas.setTextSize(1);
        canvas.setTextColor(TFT_BLACK, TFT_WHITE);
        canvas.setCursor(startX - 26, startY - 4);
        canvas.print(String(startBattery) + "%");
      }
      
      // 在曲线最右侧显示当前值
      if (batteryHistory.size() >= 1) {
        int currentBattery = currentRealBattery;
        int currentX = CHART_X + 5 + (int)((double)(batteryHistory.size() - 1) / (MAX_BATTERY_HISTORY - 1) * (CHART_WIDTH - 10));
        int currentY = CHART_Y + CHART_HEIGHT - 5 - (int)((currentBattery - minBattery) / (double)batteryRange * (CHART_HEIGHT - 10));
        canvas.setFont(&fonts::Font0);
        canvas.setTextSize(1);
        canvas.setTextColor(TFT_BLACK, TFT_WHITE);
        canvas.setCursor(currentX + 4, currentY - 4);
        canvas.print(String(currentBattery) + "%");
      }
    }
    
    pushCanvasToDisplay();  // 推送至屏幕
  } else {
    openMenu = false;
    settingsMenuOpen = false;
    // 渲染界面，传递内存池信息以绘制完整路径和已记录的轨迹
    renderMap();
    pushCanvasToDisplay();  // 推送至屏幕
  }
}

void drawModuleBitmap(int dstX, int dstY, int dstW, int dstH, const uint16_t* srcData, int srcW = 120, int srcH = 120) {
  for (int dy = 0; dy < dstH; dy++) {
    int sy = (dy * srcH) / dstH;
    const uint16_t* row = srcData + sy * srcW;
    for (int dx = 0; dx < dstW; dx++) {
      int sx = (dx * srcW) / dstW;
      canvas.drawPixel(dstX + dx, dstY + dy, row[sx]);
    }
  }
}

void drawGPSModuleSelectionMenu(bool should_I) {
  if (should_I) {
    openMenu = true;
    gpsModuleMenuOpen = true;

    // 1. 全局白底与黑色外单线边框 (8, 6, 224, 123)
    canvas.fillRect(8, 6, SCREEN_WIDTH - 16, SCREEN_HEIGHT - 12, TFT_WHITE);
    canvas.drawRect(8, 6, SCREEN_WIDTH - 16, SCREEN_HEIGHT - 12, TFT_BLACK);

    // 2. 标题
    setUiFont();
    canvas.setTextColor(TFT_BLUE, TFT_WHITE);
    canvas.setTextSize(1);
    canvas.setCursor(14, 11);
    canvas.print(I18n::t(T_GPS_MOD_TITLE));

    canvas.drawFastHLine(10, 24, 220, 0xD6BA); // 标题分割线

    // 3. 左侧图片展示卡片 (x: 12, y: 28, w: 96, h: 96)
    int imgX = 12;
    int imgY = 28;
    int imgW = 96;
    int imgH = 96;
    canvas.drawRect(imgX - 1, imgY - 1, imgW + 2, imgH + 2, TFT_LIGHTGRAY);

    if (gpsModuleMenuSelection == 0) {
      // 绘制 Cap LoRa-1262 硬件实物大图
      drawModuleBitmap(imgX, imgY, imgW, imgH, img_cap_lora1262);
    } else if (gpsModuleMenuSelection == 1) {
      // 绘制 Unit GPS v1.1 硬件实物大图
      drawModuleBitmap(imgX, imgY, imgW, imgH, img_unit_gpsv11);
    } else {
      // 绘制自定义芯片引脚示意图
      canvas.fillRect(imgX, imgY, imgW, imgH, 0xF7BE);
      canvas.drawRect(imgX + 18, imgY + 20, 60, 56, TFT_BLACK);
      canvas.fillRect(imgX + 20, imgY + 22, 56, 52, 0x3186);
      canvas.setTextColor(TFT_WHITE, 0x3186);
      canvas.setFont(&fonts::Font0);
      canvas.setCursor(imgX + 26, imgY + 36);
      canvas.print("CUSTOM");
      canvas.setCursor(imgX + 30, imgY + 48);
      canvas.print("GNSS");
      // 引脚接线示意
      canvas.drawFastHLine(imgX + 4, imgY + 36, 14, TFT_BLACK);
      canvas.drawFastHLine(imgX + 4, imgY + 54, 14, TFT_BLACK);
      canvas.drawFastHLine(imgX + 78, imgY + 36, 14, TFT_BLACK);
      canvas.drawFastHLine(imgX + 78, imgY + 54, 14, TFT_BLACK);
      canvas.setTextColor(TFT_BLACK, 0xF7BE);
      canvas.setCursor(imgX + 5, imgY + 26);
      canvas.print("RX");
      canvas.setCursor(imgX + 5, imgY + 60);
      canvas.print("TX");
    }

    // 4. 右侧选项列表卡片 (x: 113, w: 113)
    struct ModOption {
      const char* name;
      const char* pins;
    };
    ModOption options[3] = {
      {"[1] LoRa-1262", "RX:15 TX:13"},
      {"[2] GPS v1.1", "RX:1  TX:2"},
      {"[3] Custom...", "Manual Pins"}
    };

    int optStartY = 28;
    int optHeight = 31;
    for (int i = 0; i < 3; i++) {
      int curY = optStartY + i * optHeight;
      bool isSelected = (gpsModuleMenuSelection == i);

      if (isSelected) {
        canvas.fillRect(113, curY, 113, 29, 0xE73F); // 优雅高亮淡蓝底
        canvas.drawRect(113, curY, 113, 29, TFT_BLUE);
      } else {
        canvas.drawRect(113, curY, 113, 29, 0xEF7D); // 极淡灰边框
      }

      setUiFont();
      canvas.setTextColor(isSelected ? TFT_BLUE : TFT_BLACK, isSelected ? 0xE73F : TFT_WHITE);
      canvas.setCursor(118, curY + 4);
      canvas.print(options[i].name);

      canvas.setFont(&fonts::Font0);
      canvas.setTextColor(isSelected ? TFT_BLACK : TFT_DARKGRAY, isSelected ? 0xE73F : TFT_WHITE);
      canvas.setCursor(124, curY + 17);
      canvas.print(options[i].pins);
    }

    pushCanvasToDisplay();
  } else {
    gpsModuleMenuOpen = false;
  }
}

void drawGPSModuleDetectedDialog(bool should_I) {
  if (should_I) {
    if (detectedAltModule == -1) return;
    openMenu = true;
    gpsDetectedDialogOpen = true;

    // 1. 白色底卡片与黑色外单线边框 (x: 10, y: 8, w: 220, h: 119)
    canvas.fillRect(10, 8, SCREEN_WIDTH - 20, SCREEN_HEIGHT - 16, TFT_WHITE);
    canvas.drawRect(10, 8, SCREEN_WIDTH - 20, SCREEN_HEIGHT - 16, TFT_BLACK);

    // 2. 标题
    setUiFont();
    canvas.setTextColor(TFT_BLUE, TFT_WHITE);
    canvas.setTextSize(1);
    canvas.setCursor(16, 13);
    canvas.print(I18n::t(T_DIALOG_GPS_DETECTED_TITLE));

    canvas.drawFastHLine(12, 27, 216, 0xD6BA); // 标题分割线

    // 3. 左侧模块实物大图卡片 (x: 16, y: 32, w: 76, h: 76)
    int imgX = 16;
    int imgY = 32;
    int imgW = 76;
    int imgH = 76;
    canvas.drawRect(imgX - 1, imgY - 1, imgW + 2, imgH + 2, TFT_LIGHTGRAY);

    if (detectedAltModule == GPS_MOD_UNIT_V11) {
      drawModuleBitmap(imgX, imgY, imgW, imgH, img_unit_gpsv11);
    } else {
      drawModuleBitmap(imgX, imgY, imgW, imgH, img_cap_lora1262);
    }

    // 4. 右侧模块详细参数与提示
    int rightX = 100;
    
    // 模块名称
    setUiFont();
    canvas.setTextColor(0x0011, TFT_WHITE); // 深蓝色
    canvas.setCursor(rightX, 33);
    canvas.print((detectedAltModule == GPS_MOD_UNIT_V11) ? "Unit GPS v1.1" : "Cap LoRa-1262");

    // 引脚和波特率
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(TFT_DARKGRAY, TFT_WHITE);
    canvas.setCursor(rightX, 48);
    canvas.print((detectedAltModule == GPS_MOD_UNIT_V11) ? "RX:1  TX:2  115200" : "RX:15 TX:13 115200");

    // 提示语句：检测到数据流，是否切换？
    setUiFont();
    canvas.setTextColor(TFT_BLACK, TFT_WHITE);
    canvas.setCursor(rightX, 62);
    canvas.print(I18n::t(T_DIALOG_GPS_DETECTED_PROMPT));

    // 5. 底部操作按钮指引栏
    // [Y/Enter] 确认切换
    canvas.fillRect(rightX - 2, 79, 126, 17, 0xE73F); // 淡蓝微高亮卡片
    canvas.drawRect(rightX - 2, 79, 126, 17, TFT_BLUE);
    canvas.setTextColor(TFT_BLUE, 0xE73F);
    canvas.setCursor(rightX + 4, 82);
    canvas.print(I18n::t(T_DIALOG_GPS_CONFIRM));

    // [N/ESC] 忽略保持
    canvas.fillRect(rightX - 2, 99, 126, 17, 0xF7BE); // 浅灰卡片
    canvas.drawRect(rightX - 2, 99, 126, 17, TFT_LIGHTGRAY);
    canvas.setTextColor(TFT_DARKGRAY, 0xF7BE);
    canvas.setCursor(rightX + 4, 102);
    canvas.print(I18n::t(T_DIALOG_GPS_CANCEL));

    pushCanvasToDisplay();
  } else {
    gpsDetectedDialogOpen = false;
    openMenu = false;
    renderMap();
    pushCanvasToDisplay();
  }
}

void drawPowerSavingInfo(bool should_I) {
  // 保留原函数，暂时不使用
  if (should_I == true) {
    drawSettingsMenu(true);
  } else {
    drawSettingsMenu(false);
  }
}

void renderGPSInfo() {
  // 读取GPS数据
  serialGPSRead();
  
  // 更新屏幕显示
  updateScreen(false);
}

// Cardputer_GPS_Info 核心功能函数
void saveGPSModuleConfig(GPSModuleType mod, int rx, int tx, int baud) {
  if (baud <= 0) baud = 115200;
  currentGpsModule = mod;
  gpsRxPin = rx;
  gpsTxPin = tx;
  gpsBaud = baud;
  Preferences prefs;
  if (prefs.begin("hikepod", false)) {
    prefs.putUChar("gps_mod", (uint8_t)mod);
    prefs.putInt("gps_rx", rx);
    prefs.putInt("gps_tx", tx);
    prefs.putInt("gps_baud", baud);
    prefs.end();
    Serial.printf("[NVS] Saved GPS module %d, RX %d, TX %d, Baud %d\n", mod, rx, tx, baud);
  }
  // 重新初始化 GPS 串口以应用新引脚
  initGPSSerial(false);
  initGPSSerial(true);
  gpsSerial = true;
  gpsSerialState = GPS_ON;
}

// 保存通用设置项（亮度、息屏超时、GPS采样率、关键点显示模式、最近KML文件）
void saveCommonSettings() {
  Preferences prefs;
  if (prefs.begin("hikepod", false)) {
    prefs.putUChar("brightness", (uint8_t)screenBrightness);
    prefs.putULong("scr_timeout", SCREEN_TIMEOUT);
    prefs.putULong("gps_int_norm", GPS_UPDATE_INTERVAL_NORMAL);
    prefs.putULong("gps_int_off", GPS_UPDATE_INTERVAL_SCREEN_OFF);
    prefs.putUChar("show_pois", (uint8_t)showPOIsMode);
    prefs.end();
    Serial.printf("[NVS] Settings saved: brightness=%d, timeout=%lu, gps_norm=%lu, gps_off=%lu, show_pois=%d\n",
                  screenBrightness, SCREEN_TIMEOUT, GPS_UPDATE_INTERVAL_NORMAL, GPS_UPDATE_INTERVAL_SCREEN_OFF, showPOIsMode);
  }
}

// 保存 3D 垂直放大系数
void saveVerticalExaggeration(float v) {
  Preferences prefs;
  if (prefs.begin("hikepod", false)) {
    prefs.putFloat("v_exag", v);
    prefs.end();
    Serial.printf("[NVS] Saved vertical exaggeration: %.1f\n", v);
  }
}

/*    Open or close the GPS UART serial console.
*/
void initGPSSerial(bool should_I) {
  static bool gpsInitialized = false;
  
  if (should_I == true && !gpsInitialized) {
    if (gpsBaud <= 0) gpsBaud = 115200;
    gnssModule.begin(gpsRxPin, gpsTxPin, gpsBaud); // Start GPS UART.
    // 根据当前模式设置 NMEA 精简过滤（常规徒步仅保留 GGA+RMC）
    bool needFullNmea = (currentMode == MODE_GPS_INFO) ||
                        (currentMode == MODE_HIKEPOD && renderEngine.getDebugVisible());
    gnssModule.setNmeaMinimalMode(!needFullNmea);
    gpsInitialized = true;
    // 重新启动搜索模式，使用高刷新率搜星
    isGNSSSearching = true;
    Serial.println("GPS UART initialized, starting search mode");
    // 给GPS模块一些时间初始化
    //delay(1000);
  }
  else if (should_I == false && gpsInitialized) {
    gnssModule.end();
    gpsInitialized = false;
    Serial.println("GPS UART closed");
  }
}

/*    Read the GPS seria and compose the NMEA sentence.
*/
void serialGPSRead() {
  static char nmeaBuf[128];
  static size_t nmeaIdx = 0;
  bool gotValidChar = false;
  GPSState prevState = gpsSerialState;
  
  // 流式非阻塞消费串口 FIFO，每次仅读取当前到达的几个字节，耗时极低 (<10μs)
  while (gnssModule.available()) {
    char c = gnssModule.read();
    if (c != '\r' && c != '\n') gotValidChar = true;
    
    // 同时喂入 TinyGPSPlus 状态机
    gnssModule.feed(c);
    
    if (c == '\n') {
      nmeaBuf[nmeaIdx] = '\0';
      if (nmeaIdx > 0) {
        // 仅在 GPS Info 模式或调试抽屉可见时解析卫星星历，常规徒步模式彻底避免 String 堆分配
        if (currentMode == MODE_GPS_INFO || (currentMode == MODE_HIKEPOD && (renderEngine.getDebugVisible() || renderEngine.getDebugPosition() > -100))) {
          nmeaDispatcher(String(nmeaBuf));
        }
      }
      nmeaIdx = 0;
    } else if (c != '\r') {
      if (nmeaIdx < sizeof(nmeaBuf) - 1) {
        nmeaBuf[nmeaIdx++] = c;
      } else {
        nmeaIdx = 0; // 超长异常句子重置
      }
    }
  }
  
  if (gotValidChar) {
    lastValidGpsMillis = millis();
    gpsSerialState = GPS_ON;
  } else if (gpsSerial && millis() - lastValidGpsMillis > GPS_TIMEOUT) {
    gpsSerialState = GPS_ERR;
  }
  
  if (gpsSerialState != prevState)
    drawStatus();
}

/* 嗅探备选 GPS 模块引脚是否有数据流出
   采用持续非阻塞监听机制：在当前模块Chars RX为0且开启超2秒时，保持Serial2常开监听
   一旦收到有效字符，立即捕获并自动弹出图片确认对话框
*/
void probeAlternateGpsModule() {
  static bool isProbingOpen = false;
  static int currentProbeMod = -1;

  if (!gpsSerial || !gnssModule.isModuleInitialized()) {
    if (isProbingOpen) {
      Serial2.end();
      isProbingOpen = false;
    }
    if (detectedAltModule != -1) {
      detectedAltModule = -1;
      renderEngine.setDetectedAltModule(-1);
    }
    return;
  }

  // 若当前模块已经正常接收到字符，关闭嗅探并重置状态
  if (gnssModule.getGpsChars() > 0) {
    if (isProbingOpen) {
      Serial2.end();
      isProbingOpen = false;
    }
    if (detectedAltModule != -1) {
      detectedAltModule = -1;
      renderEngine.setDetectedAltModule(-1);
    }
    return;
  }

  // 刚开启前2秒留给当前硬件串口建立时间
  if (gnssModule.getSearchDurationMs() < 2000) {
    return;
  }

  // 计算备选模块类型与引脚
  GPSModuleType altMod;
  int altRx = -1, altTx = -1;
  long altBaud = 115200;

  if (currentGpsModule == GPS_MOD_CAP_LORA1262) {
    altMod = GPS_MOD_UNIT_V11;
    altRx = 1;
    altTx = 2;
  } else {
    altMod = GPS_MOD_CAP_LORA1262;
    altRx = 15;
    altTx = 13;
  }

  // 开启持续非阻塞监听
  if (!isProbingOpen || currentProbeMod != (int)altMod) {
    if (isProbingOpen) Serial2.end();
    Serial2.begin(altBaud, SERIAL_8N1, altRx, altTx);
    isProbingOpen = true;
    currentProbeMod = (int)altMod;
    Serial.printf("[GPS Probe] Started continuous listening on alt RX:%d TX:%d (mod %d)...\n", altRx, altTx, (int)altMod);
  }

  // 流式非阻塞消费备选串口 FIFO
  bool foundValidStream = false;
  while (Serial2.available() > 0) {
    char c = Serial2.read();
    if (c == '$' || c == '\n' || c == '\r') {
      foundValidStream = true;
      break;
    }
  }

  if (foundValidStream) {
    detectedAltModule = (int)altMod;
    renderEngine.setDetectedAltModule(detectedAltModule);
    Serial.printf("[GPS Probe] Successfully detected alternate module %d on RX:%d TX:%d!\n", (int)altMod, altRx, altTx);
    
    // 停止嗅探，释放引脚
    Serial2.end();
    isProbingOpen = false;

    // 只要尚未被用户明确忽略且弹窗未打开，立即弹出图片确认对话框！
    if (!gpsDetectedDialogDismissed && !gpsDetectedDialogOpen) {
      drawGPSModuleDetectedDialog(true);
    }
  }
}

/*    Read the NMEA sentence and dispatch to parsers.
*/
void nmeaDispatcher(const String &nmeaLine) {
  if (nmeaSerial)
    Serial.println(nmeaLine);

  // 性能优化：当处于徒步导航主模式且调试抽屉未开启时，无需解析消耗巨大的 GSV/GSA 卫星星历数据
  // 经纬度、速度、航向、海拔等导航核心数据已由 TinyGPSPlus 极速轻量处理
  if (currentMode == MODE_HIKEPOD && !renderEngine.getDebugVisible() && renderEngine.getDebugPosition() <= -100) {
    return;
  }

  // Trim line endings.
  String line = nmeaLine;
  line.trim();
  // Define NMEA handlers.
  struct NMEAHandler { 
    const char* prefix; 
    void (*parser)(const String&); 
  };
  static NMEAHandler handlers[] = {
    {"$GPGSV", parseGSV},
    {"$GLGSV", parseGSV},
    {"$GAGSV", parseGSV},
    {"$BDGSV", parseGSV},
    {"$GBGSV", parseGSV},
    {"$GNGSV", parseGSV},
    {"$GPGSA", parseGSA},
    {"$GLGSA", parseGSA},
    {"$GAGSA", parseGSA},
    {"$BDGSA", parseGSA},
    {"$GBGSA", parseGSA},
    {"$GNGSA", parseGSA}
  };
  // Dispatch to the correct parser.
  for (auto &h : handlers) {
    if (line.startsWith(h.prefix)) {
      h.parser(line);
      break;
    }
  }
}

/*    Parse NMEA 0183 GSA sentence. (GNSS DOP and Active Satellites).
 *     Mode (2D/3D), IDs of used satellites, PDOP/HDOP/VDOP.
*/
void parseGSA(const String &line) {
  int fieldNum = 0, lastIndex = 0;
  for (int i = 0; i <= line.length(); i++) {
    if (i == line.length() || line[i] == ',' || line[i] == '*') {
      String val = line.substring(lastIndex, i);
      lastIndex = i + 1;
      fieldNum++;
      if (fieldNum >= 4 && fieldNum <= 15 && val.length() > 0) {
        int id = val.toInt();
        for (auto &sat : satellites) {
          if (sat.id == id) sat.used = true;
        }
      }
    }
  }
}

/*    Parse NMEA 0183 GSV sentence. (GNSS Satellites in View).
 *     Info on all visible satellites (ID, elevation, azimuth, SNR).
*/
void parseGSV(const String &line) {
  String system;
  if (line.startsWith("$GPGSV")) system = "GPS";
  else if (line.startsWith("$GLGSV")) system = "GLONASS";
  else if (line.startsWith("$GAGSV")) system = "Galileo";
  else if (line.startsWith("$BDGSV") || line.startsWith("$GBGSV")) system = "BeiDou";
  else if (line.startsWith("$GNGSV")) system = "Mixed";
  else return;
  GSVSequenceState* state = getGSVState(system);
  if (!state) return;
  std::vector<String> fields;
  int lastIndex = 0;
  for (int i = 0; i <= line.length(); i++) {
    if (i == line.length() || line[i] == ',' || line[i] == '*') {
      fields.push_back(line.substring(lastIndex, i));
      lastIndex = i + 1;
    }
  }
  if (fields.size() < 4) return;
  int totalMsgs = fields[1].toInt(); 
  int msgNum    = fields[2].toInt();
  if (msgNum == 1 || state->totalMsgs != totalMsgs) {
    state->currentVisible.clear();
    state->totalMsgs = totalMsgs;
  }
  // Pars sats.
  for (size_t i = 4; i + 3 < fields.size(); i += 4) {
    SatData sat;
    sat.system = system;
    sat.id = fields[i].toInt();
    // Inverted BeiDou.
    if (system == "BeiDou") {
      sat.azimuth   = fields[i + 1].toInt();
      sat.elevation = fields[i + 2].toInt();
    } else {
      sat.elevation = fields[i + 1].toInt();
      sat.azimuth   = fields[i + 2].toInt();
    }
    sat.snr = fields[i + 3].toInt();
    sat.used = false;
    storeSatellite(sat);
    state->currentVisible.push_back(sat.id);
  }
  state->lastMsgNum = msgNum;
  if (msgNum == totalMsgs) {
    for (auto &s : satellites) {
      if (s.system == system) {
        s.visible = (std::find(state->currentVisible.begin(),state->currentVisible.end(),s.id) != state->currentVisible.end());
      }
    }
  }
}

/*    Stores GNSS satellite sequence states.
*/
GSVSequenceState* getGSVState(const String& system) {
  for (int i = 0; i < gsvCount; i++) {
    if (gsvStates[i].system == system)
      return &gsvStates[i];
  }
  if (gsvCount < 5) {
    gsvStates[gsvCount].system = system;
    return &gsvStates[gsvCount++];
  }
  return nullptr;
}

/*    Store satellite in a list.
*/
void storeSatellite(const SatData &sat) {
  for (auto &s : satellites) {
    if (s.system == sat.system && s.id == sat.id) {
      s.elevation = sat.elevation;
      s.azimuth   = sat.azimuth;
      s.snr       = sat.snr;
      return;
    }
  }
  satellites.push_back(sat);
}

/*    Manage display elements drawing.
*/
void updateScreen(bool force) {
  static uint32_t lastDisplay = 0;
  if (force || millis() - lastDisplay > 1000) // 1sec update or force it.
  {
    lastDisplay = millis();
    if (openMenu) return;
    if (force) {
      canvas.fillScreen(TFT_BLACK);
      drawHeader();
      drawStatus();
    }
    // Satellites datas.
    drawSatelliteDataTab();
    // Satellites plot.
    drawSkyPlot();
    // 一次性刷新到屏幕，避免闪烁
    pushCanvasToDisplay();
  }
}

/*    Draw the satellites sky plot graph.
*/
void drawSkyPlot() {
  int x = 144;
  int y = 22; // 与数据表对齐
  int w = 96;
  int h = 96; // 8 行 * 12 像素 = 96
  int half_side = h * 0.5;
  int cx = x + half_side;
  int cy = y + half_side;
  int r = half_side;
  canvas.drawRect(x-1, y-1, w+2, h+2, TFT_DARKGREY);
  canvas.fillRect(x, y, w, h, TFT_BLACK);
  // Ref circles.
  canvas.drawCircle(cx, cy, r, TFT_WHITE);
  canvas.drawCircle(cx, cy, r * 0.66, TFT_DARKGREY);
  canvas.drawCircle(cx, cy, r * 0.33, TFT_DARKGREY);
  canvas.drawLine(cx - r, cy, cx + r, cy, TFT_DARKGREY);
  canvas.drawLine(cx, cy - r, cx, cy + r, TFT_DARKGREY);
  // Cardinals label.
  canvas.setTextSize(1);
  canvas.setTextDatum(TL_DATUM);
  canvas.setTextColor(TFT_LIGHTGREY);
  canvas.setCursor(cx - 3, cy - r + 4);  canvas.print("N");
  canvas.setCursor(cx - 3, cy + r - 10); canvas.print("S");
  canvas.setCursor(cx + r - 10, cy - 3); canvas.print("E");
  canvas.setCursor(cx - r + 4, cy - 3);  canvas.print("W");
  
  // Satellites - only draw if there is a valid GPS fix
  if (currentLocation.isValid) {
    for (auto &sat : satellites) {
      float elev = constrain(sat.elevation, 0.0, 90.0);
      float az   = fmod(sat.azimuth + 360.0, 360.0);
      float rad = (90.0 - elev) / 90.0 * r;
      float radAz = radians(az);
      float sx = cx + rad * sin(radAz);
      float sy = cy - rad * cos(radAz);
      uint16_t color = TFT_RED;
      if (sat.used)
        color = TFT_GREEN;
      else if
        (sat.visible) color = TFT_YELLOW;
      canvas.fillCircle(sx, sy, 2, color); // Satellite dot.
      if (!hidePlotId) // Satellite id.
      {
        canvas.setTextSize(0);
        canvas.setTextColor(TFT_BLACK);
        canvas.setCursor(sx + 4, sy - 4);
        canvas.printf("%d", sat.id);
        canvas.setTextColor(color);
        canvas.setCursor(sx + 5, sy - 3);
        canvas.printf("%d", sat.id);
      }
      if (!hidePlotSystem) // Satellite system.
      {
        const char* sys;
        if (sat.system == "GPS") sys = "Gp";
        else if (sat.system == "GLONASS") sys = "Gl";
        else if (sat.system == "Galileo") sys = "Ga";
        else if (sat.system == "BeiDou") sys = "Bd";
        else sys = "?";
        canvas.setTextSize(0);
        canvas.setTextColor(TFT_BLACK);
        canvas.setCursor(sx + 4, sy - 4);
        canvas.printf("%s", sys);
        canvas.setTextColor(color);
        canvas.setCursor(sx + 5, sy - 3);
        canvas.printf("%s", sys);
      }
    }
  }
}

/*    Draw the satellites main data table.
*/
void drawSatelliteDataTab() {
  int x = 1;
  int y = 22; // 从 22 开始 (11 + 11)
  int h = 12; // 行高减小到 12
  // ... [保持原有 labels/values 逻辑]
  const char* c1labels[] = { "Lat", "Lng", "Alt", "Spd", "Crs", "Date", "Time", "HDOP" };
  char c1values[8][20];
  if (currentLocation.isValid) {
    sprintf(c1values[0], "%.6f", currentLocation.latitude);
    sprintf(c1values[1], "%.6f", currentLocation.longitude);
    sprintf(c1values[2], "%.2f", currentLocation.altitude);
    sprintf(c1values[3], "%.1f", gnssModule.getSpeedKmph());
    sprintf(c1values[4], "%.1f", gnssModule.getCourseDeg());
    if (gnssModule.isDateValid()) sprintf(c1values[5], "%02d/%02d/%02d", gnssModule.getLocalDay(), gnssModule.getLocalMonth(), gnssModule.getLocalYear() % 100); else sprintf(c1values[5], "0");
    if (gnssModule.isTimeValid()) sprintf(c1values[6], "%02d:%02d:%02d", gnssModule.getLocalHour(), gnssModule.getLocalMinute(), gnssModule.getLocalSecond()); else sprintf(c1values[6], "0");
    sprintf(c1values[7], "%.1f", gnssModule.getHDOP());
  } else {
    sprintf(c1values[0], "NoFix"); sprintf(c1values[1], "NoFix");
    for(int i=2; i<8; i++) sprintf(c1values[i], "0");
  }

  for (int i = 0; i < 8; i++) {
    canvas.fillRect(x, y, 90, h, TFT_BLACK);
    canvas.drawRect(x, y, 90, h, TFT_DARKGREY);
    canvas.setTextColor(TFT_WHITE);
    canvas.setTextDatum(TL_DATUM);
    canvas.setCursor(x + 4, y + 2); 
    canvas.printf("%s: %s", c1labels[i], c1values[i]);
    y += h; 
  }

  y = 22;
  x = 91;
  const char* c2labels[] = { "Seen", "Wish", "Used", "InFx", "GPS", "Gln", "Gal", "BDo" };
  char c2values[8][12];
  if (currentLocation.isValid) {
    int tAll = satellites.size(), tUsed = 0, tVis = 0, gV = 0, glV = 0, gaV = 0, bdV = 0;
    for (auto &sat : satellites) {
      if (sat.used) tUsed++;
      if (sat.visible) {
        tVis++;
        if (sat.system == "GPS") gV++;
        else if (sat.system == "GLONASS") glV++;
        else if (sat.system == "Galileo") gaV++;
        else if (sat.system == "BeiDou") bdV++;
      }
    }
    sprintf(c2values[0], "%d", tAll); sprintf(c2values[1], "%d", tVis); sprintf(c2values[2], "%d", tUsed);
    sprintf(c2values[3], "%d", gnssModule.getSatelliteCount());
    sprintf(c2values[4], "%d", gV); sprintf(c2values[5], "%d", glV);
    sprintf(c2values[6], "%d", gaV); sprintf(c2values[7], "%d", bdV);
  } else {
    for (int i = 0; i < 8; i++) sprintf(c2values[i], "0");
  }

  for (int i = 0; i < 8; i++) {
    canvas.fillRect(x, y, 53, h, TFT_BLACK);
    canvas.drawRect(x, y, 53, h, TFT_DARKGREY);
    canvas.setTextColor(TFT_WHITE);
    canvas.setTextDatum(TL_DATUM);
    canvas.setCursor(x + 4, y + 2);
    canvas.printf("%s: %s", c2labels[i], c2values[i]);
    y += h;
  }
}

void drawHeader(){
  int w = SCREEN_WIDTH;
  int h = 11; // 压缩到 11
  canvas.fillRect(0, 0, w, h, TFT_GREEN);
  canvas.setTextColor(TFT_BLACK);
  canvas.setTextDatum(MC_DATUM); 
  canvas.setTextSize(1);
  canvas.drawString("-= Cardputer GPS Info =-", w/2, h/2 + 1);
  
  canvas.fillRect(0, h, w, h, TFT_GREEN);
  canvas.drawString("[s]On/Off [c]Config [h]Help [Tab]Mode", w/2, h + h/2 + 1);
}

void drawStatus(){
  int y = 118; // 22 + 96
  int w = SCREEN_WIDTH;
  int h = 11; // 压缩到 11
  char buf[64];
  const char* gpsStr = (gpsSerialState == GPS_ON) ? "On" : (gpsSerialState == GPS_ERR ? "Err" : "Off");
  snprintf(buf, sizeof(buf), "GP:%s Rx:%d Tx:%d Bd:%d", gpsStr, gpsRxPin, gpsTxPin, gpsBaud);
  
  canvas.fillRect(0, y, w, h, TFT_BLACK);
  canvas.drawRect(0, y, w, h, TFT_DARKGREY);
  canvas.setTextColor(TFT_WHITE);
  canvas.setTextDatum(MC_DATUM);
  canvas.setTextSize(1);
  canvas.drawString(buf, w/2, y + h/2 + 1);
}

/*    Handle keyboard data inputs for GPS Info mode.
*/
void handleGPSInfoKeys(bool keyboardChanged, bool keyboardPressed, Keyboard_Class::KeysState keys) {
  // 处理GPS Info模式特定的键盘输入
  if(keyboardChanged) {
    if(keyboardPressed) {
      
      // 处理其他GPS Info模式的按键 (增加 200ms 消抖)
      static unsigned long lastGPSKeyTime = 0;
      const unsigned long GPS_KEY_DEBOUNCE = 200;
      unsigned long currentTime = millis();

      for(auto key : keys.word) {
        if (currentTime - lastGPSKeyTime > GPS_KEY_DEBOUNCE) {
          if (key == 's') {
            gpsSerial = !gpsSerial;
            initGPSSerial(gpsSerial);
            gpsSerialState = gpsSerial ? GPS_ON : GPS_OFF;
            drawStatus();
            lastGPSKeyTime = currentTime;
          }
          else if (key == 'c') {
            configsMenu = !configsMenu; // Invert status.
            drawConfig(configsMenu);
            lastGPSKeyTime = currentTime;
          }
          else if (key == 'h') {
            helpMenu = !helpMenu; // Invert status.
            drawHelp(helpMenu);
            lastGPSKeyTime = currentTime;
          }
          else if (key == 'i') {
            infoMenu = !infoMenu; // Invert status.
            drawInfo(infoMenu);
            lastGPSKeyTime = currentTime;
          }
          else if (key == 'p') {
            hidePlotId = !hidePlotId; // Invert status.
            lastGPSKeyTime = currentTime;
          }
          else if (key == 'o') {
            hidePlotSystem = !hidePlotSystem; // Invert status.
            lastGPSKeyTime = currentTime;
          }
        }
      }
      
      // 检查删除键
      if (keys.del) {
        // 处理删除键的逻辑
      }
      
      // 检查回车键
      if (keys.enter) {
        // 处理回车键的逻辑
      }
    }
  }
}

/*    Draw configuration popup.
*/
void drawConfig(bool should_I) {
  if (should_I == true) {
    openMenu = true;
    configsMenu = true;
    if (gpsSerial) {
      gpsSerial = false;
      initGPSSerial(false);
    }

    // 1. 全局白底与黑色 1 像素外边框 (10, 10, 220, 115)
    canvas.fillRect(10, 10, SCREEN_WIDTH - 20, SCREEN_HEIGHT - 20, TFT_WHITE);
    canvas.drawRect(10, 10, SCREEN_WIDTH - 20, SCREEN_HEIGHT - 20, TFT_BLACK);

    // 2. 标题与操作指南
    setUiFont();
    canvas.setTextColor(TFT_BLUE, TFT_WHITE);
    canvas.setTextSize(1);
    canvas.setCursor(16, 13);
    canvas.print(I18n::t(T_CUSTOM_GPS_TITLE));

    canvas.drawFastHLine(10, 27, 220, 0xD6BA); // 标题分割线

    // 3. 3 项引脚与波特率设置条目
    struct ConfigField {
      const char* label;
      int curVal;
    };
    ConfigField fields[3] = {
      { I18n::t(T_CUSTOM_GPS_RX), gpsRxPin },
      { I18n::t(T_CUSTOM_GPS_TX), gpsTxPin },
      { I18n::t(T_CUSTOM_GPS_BAUD), gpsBaud }
    };

    int startY = 32;
    int rowH = 24;

    for (int i = 0; i < 3; i++) {
      int curY = startY + i * rowH;
      bool isSel = (configsMenuSel == i);

      // 背景与边框
      if (isSel) {
        canvas.fillRect(14, curY, 212, 22, 0xE73F); // 优雅淡蓝选中条
        canvas.drawRect(14, curY, 212, 22, TFT_BLUE);
      } else {
        canvas.drawRect(14, curY, 212, 22, 0xEF7D); // 极淡灰外边框
      }

      // 左侧标签文字
      setUiFont();
      canvas.setTextColor(isSel ? TFT_BLUE : TFT_BLACK, isSel ? 0xE73F : TFT_WHITE);
      canvas.setCursor(20, curY + 5);
      canvas.print(fields[i].label);

      // 右侧数值输入框卡片 (x: 135, y: curY + 2, w: 85, h: 18)
      int boxX = 135;
      int boxY = curY + 2;
      int boxW = 85;
      int boxH = 18;
      canvas.fillRect(boxX, boxY, boxW, boxH, TFT_WHITE);
      canvas.drawRect(boxX, boxY, boxW, boxH, isSel ? TFT_BLUE : TFT_LIGHTGRAY);

      // 显示文本（优先显示临时输入的 configsTmp，若空则显示当前生效值）
      String valStr = configsTmp[i].length() > 0 ? configsTmp[i] : String(fields[i].curVal);
      if (isSel) {
        valStr += "_"; // 光标指示
      }

      canvas.setFont(&fonts::Font0);
      canvas.setTextSize(1);
      canvas.setTextColor(isSel ? TFT_BLUE : TFT_BLACK, TFT_WHITE);
      canvas.setCursor(boxX + 6, boxY + 5);
      canvas.print(valStr);
    }

    // 4. 底部状态与操作说明
    canvas.drawFastHLine(10, 107, 220, 0xEF7D);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(TFT_DARKGRAY, TFT_WHITE);
    canvas.setCursor(14, 112);
    canvas.print("[0-9]Val  [Del]Del  [Enter]OK  [Esc]Back");

    pushCanvasToDisplay();  // 推送至屏幕
  }
  else {
    openMenu = false;
    configsMenu = false;
    
    // 根据当前模式选择正确的更新方式
    if (currentMode == MODE_GPS_INFO) {
      updateScreen(true); // Forced update.
    } else if (currentMode == MODE_HIKEPOD) {
      renderMap();
      M5Cardputer.Display.setBrightness(screenBrightness);
      pushCanvasToDisplay();
    }
  }
}

/*    Draw info popup.
*/
void drawInfo(bool should_I) {
  if (should_I == true) {
    openMenu = true;
    const char* helpText[] = {
      "Cardputer GPS Info",
      "ADV",
      "",
      "Press Tab to switch",
      "back to HikePod mode"
    };
    int count = sizeof(helpText) / sizeof(helpText[0]);
    canvas.fillRect(10, 10, SCREEN_WIDTH - 20, SCREEN_HEIGHT - 20, TFT_BLACK);
    canvas.drawRect(10, 10, SCREEN_WIDTH - 20, SCREEN_HEIGHT - 20, TFT_GREEN);
    canvas.setTextColor(TFT_WHITE, TFT_BLACK);
    canvas.setTextSize(1);
    canvas.setCursor(25, 24);
    int y = 24;
    for (int i = 0; i < count; i++) {
      canvas.setCursor(25, y);
      canvas.println(helpText[i]);
      y += 10;
    }
    pushCanvasToDisplay();  // 推送至屏幕
  } else {
    openMenu = false;
    updateScreen(true); // Forced update.
  }
}

/*    Draw help popup.
*/
void drawHelp(bool should_I) {
  if (should_I == true) {
    openMenu = true;
    const char* helpText[] = {
      "[s] Start/Stop the GPS (serial).",
      "[c] Configuration menu.",
      "[h] Help menu (this).",
      "[i] Info menu.",
      "[p] Show/hide ID on skyplot.",
      "[o] Show/hide System on skyplot.",
      "[Tab] Switch to HikePod mode"
    };
    int count = sizeof(helpText) / sizeof(helpText[0]);
    canvas.fillRect(10, 10, SCREEN_WIDTH - 20, SCREEN_HEIGHT - 20, TFT_BLACK);
    canvas.drawRect(10, 10, SCREEN_WIDTH - 20, SCREEN_HEIGHT - 20, TFT_GREEN);
    canvas.setTextColor(TFT_WHITE, TFT_BLACK);
    canvas.setTextSize(1);
    int y = 19;
    for (int i = 0; i < count; i++) {
      String line = helpText[i];
      int endKey = line.indexOf(']') + 1;
      if (endKey > 0) {
        String key = line.substring(0, endKey);
        String desc = line.substring(endKey);
        canvas.setTextColor(TFT_GREEN, TFT_BLACK);
        canvas.setCursor(20, y);
        canvas.print(key);
        canvas.setTextColor(TFT_WHITE, TFT_BLACK);
        canvas.print(desc);
      } else {
        canvas.setTextColor(TFT_WHITE, TFT_BLACK);
        canvas.setCursor(25, y);
        canvas.print(line);
      }
      y += 10;
    }
    pushCanvasToDisplay();  // 推送至屏幕
  } else {
    openMenu = false;
    updateScreen(true); // Forced update.
  }
}

/*    Handle app functions.
*/
void handleControls(bool keyboardChanged, bool keyboardPressed, Keyboard_Class::KeysState keys) {
  // Check if keyboard has changed state
  if(keyboardChanged) {
    if(keyboardPressed) {
      // 如果检测到新模块确认弹窗打开，全权接管所有按键
      if (gpsDetectedDialogOpen) {
        bool cancelPressed = false;
        bool confirmPressed = false;
        if (keys.del) cancelPressed = true;
        if (keys.enter) confirmPressed = true;

        for (auto key : keys.word) {
          if (key == '`' || key == 'n' || key == 'N') {
            cancelPressed = true;
            break;
          }
          if (key == 'y' || key == 'Y') {
            confirmPressed = true;
            break;
          }
        }

        if (cancelPressed) {
          gpsDetectedDialogDismissed = true;
          drawGPSModuleDetectedDialog(false);
          return;
        }

        if (confirmPressed) {
          GPSModuleType targetMod = (GPSModuleType)detectedAltModule;
          int rx = (targetMod == GPS_MOD_UNIT_V11) ? 1 : 15;
          int tx = (targetMod == GPS_MOD_UNIT_V11) ? 2 : 13;
          saveGPSModuleConfig(targetMod, rx, tx, 115200);
          detectedAltModule = -1;
          renderEngine.setDetectedAltModule(-1);
          gpsDetectedDialogDismissed = true;
          drawGPSModuleDetectedDialog(false);
          showStatusToast(I18n::getInstance().isChinese() ? 
            (targetMod == GPS_MOD_UNIT_V11 ? "已切换至: Unit GPS v1.1" : "已切换至: Cap LoRa-1262") :
            (targetMod == GPS_MOD_UNIT_V11 ? "Switched to: Unit GPS v1.1" : "Switched to: Cap LoRa-1262"));
          return;
        }

        return; // 弹窗开启时屏蔽其他所有按键
      }

      // 如果通用文本输入对话框打开，全权接管所有按键
      if (inputDialogOpen) {
        IME& ime = IME::getInstance();

        // 1. ESC ('`') 退出输入法或取消当前拼写
        bool escPressed = false;
        for (auto key : keys.word) {
          if (key == '`') {
            escPressed = true;
            break;
          }
        }
        if (escPressed) {
          if (ime.active() && ime.composing()) {
            ime.reset();
            drawTextInputDialog(true);
          } else {
            drawTextInputDialog(false);
          }
          return;
        }

        // 2. Tab 键切换中英文输入法
        if (keys.tab) {
          ime.toggle();
          drawTextInputDialog(true);
          return;
        }

        // 3. 退格键 (keys.del)
        if (keys.del) {
          if (ime.active() && ime.composing()) {
            String dummyOut;
            ime.handleKey('\b', dummyOut);
          } else if (inputDialogText.length() > 0) {
            // UTF-8 安全退格
            do {
              inputDialogText.remove(inputDialogText.length() - 1);
            } while (inputDialogText.length() > 0 && 
                     ((uint8_t)inputDialogText[inputDialogText.length() - 1] & 0xC0) == 0x80);
          }
          drawTextInputDialog(true);
          return;
        }

        // 4. 回车键 (keys.enter)
        if (keys.enter) {
          if (ime.active() && ime.composing()) {
            // 正在拼写：首选候选字上屏
            String out;
            ime.handleKey('\n', out);
            if (out.length() > 0) {
              inputDialogText += out;
            }
            drawTextInputDialog(true);
            return;
          } else {
            // 根据当前业务类型执行提交操作
            if (currentInputType == INPUT_WAYPOINT_POI) {
              if (inputDialogText.length() == 0) {
                inputDialogText = I18n::t(T_TOAST_DEFAULT_POI);
              }
              trackingManager.addWaypoint(inputDialogText, currentLocation);
              showStatusToast(String(I18n::t(T_TOAST_MARKED_PREFIX)) + inputDialogText);
              Serial.printf("[POI] Added waypoint: %s at %.6f, %.6f\n",
                            inputDialogText.c_str(), currentLocation.latitude, currentLocation.longitude);
              drawTextInputDialog(false);
            } else if (currentInputType == INPUT_TRACKING_FILENAME) {
              if (inputDialogText.length() == 0) {
                inputDialogText = "Track";
              }
              if (trackingManager.startTracking(inputDialogText)) {
                renderEngine.setTrackingState(true);
                showStatusToast(String(I18n::t(T_TOAST_STARTED_PREFIX)) + inputDialogText);
                Serial.printf("[Tracking] Started tracking: %s\n", inputDialogText.c_str());
                if (gnssModule.isInStandbyMode()) {
                  gnssModule.exitStandbyMode();
                  gnssModule.setStandbyMode(false);
                }
              } else {
                showStatusToast(I18n::t(T_TOAST_START_FAILED));
              }
              drawTextInputDialog(false);
            } else if (currentInputType == INPUT_RENAME_KML) {
              if (inputDialogText.length() == 0) {
                showStatusToast(I18n::t(T_TOAST_NAME_EMPTY));
                drawTextInputDialog(true);
                return;
              }
              String newFileName = inputDialogText;
              if (!newFileName.endsWith(".kml") && !newFileName.endsWith(".KML")) {
                newFileName += ".kml";
              }

              // 清洗路径，规范化为 /HikePod/filename.kml，防止双斜杠导致 SD.rename 失败
              String cleanOld = inputDialogOriginalFile;
              while (cleanOld.startsWith("/")) cleanOld = cleanOld.substring(1);
              if (cleanOld.startsWith("HikePod/")) cleanOld = cleanOld.substring(8);
              while (cleanOld.startsWith("/")) cleanOld = cleanOld.substring(1);

              String cleanNew = newFileName;
              while (cleanNew.startsWith("/")) cleanNew = cleanNew.substring(1);
              if (cleanNew.startsWith("HikePod/")) cleanNew = cleanNew.substring(8);
              while (cleanNew.startsWith("/")) cleanNew = cleanNew.substring(1);

              String oldPath = String("/HikePod/") + cleanOld;
              String newPath = String("/HikePod/") + cleanNew;
              Serial.printf("[File] Rename request: %s -> %s\n", oldPath.c_str(), newPath.c_str());

              if (oldPath != newPath) {
                if (SD.exists(newPath)) {
                  showStatusToast(I18n::t(T_TOAST_FILE_EXISTS));
                } else if (SD.rename(oldPath, newPath)) {
                  showStatusToast(I18n::t(T_TOAST_RENAME_OK));
                  Serial.printf("[File] Renamed %s to %s successfully\n", oldPath.c_str(), newPath.c_str());
                  kmlFileList = listKMLFiles();
                  for (size_t i = 0; i < kmlFileList.size(); i++) {
                    if (kmlFileList[i] == cleanNew) {
                      selectedFileIndex = i;
                      break;
                    }
                  }
                } else {
                  showStatusToast(I18n::t(T_TOAST_RENAME_FAILED));
                  Serial.printf("[File] SD.rename failed from %s to %s!\n", oldPath.c_str(), newPath.c_str());
                }
              }
              menuJustOpened = true;
              lastFileMenuActionTime = millis();
              drawTextInputDialog(false);
              return;
            }
            return;
          }
        }

        // 5. 普通按键输入
        bool needRedraw = false;
        for (auto key : keys.word) {
          if (ime.active()) {
            // 中文模式
            if (!ime.composing() && (key >= '1' && key <= '8') && inputDialogText.length() == 0 && currentInputType == INPUT_WAYPOINT_POI) {
              // 仅在途经点输入且文本为空时按 1-8：快捷词上屏
              const char* quickWords[] = {
                "直行", "左转", "右转", "下坡", "打卡", "营地", "水源", "危险"
              };
              inputDialogText += quickWords[key - '1'];
              needRedraw = true;
            } else {
              String out;
              bool consumed = ime.handleKey(key, out);
              if (out.length() > 0) {
                inputDialogText += out;
                needRedraw = true;
              } else if (consumed) {
                needRedraw = true;
              } else if (!ime.composing() && key >= 32 && key <= 126) {
                inputDialogText += (char)key;
                needRedraw = true;
              }
            }
          } else {
            // 英文模式
            if (key >= '1' && key <= '8' && inputDialogText.length() == 0 && currentInputType == INPUT_WAYPOINT_POI) {
              const char* quickWords[] = {
                "Straight", "Left", "Right", "Down", "CheckIn", "Camp", "Water", "Danger"
              };
              inputDialogText += quickWords[key - '1'];
              needRedraw = true;
            } else if (key >= 32 && key <= 126) {
              inputDialogText += (char)key;
              needRedraw = true;
            }
          }
        }

        if (needRedraw) {
          drawTextInputDialog(true);
        }
        return;
      }

      // 如果 WiFi KML Manager 窗口打开，响应 'w' 或 '`' (Esc) 键退出
      if (httpServerMenuOpen) {
        bool closeWifi = false;
        for (auto key : keys.word) {
          if (key == 'w' || key == '`') {
            closeWifi = true;
            break;
          }
        }
        if (closeWifi) {
          httpServerMenuOpen = false;
          drawHttpServerWindow(false);
          return;
        }
        return; // 如果没按 'w' 或 '`'，直接忽略所有其他按键
      }

      // 如果 GPS 模块选择设置窗口打开
      if (gpsModuleMenuOpen) {
        if (keys.enter) {
          if (gpsModuleMenuSelection == 0) {
            saveGPSModuleConfig(GPS_MOD_CAP_LORA1262, 15, 13, 115200);
            showStatusToast(I18n::t(T_TOAST_GPS_MOD_SAVED));
            drawGPSModuleSelectionMenu(false);
            drawSettingsMenu(true);
            return;
          } else if (gpsModuleMenuSelection == 1) {
            saveGPSModuleConfig(GPS_MOD_UNIT_V11, 1, 2, 115200);
            showStatusToast(I18n::t(T_TOAST_GPS_MOD_SAVED));
            drawGPSModuleSelectionMenu(false);
            drawSettingsMenu(true);
            return;
          } else if (gpsModuleMenuSelection == 2) {
            drawGPSModuleSelectionMenu(false);
            configsMenu = true;
            configsMenuSel = 0;
            configsTmp[0] = String(gpsRxPin);
            configsTmp[1] = String(gpsTxPin);
            configsTmp[2] = String(gpsBaud);
            drawConfig(true);
            return;
          }
        }
        for (auto key : keys.word) {
          if (key == '`') { // Esc 退出返回设置菜单
            drawGPSModuleSelectionMenu(false);
            drawSettingsMenu(true);
            return;
          } else if (key == ';' || key == ',') { // 上 / 左
            gpsModuleMenuSelection = (gpsModuleMenuSelection - 1 + 3) % 3;
            drawGPSModuleSelectionMenu(true);
            return;
          } else if (key == '.' || key == '/') { // 下 / 右
            gpsModuleMenuSelection = (gpsModuleMenuSelection + 1) % 3;
            drawGPSModuleSelectionMenu(true);
            return;
          } else if (key == '1') {
            gpsModuleMenuSelection = 0;
            drawGPSModuleSelectionMenu(true);
            return;
          } else if (key == '2') {
            gpsModuleMenuSelection = 1;
            drawGPSModuleSelectionMenu(true);
            return;
          } else if (key == '3') {
            gpsModuleMenuSelection = 2;
            drawGPSModuleSelectionMenu(true);
            return;
          }
        }
        return; // 拦截其他按键，防止穿透
      }

      // 如果自定义 GPS 模块配置窗口打开 (configsMenu)
      if (configsMenu) {
        // 1. Esc 或 'c' 退出返回上一级 GPS 模块选择菜单
        bool closeConfig = false;
        for (auto key : keys.word) {
          if (key == '`' || key == 'c') {
            closeConfig = true;
            break;
          }
        }
        if (closeConfig) {
          configsTmp[0] = configsTmp[1] = configsTmp[2] = "";
          drawConfig(false);
          drawGPSModuleSelectionMenu(true);
          return;
        }

        // 2. 上下/左右方向键切换选择字段
        for (auto key : keys.word) {
          if (key == ';' || key == ',') { // 上 / 左
            configsMenuSel = (configsMenuSel - 1 + 3) % 3;
            drawConfig(true);
            return;
          } else if (key == '.' || key == '/') { // 下 / 右
            configsMenuSel = (configsMenuSel + 1) % 3;
            drawConfig(true);
            return;
          }
        }

        // 3. 数字输入 0-9
        bool textChanged = false;
        for (auto key : keys.word) {
          if (key >= '0' && key <= '9') {
            if (configsMenuSel < 2 && configsTmp[configsMenuSel].length() < 2) {
              configsTmp[configsMenuSel] += key;
              textChanged = true;
            } else if (configsMenuSel == 2 && configsTmp[configsMenuSel].length() < 7) {
              configsTmp[configsMenuSel] += key;
              textChanged = true;
            }
          }
        }

        // 4. 退格/删除键
        if (keys.del && configsTmp[configsMenuSel].length() > 0) {
          configsTmp[configsMenuSel].remove(configsTmp[configsMenuSel].length() - 1);
          textChanged = true;
        }

        // 5. 回车保存并生效
        if (keys.enter) {
          if (configsTmp[0].length() > 0) gpsRxPin = configsTmp[0].toInt();
          if (configsTmp[1].length() > 0) gpsTxPin = configsTmp[1].toInt();
          if (configsTmp[2].length() > 0) gpsBaud = configsTmp[2].toInt();
          configsTmp[0] = configsTmp[1] = configsTmp[2] = "";
          drawConfig(false);
          saveGPSModuleConfig(GPS_MOD_CUSTOM, gpsRxPin, gpsTxPin, gpsBaud);
          showStatusToast(I18n::t(T_TOAST_GPS_MOD_SAVED));
          drawSettingsMenu(true);
          return;
        }

        if (textChanged) {
          drawConfig(true);
        }
        return; // 拦截其他所有按键，防止穿透
      }

      // 处理提示信息框的关闭
      if (gpsNoFixAlertVisible || kmlFullAlertVisible || notTrackingAlertVisible) {
        bool dismiss = keys.enter;
        for (auto k : keys.word) {
          if (k == '`') dismiss = true;
        }
        if (dismiss) {
          gpsNoFixAlertVisible = false;
          kmlFullAlertVisible = false;
          notTrackingAlertVisible = false;
          // 重新渲染界面
          renderMap();
          pushCanvasToDisplay();
          return;
        }
      }
      
      // Tab 键切换模式功能已隐藏 (GPS 功能已完整融入 HikePod 模式)
      /*
      if (keys.tab) {
        static unsigned long lastTabPress = 0;
        const unsigned long TAB_DEBOUNCE_DELAY = 200;
        
        unsigned long currentTime = millis();
        if (currentTime - lastTabPress > TAB_DEBOUNCE_DELAY) {
          // 切换模式
          currentMode = (currentMode == MODE_HIKEPOD) ? MODE_GPS_INFO : MODE_HIKEPOD;
          modeChanged = true;
          lastTabPress = currentTime;
          Serial.printf("Switched to %s mode\n", currentMode == MODE_HIKEPOD ? "HikePod" : "GPS Info");
          // 清除菜单状态
          openMenu = false;
          helpMenu = false;
          infoMenu = false;
          configsMenu = false;
          fileSelectionMenuOpen = false;
        }
      }
      */
      
      // 如果帮助菜单打开，按 'h' 或 '`' (Esc) 键退出
      if (helpMenuVisible) {
        bool closeHelp = false;
        for (auto key : keys.word) {
          if (key == 'h' || key == '`') {
            closeHelp = true;
            break;
          }
        }
        if (closeHelp) {
          helpMenuVisible = false;
          drawHikePodHelpMenu(false);
          return;
        }
      }

      // 处理“`”键切换调试信息显示/隐藏 (仅在没有任何窗口/菜单打开时响应)
      for(auto key : keys.word) {
        if (key == '`') {
          if (!settingsMenuOpen && !helpMenuVisible && !fileSelectionMenuOpen && 
              !httpServerMenuOpen && !inputDialogOpen && !gpsNoFixAlertVisible && 
              !kmlFullAlertVisible && !notTrackingAlertVisible) {
            static unsigned long lastBacktickPress = 0;
            const unsigned long BACKTICK_DEBOUNCE_DELAY = 200;
            
            unsigned long currentTime = millis();
            if (currentTime - lastBacktickPress > BACKTICK_DEBOUNCE_DELAY) {
              renderEngine.toggleDebugVisibility();
              lastBacktickPress = currentTime;
              Serial.println("Toggled debug info visibility");
            }
          }
        } else if (key == 'h' && currentMode == MODE_HIKEPOD) {
          // 切换帮助菜单 (增加 200ms 消抖)
          static unsigned long lastHPress = 0;
          const unsigned long H_DEBOUNCE_DELAY = 200;
          unsigned long currentTime = millis();
          if (currentTime - lastHPress > H_DEBOUNCE_DELAY) {
            helpMenuVisible = !helpMenuVisible;
            if (helpMenuVisible) {
              drawHikePodHelpMenu(true);
            } else {
              drawHikePodHelpMenu(false);
            }
            lastHPress = currentTime;
          }
        } else if (key == 's' && currentMode == MODE_HIKEPOD) {
          // 切换 GPS 开关 (带 200ms 防抖)
          static unsigned long lastSPress = 0;
          const unsigned long S_DEBOUNCE_DELAY = 200;
          unsigned long currentTime = millis();
          if (currentTime - lastSPress > S_DEBOUNCE_DELAY) {
            if (!settingsMenuOpen && !fileSelectionMenuOpen && !openMenu && !helpMenuVisible && !gpsModuleMenuOpen) {
              gpsSerial = !gpsSerial;
              initGPSSerial(gpsSerial);
              gpsSerialState = gpsSerial ? GPS_ON : GPS_OFF;
              gpsDetectedDialogDismissed = false; // 重启 GPS 时允许再次弹窗提醒
              if (gpsSerial) {
                showStatusToast(I18n::t(T_TOAST_GPS_ON));
              } else {
                showStatusToast(I18n::t(T_TOAST_GPS_OFF));
              }
              renderMap();
              pushCanvasToDisplay();
            }
            lastSPress = currentTime;
          }
        } else if ((key == 'y' || key == 'Y') && currentMode == MODE_HIKEPOD) {
          // 响应调试面板中的备选 GPS 模块自动切换提示，唤出图片确认弹窗
          if (detectedAltModule != -1 && !settingsMenuOpen && !fileSelectionMenuOpen && !openMenu && !helpMenuVisible && !gpsModuleMenuOpen) {
            drawGPSModuleDetectedDialog(true);
          }
        } else if (key == 'v' && currentMode == MODE_HIKEPOD) {
          // 切换视图模式
          static unsigned long lastVPress = 0;
          const unsigned long V_DEBOUNCE_DELAY = 200;
          
          unsigned long currentTime = millis();
          if (currentTime - lastVPress > V_DEBOUNCE_DELAY) {
            currentViewMode = (currentViewMode == MODE_2D) ? MODE_3D : MODE_2D;
            renderEngine.setViewMode(currentViewMode);
            setCpuFrequencyMhz(currentViewMode == MODE_3D ? 240 : 160); // 3D模式240MHz满血性能，2D模式160MHz省电
            viewModeChanged = true;
            lastVPress = currentTime;
            Serial.printf("Switched to %s view mode (%d MHz)\n", currentViewMode == MODE_2D ? "2D" : "3D", getCpuFrequencyMhz());
            // 重新渲染界面
            renderMap();
            // 确保亮度设置生效
            M5Cardputer.Display.setBrightness(screenBrightness);
            pushCanvasToDisplay();
          }
        } else if (key == ']' && currentMode == MODE_HIKEPOD) {
          // 增加垂直放大系数
          static unsigned long lastBracketPress = 0;
          const unsigned long BRACKET_DEBOUNCE_DELAY = 200;
          
          unsigned long currentTime = millis();
          if (currentTime - lastBracketPress > BRACKET_DEBOUNCE_DELAY) {
            renderEngine.increaseVerticalExaggeration();
            saveVerticalExaggeration(renderEngine.getVerticalExaggeration());
            lastBracketPress = currentTime;
            Serial.println("Increased vertical exaggeration");
            // 重新渲染界面
            renderMap();
            pushCanvasToDisplay();
          }
        } else if (key == '[' && currentMode == MODE_HIKEPOD) {
          // 减少垂直放大系数
          static unsigned long lastBracketPress2 = 0;
          const unsigned long BRACKET_DEBOUNCE_DELAY2 = 200;
          
          unsigned long currentTime = millis();
          if (currentTime - lastBracketPress2 > BRACKET_DEBOUNCE_DELAY2) {
            renderEngine.decreaseVerticalExaggeration();
            saveVerticalExaggeration(renderEngine.getVerticalExaggeration());
            lastBracketPress2 = currentTime;
            Serial.println("Decreased vertical exaggeration");
            // 重新渲染界面
            renderMap();
            pushCanvasToDisplay();
          }
        } else if ((key == '=' || key == '+') && !keys.tab && currentMode == MODE_HIKEPOD) {
          // 视图缩放 - 放大 (+25%)，直接响应底层连发实现丝滑线性缩放
          if (currentViewMode == MODE_3D) {
            renderEngine.zoom3D(1.25f);
            Serial.println("3D Zoom in");
            if (renderEngine.isLocationLockedState() && currentLocation.isValid) {
              renderEngine.center3DOnLocation(currentLocation);
            }
          } else if (currentViewMode == MODE_2D) {
            renderEngine.zoom2D(1.25f);
            Serial.println("2D Zoom in");
          }
          renderMap();
          pushCanvasToDisplay();
        } else if ((key == '-' || key == '_') && currentMode == MODE_HIKEPOD) {
          // 视图缩放 - 缩小 (-20%)，直接响应底层连发实现丝滑线性缩放
          if (currentViewMode == MODE_3D) {
            renderEngine.zoom3D(0.8f);
            Serial.println("3D Zoom out");
            if (renderEngine.isLocationLockedState() && currentLocation.isValid) {
              renderEngine.center3DOnLocation(currentLocation);
            }
          } else if (currentViewMode == MODE_2D) {
            renderEngine.zoom2D(0.8f);
            Serial.println("2D Zoom out");
          }
          renderMap();
          pushCanvasToDisplay();
        } else if ((key == 'r' || key == 'R') && currentMode == MODE_HIKEPOD) {
          // 'r' 键切换 3D 旋转中心（起点 / 网格中心）
          if (currentViewMode == MODE_3D) {
            static unsigned long lastRPress = 0;
            const unsigned long R_DEBOUNCE_DELAY = 200;
            
            unsigned long currentTime = millis();
            if (currentTime - lastRPress > R_DEBOUNCE_DELAY) {
              renderEngine.toggleRotationCenter();
              lastRPress = currentTime;
              renderMap();
              pushCanvasToDisplay();
            }
          }
        } else if ((key == ';' || key == '.' || key == ',' || key == '/') && currentMode == MODE_HIKEPOD) {
          // 方向键用于 2D/3D 视图平移（仅当没有菜单打开时）
          if (!settingsMenuOpen && !fileSelectionMenuOpen && !openMenu && !helpMenuVisible) {
            const int PAN_STEP = 15;
            if (currentViewMode == MODE_3D) {
              if (key == ';') { // 上
                renderEngine.pan3D(0, PAN_STEP);
              } else if (key == '.') { // 下
                renderEngine.pan3D(0, -PAN_STEP);
              } else if (key == '/') { // 右
                renderEngine.pan3D(-PAN_STEP, 0);
              } else if (key == ',') { // 左
                renderEngine.pan3D(PAN_STEP, 0);
              }
            } else if (currentViewMode == MODE_2D) {
              if (key == ';') { // 上
                renderEngine.pan2D(0, PAN_STEP);
              } else if (key == '.') { // 下
                renderEngine.pan2D(0, -PAN_STEP);
              } else if (key == ',') { // 左
                renderEngine.pan2D(PAN_STEP, 0);
              } else if (key == '/') { // 右
                renderEngine.pan2D(-PAN_STEP, 0);
              }
            }
            // 手动平移后解除锁定，允许自由浏览
            renderEngine.setLocationLocked(false);
            hasUserPanned = true;

            renderMap();
            pushCanvasToDisplay();
          }
        } else if (key == 'c' && currentMode == MODE_HIKEPOD) {
          // 处理“c”键打开设置菜单 (仅在 HikePod 模式下)
          static unsigned long lastCPress = 0;
          const unsigned long C_DEBOUNCE_DELAY = 200;
          
          unsigned long currentTime = millis();
          if (currentTime - lastCPress > C_DEBOUNCE_DELAY) {
            settingsMenuOpen = !settingsMenuOpen;
            if (settingsMenuOpen) {
              settingsMenuSelection = 0;
              settingsMenuScrollOffset = 0;
              drawSettingsMenu(true);
              Serial.println("Opened settings menu via handleControls");
            } else {
              drawSettingsMenu(false);
              Serial.println("Closed settings menu via handleControls");
            }
            lastCPress = currentTime;
          }
        } else if (key == 'w' && currentMode == MODE_HIKEPOD) {
          // WiFi 热点/HTTP 管理 (添加防抖并修复重复触发 Bug)
          static unsigned long lastWPress = 0;
          const unsigned long W_DEBOUNCE_DELAY = 200;
          
          unsigned long currentTime = millis();
          if (currentTime - lastWPress > W_DEBOUNCE_DELAY) {
            httpServerMenuOpen = !httpServerMenuOpen;
            if (httpServerMenuOpen) {
              initHttpServer();
              drawHttpServerWindow(true);
            } else {
              drawHttpServerWindow(false);
            }
            lastWPress = currentTime;
            Serial.printf("WiFi KML Manager toggled: %s\n", httpServerMenuOpen ? "ON" : "OFF");
          }
        } else if (key == 'u' && currentMode == MODE_HIKEPOD) {
          // USB MSC 文件传输模式 (带 200ms 防抖)
          static unsigned long lastUPress = 0;
          const unsigned long U_DEBOUNCE_DELAY = 200;
          
          unsigned long currentTime = millis();
          if (currentTime - lastUPress > U_DEBOUNCE_DELAY) {
            lastUPress = currentTime;
            enterUsbMscMode();
          }
        } else if (key == 'i' && currentMode == MODE_HIKEPOD) {
          // 插入途经标注点 (POI)
          static unsigned long lastIPress = 0;
          const unsigned long I_DEBOUNCE_DELAY = 250;
          unsigned long currentTime = millis();
          if (currentTime - lastIPress > I_DEBOUNCE_DELAY) {
            lastIPress = currentTime;
            if (trackingManager.isTracking()) {
              openTextInputDialog(INPUT_WAYPOINT_POI, I18n::t(T_DIALOG_POI_TITLE), "");
              Serial.println("[POI] Opened waypoint input dialog");
            } else {
              showNotTrackingAlert();
              Serial.println("[POI] Cannot insert POI: not in tracking mode. Press T first.");
            }
          }
        }
      }
      
      // 处理设置菜单交互
      if (openMenu && settingsMenuOpen) {
        for(auto key : keys.word) {
          if (key == '`') { // Esc 键退出设置菜单
            drawSettingsMenu(false);
            return;
          } else if (key == ';') { // 上箭头
            settingsMenuSelection = (settingsMenuSelection - 1 + SETTINGS_MENU_OPTIONS) % SETTINGS_MENU_OPTIONS;
            drawSettingsMenu(true);
          } else if (key == '.') { // 下箭头
            settingsMenuSelection = (settingsMenuSelection + 1) % SETTINGS_MENU_OPTIONS;
            drawSettingsMenu(true);
          } else if (key == ',') { // 左箭头/减少当前选项值
            switch(settingsMenuSelection) {
                case 1: // Brightness
                  if (screenBrightness >= BRIGHTNESS_MIN + BRIGHTNESS_STEP) {
                    screenBrightness -= BRIGHTNESS_STEP;
                  } else {
                    screenBrightness = BRIGHTNESS_MIN;
                  }
                  M5Cardputer.Display.setBrightness(screenBrightness);
                  saveCommonSettings();
                  break;
                case 2: // Screen Timeout
                  if (SCREEN_TIMEOUT > 0) {
                    SCREEN_TIMEOUT = (SCREEN_TIMEOUT <= 30000) ? 0UL : SCREEN_TIMEOUT - 30000;
                  }
                  saveCommonSettings();
                  break;
                case 3: // 正常GPS更新频率
                  if (GPS_UPDATE_INTERVAL_NORMAL > 500UL) {
                    GPS_UPDATE_INTERVAL_NORMAL = max(GPS_UPDATE_INTERVAL_NORMAL - 1000, 500UL);
                  }
                  saveCommonSettings();
                  break;
                case 4: // 息屏GPS更新频率
                  if (GPS_UPDATE_INTERVAL_SCREEN_OFF > 1000UL) {
                    GPS_UPDATE_INTERVAL_SCREEN_OFF = max(GPS_UPDATE_INTERVAL_SCREEN_OFF - 2000, 1000UL);
                  }
                  saveCommonSettings();
                  break;
                case 5: // Show POIs
                  showPOIsMode = (showPOIsMode - 1 + 3) % 3;
                  saveCommonSettings();
                  break;
                case 6: // GPS Module
                  currentGpsModule = (GPSModuleType)((currentGpsModule - 1 + 3) % 3);
                  if (currentGpsModule == GPS_MOD_CAP_LORA1262) {
                    saveGPSModuleConfig(GPS_MOD_CAP_LORA1262, 15, 13, 115200);
                  } else if (currentGpsModule == GPS_MOD_UNIT_V11) {
                    saveGPSModuleConfig(GPS_MOD_UNIT_V11, 1, 2, 115200);
                  } else {
                    saveGPSModuleConfig(GPS_MOD_CUSTOM, gpsRxPin, gpsTxPin, gpsBaud);
                  }
                  break;
                case 7: // Language (中英切换并保存至 NVS)
                  if (I18n::getInstance().isChinese()) {
                    I18n::getInstance().setLanguage(LANG_EN);
                  } else {
                    I18n::getInstance().setLanguage(LANG_ZH);
                  }
                  break;
            }
            drawSettingsMenu(true);
          } else if (key == '/') { // 右箭头/增加当前选项值
            switch(settingsMenuSelection) {
                case 1: // Brightness
                  if (screenBrightness <= BRIGHTNESS_MAX - BRIGHTNESS_STEP) {
                    screenBrightness += BRIGHTNESS_STEP;
                  } else {
                    screenBrightness = BRIGHTNESS_MAX;
                  }
                  M5Cardputer.Display.setBrightness(screenBrightness);
                  saveCommonSettings();
                  break;
                case 2: // Screen Timeout
                  SCREEN_TIMEOUT = min(SCREEN_TIMEOUT + 30000, 600000UL);
                  saveCommonSettings();
                  break;
                case 3: // 正常GPS更新频率
                  GPS_UPDATE_INTERVAL_NORMAL = min(GPS_UPDATE_INTERVAL_NORMAL + 1000, 10000UL);
                  saveCommonSettings();
                  break;
                case 4: // 息屏GPS更新频率
                  GPS_UPDATE_INTERVAL_SCREEN_OFF = min(GPS_UPDATE_INTERVAL_SCREEN_OFF + 2000, 30000UL);
                  saveCommonSettings();
                  break;
                case 5: // Show POIs
                  showPOIsMode = (showPOIsMode + 1) % 3;
                  saveCommonSettings();
                  break;
                case 6: // GPS Module
                  currentGpsModule = (GPSModuleType)((currentGpsModule + 1) % 3);
                  if (currentGpsModule == GPS_MOD_CAP_LORA1262) {
                    saveGPSModuleConfig(GPS_MOD_CAP_LORA1262, 15, 13, 115200);
                  } else if (currentGpsModule == GPS_MOD_UNIT_V11) {
                    saveGPSModuleConfig(GPS_MOD_UNIT_V11, 1, 2, 115200);
                  } else {
                    saveGPSModuleConfig(GPS_MOD_CUSTOM, gpsRxPin, gpsTxPin, gpsBaud);
                  }
                  break;
                case 7: // Language (中英切换并保存至 NVS)
                  if (I18n::getInstance().isChinese()) {
                    I18n::getInstance().setLanguage(LANG_EN);
                  } else {
                    I18n::getInstance().setLanguage(LANG_ZH);
                  }
                  break;
            }
            drawSettingsMenu(true);
          }
        }
        
        // 处理回车键选中
        if (keys.enter) {
          if (settingsMenuSelection == 0) { // 选择KML文件
            // 关闭设置菜单
            drawSettingsMenu(false);
            // 列出KML文件
            kmlFileList = listKMLFiles();
            
            if (kmlFileList.size() > 0) {
              selectedFileIndex = 0;
              fileSelectionMenuOpen = true;
              keyboardChanged = false;
              keyboardPressed = false;
              delay(100);
              drawFileSelectionMenu();
              Serial.println("Opened file selection menu");
              menuJustOpened = true;
            } else {
              Serial.println("No KML files found in HikePod directory");
              canvas.fillScreen(TFT_BLACK);
              canvas.setTextColor(TFT_RED, TFT_BLACK);
              canvas.setCursor(10, 50);
              canvas.println("No KML files found");
              pushCanvasToDisplay();
              delay(1000);
              renderMap();
              pushCanvasToDisplay();
            }
          } else if (settingsMenuSelection == 5) { // Show POIs
            showPOIsMode = (showPOIsMode + 1) % 3;
            saveCommonSettings();
            drawSettingsMenu(true);
          } else if (settingsMenuSelection == 6) { // GPS 模块选择详细弹窗
            drawSettingsMenu(false);
            gpsModuleMenuSelection = (int)currentGpsModule;
            drawGPSModuleSelectionMenu(true);
          } else if (settingsMenuSelection == 7) { // 语言切换
            if (I18n::getInstance().isChinese()) {
              I18n::getInstance().setLanguage(LANG_EN);
            } else {
              I18n::getInstance().setLanguage(LANG_ZH);
            }
            drawSettingsMenu(true);
          }
        }
      }
    }
  }
}

/*    Handle keyboard data inputs.
*/
void handleKeys(bool keyboardChanged, bool keyboardPressed, Keyboard_Class::KeysState keys) {
  if (configsMenu) {
    if (keyboardChanged) {
      if (keyboardPressed) {
        
        // Check if 'c' or '`' (Esc) key is pressed to close the config menu
        for (auto c : keys.word) {
          if (c == 'c' || c == '`') {
            configsMenu = false;
            if (currentMode == MODE_HIKEPOD) {
              drawSettingsMenu(true);
            } else {
              openMenu = false; // 确保菜单状态被重置
              updateScreen(true);
            }
            return;
          }
        }
        
        // 处理数字输入
        for (auto c : keys.word) {
          // Arrow selection vertical up.
          if (c == ';' || c == '.') {
            configsMenuSel = (configsMenuSel + 1) % 3;
          }
          // Numbers 0-9.
          else if (c >= 48 && c <= 57) {
            configsTmp[configsMenuSel] += c;
          }
        }
        
        // Delete.
        if (keys.del && configsTmp[configsMenuSel].length() > 0) {
          configsTmp[configsMenuSel].remove(configsTmp[configsMenuSel].length() - 1);
        }
        
        // Store.
        if (keys.enter) {
          if (configsTmp[0].length() > 0)
            gpsRxPin = configsTmp[0].toInt();
          if (configsTmp[1].length() > 0)
            gpsTxPin = configsTmp[1].toInt();
          if (configsTmp[2].length() > 0)
            gpsBaud = configsTmp[2].toInt();
          configsTmp[0] = configsTmp[1] = configsTmp[2] = "";
          configsMenu = false;
          openMenu = false; // 确保菜单状态被重置
          saveGPSModuleConfig(GPS_MOD_CUSTOM, gpsRxPin, gpsTxPin, gpsBaud);
          showStatusToast(I18n::t(T_TOAST_GPS_MOD_SAVED));
          if (currentMode == MODE_HIKEPOD) {
            drawSettingsMenu(true);
          } else {
            updateScreen(true);
          }
          return;
        }
        
        drawConfig(true);
      }
    }
  }
}
