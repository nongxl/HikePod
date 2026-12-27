#ifndef RENDER_ENGINE_H
#define RENDER_ENGINE_H

#include <vector>
#include "GNSSModule.h"
#include <M5GFX.h>
#include "KMLParser.h"
#include "SatData.h"
#include "I18n.h"

// 缩放级别定义：每个级别对应屏幕宽度覆盖的真实距离（米）
enum MapZoom {
  ZOOM_5M,
  ZOOM_10M,
  ZOOM_50M,
  ZOOM_100M,
  ZOOM_200M,
  ZOOM_400M,
  ZOOM_600M,
  ZOOM_1KM,
  ZOOM_5KM,
  ZOOM_10KM,
  ZOOM_25KM,
  ZOOM_50KM,
  ZOOM_100KM
};

// 视图模式定义
enum ViewMode {
  MODE_2D,         // 2D视图模式
  MODE_3D          // 3D地形模式
};

// 全局统一电量获取接口（单例数据源，带2秒硬件读取缓存）
int getSystemBatteryLevel();

class RenderEngine {
public:
  RenderEngine();
  
  // 初始化渲染引擎
  void begin(int width, int height);
  
  // 设置Canvas用于离屏渲染
  void setCanvas(M5Canvas* canvas);
  
  // 计算边界框
  void calculateBoundingBox(const std::vector<Location>& points);
  
  // 使用内存池计算边界框（更高效，避免复制大量点）
  void calculateBoundingBoxFromPool(const Location* pointPool, int pointCount);
  
  // 设置缩放级别
  void setZoomLevel(int level);
  
  // 获取缩放级别
  int getZoomLevel();
  
  // 设置平移偏移
  void setPanOffset(int x, int y);
  
  // 居中到指定位置
  void centerOnLocation(float lat, float lng);
  
  // 基于中心点缩放
  void zoomAroundPoint(float lat, float lng, int newZoomLevel);
  
  // 2D 连续平滑缩放与平滑平移
  void zoom2D(float factor, float anchorLat = 0.0f, float anchorLng = 0.0f);
  void pan2D(float dx, float dy); // 2D 阻尼平移动画
  bool update2DCameraTransition(); // 2D平滑过渡更新（阻尼缩放与阻尼平移），返回是否有动画正在进行
  
  // 渲染整个界面
  void render(const std::vector<Location>& routePoints, const Location& currentLocation, const std::vector<Location>& trackPoints = std::vector<Location>(), bool sdInitialized = false, bool hasRoute = false, const Location* pointPool = nullptr, int pointCount = 0, const POI* poiPool = nullptr, int poiCount = 0, int showPOIsMode = 0);
  
  // 坐标转换：经纬度到屏幕坐标
  void latLngToScreen(float lat, float lng, int& x, int& y);
  
  // 坐标转换：屏幕坐标到经纬度
  void screenToLatLng(int x, int y, float& lat, float& lng);
  
  // 设置GNSS模块引用
  void setGNSSModule(GNSSModule* gnssModule);
  
  // 设置卫星数据引用（用于调试面板显示Sky Plot）
  void setSatellites(const std::vector<SatData>* sats) { satellitesData = sats; }
  
  // 设置起点坐标
  void setStartPoint(const Location& startPoint);
  
  // 获取平移偏移
  void getPanOffset(int& x, int& y);
  
  // 切换调试信息显示/隐藏
  void toggleDebugVisibility();
  
  // 获取调试信息可见性
  bool getDebugVisible();
  
  // 获取调试信息位置
  int getDebugPosition();
  
  // 更新用户操作状态
  void updateUserAction(bool isUserAction);
  
  // 更新海拔图可见性
  void updateElevationChartVisibility();

  // 检查海拔图是否需要触发重绘（等待3秒后自动弹出或正在执行显隐动画）
  bool needsElevationChartRender() const;
  
  // 自动平移到路径图起点
  void autoPanToStartPoint();
  
  // 自动平移到当前定位点
  void autoPanToCurrentLocation();
  
  // 获取自动平移模式
  int getAutoPanMode();
  
  // 绘制海拔图
  void drawElevationChart(const std::vector<Location>& routePoints, const Location& currentLocation, const Location* pointPool = nullptr, int pointCount = 0);
  
  // 绘制电量信息
  void drawBatteryInfo();
  
  // 绘制屏幕顶部中央时间信息
  void drawTopTimeInfo();
  
  // 使用内存池绘制轨迹（更高效，避免复制大量点）
  void drawRouteFromPool(const Location* pointPool, int pointCount);
  
  // 绘制轨迹线
  void drawTrack(const std::vector<Location>& trackPoints);
  
  // 设置tracking状态
  void setTrackingState(bool isTracking);
  
  // 设置定位点锁定状态
  void setLocationLocked(bool locked);
  
  // 获取定位点锁定状态
  bool isLocationLockedState() const;
  
  // 3D渲染相关方法
  void setViewMode(ViewMode mode);
  void setVerticalExaggeration(float value);
  void setCameraDistance(float distance);
  void setScaleFactor(float scale);
  void setOrientation(float pitchAngle, float rollAngle);
  void setReferenceOrientation(float pitchAngle, float rollAngle);
  void updateCameraOrientation(float currentPitch, float currentRoll, float accelX, float accelY);
  void increaseVerticalExaggeration();
  void decreaseVerticalExaggeration();
  float getVerticalExaggeration() const { return verticalExaggeration; }
  void zoom3D(float factor);  // 3D缩放
  bool update3DCameraTransition(); // 3D相机平滑过渡更新（平移阻尼与平滑缩放），返回是否有动画正在进行
  
  // 3D视图平移
  void pan3D(int dx, int dy);  // 平移3D视图
  void center3DOnLocation(const Location& loc); // 3D视图对齐定位点居中
  
  // 切换旋转中心模式
  void toggleRotationCenter();  // 切换旋转中心：起点/地面网格中心
  
  // 重置3D视图
  void reset3DView();  // 重置3D视图到默认状态
  
  // 3D世界坐标构建（KML加载时调用一次）
  void buildWorldPoints(const Location* pointPool, int pointCount);
  void releaseWorldPoints();
  void invalidateWorldPoints();  // 标记世界坐标需要重新构建
  void autoFitToRoute();       // 自动缩放并居中路径
  
  // 3D渲染核心方法
  void render3D(const std::vector<Location>& routePoints, const Location& currentLocation, const std::vector<Location>& trackPoints = std::vector<Location>(), bool sdInitialized = false, bool hasRoute = false, const Location* pointPool = nullptr, int pointCount = 0, const POI* poiPool = nullptr, int poiCount = 0, int showPOIsMode = 0);
  
  // 备选 GPS 模块嗅探结果存取
  void setDetectedAltModule(int mod) { detectedAltModule = mod; }
  int getDetectedAltModule() const { return detectedAltModule; }
  
private:
  int screenWidth;
  int screenHeight;
  
  // Canvas用于离屏渲染
  M5Canvas* canvas;
  
  // GNSS模块引用
  GNSSModule* gnssModule;
  
  // 边界框（保留用于兼容性，但不再用于坐标转换）
  float minLat, maxLat, minLng, maxLng;
  
  // 统一的地图投影参数
  float viewCenterLat;    // 当前视图中心纬度（度）
  float viewCenterLng;    // 当前视图中心经度（度）
  float pixelsPerMeter;   // 统一缩放参数：每米对应的像素数
  float targetPixelsPerMeter; // 目标缩放比例（平滑阻尼插值）
  float zoomAnchorLat;    // 缩放锚点纬度
  float zoomAnchorLng;    // 缩放锚点经度
  float floatPanX;        // 浮点精度的平移X偏移
  float floatPanY;        // 浮点精度的平移Y偏移
  float targetPanOffsetX; // 目标平移X偏移（阻尼插值平滑）
  float targetPanOffsetY; // 目标平移Y偏移（阻尼插值平滑）
  
  // 缩放和平移
  int zoomLevel;
  int panOffsetX;
  int panOffsetY;
  
  // 起点坐标
  Location startPoint;
  
  // 调试信息显示状态
  bool debugVisible;
  // 调试信息动画位置
  int debugPosition;
  // 卫星数据引用
  const std::vector<SatData>* satellitesData = nullptr;
  
  // 海拔图相关
  bool elevationChartVisible;  // 海拔图是否可见
  int elevationChartY;  // 海拔图Y坐标（用于动画）
  unsigned long lastUserActionTime;  // 最后用户操作时间
  
  // 自动平移相关
  int autoPanMode;  // 自动平移模式：0=无, 1=平移到起点, 2=平移到当前定位点
  bool isAutoPanning;  // 是否正在进行自动平移
  unsigned long autoPanStartTime;  // 自动平移开始时间
  int autoPanStartOffsetX;  // 自动平移开始时的X偏移
  int autoPanStartOffsetY;  // 自动平移开始时的Y偏移
  int autoPanTargetOffsetX;  // 自动平移目标X偏移
  int autoPanTargetOffsetY;  // 自动平移目标Y偏移
  
  // 电量显示相关
  int lastBatteryPercentage;
  unsigned long lastBatteryCheckTime;
  
  // tracking状态
  bool trackingState;
  
  // 定位点锁定状态
  bool isLocationLocked;
  unsigned long lockAnimStartTime;
  
  // Tracking模式动态点计数器
  int trackingDotCounter;
  unsigned long lastDotUpdateTime;
  
  
  // 3D渲染相关
  ViewMode viewMode;         // 当前视图模式
  float verticalExaggeration; // 垂直放大系数
  float cameraDistance;     // 相机距离
  float scaleFactor;        // 缩放因子
  float targetScaleFactor;  // 目标缩放因子（平滑过渡）
  bool userScaleFactor;      // 用户是否手动设置了缩放因子
  float pitch;              // 俯仰角（绕X轴）
  float roll;               // 横滚角（绕Y轴）
  
  // 参考姿态（进入3D模式时的初始姿态）
  bool hasReferenceOrientation;  // 是否已设置参考姿态
  float refPitch;           // 参考俯仰角
  float refRoll;            // 参考横滚角
  
  // 3D 投影角度参数（支持平放与倾斜手持动态过渡）
  float projAlpha;          // 当前投影仰角
  float projGamma;          // 当前投影偏角
  float sinA;               // 投影仰角正弦缓存
  float cosA;               // 投影仰角余弦缓存
  float sinG;               // 投影偏角正弦缓存
  float cosG;               // 投影偏角余弦缓存
  float targetAlpha;        // 目标投影仰角
  float targetGamma;        // 目标投影偏角

  // 平滑过渡的目标姿态
  float targetPitch;        // 目标俯仰角
  float targetRoll;         // 目标横滚角
  bool orientationActive;   // 3D姿态是否正在平滑过渡变化
  
  // 视角平移（基于加速度估算）
  float viewOffsetX;        // 视角X偏移
  float viewOffsetY;        // 视角Y偏移
  float targetViewOffsetX;  // 目标视角X偏移
  float targetViewOffsetY;  // 目标视角Y偏移
  
  // 3D视图平移（用户手动调整或定位对齐跟随）
  float pan3DX;             // 3D视图当前X平移（像素）
  float pan3DY;             // 3D视图当前Y平移（像素）
  float targetPan3DX;       // 3D视图目标X平移（阻尼平滑）
  float targetPan3DY;       // 3D视图目标Y平移（阻尼平滑）
  
  // 旋转中心模式
  bool useCenterRotation;   // true: 以地面网格中心旋转, false: 以起点旋转
  
  // 顶点单次投影变换缓存结构（消除每帧重复变换与多次深度计算）
  struct ProjectedVertex {
    int16_t screenX;
    int16_t screenY;
    float rz;
  };

  // 世界坐标缓存（KML加载时计算一次）
  struct WorldPoint {
    float x;  // 公里
    float y;  // 公里
    float z;  // 公里（已应用垂直放大）
  };
  
  // 线段索引结构（用于深度排序，不复制坐标）
  struct SegmentRef {
    uint16_t i1;     // 起点索引
    uint16_t i2;     // 终点索引
    float depth;     // 平均深度
  };
  struct Range {
    int start;
    int end;
  };
  
  // 进一步降低 3D 视图点数上限，确保线段索引数组（segments）也有空间分配。
  static const int MAX_WORLD_POINTS = 2000;
  
  // 动态分配的世界坐标数组
  WorldPoint* worldPoints;
  int worldPointCount;
  
  // 动态分配的线段索引数组
  SegmentRef* segments;
  int segmentCount;
  
  // 动态分配的顶点投影缓存数组
  ProjectedVertex* projectedVertices;
  
  // 缓存的常量（加载时计算一次）
  float cosLat0;           // cos(lat0)
  float minWorldX, maxWorldX, minWorldY, maxWorldY, minWorldZ, maxWorldZ;  // 世界坐标范围
  
  // 缓存原始数据引用
  const Location* cachedPointPool;
  int cachedPointCount;
  double cachedLat0, cachedLon0, cachedAlt0;
  
  // 地面平面相关
  double routeMinX, routeMaxX, routeMinY, routeMaxY;
  double groundGridSize;
  
  // 计算缩放因子
  double calculateScaleFactor();
  
  // 统一的地图投影方法
  void updatePixelsPerMeter();
  float getPixelsPerMeter();
  void latLngToMeters(float lat, float lng, float& dx, float& dy);
  void metersToScreen(float dx, float dy, int& x, int& y);
  
  // 绘制轨迹
  void drawRoute(const std::vector<Location>& routePoints);
  
  // 绘制当前位置
  void drawCurrentLocation(const Location& location, const std::vector<Location>& routePoints);
  
  // 绘制航向渐变蓝色扇形视野锥
  void drawCourseHeadingCone(int cx, int cy, float courseDeg);
  
  // 绘制坐标信息
  void drawCoordinateInfo(const Location& location);
  
  // 绘制SD卡信息
  void drawSDCardInfo(bool sdInitialized, bool hasRoute, int routePointCount);
  
  // 绘制比例尺
  void drawScaleBar();
  
  // 绘制3D比例尺（横纵十字）
  void draw3DScaleBar();
  
  // 绘制操作提示
  void drawOperationHint();
  
  // 绘制调试信息
  void drawDebugInfo(const Location& currentLocation, int routePointCount, bool sdInitialized = false, bool hasRoute = false, int pointCount = 0);
  
  // 绘制卫星天球图（白底黑线风格）
  void drawSkyPlot(const std::vector<SatData>& satellites, bool isValidFix, int cx, int cy, int r);
  
  // 计算点到线段的最短距离和投影参数
  double distanceToSegment(const Location& point, const Location& p1, const Location& p2, double& t, Location& projection);
  
  // 计算两个点之间的距离（米）
  double calculateDistance(const Location& p1, const Location& p2);
  
  // 找到最近的路线线段并计算进度
  bool findClosestSegment(const Location* pointPool, int pointCount, const Location& currentLocation, double& progress, double& distance);
  
  // 绘制 2D 关键点
  void drawPOIs(const POI* poiPool, int poiCount, bool showNames);
  
  // 3D渲染私有方法
  void draw3DCurrentLocation(const Location& currentLocation);
  void draw3DUIInfo();
  void draw3DGroundPlane(float cosP, float sinP, float cosR, float sinR, float sinA, float cosA, float sinG, float cosG);
  void draw3DVerticalLines(float cosP, float sinP, float cosR, float sinR, float sinA, float cosA, float sinG, float cosG, float minZ, float zRange, float centerX, float centerY);
  void draw3DGroundProjection(float cosP, float sinP, float cosR, float sinR, float sinA, float cosA, float sinG, float cosG, float minZ, float zRange, float centerX, float centerY);
  
  // Douglas-Peucker 路径简化（非递归）
  void simplifyPathDouglasPeucker(WorldPoint* points, int& count, float epsilon);
  
  // 计算点到直线的距离（2D）
  float pointLineDistance(WorldPoint p, WorldPoint a, WorldPoint b);
  // 自动模式下的关键点绘制
  void drawPOIsAuto(const POI* poiPool, int poiCount, const Location& currentLocation, const Location* pointPool, int pointCount);
  
  // POI 进度缓存
  std::vector<double> poiProgressCache;
  const POI* lastPoiPoolPtr = nullptr;
  int lastPoiCount = 0;
  const Location* lastPointPoolPtr = nullptr;
  int lastPointCount = 0;
  int detectedAltModule = -1;
};

#endif // RENDER_ENGINE_H
