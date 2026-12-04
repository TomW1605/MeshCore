#pragma once

#include <helpers/ui/DisplayDriver.h>
#include <helpers/CommonCLI.h>
#include <helpers/SensorManager.h>

// Paged sensor-node UI (SENSOR_PAGED_UI builds); the others use helpers/ui/server

class SensorMesh;
namespace mesh { class MainBoard; }

class UITask {
  DisplayDriver* _display;
  SensorMesh* _mesh;
  SensorManager* _sensors;
  unsigned long _next_read, _next_refresh, _auto_off;
  NodePrefs* _node_prefs;
  char _version_info[32];

  // button state
  bool _btn_down, _long_fired;
  unsigned long _down_at;

  // screens
  uint8_t _page;
  char _alert[24];
  unsigned long _alert_expiry;
  unsigned long _last_push_at;   // millis() of last manual send, 0 = never
  int _last_push_count;

  void renderCurrScreen();
  void renderHeader();
  void renderHomePage();
  void renderSensorsPage();
  void renderGpsPage();
  void renderSendPage();
  void renderAdvertPage();
  void renderAlert();
  void showAlert(const char* text, int duration_millis);
  void onClick();
  void onLongPress();
  void wake();
public:
  UITask(DisplayDriver& display) : _display(&display) { _next_read = _next_refresh = 0; }
  UITask(mesh::MainBoard* board, DisplayDriver* display) : _display(display) { _next_read = _next_refresh = 0; }
  void begin(NodePrefs* node_prefs, const char* build_date, const char* firmware_version, SensorMesh* mesh, SensorManager* sensors);

  void loop();
};
