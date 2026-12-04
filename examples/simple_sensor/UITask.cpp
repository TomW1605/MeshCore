#if SENSOR_PAGED_UI   // the other sensor builds use the shared helpers/ui/server UI
#include "UITask.h"
#include "SensorMesh.h"
#include <Arduino.h>
#include <helpers/CommonCLI.h>
#include <helpers/sensors/LPPDataHelpers.h>

#ifndef USER_BTN_PRESSED
#define USER_BTN_PRESSED LOW
#endif

#define AUTO_OFF_MILLIS      20000  // 20 seconds
#define BOOT_SCREEN_MILLIS   4000   // 4 seconds
#define LONG_PRESS_MILLIS    1000   // hold this long to trigger a screen's action
#define ALERT_MILLIS         1500

#define PRESS_LABEL   "long press"

// Pages, in the order a short press cycles through them
#define PAGE_HOME     0
#define PAGE_SENSORS  1
#define PAGE_GPS      2
#define PAGE_SEND     3
#define PAGE_ADVERT   4
#define NUM_PAGES     5

#define CONTENT_Y     20   // first line below the title bar + page dots
#define LINE_H        10
#define HINT_Y        (64 - 11)

// 'meshcore', 128x13px
static const uint8_t meshcore_logo [] PROGMEM = {
    0x3c, 0x01, 0xe3, 0xff, 0xc7, 0xff, 0x8f, 0x03, 0x87, 0xfe, 0x1f, 0xfe, 0x1f, 0xfe, 0x1f, 0xfe,
    0x3c, 0x03, 0xe3, 0xff, 0xc7, 0xff, 0x8e, 0x03, 0x8f, 0xfe, 0x3f, 0xfe, 0x1f, 0xff, 0x1f, 0xfe,
    0x3e, 0x03, 0xc3, 0xff, 0x8f, 0xff, 0x0e, 0x07, 0x8f, 0xfe, 0x7f, 0xfe, 0x1f, 0xff, 0x1f, 0xfc,
    0x3e, 0x07, 0xc7, 0x80, 0x0e, 0x00, 0x0e, 0x07, 0x9e, 0x00, 0x78, 0x0e, 0x3c, 0x0f, 0x1c, 0x00,
    0x3e, 0x0f, 0xc7, 0x80, 0x1e, 0x00, 0x0e, 0x07, 0x1e, 0x00, 0x70, 0x0e, 0x38, 0x0f, 0x3c, 0x00,
    0x7f, 0x0f, 0xc7, 0xfe, 0x1f, 0xfc, 0x1f, 0xff, 0x1c, 0x00, 0x70, 0x0e, 0x38, 0x0e, 0x3f, 0xf8,
    0x7f, 0x1f, 0xc7, 0xfe, 0x0f, 0xff, 0x1f, 0xff, 0x1c, 0x00, 0xf0, 0x0e, 0x38, 0x0e, 0x3f, 0xf8,
    0x7f, 0x3f, 0xc7, 0xfe, 0x0f, 0xff, 0x1f, 0xff, 0x1c, 0x00, 0xf0, 0x1e, 0x3f, 0xfe, 0x3f, 0xf0,
    0x77, 0x3b, 0x87, 0x00, 0x00, 0x07, 0x1c, 0x0f, 0x3c, 0x00, 0xe0, 0x1c, 0x7f, 0xfc, 0x38, 0x00,
    0x77, 0xfb, 0x8f, 0x00, 0x00, 0x07, 0x1c, 0x0f, 0x3c, 0x00, 0xe0, 0x1c, 0x7f, 0xf8, 0x38, 0x00,
    0x73, 0xf3, 0x8f, 0xff, 0x0f, 0xff, 0x1c, 0x0e, 0x3f, 0xf8, 0xff, 0xfc, 0x70, 0x78, 0x7f, 0xf8,
    0xe3, 0xe3, 0x8f, 0xff, 0x1f, 0xfe, 0x3c, 0x0e, 0x3f, 0xf8, 0xff, 0xfc, 0x70, 0x3c, 0x7f, 0xf8,
    0xe3, 0xe3, 0x8f, 0xff, 0x1f, 0xfc, 0x3c, 0x0e, 0x1f, 0xf8, 0xff, 0xf8, 0x70, 0x3c, 0x7f, 0xf8,
};

// 32x32 advert icon (same as companion_radio/ui-new/icons.h)
static const uint8_t advert_icon[] = {
0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x00, 0x00, 0x30,
0x1C, 0x00, 0x00, 0x38, 0x18, 0x00, 0x00, 0x18, 0x30, 0x00, 0x00, 0x0C,
0x30, 0x60, 0x06, 0x0C, 0x60, 0xE0, 0x07, 0x06, 0x61, 0xC0, 0x03, 0x86,
0xE1, 0x81, 0x81, 0x87, 0xC3, 0x07, 0xE0, 0xC3, 0xC3, 0x0F, 0xF0, 0xC3,
0xC3, 0x0F, 0xF0, 0xC3, 0xC3, 0x0F, 0xF0, 0xC3, 0xC3, 0x0F, 0xF0, 0xC3,
0xC3, 0x07, 0xE0, 0xC3, 0xC1, 0x83, 0xC1, 0x83, 0x61, 0x80, 0x01, 0x86,
0x60, 0xC0, 0x03, 0x06, 0x70, 0xE0, 0x07, 0x0E, 0x30, 0x40, 0x02, 0x0C,
0x38, 0x00, 0x00, 0x1C, 0x18, 0x00, 0x00, 0x18, 0x0C, 0x00, 0x00, 0x30,
0x04, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};

void UITask::begin(NodePrefs* node_prefs, const char* build_date, const char* firmware_version, SensorMesh* mesh, SensorManager* sensors) {
  _btn_down = _long_fired = false;
  _down_at = 0;
  _page = PAGE_HOME;
  _alert[0] = 0;
  _alert_expiry = 0;
  _last_push_at = 0;
  _last_push_count = 0;
  _auto_off = millis() + AUTO_OFF_MILLIS;
  _node_prefs = node_prefs;
  _mesh = mesh;
  _sensors = sensors;
  _display->turnOn();

  // strip off dash and commit hash by changing dash to null terminator
  // e.g: v1.2.3-abcdef -> v1.2.3
  char *version = strdup(firmware_version);
  char *dash = strchr(version, '-');
  if(dash){
    *dash = 0;
  }

  // v1.2.3 (1 Jan 2025)
  snprintf(_version_info, sizeof(_version_info), "%s (%s)", version, build_date);
  free(version);
}

// ---------- LPP helpers (reading the sensor's last telemetry snapshot)

static bool findReading(const uint8_t* buf, uint8_t len, uint8_t channel, uint8_t type, float& value) {
  uint8_t i = 0;
  while (i + 2 < len) {
    uint8_t ch = buf[i++];
    uint8_t t = buf[i++];
    uint8_t sz = LPPData::getDataSize(t);
    if (i + sz > len) break;
    if (ch == channel && t == type) {
      value = LPPData::getFloat(&buf[i], sz, LPPData::getMultiplier(t), LPPData::isSigned(t));
      return true;
    }
    i += sz;
  }
  return false;
}

static void formatReading(char* dest, size_t n, uint8_t type, float v) {
  switch (type) {
    case LPP_TEMPERATURE:         snprintf(dest, n, "Temp %.1fC", v); break;
    case LPP_RELATIVE_HUMIDITY:   snprintf(dest, n, "Hum %.1f%%", v); break;
    case LPP_BAROMETRIC_PRESSURE: snprintf(dest, n, "Pres %.1fhPa", v); break;
    case LPP_VOLTAGE:             snprintf(dest, n, "Volt %.2fV", v); break;
    case LPP_CURRENT:             snprintf(dest, n, "Curr %.3fA", v); break;
    case LPP_POWER:               snprintf(dest, n, "Pwr %.0fW", v); break;
    case LPP_LUMINOSITY:          snprintf(dest, n, "Lux %.0f", v); break;
    case LPP_ALTITUDE:            snprintf(dest, n, "Alt %.0fm", v); break;
    case LPP_DISTANCE:            snprintf(dest, n, "Dist %.3fm", v); break;
    case LPP_CONCENTRATION:       snprintf(dest, n, "%.0fppm", v); break;
    case LPP_PERCENTAGE:          snprintf(dest, n, "%.0f%%", v); break;
    default:                      snprintf(dest, n, "t%d %.2f", type, v); break;
  }
}

static void formatAgo(char* dest, size_t n, unsigned long millis_ago) {
  unsigned long secs = millis_ago / 1000;
  if (secs < 60)        snprintf(dest, n, "%lus ago", secs);
  else if (secs < 3600) snprintf(dest, n, "%lum ago", secs / 60);
  else                  snprintf(dest, n, "%luh ago", secs / 3600);
}

// ---------- screens

// Title bar: node name + battery voltage, then page indicator dots (as in companion UI)
void UITask::renderHeader() {
  char tmp[12];
  _display->setTextSize(1);

  uint8_t len;
  const uint8_t* buf = _mesh->getLastReading(len);
  float batt;
  int batt_w = 0;
  if (findReading(buf, len, TELEM_CHANNEL_SELF, LPP_VOLTAGE, batt)) {
    snprintf(tmp, sizeof(tmp), "%.2fV", batt);
    _display->setColor(UIColor::secondary_txt);
    _display->drawTextRightAlign(_display->width(), 2, tmp);
    batt_w = _display->getTextWidth(tmp) + 4;
  }

  char name[sizeof(_node_prefs->node_name)];
  _display->translateUTF8ToBlocks(name, _node_prefs->node_name, sizeof(name));
  _display->setColor(UIColor::title_txt);
  _display->drawTextEllipsized(0, 2, _display->width() - batt_w, name);

  if (UIColor::title_bkg == UIColor::window_bkg) {
    _display->setColor(UIColor::title_txt);
  } else {
    _display->setColor(UIColor::title_bkg);
  }
  int y = 14;
  int x = _display->width() / 2 - 5 * (NUM_PAGES - 1);
  for (uint8_t i = 0; i < NUM_PAGES; i++, x += 10) {
    if (i == _page) {
      _display->fillRect(x-1, y-1, 4, 4);
    } else {
      _display->fillRect(x, y, 2, 2);
    }
  }
}

void UITask::renderHomePage() {
  char tmp[32];
  uint8_t len;
  const uint8_t* buf = _mesh->getLastReading(len);
  _display->setColor(UIColor::primary_txt);

  float temp;
  _display->setCursor(0, CONTENT_Y);
  if (findReading(buf, len, TELEM_CHANNEL_SELF, LPP_TEMPERATURE, temp)) {
    snprintf(tmp, sizeof(tmp), "MCU temp: %.1fC", temp);
  } else if (len == 0) {
    strcpy(tmp, "Reading sensors...");
  } else {
    tmp[0] = 0;
  }
  _display->print(tmp);

  _display->setCursor(0, CONTENT_Y + LINE_H);
  snprintf(tmp, sizeof(tmp), "Subscribers: %d", _mesh->getActiveSubscriberCount());
  _display->print(tmp);

  _display->setColor(UIColor::secondary_txt);
  _display->setCursor(0, CONTENT_Y + 2*LINE_H + 2);
  snprintf(tmp, sizeof(tmp), "%.3f SF%d", _node_prefs->freq, _node_prefs->sf);
  _display->print(tmp);
  _display->setCursor(0, CONTENT_Y + 3*LINE_H + 2);
  snprintf(tmp, sizeof(tmp), "BW%g CR%d", _node_prefs->bw, _node_prefs->cr);
  _display->print(tmp);
}

void UITask::renderSensorsPage() {
  char tmp[32], val[24];
  uint8_t len;
  const uint8_t* buf = _mesh->getLastReading(len);
  int max_lines = (_display->height() - CONTENT_Y) / LINE_H;
  int lines = 0, hidden = 0;
  _display->setColor(UIColor::primary_txt);

  uint8_t i = 0;
  while (i + 2 < len) {
    uint8_t ch = buf[i++];
    uint8_t t = buf[i++];
    uint8_t sz = LPPData::getDataSize(t);
    if (i + sz > len) break;
    if (ch != TELEM_CHANNEL_SELF && t != LPP_GPS) {   // on-board values are on the home/GPS pages
      if (lines < max_lines - 1) {
        formatReading(val, sizeof(val), t, LPPData::getFloat(&buf[i], sz, LPPData::getMultiplier(t), LPPData::isSigned(t)));
        snprintf(tmp, sizeof(tmp), "%d: %s", ch, val);
        _display->setCursor(0, CONTENT_Y + lines*LINE_H);
        _display->print(tmp);
        lines++;
      } else {
        hidden++;
      }
    }
    i += sz;
  }

  if (lines == 0) {
    _display->drawTextCentered(_display->width() / 2, CONTENT_Y + 6, "No external sensors");
    _display->setColor(UIColor::secondary_txt);
    _display->drawTextCentered(_display->width() / 2, CONTENT_Y + 6 + LINE_H, "(checked at boot)");
  } else if (hidden > 0) {
    _display->setCursor(0, CONTENT_Y + lines*LINE_H);
    snprintf(tmp, sizeof(tmp), "+%d more", hidden);
    _display->print(tmp);
  }
}

void UITask::renderGpsPage() {
  char tmp[32];
  _display->setColor(UIColor::primary_txt);

  LocationProvider* gps = _sensors ? _sensors->getLocationProvider() : NULL;
  if (gps == NULL) {
    _display->drawTextCentered(_display->width() / 2, CONTENT_Y + 6, "No GPS");
    return;
  }
  if (!gps->isGpsOn()) {
    _display->drawTextCentered(_display->width() / 2, CONTENT_Y + 6, "GPS off");
    _display->setColor(UIColor::secondary_txt);
    _display->drawTextCentered(_display->width() / 2, CONTENT_Y + 6 + LINE_H, "CLI: gps on");
    return;
  }
  bool fix = gps->isValid();
  _display->setCursor(0, CONTENT_Y);
  snprintf(tmp, sizeof(tmp), "%s  %ld sats", fix ? "Fix" : (gps->isActive() ? "Searching" : "Asleep"), gps->satellitesCount());   // asleep: periodic GPS between acquisitions
  _display->print(tmp);

  if (!fix && _sensors->node_lat == 0 && _sensors->node_lon == 0) return;   // nothing known yet

  if (!fix) _display->setColor(UIColor::secondary_txt);   // last known position
  _display->setCursor(0, CONTENT_Y + LINE_H);
  snprintf(tmp, sizeof(tmp), "Lat %.5f", _sensors->node_lat);
  _display->print(tmp);
  _display->setCursor(0, CONTENT_Y + 2*LINE_H);
  snprintf(tmp, sizeof(tmp), "Lon %.5f", _sensors->node_lon);
  _display->print(tmp);
  _display->setCursor(0, CONTENT_Y + 3*LINE_H);
  snprintf(tmp, sizeof(tmp), "Alt %.0fm", _sensors->node_altitude);
  _display->print(tmp);
}

void UITask::renderSendPage() {
  char tmp[32], ago[16];
  _display->setColor(UIColor::primary_txt);
  _display->setTextSize(2);
  _display->drawTextCentered(_display->width() / 2, 18, "Send data");   // 18..33
  _display->setTextSize(1);

  int subs = _mesh->getActiveSubscriberCount();
  snprintf(tmp, sizeof(tmp), "%d subscriber%s", subs, subs == 1 ? "" : "s");
  _display->drawTextCentered(_display->width() / 2, 35, tmp);

  _display->setColor(UIColor::secondary_txt);
  if (_last_push_at) {
    formatAgo(ago, sizeof(ago), millis() - _last_push_at);
    snprintf(tmp, sizeof(tmp), "last: %d, %s", _last_push_count, ago);
    _display->drawTextCentered(_display->width() / 2, 45, tmp);
  }
  _display->drawTextCentered(_display->width() / 2, 55, "send: " PRESS_LABEL);
}

void UITask::renderAdvertPage() {
  _display->setColor(UIColor::corp_blue);
  _display->drawXbm((_display->width() - 32) / 2, 18, advert_icon, 32, 32);
  _display->setColor(UIColor::secondary_txt);
  _display->setTextSize(1);
  _display->drawTextCentered(_display->width() / 2, HINT_Y, "advert: " PRESS_LABEL);
}

void UITask::renderAlert() {   // popup box, as in companion UI
  _display->setTextSize(1);
  int y = _display->height() / 3;
  int p = _display->height() / 32;
  _display->setColor(UIColor::popup_bkg);
  _display->fillRect(p, y, _display->width() - p*2, y);
  _display->setColor(UIColor::popup_txt);
  _display->drawRect(p, y, _display->width() - p*2, y);
  _display->drawTextCentered(_display->width() / 2, y + p*3, _alert);
}

void UITask::showAlert(const char* text, int duration_millis) {
  strncpy(_alert, text, sizeof(_alert) - 1);
  _alert[sizeof(_alert) - 1] = 0;
  _alert_expiry = millis() + duration_millis;
}

void UITask::renderCurrScreen() {
  if (millis() < BOOT_SCREEN_MILLIS) { // boot screen
    // meshcore logo
    _display->setColor(UIColor::corp_blue);
    int logoWidth = 128;
    _display->drawXbm((_display->width() - logoWidth) / 2, 3, meshcore_logo, logoWidth, 13);

    // meshcore website
    const char* website = "https://meshcore.io";
    _display->setColor(UIColor::primary_txt);
    _display->setTextSize(1);
    uint16_t websiteWidth = _display->getTextWidth(website);
    _display->setCursor((_display->width() - websiteWidth) / 2, 22);
    _display->print(website);

    // version info
    _display->setTextSize(1);
    uint16_t versionWidth = _display->getTextWidth(_version_info);
    _display->setCursor((_display->width() - versionWidth) / 2, 35);
    _display->print(_version_info);

    // node type
    const char* node_type = "< Sensor >";
    uint16_t typeWidth = _display->getTextWidth(node_type);
    _display->setCursor((_display->width() - typeWidth) / 2, 48);
    _display->print(node_type);
    return;
  }

  renderHeader();
  _display->setTextSize(1);
  switch (_page) {
    case PAGE_SENSORS: renderSensorsPage(); break;
    case PAGE_GPS:     renderGpsPage(); break;
    case PAGE_SEND:    renderSendPage(); break;
    case PAGE_ADVERT:  renderAdvertPage(); break;
    default:           renderHomePage(); break;
  }
  if (millis() < _alert_expiry) renderAlert();
}

// ---------- button: short press = next page, long press = this page's action

void UITask::wake() {
  if (!_display->isOn()) _display->turnOn();
  _auto_off = millis() + AUTO_OFF_MILLIS;   // extend auto-off timer
  _next_refresh = 0;                        // redraw now
}

void UITask::onClick() {
  if (_display->isOn()) {
    _page = (_page + 1) % NUM_PAGES;        // next page (first click only wakes the screen)
  }
  wake();
}

void UITask::onLongPress() {
  if (!_display->isOn()) {   // screen was off: can't see which page we're on, so just wake
    wake();
    return;
  }
  if (_page == PAGE_SEND) {
    int sent = _mesh->pushTelemetryNow();
    _last_push_at = millis();
    _last_push_count = sent;
    if (sent > 0) {
      char tmp[24];
      snprintf(tmp, sizeof(tmp), "Sent to %d sub%s", sent, sent == 1 ? "" : "s");
      showAlert(tmp, ALERT_MILLIS);
    } else {
      showAlert("No subscribers", ALERT_MILLIS);
    }
  } else if (_page == PAGE_ADVERT) {
    _mesh->sendSelfAdvertisement(0, true);  // flood, like the 'advert' CLI command
    showAlert("Advert sent!", ALERT_MILLIS);
  }
  wake();
}

void UITask::loop() {
#ifdef PIN_USER_BTN
  if (millis() >= _next_read) {
    bool pressed = digitalRead(PIN_USER_BTN) == USER_BTN_PRESSED;
    if (pressed && !_btn_down) {            // just pressed
      _btn_down = true;
      _long_fired = false;
      _down_at = millis();
    } else if (pressed && _btn_down) {      // still held
      if (!_long_fired && millis() - _down_at >= LONG_PRESS_MILLIS) {
        _long_fired = true;                 // fire while held, so there's feedback
        onLongPress();
      }
    } else if (!pressed && _btn_down) {     // released
      _btn_down = false;
      if (!_long_fired) onClick();
    }
    _next_read = millis() + 50;  // 20 reads per second
  }
#endif

  if (_display->isOn()) {
    if (millis() >= _next_refresh) {
      _display->startFrame();
      renderCurrScreen();
      _display->endFrame();

      _next_refresh = millis() + 1000;   // refresh every second
      if (_alert_expiry > millis() && _alert_expiry < _next_refresh) {
        _next_refresh = _alert_expiry;   // redraw as soon as the alert is dismissed
      }
    }
    if (millis() > _auto_off) {
      _display->turnOff();
    }
  }
}

#endif
