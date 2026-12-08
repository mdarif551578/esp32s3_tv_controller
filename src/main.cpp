#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <Preferences.h>
#include <ArduinoJson.h>
#include <IRremoteESP8266.h>
#include <IRrecv.h>
#include <IRsend.h>
#include <IRutils.h>
#include <esp_system.h>
#include <freertos/FreeRTOS.h>
#include <math.h>
#include <stdlib.h>
#include <stdint.h>

// ============================================================
// HARDWARE
// ============================================================

static constexpr uint8_t PIN_IR_RX = 4;
static constexpr uint8_t PIN_IR_TX = 5;
static constexpr uint8_t PIN_SETUP_BUTTON = 0;

static constexpr char AP_PASSWORD[] = "12345678";

static constexpr uint32_t WIFI_RETRY_MS = 10000;
static constexpr uint32_t AP_CHECK_MS = 5000;
// Ad-session controller timing.
static constexpr uint32_t AD_BREAK_GAP_GRACE_MS = 3500;
static constexpr uint32_t AD_SIGNAL_FRESH_MS = 6000;
static constexpr uint32_t AD_SKIP_QUEUE_MAX_AGE_MS = 2500;
static constexpr uint32_t AD_SKIP_RETRY_INTERVAL_MS = 1800;
static constexpr uint8_t AD_SKIP_MAX_ATTEMPTS = 3;
static constexpr uint32_t AD_SEEK_UNKNOWN_GRACE_MS = 3500;
static constexpr float AD_SEEK_TARGET_MARGIN_SECONDS = 1.0f;

// Playback controls are accepted only with a recent position sample.
static constexpr uint32_t PLAYBACK_POSITION_FRESH_MS = 5000;
// Manual controls tolerate slower Lounge event cadence; automatic ad logic
// continues using the shorter PLAYBACK_POSITION_FRESH_MS window.
static constexpr uint32_t PLAYBACK_CONTROL_FRESH_MS = 15000;
static constexpr uint32_t SEEK_QUEUE_MAX_AGE_MS = 12000;
static constexpr uint32_t SEEK_VERIFY_REFRESH_AFTER_MS = 2500;
static constexpr uint32_t SEEK_VERIFY_TIMEOUT_MS = 8000;
static constexpr float SEEK_MAX_ACCUMULATED_DELTA = 300.0f;
static constexpr uint32_t AD_SEEK_QUEUE_MAX_AGE_MS = 5000;

bool autoSkipPending = false;
bool autoAdSeekPending = false;
uint32_t pendingAdSeekInstance = 0;
uint32_t pendingAdSeekQueuedAtMs = 0;
uint32_t lastAdSeekCommandInstance = 0;

// ============================================================
// OBJECTS
// ============================================================

WebServer server(80);
Preferences prefs;

IRrecv irrecv(PIN_IR_RX, 1024, 50, true);
IRsend irsend(PIN_IR_TX);
decode_results irResults;

// ============================================================
// CONFIGURATION
// ============================================================

struct Config {
  String ssid;
  String password;
  String screenId;
  String loungeToken;
  String deviceId;
  String tvName;
  bool autoSkip = true;
};

Config cfg;

// ============================================================
// RUNTIME STATE
// ============================================================

String statusLine = "Booting";
String lastEvent = "None";
String adStatus = "Unknown";
String lastIrCode = "None";

String setupApName;

bool loungeConnected = false;
bool adPlaying = false;
bool adSkipEnabled = false;
bool adSkippable = false;

volatile bool pairRequested = false;
volatile bool skipRequested = false;
volatile bool seekRequested = false;
volatile bool speedRequested = false;
volatile float pendingSeekDelta = 0.0f;
volatile uint32_t seekQueuedAtMs = 0;
volatile uint32_t seekQueuedGeneration = 0;
volatile float requestedPlaybackSpeed = 1.0f;
static portMUX_TYPE playbackControlMux = portMUX_INITIALIZER_UNLOCKED;

// A video generation changes whenever the active video changes or playback
// data is reset. Queued seeks cannot leak onto a different video.
uint32_t playbackGeneration = 1;

// Lounge HTTP 200 means accepted by the service, not necessarily applied by
// the TV. Keep a verification state until a fresh playback sample confirms it.
bool seekVerificationPending = false;
bool seekVerificationRefreshRequested = false;
float seekVerificationTarget = 0.0f;
uint32_t seekVerificationGeneration = 0;
uint32_t seekVerificationStartedAtMs = 0;
uint32_t seekVerificationBaselineSampleId = 0;
String seekResult = "Idle";

// TV connection lifecycle.
// A previously paired TV reconnects automatically after reboot.
// A manual disconnect disables automatic reconnection until requested.
volatile bool tvConnectionEnabled = false;
volatile bool disconnectTvRequested = false;

String pendingPairCode;

volatile bool wifiScanRunning = false;

uint32_t lastWifiRetry = 0;
uint32_t lastSkipMs = 0;

// Station connection state. One attempt is allowed to finish before
// another is started; retries never run continuously.
static constexpr uint32_t WIFI_CONNECT_TIMEOUT_MS = 25000;
static constexpr uint32_t WIFI_RETRY_BACKOFF_MS = 15000;
static constexpr uint32_t WIFI_DIAGNOSTIC_MS = 5000;

bool wifiAttemptActive = false;
uint32_t wifiAttemptStartedAt = 0;
uint32_t wifiNextRetryAt = 0;
uint32_t wifiAttemptNumber = 0;
uint8_t wifiFailureCount = 0;
volatile bool loungeNetworkBusy = false;
uint32_t loungeNextRetryAt = 0;
uint8_t loungeFailureCount = 0;
// millis() resets at reboot, so token age must not be inferred across boots.
static volatile bool loungeTokenRefreshRequired = true;
static uint32_t loungeTokenLastRefreshMs = 0;
uint32_t lastWifiDiagnosticAt = 0;
int lastLoggedWifiStatus = -999;
uint32_t lastApCheck = 0;

bool buttonWasDown = false;
uint32_t buttonDownAt = 0;

long lastEventId = -1;

String sessionId;
String gsessionId;

uint32_t commandOffset = 1;

// Request the current playback state once per Lounge session.
bool nowPlayingRequested = false;


// ============================================================
// LIVE TV PLAYBACK INFORMATION
// ============================================================

String videoId = "";
String playlistId = "";

String playbackStateText = "Unknown";
String videoQuality = "Unknown";
String playbackSpeed = "Unknown";

float playbackCurrentTime = 0.0f;
float playbackDuration = 0.0f;

int playbackState = -1;

bool playbackHasVideo = false;

uint32_t lastPlaybackUpdateMs = 0;
uint32_t lastPlaybackPositionSampleMs = 0;
uint32_t playbackPositionSampleId = 0;
uint32_t lastPlaybackEventMs = 0;

uint32_t totalLoungeEvents = 0;

// Advertisement information
float adCurrentTime = 0.0f;
float adDuration = 0.0f;
String adTitle = "";

// An ad break can contain multiple individual ads. A 1082 event ends the
// current ad; it does not immediately prove that the whole break is over.
bool adBreakActive = false;
bool adEndObserved = false;
bool adSkipStateKnown = false;
bool adSkippableStateKnown = false;
uint32_t adBreakCount = 0;
uint32_t adInstanceId = 0;
uint32_t adInstanceStartedAtMs = 0;
uint32_t adEndedAtMs = 0;
uint32_t adLastSignalAtMs = 0;
uint32_t adBreakStartedAtMs = 0;
uint32_t pendingAutoSkipAdInstance = 0;
uint32_t pendingAutoSkipQueuedAtMs = 0;
uint32_t lastSkipCommandAdInstance = 0;
uint32_t skipAttemptAdInstance = 0;
uint8_t skipAttemptCount = 0;


// ============================================================
// HELPERS
// ============================================================

static String urlEncode(const String &input) {
  static const char hex[] = "0123456789ABCDEF";

  String out;
  out.reserve(input.length() * 3);

  for (size_t i = 0; i < input.length(); ++i) {
    uint8_t c = static_cast<uint8_t>(input[i]);

    if ((c >= 'a' && c <= 'z') ||
        (c >= 'A' && c <= 'Z') ||
        (c >= '0' && c <= '9') ||
        c == '-' || c == '_' || c == '.' || c == '~') {
      out += static_cast<char>(c);
    } else {
      out += '%';
      out += hex[c >> 4];
      out += hex[c & 0x0F];
    }
  }

  return out;
}

static String randomId() {
  uint8_t b[16];
  esp_fill_random(b, sizeof(b));

  b[6] = (b[6] & 0x0F) | 0x40;
  b[8] = (b[8] & 0x3F) | 0x80;

  char out[37];

  snprintf(
    out,
    sizeof(out),
    "%02x%02x%02x%02x-%02x%02x-%02x%02x-%02x%02x-%02x%02x%02x%02x%02x%02x",
    b[0], b[1], b[2], b[3],
    b[4], b[5],
    b[6], b[7],
    b[8], b[9],
    b[10], b[11], b[12], b[13], b[14], b[15]
  );

  return String(out);
}

static float getLivePlaybackPosition();

static void resetPlaybackData();

static void resetLoungeSession() {
  loungeConnected = false;

  sessionId = "";
  gsessionId = "";

  lastEventId = -1;
  commandOffset = 1;

  nowPlayingRequested = false;

  adPlaying = false;
  adSkipEnabled = false;
  adSkippable = false;
  adStatus = "Unknown";
  autoSkipPending = false;
  autoAdSeekPending = false;
  pendingAdSeekInstance = 0;
  pendingAdSeekQueuedAtMs = 0;
  lastAdSeekCommandInstance = 0;
  portENTER_CRITICAL(&playbackControlMux);
  seekRequested = false;
  pendingSeekDelta = 0.0f;
  seekQueuedAtMs = 0;
  seekQueuedGeneration = playbackGeneration;
  speedRequested = false;
  portEXIT_CRITICAL(&playbackControlMux);
  seekVerificationPending = false;
  seekVerificationRefreshRequested = false;
  seekResult = "Cancelled: TV session reset";

  adBreakActive = false;
  adEndObserved = false;
  adSkipStateKnown = false;
  adSkippableStateKnown = false;
  adBreakCount = 0;
  adInstanceId = 0;
  adInstanceStartedAtMs = 0;
  adEndedAtMs = 0;
  adLastSignalAtMs = 0;
  adBreakStartedAtMs = 0;
  pendingAutoSkipAdInstance = 0;
  pendingAutoSkipQueuedAtMs = 0;
  lastSkipCommandAdInstance = 0;
  skipAttemptAdInstance = 0;
  skipAttemptCount = 0;
  lastSkipMs = 0;

  // Prevent the dashboard from showing playback data from a dead TV session.
  resetPlaybackData();
}

// ============================================================
// PREFERENCES
// ============================================================

static void saveConfig() {
  prefs.begin("tvctrl", false);

  prefs.putString("ssid", cfg.ssid);
  prefs.putString("pass", cfg.password);
  prefs.putString("screen", cfg.screenId);
  prefs.putString("token", cfg.loungeToken);
  prefs.putString("device", cfg.deviceId);
  prefs.putString("tvname", cfg.tvName);
  prefs.putBool("autoskip", cfg.autoSkip);

  prefs.end();
}

static void loadConfig() {
  prefs.begin("tvctrl", true);

  cfg.ssid = prefs.getString("ssid", "");
  cfg.password = prefs.getString("pass", "");
  cfg.screenId = prefs.getString("screen", "");
  cfg.loungeToken = prefs.getString("token", "");
  cfg.deviceId = prefs.getString("device", "");
  cfg.tvName = prefs.getString("tvname", "");
  cfg.autoSkip = prefs.getBool("autoskip", true);

  prefs.end();

  if (cfg.deviceId.isEmpty()) {
    cfg.deviceId = randomId();
    saveConfig();
  }
    // Automatically reconnect to a previously paired TV after boot.
  tvConnectionEnabled =
      !cfg.screenId.isEmpty() &&
      !cfg.loungeToken.isEmpty();

  disconnectTvRequested = false;
}

static void clearAllConfig() {
  prefs.begin("tvctrl", false);
  prefs.clear();
  prefs.end();

  cfg = Config();
  cfg.deviceId = randomId();

  saveConfig();
  resetLoungeSession();
  resetPlaybackData();
}

// ============================================================
// WEB PAGE
// ============================================================


static String htmlPage() {
return R"HTML(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta name="theme-color" content="#10151d">

<title>ESP32 TV Controller</title>

<style>
*{box-sizing:border-box}

body{
  margin:0;
  background:#10151d;
  color:#edf2f7;
  font:15px system-ui,sans-serif
}

main{
  max-width:850px;
  margin:auto;
  padding:18px
}

header{
  display:flex;
  align-items:center;
  justify-content:space-between;
  flex-wrap:wrap;
  gap:10px;
  margin-bottom:20px
}

h1{font-size:23px;margin:0}
h2{font-size:18px;margin:0 0 14px}
h3{font-size:15px;margin:0 0 12px}

.card{
  background:#1b2430;
  border:1px solid #344154;
  border-radius:14px;
  padding:17px;
  margin:13px 0
}

.small{
  color:#9eafc3;
  font-size:13px;
  line-height:1.6
}

.muted{color:#9eafc3}
.status{
  display:flex;
  align-items:center;
  gap:8px
}

.dot{
  width:9px;
  height:9px;
  border-radius:50%;
  background:#64748b;
  display:inline-block
}

.online{background:#35d399}
.offline{background:#ef6464}

.video-id{
  overflow-wrap:anywhere;
  font-size:12px;
  color:#93baf0
}

.time-row{
  display:flex;
  justify-content:space-between;
  margin-top:20px;
  font-size:14px;
  font-weight:700;
  font-variant-numeric:tabular-nums
}

.progress{
  height:8px;
  background:#394657;
  border-radius:20px;
  overflow:hidden;
  margin:8px 0
}

.progress-fill{
  height:100%;
  width:0;
  background:#60a5fa;
  transition:width .5s
}

.grid{
  display:grid;
  grid-template-columns:repeat(2,minmax(0,1fr));
  gap:10px
}

.metric{
  background:#111a26;
  border-radius:10px;
  padding:13px;
  min-width:0
}

.metric-label{
  color:#94a3b8;
  font-size:12px;
  margin-bottom:5px
}

.metric-value{
  font-size:15px;
  font-weight:700;
  overflow-wrap:anywhere
}

input,select{
  width:100%;
  padding:12px;
  margin-top:5px;
  border-radius:8px;
  border:1px solid #526176;
  background:#0e141c;
  color:white;
  font-size:15px
}

label{
  display:block;
  margin:12px 0 5px
}

button{
  padding:12px 15px;
  border:0;
  border-radius:9px;
  background:#70a9f5;
  color:#07111e;
  font-weight:700;
  margin-top:10px;
  width:100%;
  font-size:14px;
  cursor:pointer
}

button.secondary{
  background:#344154;
  color:white
}

button.danger{
  background:#e98b82
}

button:active{opacity:.8}
button:disabled{opacity:.42;cursor:not-allowed}

a{color:#8bbcff}

.top-actions{
  display:flex;
  gap:8px;
  align-items:center
}

.top-actions button{
  width:auto;
  margin:0
}

.grid-form{
  display:grid;
  grid-template-columns:1fr 100px;
  gap:8px;
  align-items:end
}

.event{
  font-size:12px;
  color:#a8b5c7;
  overflow-wrap:anywhere
}

details summary{
  cursor:pointer;
  font-weight:700;
  padding:4px 0
}

details{margin:0}

hr{
  border:0;
  border-top:1px solid #344154;
  margin:15px 0
}

@media(max-width:450px){
  main{padding:12px}
  .grid{grid-template-columns:1fr 1fr}
}
</style>
</head>

<body>
<main>

<header>
  <div>
    <h1>TV Controller</h1>
    <div class="small">ESP32 YouTube Lounge Monitor</div>
  </div>

  <div class="top-actions">
    <span class="status">
      <span id="connectionDot" class="dot"></span>
      <span id="connectionText" class="small">Connecting</span>
    </span>
  </div>
</header>

<!-- CURRENT VIDEO -->

<div class="card">

  <div class="status">
    <span class="dot online" id="playDot"></span>
    <strong id="playState">Waiting for TV...</strong>
  </div>

  <p class="video-id" id="videoId">Video ID: --</p>

  <div class="time-row">
    <span id="currentTime">00:00</span>
    <span id="duration">00:00</span>
  </div>

  <div class="progress">
    <div class="progress-fill" id="progressBar"></div>
  </div>

  <div class="small" id="progressText">Waiting for playback data</div>

  <button class="secondary" id="openVideo" onclick="openVideo()" disabled>
    Open video on YouTube
  </button>

</div>

<!-- PLAYBACK INFORMATION -->

<div class="card">
  <h2>Playback information</h2>

  <div class="grid">

    <div class="metric">
      <div class="metric-label">Playback state</div>
      <div class="metric-value" id="stateMetric">Unknown</div>
    </div>

    <div class="metric">
      <div class="metric-label">Video duration</div>
      <div class="metric-value" id="durationMetric">--</div>
    </div>

    <div class="metric">
      <div class="metric-label">Video quality</div>
      <div class="metric-value" id="qualityMetric">Unknown</div>
    </div>

    <div class="metric">
      <div class="metric-label">Playback speed</div>
      <div class="metric-value" id="speedMetric">Unknown</div>
    </div>

  </div>
</div>

<!-- ADVERTISEMENT INFORMATION -->

<div class="card">
  <h2>Advertisement monitoring</h2>

  <div class="grid">

    <div class="metric">
      <div class="metric-label">Advertisement</div>
      <div class="metric-value" id="adMetric">Not detected</div>
    </div>

    <div class="metric">
      <div class="metric-label">Skip enabled</div>
      <div class="metric-value" id="skipMetric">No</div>
    </div>

    <div class="metric">
      <div class="metric-label">Skippable</div>
      <div class="metric-value" id="skippableMetric">Unknown</div>
    </div>

    <div class="metric">
      <div class="metric-label">Auto skip</div>
      <div class="metric-value" id="autoMetric">Enabled</div>
    </div>

  </div>

  <p class="small" id="adDetails">No advertisement information available.</p>

  <button onclick="manualSkip()">Try skip now</button>
</div>

<!-- DEVICE INFORMATION -->

<div class="card">
  <h2>Device information</h2>

  <div class="grid">

    <div class="metric">
      <div class="metric-label">Home Wi-Fi</div>
      <div class="metric-value" id="wifiMetric">Unknown</div>
    </div>

    <div class="metric">
      <div class="metric-label">Wi-Fi signal</div>
      <div class="metric-value" id="rssiMetric">Unknown</div>
    </div>

    <div class="metric">
      <div class="metric-label">Home IP</div>
      <div class="metric-value" id="ipMetric">Unknown</div>
    </div>

    <div class="metric">
      <div class="metric-label">TV connection</div>
      <div class="metric-value" id="tvMetric">Unknown</div>
    </div>

    <div class="metric">
      <div class="metric-label">Device uptime</div>
      <div class="metric-value" id="uptimeMetric">Unknown</div>
    </div>

    <div class="metric">
      <div class="metric-label">Free memory</div>
      <div class="metric-value" id="heapMetric">Unknown</div>
    </div>

  </div>

  <hr>

  <div class="small">
    Status: <span id="statusText">Loading</span><br>
    Last event: <span id="lastEvent">None</span><br>
    Event ID: <span id="eventId">--</span><br>
    Total events: <span id="eventCount">0</span><br>
    Last playback update: <span id="lastPlayback">Never</span><br>
    IR receiver: <span id="irMetric">None</span>
  </div>

  <button class="secondary" onclick="refreshStatus()">Refresh status</button>
</div>

<!-- CONFIGURATION -->

<details class="card">
<summary>Wi-Fi configuration</summary>

<form method="POST" action="/wifi" id="wifiForm">

  <label>Nearby networks</label>

  <div class="grid-form">
    <select id="networkList" name="ssid" required>
      <option value="">Press Scan</option>
    </select>

    <button
  type="button"
  id="scanButton"
  onclick="scanNetworks()"
>
  Scan
</button>
  </div>

  <label>Wi-Fi password</label>
  <input id="wifiPassword" name="password" type="password">

  <label>
    <input id="showPassword" type="checkbox" style="width:auto">
    Show password
  </label>

  <label>
    <input id="hiddenNetwork" type="checkbox" style="width:auto">
    Hidden network
  </label>

  <div id="hiddenSsidWrap" style="display:none">
    <label>Network name</label>
    <input id="hiddenSsid" maxlength="32">
  </div>

  <button type="submit" id="saveWifiButton">
  Save Wi-Fi
</button>

</form>

<p class="small" id="scanMessage">Setup access point remains available.</p>
</details>

<!-- PAIRING -->
<!-- TV CONNECTION MANAGEMENT -->

<div class="card" id="tvManagementCard">

  <h2>TV connection management</h2>

  <div class="metric">

    <div class="metric-label">Saved TV</div>

    <div class="metric-value" id="tvPairingStatus">
      Checking...
    </div>

    <p class="small" id="tvConnectionMessage">
      Loading connection status...
    </p>

  </div>

  <form method="POST" action="/disconnect"
        id="disconnectTVForm"
        style="display:none">

    <button type="submit" class="danger">
      Disconnect TV
    </button>

  </form>

  <form method="POST" action="/reconnect"
        id="reconnectTVForm"
        style="display:none">

    <button type="submit">
      Reconnect saved TV
    </button>

  </form>

  <div id="pairingFormWrap">

    <hr>

    <h3>Pair a TV</h3>

    <form method="POST" action="/pair" id="pairingForm">

      <label>TV pairing code</label>

      <input
        name="code"
        maxlength="32"
        required
        placeholder="Enter YouTube TV code"
      >

      <button type="submit" id="pairButton">
        Pair with TV
      </button>

    </form>

    <p class="small">
      On TV: YouTube → Settings → Link with TV code.
    </p>

  </div>

  <form method="POST" action="/unpair"
        id="forgetTVForm"
        style="display:none">

    <button type="submit" class="secondary">
      Forget saved TV pairing
    </button>

  </form>

</div>
<!-- SETTINGS -->

<details class="card">
<summary>Controller settings</summary>

<form method="POST" action="/settings">
  <label>Automatic ad skip</label>
  <select name="autoskip" id="autoSelect">
    <option value="1">Enabled</option>
    <option value="0">Disabled</option>
  </select>
  <button type="submit">Save settings</button>
</form>

<form method="POST" action="/unpair">
  <button class="secondary">Forget TV pairing</button>
</form>

<form method="POST" action="/reset">
  <button class="danger">Erase all settings</button>
</form>

</details>

<p class="small" style="text-align:center">For setup instructions, updates, troubleshooting and additional information, visit our <a href="https://github.com/mdarif551578/esp32s3_tv_controller" target="_blank">GitHub repository</a>.</p>

</main>

<script>

let latestVideoId = "";
let currentPosition = 0;
let lastPositionUpdate = Date.now();
let isPlaying = false;
let lastServerData = null;

function byId(id){
  return document.getElementById(id);
}

function setText(id,value){
  byId(id).textContent =
    value === null || value === undefined || value === ""
      ? "--" : value;
}

function formatTime(seconds){

  if(!Number.isFinite(seconds) || seconds < 0){
    return "--:--";
  }

  seconds = Math.floor(seconds);

  const h = Math.floor(seconds / 3600);
  const m = Math.floor((seconds % 3600) / 60);
  const s = seconds % 60;

  if(h > 0){
    return String(h).padStart(2,"0")+":"+
           String(m).padStart(2,"0")+":"+
           String(s).padStart(2,"0");
  }

  return String(m).padStart(2,"0")+":"+
         String(s).padStart(2,"0");
}

function formatUptime(seconds){

  const days=Math.floor(seconds/86400);
  const hours=Math.floor((seconds%86400)/3600);
  const minutes=Math.floor((seconds%3600)/60);

  return days+"d "+hours+"h "+minutes+"m";
}

function openVideo(){

  if(!latestVideoId) return;

  window.open(
    "https://www.youtube.com/watch?v="+
    encodeURIComponent(latestVideoId),
    "_blank",
    "noopener"
  );
}

function updatePlaybackClock(){

  if(!lastServerData) return;

  let position = currentPosition;

  if(isPlaying){
    position += (Date.now()-lastPositionUpdate)/1000;
  }

  const duration=Number(lastServerData.duration)||0;

  if(duration>0){
    position=Math.min(position,duration);
  }

  setText("currentTime",formatTime(position));

  if(duration>0){

    setText("duration",formatTime(duration));

    const percentage=Math.min(
      100,
      Math.max(0,position/duration*100)
    );

    byId("progressBar").style.width=percentage+"%";

    // Keep short progress visible on long videos (e.g. 4 seconds of a
    // multi-hour video should not be rounded down to 0.0%).
    const percentageDigits = percentage < 1 ? 2 : 1;
    setText(
      "progressText",
      percentage.toFixed(percentageDigits)+"% completed"
    );

  }else{

    setText("duration","--:--");
    byId("progressBar").style.width="0%";
    setText(
      "progressText",
      "Duration unavailable"
    );
  }
}
function updateConnectionControls(j) {

  const paired = !!j.tvPaired;
  const connected = !!j.tvConnected;
  const enabled = !!j.tvConnectionEnabled;

  const scanning = !!j.wifiScanRunning;
  const busy = !!j.operationBusy;

  const disconnectForm = byId("disconnectTVForm");
  const reconnectForm = byId("reconnectTVForm");
  const pairingWrap = byId("pairingFormWrap");
  const forgetForm = byId("forgetTVForm");

  const scanButton = byId("scanButton");
  const saveWifiButton = byId("saveWifiButton");
  const pairButton = byId("pairButton");

  if (connected) {

    setText("tvPairingStatus", "Connected");

    setText(
      "tvConnectionMessage",
      "Connected to " + (j.tv || "YouTube TV") +
      ". Disconnect before changing networks or pairing another TV."
    );

  } else if (enabled) {

    setText("tvPairingStatus", "Reconnecting");

    setText(
      "tvConnectionMessage",
      "The saved TV connection is being restored."
    );

  } else if (paired) {

    setText("tvPairingStatus", "Paired — Disconnected");

    setText(
      "tvConnectionMessage",
      "Your previous TV pairing is saved. You can reconnect it or pair another TV."
    );

  } else {

    setText("tvPairingStatus", "No TV paired");

    setText(
      "tvConnectionMessage",
      "Enter the code displayed on your television to pair it."
    );
  }

  disconnectForm.style.display =
    enabled || connected ? "block" : "none";

  reconnectForm.style.display =
    paired && !enabled && !connected && !busy && !scanning
      ? "block" : "none";

  pairingWrap.style.display =
    !enabled && !connected && !busy && !scanning
      ? "block" : "none";

  forgetForm.style.display =
    paired && !enabled && !connected && !busy && !scanning
      ? "block" : "none";

  // Scanning requires the TV session to be explicitly disabled.
  scanButton.disabled =
    enabled || connected || busy || scanning;

  scanButton.textContent =
    scanning ? "Scanning..." : "Scan";

  saveWifiButton.disabled =
    enabled || connected || busy || scanning;

  pairButton.disabled =
    enabled || connected || busy || scanning;

  if (enabled || connected) {

    scanMessage.textContent =
      "Disconnect the TV before scanning or changing Wi-Fi.";

  } else if (busy) {

    scanMessage.textContent =
      "Waiting for the current operation to finish.";

  } else if (scanning) {

    scanMessage.textContent =
      "Scanning nearby Wi-Fi networks...";

  } else {

    scanMessage.textContent =
      "Wi-Fi configuration is available.";
  }
}
function updateDashboard(j){
  
  lastServerData=j;

  updateConnectionControls(j);

  const connected=j.tvConnected;

  byId("connectionDot").className=
    "dot "+(connected?"online":"offline");

  setText(
    "connectionText",
    connected?"TV connected":"TV disconnected"
  );

  setText("playState",j.playbackState);

  byId("playDot").className=
    "dot "+(j.playbackState==="Playing"?"online":"");

  if(j.videoId!==latestVideoId){

    latestVideoId=j.videoId||"";

    currentPosition=Number(j.position)||0;
    lastPositionUpdate=Date.now();
  }else{

    currentPosition=Number(j.position)||0;
    lastPositionUpdate=Date.now();
  }

  isPlaying=j.playbackState==="Playing";

  setText(
    "videoId",
    "Video ID: "+(j.videoId||"Unknown")
  );

  byId("openVideo").disabled=!j.videoId;

  setText("stateMetric",j.playbackState);
  setText("durationMetric",formatTime(j.duration));

  setText("qualityMetric",j.quality);
  setText("speedMetric",j.speed);

  setText("adMetric",j.adPlaying?j.adTitle:"Not detected");
  setText("skipMetric",j.skipEnabled?"Yes":"No");
  setText("skippableMetric",j.skippable?"Yes":"No");

  setText("autoMetric",j.autoSkip?"Enabled":"Disabled");

  setText(
    "adDetails",
    j.adPlaying
      ? "Ad break #"+(j.adBreakCount||0)+" · Ad #"+(j.adInstance||0)+
        " · Position: "+formatTime(j.adPosition)+
        " / "+formatTime(j.adDuration)
      : (j.adBreakActive
          ? "Ad ended; checking for another ad in break #"+(j.adBreakCount||0)
          : "No active advertisement break.")
  );

  setText("wifiMetric",j.wifi);
  setText(
    "rssiMetric",
    j.rssi!==null && j.rssi!==undefined
      ? j.rssi+" dBm"
      : "Unknown"
  );

  setText("ipMetric",j.ip);
  setText("tvMetric",j.tv);

  setText("uptimeMetric",formatUptime(j.uptime));
  setText("heapMetric",j.freeHeap+" bytes");

  setText("statusText",j.status);
  setText("lastEvent",j.lastEvent);
  setText("eventId",j.eventId);
  setText("eventCount",j.eventCount);

  setText("irMetric",j.lastIR);

  setText(
    "lastPlayback",
    j.lastPlaybackAgo>=0
      ? j.lastPlaybackAgo+" seconds ago"
      : "Never"
  );

  byId("autoSelect").value=j.autoSkip?"1":"0";

  updatePlaybackClock();
}

async function refreshStatus(){

  try{

    const response=await fetch(
      "/api/status?t="+Date.now(),
      {cache:"no-store"}
    );

    if(!response.ok){
      throw new Error("HTTP "+response.status);
    }

    const data=await response.json();

    updateDashboard(data);

  }catch(error){

    setText("connectionText","Device unavailable");
    byId("connectionDot").className="dot offline";
  }
}

async function manualSkip(){

  try{

    const response=await fetch("/api/skip",{
      method:"POST"
    });

    const data=await response.json();

    alert(data.message||"Skip request sent.");

    refreshStatus();

  }catch(e){

    alert("Could not send skip request.");
  }
}

// Wi-Fi scanning

const networkList=byId("networkList");
const scanMessage=byId("scanMessage");

async function scanNetworks(){
  if (
    !lastServerData ||
    lastServerData.tvConnectionEnabled ||
    lastServerData.tvConnected ||
    lastServerData.operationBusy ||
    lastServerData.wifiScanRunning
  ) {

    scanMessage.textContent =
      "Disconnect the TV and finish active operations before scanning.";

    return;
  }
  networkList.innerHTML=
    '<option value="">Scanning...</option>';

  scanMessage.textContent="Scanning nearby networks...";

  try{

    const start=await fetch(
      "/api/networks/scan",
      {method:"POST"}
    );

    const startData=await start.json();

if (!start.ok && startData.state !== "running") {

  if (startData.reason === "disconnect_tv_first") {

    throw new Error("Disconnect the TV before scanning.");

  }

  if (startData.reason === "youtube_request_active") {

    throw new Error("Waiting for YouTube to disconnect.");

  }

  throw new Error(startData.reason || "Scan failed");
}
    for(let i=0;i<30;i++){

      await new Promise(r=>setTimeout(r,1000));

      const response=await fetch("/api/networks");

      const data=await response.json();

      if(data.state==="running") continue;

      if(data.state==="failed"){
        throw new Error(data.reason||"Scan failed");
      }

      networkList.innerHTML="";

      if(!data.networks.length){

        networkList.innerHTML=
          '<option value="">No networks found</option>';

      }else{

        networkList.appendChild(
          new Option("Select network","")
        );

        data.networks.forEach(n=>{

          networkList.appendChild(
            new Option(
              n.ssid+" · "+n.rssi+" dBm",
              n.ssid
            )
          );
        });
      }

      scanMessage.textContent=
        "Found "+data.networks.length+" networks.";

      return;
    }

    throw new Error("Scan timeout");

  }catch(e){

    scanMessage.textContent="Scan error: "+e.message;
  }
}

byId("showPassword").addEventListener("change",e=>{
  byId("wifiPassword").type=
    e.target.checked?"text":"password";
});

byId("hiddenNetwork").addEventListener("change",e=>{

  const enabled=e.target.checked;

  byId("hiddenSsidWrap").style.display=
    enabled?"block":"none";

  networkList.disabled=enabled;
  networkList.required=!enabled;
  networkList.name=enabled?"":"ssid";

  byId("hiddenSsid").required=enabled;
});

byId("wifiForm").addEventListener("submit",e=>{
  // Remove any previous injected value before adding the current one.
  const oldHidden=e.target.querySelector('input[data-hidden-ssid="1"]');
  if(oldHidden) oldHidden.remove();

  if(byId("hiddenNetwork").checked){
    const hidden=byId("hiddenSsid").value.trim();

    if(!hidden){
      e.preventDefault();
      return;
    }

    networkList.disabled=false;
    networkList.name="";

    const field=document.createElement("input");
    field.type="hidden";
    field.name="ssid";
    field.value=hidden;
    field.dataset.hiddenSsid="1";

    e.target.appendChild(field);
  }else{
    networkList.disabled=false;
    networkList.name="ssid";
  }
});

refreshStatus();

setInterval(refreshStatus,2000);
setInterval(updatePlaybackClock,1000);

</script>

</body>
</html>
)HTML";
}

// ============================================================
// WEB RESPONSE HELPERS
// ============================================================

static void sendMessage(const String &message) {
  String page =
    "<!doctype html>"
    "<meta name='viewport' content='width=device-width'>"
    "<body style='font:17px system-ui;padding:24px;"
    "background:#10151d;color:#edf2f7'>"
    "<h3>" + message + "</h3>"
    "<p><a style='color:#8bbcff' href='/'>"
    "Return to controller</a></p></body>";

  server.send(200, "text/html; charset=utf-8", page);
}

static void handleRoot() {
  server.send(200, "text/html; charset=utf-8", htmlPage());
}


static void handleStatus() {

    JsonDocument doc;

    bool wifiConnected = WiFi.status() == WL_CONNECTED;

    doc["wifi"] = wifiConnected ? "Connected" : "Not connected";

    doc["ssid"] = cfg.ssid;

    doc["ip"] = wifiConnected
        ? WiFi.localIP().toString()
        : WiFi.softAPIP().toString();

    if (wifiConnected) doc["rssi"] = WiFi.RSSI();
    else doc["rssi"] = nullptr;

doc["tv"] = loungeConnected
    ? (cfg.tvName.isEmpty() ? "Connected" : cfg.tvName)
    : (
        !cfg.screenId.isEmpty()
          ? (tvConnectionEnabled ? "Reconnecting" : "Disconnected")
          : "Not paired"
      );

    doc["tvConnected"] = loungeConnected;
    doc["tvPaired"] =
        !cfg.screenId.isEmpty() &&
        !cfg.loungeToken.isEmpty();

    doc["tvConnectionEnabled"] = tvConnectionEnabled;

    doc["wifiScanRunning"] = wifiScanRunning;

    doc["operationBusy"] =
        loungeNetworkBusy ||
        disconnectTvRequested ||
        pairRequested;
    // Playback
    doc["videoId"] = videoId;
    doc["playlistId"] = playlistId;

    doc["playbackState"] = playbackStateText;
    doc["playbackStateCode"] = playbackState;

    doc["position"] = getLivePlaybackPosition();
    doc["duration"] = playbackDuration;

    doc["quality"] = videoQuality;
    doc["speed"] = playbackSpeed;
    doc["hasVideo"] = playbackHasVideo;

    // Advertisement
    doc["adPlaying"] = adPlaying;
    doc["adTitle"] = adPlaying ? adStatus : "";
    doc["adPosition"] = adCurrentTime;
    doc["adDuration"] = adDuration;
    doc["adBreakActive"] = adBreakActive;
    doc["adBreakCount"] = adBreakCount;
    doc["adInstance"] = adInstanceId;
    doc["adSkipStateKnown"] = adSkipStateKnown;

    doc["skipEnabled"] = adSkipEnabled;
    doc["skippable"] = adSkippable;
    doc["autoSkip"] = cfg.autoSkip;

    // Device
    doc["uptime"] = millis() / 1000;
    doc["freeHeap"] = ESP.getFreeHeap();

    doc["status"] = statusLine;
    doc["lastEvent"] = lastEvent;
    doc["eventId"] = lastEventId;
    doc["eventCount"] = totalLoungeEvents;

    doc["lastIR"] = lastIrCode;

    doc["lastPlaybackAgo"] =
        lastPlaybackEventMs > 0
        ? (long)((millis() - lastPlaybackEventMs) / 1000)
        : -1;

    String output;
    serializeJson(doc, output);

    server.sendHeader("Cache-Control", "no-store");

    server.send(
        200,
        "application/json",
        output
    );
}

static void handleApiSkip() {

  JsonDocument doc;

  if (!tvConnectionEnabled || !loungeConnected) {

    doc["queued"] = false;
    doc["message"] = "Connect the TV before requesting an ad skip.";

    String output;
    serializeJson(doc, output);

    server.send(409, "application/json", output);

    return;
  }

  skipRequested = true;

  doc["queued"] = true;
  doc["message"] = "Manual skip request queued.";

  String output;
  serializeJson(doc, output);

  server.send(200, "application/json", output);
}

// Internal seek API retained for diagnostics/compatibility. The dashboard no
// longer exposes manual playback controls. During ads, seekTo may affect only
// the underlying video timeline and is a best-effort fallback, not an ad bypass.
static void handleApiSeek() {
  JsonDocument doc;
  const float delta = server.arg("delta").toFloat();
  const uint32_t now = millis();
  const bool eventFresh = lastPlaybackEventMs != 0 &&
      (uint32_t)(now - lastPlaybackEventMs) <= PLAYBACK_CONTROL_FRESH_MS;
  const bool positionFresh = lastPlaybackPositionSampleMs != 0 &&
      (uint32_t)(now - lastPlaybackPositionSampleMs) <= PLAYBACK_CONTROL_FRESH_MS;

  if (!tvConnectionEnabled || !loungeConnected) {
    doc["queued"] = false;
    doc["message"] = "Connect the TV before seeking.";
    String output; serializeJson(doc, output);
    server.send(409, "application/json", output);
    return;
  }
  const bool validPlaybackState =
      (playbackState == 1 || playbackState == 2) || adPlaying;
  if (!eventFresh || !positionFresh || !playbackHasVideo || playbackDuration <= 0 ||
      !isfinite(playbackDuration) || !validPlaybackState) {
    doc["queued"] = false;
    doc["message"] = "Seeking requires fresh playback position data; active advertisements are supported.";
    String output; serializeJson(doc, output);
    server.send(409, "application/json", output);
    return;
  }
  if (!isfinite(delta) || delta == 0 || delta < -120 || delta > 120) {
    doc["queued"] = false;
    doc["message"] = "Each seek step must be between -120 and +120 seconds.";
    String output; serializeJson(doc, output);
    server.send(400, "application/json", output);
    return;
  }

  // Coalesce rapid button presses into one relative seek. This prevents three
  // quick +10 presses from all targeting the same stale position.
  portENTER_CRITICAL(&playbackControlMux);
  if (!seekRequested || seekQueuedGeneration != playbackGeneration ||
      (uint32_t)(now - seekQueuedAtMs) > SEEK_QUEUE_MAX_AGE_MS) {
    pendingSeekDelta = delta;
    seekQueuedGeneration = playbackGeneration;
  } else {
    float combined = pendingSeekDelta + delta;
    if (combined > SEEK_MAX_ACCUMULATED_DELTA) combined = SEEK_MAX_ACCUMULATED_DELTA;
    if (combined < -SEEK_MAX_ACCUMULATED_DELTA) combined = -SEEK_MAX_ACCUMULATED_DELTA;
    pendingSeekDelta = combined;
  }
  seekQueuedAtMs = now;
  seekRequested = true;
  portEXIT_CRITICAL(&playbackControlMux);

  doc["queued"] = true;
  doc["delta"] = delta;
  doc["message"] = seekVerificationPending
      ? "Seek queued behind the current seek; rapid presses will be combined."
      : "Seek queued; rapid presses will be combined and the TV position will be verified.";
  String output; serializeJson(doc, output);
  server.send(200, "application/json", output);
}

// Playback-rate changes are also blocked during ad breaks to avoid changing
// an ad or carrying a speed command across an ad-to-video transition.
static void handleApiSpeed() {
  JsonDocument doc;
  const float speed = server.arg("speed").toFloat();
  const uint32_t now = millis();
  const bool playbackFresh = lastPlaybackEventMs != 0 &&
      (uint32_t)(now - lastPlaybackEventMs) <= PLAYBACK_CONTROL_FRESH_MS;
  const bool supportedSpeed =
      fabsf(speed - 1.0f) < 0.01f || fabsf(speed - 1.25f) < 0.01f ||
      fabsf(speed - 1.5f) < 0.01f || fabsf(speed - 2.0f) < 0.01f;

  if (!tvConnectionEnabled || !loungeConnected) {
    doc["queued"] = false;
    doc["message"] = "Connect the TV before changing playback speed.";
    String output;
    serializeJson(doc, output);
    server.send(409, "application/json", output);
    return;
  }
  if (!playbackFresh || !playbackHasVideo ||
      (playbackState != 1 && playbackState != 2) || adPlaying || adBreakActive) {
    doc["queued"] = false;
    doc["message"] = "Playback speed is available only during confirmed normal video playback.";
    String output;
    serializeJson(doc, output);
    server.send(409, "application/json", output);
    return;
  }
  if (!supportedSpeed) {
    doc["queued"] = false;
    doc["message"] = "Supported speeds: 1x, 1.25x, 1.5x and 2x.";
    String output;
    serializeJson(doc, output);
    server.send(400, "application/json", output);
    return;
  }

  requestedPlaybackSpeed = speed;
  speedRequested = true;
  doc["queued"] = true;
  doc["message"] = "Playback speed change queued.";
  String output;
  serializeJson(doc, output);
  server.send(200, "application/json", output);
}

// ============================================================
// WI-FI ACCESS POINT
// ============================================================

static bool startSetupAP() {
    Serial.println();
    Serial.println("[AP] Initializing setup access point...");

    WiFi.persistent(false);
    WiFi.setSleep(false);
    WiFi.setHostname("esp32-tv-controller");

    uint64_t mac = ESP.getEfuseMac();
    char suffix[5];
    snprintf(suffix, sizeof(suffix), "%04X", (unsigned)(mac & 0xFFFF));
    setupApName = String("TV-CONTROLLER-") + suffix;

    IPAddress localIP(192, 168, 7, 1);
    IPAddress gateway(192, 168, 7, 1);
    IPAddress subnet(255, 255, 255, 0);
    const int MAX_ATTEMPTS = 8;

    for (int attempt = 1; attempt <= MAX_ATTEMPTS; ++attempt) {
        Serial.printf("[AP] Startup attempt %d/%d\n", attempt, MAX_ATTEMPTS);

        // Fully reinitialize the radio after a failed cold-start attempt.
        WiFi.softAPdisconnect(false);
        WiFi.mode(WIFI_OFF);
        delay(300);
        WiFi.mode(WIFI_AP_STA);
        delay(400);
        WiFi.setSleep(false);

        const bool ipConfigured = WiFi.softAPConfig(localIP, gateway, subnet);
        if (!ipConfigured) {
            Serial.println("[AP] softAPConfig failed; retrying");
            delay(500);
            continue;
        }

        const bool started = WiFi.softAP(
            setupApName.c_str(), AP_PASSWORD, 1, false, 4);
        delay(800);

        const IPAddress apIP = WiFi.softAPIP();
        const String activeSsid = WiFi.softAPSSID();
        const bool validIP = apIP == localIP;
        const bool validSsid = activeSsid == setupApName;

        if (started && validIP && validSsid) {
            Serial.println();
            Serial.println("========== SETUP ACCESS POINT ==========");
            Serial.printf("SSID: %s\n", setupApName.c_str());
            Serial.printf("AP status: STARTED\n");
            Serial.printf("AP IP: %s\n", apIP.toString().c_str());
            Serial.printf("Attempt: %d\n", attempt);
            Serial.println("========================================");
            statusLine = "Setup hotspot ready";
            return true;
        }

        Serial.printf("[AP] Verification failed: started=%d ip=%s ssid=%s\n",
                      started ? 1 : 0, apIP.toString().c_str(), activeSsid.c_str());
        delay(700);
    }

    Serial.println("[AP] ERROR: setup hotspot did not pass startup verification");
    statusLine = "Setup hotspot initialization failed; recovery active";
    return false;
}

// Restore the setup AP if another part of the program
// has changed the Wi-Fi mode or stopped the access point.
static void maintainSetupAP() {
  const uint32_t now = millis();
  if ((uint32_t)(now - lastApCheck) < AP_CHECK_MS) return;
  lastApCheck = now;

  const wifi_mode_t mode = WiFi.getMode();
  const IPAddress apIP = WiFi.softAPIP();
  const String activeSsid = WiFi.softAPSSID();
  const bool modeOk = mode == WIFI_AP_STA;
  const bool ipOk = apIP == IPAddress(192, 168, 7, 1);
  const bool ssidOk = !setupApName.isEmpty() && activeSsid == setupApName;

  if (!modeOk || !ipOk || !ssidOk) {
    Serial.printf("[AP] Health check failed: mode=%d ip=%s ssid=%s; recovering\n",
                  (int)mode, apIP.toString().c_str(), activeSsid.c_str());

    // Restore only the SoftAP interface. Do not power-cycle the whole radio:
    // that would unnecessarily drop a healthy home-Wi-Fi station connection.
    if (!loungeNetworkBusy && !wifiScanRunning) {
      WiFi.setSleep(false);
      if (WiFi.getMode() != WIFI_AP_STA) {
        WiFi.mode(WIFI_AP_STA);
        delay(150);
      }
      WiFi.softAPdisconnect(false);
      delay(150);
      IPAddress localIP(192, 168, 7, 1);
      IPAddress gateway(192, 168, 7, 1);
      IPAddress subnet(255, 255, 255, 0);
      const bool configured = WiFi.softAPConfig(localIP, gateway, subnet);
      const bool started = configured && WiFi.softAP(
          setupApName.c_str(), AP_PASSWORD, 1, false, 4);
      delay(350);
      Serial.printf("[AP] SoftAP recovery configured=%d started=%d ip=%s ssid=%s\n",
                    configured ? 1 : 0, started ? 1 : 0,
                    WiFi.softAPIP().toString().c_str(), WiFi.softAPSSID().c_str());
    }
  }

  Serial.printf(
    "[AP] healthy=%s clients=%u AP-IP=%s mode=%d STA-status=%d home=%s RSSI=%d\n",
    (modeOk && ipOk && ssidOk) ? "YES" : "NO",
    (unsigned)WiFi.softAPgetStationNum(),
    WiFi.softAPIP().toString().c_str(),
    (int)WiFi.getMode(),
    (int)WiFi.status(),
    WiFi.status() == WL_CONNECTED ? "CONNECTED" : "DISCONNECTED",
    WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0
  );
}

// ============================================================
// WI-FI SCANNING
// ============================================================

static void handleNetworkScanStart() {

  Serial.println("[SCAN] Wi-Fi scan requested.");

  // Never scan while a TV session is active or reconnecting.
  if (tvConnectionEnabled || loungeConnected ||
      disconnectTvRequested) {

    server.send(
      409,
      "application/json",
      "{\"state\":\"blocked\","
      "\"reason\":\"disconnect_tv_first\","
      "\"message\":\"Disconnect the TV before scanning Wi-Fi.\"}"
    );

    return;
  }

  // Do not compete with another YouTube request.
  if (loungeNetworkBusy) {

    server.send(
      409,
      "application/json",
      "{\"state\":\"blocked\","
      "\"reason\":\"youtube_request_active\"}"
    );

    return;
  }

  if (wifiScanRunning ||
      WiFi.scanComplete() == WIFI_SCAN_RUNNING) {

    wifiScanRunning = true;

    server.send(
      200,
      "application/json",
      "{\"state\":\"running\",\"networks\":[]}"
    );

    return;
  }

  // Pause an unfinished home Wi-Fi connection attempt.
  if (wifiAttemptActive && WiFi.status() != WL_CONNECTED) {

    wifiAttemptActive = false;

    WiFi.disconnect(false, false);

    wifiNextRetryAt = millis() + WIFI_RETRY_BACKOFF_MS;
  }

  if (WiFi.getMode() != WIFI_AP_STA) {
    WiFi.mode(WIFI_AP_STA);
    delay(100);
  }

  int previous = WiFi.scanComplete();

  if (previous >= 0 || previous == WIFI_SCAN_FAILED) {
    WiFi.scanDelete();
  }

  wifiScanRunning = true;

  int result = WiFi.scanNetworks(
    true,
    true,
    false,
    300,
    0
  );

  if (result == WIFI_SCAN_FAILED) {

    wifiScanRunning = false;

    WiFi.scanDelete();

    server.send(
      500,
      "application/json",
      "{\"state\":\"failed\","
      "\"reason\":\"scan_start_failed\"}"
    );

    return;
  }

  statusLine = "Scanning nearby Wi-Fi networks";

  Serial.println("[SCAN] Scan started immediately.");

  server.send(
    202,
    "application/json",
    "{\"state\":\"running\",\"networks\":[]}"
  );
}

static void handleNetworks() {
  const int count = WiFi.scanComplete();
  JsonDocument doc;
  JsonArray networks = doc["networks"].to<JsonArray>();

  if (count == WIFI_SCAN_RUNNING) {
    wifiScanRunning = true;
    doc["state"] = "running";
  } else if (count == WIFI_SCAN_FAILED) {
    doc["state"] = "failed";
    doc["reason"] = "scan_failed";
    wifiScanRunning = false;
    WiFi.scanDelete();
  } else {
    doc["state"] = "complete";
    for (int i = 0; i < count; ++i) {
      String ssid = WiFi.SSID(i);
      if (ssid.isEmpty()) continue;
      JsonObject item = networks.add<JsonObject>();
      item["ssid"] = ssid;
      item["rssi"] = WiFi.RSSI(i);
      item["secure"] = WiFi.encryptionType(i) != WIFI_AUTH_OPEN;
    }
    WiFi.scanDelete();
    wifiScanRunning = false;
    Serial.printf("[SCAN] Completed. Visible networks=%u\n", (unsigned)networks.size());
  }

  String output;
  serializeJson(doc, output);
  server.send(200, "application/json", output);
}


// ============================================================
// JSON VALUE CONVERSION HELPERS
// ============================================================

// Converts JSON booleans, numbers and strings into a C++ bool.
static bool jsonBool(JsonVariantConst value, bool fallback = false) {
    if (value.isNull()) {
        return fallback;
    }

    if (value.is<bool>()) {
        return value.as<bool>();
    }

    if (value.is<int>() || value.is<long>() || value.is<float>()) {
        return value.as<double>() != 0.0;
    }

    if (value.is<const char*>()) {
        String text = value.as<String>();
        text.trim();
        text.toLowerCase();

        if (text == "true" || text == "1" ||
            text == "yes" || text == "enabled") {
            return true;
        }

        if (text == "false" || text == "0" ||
            text == "no" || text == "disabled") {
            return false;
        }
    }

    return fallback;
}


// Converts JSON numbers or numeric strings into a float.
// YouTube frequently sends playback times as strings.
static float jsonFloat(
    JsonVariantConst value,
    float fallback = 0.0f
) {
    if (value.isNull()) {
        return fallback;
    }

    if (value.is<float>() ||
        value.is<double>() ||
        value.is<int>() ||
        value.is<long>()) {
        return value.as<float>();
    }

    if (value.is<const char*>()) {
        const char* text = value.as<const char*>();

        if (text == nullptr || *text == '\0') {
            return fallback;
        }

        char* endPointer = nullptr;
        float result = strtof(text, &endPointer);

        if (endPointer == text || *endPointer != '\0') {
            return fallback;
        }

        return result;
    }

    return fallback;
}


// Converts JSON numbers or numeric strings into an integer.
static int jsonInt(
    JsonVariantConst value,
    int fallback = -1
) {
    if (value.isNull()) {
        return fallback;
    }

    if (value.is<int>() || value.is<long>()) {
        return value.as<int>();
    }

    if (value.is<float>() || value.is<double>()) {
        return (int)value.as<float>();
    }

    if (value.is<const char*>()) {
        const char* text = value.as<const char*>();

        if (text == nullptr || *text == '\0') {
            return fallback;
        }

        char* endPointer = nullptr;
        long result = strtol(text, &endPointer, 10);

        if (endPointer == text || *endPointer != '\0') {
            return fallback;
        }

        return (int)result;
    }

    return fallback;
}


// Safely reads a JSON string.
static String jsonString(
    JsonVariantConst value,
    const String& fallback = ""
) {
    if (value.isNull()) {
        return fallback;
    }

    if (value.is<const char*>()) {
        const char* text = value.as<const char*>();

        return text ? String(text) : fallback;
    }

    if (value.is<int>() || value.is<long>()) {
        return String(value.as<long>());
    }

    return fallback;
}


// ============================================================
// LIVE PLAYBACK HELPERS
// ============================================================

static String getPlaybackStateName(int state) {
    switch (state) {
        case -1: return "Unstarted";
        case 0:  return "Ended";
        case 1:  return "Playing";
        case 2:  return "Paused";
        case 3:  return "Buffering";
        case 5:  return "Cued";
        default: return "Unknown";
    }
}


// Current playback position, estimated between TV updates.
// This does not send any command to YouTube.
static float getLivePlaybackPosition() {
    // Lounge position events are not guaranteed to arrive every few seconds.
    // Keep the dashboard clock moving from the last confirmed position while
    // the TV is connected and reports Playing. This estimate is for display;
    // command safety still uses the separate freshness checks.
    float position = playbackCurrentTime;

    if (loungeConnected && playbackState == 1 && !adPlaying &&
        lastPlaybackUpdateMs > 0) {
        const float elapsed =
            (uint32_t)(millis() - lastPlaybackUpdateMs) / 1000.0f;
        if (isfinite(elapsed) && elapsed > 0.0f) {
            position += elapsed;
        }
    }

    if (playbackDuration > 0 && position > playbackDuration) {
        position = playbackDuration;
    }

    if (!isfinite(position) || position < 0) position = 0;
    return position;
}


// Update only fields actually supplied by YouTube.
static void updatePlaybackData(JsonVariantConst data) {

    if (data.isNull()) return;

    String incomingVideoId = jsonString(data["videoId"]);
    if (!incomingVideoId.isEmpty()) {
        if (incomingVideoId != videoId) {
            ++playbackGeneration;
            if (playbackGeneration == 0) playbackGeneration = 1;
            portENTER_CRITICAL(&playbackControlMux);
            seekRequested = false;
            pendingSeekDelta = 0.0f;
            seekQueuedAtMs = 0;
            seekQueuedGeneration = playbackGeneration;
            portEXIT_CRITICAL(&playbackControlMux);
            seekVerificationPending = false;
            seekVerificationRefreshRequested = false;
            seekResult = "Cancelled: video changed";
            playbackCurrentTime = 0;
            playbackDuration = 0;
            lastPlaybackUpdateMs = 0;
            lastPlaybackPositionSampleMs = 0;
            playbackHasVideo = true;
        }
        videoId = incomingVideoId;
    }

    String incomingPlaylist = jsonString(data["playlistId"]);
    if (!incomingPlaylist.isEmpty()) playlistId = incomingPlaylist;

    float currentTime = jsonFloat(data["currentTime"], -1);
    if (currentTime >= 0 && isfinite(currentTime)) {
        playbackCurrentTime = currentTime;
        lastPlaybackUpdateMs = millis();
        lastPlaybackPositionSampleMs = lastPlaybackUpdateMs;
        ++playbackPositionSampleId;
        if (playbackPositionSampleId == 0) ++playbackPositionSampleId;
    }

    float duration = jsonFloat(data["duration"], -1);
    if (duration > 0) playbackDuration = duration;

    int state = jsonInt(data["state"], -999);
    if (state == -999) state = jsonInt(data["playerState"], -999);
    if (state != -999) {
        // Anchor the estimated clock at every state transition/update that
        // lacks currentTime. This prevents counting paused time after resume
        // and preserves the current position when playback pauses.
        if (currentTime < 0) {
            playbackCurrentTime = getLivePlaybackPosition();
            lastPlaybackUpdateMs = millis();
        }
        playbackState = state;
        playbackStateText = getPlaybackStateName(state);
    }

    String quality = jsonString(data["videoQuality"]);
    if (quality.isEmpty()) quality = jsonString(data["qualityLevel"]);
    if (quality.isEmpty()) quality = jsonString(data["quality"]);
    if (!quality.isEmpty()) {
        if (quality.length() <= 4 && quality.toInt() > 0) quality += "p";
        videoQuality = quality;
    }

    float speed = jsonFloat(data["playbackRate"], -1);
    if (speed <= 0) speed = jsonFloat(data["playbackSpeed"], -1);
    if (speed <= 0) speed = jsonFloat(data["speed"], -1);
    if (speed > 0 && speed < 10) playbackSpeed = String(speed, 2) + "x";

    lastPlaybackEventMs = millis();

    // A seek is considered verified only from a new position sample received
    // after the command was sent and for the same video generation.
    if (seekVerificationPending && currentTime >= 0 &&
        seekVerificationGeneration == playbackGeneration &&
        playbackPositionSampleId != seekVerificationBaselineSampleId &&
        (uint32_t)(millis() - seekVerificationStartedAtMs) >= 500) {
        float tolerance = 3.0f;
        if (playbackDuration > 0) {
            const float scaled = playbackDuration * 0.005f;
            if (scaled > tolerance) tolerance = scaled;
            if (tolerance > 8.0f) tolerance = 8.0f;
        }
        const float observed = getLivePlaybackPosition();
        if (fabsf(observed - seekVerificationTarget) <= tolerance) {
            seekVerificationPending = false;
            seekVerificationRefreshRequested = false;
            seekResult = "Seek verified on TV";
            statusLine = seekResult;
            Serial.printf("[SEEK] Verified target %.2f; TV reports %.2f (tolerance %.2f).\n",
                          seekVerificationTarget, observed, tolerance);
        }
    }
}



// Reset playback information when the TV disconnects.
static void resetPlaybackData() {

    ++playbackGeneration;
    if (playbackGeneration == 0) playbackGeneration = 1;
    portENTER_CRITICAL(&playbackControlMux);
    seekRequested = false;
    pendingSeekDelta = 0.0f;
    seekQueuedAtMs = 0;
    seekQueuedGeneration = playbackGeneration;
    portEXIT_CRITICAL(&playbackControlMux);
    seekVerificationPending = false;
    seekVerificationRefreshRequested = false;
    seekResult = "Playback data reset";

    videoId = "";
    playlistId = "";

    playbackStateText = "Unknown";
    videoQuality = "Unknown";
    playbackSpeed = "Unknown";

    playbackCurrentTime = 0;
    playbackDuration = 0;

    playbackState = -1;

    playbackHasVideo = false;

    lastPlaybackUpdateMs = 0;
    lastPlaybackPositionSampleMs = 0;
    lastPlaybackEventMs = 0;

    adCurrentTime = 0;
    adDuration = 0;
    adTitle = "";
}


// Wi-Fi manager is defined below the web handlers.
static void startHomeWifiAttempt(const char *reason);

// ============================================================
// WI-FI FORM HANDLER
// ============================================================

static void handleWifiSave() {
    if (tvConnectionEnabled ||
      loungeConnected ||
      disconnectTvRequested ||
      loungeNetworkBusy ||
      wifiScanRunning) {

    sendMessage(
      "Disconnect the TV and finish any active Wi-Fi operation "
      "before changing home Wi-Fi."
    );

    return;
  }

  String newSsid = server.arg("ssid");
  String newPassword = server.arg("password");

  newSsid.trim();

  if (newSsid.isEmpty() || newSsid.length() > 32) {
    sendMessage(
      "Please enter a valid Wi-Fi network name (1–32 characters)."
    );
    return;
  }

  // Retain the previous password if the user leaves
  // the password field empty for the same network.
  if (newSsid != cfg.ssid || !newPassword.isEmpty()) {
    cfg.password = newPassword;
  }

  cfg.ssid = newSsid;
  wifiFailureCount = 0;
  wifiNextRetryAt = 0;
  wifiAttemptActive = false;

  saveConfig();

  // Keep the setup AP running. Start exactly one STA attempt.
  startHomeWifiAttempt("credentials saved");

  sendMessage(
    "Wi-Fi credentials saved. The ESP32 is connecting to your "
    "home network. The setup hotspot should remain available. "
    "If your phone disconnects, reconnect to the TV-CONTROLLER network."
  );
}

// ============================================================
// OTHER WEB HANDLERS
// ============================================================

static void handlePair() {

  Serial.println("[WEB] Pair request received.");

  // Pairing is only allowed after explicitly disconnecting
  // the current TV, or when no TV has been paired before.
  if (tvConnectionEnabled ||
      loungeConnected ||
      disconnectTvRequested ||
      loungeNetworkBusy ||
      wifiScanRunning ||
      pairRequested) {

    sendMessage(
      "A TV connection or another operation is active. "
      "Disconnect the existing TV before pairing another TV."
    );

    return;
  }

  if (WiFi.status() != WL_CONNECTED) {

    sendMessage(
      "Connect the ESP32 to home Wi-Fi before pairing a TV."
    );

    return;
  }

  String code = server.arg("code");

  code.trim();
  code.replace(" ", "");
  code.replace("-", "");

  if (code.length() < 4 || code.length() > 32) {

    sendMessage("The pairing code does not look valid.");

    return;
  }

  pendingPairCode = code;
  pairRequested = true;

  statusLine = "Pairing request queued";

  sendMessage(
    "Pairing request accepted. Waiting for YouTube pairing."
  );
}

static void handleSettings() {
  cfg.autoSkip = server.arg("autoskip") == "1";
  Serial.printf("[WEB] Auto-skip changed to %s.\n", cfg.autoSkip ? "ON" : "OFF");

  saveConfig();

  sendMessage("Settings saved.");
}

static void handleSkip() {

  if (!tvConnectionEnabled || !loungeConnected) {

    sendMessage("Connect the TV before requesting an ad skip.");

    return;
  }

  Serial.println("[WEB] Manual skip request queued.");

  skipRequested = true;

  sendMessage("Manual skip request queued.");
}

static void handleDisconnectTV() {

  Serial.println("[WEB] TV disconnect requested.");

  if (cfg.screenId.isEmpty()) {

    sendMessage("No saved TV pairing exists.");

    return;
  }

  if (!tvConnectionEnabled && !loungeConnected) {

    sendMessage("TV is already disconnected.");

    return;
  }

  // Disable automatic reconnect immediately.
  tvConnectionEnabled = false;

  // The Lounge task will close its current operation safely
  // and reset the active session.
  disconnectTvRequested = true;

  // Cancel any outstanding skip operation.
  skipRequested = false;
  autoSkipPending = false;

  statusLine = "Disconnecting TV";

  sendMessage(
    "TV disconnection requested. "
    "Home Wi-Fi and saved pairing credentials are preserved."
  );
}


static void handleReconnectTV() {

  Serial.println("[WEB] TV reconnect requested.");

  if (cfg.screenId.isEmpty() ||
      cfg.loungeToken.isEmpty()) {

    sendMessage(
      "No saved TV pairing exists. Pair a TV first."
    );

    return;
  }

  if (wifiScanRunning || loungeNetworkBusy ||
      disconnectTvRequested || pairRequested) {

    sendMessage(
      "Another operation is currently active."
    );

    return;
  }

  if (tvConnectionEnabled && loungeConnected) {

    sendMessage("TV is already connected.");

    return;
  }

  // Revalidate the saved authorization before attempting another bind.
  tvConnectionEnabled = true;
  loungeTokenRefreshRequired = true;

  resetLoungeSession();

  loungeFailureCount = 0;
  loungeNextRetryAt = 0;

  statusLine = "Reconnecting to saved TV";

  sendMessage(
    "Reconnection requested. Using the saved TV pairing."
  );
}

static void handleUnpair() {

  if (tvConnectionEnabled ||
      loungeConnected ||
      disconnectTvRequested ||
      loungeNetworkBusy) {

    sendMessage(
      "Disconnect the TV and wait for disconnection to finish "
      "before forgetting its pairing."
    );

    return;
  }

  cfg.screenId = "";
  cfg.loungeToken = "";
  cfg.tvName = "";

  tvConnectionEnabled = false;

  pairRequested = false;
  skipRequested = false;
  autoSkipPending = false;

  saveConfig();

  resetLoungeSession();
  resetPlaybackData();

  statusLine = "TV pairing forgotten";

  sendMessage(
    "TV pairing erased. Your home Wi-Fi settings were retained."
  );
}

static void handleReset() {
  clearAllConfig();

  // Do not stop the setup access point.
  WiFi.mode(WIFI_AP_STA);

  sendMessage(
    "All saved settings erased. The setup hotspot remains active. "
    "Reboot the ESP32 before configuring again."
  );
}

// ============================================================
// WEB SERVER
// ============================================================

static void startWebServer() {
  server.on("/", HTTP_GET, handleRoot);

  server.on("/api/status", HTTP_GET, handleStatus);

  server.on(
    "/api/networks/scan",
    HTTP_POST,
    handleNetworkScanStart
  );

  server.on(
    "/api/networks",
    HTTP_GET,
    handleNetworks
  );

  server.on("/wifi", HTTP_POST, handleWifiSave);
  server.on("/pair", HTTP_POST, handlePair);
  server.on("/disconnect", HTTP_POST, handleDisconnectTV);
  server.on("/reconnect", HTTP_POST, handleReconnectTV);
  server.on("/settings", HTTP_POST, handleSettings);
  server.on("/skip", HTTP_POST, handleSkip);
  server.on("/unpair", HTTP_POST, handleUnpair);
  server.on("/reset", HTTP_POST, handleReset);
  server.on("/api/skip", HTTP_POST, handleApiSkip);
  server.on("/api/seek", HTTP_POST, handleApiSeek);
  server.on("/api/speed", HTTP_POST, handleApiSpeed);

  server.onNotFound([]() {
    server.send(404, "text/plain", "Not found");
  });

  server.begin();

  Serial.println("Web server started on port 80.");
}

// ============================================================
// HOME WI-FI CONNECTION MANAGER
// ============================================================

// This function never disables the SoftAP. It starts one station attempt
// and returns immediately; WiFi.begin() is asynchronous.
static uint32_t wifiBackoffMs() {
  // 2, 4, 8, 16, 30, 60 seconds, with bounded random jitter.
  const uint32_t steps[] = {2000, 4000, 8000, 16000, 30000, 60000};
  uint8_t index = wifiFailureCount;
  if (index >= sizeof(steps) / sizeof(steps[0])) index = sizeof(steps) / sizeof(steps[0]) - 1;
  uint32_t base = steps[index];
  uint32_t jitter = esp_random() % (base / 5 + 1);
  return base - base / 10 + jitter;
}

static void startHomeWifiAttempt(const char *reason) {
  if (cfg.ssid.isEmpty()) {
    wifiAttemptActive = false;
    statusLine = "Choose home Wi-Fi in setup page";
    return;
  }
  if (WiFi.status() == WL_CONNECTED) {
    wifiAttemptActive = false;
    wifiFailureCount = 0;
    wifiNextRetryAt = 0;
    statusLine = "Home Wi-Fi connected";
    return;
  }
  if (wifiScanRunning || loungeNetworkBusy) {
    wifiNextRetryAt = millis() + 1500;
    return;
  }
  if (WiFi.getMode() != WIFI_AP_STA) WiFi.mode(WIFI_AP_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(false);
  WiFi.disconnect(false, false);
  delay(30);

  ++wifiAttemptNumber;
  wifiAttemptStartedAt = millis();
  lastWifiRetry = wifiAttemptStartedAt;
  wifiAttemptActive = true;
  wifiNextRetryAt = 0;
  statusLine = "Connecting to home Wi-Fi";
  Serial.printf("[WIFI] Attempt %lu (%s), SSID length=%u, AP clients=%u\n",
                (unsigned long)wifiAttemptNumber, reason ? reason : "retry",
                (unsigned)cfg.ssid.length(), (unsigned)WiFi.softAPgetStationNum());
  WiFi.begin(cfg.ssid.c_str(), cfg.password.c_str());
}

static void connectHomeWifi() {
  startHomeWifiAttempt("boot");
}

static void maintainWifi() {
  const uint32_t now = millis();
  // A completed asynchronous scan must not block reconnects forever if
  // the phone leaves the portal before polling /api/networks. Keep its
  // results available; handleNetworks() will consume and delete them.
  if (wifiScanRunning && WiFi.scanComplete() != WIFI_SCAN_RUNNING) {
    wifiScanRunning = false;
  }
  const wl_status_t current = WiFi.status();
  if ((int)current != lastLoggedWifiStatus) {
    lastLoggedWifiStatus = (int)current;
    Serial.printf("[WIFI] status=%d mode=%d AP clients=%u\n", (int)current,
                  (int)WiFi.getMode(), (unsigned)WiFi.softAPgetStationNum());
  }
  if (current == WL_CONNECTED) {
    if (wifiAttemptActive || wifiFailureCount != 0) {
      Serial.printf("[WIFI] Connected: IP=%s gateway=%s RSSI=%d dBm\n",
                    WiFi.localIP().toString().c_str(), WiFi.gatewayIP().toString().c_str(), WiFi.RSSI());
    }
    wifiAttemptActive = false;
    wifiFailureCount = 0;
    wifiNextRetryAt = 0;
    if (statusLine.startsWith("Connecting") || statusLine.startsWith("Retrying") ||
        statusLine.startsWith("Home Wi-Fi connection")) statusLine = "Home Wi-Fi connected";
    return;
  }
  if (wifiScanRunning || loungeNetworkBusy) return;

  if (wifiAttemptActive) {
    if (now - wifiAttemptStartedAt < WIFI_CONNECT_TIMEOUT_MS) return;
    Serial.printf("[WIFI] Attempt timed out after %lu ms; preserving setup AP.\n",
                  (unsigned long)(now - wifiAttemptStartedAt));
    wifiAttemptActive = false;
    WiFi.disconnect(false, false);
    if (wifiFailureCount < 10) ++wifiFailureCount;
    wifiNextRetryAt = now + wifiBackoffMs();
    statusLine = "Home Wi-Fi timed out; retry scheduled";
    return;
  }
  if (cfg.ssid.isEmpty()) return;
  if (wifiNextRetryAt == 0) wifiNextRetryAt = now + 1000;
  if ((int32_t)(now - wifiNextRetryAt) < 0) return;
  wifiNextRetryAt = 0;
  startHomeWifiAttempt("scheduled retry");
}

// ============================================================
// YOUTUBE HTTPS
// ============================================================

// All short YouTube HTTPS requests use one transport policy.
// NOTE: setInsecure() is retained because this source does not contain a
// maintained CA bundle. TLS is encrypted but the server certificate is NOT
// authenticated. For a shipped product, install a current CA bundle.
static void configureYouTubeTLS(WiFiClientSecure &client, uint32_t timeoutMs = 12000) {
  client.setInsecure();
  client.setTimeout(timeoutMs);
  client.setHandshakeTimeout(12);
}

static bool httpsPostForm(const String &path, const String &form,
                          String &response, int &httpStatus) {
  response = "";
  httpStatus = 0;
  if (WiFi.status() != WL_CONNECTED || wifiScanRunning) return false;

  WiFiClientSecure client;
  configureYouTubeTLS(client, 12000);
  HTTPClient http;
  const String url = String("https://www.youtube.com") + path;
  loungeNetworkBusy = true;
  bool began = http.begin(client, url);
  if (!began) {
    loungeNetworkBusy = false;
    Serial.println("[HTTPS] HTTPClient begin failed");
    return false;
  }
  http.setConnectTimeout(12000);
  http.setTimeout(15000);
  http.setReuse(false);
  http.addHeader("Content-Type", "application/x-www-form-urlencoded");
  http.addHeader("Origin", "https://www.youtube.com");
  http.addHeader("User-Agent", "Mozilla/5.0 (ESP32; Arduino)");
  http.addHeader("Accept", "*/*");

  httpStatus = http.POST(form);
  bool transportOk = httpStatus > 0;
  if (transportOk) {
    int length = http.getSize();
    if (length > 16384) {
      Serial.printf("[HTTPS] Refusing oversized response: %d bytes\n", length);
      transportOk = false;
    } else {
      response = http.getString();
      if (response.length() > 16384) { response = ""; transportOk = false; }
    }
  } else {
    Serial.printf("[HTTPS] Transport error %d: %s\n", httpStatus,
                  http.errorToString(httpStatus).c_str());
  }
  http.end();
  client.stop();
  loungeNetworkBusy = false;
  Serial.printf("[HTTPS] POST %s -> %d, response=%u bytes\n",
                path.c_str(), httpStatus, (unsigned)response.length());
  return transportOk;
}


// ============================================================
// YOUTUBE PAIRING
// ============================================================

static bool loungePair(const String &code) {
  String response;
  int status = 0;

  String form =
    "pairing_code=" + urlEncode(code);

  statusLine = "Pairing with YouTube";

  if (
    !httpsPostForm(
      "/api/lounge/pairing/get_screen",
      form,
      response,
      status
    ) ||
    status != 200
  ) {
    statusLine = "Pairing failed HTTP " + String(status);

    Serial.printf(
      "Pairing failed HTTP %d: %s\n",
      status,
      response.c_str()
    );

    return false;
  }

  JsonDocument doc;

  if (deserializeJson(doc, response)) {
    statusLine = "Invalid pairing response";
    return false;
  }

  JsonObject screen = doc["screen"];

  if (screen.isNull()) {
    statusLine = "YouTube did not return a paired screen";
    return false;
  }

String newScreenId = screen["screenId"] | "";
String newLoungeToken = screen["loungeToken"] | "";
String newTVName = screen["name"] | "YouTube TV";

if (
  newScreenId.isEmpty() ||
  newLoungeToken.isEmpty()
) {
  statusLine = "Pairing response incomplete";
  return false;
}

// Only replace the existing saved pairing after the
// new pairing response has been fully validated.
cfg.screenId = newScreenId;
cfg.loungeToken = newLoungeToken;
cfg.tvName = newTVName;

saveConfig();

resetLoungeSession();

tvConnectionEnabled = true;
disconnectTvRequested = false;

statusLine = "Paired with " + cfg.tvName;

  saveConfig();
  resetLoungeSession();

  statusLine = "Paired with " + cfg.tvName;

  Serial.printf(
    "Paired with TV: %s\n",
    cfg.tvName.c_str()
  );

  return true;
}

static bool loungeRefreshToken() {
  if (cfg.screenId.isEmpty()) return false;

  String response;
  int status = 0;

  String form =
    "screen_ids=" + urlEncode(cfg.screenId);

  if (
    !httpsPostForm(
      "/api/lounge/pairing/get_lounge_token_batch",
      form,
      response,
      status
    ) ||
    status != 200
  ) {
    Serial.printf(
      "Token refresh failed HTTP %d\n",
      status
    );

    return false;
  }

  JsonDocument doc;

  if (deserializeJson(doc, response)) {
    return false;
  }

  JsonObject screen = doc["screens"][0];

  String token = screen["loungeToken"] | "";
  String refreshedScreenId = screen["screenId"] | cfg.screenId;

  if (token.isEmpty() || refreshedScreenId.isEmpty()) {
    Serial.println("[LOUNGE] Token refresh response missing screenId/token.");
    return false;
  }

  cfg.screenId = refreshedScreenId;
  cfg.loungeToken = token;
  saveConfig();

  loungeTokenRefreshRequired = false;
  loungeTokenLastRefreshMs = millis();
  Serial.println("[LOUNGE] Lounge token refreshed successfully.");

  return true;
}

// ============================================================
// YOUTUBE LOUNGE SESSION
// ============================================================

static String loungeCommonQuery() {
  return
    "name=" + urlEncode("ESP32 TV Controller") +
    "&loungeIdToken=" + urlEncode(cfg.loungeToken) +
    "&SID=" + urlEncode(sessionId) +
    "&AID=" + String(lastEventId) +
    "&gsessionid=" + urlEncode(gsessionId) +
    "&device=REMOTE_CONTROL&app=youtube-desktop&VER=8&v=2";
}

// ============================================================
// LOUNGE HTTP RESPONSE HELPERS
// ============================================================

static bool loungeReadLine(
  WiFiClientSecure &client,
  String &line,
  uint32_t timeoutMs
) {
  line = "";
  uint32_t started = millis();

  while (millis() - started < timeoutMs) {
    while (client.available()) {
      char c = (char)client.read();

      if (c == '\n') {
        line.trim();
        return true;
      }

      if (c != '\r' && line.length() < 512) {
        line += c;
      }
    }

    if (!client.connected() && !client.available()) {
      return false;
    }

    delay(1);
  }

  return false;
}

static bool loungeReadExact(
  WiFiClientSecure &client,
  size_t count,
  String &output,
  uint32_t timeoutMs
) {
  size_t initialLength = output.length();
  uint32_t started = millis();

  while (
    output.length() - initialLength < count &&
    millis() - started < timeoutMs
  ) {
    while (
      client.available() &&
      output.length() - initialLength < count
    ) {
      output += (char)client.read();
    }

    if (!client.connected() && !client.available()) {
      break;
    }

    delay(1);
  }

  return output.length() - initialLength == count;
}

static bool loungeReadChunkTerminator(
  WiFiClientSecure &client
) {
  uint32_t started = millis();
  int position = 0;

  while (millis() - started < 2000) {
    if (client.available()) {
      char c = (char)client.read();

      if (
        (position == 0 && c == '\r') ||
        (position == 1 && c == '\n')
      ) {
        position++;

        if (position == 2) {
          return true;
        }
      } else {
        return false;
      }
    } else if (!client.connected()) {
      return false;
    } else {
      delay(1);
    }
  }

  return false;
}

static bool loungeReadHeaders(
  WiFiClientSecure &client,
  int &httpStatus,
  int &contentLength,
  bool &chunked
) {
  httpStatus = 0;
  contentLength = -1;
  chunked = false;

  String statusLine;

  if (!loungeReadLine(client, statusLine, 10000)) {
    Serial.println("[LOUNGE] HTTP status line timeout.");
    return false;
  }

  int space = statusLine.indexOf(' ');

  if (space >= 0) {
    httpStatus = statusLine.substring(space + 1).toInt();
  }

  while (true) {
    String header;

    if (!loungeReadLine(client, header, 10000)) {
      Serial.println("[LOUNGE] HTTP header timeout.");
      return false;
    }

    if (header.isEmpty()) {
      break;
    }

    String lower = header;
    lower.toLowerCase();

    if (lower.startsWith("content-length:")) {
      contentLength = lower.substring(15).toInt();
    }

    if (
      lower.startsWith("transfer-encoding:") &&
      lower.indexOf("chunked") >= 0
    ) {
      chunked = true;
    }
  }

  Serial.printf(
    "[LOUNGE] HTTP=%d Content-Length=%d Chunked=%d\n",
    httpStatus,
    contentLength,
    chunked
  );

  return true;
}

static void parseLoungeEvents(const String &jsonText);

// ============================================================
// LOUNGE APPLICATION FRAME PARSER
// ============================================================

// HTTP transfer encoding is decoded before this function is called.
// This function parses YouTube's own length-prefixed event frames.

static void loungeConsumeFrames(String &buffer) {
  while (buffer.length() > 0) {
    int newline = buffer.indexOf('\n');

    if (newline < 0) {
      return;
    }

    String lengthText = buffer.substring(0, newline);
    lengthText.trim();

    if (lengthText.isEmpty()) {
      buffer.remove(0, newline + 1);
      continue;
    }

    char *endPointer = nullptr;

    long frameLength = strtol(
      lengthText.c_str(),
      &endPointer,
      10
    );

    if (
      endPointer == lengthText.c_str() ||
      *endPointer != '\0' ||
      frameLength <= 0 ||
      frameLength > 50000
    ) {
      Serial.printf(
        "[LOUNGE] Invalid frame prefix: %s\n",
        lengthText.c_str()
      );

      buffer.remove(0, newline + 1);
      continue;
    }

    size_t frameStart = newline + 1;

    if (
      buffer.length() - frameStart <
      (size_t)frameLength
    ) {
      // The frame is incomplete. Wait for more network data.
      return;
    }

    String json = buffer.substring(
      frameStart,
      frameStart + frameLength
    );

    buffer.remove(
      0,
      frameStart + frameLength
    );

    json.trim();

    if (!json.isEmpty()) {
      Serial.println("[DEBUG] Decoded Lounge event:");
      Serial.println(json);

      parseLoungeEvents(json);
    }
    // Remove optional separators between frames.
    while (
      buffer.startsWith("\r") ||
      buffer.startsWith("\n")
    ) {
      buffer.remove(0, 1);
    }
  }
}

// ============================================================
// LOUNGE INITIAL SESSION CONNECTION
// ============================================================

static bool loungeConnectSession() {
  // A failed/partial previous bind must never leak old session identifiers
  // into the next attempt.
  sessionId = "";
  gsessionId = "";
  lastEventId = -1;
  commandOffset = 1;
  nowPlayingRequested = false;

  if (
    cfg.screenId.isEmpty() ||
    cfg.loungeToken.isEmpty()
  ) {
    Serial.println("[LOUNGE] Missing pairing credentials.");
    return false;
  }

  WiFiClientSecure client;

  if (WiFi.status() != WL_CONNECTED || wifiScanRunning) return false;
  configureYouTubeTLS(client, 15000);
  loungeNetworkBusy = true;

  Serial.println("[LOUNGE] Connecting to YouTube bind endpoint...");

  if (!client.connect("www.youtube.com", 443)) {
    Serial.println("[LOUNGE] TLS connection failed.");
    loungeNetworkBusy = false;
    statusLine = "Cannot reach YouTube";
    return false;
  }

  String body =
    "app=web&mdx-version=3&name=" +
    urlEncode("ESP32 TV Controller") +
    "&id=" + urlEncode(cfg.screenId) +
    "&device=REMOTE_CONTROL&capabilities=que%2Cdsdtr%2Catp%2Cvsp" +
    "&magnaKey=cloudPairedDevice&ui=false" +
    "&deviceContext=user_agent%3Ddunno%26window_width_points%3D%26window_height_points%3D%26os_name%3Dandroid%26ms%3D" +
    "&theme=cl&loungeIdToken=" +
    urlEncode(cfg.loungeToken);

  client.print(
    "POST /api/lounge/bc/bind?RID=1&VER=8&CVER=1&auth_failure_option=send_error HTTP/1.1\r\n"
  );

  client.print("Host: www.youtube.com\r\n");
  client.print("User-Agent: ESP32-TV-Controller/1.0\r\n");
  client.print("Content-Type: application/x-www-form-urlencoded\r\n");
  client.print("Origin: https://www.youtube.com\r\n");
  client.print("Accept: */*\r\n");
  client.print("Connection: close\r\n");

  client.printf(
    "Content-Length: %u\r\n\r\n",
    (unsigned)body.length()
  );

  client.print(body);

  int httpStatus = 0;
  int contentLength = -1;
  bool chunked = false;

  if (
    !loungeReadHeaders(
      client,
      httpStatus,
      contentLength,
      chunked
    )
  ) {
    client.stop();
    loungeNetworkBusy = false;
    return false;
  }

  if (httpStatus != 200) {
    String errorBody;
    if (contentLength > 0 && contentLength <= 2048) {
      loungeReadExact(client, (size_t)contentLength, errorBody, 2500);
    }
    Serial.printf("[LOUNGE] Bind failed: HTTP %d; body=%s\n",
                  httpStatus, errorBody.substring(0, 240).c_str());
    if (httpStatus == 400 || httpStatus == 401 ||
        httpStatus == 403 || httpStatus == 410) {
      loungeTokenRefreshRequired = true;
      statusLine = "YouTube rejected saved token; refreshing";
    }
    client.stop();
    loungeNetworkBusy = false;
    return false;
  }

  String response;
  response.reserve(2048);

  bool bodyOk = false;

  if (chunked) {
    // Decode HTTP chunked transfer encoding.
    uint32_t started = millis();

    while (
      millis() - started < 12000 &&
      response.length() < 50000
    ) {
      String chunkSizeLine;

      if (!loungeReadLine(client, chunkSizeLine, 5000)) {
        break;
      }

      int extension = chunkSizeLine.indexOf(';');

      if (extension >= 0) {
        chunkSizeLine.remove(extension);
      }

      chunkSizeLine.trim();

      if (chunkSizeLine.isEmpty()) {
        continue;
      }

      char *endPointer = nullptr;

      unsigned long chunkSize = strtoul(
        chunkSizeLine.c_str(),
        &endPointer,
        16
      );

      if (
        endPointer == chunkSizeLine.c_str() ||
        chunkSize > 50000 ||
        response.length() + chunkSize > 50000
      ) {
        Serial.println("[LOUNGE] Invalid HTTP chunk.");
        client.stop();
        loungeNetworkBusy = false;
        return false;
      }

      if (chunkSize == 0) {
        bodyOk = true;
        break;
      }

      if (
        !loungeReadExact(
          client,
          chunkSize,
          response,
          7000
        )
      ) {
        Serial.println("[LOUNGE] Incomplete HTTP chunk.");
        client.stop();
        loungeNetworkBusy = false;
        return false;
      }

      if (!loungeReadChunkTerminator(client)) {
        Serial.println("[LOUNGE] Invalid chunk terminator.");
        client.stop();
        loungeNetworkBusy = false;
        return false;
      }
    }

    bodyOk = bodyOk || response.length() > 0;

  } else if (contentLength >= 0) {
    bodyOk = loungeReadExact(
      client,
      (size_t)contentLength,
      response,
      12000
    );

  } else {
    // Fallback for a response without Content-Length.
    uint32_t started = millis();

    while (
      millis() - started < 10000 &&
      response.length() < 50000
    ) {
      while (
        client.available() &&
        response.length() < 50000
      ) {
        response += (char)client.read();
      }

      if (!client.connected() && !client.available()) {
        break;
      }

      delay(1);
    }

    bodyOk = response.length() > 0;
  }

  client.stop();
  loungeNetworkBusy = false;

  if (!bodyOk || response.isEmpty()) {
    Serial.println("[LOUNGE] Bind response body was empty.");
    return false;
  }

  Serial.printf(
    "[LOUNGE] Bind response received: %u bytes\n",
    (unsigned)response.length()
  );

  // Parse YouTube's application-level frames.
  loungeConsumeFrames(response);

  loungeConnected =
    !sessionId.isEmpty() &&
    !gsessionId.isEmpty();

  Serial.printf(
    "[LOUNGE] SID: %s | gsessionid: %s | Last event: %ld\n",
    sessionId.isEmpty() ? "MISSING" : "RECEIVED",
    gsessionId.isEmpty() ? "MISSING" : "RECEIVED",
    lastEventId
  );

  if (loungeConnected) {
    statusLine = "YouTube Lounge session established";
    Serial.println("[LOUNGE] Session successfully established.");
    return true;
  }

  statusLine = "Bind succeeded but session IDs missing";

  Serial.println(
    "[LOUNGE] HTTP succeeded, but session IDs were not received."
  );

  return false;
}

// ============================================================
// YOUTUBE COMMANDS
// ============================================================
static bool loungeSendCommand(
    const String &command,
    const String &parameterName = "",
    const String &parameterValue = ""
) {
  if (!loungeConnected || sessionId.isEmpty() || gsessionId.isEmpty()) return false;
  if (WiFi.status() != WL_CONNECTED || wifiScanRunning || loungeNetworkBusy) return false;

  WiFiClientSecure client;
  configureYouTubeTLS(client, 10000);
  HTTPClient http;
  const uint32_t currentOffset = commandOffset;
  const uint32_t rid = currentOffset + 1;
  String url = String("https://www.youtube.com/api/lounge/bc/bind?") +
               loungeCommonQuery() + "&CVER=1&RID=" + String(rid) +
               "&auth_failure_option=send_error";
  String body = "count=1&ofs=" + String(currentOffset) +
                "&req0__sc=" + urlEncode(command);
  if (!parameterName.isEmpty()) {
    body += "&req0_" + urlEncode(parameterName) + "=" + urlEncode(parameterValue);
  }

  loungeNetworkBusy = true;
  if (!http.begin(client, url)) {
    loungeNetworkBusy = false;
    return false;
  }
  http.setConnectTimeout(10000);
  http.setTimeout(10000);
  http.setReuse(false);
  http.addHeader("Content-Type", "application/x-www-form-urlencoded");
  int code = http.POST(body);

  // The POST may have reached YouTube even if the response was lost.
  // Consume the offset after every attempted POST to avoid reusing it
  // for a different command after an ambiguous timeout.
  commandOffset = rid;

  http.end();
  client.stop();
  loungeNetworkBusy = false;

  Serial.printf("[LOUNGE] Command %s -> HTTP %d RID=%lu\n",
                command.c_str(), code, (unsigned long)rid);
  if (code == 200) {
    // HTTP 200 confirms server acceptance, not TV-side execution.
    return true;
  }
  if (code == 400 || code == 401 || code == 403 || code == 410) {
    resetLoungeSession();
    loungeTokenRefreshRequired = true;
    statusLine = "YouTube session rejected; refreshing token";
  }
  return false;
}


// ============================================================
// AD SESSION CONTROLLER
// ============================================================

static bool adSignalIsFresh() {
    return adLastSignalAtMs != 0 &&
           (uint32_t)(millis() - adLastSignalAtMs) <= AD_SIGNAL_FRESH_MS;
}

static void beginAdInstance(const char *source) {
    const uint32_t now = millis();

    const bool sameBreak =
        adBreakActive &&
        (
            (adEndObserved &&
             (uint32_t)(now - adEndedAtMs) <= AD_BREAK_GAP_GRACE_MS) ||
            (adPlaying &&
             adLastSignalAtMs != 0 &&
             (uint32_t)(now - adLastSignalAtMs) <= AD_BREAK_GAP_GRACE_MS)
        );

    if (!sameBreak) {
        ++adBreakCount;
        if (adBreakCount == 0) adBreakCount = 1;
        adBreakStartedAtMs = now;
        Serial.printf("[AD BREAK] New break #%lu\n",
                      (unsigned long)adBreakCount);
    } else {
        Serial.printf("[AD BREAK] Consecutive ad detected in break #%lu\n",
                      (unsigned long)adBreakCount);
    }

    ++adInstanceId;
    if (adInstanceId == 0) adInstanceId = 1;

    adInstanceStartedAtMs = now;
    adPlaying = true;
    adEndObserved = false;
    adBreakActive = true;
    adEndedAtMs = 0;
    adLastSignalAtMs = now;

    // Never carry skip eligibility over from the preceding ad.
    adSkipEnabled = false;
    adSkippable = false;
    adSkipStateKnown = false;
    adSkippableStateKnown = false;
    skipAttemptAdInstance = adInstanceId;
    skipAttemptCount = 0;
    lastSkipMs = 0;

    adCurrentTime = 0.0f;
    adDuration = 0.0f;
    adTitle = "Advertisement";
    adStatus = "Advertisement";

    // Pending commands belong to one ad instance only.
    autoSkipPending = false;
    pendingAutoSkipAdInstance = 0;
    pendingAutoSkipQueuedAtMs = 0;

    Serial.printf("[AD] Instance #%lu started via %s\n",
                  (unsigned long)adInstanceId,
                  source ? source : "unknown event");
}

static void finishCurrentAd(const char *source) {
    const uint32_t now = millis();

    if (!adPlaying && adEndObserved) {
        // Duplicate end event. Do not create a new ad identity.
        adEndedAtMs = now;
        adLastSignalAtMs = now;
        return;
    }

    adPlaying = false;
    adEndObserved = true;
    adEndedAtMs = now;
    adLastSignalAtMs = now;
    adBreakActive = true;  // Keep the break open during the inter-ad gap.

    adSkipEnabled = false;
    adSkippable = false;
    adSkipStateKnown = false;
    adSkippableStateKnown = false;

    autoSkipPending = false;
    pendingAutoSkipAdInstance = 0;
    pendingAutoSkipQueuedAtMs = 0;
    autoAdSeekPending = false;
    pendingAdSeekInstance = 0;
    pendingAdSeekQueuedAtMs = 0;

    adStatus = "Ad ended; checking for next ad";
    adCurrentTime = 0.0f;
    adDuration = 0.0f;
    adTitle = "";

    Serial.printf("[AD] Instance #%lu ended via %s; break grace=%lu ms\n",
                  (unsigned long)adInstanceId,
                  source ? source : "unknown event",
                  (unsigned long)AD_BREAK_GAP_GRACE_MS);
}

static void maintainAdBreakState() {
    if (!adBreakActive || adPlaying || !adEndObserved || adEndedAtMs == 0) {
        return;
    }

    if ((uint32_t)(millis() - adEndedAtMs) > AD_BREAK_GAP_GRACE_MS) {
        adBreakActive = false;
        adStatus = "No active ad break";
        adTitle = "";
        adCurrentTime = 0.0f;
        adDuration = 0.0f;
        Serial.printf("[AD BREAK] Break #%lu closed after grace period\n",
                      (unsigned long)adBreakCount);
    }
}

static void tryAutomaticAdSkip() {
    if (!cfg.autoSkip || !loungeConnected || !adPlaying ||
        !adSkipEnabled || !adSignalIsFresh() || adInstanceId == 0) {
        return;
    }

    if (skipAttemptAdInstance != adInstanceId) {
        skipAttemptAdInstance = adInstanceId;
        skipAttemptCount = 0;
        lastSkipMs = 0;
    }

    if (autoSkipPending || skipAttemptCount >= AD_SKIP_MAX_ATTEMPTS) {
        return;
    }

    const uint32_t now = millis();
    if (skipAttemptCount > 0 &&
        (uint32_t)(now - lastSkipMs) < AD_SKIP_RETRY_INTERVAL_MS) {
        return;
    }

    autoSkipPending = true;
    pendingAutoSkipAdInstance = adInstanceId;
    pendingAutoSkipQueuedAtMs = now;

    Serial.printf("[AUTO SKIP] Queued attempt %u/%u for ad instance #%lu\n",
                  (unsigned)(skipAttemptCount + 1),
                  (unsigned)AD_SKIP_MAX_ATTEMPTS,
                  (unsigned long)adInstanceId);
}

static void tryAutomaticAdSeek() {
    if (!cfg.autoSkip || !loungeConnected || !adPlaying ||
        !adSignalIsFresh() || adInstanceId == 0 ||
        adDuration <= 0.0f || !isfinite(adDuration) ||
        !isfinite(adCurrentTime) ||
        lastAdSeekCommandInstance == adInstanceId ||
        (autoAdSeekPending && pendingAdSeekInstance == adInstanceId)) {
        return;
    }

    const uint32_t now = millis();
    const uint32_t adAge = (uint32_t)(now - adInstanceStartedAtMs);

    if (skipAttemptAdInstance != adInstanceId) {
        skipAttemptAdInstance = adInstanceId;
        skipAttemptCount = 0;
        lastSkipMs = 0;
    }

    const bool skipAttemptsExhausted =
        skipAttemptCount >= AD_SKIP_MAX_ATTEMPTS;
    const bool confirmedUnskippable =
        adSkippableStateKnown && !adSkippable;

    // Always exhaust a few native skip attempts first when YouTube says the
    // skip control is enabled. For a confirmed unskippable ad, do not wait.
    if (adSkipEnabled && !skipAttemptsExhausted) return;
    if (!confirmedUnskippable && !skipAttemptsExhausted &&
        adAge < AD_SEEK_UNKNOWN_GRACE_MS) {
        return;
    }
    if (adSkipEnabled && skipAttemptCount > 0 &&
        (uint32_t)(now - lastSkipMs) < AD_SKIP_RETRY_INTERVAL_MS) {
        return;
    }

    // A seek target is only safe when the main-video timeline is known.
    // The worker re-evaluates this on every cycle, so a late nowPlaying
    // position sample does not permanently lose the ad-seek opportunity.
    if (lastPlaybackPositionSampleMs == 0 ||
        (uint32_t)(now - lastPlaybackPositionSampleMs) > PLAYBACK_POSITION_FRESH_MS ||
        !playbackHasVideo || playbackDuration <= 0.0f ||
        !isfinite(playbackDuration) || !isfinite(playbackCurrentTime)) {
        return;
    }

    autoAdSeekPending = true;
    pendingAdSeekInstance = adInstanceId;
    pendingAdSeekQueuedAtMs = now;
    Serial.printf("[AD SEEK] Queued fallback for ad #%lu; confirmedUnskippable=%s; skipAttempts=%u; ad %.2f/%.2f s\n",
                  (unsigned long)adInstanceId,
                  confirmedUnskippable ? "YES" : "NO",
                  (unsigned)skipAttemptCount,
                  adCurrentTime,
                  adDuration);
}

static void processAutomaticAdSeek() {
    const uint32_t now = millis();
    if (!autoAdSeekPending) return;
    const uint32_t targetAd = pendingAdSeekInstance;
    const bool skipFallbackReady =
        skipAttemptAdInstance == targetAd &&
        skipAttemptCount >= AD_SKIP_MAX_ATTEMPTS;

    if (!loungeConnected || !cfg.autoSkip || !adPlaying || targetAd == 0 ||
        targetAd != adInstanceId ||
        (adSkipEnabled && !skipFallbackReady) ||
        (uint32_t)(now - pendingAdSeekQueuedAtMs) > AD_SEEK_QUEUE_MAX_AGE_MS ||
        adDuration <= 0 || !isfinite(adDuration) ||
        lastPlaybackPositionSampleMs == 0 ||
        (uint32_t)(now - lastPlaybackPositionSampleMs) > PLAYBACK_POSITION_FRESH_MS ||
        !playbackHasVideo || playbackDuration <= 0 || !isfinite(playbackDuration)) {
        autoAdSeekPending = false;
        pendingAdSeekInstance = 0;
        pendingAdSeekQueuedAtMs = 0;
        return;
    }
    if (WiFi.status() != WL_CONNECTED || wifiScanRunning || loungeNetworkBusy ||
        seekVerificationPending || seekRequested) return;

    const float remainingAd = fmaxf(0.0f, adDuration - adCurrentTime);
    // Use the last confirmed main-video sample. The interpolated clock keeps
    // advancing while an ad overlay is active and would overestimate the base.
    const float currentVideoPosition = playbackCurrentTime;
    float targetPosition = currentVideoPosition + remainingAd +
                           AD_SEEK_TARGET_MARGIN_SECONDS;
    if (targetPosition > playbackDuration) targetPosition = playbackDuration;
    if (!isfinite(currentVideoPosition) || !isfinite(targetPosition) ||
        targetPosition <= currentVideoPosition + 0.25f) {
        autoAdSeekPending = false;
        pendingAdSeekInstance = 0;
        pendingAdSeekQueuedAtMs = 0;
        lastAdSeekCommandInstance = targetAd;
        Serial.println("[AD SEEK] No safe forward target available for this ad.");
        return;
    }

    // Mark before sending: an HTTP timeout may still mean YouTube received it.
    autoAdSeekPending = false;
    pendingAdSeekInstance = 0;
    pendingAdSeekQueuedAtMs = 0;
    lastAdSeekCommandInstance = targetAd;

    Serial.printf("[AD SEEK] Sending seekTo for ad #%lu: video %.2f -> %.2f (remaining ad %.2f s)\n",
                  (unsigned long)targetAd, currentVideoPosition, targetPosition, remainingAd);

    // Serialize automatic ad seeks with manual seeks and speed changes. Verify
    // against a fresh post-command playback sample; HTTP 200 alone is not proof
    // that the TV applied the seek.
    seekVerificationPending = true;
    seekVerificationRefreshRequested = false;
    seekVerificationTarget = targetPosition;
    seekVerificationGeneration = playbackGeneration;
    seekVerificationStartedAtMs = millis();
    seekVerificationBaselineSampleId = playbackPositionSampleId;
    seekResult = "Ad seek sent; waiting for TV position confirmation";

    if (loungeSendCommand("seekTo", "newTime", String(targetPosition, 2))) {
        statusLine = "Ad fast-forward seek accepted; verifying TV position";
        Serial.println("[AD SEEK] Command accepted by server; TV-side execution is not yet confirmed.");
    } else {
        seekVerificationPending = false;
        seekVerificationRefreshRequested = false;
        statusLine = "Ad fast-forward seek outcome uncertain; not retrying this ad";
        seekResult = statusLine;
    }
}

static void processAutomaticAdSkip() {
    if (!autoSkipPending) return;

    const uint32_t now = millis();

    // The request is valid only for the exact ad instance that queued it.
    if (!cfg.autoSkip ||
        !loungeConnected ||
        !adPlaying ||
        !adSkipEnabled ||
        !adSignalIsFresh() ||
        pendingAutoSkipAdInstance == 0 ||
        pendingAutoSkipAdInstance != adInstanceId ||
        (uint32_t)(now - pendingAutoSkipQueuedAtMs) > AD_SKIP_QUEUE_MAX_AGE_MS) {

        Serial.println("[AUTO SKIP] Cancelled: ad ended, changed, or event became stale.");
        autoSkipPending = false;
        pendingAutoSkipAdInstance = 0;
        pendingAutoSkipQueuedAtMs = 0;
        return;
    }

    if (WiFi.status() != WL_CONNECTED ||
        wifiScanRunning ||
        loungeNetworkBusy) {
        return;
    }

    const uint32_t targetAd = adInstanceId;

    // Mark before the network call. A timeout may mean the server received
    // the command even if the ESP32 did not receive the response.
    autoSkipPending = false;
    pendingAutoSkipAdInstance = 0;
    pendingAutoSkipQueuedAtMs = 0;
    lastSkipCommandAdInstance = targetAd;
    skipAttemptAdInstance = targetAd;
    if (skipAttemptCount < 255) ++skipAttemptCount;
    lastSkipMs = now;

    Serial.printf("[AUTO SKIP] Sending skipAd attempt %u/%u for ad instance #%lu\n",
                  (unsigned)skipAttemptCount,
                  (unsigned)AD_SKIP_MAX_ATTEMPTS,
                  (unsigned long)targetAd);

    if (loungeSendCommand("skipAd")) {
        statusLine = "Automatic ad skip command accepted by server";
        Serial.println("[AUTO SKIP] HTTP accepted; TV-side execution is not confirmed. A bounded retry will follow if the ad remains active.");
    } else {
        statusLine = "Automatic ad skip outcome uncertain; bounded retry scheduled";
        Serial.println("[AUTO SKIP] Outcome uncertain; command will be retried at most three times for this ad.");
    }
}

// Execute user-requested media controls only from the Lounge worker task.
// Commands are discarded if playback/ad state changed while they were queued.
static void processPlaybackControls() {
  const uint32_t now = millis();
  const bool eventFresh = lastPlaybackEventMs != 0 &&
      (uint32_t)(now - lastPlaybackEventMs) <= PLAYBACK_CONTROL_FRESH_MS;
  const bool positionFresh = lastPlaybackPositionSampleMs != 0 &&
      (uint32_t)(now - lastPlaybackPositionSampleMs) <= PLAYBACK_CONTROL_FRESH_MS;
  const bool normalPlayback = playbackState == 1 || playbackState == 2;
  const bool safeSeekPlayback = loungeConnected && eventFresh && positionFresh &&
      playbackHasVideo && playbackDuration > 0 && isfinite(playbackDuration) &&
      (normalPlayback || adPlaying);
  // setPlaybackSpeed does not depend on a position sample. Do not let an
  // outstanding seek-verification wait block a separate speed command.
  const bool safeNormalPlayback = loungeConnected && eventFresh &&
      playbackHasVideo && playbackDuration > 0 && isfinite(playbackDuration) &&
      normalPlayback && !adPlaying && !adBreakActive;

  // Verify any previously accepted seek before reporting it as successful.
  if (seekVerificationPending) {
    if (!loungeConnected || seekVerificationGeneration != playbackGeneration) {
      seekVerificationPending = false;
      seekVerificationRefreshRequested = false;
      seekResult = "Seek verification cancelled: playback context changed";
    } else {
      const uint32_t elapsed = now - seekVerificationStartedAtMs;
      if (!seekVerificationRefreshRequested && elapsed >= SEEK_VERIFY_REFRESH_AFTER_MS) {
        seekVerificationRefreshRequested = true;
        if (!loungeSendCommand("getNowPlaying")) {
          Serial.println("[SEEK] Position refresh request failed; awaiting normal playback events.");
        }
      }
      if (seekVerificationPending && elapsed >= SEEK_VERIFY_TIMEOUT_MS) {
        seekVerificationPending = false;
        seekVerificationRefreshRequested = false;
        seekResult = "Seek sent, but TV position could not be verified";
        statusLine = seekResult;
        Serial.println("[SEEK] Verification timed out; no blind retry will be sent.");
      }
    }
  }

  // Atomically take the coalesced relative seek request from the web task.
  bool takeSeek = false;
  float delta = 0.0f;
  uint32_t queuedAt = 0;
  uint32_t queuedGeneration = 0;
  portENTER_CRITICAL(&playbackControlMux);
  if (seekRequested && !seekVerificationPending) {
    takeSeek = true;
    delta = pendingSeekDelta;
    queuedAt = seekQueuedAtMs;
    queuedGeneration = seekQueuedGeneration;
    seekRequested = false;
    pendingSeekDelta = 0.0f;
    seekQueuedAtMs = 0;
  }
  portEXIT_CRITICAL(&playbackControlMux);

  if (takeSeek) {
    if ((uint32_t)(now - queuedAt) > SEEK_QUEUE_MAX_AGE_MS) {
      seekResult = "Seek cancelled: request expired in queue";
      statusLine = seekResult;
    } else if (queuedGeneration != playbackGeneration || !safeSeekPlayback ||
               !isfinite(delta) || delta == 0.0f) {
      seekResult = "Seek cancelled: video or playback state changed";
      statusLine = seekResult;
    } else {
      const float current = getLivePlaybackPosition();
      float target = current + delta;
      if (target < 0.0f) target = 0.0f;
      if (target > playbackDuration) target = playbackDuration;

      if (!isfinite(current) || !isfinite(target) || fabsf(target - current) < 0.75f) {
        seekResult = "Seek not needed: already at requested boundary";
        statusLine = seekResult;
      } else {
        // Arm verification before POST. Event parsing is performed by this same
        // Lounge worker, so the next position update is unambiguously post-send.
        seekVerificationPending = true;
        seekVerificationRefreshRequested = false;
        seekVerificationTarget = target;
        seekVerificationGeneration = playbackGeneration;
        seekVerificationStartedAtMs = millis();
        seekVerificationBaselineSampleId = playbackPositionSampleId;
        seekResult = "Sending seek; waiting for TV confirmation";

        if (loungeSendCommand("seekTo", "newTime", String(target, 2))) {
          statusLine = "Seek command accepted; verifying TV position";
          Serial.printf("[SEEK] Sent relative %+0.2fs: %.2f -> %.2f\n",
                        delta, current, target);
        } else {
          seekVerificationPending = false;
          seekVerificationRefreshRequested = false;
          seekResult = "Seek command failed or outcome uncertain; not retrying";
          statusLine = seekResult;
        }
      }
    }
  }

  // Playback-rate controls are independent of seek verification.
  if (speedRequested) {
    const float speed = requestedPlaybackSpeed;
    speedRequested = false;
    if (!safeNormalPlayback ||
        !(fabsf(speed - 1.0f) < 0.01f || fabsf(speed - 1.25f) < 0.01f ||
          fabsf(speed - 1.5f) < 0.01f || fabsf(speed - 2.0f) < 0.01f)) {
      statusLine = "Speed change cancelled: playback state changed";
    } else {
      if (loungeSendCommand("setPlaybackSpeed", "playbackSpeed", String(speed, 2))) {
        statusLine = "Playback speed command accepted; waiting for TV confirmation";
        Serial.printf("[SPEED] Sent setPlaybackSpeed %.2fx; awaiting onPlaybackSpeedChanged\n",
                      speed);
        // PyYtLounge requests now-playing after a speed-change event. Mirror
        // that behaviour so the dashboard can refresh the reported rate.
        if (!loungeSendCommand("getNowPlaying")) {
          Serial.println("[SPEED] getNowPlaying refresh failed; awaiting speed event.");
        }
      } else {
        statusLine = "Playback speed command failed or outcome uncertain";
        Serial.printf("[SPEED] setPlaybackSpeed %.2fx failed or outcome uncertain\n", speed);
      }
    }
  }
}

// ============================================================
// YOUTUBE LOUNGE EVENT PARSER
// ============================================================

static void parseLoungeEvents(const String &jsonText) {

    JsonDocument doc;

    DeserializationError error =
        deserializeJson(doc, jsonText);

    if (error) {

        Serial.printf(
            "[EVENT] JSON parsing failed: %s\n",
            error.c_str()
        );

        return;
    }

    JsonArrayConst events = doc.as<JsonArrayConst>();

    if (events.isNull()) {

        Serial.println(
            "[EVENT] Expected an event array."
        );

        return;
    }

    for (JsonVariantConst event : events) {

        if (!event.is<JsonArrayConst>()) {
            continue;
        }

        JsonArrayConst entry =
            event.as<JsonArrayConst>();

        if (entry.size() < 2) {
            continue;
        }

        long eventId = entry[0].as<long>();

        JsonArrayConst message =
            entry[1].as<JsonArrayConst>();

        if (message.isNull() || message.size() < 1) {
            continue;
        }

        String type = jsonString(message[0]);

        JsonVariantConst data;

        if (message.size() > 1) {
            data = message[1];
        }

        // Lounge may replay an already-consumed event after a reconnect or
        // duplicate frame. Ignore old IDs so stale ad transitions cannot
        // resurrect an ended ad or overwrite a newer ad's skip flags.
        if (eventId >= 0 && lastEventId >= 0 && eventId <= lastEventId) {
            Serial.printf("[EVENT] Ignoring duplicate/out-of-order event ID=%ld (last=%ld)\n",
                          eventId, lastEventId);
            continue;
        }

        if (eventId >= 0) lastEventId = eventId;
        lastEvent = type;
        totalLoungeEvents++;

        Serial.printf(
            "\n[EVENT] ID=%ld TYPE=%s\n",
            eventId,
            type.c_str()
        );


        // ====================================================
        // SESSION ID
        // ====================================================

        if (type == "c") {

            if (data.is<const char*>()) {

                sessionId = data.as<String>();

                Serial.println(
                    "[LOUNGE] SID received."
                );
            }

            continue;
        }


        // ====================================================
        // GROUP SESSION ID
        // ====================================================

        if (type == "S") {

            if (data.is<const char*>()) {

                gsessionId = data.as<String>();

                Serial.println(
                    "[LOUNGE] GSESSIONID received."
                );
            }

            continue;
        }


// ====================================================
// PLAYBACK STATE CHANGE
// ====================================================

if (type == "onStateChange") {

    updatePlaybackData(data);

    const int stateCode = jsonInt(data["state"],
                                  jsonInt(data["playerState"], -1));
    if (stateCode == 1081) {
        if (!adPlaying || adEndObserved) {
            beginAdInstance("onStateChange:1081");
        } else {
            adLastSignalAtMs = millis();
        }
        const float adTime = jsonFloat(data["currentTime"], -1.0f);
        if (adTime >= 0.0f) adCurrentTime = adTime;
        if (!data["isSkipEnabled"].isNull()) {
            adSkipEnabled = jsonBool(data["isSkipEnabled"]);
            adSkipStateKnown = true;
        }
        if (!data["isSkippable"].isNull()) {
            adSkippable = jsonBool(data["isSkippable"]);
            adSkippableStateKnown = true;
        }
        adStatus = "Advertisement";
        tryAutomaticAdSkip();
        tryAutomaticAdSeek();
    } else if (stateCode == 1082) {
        finishCurrentAd("onStateChange:1082");
    }

    Serial.printf(
        "[PLAYBACK] State=%s Time=%.2f Duration=%.2f\n",
        playbackStateText.c_str(),
        getLivePlaybackPosition(),
        playbackDuration
    );

    continue;
}


// ====================================================
// NOW PLAYING
// ====================================================

if (type == "nowPlaying") {

    updatePlaybackData(data);
    if (adPlaying) {
        tryAutomaticAdSkip();
        tryAutomaticAdSeek();
    }

    Serial.println("[NOW PLAYING] Information received.");

    Serial.printf(
        "Video ID: %s\n",
        videoId.c_str()
    );

    Serial.printf(
        "Position: %.2f / %.2f\n",
        getLivePlaybackPosition(),
        playbackDuration
    );

    Serial.printf(
        "State: %s\n",
        playbackStateText.c_str()
    );

    continue;
}


        // ====================================================
        // AD STATE CHANGE
        // ====================================================

        if (type == "onAdStateChange") {
            const int adState = jsonInt(data["adState"], -1);
            const float currentTime = jsonFloat(data["currentTime"], -1.0f);
            const uint32_t now = millis();

            if (adState == 1081) {
                if (!adPlaying || adEndObserved) {
                    beginAdInstance("onAdStateChange:1081");
                } else {
                    adLastSignalAtMs = now;
                }

                if (currentTime >= 0) adCurrentTime = currentTime;

                if (!data["isSkipEnabled"].isNull()) {
                    adSkipEnabled = jsonBool(data["isSkipEnabled"]);
                    adSkipStateKnown = true;
                }
                if (!data["isSkippable"].isNull()) {
                    adSkippable = jsonBool(data["isSkippable"]);
                    adSkippableStateKnown = true;
                }

                adStatus = "Advertisement";
                Serial.printf(
                    "[AD STATE] 1081: ad=%lu time=%.3f skipKnown=%s skipEnabled=%s break=%s\n",
                    (unsigned long)adInstanceId,
                    currentTime,
                    adSkipStateKnown ? "YES" : "NO",
                    adSkipEnabled ? "YES" : "NO",
                    adBreakActive ? "YES" : "NO"
                );

                tryAutomaticAdSkip();
                tryAutomaticAdSeek();

            } else if (adState == 1082) {
                finishCurrentAd("onAdStateChange:1082");

            } else {
                // Unknown ad-state values are diagnostic only. Do not
                // guess whether the current ad or break has ended.
                adLastSignalAtMs = now;
                Serial.printf("[AD STATE] Unknown state=%d; preserving known state\n",
                              adState);

                if (!data["isSkipEnabled"].isNull() && adPlaying) {
                    adSkipEnabled = jsonBool(data["isSkipEnabled"]);
                    adSkipStateKnown = true;
                        tryAutomaticAdSkip();
                        tryAutomaticAdSeek();
                }
            }

            continue;
        }

        // ====================================================
        // AD PLAYING
        // ====================================================

        if (type == "adPlaying") {
            String title = jsonString(data["adTitle"], "Advertisement");
            const float currentTime = jsonFloat(data["currentTime"], -1.0f);
            const float duration = jsonFloat(data["duration"], -1.0f);
            const uint32_t now = millis();

            // Some firmware/player versions may not emit a separate 1082
            // between consecutive ads. Detect a clear clock reset or title
            // change as a new ad instance, but do not split on minor jitter.
            bool newAdInstance = (!adPlaying || adEndObserved);

            if (!newAdInstance &&
                currentTime >= 0.0f &&
                adCurrentTime > 1.0f &&
                currentTime + 0.25f < adCurrentTime) {
                newAdInstance = true;
            }

            if (!newAdInstance &&
                !title.isEmpty() &&
                !adTitle.isEmpty() &&
                title != adTitle &&
                title != "Advertisement" &&
                adTitle != "Advertisement") {
                newAdInstance = true;
            }

            if (newAdInstance) {
                beginAdInstance("adPlaying");
            } else {
                adLastSignalAtMs = now;
            }

            if (currentTime >= 0) adCurrentTime = currentTime;
            if (duration >= 0) adDuration = duration;
            if (!title.isEmpty()) adTitle = title;
            adStatus = title.isEmpty() ? "Advertisement" : title;

            if (!data["isSkippable"].isNull()) {
                adSkippable = jsonBool(data["isSkippable"]);
                adSkippableStateKnown = true;
            }

            if (!data["isSkipEnabled"].isNull()) {
                adSkipEnabled = jsonBool(data["isSkipEnabled"]);
                adSkipStateKnown = true;
            }

            Serial.printf(
                "[AD PLAYING] Break=%lu Ad=%lu Title=%s Time=%.3f Duration=%.3f Skippable=%s SkipKnown=%s SkipEnabled=%s\n",
                (unsigned long)adBreakCount,
                (unsigned long)adInstanceId,
                adTitle.c_str(),
                currentTime,
                duration,
                adSkippable ? "YES" : "NO",
                adSkipStateKnown ? "YES" : "NO",
                adSkipEnabled ? "YES" : "NO"
            );

            tryAutomaticAdSkip();
            tryAutomaticAdSeek();
            continue;
        }

        // ====================================================
        // TV DISCONNECTED
        // ====================================================

        if (type == "loungeScreenDisconnected") {

            Serial.println(
                "[LOUNGE] TV disconnected."
            );

            resetLoungeSession();

            statusLine = "TV disconnected";

            continue;
        }


        // ====================================================
        // PLAYBACK METADATA EVENTS
        // ====================================================

        if (type == "onVideoQualityChanged" ||
            type == "onPlaybackSpeedChanged") {

            updatePlaybackData(data);

            Serial.printf(
                "[PLAYBACK META] type=%s quality=%s speed=%s\n",
                type.c_str(), videoQuality.c_str(), playbackSpeed.c_str()
            );
            continue;
        }

        // ====================================================
        // NORMAL INFORMATIONAL EVENTS
        // ====================================================

        if (
            type == "noop" ||
            type == "loungeStatus" ||
            type == "onAutoplayModeChanged" ||
            type == "onPlaylistModeChanged" ||
            type == "onAudioTrackChanged" ||
            type == "onVideoQualityChanged" ||
            type == "onPlaybackSpeedChanged" ||
            type == "onHasPreviousNextChanged" ||
            type == "autoplayUpNext" ||
            type == "playlistModified"
        ) {

            // These are normal YouTube events.
            // They do not indicate a protocol failure.

            continue;
        }


        // ====================================================
        // UNKNOWN EVENTS
        // ====================================================

        Serial.printf(
            "[EVENT] Unhandled event type: %s\n",
            type.c_str()
        );
    }


    // ========================================================
    // SESSION STATUS
    // ========================================================

    if (
        !sessionId.isEmpty() &&
        !gsessionId.isEmpty()
    ) {

        loungeConnected = true;
    }
}

// ============================================================
// YOUTUBE LOUNGE EVENT SUBSCRIPTION
// ============================================================

static void loungeSubscribeOnce() {
  if (
    !loungeConnected ||
    sessionId.isEmpty() ||
    gsessionId.isEmpty()
  ) {
    return;
  }

  if (WiFi.status() != WL_CONNECTED || wifiScanRunning || loungeNetworkBusy) return;
  WiFiClientSecure client;
  configureYouTubeTLS(client, 12000);
  loungeNetworkBusy = true;

  if (!client.connect("www.youtube.com", 443)) {
    Serial.println("[LOUNGE] Event stream TLS connection failed.");
    loungeNetworkBusy = false;
    resetLoungeSession();
    loungeNextRetryAt = millis() + 5000;
    return;
  }

  String path =
    "/api/lounge/bc/bind?" +
    loungeCommonQuery() +
    "&RID=rpc&CI=0&TYPE=xmlhttp";

  client.print("GET " + path + " HTTP/1.1\r\n");
  client.print("Host: www.youtube.com\r\n");
  client.print("User-Agent: ESP32-TV-Controller/1.0\r\n");
  client.print("Accept: */*\r\n");
  client.print("Connection: keep-alive\r\n\r\n");

  int httpStatus = 0;
  int contentLength = -1;
  bool chunked = false;

  if (
    !loungeReadHeaders(
      client,
      httpStatus,
      contentLength,
      chunked
    )
  ) {
    Serial.println("[LOUNGE] Could not read event stream headers.");
    client.stop();
    loungeNetworkBusy = false;
    resetLoungeSession();
    loungeNextRetryAt = millis() + 5000;
    return;
  }

  if (httpStatus != 200) {
    Serial.printf(
      "[LOUNGE] Event stream returned HTTP %d.\n",
      httpStatus
    );

    client.stop();
    loungeNetworkBusy = false;

    if (httpStatus == 400 || httpStatus == 401 ||
        httpStatus == 403 || httpStatus == 410) {
      resetLoungeSession();
      loungeTokenRefreshRequired = true;
      statusLine = "Lounge session rejected; refreshing token";
    } else {
      loungeNextRetryAt = millis() + 5000;
      statusLine = "YouTube event stream unavailable; retry scheduled";
    }
    return;
  }

  Serial.printf(
    "[LOUNGE] Event stream opened. Chunked=%d Content-Length=%d\n",
    chunked,
    contentLength
  );

  String pending;

  pending.reserve(4096);

  uint32_t started = millis();
  uint32_t lastDataAt = started;

  size_t totalBytes = 0;

  // Keep this subscription open for a bounded period, then reconnect.
  // A quiet stream is not itself proof that the session has failed.

  const uint32_t STREAM_DURATION_MS = 15000;   // bounded poll window
  const uint32_t STREAM_IDLE_MS = 8000;        // recover from silent/dead socket
  const size_t MAX_STREAM_BYTES = 60000;

  if (chunked) {
    // --------------------------------------------------------
    // HTTP CHUNKED STREAM
    // --------------------------------------------------------

    while (
      client.connected() &&
      millis() - started < STREAM_DURATION_MS &&
      totalBytes < MAX_STREAM_BYTES
    ) {
      String sizeLine;

      if (!loungeReadLine(client, sizeLine, STREAM_IDLE_MS)) {
        break;
      }

      int extension = sizeLine.indexOf(';');

      if (extension >= 0) {
        sizeLine.remove(extension);
      }

      sizeLine.trim();

      if (sizeLine.isEmpty()) {
        continue;
      }

      char *endPointer = nullptr;

      unsigned long chunkSize = strtoul(
        sizeLine.c_str(),
        &endPointer,
        16
      );

      if (
        endPointer == sizeLine.c_str() ||
        chunkSize > MAX_STREAM_BYTES ||
        totalBytes + chunkSize > MAX_STREAM_BYTES
      ) {
        Serial.println("[LOUNGE] Invalid event-stream HTTP chunk.");
        break;
      }

      if (chunkSize == 0) {
        Serial.println("[LOUNGE] HTTP chunk stream ended.");
        break;
      }

      String chunk;
      chunk.reserve(chunkSize);

      if (
        !loungeReadExact(
          client,
          chunkSize,
          chunk,
          STREAM_IDLE_MS
        )
      ) {
        Serial.println("[LOUNGE] Event-stream chunk timed out.");
        break;
      }

      totalBytes += chunk.length();
      lastDataAt = millis();

      pending += chunk;

      // Parse any complete Lounge frames.
      loungeConsumeFrames(pending);

      if (!loungeReadChunkTerminator(client)) {
        Serial.println("[LOUNGE] Event-stream chunk terminator error.");
        break;
      }

      if (!loungeConnected || autoSkipPending) {
        break;
      }
    }

  } else if (contentLength >= 0) {
    // --------------------------------------------------------
    // CONTENT-LENGTH RESPONSE
    // --------------------------------------------------------

    String response;

    if (
      loungeReadExact(
        client,
        (size_t)contentLength,
        response,
        STREAM_DURATION_MS
      )
    ) {
      totalBytes = response.length();
      pending += response;
      loungeConsumeFrames(pending);
    } else {
      Serial.println("[LOUNGE] Incomplete Content-Length response.");
    }

  } else {
    // --------------------------------------------------------
    // NON-CHUNKED STREAM WITHOUT CONTENT-LENGTH
    // --------------------------------------------------------

    while (
      client.connected() &&
      millis() - started < STREAM_DURATION_MS &&
      totalBytes < MAX_STREAM_BYTES
    ) {
      while (
        client.available() &&
        totalBytes < MAX_STREAM_BYTES
      ) {
        pending += (char)client.read();
        totalBytes++;
        lastDataAt = millis();
      }
      loungeConsumeFrames(pending);

      if (!loungeConnected || autoSkipPending) {
        break;
      }
      if (millis() - lastDataAt > STREAM_IDLE_MS) {
        break;
      }

      delay(2);
    }
  }

  client.stop();
  loungeNetworkBusy = false;

  Serial.printf(
    "[LOUNGE] Event poll finished. Bytes=%u SID=%s gsessionid=%s\n",
    (unsigned)totalBytes,
    sessionId.isEmpty() ? "MISSING" : "OK",
    gsessionId.isEmpty() ? "MISSING" : "OK"
  );

  // Do not reset a valid session just because the event stream
  // completed a poll or remained quiet.
  if (
    sessionId.isEmpty() ||
    gsessionId.isEmpty()
  ) {
    resetLoungeSession();
    statusLine = "Lounge session lost; reconnecting";
  }
}

// ============================================================
// BACKGROUND YOUTUBE TASK
// ============================================================

static uint32_t loungeBackoffMs() {
  const uint32_t steps[] = {2000, 4000, 8000, 15000, 30000, 60000};
  uint8_t i = loungeFailureCount;
  if (i >= sizeof(steps) / sizeof(steps[0])) i = sizeof(steps) / sizeof(steps[0]) - 1;
  uint32_t base = steps[i];
  return base - base / 10 + (esp_random() % (base / 5 + 1));
}

static void loungeTask(void *parameter) {
  // Refresh at boot because the saved token may have expired while powered off.
  loungeTokenRefreshRequired = true;
  loungeTokenLastRefreshMs = 0;
  for (;;) {
    maintainAdBreakState();

        // --------------------------------------------------------
    // MANUAL TV DISCONNECTION
    // --------------------------------------------------------

    if (disconnectTvRequested) {

      // Never reset the session while an HTTPS request is active.
      if (loungeNetworkBusy) {
        vTaskDelay(pdMS_TO_TICKS(100));
        continue;
      }

      Serial.println("[LOUNGE] Completing manual TV disconnection.");

      resetLoungeSession();

      skipRequested = false;
      autoSkipPending = false;
  
      disconnectTvRequested = false;

      statusLine = "TV disconnected";

      Serial.println(
        "[LOUNGE] Disconnected. Saved pairing credentials retained."
      );

      vTaskDelay(pdMS_TO_TICKS(250));

      continue;
    }
    if (WiFi.status() != WL_CONNECTED) {
      if (loungeConnected) resetLoungeSession();
      vTaskDelay(pdMS_TO_TICKS(1000));
      continue;
    }
    if (wifiScanRunning || loungeNetworkBusy) {
      vTaskDelay(pdMS_TO_TICKS(250));
      continue;
    }
    if (pairRequested) {

      String code = pendingPairCode;

      pairRequested = false;

      if (!loungePair(code)) {

        Serial.println(
          "[LOUNGE] Pair operation failed; existing pairing preserved."
        );

      } else {

        loungeFailureCount = 0;
        loungeNextRetryAt = 0;

        tvConnectionEnabled = true;

        Serial.println("[LOUNGE] New TV paired successfully.");
      }
    }
    // --------------------------------------------------------
    // MANUAL DISCONNECT LOCK
    // --------------------------------------------------------

    // Do not automatically reconnect after the user has
    // explicitly disconnected the TV.
    if (!tvConnectionEnabled) {

      vTaskDelay(pdMS_TO_TICKS(500));

      continue;
    }
    if (cfg.screenId.isEmpty()) {
      vTaskDelay(pdMS_TO_TICKS(500));
      continue;
    }
    // Back off network retries, then refresh on boot, auth rejection, or every 10 days.
    if (loungeNextRetryAt && (int32_t)(millis() - loungeNextRetryAt) < 0) {
      vTaskDelay(pdMS_TO_TICKS(250));
      continue;
    }

    const uint32_t TOKEN_REFRESH_INTERVAL_MS =
        10UL * 24UL * 60UL * 60UL * 1000UL;
    const bool tokenRefreshDue =
        loungeTokenRefreshRequired ||
        cfg.loungeToken.isEmpty() ||
        loungeTokenLastRefreshMs == 0 ||
        (uint32_t)(millis() - loungeTokenLastRefreshMs) >= TOKEN_REFRESH_INTERVAL_MS;

    if (tokenRefreshDue) {
      statusLine = "Refreshing YouTube authorization";
      if (loungeRefreshToken()) {
        loungeFailureCount = 0;
        loungeNextRetryAt = 0;
      } else {
        if (loungeFailureCount < 10) ++loungeFailureCount;
        loungeNextRetryAt = millis() + loungeBackoffMs();
        statusLine = "YouTube token refresh failed; retry scheduled";
        vTaskDelay(pdMS_TO_TICKS(500));
        continue;
      }
    }
    if (!loungeConnected) {
      if (loungeNextRetryAt && (int32_t)(millis() - loungeNextRetryAt) < 0) {
        vTaskDelay(pdMS_TO_TICKS(250));
        continue;
      }
      if (!loungeConnectSession()) {
        if (loungeFailureCount < 10) ++loungeFailureCount;
        loungeNextRetryAt = millis() + loungeBackoffMs();
        statusLine = "YouTube session reconnecting";
        vTaskDelay(pdMS_TO_TICKS(250));
        continue;
      }
      loungeFailureCount = 0;
      loungeNextRetryAt = 0;
    }
    if (!nowPlayingRequested && loungeConnected) {
      if (loungeSendCommand("getNowPlaying")) {
        nowPlayingRequested = true;
        Serial.println("[LOUNGE] getNowPlaying command accepted.");
      }
    }
    if (skipRequested) {
      skipRequested = false;

      if (!loungeConnected) {
        statusLine = "TV is not connected";
      } else if (!adPlaying || !adSkipEnabled || !adSignalIsFresh()) {
        statusLine = "Skip unavailable or ad state is stale";
      } else if (adInstanceId == 0 ||
                 lastSkipCommandAdInstance == adInstanceId) {
        statusLine = "A skip command was already attempted for this ad";
      } else {
        lastSkipCommandAdInstance = adInstanceId;
        skipAttemptAdInstance = adInstanceId;
        if (skipAttemptCount < 255) ++skipAttemptCount;
        lastSkipMs = millis();
        if (loungeSendCommand("skipAd")) {
          statusLine = "Manual skip command accepted; automatic fallback remains active";
        } else {
          statusLine = "Manual skip outcome uncertain; automatic retry remains active";
        }
      }
    }

    loungeSubscribeOnce();

    // Re-evaluate on every worker cycle. Ad metadata and the main-video
    // position can arrive in separate Lounge events; do not lose a fallback
    // merely because one arrived before the other.
    if (adPlaying) {
      tryAutomaticAdSkip();
      tryAutomaticAdSeek();
    }

    // The event stream has released the network lock. Process queued actions
    // only after confirming the same ad instance is still active.
    processAutomaticAdSkip();
    processAutomaticAdSeek();
    processPlaybackControls();

    vTaskDelay(pdMS_TO_TICKS(250));
  }
}

// ============================================================
// SETUP
// ============================================================

void setup() {
  Serial.begin(115200);

  delay(300);

  pinMode(PIN_SETUP_BUTTON, INPUT_PULLUP);

  buttonWasDown =
    digitalRead(PIN_SETUP_BUTTON) == LOW;

  buttonDownAt =
    buttonWasDown ? millis() : 0;

  loadConfig();

  // The firmware owns retry timing. Avoid a second autonomous reconnect
  // mechanism competing with the state machine below.
  WiFi.setAutoReconnect(false);

  irrecv.enableIRIn();
  irsend.begin();

  // Start AP first, before connecting to home Wi-Fi.
  startSetupAP();

  // Start web portal.
  startWebServer();

  // Start home Wi-Fi connection without stopping AP.
  connectHomeWifi();

  // Let FreeRTOS schedule this blocking network worker. It must not pin
  // long YouTube TLS/event-stream operations to the same core as Wi-Fi
  // system work. The portal remains serviced by loop().
  BaseType_t taskOk = xTaskCreate(
    loungeTask,
    "loungeTask",
    16384,
    nullptr,
    1,
    nullptr
  );

  if (taskOk != pdPASS) {
    Serial.println("ERROR: Could not create Lounge task");

    statusLine = "Lounge task creation failed";
  }

  Serial.println();
  Serial.println("==================================");
  Serial.println("ESP32 TV CONTROLLER READY");
  Serial.printf("Setup Wi-Fi: %s\n", setupApName.c_str());
  Serial.printf("Setup password: %s\n", AP_PASSWORD);
  Serial.println("Setup address: http://192.168.7.1");
  Serial.println("==================================");
}

// ============================================================
// MAIN LOOP
// ============================================================

void loop() {
  // Keep this loop short: the HTTP portal is serviced here.
  server.handleClient();

  maintainWifi();

  // Keep the setup hotspot available.
  maintainSetupAP();

  if (WiFi.status() == WL_CONNECTED) {
    if (
      statusLine == "Connecting to saved home Wi-Fi" ||
      statusLine == "Connecting to home Wi-Fi" ||
      statusLine == "Retrying home Wi-Fi"
    ) {
      statusLine = "Home Wi-Fi connected";

      Serial.printf(
        "Home Wi-Fi connected. IP: %s\n",
        WiFi.localIP().toString().c_str()
      );
    }
  }

  // IR receiver.
  if (irrecv.decode(&irResults)) {
    lastIrCode =
      resultToHumanReadableBasic(&irResults);

    Serial.printf(
      "IR received: %s\n",
      lastIrCode.c_str()
    );

    irrecv.resume();
  }

  // Hold BOOT button for 5 seconds to erase configuration.
  bool down =
    digitalRead(PIN_SETUP_BUTTON) == LOW;

  if (down && !buttonWasDown) {
    buttonDownAt = millis();
  }

  if (
    down &&
    buttonDownAt &&
    millis() - buttonDownAt > 5000
  ) {
    Serial.println(
      "BOOT button held: erase configuration and reboot"
    );

    clearAllConfig();

    delay(250);

    ESP.restart();
  }

  if (!down) {
    buttonDownAt = 0;
  }

  buttonWasDown = down;

  delay(2);
}