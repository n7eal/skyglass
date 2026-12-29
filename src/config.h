#pragma once
// SkyGlass — build & user configuration.

#define FW_VERSION "1.19.5"   // shown on the web config page + Stats screen; bump on release
// ---------- Board selection ----------
// Everything hardware-specific (screen geometry, pin map, which peripherals exist)
// lives in src/boards/<board>.h. Pick one with a -D flag in platformio.ini; the
// 1.75" AMOLED board is the default so existing builds are unaffected.
#if defined(BOARD_WAVESHARE_P4_LCD_4C)
#  include "boards/waveshare_p4_lcd_4c.h"
#elif defined(BOARD_WAVESHARE_S3_AMOLED_175) || 1
#  include "boards/waveshare_s3_amoled_175.h"
#endif

// ---------- UI scaling ----------
// The UI was laid out by hand against the 466x466 panel, so absolute pixel offsets in
// ui.cpp are in that design space. UI_S() maps them onto whatever panel is built for.
// Both operands are compile-time constants, so on the 466 board this folds to the
// identity at compile time and the original build is bit-for-bit unaffected.
#define UI_DESIGN_W 466
#define UI_S(v)     (((int)(v) * SCREEN_W) / UI_DESIGN_W)

// ---------- Home location (default: Dénia, Spain) ----------
// Overridable at runtime via the captive portal (stored in NVS).
#define HOME_LAT_DEFAULT   38.8409
#define HOME_LON_DEFAULT    0.1059

// ---------- Radar ----------
#define RANGE_KM_DEFAULT    30.0f          // display range (outer ring). Query is wider, see below.
// Feed query radius = display range × MULT, clamped to [MIN, MAX]. Querying a bit wider than
// the display shows off-range traffic as edge arrows.
#define ADSB_QUERY_MULT     1.6f
#define ADSB_QUERY_MIN_KM   20.0f
#define ADSB_QUERY_MAX_KM   150.0f
static const float RANGE_STEPS_KM[] = {1.60934f, 4.82803f, 10.0f, 20.0f, 30.0f, 50.0f, 100.0f};
#define POLL_INTERVAL_MS    2000           // be gentle with the free API (>=1000)
#define POLL_INTERVAL_BATTERY_MS 5000      // slower polling when running on battery
#define MOTION_INTERP       1              // 1 = glyphs glide between polls; 0 = snap to new pos
#define AC_STALE_MS         15000          // keep the last contacts through brief empty feed responses
#define ALERT_FORGET_MS     (15UL * 60UL * 1000UL)  // "new" = not in range for this long (no re-ping on dropouts)
#define ALERT_MEMORY_SLOTS  256            // aircraft the alerts remember (8 B each, in PSRAM); oldest reused
#define ALERT_EMERG_REPING_MS (10UL * 60UL * 1000UL) // an emergency squawk pings again only after this long without one

// ---------- Weather forecast (Open-Meteo, no API key) ----------
#define WEATHER_REFRESH_MS  1800000UL      // 30 minutes; forecast data changes slowly
#define WX_RADAR_REFRESH_MS 300000UL       // RainViewer frames update about every 5 minutes
#define CLOUD_IMAGE_REFRESH_MS 600000UL    // EUMETSAT MTG cloud imagery; cache for 10 minutes
// Which geostationary satellite the cloud mode uses for the home position (sat_select.h).
// Sub-satellite longitudes (degrees east) of the satellites behind each image source.
#define CLOUD_SAT_LON_METEOSAT     0.0     // MTG-I (EUMETSAT, the current source)
#define CLOUD_SAT_LON_GOES_EAST  -75.2
#define CLOUD_SAT_LON_GOES_WEST -137.2
#define CLOUD_SAT_LON_HIMAWARI   140.7
// A satellite "sees" home when home is within this great-circle angle of the point under it.
// 70 deg leaves the satellite about 11 deg above the horizon: the image is stretched there,
// but still usable. Further out it is too oblique (and near 81 deg it sees nothing at all).
#define CLOUD_SAT_MAX_VIEW_DEG    70.0
// The global-mosaic fallback is only offered up to this latitude (no geostationary view
// of the polar caps).
#define CLOUD_GLOBAL_MAX_LAT      70.0
// A frame with fewer lit (non-black) pixels than this, inside the round view, is treated as
// blank and the last good frame stays up. Measured 11-20: a source with no data for the area
// gives 0 % (1077-byte JPEG), a GIBS frame missing its satellite layer but still drawing the
// coastline 2.8 %, a real night GeoColor frame ~17 %, daytime ~100 %.
#define CLOUD_BLANK_MAX_LIT_PCT    5
// NASA GIBS publishes geostationary frames every 10 min, about 1 h after capture (measured
// 11-20 midday; 1 h 20 m - 1 h 40 m seen 11-19), and for a frame it does not have yet answers
// with a coastline-only image (about 3.5 KB, treated as blank). Ask for the 10-minute frame
// this many minutes back first, then the two older ones if that is blank or fails. A frame no
// newer than the one already on screen is never fetched.
#define CLOUD_GIBS_LAG_MIN         70
#define CLOUD_GIBS_RETRY_LAG_MIN   90
#define CLOUD_GIBS_LAST_LAG_MIN   120
// When the newest GIBS frame is not published yet (it usually lands a few minutes later)
// and the older ones are no newer than the frame on screen, ask again after this long
// instead of waiting the full refresh, at most this many times in a row.
#define CLOUD_GIBS_NOT_READY_RETRY_MS  (3UL * 60UL * 1000UL)
#define CLOUD_GIBS_NOT_READY_TRIES     3
// A new GIBS frame can stay only partly filled in for several minutes after it first appears
// (seen 11-20: half the usual size, 40-48% of the round view lit where the full frame is about
// 94%). While a retry is still allowed, a frame lit less than this fraction of the shown frame
// counts as not ready; once the retries run out it is shown anyway, so a scene that really is
// darker is only delayed, never refused. Dusk dims frames gradually (78-88% seen), well above it.
#define CLOUD_GIBS_PARTIAL_RATIO       0.70f
// EUMETSAT: the Meteosat layer, and its frame list, read before each image to ask for the
// newest frame by its time (a request without a time returns a cached image that no longer
// changes). GeoColour works day and night: natural colour by day, clouds over city lights at
// night (the same idea as the GOES GeoColor from NASA GIBS).
#define CLOUD_EUM_LAYER     "mtg_fd%3Argb_geocolour"
#define CLOUD_EUM_CAPS_URL \
    "https://view.eumetsat.int/geoserver/mtg_fd/rgb_geocolour/ows?service=WMS&version=1.3.0&request=GetCapabilities"
// The Cloud Type RGB look used before (false colour by cloud type; daytime only, all black at
// night): swap "rgb_geocolour" for "rgb_cloudtype" in both lines above.
#define CLOUD_EUM_CAPS_MAX_BYTES  32768   // 6-7 KB on 11-21
// Treat the shown frame as the same view if home has moved less than this (degrees), so a
// GPS position that jitters does not fetch the same frame again, or let an older frame
// replace a newer one.
#define CLOUD_SAME_VIEW_DEG       0.05
// The cloud image box around home (src/cloud_box.h): 2 deg of latitude each way (about
// 444 km tall); the longitude span is widened by 1 / cos(latitude) so the box is the same
// size on the ground both ways, capped near the poles where no source reaches anyway
// (the widest any source needs is about 5.9 deg, at 70 deg latitude).
#define CLOUD_BOX_HALF_LAT_DEG      2.0
#define CLOUD_BOX_MAX_HALF_LON_DEG  6.0
// Meteosat frames get the firmware's own coastline drawn in (EUMETSAT draws only the first
// layer of a request, so it never sends one). One pixel wide, RGB565 as the JPEG decoder
// stores it: light grey, or dark grey where the picture under it is brighter than
// CLOUD_COAST_DARK_OVER (0-255), such as daytime cloud, where light grey would not show.
#define CLOUD_COAST_RGB565       0xDEDB
#define CLOUD_COAST_DARK_RGB565  0x39E7
#define CLOUD_COAST_DARK_OVER    140

#define LV_COLOR_DEPTH_BITS 16
#define BRIGHTNESS_DEFAULT  200            // 0..255, panel brightness via cmd 0x51
#define TZ_STR              "CET-1CEST,M3.5.0,M10.5.0/3"  // POSIX TZ (Spain) for local time/date
// Dimmed level after no touch for IDLE_DIM_MS. Per-board, because it depends on where
// the panel's backlight actually stops conducting -- see the P4 header.
#ifndef BRIGHTNESS_IDLE
#  define BRIGHTNESS_IDLE   25
#endif
// Lowest level the backlight will still light at. Anything between 1 and this is a dead
// zone: the screen reads as off while the firmware thinks it is dimmed. Zero is left
// alone -- it means "off" on purpose (face-down sleep, quiet-hours mode 2).
#ifndef BACKLIGHT_MIN_ON
#  define BACKLIGHT_MIN_ON  1
#endif
#define IDLE_DIM_MS         20000          // dim the screen after this long without a touch

// ---------- ADS-B API (free, non-commercial) ----------
// Internet feeds: airplanes.live and adsb.fi, tried in the order set on the config page
// ("Internet source order"); a receiver on your own network, if set, comes first.
// Poll cadence for the internet feeds (a local receiver keeps POLL_INTERVAL_MS).
#define ADSB_PUBLIC_POLL_MS        6700
// Hard cap on one feed request, connect + TLS + download + parse. A server that trickles
// its reply never trips the per-read timeout, and the TLS handshake's own default is 120 s,
// so without this one slow answer held the scope frozen for 30-40 s at a time.
#define ADSB_FETCH_DEADLINE_MS     9000
// Sitting on the clock screen this long pauses internet aircraft fetches (API allowance);
// they resume the moment another screen is shown. A local receiver keeps polling.
#define CLOCK_FEED_PAUSE_MS        180000UL  // 3 min
// Supervisor (runs on the UI task, which has its own 30 s task watchdog). It covers what
// the feed task's self-heal cannot: that only acts while WiFi reports connected, and only
// while the feed task itself is running.
#define SUP_WIFI_RECONNECT_MS      120000UL  // WiFi down this long -> WiFi.reconnect()
#define SUP_WIFI_REBOOT_MS         300000UL  // WiFi down this long -> restart (only after it had connected)
#define SUP_TASK_STALL_MS          240000UL  // feed task not looping this long -> restart
#define ADSB_TLS_HANDSHAKE_S       6        // NetworkClientSecure default is 120 s
// Same cap for every other HTTPS fetch that shares the feed task (weather, rain radar,
// clouds, map tiles, routes, photos). Their connect/read timeouts were short, but the TLS
// handshake kept its 120 s default: when the link stalled mid-handshake the whole feed
// task froze for two minutes -- no aircraft, and the >45 s self-heal could not run.
#define NET_TLS_HANDSHAKE_S        6
// airplanes.live: GET /v2/point/{lat}/{lon}/{radius_nm}, readsb format ("ac" list).
#define ADSB_AIRPLANES_HOST "api.airplanes.live"
// adsb.fi open data: GET /api/v3/lat/{lat}/lon/{lon}/dist/{nm} (max 250 NM), ADSBx-v2 format
// ("ac" list). No key; 1 request/s on public endpoints, and 4xx/429 replies count toward
// it -- "excessive invalid HTTP requests results in a temporary IP address restriction".
// Terms: personal, non-commercial use; credit adsb.fi with a link (About screen).
#define ADSB_FI_HOST        "opendata.adsb.fi"
// HTTP 429 from any feed: hold that feed off for its Retry-After (seconds), or this long if
// the header is missing, and use the other meanwhile. A long Retry-After can be real (a
// daily quota that resets at midnight UTC), and knocking every few minutes until then
// only collects more 429s. Capped at a day.
#define ADSB_429_DEFAULT_S  60
#define ADSB_429_MAX_S      86400
// HTTP 401/403 from a feed: it is refusing us (airplanes.live does this to non-feeders, and
// adsb.fi counts 4xx replies toward a temporary IP restriction). Asking again every poll
// only deepens a block, so leave that feed alone this long and use the other.
#define ADSB_REFUSED_HOLD_S 600      // 10 min
// A dump1090 / readsb / tar1090 receiver on your own network, set from the config page
// (blank = use the public feeds). This is the path every one of those serves the decoded
// picture on; the ADSB Exchange and PiAware images both include tar1090.
#define ADSB_LOCAL_PATH     "/tar1090/data/aircraft.json"
#define ADSB_USER_AGENT     "SkyGlass/" FW_VERSION " (hobby; +https://github.com/SilentWolf75/skyglass)"
#define ADSB_HTTPS_INSECURE 1               // 1 = setInsecure() (hobby). 0 = use pinned root CA.
// Rows the contact list will build. Bounded because each row is LVGL pool memory and
// the pool is fixed; the list is nearest-first so the cap keeps the contacts that matter.
// Measured on hardware at ~437 bytes per row, so the cap is worth ~10.5 KB of pool. At
// the couple of dozen contacts a local receiver typically shows it changes nothing; what
// it protects against is ADSB_MAX_AIRCRAFT in busy airspace, where 120 rows would want
// ~52 KB and the S3 only has ~21 KB of pool free once every screen has been visited.
// Overridable per board: the pool is a fixed slice of internal RAM and the S3's is both
// smaller and more contended than the P4's.
#ifndef UI_LIST_MAX_ROWS
#  define UI_LIST_MAX_ROWS  24
#endif

#define ADSB_MAX_AIRCRAFT   120             // hard cap parsed per poll (protect RAM in busy areas)
// When the primary feed answers cleanly but with zero aircraft, re-probe the fallback
// only every Nth poll. An empty sky is normal and can last hours; see AdsbClient::poll.
#define ADSB_EMPTY_RECHECK_POLLS 9          // 9 polls = ~1 min while empty

// ---------- Self-update (GitHub Pages, published by the web-flasher workflow) ----------
// The workflow stamps manifest.json with FW_VERSION and publishes firmware.bin beside
// it, so the device can compare versions and pull the image itself. Point these at your
// own fork's Pages site if you republish.
#define UPDATE_MANIFEST_URL  "https://silentwolf75.github.io/skyglass/manifest.json"
#define UPDATE_FIRMWARE_URL  "https://silentwolf75.github.io/skyglass/firmware.bin"
#define UPDATE_CHECK_INTERVAL_MS 21600000UL   // 6 h; releases are not that frequent

// ---------- Debug ----------
#define DEBUG_MEM           0               // 1 = print a [mem] heap/fps line every 5s on serial
