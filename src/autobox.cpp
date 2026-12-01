// ===========================================================================
//  FH4 ECO AT 1.0.0  -  an auto gearbox co-pilot for Forza Horizon 4
//  Copyright (C) 2026 Captain-Jas
//
//  This program is free software: you can redistribute it and/or modify it
//  under the terms of the GNU General Public License as published by the
//  Free Software Foundation, either version 3 of the License, or (at your
//  option) any later version.
//
//  ADDITIONAL TERMS under GNU GPL version 3 section 7(b):
//  Any modified version, fork or derivative work - including ports to other
//  Forza titles such as Forza Horizon 5 or Forza Horizon 6 - MUST keep the
//  original author attribution "Captain-Jas" in its source file headers, its
//  documentation and its startup banner, and MUST state that it is based on
//  this project. See LICENSE for the full wording.
//
//  This program is distributed in the hope that it will be useful, but
//  WITHOUT ANY WARRANTY; without even the implied warranty of
//  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
//  General Public License for more details.
//
//  You should have received a copy of the GNU General Public License along
//  with this program.  If not, see <https://www.gnu.org/licenses/>.
// ===========================================================================
// ============================================================================
//  autobox.cpp  -  the whole program, single translation unit
//  Plan A: pure keyboard injection. No game files touched, no driver needed.
//
//      FH4 "Data Out" UDP  ->  parse Dash packet  ->  shift decision  ->  SendInput
//
//  In-game prerequisites:
//      1. Settings -> Controls -> Transmission = MANUAL
//      2. Settings -> HUD and Gameplay -> Data Out = ON
//         IP = 127.0.0.1   Port = 5300   Format = Dash
//      3. Shift Up / Shift Down bound to the same keys as autobox.ini (E and Q)
//
//  Build (x64):  build.bat
//  Run:          fh4-autobox.exe [autobox.ini] [options]
//
//  Options:
//      --dry        decide but never send a key
//      --no-focus   do not require FH4 to be the foreground window
//      --dump       print the raw packet tail every heartbeat
//      --scan       per-byte statistics of the packet tail  (find real offsets)
//      --record F   write every datagram to F
//      --replay F   feed a recording back through the engine
//      --port N     listen on another UDP port
//      -v           verbose
// ============================================================================

#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#define _CRT_SECURE_NO_WARNINGS

#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>

#include <cstdint>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <cctype>
#include <ctime>

#include <string>
#include <map>
#include <deque>
#include <algorithm>
#include <vector>

#include "banner.h"

#pragma comment(lib, "ws2_32.lib")
#pragma comment(lib, "user32.lib")

// ---------------------------------------------------------------------------
// FH4 "Dash" packet.
//
// The game ships at least two revisions:
//    311 bytes : classic layout
//    324 bytes : this install (13 extra bytes somewhere in the middle, so every
//                absolute offset past the insertion point shifts)
//
// Bytes 0..231 are the same in both. The last bytes are always the control
// block, and its order is fixed:
//     ... RacePosition, Accel, Brake, Clutch, HandBrake, Gear, Steer,
//         NormalizedDrivingLine, NormalizedAIBrakeDifference
// so we address it from the END of the datagram. That is revision independent.
//
// If a future patch moves it again, run `--scan` and set off_accel / off_brake
// / off_gear in the ini. -1 = keep using the end-relative offset.
// ---------------------------------------------------------------------------
static constexpr int PKT_SLED = 232;

static constexpr int OFF_IS_RACE_ON = 0;    // int32
static constexpr int OFF_MAX_RPM    = 8;    // float
static constexpr int OFF_IDLE_RPM   = 12;   // float
static constexpr int OFF_RPM        = 16;   // float
static constexpr int OFF_CAR_ORDINAL = 212; // int32, car model id (stable per model)
static constexpr int OFF_NUM_CYL     = 228; // int32, 0 = electric vehicle

static constexpr int TAIL_ACCEL = 8;        // len - 8
static constexpr int TAIL_BRAKE = 7;        // len - 7
static constexpr int TAIL_GEAR  = 4;        // len - 4

static constexpr int OFF_SPEED_A = 244;
static constexpr int OFF_SPEED_B = 257;

static constexpr int SCAN_BYTES = 24;       // how many tail bytes --scan inspects

// ---------------------------------------------------------------------------
// Config
// ---------------------------------------------------------------------------
struct Config {
    int  port                = 5300;

    WORD key_up              = 'E';
    WORD key_down            = 'Q';
    int  tap_ms              = 45;

    int   cooldown_ms        = 140;      // gap after a CONFIRMED shift
    int   confirm_ms         = 600;
    int   confirm_frames     = 2;
    int   limit_retry_ms     = 2000;
    int   heartbeat_ms       = 100;      // live dashboard refresh

    float up_rpm_low         = 2200.0f;
    float up_rpm_high_ratio  = 0.95f;
    float curve_pow          = 1.60f;
    int   shift_lead_ms      = 120;      // shift this early to cover latency

    // ---- redline mode -----------------------------------------------------
    // At or above redline_thr the box stops using the fixed rpm schedule and
    // waits until the engine really stops pulling.
    float redline_thr        = 0.65f;    // 65% throttle switches mode
    float redline_min_ratio  = 0.72f;    // only consider it above maxr*this
    float redline_hard_ratio = 0.96f;    // unconditional shift above maxr*this
    int   redline_window_ms  = 800;      // spans several limiter bounce cycles
    float redline_flat_ratio = 0.05f;    // half-window mean difference allowed
    float redline_peak_ratio = 0.93f;    // must reach this fraction of the 30 s peak
    float redline_band_ratio = 0.15f;    // window spread, rejects gear steps

    int   kickdown_window_ms = 200;
    float kickdown_delta     = 0.45f;
    float kickdown_rpm_ratio = 0.72f;
    int   kickdown_max_steps = 4;        // hard cap; the real count is computed
    int   kickdown_gap_ms    = 90;
    float downsafe_ratio     = 0.90f;    // predicted rpm must stay under maxr*this
    float limiter_floor_ratio = 0.85f;   // never accept a learned limiter below maxr*this
    float gear_step_init     = 0.75f;    // until learned: ratio between gears
    int   kickdown_lockout_ms = 800;     // no kickdown this soon after an upshift
    // Full-throttle rule: the only case the jump-based kickdown cannot see,
    // because the pedal is already down and never "jumps".
    float kickdown_force_thr = 0.995f;   // throttle at/above this counts as WOT
    float kickdown_force_rpm_ratio = 0.62f; // only if rpm is below maxr*this
    int   wot_min_gear       = 4;        // WOT downshift only from this gear up
    int   force_hold_ms      = 250;      // WOT must persist this long
    int   down_lockout_ms    = 600;      // no other downshift right after an upshift
    int   ratio_settle_ms    = 400;      // measure a gear ratio this long after a shift

    float lug_rpm_ratio      = 0.33f;
    float lug_thr            = 0.35f;

    float load_thr           = 0.50f;
    float down_hyst          = 0.62f;    // must be < one gear step (see note)
    int   thr_debounce_ms    = 120;      // ignore throttle dropouts shorter than this
    float eco_top_ratio      = 0.50f;    // eco schedule tops out here at redline_thr

    bool  brake_downshift    = true;
    float brake_rpm_ratio    = 0.45f;
    int   brake_min          = 180;

    float coast_rpm_ratio    = 0.22f;    // closed throttle, rpm this low -> downshift
    float coast_hyst         = 0.62f;    // coast downshift rpm = light-upshift rpm * this
    int   coast_hold_ms      = 700;      // do not coast-downshift right after an upshift
    bool  coast_downshift    = true;

    int   first_gear         = 1;        // 0 = auto detect, else gear byte of 1st

    int   off_accel          = -1;       // -1 = auto (layout table)
    int   off_brake          = -1;
    int   off_gear           = -1;
    int   off_speed          = -1;

    bool  dry_run            = false;
    bool  require_focus      = true;
    bool  verbose            = false;
    bool  dump               = false;
    bool  scan               = false;
    bool  probe              = false;

    bool  learn              = true;     // persist per-car data
    bool  ev_sport_only      = true;     // EVs skip the eco schedule entirely
    float tune_tolerance     = 0.02f;    // EngineMaxRpm drift that invalidates
};

// ---------------------------------------------------------------------------
// Per-car learned data  (AutoLearning.ini)
//
// Keyed by CarOrdinal, which is stable per car MODEL. The problem: FH4 lets you
// swap engines, which changes the rev limiter while the CarOrdinal stays the
// same. So we also store EngineMaxRpm as a "tune fingerprint":
//
//   * different EngineMaxRpm  -> the engine was swapped  -> relearn the limiter
//   * gear ratios are stored as RATIOS between gears, so final-drive or tyre
//     changes do not invalidate them, and they keep adapting while driving
//
// On top of that the limiter is re-validated live: if the engine revs higher
// than the stored value it is raised, and if the plateau detector fires well
// below the stored value it is lowered.
// ---------------------------------------------------------------------------
static std::string trim(const std::string& s);   // defined with the other helpers

struct CarRecord {
    int   ordinal = 0;
    float engine_max_rpm = 0;
    float limiter = 0;                  // 0 = not learned yet
    float step[16] = {};
    int   samples = 0;
    unsigned long long last_seen = 0;   // session id, for LRU eviction
    bool  dirty = false;
};
#define MAX_CARS 512
static unsigned long long g_session_id = 1;

static std::vector<CarRecord> g_cars;
static const char* kLearnFile = "AutoLearning.ini";

static CarRecord* car_find(int ordinal) {
    for (CarRecord& r : g_cars) if (r.ordinal == ordinal) return &r;
    return nullptr;
}

// Insert a record, merging duplicates and enforcing the LRU cap. Called both
// when loading the file and when a new car appears, so the file can never
// accumulate duplicate or unbounded entries.
static void learning_add(const CarRecord& rec) {
    for (CarRecord& r : g_cars) {
        if (r.ordinal == rec.ordinal) {
            if (r.limiter <= 0.0f) r.limiter = rec.limiter;
            if (rec.samples > r.samples) r.samples = rec.samples;
            for (int i = 0; i < 16; ++i)
                if (r.step[i] <= 0.01f) r.step[i] = rec.step[i];
            if (rec.last_seen > r.last_seen) r.last_seen = rec.last_seen;
            r.dirty = true;
            return;
        }
    }
    if ((int)g_cars.size() >= MAX_CARS) {
        size_t worst = 0;
        for (size_t i = 1; i < g_cars.size(); ++i)
            if (g_cars[i].last_seen < g_cars[worst].last_seen) worst = i;
        g_cars.erase(g_cars.begin() + (long)worst);
    }
    g_cars.push_back(rec);
}

static void learning_load(const char* path) {
    FILE* f = fopen(path, "rb");
    if (!f) return;
    char line[512];
    CarRecord cur;
    bool open = false;
    int  fmt = 0;                       // 0 = legacy file, its data is unusable
    while (fgets(line, sizeof(line), f)) {
        std::string s = line;
        size_t h = s.find('#');
        if (h != std::string::npos) s = s.substr(0, h);
        s = trim(s);
        if (s.empty() || s[0] == ';') continue;

        if (s[0] == '[') {
            if (open && cur.ordinal) learning_add(cur);
            CarRecord r;
            r.ordinal = atoi(s.c_str() + 1);
            cur = r;
            open = true;
            continue;
        }
        size_t eq = s.find('=');
        if (eq == std::string::npos) continue;
        std::string k = trim(s.substr(0, eq));
        std::string v = trim(s.substr(eq + 1));
        if (!open) {
            if (k == "format") fmt = atoi(v.c_str());
            continue;
        }
        if      (k == "engine_max_rpm") cur.engine_max_rpm = (float)atof(v.c_str());
        else if (k == "limiter")        cur.limiter = (float)atof(v.c_str());
        else if (k == "samples")        cur.samples = atoi(v.c_str());
        else if (k == "last_seen")      cur.last_seen = _strtoui64(v.c_str(), nullptr, 10);
        else if (k.size() == 6 && k.compare(0, 5, "step_") == 0) {
            int gi = atoi(k.c_str() + 5);
            if (gi >= 0 && gi < 16) cur.step[gi] = (float)atof(v.c_str());
        }
    }
    if (open && cur.ordinal) learning_add(cur);
    fclose(f);
    // Files written before the ratio-measurement fix hold step[] ~0.94 and can
    // hold a bogus limiter, so discard them entirely and relearn.
    if (fmt < 2) g_cars.clear();
}

static void learning_save(const char* path) {
    if (g_cars.empty()) return;             // never create an empty file
    char tmp[MAX_PATH];
    sprintf_s(tmp, "%s.tmp", path);
    FILE* f = fopen(tmp, "wb");
    if (!f) return;
    fprintf(f, "; AutoLearning.ini - generated by FH4 Eco AT\n");
    fprintf(f, "; Delete this file to forget every car.\n");
    fprintf(f, "; [carOrdinal]  engine_max_rpm = tune fingerprint, limiter = learned cut\n");
    fprintf(f, "format = 2\n");
    for (const CarRecord& r : g_cars) {
        if (!r.ordinal) continue;
        fprintf(f, "\n[%d]\n", r.ordinal);
        fprintf(f, "engine_max_rpm = %.0f\n", r.engine_max_rpm);
        fprintf(f, "limiter = %.0f\n", r.limiter);
        fprintf(f, "samples = %d\n", r.samples);
        fprintf(f, "last_seen = %llu\n", r.last_seen);
        for (int i = 0; i < 16; ++i)
            if (r.step[i] > 0.01f) fprintf(f, "step_%d = %.4f\n", i, r.step[i]);
        const_cast<CarRecord&>(r).dirty = false;
    }
    fflush(f);
    fclose(f);
    // Replace atomically: a crash mid-write can never truncate the real file.
    MoveFileExA(tmp, path, MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH);
}

// ---------------------------------------------------------------------------
// --probe : figures out whether the two shift keys actually reach the game.
// ---------------------------------------------------------------------------
struct Probe {
    int  state  = 0;
    int  gear0  = 0;
    bool up_ok  = false;
    bool down_ok = false;
    unsigned long long t0 = 0;
    bool done = false;
};

// (probe implementation lives near the bottom, after State and tap_key)

// ---------------------------------------------------------------------------
// Small helpers
// ---------------------------------------------------------------------------
static float   rd_f32(const uint8_t* p) { float v; memcpy(&v, p, 4); return v; }
static int32_t rd_i32(const uint8_t* p) { int32_t v; memcpy(&v, p, 4); return v; }

static std::string trim(const std::string& s) {
    size_t a = s.find_first_not_of(" \t\r\n");
    if (a == std::string::npos) return "";
    size_t b = s.find_last_not_of(" \t\r\n");
    return s.substr(a, b - a + 1);
}

static std::string lower(std::string s) {
    for (char& c : s) c = (char)std::tolower((unsigned char)c);
    return s;
}

static const char* clockstr() {
    static char buf[32];
    SYSTEMTIME st;
    GetLocalTime(&st);
    sprintf_s(buf, "%02d:%02d:%02d.%03d",
              st.wHour, st.wMinute, st.wSecond, st.wMilliseconds);
    return buf;
}

static const char* key_name(WORD vk) {
    // ring buffer: two key_name() results may feed the same printf
    static char ring[4][24];
    static int idx = 0;
    char* buf = ring[idx];
    idx = (idx + 1) & 3;

    switch (vk) {
    case VK_PRIOR:  return "PageUp";
    case VK_NEXT:   return "PageDown";
    case VK_INSERT: return "Insert";
    case VK_DELETE: return "Delete";
    case VK_HOME:   return "Home";
    case VK_END:    return "End";
    case VK_UP:     return "Up";
    case VK_DOWN:   return "Down";
    case VK_LEFT:   return "Left";
    case VK_RIGHT:  return "Right";
    case VK_SPACE:  return "Space";
    case VK_TAB:    return "Tab";
    case VK_RETURN: return "Enter";
    case VK_SHIFT:  return "Shift";
    case VK_CONTROL:return "Ctrl";
    case VK_MENU:   return "Alt";
    default: break;
    }
    if (vk >= VK_F1 && vk <= VK_F24) {
        sprintf_s(buf, 24, "F%d", (int)(vk - VK_F1 + 1));
        return buf;
    }
    if (vk >= '0' && vk <= '9') { sprintf_s(buf, 24, "'%c'", (char)vk); return buf; }
    if (vk >= 'A' && vk <= 'Z') { sprintf_s(buf, 24, "'%c'", (char)vk); return buf; }
    sprintf_s(buf, 24, "0x%02X", vk);
    return buf;
}

static WORD parse_key(const std::string& raw, WORD def) {
    std::string t;
    for (char c : raw) if (!std::isspace((unsigned char)c)) t += c;
    if (t.empty()) return def;

    if (t.size() > 2 && t[0] == '0' && (t[1] == 'x' || t[1] == 'X'))
        return (WORD)strtoul(t.c_str(), nullptr, 16);

    if (t.size() == 1) {
        unsigned char c = (unsigned char)toupper((unsigned char)t[0]);
        if (std::isalnum(c)) return (WORD)c;
    }

    std::string u;
    for (char c : t) u += (char)toupper((unsigned char)c);

    static const std::map<std::string, WORD> table = {
        {"PRIOR", VK_PRIOR}, {"PGUP", VK_PRIOR},  {"PAGEUP", VK_PRIOR},
        {"NEXT", VK_NEXT},   {"PGDN", VK_NEXT},   {"PAGEDOWN", VK_NEXT},
        {"UP", VK_UP},       {"DOWN", VK_DOWN},
        {"LEFT", VK_LEFT},   {"RIGHT", VK_RIGHT},
        {"INSERT", VK_INSERT}, {"DELETE", VK_DELETE},
        {"HOME", VK_HOME},   {"END", VK_END},
        {"SPACE", VK_SPACE}, {"TAB", VK_TAB},     {"ENTER", VK_RETURN},
        {"LSHIFT", VK_LSHIFT}, {"RSHIFT", VK_RSHIFT},
        {"LCTRL", VK_LCONTROL}, {"RCTRL", VK_RCONTROL},
        {"LALT", VK_LMENU},  {"RALT", VK_RMENU},
    };
    auto it = table.find(u);
    if (it != table.end()) return it->second;

    if (u.size() >= 2 && u[0] == 'F') {
        int n = atoi(u.c_str() + 1);
        if (n >= 1 && n <= 24) return (WORD)(VK_F1 + n - 1);
    }
    return def;
}

static bool g_key_failed = false;

static bool is_extended_key(WORD vk) {
    switch (vk) {
    case VK_PRIOR: case VK_NEXT: case VK_INSERT: case VK_DELETE:
    case VK_HOME: case VK_END: case VK_UP: case VK_DOWN: case VK_LEFT: case VK_RIGHT:
    case VK_RCONTROL: case VK_RMENU: case VK_DIVIDE: case VK_NUMLOCK:
        return true;
    default:
        return false;
    }
}

static void tap_key(WORD vk, int hold_ms) {
    WORD sc = (WORD)MapVirtualKeyW(vk, MAPVK_VK_TO_VSC);
    DWORD ext = is_extended_key(vk) ? KEYEVENTF_EXTENDEDKEY : 0;

    INPUT down[1] = {};
    down[0].type = INPUT_KEYBOARD;
    down[0].ki.wVk = 0;
    down[0].ki.wScan = sc;
    down[0].ki.dwFlags = KEYEVENTF_SCANCODE | ext;

    INPUT up[1] = {};
    up[0] = down[0];
    up[0].ki.dwFlags = KEYEVENTF_SCANCODE | KEYEVENTF_KEYUP | ext;

    // hold_ms <= 0 pushes both events in a single SendInput call. FH4 drops the
    // gamepad for a few frames every time it sees a keyboard event, so a
    // shorter key press means a shorter steering glitch.
    if (hold_ms <= 0) {
        INPUT both[2] = { down[0], up[0] };
        if (SendInput(2, both, sizeof(INPUT)) != 2 && !g_key_failed) {
            g_key_failed = true;
            printf("[!] SendInput failed (err=%lu). Run fh4-autobox as administrator "
                   "if FH4 is elevated.\n", GetLastError());
        }
        return;
    }

    if (!SendInput(1, down, sizeof(INPUT)) && !g_key_failed) {
        g_key_failed = true;
        printf("[!] SendInput failed (err=%lu). Run fh4-autobox as administrator "
               "if FH4 is elevated.\n", GetLastError());
    }
    Sleep(hold_ms);
    SendInput(1, up, sizeof(INPUT));
}

static bool fh4_in_foreground() {
    HWND h = GetForegroundWindow();
    if (!h) return false;

    DWORD pid = 0;
    GetWindowThreadProcessId(h, &pid);
    if (!pid) return false;

    HANDLE proc = OpenProcess(PROCESS_QUERY_LIMITED_INFORMATION, FALSE, pid);
    if (!proc) return false;

    wchar_t path[MAX_PATH] = {};
    DWORD len = MAX_PATH;
    bool ok = false;
    if (QueryFullProcessImageNameW(proc, 0, path, &len)) {
        const wchar_t* name = path;
        for (DWORD i = 0; i < len; ++i)
            if (path[i] == L'\\' || path[i] == L'/') name = path + i + 1;

        std::wstring base(name);
        if (!base.empty()) {
            CharLowerBuffW(&base[0], (DWORD)base.size());
            ok = (base == L"forzahorizon4.exe");
        }
    }
    CloseHandle(proc);
    return ok;
}

// Dashboard written with \r on one line; anything else must break it first.
static bool g_dash_open = false;
static bool g_tty = false;          // stdout is a real console?
static bool g_rec_show = false;     // draw a REC countdown on the dashboard
static double g_rec_elapsed = 0.0;
static void dash_break() {
    if (g_dash_open) { fputs("\n", stdout); g_dash_open = false; }
}
static void say(const char* fmt, ...) {
    dash_break();
    va_list ap;
    va_start(ap, fmt);
    vprintf(fmt, ap);
    va_end(ap);
}

// ---------------------------------------------------------------------------
// Config loader
// ---------------------------------------------------------------------------
static bool load_config(const char* path, Config& c) {
    FILE* f = fopen(path, "rb");
    if (!f) return false;

    char line[512];
    while (fgets(line, sizeof(line), f)) {
        std::string s = trim(line);
        if (s.empty() || s[0] == '#' || s[0] == ';' || s[0] == '[') continue;

        size_t eq = s.find('=');
        if (eq == std::string::npos) continue;

        std::string k = lower(trim(s.substr(0, eq)));
        std::string v = trim(s.substr(eq + 1));
        if (v.empty()) continue;

        auto num  = [&]() { return (float)atof(v.c_str()); };
        auto inum = [&]() { return atoi(v.c_str()); };
        auto bnum = [&]() { return atoi(v.c_str()) != 0; };

        if      (k == "port")                c.port = inum();
        else if (k == "key_up")              c.key_up = parse_key(v, c.key_up);
        else if (k == "key_down")            c.key_down = parse_key(v, c.key_down);
        else if (k == "tap_ms")              c.tap_ms = inum();
        else if (k == "cooldown_ms")         c.cooldown_ms = inum();
        else if (k == "confirm_ms")          c.confirm_ms = inum();
        else if (k == "confirm_frames")      c.confirm_frames = inum();
        else if (k == "limit_retry_ms")      c.limit_retry_ms = inum();
        else if (k == "heartbeat_ms")        c.heartbeat_ms = inum();
        else if (k == "up_rpm_low")          c.up_rpm_low = num();
        else if (k == "up_rpm_high_ratio")   c.up_rpm_high_ratio = num();
        else if (k == "curve_pow")           c.curve_pow = num();
        else if (k == "shift_lead_ms")       c.shift_lead_ms = inum();
        else if (k == "kickdown_window_ms")  c.kickdown_window_ms = inum();
        else if (k == "kickdown_delta")      c.kickdown_delta = num();
        else if (k == "kickdown_rpm_ratio")  c.kickdown_rpm_ratio = num();
        else if (k == "kickdown_max_steps")  c.kickdown_max_steps = inum();
        else if (k == "kickdown_gap_ms")     c.kickdown_gap_ms = inum();
        else if (k == "downsafe_ratio")      c.downsafe_ratio = num();
        else if (k == "limiter_floor_ratio") c.limiter_floor_ratio = num();
        else if (k == "gear_step_init")      c.gear_step_init = num();
        else if (k == "kickdown_lockout_ms") c.kickdown_lockout_ms = inum();
        else if (k == "kickdown_force_thr")  c.kickdown_force_thr = num();
        else if (k == "kickdown_force_rpm_ratio") c.kickdown_force_rpm_ratio = num();
        else if (k == "force_hold_ms")       c.force_hold_ms = inum();
        else if (k == "wot_min_gear")        c.wot_min_gear = inum();
        else if (k == "lug_rpm_ratio")       c.lug_rpm_ratio = num();
        else if (k == "lug_thr")             c.lug_thr = num();
        else if (k == "load_thr")            c.load_thr = num();
        else if (k == "down_hyst")           c.down_hyst = num();
        else if (k == "down_lockout_ms")     c.down_lockout_ms = inum();
        else if (k == "ratio_settle_ms")     c.ratio_settle_ms = inum();
        else if (k == "thr_debounce_ms")     c.thr_debounce_ms = inum();
        else if (k == "brake_downshift")     c.brake_downshift = bnum();
        else if (k == "brake_rpm_ratio")     c.brake_rpm_ratio = num();
        else if (k == "brake_min")           c.brake_min = inum();
        else if (k == "coast_downshift")     c.coast_downshift = bnum();
        else if (k == "coast_rpm_ratio")     c.coast_rpm_ratio = num();
        else if (k == "coast_hyst")          c.coast_hyst = num();
        else if (k == "coast_hold_ms")       c.coast_hold_ms = inum();
        else if (k == "first_gear")          c.first_gear = inum();
        else if (k == "redline_thr")         c.redline_thr = num();
        else if (k == "redline_min_ratio")   c.redline_min_ratio = num();
        else if (k == "redline_hard_ratio")  c.redline_hard_ratio = num();
        else if (k == "redline_window_ms")   c.redline_window_ms = inum();
        else if (k == "redline_flat_ratio")  c.redline_flat_ratio = num();
        else if (k == "redline_peak_ratio")  c.redline_peak_ratio = num();
        else if (k == "redline_band_ratio")  c.redline_band_ratio = num();
        else if (k == "eco_top_ratio")       c.eco_top_ratio = num();
        else if (k == "off_accel")           c.off_accel = inum();
        else if (k == "off_brake")           c.off_brake = inum();
        else if (k == "off_gear")            c.off_gear = inum();
        else if (k == "off_speed")           c.off_speed = inum();
        else if (k == "dry_run")             c.dry_run = bnum();
        else if (k == "require_focus")       c.require_focus = bnum();
        else if (k == "verbose")             c.verbose = bnum();
        else if (k == "dump")                c.dump = bnum();
        else if (k == "learn")               c.learn = bnum();
        else if (k == "ev_sport_only")       c.ev_sport_only = bnum();
        else if (k == "tune_tolerance")      c.tune_tolerance = num();
        else printf("[!] unknown config key: %s\n", k.c_str());
    }
    fclose(f);

    if (c.tap_ms < 0)               c.tap_ms = 0;
    if (c.tap_ms > 200)             c.tap_ms = 200;
    if (c.cooldown_ms < 100)        c.cooldown_ms = 100;
    if (c.confirm_frames < 1)       c.confirm_frames = 1;
    if (c.heartbeat_ms < 50)        c.heartbeat_ms = 50;
    if (c.heartbeat_ms > 2000)      c.heartbeat_ms = 2000;
    if (c.shift_lead_ms < 0)        c.shift_lead_ms = 0;
    if (c.shift_lead_ms > 400)      c.shift_lead_ms = 400;
    if (c.up_rpm_high_ratio > 1.0f) c.up_rpm_high_ratio = 1.0f;
    if (c.curve_pow < 0.2f)         c.curve_pow = 0.2f;
    if (c.curve_pow > 4.0f)         c.curve_pow = 4.0f;
    if (c.kickdown_max_steps < 1)   c.kickdown_max_steps = 1;
    if (c.kickdown_max_steps > 6)   c.kickdown_max_steps = 6;
    if (c.first_gear < 0)           c.first_gear = 0;
    if (c.first_gear > 2)           c.first_gear = 2;
    return true;
}

// ---------------------------------------------------------------------------
// Telemetry + controller state
// ---------------------------------------------------------------------------
struct Sample {
    unsigned long long t;
    float thr;
    float rpm;
};

struct ByteScan {
    unsigned mn = 255, mx = 0;
    unsigned seen[8] = {};     // 256-bit set of observed values
    unsigned n255 = 0, n0 = 0, n = 0;
};

struct State {
    bool         have = false;
    uint8_t      pkt[512] = {};
    int          pkt_len = 0;
    float        rpm = 0, max_rpm = 0, speed = 0;
    float        thr = 0, brake = 0;
    // Windowed throttle: see thr_window_max(). This is what the rules use.
    float        thr_win = 0;
    bool         thr_ready = false;      // a full window of samples is available
    int          gear = 1;
    bool         race_on = false;

    std::deque<Sample> hist;
    // one rpm sample every 500 ms for the last ~30 s, used to know the highest
    // rpm this car has actually reached (the limiter sits just below it)
    std::deque<float> rpm_ring;
    unsigned long long rpm_ring_t = 0;

    int          last_gear = -1;
    int          min_gear_seen = 99;

    bool         pending = false;
    int          pend_dir = 0;
    int          pend_from = 0;
    unsigned long long pend_t = 0;

    unsigned long long last_shift_t = 0;
    unsigned long long last_up_t = 0;       // for the coasting hysteresis
    int          step_left = 0;
    unsigned long long next_step_t = 0;

    // Learned ratio between gear n and gear n+1: step[n] = k(n+1)/k(n) < 1,
    // where k(g) = rpm per m/s in gear g. Measured at shift boundaries, so
    // wheelspin cancels out (both sides share the same road speed).
    float        step[16] = {};
    int          step_n[16] = {};
    float        last_rpm = 0.0f;           // rpm of the previous packet
    float        last_k = 0.0f;             // rpm per m/s of the previous packet
    bool         ratio_pending = false;     // waiting to measure a gear ratio
    unsigned long long ratio_t = 0;
    int          ratio_lo = -1;
    float        ratio_k_before = 0.0f;
    int          car_idx = -1;              // index into g_cars, -1 = untracked
    int          bound_ordinal = -1;        // the car we are currently bound to
    int          num_cyl = -1;              // 0 = EV
    bool         is_ev = false;
    int          pend_ord = -1;             // candidate id awaiting stability
    int          pend_cnt = 0;
    float        limiter = 0.0f;            // learned cut rpm, 0 = unknown

    unsigned long long full_thr_since = 0;  // 0 = throttle is not at WOT
    unsigned long long retry_up_at = 0;
    unsigned long long retry_down_at = 0;

    int          up_frames = 0;
    int          lug_frames = 0;
    int          brake_frames = 0;
    int          load_frames = 0;
    int          coast_frames = 0;

    int          fail_up = 0, fail_down = 0;
    bool         warned_keys = false;

    int          shift_count = 0;
    unsigned long long last_bad_size = 0;

    ByteScan     scan[SCAN_BYTES];
    bool         scan_init = false;
};

static float thr_before(const State& s, unsigned long long now, int win, float cur) {
    float best = cur;
    bool found = false;
    for (const Sample& sm : s.hist) {
        unsigned long long age = now - sm.t;
        if (age >= (unsigned long long)win) { best = sm.thr; found = true; }
        else break;
    }
    if (!found && !s.hist.empty()) best = s.hist.front().thr;
    return best;
}

// Bind the current car to its record. Returns true when a learned limiter is
// being reused for this exact tune (same CarOrdinal and same EngineMaxRpm).
// Everything in State that describes "what has been happening while driving"
// must be dropped when the car changes. This used to leak: after switching from
// an R8 (9098 rpm in 4th) to a Golf R, the peak ring still held 9098, so the
// Golf R at its own 7006 rpm cut failed the "near the peak" test and the box
// never upshifted out of 1st.
static void car_reset_dynamics(State& s) {
    s.rpm_ring.clear();
    s.rpm_ring_t = 0;
    s.hist.clear();
    s.thr_win = 0.0f;
    s.thr_ready = false;
    s.pending = false;
    s.step_left = 0;
    s.next_step_t = 0;
    s.retry_up_at = 0;
    s.retry_down_at = 0;
    s.fail_up = 0;
    s.fail_down = 0;
    s.up_frames = 0;
    s.lug_frames = 0;
    s.brake_frames = 0;
    s.load_frames = 0;
    s.coast_frames = 0;
    s.last_gear = -1;
    s.last_rpm = 0.0f;
    s.last_k = 0.0f;
    s.ratio_pending = false;
    s.full_thr_since = 0;
    s.last_up_t = 0;
    s.last_shift_t = 0;
    s.pend_from = 0;
    s.pend_dir = 0;
    s.pend_t = 0;
    s.ratio_t = 0;
    s.ratio_lo = -1;
    s.min_gear_seen = 99;
    for (int i = 0; i < 16; ++i) { s.step[i] = 0.0f; s.step_n[i] = 0; }
}

static bool car_bind(State& s, const Config& cfg, int ordinal, float maxr) {
    s.car_idx = -1;
    s.limiter = 0.0f;
    if (!cfg.learn || ordinal <= 0 || maxr < 800.0f) return false;
    if (ordinal != s.bound_ordinal) car_reset_dynamics(s);
    s.bound_ordinal = ordinal;

    CarRecord* r = car_find(ordinal);
    if (!r) {
        CarRecord fresh;
        fresh.ordinal = ordinal;
        fresh.engine_max_rpm = maxr;
        fresh.last_seen = g_session_id;
        fresh.dirty = true;
        learning_add(fresh);
        for (size_t i = 0; i < g_cars.size(); ++i)
            if (g_cars[i].ordinal == ordinal) { s.car_idx = (int)i; break; }
        dash_break();
        printf("[learn] new car #%d (EngineMaxRpm %.0f) - will learn its limiter\n",
               ordinal, maxr);
        return false;
    }
    r->last_seen = g_session_id;

    for (size_t i = 0; i < g_cars.size(); ++i)
        if (&g_cars[i] == r) { s.car_idx = (int)i; break; }

    if (r->engine_max_rpm <= 0.0f) r->engine_max_rpm = maxr;

    if (fabsf(r->engine_max_rpm - maxr) > maxr * cfg.tune_tolerance) {
        dash_break();
        printf("[learn] car #%d: EngineMaxRpm %.0f -> %.0f, tune changed, relearning\n",
               ordinal, r->engine_max_rpm, maxr);
        r->engine_max_rpm = maxr;
        r->limiter = 0.0f;
        r->dirty = true;
        return false;
    }

    if (r->limiter > 0.0f) {
        s.limiter = r->limiter;
        for (int i = 0; i < 16; ++i)
            if (r->step[i] > 0.01f) s.step[i] = r->step[i];
        dash_break();
        printf("[learn] car #%d: known, limiter %.0f rpm, %d shift samples\n",
               ordinal, r->limiter, r->samples);
        return true;
    }
    return false;
}

static bool learning_dirty() {
    for (const CarRecord& r : g_cars) if (r.dirty) return true;
    return false;
}

static float rpm_slope(const State& s, unsigned long long now, int win_ms) {
    for (const Sample& sm : s.hist) {
        unsigned long long age = now - sm.t;
        if (age >= (unsigned long long)win_ms) {
            float dt = age / 1000.0f;
            if (dt < 0.02f) return 0.0f;
            return (s.rpm - sm.rpm) / dt;
        }
    }
    return 0.0f;
}

// rpm value roughly `ago_ms` in the past (falls back to the oldest sample).
static float rpm_ago(const State& s, unsigned long long now, int ago_ms) {
    float best = s.rpm;
    for (const Sample& sm : s.hist) {
        unsigned long long age = now - sm.t;
        if (age >= (unsigned long long)ago_ms) best = sm.rpm;
        else break;
    }
    return best;
}

// ---------------------------------------------------------------------------
// Redline detection.
//
// EngineMaxRpm (offset 8) is NOT the limiter: measured 8800 vs an actual cut
// at ~8600 on one car, and 10000 vs ~9350 on another. So it is only used as a
// scale, and the real cut is detected from the waveform:
//
//   * the engine must be high in the range             (>= maxr*min_ratio)
//   * the window max must touch the session peak       (>= peak*peak_ratio)
//   * the mean rpm of the first half and the second    (|m1-m2| <= flat_ratio)
//     half of the window must be about equal - i.e.
//     the engine is not still climbing
//   * the window spread must not look like a step      (<= maxr*band_ratio)
//
// Why halves instead of "now vs N ms ago": the limiter is a sawtooth. Measured
// on a V8: rpm swings ~7450 .. ~8520 at ~3 Hz, 1070 rpm of amplitude. Comparing
// two instants would land anywhere in that sawtooth, so we compare averages.
//
// A hard ceiling (redline_hard_ratio of EngineMaxRpm) is kept as a safety net
// for cars whose limiter really does sit near EngineMaxRpm.
// ---------------------------------------------------------------------------
static float rpm_peak30(const State& s) {
    float p = s.rpm;
    for (float v : s.rpm_ring) if (v > p) p = v;
    return p;
}

static bool redline_reached(const Config& cfg, const State& s,
                            unsigned long long now) {
    const float maxr = s.max_rpm;
    if (maxr < 800.0f) return false;

    // Once this car (this exact tune) has been learned, everything collapses to
    // a simple "are we close to the learned cut" - and the plateau heuristics
    // are switched off entirely. They cannot tell "engine is on the rev limiter"
    // from "this gear has reached terminal speed", and on the R8 that made the
    // box upshift at 8100 rpm in 4th/5th where the rpm sat flat for seconds,
    // 1200 rpm below the real cut.
    if (s.limiter > 0.0f) {
        if (s.rpm >= s.limiter * 0.985f) return true;
        if (s.rpm >= maxr * cfg.redline_hard_ratio) return true;
        return false;
    }

    if (s.rpm >= maxr * cfg.redline_hard_ratio) return true;   // safety net

    // Floor for the plateau test. Once the real cut of this car is known, a
    // flat reading far below it is just a slow pull, never the limiter.
    float floor_rpm = maxr * cfg.redline_min_ratio;
    if (s.limiter > 0.0f) {
        const float lf = s.limiter * 0.90f;
        if (lf > floor_rpm) floor_rpm = lf;
    }
    if (s.rpm < floor_rpm) return false;

    const int w = (cfg.redline_window_ms > 100) ? cfg.redline_window_ms : 100;
    if (s.hist.empty()) return false;
    if (now - s.hist.front().t < (unsigned long long)w) return false;

    float wmax = s.rpm, wmin = s.rpm;
    double sum_old = 0, sum_new = 0;
    int n_old = 0, n_new = 0;
    for (const Sample& sm : s.hist) {
        unsigned long long age = now - sm.t;
        if (age > (unsigned long long)w) continue;
        if (sm.rpm > wmax) wmax = sm.rpm;
        if (sm.rpm < wmin) wmin = sm.rpm;
        if (age > (unsigned long long)(w / 2)) { sum_old += sm.rpm; ++n_old; }
        else                                   { sum_new += sm.rpm; ++n_new; }
    }
    if (n_old < 3 || n_new < 3) return false;

    // Peak rpm over the last ~30 s: the limiter pins the engine just under the
    // highest rpm this car can reach, and it may bounce there for many seconds.
    float peak = wmax;
    for (float v : s.rpm_ring) if (v > peak) peak = v;
    if (peak < maxr * cfg.redline_min_ratio) return false;
    if (wmax < peak * cfg.redline_peak_ratio) return false;

    // Still climbing? Compare the two halves' averages, not two instants.
    const float m_old = (float)(sum_old / n_old);
    const float m_new = (float)(sum_new / n_new);
    if (fabsf(m_new - m_old) > maxr * cfg.redline_flat_ratio) return false;

    // A gear engagement is a step: huge spread, no repeated ceiling.
    if (wmax - wmin > maxr * cfg.redline_band_ratio) return false;

    return true;
}


// Maximum throttle seen in the last `win` ms.
//
// FH4 occasionally reports Accel = 0 for ~60 ms while the trigger is held.
// A "the value must stop changing" debounce is wrong here: while the driver
// sweeps the trigger the raw value never repeats, so the debounced value
// freezes. A windowed MAX is immune to dropouts and only lags a real lift-off
// by `win` ms, which is exactly what we want.
static float thr_window_max(const State& s, unsigned long long now, int win) {
    float m = 0.0f;
    for (const Sample& sm : s.hist) {
        if (now - sm.t > (unsigned long long)win) continue;
        if (sm.thr > m) m = sm.thr;
    }
    return m;
}

// Max throttle inside an age range [from_ms, to_ms]. Returns -1 when the range
// holds no samples yet (start-up), so callers can skip instead of assuming 0.
// Used for kickdown: comparing a filtered "now" against a RAW "before" reading
// made a single 30-60 ms throttle dropout look like a full-throttle stab.
static float thr_window_max_range(const State& s, unsigned long long now,
                                  int from_ms, int to_ms) {
    float m = -1.0f;
    for (const Sample& sm : s.hist) {
        unsigned long long age = now - sm.t;
        if (age < (unsigned long long)from_ms) continue;
        if (age > (unsigned long long)to_ms) continue;
        if (sm.thr > m) m = sm.thr;
    }
    return m;
}

static void log_shift(const Config& cfg, State& s, int dir, const char* why,
                      float target) {
    ++s.shift_count;
    say("[%s] %-9s %d -> %d   rpm=%4.0f/%4.0f  thr=%3.0f%%  target=%4.0f  (%s)%s\n",
        clockstr(),
        dir > 0 ? "UPSHIFT" : "DOWNSHIFT",
        s.gear, s.gear + dir,
        s.rpm, s.max_rpm, s.thr_win * 100.0f, target, why,
        cfg.dry_run ? "  [dry]" : "");
}

static void do_shift(const Config& cfg, State& s, int dir, const char* why,
                     float target, unsigned long long now) {
    s.pending = true;
    s.pend_dir = dir;
    s.pend_from = s.gear;
    s.pend_t = now;
    s.last_shift_t = now;
    if (dir > 0) s.last_up_t = now;
    s.up_frames = s.lug_frames = s.brake_frames = s.load_frames = s.coast_frames = 0;

    log_shift(cfg, s, dir, why, target);

    if (!cfg.dry_run) {
        tap_key(dir > 0 ? cfg.key_up : cfg.key_down, cfg.tap_ms);
    }
}

// How many gears can be dropped right now and still stay under the safe rpm?
//
// step[n] is the measured ratio between gear n and n+1 (rpm per m/s of gear n+1
// over rpm per m/s of gear n, always < 1). Dropping from gear g to gear t scales
// the rpm by 1/(step[t] * step[t+1] * ... * step[g-1]). We walk down one gear at
// a time and stop as soon as the predicted rpm would pass the safe line, so the
// answer adapts to the car instead of being a hard-coded "max 2 gears".
static int kickdown_steps(const Config& cfg, const State& s, int first,
                          float maxr, bool force_one = true) {
    if (s.gear <= first) return 0;
    const float safe = maxr * cfg.downsafe_ratio;
    float pred = s.rpm;
    int steps = 0;
    for (int g = s.gear - 1; g >= first; --g) {
        float st = (g >= 0 && g < 15) ? s.step[g] : 0.0f;
        if (st <= 0.2f) st = cfg.gear_step_init;    // not learned yet
        pred /= st;
        if (pred > safe) break;
        steps = s.gear - g;
    }
    if (steps < 1) steps = force_one ? 1 : 0;       // WOT rule may decline
    if (steps > cfg.kickdown_max_steps) steps = cfg.kickdown_max_steps;
    if (steps > s.gear - first) steps = s.gear - first;
    return steps;
}

// ---------------------------------------------------------------------------
// The gearbox brain
// ---------------------------------------------------------------------------
static void evaluate(const Config& cfg, State& s, unsigned long long now) {
    if (!s.have) return;

    // ---- throttle window --------------------------------------------------
    s.hist.push_back({now, s.thr, s.rpm});
    // Keep at least redline_window_ms + margin: the plateau detector needs a
    // full window, and the other users need at most ~400 ms.
    const unsigned long long hist_keep =
        (unsigned long long)((cfg.redline_window_ms > 700 ? cfg.redline_window_ms : 700) + 600);
    while (!s.hist.empty() && now - s.hist.front().t > hist_keep) s.hist.pop_front();

    if (!s.thr_ready &&
        now - s.hist.front().t >= (unsigned long long)cfg.thr_debounce_ms)
        s.thr_ready = true;

    s.thr_win = thr_window_max(s, now, cfg.thr_debounce_ms);
    const float thr = s.thr_win;
    // EVs have no low-rpm economy band: an electric motor makes the same torque
    // at 2000 rpm as at 10000, so the eco schedule only causes 1<->2 hunting.
    // For them we run sport mode permanently.
    const bool redline_mode = (cfg.ev_sport_only && s.is_ev) ||
                              (thr >= cfg.redline_thr);


    // Sample every 100 ms (still 30 s of history) so a peak that only lasts
    // ~0.1 s is not missed. At 500 ms the R8 hit 9588 rpm in 4th for one tenth
    // of a second, the ring never saw it, and "wmax >= peak*0.93" degenerated
    // into a tautology - the box then called 7800 rpm in 5th a limiter.
    if (now - s.rpm_ring_t >= 100) {
        s.rpm_ring_t = now;
        s.rpm_ring.push_back(s.rpm);
        if (s.rpm_ring.size() > 300) s.rpm_ring.pop_front();
    }

    // ---- live dashboard (default 100 ms, single line) ---------------------
    static unsigned long long next_beat = 0;
    if (now >= next_beat) {
        unsigned interval = (unsigned)cfg.heartbeat_ms;
        if (!g_tty && interval < 1000) interval = 1000;   // don't flood a log file
        next_beat = now + interval;
        printf(g_tty ? "\r[%s] rpm %4.0f/%4.0f  thr %3.0f%%  brk %3.0f%%  g%-2d  %3.0fkm/h   "
                     : "[%s] rpm %4.0f/%4.0f  thr %3.0f%%  brk %3.0f%%  g%-2d  %3.0fkm/h\n",
               clockstr(), s.rpm, s.max_rpm, thr * 100.0f, s.brake * 100.0f,
               s.gear, s.speed * 3.6f);
        if (g_rec_show) printf("| REC %5.1fs ", g_rec_elapsed);
        g_dash_open = g_tty;

        if (cfg.dump && s.pkt_len > 0) {
            dash_break();
            printf("      len=%d  tail:", s.pkt_len);
            int from = s.pkt_len > 16 ? s.pkt_len - 16 : 0;
            for (int i = from; i < s.pkt_len; ++i) printf(" %02X", s.pkt[i]);
            printf("\n      decoded -> gear=%d accel=%u brake=%u\n",
                   s.gear, s.pkt[s.pkt_len - TAIL_ACCEL],
                   s.pkt[s.pkt_len - TAIL_BRAKE]);
        }
    }

    if (!s.race_on) {
        s.pending = false;
        s.hist.clear();
        s.full_thr_since = 0;
        return;
    }

    // Right after start-up (or after a long gap) there is not a full throttle
    // window yet - acting on it would look like a full lift-off.
    if (!s.thr_ready) return;

    // ---- gear change ------------------------------------------------------
    // The gear byte flips at the START of a shift, when the rpm has not moved
    // yet, so measuring the ratio here always returns ~1.0 - that is how every
    // step[] ended up at 0.94 instead of the real ~0.75. Instead remember the
    // old gear's rpm-per-speed and compare 400 ms later, once the new gear is
    // actually engaged.
    if (s.last_gear >= 0 && s.gear != s.last_gear) {
        s.ratio_pending = false;            // any new shift invalidates it
        if (s.speed > 3.0f && s.last_k > 0.0f) {
            s.ratio_pending  = true;
            s.ratio_t        = now;
            s.ratio_lo       = (s.last_gear < s.gear) ? s.last_gear : s.gear;
            s.ratio_k_before = s.last_k;
        }
        s.retry_up_at = 0;
        s.retry_down_at = 0;
        s.fail_up = s.fail_down = 0;
    }
    s.last_gear = s.gear;
    s.last_rpm = s.rpm;
    if (s.speed > 3.0f && s.rpm > 900.0f) s.last_k = s.rpm / s.speed;

    if (s.ratio_pending &&
        now - s.ratio_t >= (unsigned long long)cfg.ratio_settle_ms) {
        s.ratio_pending = false;
        const int lo = s.ratio_lo;
        if (lo >= 0 && lo < 15 && s.speed > 3.0f && s.rpm > 900.0f &&
            s.ratio_k_before > 0.0f) {
            const float k_after = s.rpm / s.speed;
            const float hi   = (k_after > s.ratio_k_before) ? k_after : s.ratio_k_before;
            const float lowv = (k_after > s.ratio_k_before) ? s.ratio_k_before : k_after;
            const float st   = lowv / hi;
            if (st > 0.45f && st < 0.95f) {
                if (s.step_n[lo] == 0) s.step[lo] = st;
                else s.step[lo] = s.step[lo] * 0.7f + st * 0.3f;
                if (s.step_n[lo] < 100000) ++s.step_n[lo];
                if (s.car_idx >= 0 && s.car_idx < (int)g_cars.size()) {
                    CarRecord& rec = g_cars[s.car_idx];
                    rec.step[lo] = s.step[lo];
                    ++rec.samples;
                    rec.dirty = true;
                }
            }
        }
    }

    // ---- learn which byte value means 1st gear ----------------------------
    if (s.speed > 5.0f && s.gear > 0 && s.gear < 12 && s.gear < s.min_gear_seen)
        s.min_gear_seen = s.gear;

    // ---- resolve a shift we already asked for -----------------------------
    if (s.pending) {
        if (s.gear != s.pend_from) {
            s.pending = false;
            s.last_shift_t = now;
            if (cfg.verbose)
                say("[%s] confirmed %d -> %d\n", clockstr(), s.pend_from, s.gear);
        } else if (now - s.pend_t > (unsigned long long)cfg.confirm_ms) {
            s.pending = false;
            bool up = s.pend_dir > 0;
            if (up) { s.retry_up_at   = now + (unsigned long long)cfg.limit_retry_ms; ++s.fail_up; }
            else    { s.retry_down_at = now + (unsigned long long)cfg.limit_retry_ms; ++s.fail_down; }

            say("[%s] %s did not register (%s), retry in %d ms\n", clockstr(),
                up ? "upshift" : "downshift",
                up ? "assuming top gear" : "assuming 1st gear",
                cfg.limit_retry_ms);

            int n = up ? s.fail_up : s.fail_down;
            if (n >= 3 && !s.warned_keys) {
                s.warned_keys = true;
                say("[!] %s has failed %d times in a row while the rpm clearly "
                    "allowed it.\n", up ? "Upshift" : "Downshift", n);
                say("[!] Check that the in-game binding for Shift %s is really %s\n",
                    up ? "Up" : "Down", key_name(up ? cfg.key_up : cfg.key_down));
                say("[!] (Settings -> Controls -> Keyboard -> Reset to Defaults).\n");
            }
        } else {
            return;
        }
    }

    if (now - s.last_shift_t < (unsigned long long)cfg.cooldown_ms) return;

    // Resolve the 1st-gear convention (config override, else learned, else 2).
    int first = cfg.first_gear;
    if (first <= 0) first = (s.min_gear_seen < 90) ? s.min_gear_seen : 1;

    if (s.gear < first) return;          // reverse / neutral: hands off

    const float maxr = s.max_rpm;
    if (maxr < 800.0f) return;

    const bool can_down = (s.gear > first);
    const bool thr_closed = (thr < 0.05f);
    const bool braking = (s.brake * 255.0f > (float)cfg.brake_min);
    // After an upshift the rpm necessarily falls by one gear step, which can put
    // it straight under the downshift line. Refuse sequential downshifts for a
    // short window so the box cannot ping-pong.
    const bool down_allowed =
        (now - s.last_up_t) >= (unsigned long long)cfg.down_lockout_ms;

    // ---- queued kickdown steps --------------------------------------------
    if (s.step_left > 0 && can_down && now >= s.next_step_t) {
        --s.step_left;
        s.next_step_t = now + (unsigned long long)cfg.kickdown_gap_ms;
        do_shift(cfg, s, -1, "kickdown (next step)", 0, now);
        return;
    }

    // ---- WOT rule: pedal pinned at 100% ------------------------------------
    // Highest priority. Every other downshift rule keys off a CHANGE in the
    // throttle, so holding the pedal down in 7th/8th did nothing at all
    // (measured: 10 s of WOT in 7th/8th with zero action). This one only asks
    // "is the current gear too tall for full throttle".
    if (thr >= cfg.kickdown_force_thr) {
        if (s.full_thr_since == 0) s.full_thr_since = now;
    } else {
        s.full_thr_since = 0;
    }
    // Also require the CURRENT raw throttle to still be high: the 120 ms window
    // max keeps reading 100% for a moment after the driver lifts, which used to
    // fire one extra downshift on the way out.
    const bool wot = (s.full_thr_since != 0) &&
                     (now - s.full_thr_since >= (unsigned long long)cfg.force_hold_ms) &&
                     (s.thr >= cfg.kickdown_force_thr * 0.9f);

    // Only from mid gears up. In 1st-3rd the engine is already in its power
    // band, and downshifting there just makes the box fight its own upshift:
    // measured on a Golf R, "2nd at 3960 rpm at WOT" -> downshift -> 1st hits
    // the limiter -> upshift -> back to 3960 -> downshift, every 1.2 s forever.
    // A real DSG kickdown map is gear dependent for exactly this reason.
    // The WOT downshift line MUST sit below where an eco upshift lands, or the
    // two rules simply undo each other whenever the driver moves the pedal
    // across the mode threshold (measured: 3rd<->4th every 0.6 s on a Golf R).
    // An eco upshift at eco_hi lands at eco_hi*step, so cap the WOT line at a
    // fraction of that; the learned gear step does the car-specific work.
    float wot_limit;
    {
        const int gi = s.gear - 1;
        const float st = (gi >= 0 && gi < 15 && s.step[gi] > 0.2f)
                             ? s.step[gi] : cfg.gear_step_init;
        wot_limit = maxr * cfg.eco_top_ratio * st * 0.92f;
        const float cap = maxr * cfg.kickdown_force_rpm_ratio;
        if (wot_limit > cap) wot_limit = cap;
    }
    if (wot && s.gear >= cfg.wot_min_gear &&
        now >= s.retry_down_at && can_down && down_allowed &&
        s.rpm < wot_limit) {
        int steps = kickdown_steps(cfg, s, first, maxr, /*force_one=*/false);
        if (steps >= 1) {
            s.step_left = steps - 1;
            s.next_step_t = now + (unsigned long long)cfg.kickdown_gap_ms;
            static char wb[40];
            sprintf_s(wb, 40, "WOT -%d", steps);
            do_shift(cfg, s, -1, wb, 0, now);
            return;
        }
    }

    // ---- kickdown: throttle slammed open while the engine is low ----------
    const bool just_upshifted =
        (now - s.last_up_t) < (unsigned long long)cfg.kickdown_lockout_ms;
    if (now >= s.retry_down_at && can_down && !just_upshifted) {
        float before = thr_window_max_range(s, now, cfg.kickdown_window_ms,
                                            cfg.kickdown_window_ms + 150);
        float jump = (before >= 0.0f) ? (thr - before) : 0.0f;
        if (jump > cfg.kickdown_delta && s.rpm < maxr * cfg.kickdown_rpm_ratio) {
            int steps = kickdown_steps(cfg, s, first, maxr);
            if (steps >= 1) {
                s.step_left = steps - 1;
                s.next_step_t = now + (unsigned long long)cfg.kickdown_gap_ms;
                static char kb[40];
                sprintf_s(kb, 40, "kickdown -%d", steps);
                do_shift(cfg, s, -1, kb, 0, now);
                return;
            }
        }
    }

    // ---- upshift schedule --------------------------------------------------
    // Below redline_thr : economy schedule, rpm rises with throttle.
    // At or above it     : redline mode, hold the gear until the engine stops
    //                      pulling (see redline_reached()).


    const float lo = std::min(cfg.up_rpm_low, maxr * 0.55f);
    const float eco_hi = maxr * cfg.eco_top_ratio;

    // Throttle is mapped onto [0, redline_thr] so that the old light-throttle
    // feel is preserved: at ~38% throttle this still lands near 3700 rpm.
    float eco_frac = (cfg.redline_thr > 0.01f) ? (thr / cfg.redline_thr) : 1.0f;
    if (eco_frac > 1.0f) eco_frac = 1.0f;
    float frac = (eco_frac <= 0.0f) ? 0.0f : powf(eco_frac, cfg.curve_pow);

    // Economy upshift line (also the basis of the downshift line).
    float eco_target = lo + (eco_hi - lo) * frac;
    if (eco_target > eco_hi) eco_target = eco_hi;
    if (eco_target < lo) eco_target = lo;

    // The rpm the upshift rule actually compares against.
    float target = redline_mode ? (maxr * cfg.up_rpm_high_ratio) : eco_target;

    // Shift a little early so the gear is already in by the time we reach the
    // threshold: compensates for the ~200-400 ms the game takes to shift.
    float lead = 0.0f;
    if (cfg.shift_lead_ms > 0) {
        float slope = rpm_slope(s, now, 120);          // rpm per second
        if (slope > 0) lead = slope * (cfg.shift_lead_ms / 1000.0f);
        if (lead < 0) lead = 0;
        if (lead > 800.0f) lead = 800.0f;
    }

    // Never aim above the real limiter: FH4 reports EngineMaxRpm a bit higher
    // than where the engine actually cuts, so cap the trigger at 93%.
    float trigger = std::min(target, maxr * 0.93f);
    // The downshift line is derived from the ECONOMY schedule, never from the
    // redline trigger: otherwise, right after a redline upshift the rpm lands
    // below the downshift line and the box immediately shifts back down.
    float down_target = eco_target * cfg.down_hyst;

    // Do not upshift while the brake is down: a real box stays in gear (or
    // drops one) under braking, and upshifting here would fight the brake rule.
    bool want_up = false;
    const char* up_why = "";
    if (!braking && now >= s.retry_up_at) {
        if (redline_mode) {
            if (redline_reached(cfg, s, now)) {
                want_up = true; up_why = "redline";
                // Re-validate the stored cut against what the engine really did.
                // A retune can move the limiter without changing EngineMaxRpm.
                const float obs = rpm_peak30(s);
                // A steady high-rpm cruise can also look like a plateau. The
                // real cut is always in the top few percent of EngineMaxRpm, so
                // anything below limiter_floor_ratio is not a limiter at all.
                const bool plausible = obs >= maxr * cfg.limiter_floor_ratio;
                if (obs > 800.0f && plausible &&
                    (s.limiter <= 0.0f ||
                     obs > s.limiter * 1.01f ||
                     obs < s.limiter * 0.95f)) {
                    const bool first_time = (s.limiter <= 0.0f);
                    s.limiter = obs;
                    if (s.car_idx >= 0 && s.car_idx < (int)g_cars.size()) {
                        CarRecord& rec = g_cars[s.car_idx];
                        if (fabsf(rec.limiter - obs) > 1.0f) {
                            rec.limiter = obs;
                            rec.dirty = true;
                            if (first_time) {
                                learning_save(kLearnFile);   // persist immediately
                                dash_break();
                                printf("[learn] limiter learned: %.0f rpm (car #%d) -> %s\n",
                                       s.limiter, rec.ordinal, kLearnFile);
                            }
                        }
                    }
                }
            }
        } else if (s.rpm + lead >= trigger) {
            want_up = true; up_why = "rpm target";
        }
    }

    if (want_up) {
        if (++s.up_frames >= cfg.confirm_frames) {
            s.up_frames = 0;
            do_shift(cfg, s, +1, up_why, target, now);
            return;
        }
    } else {
        s.up_frames = 0;
    }

    // ---- lugging: too-low rpm while already asking for torque -------------
    if (now >= s.retry_down_at && can_down && down_allowed &&
        s.rpm < maxr * cfg.lug_rpm_ratio && thr > cfg.lug_thr) {
        if (++s.lug_frames >= cfg.confirm_frames + 2) {
            s.lug_frames = 0;
            do_shift(cfg, s, -1, "lugging", 0, now);
            return;
        }
    } else {
        s.lug_frames = 0;
    }

    // ---- firm part throttle below the downshift line: drop a gear ----------
    if (now >= s.retry_down_at && can_down && down_allowed && !thr_closed &&
        thr > cfg.load_thr && s.rpm < down_target) {
        if (++s.load_frames >= cfg.confirm_frames + 3) {
            s.load_frames = 0;
            do_shift(cfg, s, -1, "load", 0, now);
            return;
        }
    } else {
        s.load_frames = 0;
    }

    // ---- braking downshift (engine braking, like a real auto) -------------
    if (cfg.brake_downshift && now >= s.retry_down_at && can_down && down_allowed && braking &&
        s.rpm < maxr * cfg.brake_rpm_ratio) {
        if (++s.brake_frames >= cfg.confirm_frames + 2) {
            s.brake_frames = 0;
            do_shift(cfg, s, -1, "brake", 0, now);
            return;
        }
    } else {
        s.brake_frames = 0;
    }

    // ---- coasting with the throttle shut: keep the engine off idle --------
    // The threshold MUST sit clearly below the light-throttle upshift point,
    // otherwise the two rules sit on the same rpm and hunt against each other.
    float coast_rpm = std::min(lo * cfg.coast_hyst, maxr * cfg.coast_rpm_ratio);
    if (cfg.coast_downshift && now >= s.retry_down_at && can_down && down_allowed && thr_closed &&
        now - s.last_up_t > (unsigned long long)cfg.coast_hold_ms &&
        s.rpm < coast_rpm) {
        if (++s.coast_frames >= cfg.confirm_frames + 3) {
            s.coast_frames = 0;
            do_shift(cfg, s, -1, "coast", 0, now);
            return;
        }
    } else {
        s.coast_frames = 0;
    }
}

// ---------------------------------------------------------------------------
// Packet decode (+ optional recording / byte statistics)
// ---------------------------------------------------------------------------
static FILE* g_rec = nullptr;
static unsigned long long g_rec_count = 0;
static volatile LONG g_stop = 0;

static BOOL WINAPI ctrl_handler(DWORD type) {
    if (type == CTRL_C_EVENT || type == CTRL_BREAK_EVENT ||
        type == CTRL_CLOSE_EVENT || type == CTRL_LOGOFF_EVENT ||
        type == CTRL_SHUTDOWN_EVENT) {
        g_stop = 1;
        Sleep(150);          // let the main loop flush and close the file
        return TRUE;
    }
    return FALSE;
}

static bool plausible_speed(float v) { return v > -1.0f && v < 200.0f; }

// ---------------------------------------------------------------------------
// Real, measured offsets.
//
// Taken from a 40 s / 5315 packet capture of FH4 (324-byte Dash):
//     offset 315 = Accel      (correlates +0.71 with d(speed))
//     offset 316 = Brake      (correlates -0.82 with d(speed))
//     offset 319 = Gear       (1 = 1st, 2 = 2nd ... 0 = neutral)
//     offset 256 = Speed      (exactly matches |velocity| at 32,36,40)
// The classic 311-byte layout uses 303 / 304 / 307 / 244 instead.
// Anything else falls back to the end-relative guess.
// ---------------------------------------------------------------------------
struct Layout { int accel, brake, gear, speed; };

static Layout layout_for(int len) {
    if (len >= 324) return Layout{315, 316, 319, 256};
    if (len == 311) return Layout{303, 304, 307, 244};
    return Layout{-1, -1, -1, -1};
}

static int resolve_off(int override_, int from_layout, int tail_relative) {
    if (override_ >= 0) return override_;
    if (from_layout >= 0) return from_layout;
    return tail_relative;
}

static int off_accel(const State& s, const Config& c) {
    Layout L = layout_for(s.pkt_len);
    return resolve_off(c.off_accel, L.accel, s.pkt_len - TAIL_ACCEL);
}
static int off_brake(const State& s, const Config& c) {
    Layout L = layout_for(s.pkt_len);
    return resolve_off(c.off_brake, L.brake, s.pkt_len - TAIL_BRAKE);
}
static int off_gear(const State& s, const Config& c) {
    Layout L = layout_for(s.pkt_len);
    return resolve_off(c.off_gear, L.gear, s.pkt_len - TAIL_GEAR);
}

static void scan_update(State& s, const uint8_t* buf, int len) {
    if (len < SCAN_BYTES) return;
    if (!s.scan_init) { s.scan_init = true; }
    for (int i = 0; i < SCAN_BYTES; ++i) {
        unsigned v = buf[len - SCAN_BYTES + i];
        ByteScan& b = s.scan[i];
        if (v < b.mn) b.mn = v;
        if (v > b.mx) b.mx = v;
        b.seen[v >> 5] |= (1u << (v & 31));
        if (v == 255) ++b.n255;
        if (v == 0)   ++b.n0;
        ++b.n;
    }
}

static void scan_dump(const Config& cfg, const State& s) {
    if (!s.scan_init) return;
    dash_break();
    printf("\n---- packet tail byte scan (len=%d) ----------------------------\n",
           s.pkt_len);
    printf("  off   dflt    min   max  distinct   n0   n255   hint\n");
    for (int i = 0; i < SCAN_BYTES; ++i) {
        const ByteScan& b = s.scan[i];
        int off = s.pkt_len - SCAN_BYTES + i;
        int distinct = 0;
        for (int w = 0; w < 8; ++w) {
            unsigned m = b.seen[w];
            while (m) { m &= m - 1; ++distinct; }
        }
        const char* hint = "";
        if (b.mn >= 1 && b.mx <= 12 && distinct <= 10) hint = "<== looks like GEAR";
        else if (b.n255 > 0 && b.n0 > 0 && distinct > 20) hint = "<== looks like THROTTLE/BRAKE";

        const char* marker = "";
        if (off == off_accel(s, cfg)) marker = "[accel]";
        else if (off == off_brake(s, cfg)) marker = "[brake]";
        else if (off == off_gear(s, cfg)) marker = "[gear]";

        printf("  %4d  %5s  %5u %5u  %8d %4u %6u   %s %s\n",
               off, marker, b.mn, b.mx, distinct, b.n0, b.n255, hint, "");
    }
    printf("----------------------------------------------------------------\n");
    printf(" floor the throttle: the byte that jumps to 255 is ACCEL.\n");
    printf(" press the brake: the byte that jumps to 255 is BRAKE.\n");
    printf(" the small number that steps 2,3,4 as you accelerate is GEAR.\n\n");
}

static bool decode(State& s, const uint8_t* buf, int len, const Config& cfg) {
    if (len == PKT_SLED) {
        unsigned long long now = GetTickCount64();
        if (now - s.last_bad_size > 5000) {
            s.last_bad_size = now;
            say("[!] Received a %d-byte \"Sled\" packet, it has no throttle/gear.\n"
                "    Set Data Out format to \"Dash\".\n", len);
        }
        return false;
    }
    if (len < 300) {
        unsigned long long now = GetTickCount64();
        if (now - s.last_bad_size > 5000) {
            s.last_bad_size = now;
            say("[!] Unexpected packet size: %d bytes (expected 311 or 324).\n", len);
        }
        return false;
    }

    if (len <= (int)sizeof(s.pkt)) memcpy(s.pkt, buf, len);
    s.pkt_len = len;

    s.race_on = rd_i32(buf + OFF_IS_RACE_ON) != 0;
    s.max_rpm = rd_f32(buf + OFF_MAX_RPM);
    s.rpm     = rd_f32(buf + OFF_RPM);

    // car id only changes when the player switches car or restarts, so this
    // costs one comparison per packet.
    {
        // The game reports CarOrdinal 0 outside the car and may report junk
        // while switching. Only bind after the same non-zero id has been seen
        // for ~25 packets, and only when it really changed.
        // Re-evaluated every packet so switching back to a petrol car in the
        // same session turns the eco schedule back on.
        s.num_cyl = rd_i32(buf + OFF_NUM_CYL);
        if (s.max_rpm > 800.0f) {
            const bool ev = (s.num_cyl == 0);
            if (ev != s.is_ev) {
                s.is_ev = ev;
                if (ev) printf("[learn] electric car detected (0 cylinders) - sport mode only\n");
            }
        }
        int ord = rd_i32(buf + OFF_CAR_ORDINAL);
        if (ord > 0 && ord != s.bound_ordinal) {
            if (ord == s.pend_ord) { if (s.pend_cnt < 1000) ++s.pend_cnt; }
            else { s.pend_ord = ord; s.pend_cnt = 0; }
            if (s.pend_cnt >= 25) car_bind(s, cfg, ord, s.max_rpm);
        }
    }

    s.thr   = buf[off_accel(s, cfg)] / 255.0f;
    s.brake = buf[off_brake(s, cfg)] / 255.0f;
    s.gear  = buf[off_gear(s, cfg)];

    // Speed: layout table first, config override wins, sanity check after.
    {
        Layout L = layout_for(len);
        int sp_off = resolve_off(cfg.off_speed, L.speed, OFF_SPEED_A);
        float sp = rd_f32(buf + sp_off);
        if (!plausible_speed(sp) && len >= OFF_SPEED_B + 4) {
            int alt = (sp_off == OFF_SPEED_A) ? OFF_SPEED_B : OFF_SPEED_A;
            float sp2 = rd_f32(buf + alt);
            if (plausible_speed(sp2)) sp = sp2;
        }
        s.speed = plausible_speed(sp) ? sp : 0.0f;
    }

    if (cfg.scan) scan_update(s, buf, len);

    if (g_rec) {
        uint32_t n32 = (uint32_t)len;
        uint64_t t64 = GetTickCount64();
        fwrite(&n32, sizeof(n32), 1, g_rec);
        fwrite(&t64, sizeof(t64), 1, g_rec);
        fwrite(buf, 1, len, g_rec);
        if ((++g_rec_count & 63) == 0) fflush(g_rec);
    }

    s.have = true;
    return true;
}

// ---------------------------------------------------------------------------
// --probe implementation (needs State + tap_key, so it lives down here)
// ---------------------------------------------------------------------------
static void probe_report(const Config& cfg, const Probe& p) {
    dash_break();
    printf("\n================ KEY PROBE RESULT ================\n");
    printf(" upshift   (%s) : %s\n", key_name(cfg.key_up),
           p.up_ok ? "WORKS - the gear changed" : "NO EFFECT");
    printf(" downshift (%s) : %s\n", key_name(cfg.key_down),
           p.down_ok ? "WORKS - the gear changed" : "NO EFFECT");
    printf("--------------------------------------------------\n");
    if (!p.up_ok && !p.down_ok)
        printf(" Neither key does anything. Most likely the transmission is\n"
               " still AUTO (Settings -> Controls -> Transmission = Manual),\n"
               " or neither key is bound, or the game window lost focus.\n");
    else if (p.up_ok && !p.down_ok)
        printf(" Upshift works, downshift does not: Q is not bound to Shift Down.\n"
               " Settings -> Controls -> Keyboard -> Reset to Defaults.\n");
    else if (!p.up_ok && p.down_ok)
        printf(" Downshift works, upshift does not: E is not bound to Shift Up.\n");
    else
        printf(" Both keys work. The gearbox problem is in packet decoding, not keys.\n"
               " Next step: run with --scan and send the table.\n");
    printf("==================================================\n");
}

static void run_probe(const Config& cfg, State& s, Probe& p,
                      unsigned long long now) {
    if (p.done) return;

    switch (p.state) {
    case 0:   // wait until we are actually rolling in a forward gear
        if (s.race_on && s.gear >= 2 && s.gear <= 10 && s.speed > 3.0f) {
            p.gear0 = s.gear;
            dash_break();
            printf("[probe] gear=%d, sending UPSHIFT (%s)...\n",
                   p.gear0, key_name(cfg.key_up));
            if (!cfg.dry_run) tap_key(cfg.key_up, cfg.tap_ms);
            p.t0 = now;
            p.state = 1;
        }
        break;

    case 1:
        if (s.gear != p.gear0) {
            p.up_ok = true;
            dash_break();
            printf("[probe] upshift confirmed: %d -> %d\n", p.gear0, s.gear);
            p.gear0 = s.gear;
            printf("[probe] sending DOWNSHIFT (%s)...\n", key_name(cfg.key_down));
            if (!cfg.dry_run) tap_key(cfg.key_down, cfg.tap_ms);
            p.t0 = now;
            p.state = 2;
        } else if (now - p.t0 > 1500) {
            p.up_ok = false;
            dash_break();
            printf("[probe] upshift had no effect after 1.5 s\n");
            p.gear0 = s.gear;
            printf("[probe] sending DOWNSHIFT (%s)...\n", key_name(cfg.key_down));
            if (!cfg.dry_run) tap_key(cfg.key_down, cfg.tap_ms);
            p.t0 = now;
            p.state = 2;
        }
        break;

    case 2:
        if (s.gear != p.gear0) {
            p.down_ok = true;
            dash_break();
            printf("[probe] downshift confirmed: %d -> %d\n", p.gear0, s.gear);
            probe_report(cfg, p);
            p.done = true;
            p.state = 3;
        } else if (now - p.t0 > 1500) {
            p.down_ok = false;
            probe_report(cfg, p);
            p.done = true;
            p.state = 3;
        }
        break;

    default:
        break;
    }
}

// ---------------------------------------------------------------------------

// print_banner() lives in banner.h so this file stays pure ASCII


// ---------------------------------------------------------------------------
// main
// ---------------------------------------------------------------------------
int main(int argc, char** argv) {
    SetConsoleOutputCP(CP_UTF8);           // box-drawing banner
    setvbuf(stdout, nullptr, _IONBF, 0);   // keep logs live even when redirected

    DWORD conmode = 0;
    g_tty = GetConsoleMode(GetStdHandle(STD_OUTPUT_HANDLE), &conmode) != 0;
    g_session_id = (unsigned long long)time(nullptr);   // LRU stamp

    const char* ini = "autobox.ini";
    Config cfg;
    bool cli_dry = false, cli_nofocus = false, cli_dump = false, cli_verbose = false;
    bool cli_scan = false, cli_probe = false;
    int  cli_port = 0;
    int  cli_rec_secs = 0;
    const char* rec_path = nullptr;
    const char* rep_path = nullptr;

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--help" || a == "-h") {
            printf("usage: fh4-autobox.exe [config.ini] [--dry] [--no-focus] [--dump]\n"
                   "                       [--scan] [--probe] [--record F [--record-secs N]]\n"
                   "                       [--replay F] [--port N] [-v]\n");
            return 0;
        } else if (a == "--dry")      cli_dry = true;
        else if (a == "--no-focus")   cli_nofocus = true;
        else if (a == "--dump")       cli_dump = true;
        else if (a == "--scan")       cli_scan = true;
        else if (a == "--probe")      cli_probe = true;
        else if (a == "-v")           cli_verbose = true;
        else if (a == "--port" && i + 1 < argc) cli_port = atoi(argv[++i]);
        else if (a == "--record" && i + 1 < argc) rec_path = argv[++i];
        else if (a == "--record-secs" && i + 1 < argc) cli_rec_secs = atoi(argv[++i]);
        else if (a == "--replay" && i + 1 < argc) rep_path = argv[++i];
        else                          ini = argv[i];
    }

    if (!load_config(ini, cfg)) {
        printf("[i] %s not found, using built-in defaults\n", ini);
    }
    if (cli_dry)      cfg.dry_run = true;
    if (cli_nofocus)  cfg.require_focus = false;
    if (cli_dump)     cfg.dump = true;
    if (cli_verbose)  cfg.verbose = true;
    if (cli_scan)     cfg.scan = true;
    if (cli_probe) { cfg.probe = true; cfg.require_focus = true; }
    if (cli_port > 0) cfg.port = cli_port;

    print_banner();
    printf(" config      : %s\n", ini);
    if (!rep_path) printf(" udp port    : %d\n", cfg.port);
    printf(" shift keys  : up=%s (0x%02X)   down=%s (0x%02X)\n",
           key_name(cfg.key_up), cfg.key_up, key_name(cfg.key_down), cfg.key_down);
    printf(" cooldown    : %d ms      tap: %d ms      heartbeat: %d ms\n",
           cfg.cooldown_ms, cfg.tap_ms, cfg.heartbeat_ms);
    printf(" gear byte   : 1st gear = %s\n",
           cfg.first_gear > 0 ? std::to_string(cfg.first_gear).c_str() : "auto");
    printf(" eco mode    : throttle < %.0f%%  ->  shift %.0f rpm .. %.0f%% of max (lead %d ms)\n",
           cfg.redline_thr * 100.0f, cfg.up_rpm_low,
           cfg.eco_top_ratio * 100.0f, cfg.shift_lead_ms);
    printf(" redline mode: throttle >= %.0f%% -> hold until the engine stops pulling\n",
           cfg.redline_thr * 100.0f);
    printf("               (rpm >= %.0f%% of max, flat for %d ms after a climb)\n",
           cfg.redline_min_ratio * 100.0f, cfg.redline_window_ms);
    printf(" dry run     : %s\n", cfg.dry_run ? "YES (no keys are sent)" : "no");
    printf(" focus lock  : %s\n", cfg.require_focus ? "on (only while FH4 is active)" : "OFF");
    if (cfg.scan) printf(" scan mode   : ON - driving data is analysed, offsets printed\n");
    if (cfg.probe) printf(" probe mode  : ON - will test both shift keys once, then exit\n");
    if (rec_path) printf(" recording   : %s", rec_path);
    if (rec_path) printf("  (scan implied)\n");
    printf("---------------------------------------------------------\n");

    if (cfg.learn) {
        learning_load(kLearnFile);
        if (!g_cars.empty()) printf("[learn] %d car(s) loaded from %s\n",
                                    (int)g_cars.size(), kLearnFile);
    }

    State st;
    Probe pr;
    unsigned long long last_save = GetTickCount64();

    // ---------- replay mode -------------------------------------------------
    if (rep_path) {
        FILE* f = fopen(rep_path, "rb");
        if (!f) { printf("[x] cannot open %s\n", rep_path); return 1; }
        printf("[i] replaying %s\n", rep_path);
        unsigned long long base = 0;
        for (;;) {
            uint32_t n32 = 0; uint64_t t64 = 0;
            if (fread(&n32, sizeof(n32), 1, f) != 1) break;
            if (fread(&t64, sizeof(t64), 1, f) != 1) break;
            if (n32 == 0 || n32 > 2048) break;
            uint8_t buf[2048];
            if (fread(buf, 1, n32, f) != n32) break;
            if (base == 0) base = t64;
            unsigned long long now = (t64 >= base) ? (t64 - base) + 1 : 1;
            if (decode(st, buf, n32, cfg)) evaluate(cfg, st, now);
        }
        fclose(f);
        dash_break();
        printf("[i] replay done: %d shifts taken\n", st.shift_count);
        return 0;
    }

    // ---------- live mode ---------------------------------------------------
    // The record clock starts on the FIRST decoded packet, so waiting in a menu
    // does not eat into the requested duration.
    unsigned long long rec_start = 0;
    if (rec_path) {
        cfg.scan = true;                       // we want the byte table on stop
        g_rec = fopen(rec_path, "wb");
        if (!g_rec) printf("[!] cannot open %s for writing\n", rec_path);
        else {
            SetConsoleCtrlHandler(ctrl_handler, TRUE);
            g_rec_show = true;
        }
    }

    printf(" Make sure: Transmission = MANUAL, Data Out = ON / Dash / 127.0.0.1:%d\n",
           cfg.port);
    printf(" In game   : Shift Up = %s, Shift Down = %s\n",
           key_name(cfg.key_up), key_name(cfg.key_down));
    printf("---------------------------------------------------------\n");

    WSADATA wsa;
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
        printf("[x] WSAStartup failed\n");
        return 1;
    }

    SOCKET sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock == INVALID_SOCKET) {
        printf("[x] socket() failed: %d\n", WSAGetLastError());
        WSACleanup();
        return 1;
    }

    sockaddr_in addr = {};
    addr.sin_family = AF_INET;
    // Loopback only. The game is configured to send Data Out to 127.0.0.1, so
    // there is no reason to listen on every interface. Binding to ANY would let
    // anything on the LAN poke a socket that synthesises key presses, and would
    // also make Windows Firewall ask the user for network permission.
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons((u_short)cfg.port);

    if (bind(sock, (sockaddr*)&addr, sizeof(addr)) == SOCKET_ERROR) {
        printf("[x] bind() on port %d failed: %d  (another telemetry app using it?)\n",
               cfg.port, WSAGetLastError());
        closesocket(sock);
        WSACleanup();
        return 1;
    }
    u_long nb = 1;
    ioctlsocket(sock, FIONBIO, &nb);

    say("[i] listening for telemetry on UDP %d ...\n", cfg.port);

    static uint8_t buf[2048];
    unsigned long long last_rx = GetTickCount64();
    unsigned long long last_warn = 0;
    unsigned long long next_scan = GetTickCount64() + 6000;
    bool announced = false;

    for (;;) {
        if (g_stop) break;

        fd_set rs;
        FD_ZERO(&rs);
        FD_SET(sock, &rs);
        timeval tv = {0, 5000};   // 5 ms

        int sel = select(0, &rs, nullptr, nullptr, &tv);
        if (sel > 0) {
            for (;;) {
                int n = recv(sock, (char*)buf, sizeof(buf), 0);
                if (n <= 0) break;
                if (decode(st, buf, n, cfg)) {
                    last_rx = GetTickCount64();
                    if (rec_path && rec_start == 0) {
                        rec_start = last_rx;
                        dash_break();
                        printf("[REC] started, keep driving for %d s ...\n", cli_rec_secs);
                    }
                    if (!announced) {
                        announced = true;
                        dash_break();
                        printf("[i] telemetry OK (%d byte Dash packet, tail-anchored), "
                               "max rpm = %.0f\n", n, st.max_rpm);
                    }
                }
            }
        }

        unsigned long long now = GetTickCount64();

        if (cfg.scan && now >= next_scan) {
            next_scan = now + 6000;
            scan_dump(cfg, st);
        }

        if (!announced && now - last_warn > 5000) {
            last_warn = now;
            printf("[i] waiting for Data Out packets on UDP %d ...\n", cfg.port);
        } else if (announced && now - last_rx > 3000 && now - last_warn > 5000) {
            last_warn = now;
            dash_break();
            printf("[!] telemetry stopped (game paused / menu / Data Out off?)\n");
        }

        if (cfg.learn && now - last_save > 3000 && learning_dirty()) {
            learning_save(kLearnFile);
            last_save = now;
        }

        if (st.have && now - last_rx < 1000) {
            if (cfg.probe) {
                run_probe(cfg, st, pr, now);
                if (pr.done) break;
            } else {
                evaluate(cfg, st, now);
            }
        }

        if (rec_start) g_rec_elapsed = (now - rec_start) / 1000.0;

        if (rec_path && rec_start && cli_rec_secs > 0 &&
            now - rec_start >= (unsigned long long)cli_rec_secs * 1000ull) {
            dash_break();
            printf("[i] recording time reached (%d s), stopping.\n", cli_rec_secs);
            break;
        }
    }

    if (cfg.learn) learning_save(kLearnFile);

    if (g_rec) {
        fflush(g_rec);
        fclose(g_rec);
        g_rec = nullptr;
        double secs = (rec_start ? (GetTickCount64() - rec_start) : 0) / 1000.0;
        dash_break();
        printf("\n[i] recorded %llu packets in %.1f s  ->  %s\n",
               g_rec_count, secs, rec_path);
        printf("[i] file size: ");
        FILE* szf = fopen(rec_path, "rb");
        if (szf) {
            fseek(szf, 0, SEEK_END);
            printf("%ld bytes", ftell(szf));
            fclose(szf);
        }
        printf("\n");
        if (cfg.scan) scan_dump(cfg, st);
        printf("[i] send this file to the developer; "
               "`--replay %s` reproduces it offline.\n", rec_path);
    }

    closesocket(sock);
    WSACleanup();
    return 0;
}
