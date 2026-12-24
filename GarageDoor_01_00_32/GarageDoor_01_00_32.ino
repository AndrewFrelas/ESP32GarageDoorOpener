/*
 * Garage Door Controller - ESP32 WROOM, Security+ 1.0 / 2.0 wall wire, Matter over Wi-Fi.
 * Version 01.00.32
 *
 * Arduino IDE: ESP32 Arduino core 4.0.0, board "ESP32 Dev Module",
 * Tools > Partition Scheme > "No FS 4MB (2MB APP x2)". No other files or libraries are needed.
 *
 * This program is free software: you can redistribute it and/or modify it under the terms of the
 * GNU General Public License as published by the Free Software Foundation, either version 3 of the
 * License, or (at your option) any later version. It comes WITHOUT ANY WARRANTY. See LICENSE.
 *
 * Contains, modified for this program (two doors, Security+ 1.0 and restart fixes, C++):
 *   gdolib   Copyright (C) 2024 Konnected Inc., https://github.com/konnected-io/gdolib
 *   secplus  Copyright 2022 Clayton Smith (argilo@gmail.com), https://github.com/argilo/secplus
 */

#include <Arduino.h>
#include <driver/gpio.h>
#include <driver/uart.h>

/* ================================================================================================
 * Configuration
 * ================================================================================================ */
/* ---- Firmware identity ---- */
#define FW_VERSION_STRING        "01.00.32"
#define FW_VERSION_NUMBER        10032UL           /* xx.xx.xx -> xxxxxx, for Matter SoftwareVersion */
#define FW_PRODUCT_NAME          "Garage Door Controller"
#define FW_DEFAULT_VENDOR_NAME   "Open Source"

/* ---- Hardware (ESP32 WROOM, decided pin map) ---- */
#define DOOR_MAX_COUNT           2
#define DOOR1_UART               UART_NUM_1
#define DOOR1_TX_PIN             GPIO_NUM_25
#define DOOR1_RX_PIN             GPIO_NUM_34
#define DOOR2_UART               UART_NUM_2
#define DOOR2_TX_PIN             GPIO_NUM_26
#define DOOR2_RX_PIN             GPIO_NUM_35
#define DOOR_UART_INVERTED       true              /* 2N3904 / 2N2222 interface inverts both lines */

/* ---- Door wiring check (detects miswired door lines and remaps them) ----
 * Only GPIO25/26 can drive a TX line (GPIO34/35 are input-only). The check sends status requests
 * (never a door, light or lock command) out of each TX-capable pin and counts line edges on the
 * other pins: the pin on the same red wire shows our transmission and the opener's reply. */
#define WIRE_PIN_COUNT           4
#define WIRE_PINS                {GPIO_NUM_34, GPIO_NUM_35, GPIO_NUM_25, GPIO_NUM_26}
#define WIRE_TX_PINS             {GPIO_NUM_25, GPIO_NUM_26}
#define WIRE_TX_PIN_COUNT        2
#define WIRE_BASELINE_MS         500UL             /* edges counted with nothing sent (opener chatter) */
#define WIRE_SYNC_WAIT_MS        16000UL           /* longest gdolib sync (auto protocol) plus margin */
#define WIRE_MIN_EDGES           40                /* fewer edges than this is not a line */
#define WIRE_EDGE_RATIO          4                 /* partner must have this many times the next pin */
#define WIRE_AUTO_AFTER_FAILS    3                 /* automatic check after this many failed syncs */
#define WIRE_PROBE_DRIVE         GPIO_DRIVE_CAP_1  /* about 10 mA while probing (pin may face an RX node) */
#define WIRE_RUN_DRIVE           GPIO_DRIVE_CAP_2  /* ESP-IDF default drive for normal operation */
#define DOOR_MAINT_SWAP_SETTINGS {DS_PROTOCOL, DS_OPEN_MS, DS_CLOSE_MS, DS_LEARN, DS_CMD_MS, DS_TOGGLE_ONLY, DS_OBST_STATUS}

/* ---- Time sync (timesync, ntpsel) ---- */
#define NTP_REPLY_WAIT_MS        30000UL           /* one attempt: SNTP start delay (up to 5 s) + name lookup + 15 s reply timeout */
#define NTP_RETRY_ALL_FAILED_MS  60000UL           /* no server answered: next round (primary, then backup) after this */
#define NTP_PRIMARY_RECHECK_MS   300000UL          /* backup active: ask the primary again this often */

/* ---- Console ---- */
#define CONSOLE_BAUD             115200
#define CLI_LINE_MAX             256
#define CLI_TASKS_SLACK          4                 /* extra slots in case tasks start while listing */

/* ---- Wi-Fi / portal ---- */
#define AP_SSID_PREFIX           "GarageDoor-"
#define AP_IP_OCTETS             192, 168, 4, 1
#define AP_NETMASK_OCTETS        255, 255, 255, 0
#define AP_CHANNEL               6
#define AP_MAX_CLIENTS           2
#define DNS_PORT                 53
#define WIFI_BOOT_WAIT_MS        20000UL           /* wait for STA before starting Matter at boot */
#define WIFI_PORTAL_CLOSE_GRACE_MS 60000UL         /* keep fallback AP up after STA returns */
#define WIFI_CANCEL_WAIT_MS      200UL             /* after cancelling a connect attempt, before the next */
#define WIFI_DISCONNECT_WAIT_MS  2000UL            /* wait for the link to drop before reconfiguring */
#define WIFI_SET_CONFIG_TRIES    10                /* driver busy (ESP_ERR_WIFI_STATE) retries */
#define WIFI_RECONNECT_KICK_MS   30000UL           /* still not connected this long after the last attempt: try again */
#define WIFI_SCAN_LOCK_WAIT_MS   8000UL            /* CLI scan waits this long for another scan to finish */
#define WIFI_WEB_SCAN_EXPIRE_MS  60000UL           /* uncollected web scan results are dropped after this */
#define WIFI_PIN_FALLBACK_MS     60000UL           /* pinned access point unreachable this long: join any */
#define WIFI_UNLOCK_AFTER_MS     20000UL           /* after a roam, rejoin any access point if the link is lost */

/* ---- Network watch (netwatch): link check, roaming ---- */
#define NETWATCH_TASK_STACK      4096
#define NETWATCH_TASK_PRIORITY   2
#define NETWATCH_TICK_MS         1000UL
#define NETWATCH_SETTLE_MS       30000UL           /* first check this long after connecting */
#define NETWATCH_CHECK_MS        30000UL           /* link check period */
#define NETWATCH_RETRY_MS        30000UL           /* retry delay when a scan or roam had to wait */
#define NETWATCH_PING_COUNT      3                 /* one reply out of these is a pass */
#define NETWATCH_PING_INTERVAL_MS 1000
#define NETWATCH_PING_TIMEOUT_MS 1000
#define NETWATCH_PING_DATA_SIZE  32
#define NETWATCH_PING_ID         0x4744            /* ICMP echo identifier ("GD") */
#define NETWATCH_PING_RX_BUF     128               /* IP header + echo reply */
#define NETWATCH_FAILS_TO_RECONNECT 3              /* failed checks in a row before reconnecting */
#define NETWATCH_RECONNECTS_TO_REBOOT 2            /* reconnects without a passing check before rebooting */
#define NETWATCH_NO_WIFI_REBOOT_MS (15UL * 60UL * 1000UL) /* no Wi-Fi this long: reboot (as ESPHome) */
#define NETWATCH_REBOOT_DELAY_MS 2000UL
/* Post-connect roaming, ESPHome 2026.1 rules */
#define NETWATCH_ROAM_INTERVAL_MS (5UL * 60UL * 1000UL)
#define NETWATCH_ROAM_MAX_CHECKS 3
#define NETWATCH_ROAM_SKIP_RSSI  (-49)             /* signal better than this: no scan */
#define NETWATCH_ROAM_MIN_GAIN_DB 10               /* move only to an access point this much stronger */
#define NETWATCH_PIN_MIN_RSSI    (-80)             /* pinned access point usable again from this signal */
#define NETWATCH_SCAN_MAX_APS    12
#define NETWATCH_SCAN_MS_PER_CHAN 120

/* ---- Web server ---- */
#define WEB_PORT                 80
#define WEB_MAX_OPEN_SOCKETS     3                 /* kept-alive connections; least recently used is closed when full */
#define WEB_BACKLOG              3
#define WEB_SHED_MIN_BLOCK       6144              /* refuse requests (503) below this largest free data block */
#define WEB_SHED_MIN_FREE        10240             /* ... or below this much free data RAM */
#define WEB_SHED_LOG_MS          60000UL           /* at most one "low memory" log line per minute */
#define WEB_RECV_TIMEOUT_S       5
#define WEB_SEND_TIMEOUT_S       5
#define WEB_STACK_SIZE           5632              /* measured peak 3.6 KB (web console, chunked replies) */
#define WEB_TASK_PRIORITY        5
#define WEB_MAX_URI_HANDLERS     24
#define WEB_MAX_BODY             2048              /* JSON / form bodies; OTA is streamed */
#define WEB_AUTH_USER            "admin"
#define WEB_WDT_PERIOD_MS        30000UL           /* each loopback probe leaves a TIME_WAIT connection: not too often */
#define WEB_WDT_PROBE_TIMEOUT_MS 4000
#define WEB_WDT_FAILS_TO_RESTART 2
#define WEB_WDT_RESTARTS_TO_REBOOT 2

/* ---- Log ---- */
#define LOG_NVS_NAMESPACE        "gdlog"           /* log lines live in NVS, keys r0..r9 */
#define LOG_RECORD_SIZE          128
#define LOG_TEXT_MAX             (LOG_RECORD_SIZE - 16)
#define LOG_QUEUE_DEPTH          16
#define LOG_FLASH_WRITES_PER_MIN 60                /* rate limit to protect flash */
#define LOG_LINES_MAX_SETTING    10                /* the log never holds more lines than this; older lines are dropped */
#define LOG_PIECE_MAX            160               /* framework log line assembled from pieces */

/* ---- Health / OTA ---- */
#define TWDT_TIMEOUT_MS          10000
#define OTA_VERIFY_MIN_UPTIME_MS 60000UL
#define OTA_VERIFY_DEADLINE_MS   300000UL
#define OTA_BUF_SIZE             4096
#define OTA_RECV_TIMEOUTS        5                 /* receive timeouts in a row (5 s each) before giving up */

/* ---- Doors ---- */
#define DOOR_TASK_STACK          4096              /* measured peak about 1.7 KB */
#define DOOR_TASK_PRIORITY       6
#define DOOR_CMD_QUEUE_DEPTH     16
#define DOOR_ROLLING_SAVE_DELAY_MS 2000UL
#define DOOR_ROLLING_BOOT_MARGIN 16                 /* never reuse a rolling code after an unclean reset */
#define DOOR_SYNC_MAX_TRIES      3                 /* failed syncs before the door stops sending (safety) */
#define DOOR_SYNC_ROLLING_BUMP   100
#define DOOR_WARN_TOGGLE_MS      1000UL
#define DOOR_MAINT_REBOOT_MS     2000UL            /* restart delay after re-pair / reset travel times */
#define DOOR_MAX_LISTENERS       4                 /* state change listeners (Matter, MQTT) */
/* Security+ 2.0 client ID format, same as Konnected's re-sync generator:
 * ((random & 0x7F7F) << 16) | 0x2908 (gdolib's default ID is 0x2908). */
#define DOOR_CLIENT_ID_SUFFIX    0x2908u
#define DOOR_CLIENT_ID_RAND_MASK 0x7F7Fu
/* Door alerts (doorfault): minutes a door may stay Open / Stopped part way before it is reported
 * as a fault to the smart home (Window Covering SafetyStatus). 0 = off. */
#define ALERT_OPEN_MIN_DEFAULT   10
#define ALERT_PARTIAL_MIN_DEFAULT 10
#define ALERT_MIN_MAX            1440              /* one day */
#define MATTER_FAULTS_DEFAULT    0                 /* report faults to the smart home: off until tested */
#define MATTER_ALERT_SENSORS_DEFAULT 1             /* per door "left open" and "part open" contact sensors */

/* ---- Matter ---- */
#define MATTER_WINDOW_DEFAULT_S  900
#define MATTER_WINDOW_MIN_S      180
#define MATTER_WINDOW_MAX_S      900
#define MATTER_QR_MAX_VERSION    10                /* QR symbol version cap; a Matter payload needs version 2 or 3 */
#define MATTER_QR_BORDER         4                 /* quiet zone in modules, QR standard minimum is 4 */
#define MATTER_QR_TERM_BORDER    2                 /* quiet zone for the serial console print */
/* Recovery (recovery): unstable restarts in a row (crash, watchdog, automatic restart; never power
 * on) before the controller starts in safe mode, and how long a normal boot must run before the count
 * is cleared. Safe mode: Wi-Fi, web page, firmware update, CLI and settings only. */
#define RECOVERY_THRESHOLD       3
#define RECOVERY_STABLE_MS       180000UL
#define RECOVERY_NVS_NAMESPACE   "rcv"
#define RECOVERY_CRASH_BT_MAX    8                 /* call chain entries shown from the saved crash dump */
#define RECOVERY_CRASH_REASON_MAX 160              /* panic reason text read from the crash dump */
/* matter.type closure: Descriptor semantic tag that marks each Closure endpoint as a garage door
 * (Matter 1.5 standard namespaces: Closure namespace 0x44, tag GarageDoor 0x05). */
#define MATTER_CLOSURE_TAG_NS    0x44
#define MATTER_CLOSURE_TAG_KIND  0x05

/* mDNS alias: <hostname>.local as a delegated mDNS host next to Matter's own MAC-based host
 * name (Matter requires that one and resets it on every IP change, so it is never replaced). */
#define MDNS_ALIAS_CHECK_MS      5000UL            /* how often the alias is checked and repaired */
#define MDNS_ALIAS_MAX_ADDRS     (1 + CONFIG_LWIP_IPV6_NUM_ADDRESSES) /* IPv4 + every IPv6 address */
#define MDNS_ALIAS_LOG_EVERY     60                /* log repeated failures once per this many checks */
#define MDNS_ALIAS_ADD_WAIT_MS   1000UL            /* max wait for the mDNS task to register the alias */

/* ---- MQTT (mqtt) ---- */
#define MQTT_TASK_STACK          4096
#define MQTT_TASK_PRIORITY       3
#define MQTT_KEEPALIVE_S         60                /* MQTT keep alive; PINGREQ after this long without sending */
#define MQTT_PINGRESP_TIMEOUT_MS 15000UL           /* no PINGRESP within this: reconnect */
#define MQTT_CONNECT_TIMEOUT_MS  8000              /* TCP connect */
#define MQTT_CONNACK_TIMEOUT_MS  8000UL
#define MQTT_SEND_TIMEOUT_MS     5000
#define MQTT_BACKOFF_MIN_MS      2000UL
#define MQTT_BACKOFF_MAX_MS      60000UL
#define MQTT_POLL_MS             200UL             /* socket wait while connected (must be < 1000) */
#define MQTT_IDLE_POLL_MS        1000UL
#define MQTT_STATE_POLL_MS       1000UL            /* door states compared at least this often */
#define MQTT_RSSI_PERIOD_MS      60000UL
#define MQTT_RSSI_MIN_CHANGE     2                 /* dBm change needed to publish the signal again */
#define MQTT_RESTART_DELAY_MS    2000UL
#define MQTT_RX_BUF              1024              /* incoming packets; larger ones are acknowledged and dropped */
#define MQTT_TX_BUF              2048              /* largest outgoing packet (discovery config) */
#define MQTT_ERROR_MAX           96
#define MQTT_START_RETRY_MS      5000UL            /* task start failed (memory): try again this often */

/* ---- diagnostics / bounded waits ---- */
#define DIAG_RING_SIZE           32                /* progress markers kept for the "diag" command */
#define MATTER_STATUS_LOCK_MS    2000UL            /* max wait for the Matter stack lock in status reads */
#define WEB_CHUNK_SIZE           512               /* streamed responses are sent in pieces this size */
#define WEB_ACCEPT_ENCODING_MAX  512               /* longest Accept-Encoding header inspected */
#define WEB_WDT_STACK            3072              /* web server watchdog task */
#define WEB_STOP_STACK           3072              /* helper that stops the web server */
#define LOG_WRITER_STACK         4096              /* log writer task (NVS writes) */
#define WEB_WDT_STOP_TIMEOUT_MS  8000UL            /* web server stop must finish within this, else reboot */

/* ================================================================================================
 * Libraries (all part of the ESP32 Arduino core)
 * ================================================================================================ */
#include <esp_timer.h>
#include <esp_log.h>
#include <esp_rom_gpio.h>
#include <hal/uart_periph.h>
#include <string.h>
#include <inttypes.h>
#include <stddef.h>
#include <stdint.h>
#include <Matter.h>
#include <atomic>
#include <functional>
#include <IPAddress.h>
#include <esp_mac.h>
#include <time.h>
#include <nvs.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <stdarg.h>
#include <Preferences.h>
#include <ctype.h>
#include <esp_attr.h>
#include <rom/ets_sys.h>
#include <esp_random.h>
#include <esp_task_wdt.h>
#include <esp_core_dump.h>
#include <esp_system.h>
#include <esp_heap_caps.h>
#include <esp_ota_ops.h>
#include <DNSServer.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <lwip/inet_chksum.h>
#include <lwip/prot/icmp.h>
#include <lwip/sockets.h>
#include <esp_netif.h>
#include <mdns.h>
#include <esp_sntp.h>
#include <sys/time.h>
#include <esp_matter.h>
#include <app/clusters/closure-control-server/ClosureControlCluster.h>
#include <clusters/closure_control/integration.h>
#include <new>
#include <app/server/Server.h>
#include <platform/PlatformManager.h>
#include <transport/SecureSession.h>
#include <transport/Session.h>
#include <lib/core/ErrorStr.h>
#include <setup_payload/OnboardingCodesUtil.h>
#include <setup_payload/QRCodeSetupPayloadGenerator.h>
#include <qrcode.h>
#include <lwip/netdb.h>
#include <esp_http_server.h>
#include <mbedtls/base64.h>
#if CONFIG_BT_ENABLED
#include <esp_bt.h>
#endif

namespace garage {

/* ================================================================================================
 * Declarations: travellock
 * ================================================================================================ */
/*
 * travellock - door travel lock, pure logic, no hardware access, host testable.
 *
 * While a door is travelling (or about to, during the close warning) remote commands that move it are
 * refused, so repeated taps cannot stop a door part way. All times come from the door itself: the
 * learned open / close travel time, the close warning time, and the states the opener reports. When a
 * travel time is not known yet, the lock follows the opener's reported motion only.
 * Times are millis() values; comparisons are wrap-safe.
 */

enum TravelState : uint8_t { TS_UNKNOWN = 0, TS_OPEN, TS_CLOSED, TS_STOPPED, TS_OPENING, TS_CLOSING };

class TravelLock {
public:
    bool active() const { return active_; }

    /* A move command was accepted and acted on. waitMs: close warning time before the door moves
     * (0 without a warning). travelMs: learned travel time for the expected direction (0 = unknown).
     * restState: the state the door was in when the command was accepted. */
    void onCommand(uint32_t now, uint32_t waitMs, uint32_t travelMs, uint8_t restState) {
        if (waitMs == 0 && travelMs == 0) {
            return; /* nothing known to time it by: the opener's motion report starts the lock */
        }
        active_ = true;
        sawMotion_ = false;
        startState_ = restState;
        blockedNoted_ = false;
        travelMs_ = travelMs;
        deadline_ = now + waitMs + travelMs;
    }

    /* The opener reported a new door state. travelMs: learned travel time for the direction it reports
     * moving in (0 = unknown, ignored for resting states). */
    void onState(uint32_t now, uint8_t state, uint32_t travelMs) {
        if (state == TS_OPENING || state == TS_CLOSING) {
            if (!active_) {
                blockedNoted_ = false;
                startState_ = TS_UNKNOWN;
            }
            active_ = true;
            sawMotion_ = true;
            travelMs_ = travelMs;
            deadline_ = now + travelMs;
            return;
        }
        if (!active_) {
            return;
        }
        if ((state == TS_OPEN || state == TS_CLOSED || state == TS_STOPPED) &&
            (sawMotion_ || state != startState_)) {
            active_ = false;
        }
    }

    /* Call often. waiting: the close warning is still running. moving: the opener reports Opening or
     * Closing. Returns true when the lock has just been released by time. */
    bool tick(uint32_t now, bool waiting, bool moving) {
        if (!active_ || waiting) {
            return false;
        }
        if ((int32_t)(now - deadline_) < 0) {
            return false;
        }
        if (travelMs_ == 0) {
            /* Unknown travel time: once motion was reported only the opener's report ends the lock;
             * a lock that only covered the close warning ends with the warning. */
            if (sawMotion_) {
                return false;
            }
            active_ = false;
            return true;
        }
        if (moving) {
            /* Still reported moving after a full travel time: the final report may have been lost.
             * Allow one more travel time, then release so the door is never locked for good. */
            if ((int32_t)(now - (deadline_ + travelMs_)) < 0) {
                return false;
            }
        }
        active_ = false;
        return true;
    }

    /* A command was refused by the lock. True only the first time in this lock (to log once per trip). */
    bool noteBlocked() {
        if (blockedNoted_) {
            return false;
        }
        blockedNoted_ = true;
        return true;
    }

    void reset() {
        active_ = false;
        sawMotion_ = false;
        blockedNoted_ = false;
    }

private:
    bool active_ = false;
    bool sawMotion_ = false;
    bool blockedNoted_ = false;
    uint8_t startState_ = TS_UNKNOWN;
    uint32_t travelMs_ = 0;
    uint32_t deadline_ = 0;
};

/* ================================================================================================
 * Declarations: doorfault
 * ================================================================================================ */
/*
 * doorfault - door faults reported to the smart home (Window Covering SafetyStatus bits).
 * Pure logic, no Arduino calls, host tested. One instance per door, used by the door task only.
 *
 * Reasons and the SafetyStatus bit each one sets:
 *   DFR_OPEN_LONG     door Open for at least the open limit            -> PositionFailure
 *   DFR_STOPPED_LONG  door Stopped part way for at least the limit     -> PositionFailure
 *   DFR_NOT_FINISHED  still reported moving after twice its travel time -> PositionFailure
 *   DFR_NO_MOTION     a move command was sent and the door did not move -> MotorJammed
 *   DFR_OBSTRUCTED    safety sensors report an obstruction              -> ObstacleDetected
 *   DFR_NO_REPLY      opener does not answer (failed sync or given up)  -> FailedCommunication
 * NOT_FINISHED and NO_MOTION stay set until the door state changes. The others follow their condition.
 * A limit of 0 turns that timer off. All time math is millis() wrap safe.
 */

/* Window Covering SafetyStatus bits (Matter specification, WindowCovering::SafetyStatus). */
#define DF_BIT_COMM      0x0004u /* FailedCommunication */
#define DF_BIT_POSITION  0x0008u /* PositionFailure */
#define DF_BIT_OBSTACLE  0x0020u /* ObstacleDetected */
#define DF_BIT_JAMMED    0x0100u /* MotorJammed */
#define DF_BITS_ALL      (DF_BIT_COMM | DF_BIT_POSITION | DF_BIT_OBSTACLE | DF_BIT_JAMMED)

enum DoorFaultReason : uint8_t {
    DFR_OPEN_LONG = 0x01,
    DFR_STOPPED_LONG = 0x02,
    DFR_NOT_FINISHED = 0x04,
    DFR_NO_MOTION = 0x08,
    DFR_OBSTRUCTED = 0x10,
    DFR_NO_REPLY = 0x20,
};

class DoorFault {
public:
    /* Door driver (re)started: everything cleared, the state timer starts now. The next tick() reports
     * the change if anything was set before. */
    void reset(uint32_t now) {
        m_state = TS_UNKNOWN;
        m_sinceMs = now;
        m_reasons = 0;
    }

    /* Door state changed (TS_* from travellock). Restarts the state timer and clears latched reasons. */
    void onState(uint32_t now, uint8_t state) {
        if (state == m_state) {
            return;
        }
        m_state = state;
        m_sinceMs = now;
        m_reasons = (uint8_t)(m_reasons & ~(DFR_NOT_FINISHED | DFR_NO_MOTION | DFR_OPEN_LONG | DFR_STOPPED_LONG));
    }

    /* Travel lock released because the door did not move after a command. */
    void onNoMotion() { m_reasons = (uint8_t)(m_reasons | DFR_NO_MOTION); }

    /* Travel lock released because the door was still reported moving after twice its travel time. */
    void onNotFinished() { m_reasons = (uint8_t)(m_reasons | DFR_NOT_FINISHED); }

    /* Re-evaluates the timed and live reasons. Limits in ms (0 = that timer off).
     * Returns true when the reasons differ from those at the previous tick() (so changes made by
     * reset(), onState(), onNoMotion() and onNotFinished() are reported here too). */
    bool tick(uint32_t now, uint32_t openLimitMs, uint32_t stoppedLimitMs, bool obstructed, bool noReply) {
        uint8_t r = (uint8_t)(m_reasons & (DFR_NOT_FINISHED | DFR_NO_MOTION));
        uint32_t inState = now - m_sinceMs;
        if (m_state == TS_OPEN && openLimitMs > 0 && inState >= openLimitMs) {
            r |= DFR_OPEN_LONG;
        }
        if (m_state == TS_STOPPED && stoppedLimitMs > 0 && inState >= stoppedLimitMs) {
            r |= DFR_STOPPED_LONG;
        }
        if (obstructed) {
            r |= DFR_OBSTRUCTED;
        }
        if (noReply) {
            r |= DFR_NO_REPLY;
        }
        m_reasons = r;
        bool changed = r != m_ticked;
        m_ticked = r;
        return changed;
    }

    uint8_t reasons() const { return m_reasons; }
    uint8_t state() const { return m_state; }
    uint32_t inStateMs(uint32_t now) const { return now - m_sinceMs; }

    static uint16_t bitsFor(uint8_t reasons) {
        uint16_t b = 0;
        if (reasons & (DFR_OPEN_LONG | DFR_STOPPED_LONG | DFR_NOT_FINISHED)) {
            b |= DF_BIT_POSITION;
        }
        if (reasons & DFR_NO_MOTION) {
            b |= DF_BIT_JAMMED;
        }
        if (reasons & DFR_OBSTRUCTED) {
            b |= DF_BIT_OBSTACLE;
        }
        if (reasons & DFR_NO_REPLY) {
            b |= DF_BIT_COMM;
        }
        return b;
    }

    uint16_t bits() const { return bitsFor(m_reasons); }

private:
    uint8_t m_state = TS_UNKNOWN;
    uint32_t m_sinceMs = 0;
    uint8_t m_reasons = 0;
    uint8_t m_ticked = 0; /* reasons as of the last tick() */
};

/* ================================================================================================
 * Declarations: closuremap
 * ================================================================================================ */
/*
 * closuremap - door state to Matter 1.5 Closure Control (cluster 0x0104) values, and Closure
 * Control commands to door commands. Pure logic, no Arduino calls, host tested.
 *
 * The constants below are the Matter 1.5 ClosureControl enum values (data_model/1.5/clusters/
 * ClosureControl.xml); matter_closure checks them against the SDK enums at compile time.
 *
 * Mapping (one door, Positioning feature only):
 *   Opening / Closing                     -> MainState Moving, target FullyOpen / FullyClosed
 *   close warning running                 -> WaitingForMotion, target FullyClosed
 *   travel lock at rest (command accepted,
 *   door not moving yet)                  -> WaitingForMotion, target = the requested one, else
 *                                            the other end (Closed -> open, Open -> close)
 *   at rest, errors reported              -> Error
 *   at rest                               -> Stopped, target null
 *   Closed / Open / Stopped / Opening / Closing -> position FullyClosed / FullyOpened / PartiallyOpened
 *   unknown door state                    -> position null, SecureState null
 *   SecureState = position FullyClosed (no latch on these openers).
 * Errors (only while matter.faults is on; left open / stopped part way are alert sensor events,
 * not closure errors):
 *   obstruction (photo eye)               -> BlockedBySensor
 *   did not move / did not finish         -> PhysicallyBlocked
 *   opener does not answer                -> MaintenanceRequired
 * Commands: MoveTo FullyClosed -> close, FullyOpen -> open, Signature -> open (this device's
 * signature position is fully open). Pedestrian / Ventilation are not supported (features off).
 */

/* ClosureControl MainStateEnum */
#define CM_MAIN_STOPPED   0
#define CM_MAIN_MOVING    1
#define CM_MAIN_WAITING   2
#define CM_MAIN_ERROR     3
/* ClosureControl CurrentPositionEnum (CM_POS_NULL = attribute field null) */
#define CM_POS_NULL       (-1)
#define CM_POS_CLOSED     0
#define CM_POS_OPENED     1
#define CM_POS_PARTIAL    2
/* ClosureControl TargetPositionEnum (CM_TGT_NULL = OverallTargetState null) */
#define CM_TGT_NULL       (-1)
#define CM_TGT_CLOSE      0
#define CM_TGT_OPEN       1
#define CM_TGT_PEDESTRIAN 2
#define CM_TGT_VENTILATION 3
#define CM_TGT_SIGNATURE  4
/* ClosureControl ClosureErrorEnum; error masks use bit (1 << value) */
#define CM_ERR_PHYSICALLY_BLOCKED    0
#define CM_ERR_BLOCKED_BY_SENSOR     1
#define CM_ERR_TEMPERATURE_LIMITED   2
#define CM_ERR_MAINTENANCE_REQUIRED  3
#define CM_ERR_INTERNAL_INTERFERENCE 4
#define CM_ERR_COUNT                 5
#define CM_ERR_BIT(e) ((uint8_t)(1u << (e)))
#define CM_ERR_MASK_ALL ((uint8_t)((1u << CM_ERR_COUNT) - 1u))
/* SecureState (CM_SECURE_NULL = null) */
#define CM_SECURE_NULL    (-1)

/* Door command chosen for a MoveTo target. */
enum CmCommand : uint8_t { CM_CMD_NONE = 0, CM_CMD_OPEN, CM_CMD_CLOSE };

struct CmInput {
    uint8_t state;    /* TravelState TS_* (travellock) */
    bool warning;     /* close warning running */
    bool travelLock;  /* command accepted, door travelling or about to */
    uint8_t errors;   /* CM_ERR_BIT mask to report */
};

struct CmOutput {
    uint8_t main;     /* CM_MAIN_* */
    int8_t position;  /* CM_POS_* */
    int8_t secure;    /* CM_SECURE_NULL, 0, 1 */
    int8_t target;    /* CM_TGT_* */
    bool completed;   /* a movement just ended: send the MovementCompleted event */
};

/* Errors for door fault reasons (DoorFaultReason flags, doorfault). */
static inline uint8_t cmErrorsFromReasons(uint8_t reasons) {
    uint8_t e = 0;
    if (reasons & DFR_OBSTRUCTED) {
        e |= CM_ERR_BIT(CM_ERR_BLOCKED_BY_SENSOR);
    }
    if (reasons & (DFR_NO_MOTION | DFR_NOT_FINISHED)) {
        e |= CM_ERR_BIT(CM_ERR_PHYSICALLY_BLOCKED);
    }
    if (reasons & DFR_NO_REPLY) {
        e |= CM_ERR_BIT(CM_ERR_MAINTENANCE_REQUIRED);
    }
    return e;
}

/* Errors for test fault bits (Window Covering SafetyStatus bits used by `matter fault`, doorfault). */
static inline uint8_t cmErrorsFromBits(uint16_t bits) {
    uint8_t e = 0;
    if (bits & DF_BIT_OBSTACLE) {
        e |= CM_ERR_BIT(CM_ERR_BLOCKED_BY_SENSOR);
    }
    if (bits & (DF_BIT_JAMMED | DF_BIT_POSITION)) {
        e |= CM_ERR_BIT(CM_ERR_PHYSICALLY_BLOCKED);
    }
    if (bits & DF_BIT_COMM) {
        e |= CM_ERR_BIT(CM_ERR_MAINTENANCE_REQUIRED);
    }
    return e;
}

/* Door command for a MoveTo target position. */
static inline CmCommand cmCommandFor(int target) {
    switch (target) {
    case CM_TGT_CLOSE: return CM_CMD_CLOSE;
    case CM_TGT_OPEN: return CM_CMD_OPEN;
    case CM_TGT_SIGNATURE: return CM_CMD_OPEN;
    default: return CM_CMD_NONE;
    }
}

/* One instance per door. update() is called with each new door snapshot; request() when a MoveTo
 * was accepted by the door module. */
class ClosureMap {
public:
    ClosureMap() : m_requested(CM_TGT_NULL), m_lastMain(CM_MAIN_STOPPED) {}

    /* MoveTo accepted: the cluster itself has set WaitingForMotion and the target. */
    void request(int8_t target) {
        m_requested = target;
        m_lastMain = CM_MAIN_WAITING;
    }
    int8_t requested() const { return m_requested; }

    CmOutput update(const CmInput &in) {
        CmOutput o;
        o.completed = false;
        switch (in.state) {
        case TS_CLOSED: o.position = CM_POS_CLOSED; break;
        case TS_OPEN: o.position = CM_POS_OPENED; break;
        case TS_STOPPED:
        case TS_OPENING:
        case TS_CLOSING: o.position = CM_POS_PARTIAL; break;
        default: o.position = CM_POS_NULL; break;
        }
        o.secure = o.position == CM_POS_NULL ? (int8_t)CM_SECURE_NULL : (int8_t)(o.position == CM_POS_CLOSED ? 1 : 0);

        if (in.state == TS_OPENING) {
            o.main = CM_MAIN_MOVING;
            o.target = CM_TGT_OPEN;
            m_requested = CM_TGT_OPEN;
        } else if (in.state == TS_CLOSING) {
            o.main = CM_MAIN_MOVING;
            o.target = CM_TGT_CLOSE;
            m_requested = CM_TGT_CLOSE;
        } else if (in.warning) {
            o.main = CM_MAIN_WAITING;
            o.target = CM_TGT_CLOSE;
            m_requested = CM_TGT_CLOSE;
        } else if (in.travelLock) {
            o.main = CM_MAIN_WAITING;
            if (m_requested != CM_TGT_NULL) {
                o.target = m_requested;
            } else if (in.state == TS_CLOSED) {
                o.target = CM_TGT_OPEN;
            } else if (in.state == TS_OPEN) {
                o.target = CM_TGT_CLOSE;
            } else {
                o.target = CM_TGT_NULL;
            }
        } else {
            o.main = (in.errors & CM_ERR_MASK_ALL) ? CM_MAIN_ERROR : CM_MAIN_STOPPED;
            o.target = CM_TGT_NULL;
            m_requested = CM_TGT_NULL;
        }
        o.completed = (m_lastMain == CM_MAIN_MOVING || m_lastMain == CM_MAIN_WAITING) &&
                      (o.main == CM_MAIN_STOPPED || o.main == CM_MAIN_ERROR);
        m_lastMain = o.main;
        return o;
    }

private:
    int8_t m_requested;
    uint8_t m_lastMain;
};

/* ================================================================================================
 * Declarations: ntpsel
 * ================================================================================================ */
/*
 * ntpsel - NTP server choice (primary / backup failover), pure logic, no hardware access, host testable.
 *
 * The SNTP client is given one server per attempt. This class decides which server to ask and when:
 *  - every scheduled sync asks the primary first, and the backup straight away if the primary misses;
 *  - while the backup is the active server, the primary alone is asked again every recheckMs and
 *    becomes active again as soon as it answers;
 *  - when no server answers, a new round (primary, then backup) starts retryMs later, until one answers;
 *  - nothing is asked while the network is down, and that is not counted as a server failure.
 * All times are millis() values; comparisons are wrap-safe.
 */

enum NtpServerIdx : int8_t { NTP_IDX_NONE = -1, NTP_IDX_PRIMARY = 0, NTP_IDX_BACKUP = 1 };

enum NtpSelEvent : uint8_t {
    NTP_EV_NONE = 0,
    NTP_EV_TO_BACKUP,      /* the primary missed, the backup answered: backup is now active */
    NTP_EV_BACK_PRIMARY,   /* the primary answered again after the backup was active */
    NTP_EV_ALL_FAILED,     /* a full round got no answer (reported once until a server answers) */
    NTP_EV_RECOVERED,      /* a server answered after NTP_EV_ALL_FAILED */
};

struct NtpSelOut {
    bool stop;             /* stop the SNTP client (end of an attempt) */
    int8_t start;          /* NtpServerIdx to start an attempt with, NTP_IDX_NONE for none */
    NtpSelEvent event;
};

class NtpSel {
public:
    /* hasBackup: a backup server is set. intervalMs: normal sync interval. waitMs: how long one
     * attempt may take. retryMs: pause after a round with no answer. recheckMs: primary retry
     * period while the backup is active. Takes effect for the next scheduling decision. */
    void configure(bool hasBackup, uint32_t intervalMs, uint32_t waitMs, uint32_t retryMs, uint32_t recheckMs) {
        hasBackup_ = hasBackup;
        intervalMs_ = intervalMs;
        waitMs_ = waitMs;
        retryMs_ = retryMs;
        recheckMs_ = recheckMs;
        if (!hasBackup_ && active_ == NTP_IDX_BACKUP) {
            active_ = NTP_IDX_NONE;
        }
    }

    /* Starts a full round (primary first) at the next tick: boot, settings change, "ntp sync".
     * A running attempt is stopped first by that tick. */
    void requestNow() { pendingNow_ = true; }

    /* Call often. gotReply: a time reply arrived since the current attempt started. */
    NtpSelOut tick(uint32_t now, bool netUp, bool gotReply) {
        NtpSelOut out = {false, NTP_IDX_NONE, NTP_EV_NONE};
        if (pendingNow_) {
            pendingNow_ = false;
            if (trying_ != NTP_IDX_NONE) {
                out.stop = true;
                trying_ = NTP_IDX_NONE;
            }
            probeOnly_ = false;
            due_ = now;
            fullDue_ = now;
            haveDue_ = true;
            return out;
        }
        if (trying_ != NTP_IDX_NONE) {
            if (gotReply) {
                out.stop = true;
                out.event = answered(now, trying_);
                trying_ = NTP_IDX_NONE;
                return out;
            }
            if (!netUp) {
                /* Network went away mid-attempt: abandon it without blaming the server; the same
                 * round starts again once the network is back. */
                out.stop = true;
                trying_ = NTP_IDX_NONE;
                due_ = now;
                haveDue_ = true;
                return out;
            }
            if ((int32_t)(now - attemptEnd_) >= 0) {
                out.stop = true;
                int8_t missed = trying_;
                trying_ = NTP_IDX_NONE;
                if (missed == NTP_IDX_PRIMARY && !probeOnly_ && hasBackup_) {
                    startAttempt(now, NTP_IDX_BACKUP, out);
                    return out;
                }
                if (probeOnly_) {
                    /* Backup still active: ask the primary again later, or run the full round if due. */
                    schedule(now);
                    return out;
                }
                /* Full round with no answer. */
                if (!failing_) {
                    failing_ = true;
                    out.event = NTP_EV_ALL_FAILED;
                }
                active_ = NTP_IDX_NONE;
                due_ = now + retryMs_;
                fullDue_ = due_;
                haveDue_ = true;
            }
            return out;
        }
        if (!haveDue_ || !netUp || (int32_t)(now - due_) < 0) {
            return out;
        }
        /* A round is due. A primary-only probe unless the full sync is due as well. */
        probeOnly_ = active_ == NTP_IDX_BACKUP && (int32_t)(now - fullDue_) < 0;
        startAttempt(now, NTP_IDX_PRIMARY, out);
        return out;
    }

    int8_t active() const { return active_; }      /* server that gave the last answer, or NONE */
    int8_t trying() const { return trying_; }      /* server being asked now, or NONE */
    bool failing() const { return failing_; }      /* last full round got no answer */
    bool synced() const { return everSynced_; }
    uint32_t lastOkMs() const { return lastOkMs_; }
    bool nextKnown() const { return haveDue_ && trying_ == NTP_IDX_NONE; }
    uint32_t nextMs() const { return due_; }

private:
    void startAttempt(uint32_t now, int8_t idx, NtpSelOut &out) {
        trying_ = idx;
        attemptEnd_ = now + waitMs_;
        haveDue_ = false;
        out.start = idx;
    }

    NtpSelEvent answered(uint32_t now, int8_t idx) {
        NtpSelEvent ev = NTP_EV_NONE;
        int8_t before = active_;
        if (failing_) {
            ev = NTP_EV_RECOVERED;
        } else if (idx == NTP_IDX_BACKUP && before != NTP_IDX_BACKUP) {
            ev = NTP_EV_TO_BACKUP;
        } else if (idx == NTP_IDX_PRIMARY && before == NTP_IDX_BACKUP) {
            ev = NTP_EV_BACK_PRIMARY;
        }
        failing_ = false;
        active_ = idx;
        everSynced_ = true;
        lastOkMs_ = now;
        probeOnly_ = false;
        fullDue_ = now + intervalMs_;
        schedule(now);
        return ev;
    }

    /* Next round: the full sync at fullDue_, or earlier primary probes while the backup is active. */
    void schedule(uint32_t now) {
        due_ = fullDue_;
        if (active_ == NTP_IDX_BACKUP) {
            uint32_t probe = now + recheckMs_;
            if ((int32_t)(probe - due_) < 0) {
                due_ = probe;
            }
        }
        haveDue_ = true;
    }

    bool hasBackup_ = false;
    uint32_t intervalMs_ = 3600000UL;
    uint32_t waitMs_ = 30000UL;
    uint32_t retryMs_ = 60000UL;
    uint32_t recheckMs_ = 300000UL;

    bool pendingNow_ = false;
    bool probeOnly_ = false;
    bool haveDue_ = false;
    bool failing_ = false;
    bool everSynced_ = false;
    int8_t trying_ = NTP_IDX_NONE;
    int8_t active_ = NTP_IDX_NONE;
    uint32_t due_ = 0;
    uint32_t fullDue_ = 0;
    uint32_t attemptEnd_ = 0;
    uint32_t lastOkMs_ = 0;
};

/* ================================================================================================
 * Declarations: recoverylogic
 * ================================================================================================ */
/*
 * recoverylogic - boot-loop detection for safe mode. Pure logic, no Arduino calls, host tested.
 *
 * Every boot is classified by its reset cause:
 *   RR_CRASH    panic, interrupt / task / other watchdog          -> counted
 *   RR_SW_AUTO  restart the firmware did on its own (network or web
 *               watchdog, OTA rollback, any unmarked restart)      -> counted
 *   RR_POWER    power on, brownout                                 -> count cleared: power outages
 *                                                                     never lead to safe mode, and
 *                                                                     unplugging the power is the way
 *                                                                     out of safe mode
 *   RR_SW_USER  restart asked for by a person (reboot, settings,
 *               Wi-Fi change, firmware update, factory reset)      -> not counted
 *   RR_OTHER    reset pin, deep sleep wake, unknown                -> not counted
 * The count is kept in NVS and cleared once a normal boot has run for the stable time. When it
 * reaches the threshold the controller starts in safe mode (Wi-Fi, web page, firmware update, CLI,
 * settings; no doors, no Matter, no MQTT) and stays there until the power is cycled, a person
 * leaves it from the web page or CLI, or new firmware is installed.
 */

enum RecReset : uint8_t { RR_POWER = 0, RR_CRASH, RR_SW_AUTO, RR_SW_USER, RR_OTHER };

#define REC_COUNT_MAX 250 /* saturates, never wraps back below the threshold */

struct RecBoot {
    uint8_t count; /* value to store for this boot */
    bool counted;  /* this boot added one */
    bool safe;     /* start in safe mode */
};

static inline bool recCounts(RecReset r) { return r == RR_CRASH || r == RR_SW_AUTO; }

static inline RecBoot recOnBoot(uint8_t stored, RecReset r, uint8_t threshold) {
    RecBoot b;
    b.counted = recCounts(r);
    uint8_t c = stored > REC_COUNT_MAX ? REC_COUNT_MAX : stored;
    if (r == RR_POWER) {
        c = 0;
    }
    if (b.counted && c < REC_COUNT_MAX) {
        c++;
    }
    b.count = c;
    b.safe = threshold > 0 && c >= threshold;
    return b;
}

/* Normal boot that ran long enough: the count goes back to 0. Safe mode never clears itself. */
static inline bool recShouldClear(uint8_t count, bool safe, uint32_t uptimeMs, uint32_t stableMs) {
    return !safe && count > 0 && uptimeMs >= stableMs;
}

/* ================================================================================================
 * Declarations: wiremap
 * ================================================================================================ */
/*
 * wiremap - pure decision logic of the door wiring check (no hardware access, host testable).
 */

/* Picks the pin that carried the line while one TX pin sent status requests.
 * base[i]  : edges on candidate i with nothing sent (opener chatter)
 * burst[i] : edges on candidate i while sending
 * Returns the candidate index, or -1 when no pin reached minEdges or the best pin did not beat the
 * next one by `ratio` (then `ambiguous` is set). `edges` gets the net edge count of the best pin. */
static inline int wirePickPartner(const uint32_t *base, const uint32_t *burst, uint8_t n, uint32_t minEdges,
                                  uint32_t ratio, bool &ambiguous, uint32_t &edges) {
    int best = -1, second = -1;
    uint32_t netBest = 0, netSecond = 0;
    ambiguous = false;
    edges = 0;
    for (uint8_t i = 0; i < n; i++) {
        uint32_t net = burst[i] > base[i] ? burst[i] - base[i] : 0;
        if (best < 0 || net > netBest) {
            second = best;
            netSecond = netBest;
            best = i;
            netBest = net;
        } else if (second < 0 || net > netSecond) {
            second = i;
            netSecond = net;
        }
    }
    if (best < 0 || netBest < minEdges) {
        return -1;
    }
    edges = netBest;
    if (second >= 0 && netBest < ratio * netSecond) {
        ambiguous = true;
        return -1;
    }
    return best;
}

/* Assigns working channels (TX pin index t with a confirmed receive pin chRx[t]) to doors.
 * doorTx[d]  : index of the TX pin door d uses now (or -1)
 * chOk[t]    : channel t answered with valid packets
 * outCh[d]   : channel for door d, or -1 when none (door keeps its wiring)
 * A door keeps its TX pin when that channel works; otherwise it takes a working channel no other
 * door uses. Two doors ending on the same receive pin cannot both be right: both get -1 and
 * `conflict` is set. */
static inline void wireAssign(uint8_t doorCount, const int8_t *doorTx, const bool *chOk, const int16_t *chRx,
                              uint8_t chCount, int8_t *outCh, bool &conflict) {
    bool used[8] = {false};
    conflict = false;
    for (uint8_t d = 0; d < doorCount; d++) {
        outCh[d] = -1;
    }
    for (uint8_t d = 0; d < doorCount; d++) {
        int8_t t = doorTx[d];
        if (t >= 0 && t < chCount && chOk[t] && !used[t]) {
            used[t] = true;
            outCh[d] = t;
        }
    }
    for (uint8_t d = 0; d < doorCount; d++) {
        for (uint8_t t = 0; t < chCount && outCh[d] < 0; t++) {
            if (chOk[t] && !used[t]) {
                used[t] = true;
                outCh[d] = (int8_t)t;
            }
        }
    }
    for (uint8_t a = 0; a < doorCount; a++) {
        for (uint8_t b = a + 1; b < doorCount; b++) {
            if (outCh[a] >= 0 && outCh[b] >= 0 && chRx[outCh[a]] == chRx[outCh[b]]) {
                outCh[a] = outCh[b] = -1;
                conflict = true;
            }
        }
    }
}

/* ================================================================================================
 * Door library types (gdolib)
 * ================================================================================================ */
typedef enum {
    GDO_DOOR_STATE_UNKNOWN = 0,
    GDO_DOOR_STATE_OPEN,
    GDO_DOOR_STATE_CLOSED,
    GDO_DOOR_STATE_STOPPED,
    GDO_DOOR_STATE_OPENING,
    GDO_DOOR_STATE_CLOSING,
    GDO_DOOR_STATE_MAX,
} gdo_door_state_t;

typedef enum {
    GDO_LIGHT_STATE_OFF = 0,
    GDO_LIGHT_STATE_ON,
    GDO_LIGHT_STATE_MAX,
} gdo_light_state_t;

typedef enum {
    GDO_LOCK_STATE_UNLOCKED = 0,
    GDO_LOCK_STATE_LOCKED,
    GDO_LOCK_STATE_MAX,
} gdo_lock_state_t;

typedef enum {
    GDO_MOTION_STATE_CLEAR = 0,
    GDO_MOTION_STATE_DETECTED,
    GDO_MOTION_STATE_MAX,
} gdo_motion_state_t;

typedef enum {
    GDO_OBSTRUCTION_STATE_OBSTRUCTED = 0,
    GDO_OBSTRUCTION_STATE_CLEAR,
    GDO_OBSTRUCTION_STATE_MAX,
} gdo_obstruction_state_t;

typedef enum {
    GDO_MOTOR_STATE_OFF = 0,
    GDO_MOTOR_STATE_ON,
    GDO_MOTOR_STATE_MAX,
} gdo_motor_state_t;

typedef enum {
    GDO_BUTTON_STATE_PRESSED = 0,
    GDO_BUTTON_STATE_RELEASED,
    GDO_BUTTON_STATE_MAX,
} gdo_button_state_t;

typedef enum {
    GDO_BATT_STATE_UNKNOWN = 0,
    GDO_BATT_STATE_CHARGING = 0x6,
    GDO_BATT_STATE_FULL = 0x8,
    GDO_BATT_STATE_MAX = 0xff,
} gdo_battery_state_t;

typedef enum {
    GDO_LEARN_STATE_INACTIVE = 0,
    GDO_LEARN_STATE_ACTIVE,
    GDO_LEARN_STATE_MAX,
} gdo_learn_state_t;

typedef enum {
    GDO_PAIRED_DEVICE_TYPE_ALL = 0,
    GDO_PAIRED_DEVICE_TYPE_REMOTE,
    GDO_PAIRED_DEVICE_TYPE_KEYPAD,
    GDO_PAIRED_DEVICE_TYPE_WALL_CONTROL,
    GDO_PAIRED_DEVICE_TYPE_ACCESSORY,
    GDO_PAIRED_DEVICE_TYPE_MAX,
} gdo_paired_device_type_t;

typedef enum {
    GDO_PROTOCOL_UNKNOWN = 0,
    GDO_PROTOCOL_SEC_PLUS_V1,
    GDO_PROTOCOL_SEC_PLUS_V2,
    GDO_PROTOCOL_SEC_PLUS_V1_WITH_SMART_PANEL,
    GDO_PROTOCOL_MAX,
} gdo_protocol_type_t;

typedef enum {
    GDO_CB_EVENT_SYNCED = 0,
    GDO_CB_EVENT_OBSTRUCTION,
    GDO_CB_EVENT_DOOR_POSITION,
    GDO_CB_EVENT_LIGHT,
    GDO_CB_EVENT_LOCK,
    GDO_CB_EVENT_MOTOR,
    GDO_CB_EVENT_BUTTON,
    GDO_CB_EVENT_BATTERY,
    GDO_CB_EVENT_LEARN,
    GDO_CB_EVENT_OPENINGS,
    GDO_CB_EVENT_MOTION,
    GDO_CB_EVENT_TTC,
    GDO_CB_EVENT_PAIRED_DEVICES,
    GDO_CB_EVENT_OPEN_DURATION_MEASUREMENT,
    GDO_CB_EVENT_CLOSE_DURATION_MEASUREMENT,
    GDO_CB_EVENT_MAX,
} gdo_cb_event_t;

typedef struct {
    uint8_t total_remotes;
    uint8_t total_keypads;
    uint8_t total_wall_controls;
    uint8_t total_accessories;
    uint8_t total_all;
} gdo_paired_device_t;

typedef struct {
    gdo_protocol_type_t protocol; // Protocol type
    gdo_door_state_t door; // Door state
    gdo_light_state_t light; // Light state
    gdo_lock_state_t lock; // Lock state
    gdo_motion_state_t motion; // Motion state
    gdo_obstruction_state_t obstruction; // Obstruction state
    gdo_motor_state_t motor; // Motor state
    gdo_button_state_t button; // Button state
    gdo_battery_state_t battery; // Battery state
    gdo_learn_state_t learn; // Learn state
    gdo_paired_device_t paired_devices; // Paired devices
    bool synced; // Synced state
    uint16_t openings; // Number of openings
    uint16_t ttc_seconds; // Time to close in seconds
    uint16_t open_ms; // Time door takes to open from fully closed in milliseconds
    uint16_t close_ms; // Time door takes to close from fully open in milliseconds
    int32_t door_position; // Door position in percentage (0-10000) [OPEN-CLOSED]
    int32_t door_target; // Door target position in percentage (0-10000) [OPEN-CLOSED]
    uint32_t client_id; // Client ID
    uint32_t rolling_code; // Rolling code
    bool toggle_only; // Used when the door opener only supports the toggle command.
    gdo_door_state_t last_move_direction; // Last move direction
    int16_t obst_raw; // Last Security+ 1.0 obstruction (0x39) reply byte, -1 = none received
} gdo_status_t;

typedef struct {
    uart_port_t uart_num; // UART port number
    bool obst_from_status; // Use obstruction status from status message
    bool invert_uart; // Invert UART signal
    bool rx_not_inverted; // With invert_uart: invert TX only (local addition for wiring auto-detection)
    gpio_num_t uart_tx_pin; // UART TX pin
    gpio_num_t uart_rx_pin; // UART RX pin
    gpio_num_t obst_in_pin; // Obstruction input pin
} gdo_config_t;

#define GDO_PAIRED_DEVICE_COUNT_UNKNOWN 0xff

/**
 * @brief Callback function for GDO events.
 * @param status The current status of the GDO.
 * @param event The event that occurred.
 * @param user_arg optional user argument to be passed to the callback.
*/
typedef void (*gdo_event_callback_t)(const gdo_status_t *status, gdo_cb_event_t event, void *user_arg);

/* Log macros of the door library: the ESP-IDF originals. Arduino.h replaces ESP_LOGE and the others
 * with its own, which are compiled out at the default Core Debug Level. */
#define GDO_LOGE(tag, format, ...) ESP_LOG_LEVEL_LOCAL(ESP_LOG_ERROR, tag, format, ##__VA_ARGS__)
#define GDO_LOGW(tag, format, ...) ESP_LOG_LEVEL_LOCAL(ESP_LOG_WARN, tag, format, ##__VA_ARGS__)
#define GDO_LOGI(tag, format, ...) ESP_LOG_LEVEL_LOCAL(ESP_LOG_INFO, tag, format, ##__VA_ARGS__)
#define GDO_LOGD(tag, format, ...) ESP_LOG_LEVEL_LOCAL(ESP_LOG_DEBUG, tag, format, ##__VA_ARGS__)
#define GDO_LOGV(tag, format, ...) ESP_LOG_LEVEL_LOCAL(ESP_LOG_VERBOSE, tag, format, ##__VA_ARGS__)

/* ================================================================================================
 * Door library function table, one per door
 * ================================================================================================ */
typedef struct {
    esp_err_t (*init)(const gdo_config_t *config);
    esp_err_t (*deinit)(void);
    esp_err_t (*start)(gdo_event_callback_t event_callback, void *user_arg);
    esp_err_t (*get_status)(gdo_status_t *status);
    esp_err_t (*sync)(void);
    esp_err_t (*door_open)(void);
    esp_err_t (*door_close)(void);
    esp_err_t (*door_stop)(void);
    esp_err_t (*door_toggle)(void);
    esp_err_t (*door_move_to_target)(uint32_t target);
    esp_err_t (*light_on)(void);
    esp_err_t (*light_off)(void);
    esp_err_t (*light_toggle)(void);
    esp_err_t (*lock)(void);
    esp_err_t (*unlock)(void);
    esp_err_t (*lock_toggle)(void);
    esp_err_t (*activate_learn)(void);
    esp_err_t (*deactivate_learn)(void);
    esp_err_t (*clear_paired_devices)(gdo_paired_device_type_t type);
    esp_err_t (*set_rolling_code)(uint32_t rolling_code);
    esp_err_t (*set_client_id)(uint32_t client_id);
    esp_err_t (*set_protocol)(gdo_protocol_type_t protocol);
    esp_err_t (*set_open_duration)(uint16_t ms);
    esp_err_t (*set_close_duration)(uint16_t ms);
    esp_err_t (*set_min_command_interval)(uint32_t ms);
    void (*set_toggle_only)(bool toggle_only);
    const char *(*door_state_to_string)(gdo_door_state_t state);
    const char *(*light_state_to_string)(gdo_light_state_t state);
    const char *(*lock_state_to_string)(gdo_lock_state_t state);
    const char *(*motion_state_to_string)(gdo_motion_state_t state);
    const char *(*obstruction_state_to_string)(gdo_obstruction_state_t state);
    const char *(*motor_state_to_string)(gdo_motor_state_t state);
    const char *(*button_state_to_string)(gdo_button_state_t state);
    const char *(*learn_state_to_string)(gdo_learn_state_t state);
    const char *(*protocol_type_to_string)(gdo_protocol_type_t protocol);
} gdo_api_t;

extern const gdo_api_t gdo_api_door1;
extern const gdo_api_t gdo_api_door2;

/* ================================================================================================
 * Declarations: settings
 * ================================================================================================ */
/*
 * settings - persistent, validated runtime settings (NVS backed).
 * Every setting is reachable by name from the CLI and the web page.
 */

enum SettingId : uint8_t {
    S_DEVICE_NAME = 0,
    S_HOSTNAME,
    S_DOORS,
    S_WIFI_SSID,
    S_WIFI_PASS,
    S_WIFI_PORTAL_AFTER,
    S_WIFI_AP_PASS,
    S_WEB_PASS,
    S_NTP_PRIMARY,
    S_NTP_BACKUP,
    S_NTP_INTERVAL,
    S_TZ,
    S_LOG_LEVEL,
    S_LOG_LINES,
    S_MATTER_TYPE,
    S_MATTER_VENDOR,
    S_WARN_ENABLE,
    S_WARN_SECONDS,
    S_D1_NAME,
    S_D1_PROTOCOL,
    S_D1_OPEN_MS,
    S_D1_CLOSE_MS,
    S_D1_LEARN,
    S_D1_CMD_MS,
    S_D1_TOGGLE_ONLY,
    S_D1_OBST_STATUS,
    S_D2_NAME,
    S_D2_PROTOCOL,
    S_D2_OPEN_MS,
    S_D2_CLOSE_MS,
    S_D2_LEARN,
    S_D2_CMD_MS,
    S_D2_TOGGLE_ONLY,
    S_D2_OBST_STATUS,
    S_WIFI_ROAM,
    S_WIFI_BSSID,
    S_WIFI_WATCHDOG,
    S_WIFI_CHECK_IP,
    S_MQTT_ENABLE,
    S_MQTT_HOST,
    S_MQTT_PORT,
    S_MQTT_USER,
    S_MQTT_PASS,
    S_MQTT_TOPIC,
    S_MQTT_DISCOVERY,
    S_MQTT_DISC_PREFIX,
    S_MQTT_CONTROL,
    S_DOORS_AUTOWIRE,
    S_MATTER_FAULTS,
    S_ALERT_OPEN_MIN,
    S_ALERT_PARTIAL_MIN,
    S_MATTER_ALERT_SENSORS,
    S_COUNT
};

/* Per-door setting offsets from S_D1_NAME / S_D2_NAME. */
enum DoorSettingOffset : uint8_t {
    DS_NAME = 0, DS_PROTOCOL, DS_OPEN_MS, DS_CLOSE_MS, DS_LEARN, DS_CMD_MS, DS_TOGGLE_ONLY, DS_OBST_STATUS, DS_COUNT
};

enum SettingType : uint8_t { ST_BOOL, ST_INT, ST_STR, ST_SECRET, ST_ENUM };

#define SF_REBOOT 0x01  /* takes effect after reboot */

#define SETTING_STR_MAX 64

/* Enum values */
enum LogLevelValue : int32_t { LOGLVL_ERROR = 0, LOGLVL_WARN, LOGLVL_INFO, LOGLVL_DEBUG };
enum MatterTypeValue : int32_t { MATTER_TYPE_COVERING = 0, MATTER_TYPE_SWITCH, MATTER_TYPE_CLOSURE };
enum DoorProtocolValue : int32_t { DPROTO_V2 = 0, DPROTO_V1, DPROTO_V1_PANEL, DPROTO_AUTO };

struct SettingInfo {
    const char *name;
    SettingType type;
    int32_t min;
    int32_t max;
    uint8_t flags;
    const char *help;
    const char *const *options;
    uint8_t optionCount;
};

typedef void (*SettingChangedFn)(SettingId id);

bool settingsBegin();
void settingsSetChangeHook(SettingChangedFn fn);

int32_t settingsGetInt(SettingId id);
bool settingsGetBool(SettingId id);
void settingsGetStr(SettingId id, char *out, size_t outSize);
String settingsGetString(SettingId id);

/* Internal setters (validated, persisted, hook fired). Return false and fill err on failure. */
bool settingsSetInt(SettingId id, int32_t value, String &err);
bool settingsSetStr(SettingId id, const char *value, String &err);
bool settingsValidateStr(SettingId id, const char *value, String &err);

/* Name based access for CLI / web. */
int settingsFind(const char *name);
bool settingsSetByName(const char *name, const char *value, String &err, bool &rebootNeeded);
bool settingsResetByName(const char *name, String &err, bool &rebootNeeded);
String settingsValueText(SettingId id, bool revealSecrets);
const SettingInfo &settingsInfo(SettingId id);
String settingsRangeText(SettingId id);

/* Wipe all settings (factory reset). Door rolling codes are kept elsewhere on purpose. */
bool settingsEraseAll();

static inline SettingId doorSetting(uint8_t doorIndex, DoorSettingOffset off) {
    return (SettingId)((int)(doorIndex == 0 ? S_D1_NAME : S_D2_NAME) + (int)off);
}

/* ================================================================================================
 * Declarations: doors
 * ================================================================================================ */
/*
 * doors - garage door control through the Security+ wall wire (gdolib instances).
 * All commands are serialized through one door task.
 */

enum DoorCmd : uint8_t {
    DC_OPEN = 0,
    DC_CLOSE,
    DC_STOP,
    DC_TOGGLE,
    DC_MOVE,          /* arg = target 0..10000 (0 open, 10000 closed) */
    DC_LIGHT_ON,
    DC_LIGHT_OFF,
    DC_LIGHT_TOGGLE,
    DC_LOCK,
    DC_UNLOCK,
    DC_LEARN_ON,
    DC_LEARN_OFF,
    DC_CLEAR_REMOTES, /* arg = gdo_paired_device_type_t */
    DC_RESYNC,
    DC_COUNT
};

enum DoorCmdSource : uint8_t { SRC_CLI = 0, SRC_WEB, SRC_MATTER, SRC_MQTT };

struct DoorSnapshot {
    bool present;
    bool started;
    gdo_status_t status;
    bool warning;            /* pre-close warning running */
    bool travelLock;         /* door commanded or travelling: move commands refused (travellock) */
    uint16_t faultBits;      /* Window Covering SafetyStatus bits found by the door task (doorfault) */
    uint8_t faultReasons;    /* DoorFaultReason flags behind faultBits */
    uint32_t inStateMs;      /* time in the current door state */
    uint32_t warningLeftMs;
    uint32_t lastEventMs;
    uint32_t syncFailures;
    char name[25];
};

typedef void (*DoorChangedFn)(uint8_t door);

/* First thing in setup(): every pin that can be a door TX goes to the level that leaves the opener
 * line released (plain GPIO output, no pulls). After a software restart a TX pin can still be
 * routed to its UART, which the restart reset (a firmware before 01.00.31 then held the Security+
 * 1.0 line pulled = a wall button press until the door driver started). */
void doorsReleaseTxPins();
bool doorsBegin(uint8_t count);
uint8_t doorsCount();
/* Queues a command. Move commands (open, close, stop, toggle, move) are refused while the door is
 * travelling or in its close warning (travel lock); then *lockRejected is set and doors logs it
 * once per trip, so callers should not log it again. */
bool doorsCommand(uint8_t door, DoorCmd cmd, uint32_t arg, DoorCmdSource src, String &err, bool *lockRejected = nullptr);
bool doorsSnapshot(uint8_t door, DoorSnapshot &out);
bool doorsAddListener(DoorChangedFn fn); /* up to DOOR_MAX_LISTENERS, called from the door task */
void doorsNotifyChanged(uint8_t door);   /* listeners are called again from the door task (setting changes) */
void doorsApplySetting(SettingId id);
const char *doorsCmdName(DoorCmd cmd);
int doorsParseCmd(const char *word);
String doorsStatusLine(uint8_t door);
String doorsAlertText(uint8_t reasons);   /* DoorFaultReason flags as text, "none" when empty */
String doorsStatusJson(uint8_t door);
bool doorsHealthy();

/* Maintenance that needs a restart (gdolib only accepts a new client ID before the first sync and
 * only measures travel times when they start at 0). Queued to the door task, which writes the new
 * values, freezes rolling-code saving and door commands, and schedules the restart. */
enum DoorMaint : uint8_t { DM_REPAIR = 0, DM_RESET_TIMES, DM_SWAP }; /* DM_SWAP: door argument ignored */
bool doorsMaintenance(uint8_t door, DoorMaint what, DoorCmdSource src, String &err);
bool doorsRestartPending();

/* Door wiring check: stops the drivers, finds which pins carry each opener line (status requests
 * only) and, when doors.autowire is on or the check was asked for, saves the corrected pins. Runs
 * automatically once per boot when a door keeps failing to sync. */
bool doorsDetectWiring(DoorCmdSource src, String &err);
bool doorsWiringCheckRunning();
String doorsWiringText();
String doorsWiringJson();

/* ================================================================================================
 * Declarations: cli
 * ================================================================================================ */
/*
 * cli - command line used by the serial console and the web console.
 */

enum CliOrigin : uint8_t { CLI_SERIAL = 0, CLI_WEB };

void cliExecute(const char *line, Print &out, CliOrigin origin);
void cliSerialLoop();   /* reads Serial, runs complete lines */

/* ================================================================================================
 * Declarations: diag
 * ================================================================================================ */
/*
 * diag - lightweight progress markers for finding where a task is stuck.
 *
 * diagMark("where") records the calling task, a static text and the time in a small ring.
 * The web watchdog prints the last marker of the web server task when the server stops
 * answering, and the "diag" command lists the ring. Markers must be string literals.
 */

void diagMark(const char *where);
/* Last marker written by the given task (nullptr if none); ageMs = time since it was written. */
const char *diagLastFor(TaskHandle_t task, uint32_t &ageMs);
void diagPrint(Print &out);

/* ================================================================================================
 * Declarations: health
 * ================================================================================================ */
/*
 * health - task watchdog, OTA image verification / rollback, deferred reboot.
 */

void healthBegin();
void healthLoop();
/* automatic = the firmware decided on its own (network / web watchdog); counted by recovery. */
void healthScheduleReboot(uint32_t delayMs, const char *reason, bool automatic = false);
bool healthRebootPending();
void healthSetWebOk(bool ok);
bool healthOtaPendingVerify();
String healthResetReasonText();
String healthOtaStatusText();
String healthStatusJson();

/* ================================================================================================
 * Declarations: logbuf
 * ================================================================================================ */
/*
 * logbuf - persistent wrapping log stored in its own flash partition.
 */

enum LogLevel : uint8_t { LL_ERROR = 0, LL_WARN = 1, LL_INFO = 2, LL_DEBUG = 3 };

bool logBegin();
void logSetLevel(uint8_t level);
void logSetLines(uint16_t lines);
void logWrite(LogLevel level, const char *tag, const char *fmt, ...) __attribute__((format(printf, 3, 4)));
void logDump(Print &out, uint16_t lines);
void logDumpJson(Print &out, uint16_t lines); /* streams a JSON array, one record at a time */
bool logClear();
bool logFlashOk();
uint32_t logDroppedCount();

#define LOGE(tag, ...) logWrite(LL_ERROR, tag, __VA_ARGS__)
#define LOGW(tag, ...) logWrite(LL_WARN, tag, __VA_ARGS__)
#define LOGI(tag, ...) logWrite(LL_INFO, tag, __VA_ARGS__)
#define LOGD(tag, ...) logWrite(LL_DEBUG, tag, __VA_ARGS__)

/* ================================================================================================
 * Declarations: matter_bridge
 * ================================================================================================ */
/*
 * matter_bridge - exposes the doors to Google Home / Apple Home over Matter (Wi-Fi).
 */

bool matterBridgeBegin(uint8_t doorCount, int32_t matterType);
bool matterBridgeStarted();
void matterBridgeDoorChanged(uint8_t door);       /* call from the door task */
bool matterBridgeOpenWindow(uint32_t seconds, String &msg);
void matterBridgeDecommission();
String matterBridgeStatusText();
String matterBridgeStatusJson();
String matterBridgePairingCode();
String matterBridgeQrPayload();                   /* "MT:..." setup payload, empty if Matter is not running */
bool matterBridgeQrSvg(String &svg);              /* QR code drawn on the device as SVG, no outside service */
bool matterBridgeQrPrint(Print &out, bool invert); /* QR code for a VT100 terminal (PuTTY), 2 columns per module */
uint8_t matterBridgeFabricCount();
uint32_t matterBridgeLockTimeouts();         /* status reads that hit MATTER_STATUS_LOCK_MS */
void matterBridgeLoop();                          /* call from loop() */
/* Test faults (console `matter fault`): add = OR into the current test bits, else replace them.
 * Reported to the controller only while matter.faults is on. RAM only, cleared by a restart. */
bool matterBridgeSetTestFault(uint8_t door, uint16_t bits, bool add, String &msg);
String matterBridgeFaultText(uint16_t bits);      /* SafetyStatus bits as text, "none" when 0 */
String matterBridgeFaultStatus(uint8_t door);     /* reported and test bits as text */
/* Alert sensors (matter.alert_sensors): kind 0 = left open, 1 = part open (matterBridgeParseAlert),
 * -1 = clear the test alerts. Test alerts are RAM only. */
bool matterBridgeSetTestAlert(uint8_t door, int kind, String &msg);
int matterBridgeParseAlert(const char *word);     /* "open" -> 0, "part" -> 1, else -1 */
String matterBridgeAlertText(uint8_t reasons);    /* DFR_OPEN_LONG / DFR_STOPPED_LONG as text */
String matterBridgeAlertStatus(uint8_t door);

/* ================================================================================================
 * Declarations: matter_closure
 * ================================================================================================ */
/*
 * matter_closure - one garage door as a Matter 1.5 Closure endpoint (device type 0x0230) with the
 * Closure Control cluster (Positioning feature) and the Descriptor tag Closure.GarageDoor, built on
 * the Arduino Matter custom endpoint API (MatterEndPoint, registerCreatedEndpoint, setTagList).
 * Values come from closuremap; door commands go back through the callbacks given to begin().
 */

class MatterGarageClosure : public MatterEndPoint {
public:
    /* Command callbacks run on the Matter task with the stack lock held: they must only queue work.
     * Return true when the door module accepted the command; *busy = true when it was refused
     * because the door is moving (travel lock). */
    using MoveFn = std::function<bool(int8_t target, bool *busy)>;
    using StopFn = std::function<bool(bool *busy)>;
    /* Seconds for the countdown the cluster asks for: waiting = true before motion starts. */
    using CountdownFn = std::function<uint32_t(bool waiting)>;

    MatterGarageClosure();

    /* Creates the endpoint. Call before Matter.begin(). The door state starts null; apply() sets it
     * after Matter.begin() (see matter_closure). */
    bool begin(MoveFn onMove, StopFn onStop, CountdownFn countdown);
    bool started() const { return m_started; }

    /* Writes state, target, error list and main state; sends MovementCompleted when o.completed.
     * Takes the Matter stack lock; call from the door task only, after Matter.begin(). */
    bool apply(const CmOutput &o, uint8_t errors);

    uint8_t reportedErrors() const { return m_reportedErrors.load(); }
    uint8_t reportedMain() const { return m_reportedMain.load(); }

    bool attributeChangeCB(uint16_t endpoint_id, uint32_t cluster_id, uint32_t attribute_id, esp_matter_attr_val_t *val) override;

    class Delegate;

private:
    MatterGarageClosure(const MatterGarageClosure &) = delete;
    MatterGarageClosure &operator=(const MatterGarageClosure &) = delete;

    bool m_started;
    Delegate *m_delegate;
    std::atomic<uint8_t> m_reportedErrors;
    std::atomic<uint8_t> m_reportedMain;
};

/* "None", or the closure error names in a mask (CM_ERR_BIT). */
String matterClosureErrorText(uint8_t errors);
/* MainState name for a CM_MAIN_* value. */
const char *matterClosureMainText(uint8_t main);

/* ================================================================================================
 * Declarations: mdns_alias
 * ================================================================================================ */
/*
 * mdns_alias - publishes <hostname>.local (setting "hostname") on mDNS.
 *
 * Matter owns the device's main mDNS host name (built from the MAC address, required by the
 * Matter spec and reset by Matter on every IP change). This module adds the friendly name as
 * an mDNS delegated host on the same mDNS instance, with the web page as an _http._tcp service.
 */

void mdnsAliasLoop();               /* call from loop(); checks and repairs every MDNS_ALIAS_CHECK_MS */
bool mdnsAliasActive();             /* alias registered and answering */
String mdnsAliasName();             /* "<hostname>.local" */
String mdnsMatterHostName();        /* Matter's own "<MAC>.local", empty if mDNS is not running */
String mdnsAliasStatusText();
String mdnsAliasJson();             /* {"name":..,"active":..,"matter_host":..,"state":..} */

/* ================================================================================================
 * Declarations: mqtt
 * ================================================================================================ */
/*
 * mqtt - MQTT 3.1.1 client (plain TCP) with Home Assistant MQTT discovery.
 * Own implementation over lwIP sockets: the core's esp-mqtt adds about 95 KB of flash
 * (TLS and WebSocket transports are always linked), which does not fit the app slot.
 */

bool mqttBegin();
void mqttLoop();                        /* from loop(): retries starting the task if it failed */
void mqttDoorChanged(uint8_t door);     /* door listener: cheap, never blocks */
void mqttSettingChanged(SettingId id);  /* settings hook for mqtt.* settings */
bool mqttRepublish();                   /* send discovery and every state again */
bool mqttConnected();
String mqttStatusText();
String mqttStatusJson();

/* ================================================================================================
 * Declarations: netwatch
 * ================================================================================================ */
/*
 * netwatch - keeps the Wi-Fi link usable on mesh / multi access point networks:
 * link check with reconnect and reboot, post-connect roaming, pinned access point fallback.
 */

bool netwatchBegin();
/* Runs a link check now and waits for it (CLI). Returns false if the check could not run. */
bool netwatchCheckNow(String &result);
/* Starts a roaming check now, ignoring the per-connection limit and the strong-signal skip. */
bool netwatchRoamNow();
String netwatchStatusText();
String netwatchJson();

/* ================================================================================================
 * Declarations: netwifi
 * ================================================================================================ */
/*
 * netwifi - Wi-Fi station, setup portal (SoftAP + captive DNS) and recovery.
 */

void wifiBegin();
void wifiLoop();
bool wifiConfigured();
bool wifiStaConnected();
bool wifiPortalActive();
bool wifiFirstBootPortal();
bool wifiWaitForSta(uint32_t timeoutMs);
bool wifiIsPortalAddress(const IPAddress &local);
IPAddress wifiApIp();
uint8_t wifiPortalClients();
String wifiApSsid();
String wifiStatusText();
String wifiStatusJson();
String wifiScanJson();
void wifiScanPrint(Print &out);

/* Connection control, used by setup and by the link watchdog / roaming task (netwatch). */
struct WifiApSeen {
    uint8_t bssid[6];
    int32_t rssi;
    int32_t channel;
};
bool wifiConnect(const uint8_t *bssid, int32_t channel, const char *why); /* bssid null = any, strongest */
bool wifiPinnedBssid(uint8_t out[6]);         /* wifi.bssid setting, false when empty */
bool wifiLockedBssid(uint8_t out[6]);         /* access point the current attempt is tied to */
bool wifiCurrentAp(uint8_t bssid[6], int32_t &rssi, int32_t &channel);
int wifiScanSsid(WifiApSeen *out, int maxOut, uint32_t msPerChannel); /* -1 busy / failed */
uint32_t wifiDownForMs();
uint32_t wifiLastAttemptAgoMs();
uint32_t wifiUpForMs();
uint32_t wifiConnectCount();
uint8_t wifiLastDisconnectReason();
const char *wifiPowerSaveText();

/* ================================================================================================
 * Declarations: pinprobe
 * ================================================================================================ */
/*
 * pinprobe - line edge counting and idle level sampling on GPIO pins (door wiring check).
 */

#define PINPROBE_MAX_PINS 4

/* Puts a pin in a harmless state: input, no pull-up, no pull-down, no interrupt. */
void pinProbeSafe(gpio_num_t pin);

/* Starts counting edges (both directions) on the given pins. Pins already used by a UART keep
 * working: the counter only adds a GPIO interrupt. Returns false if the interrupt service fails. */
bool pinProbeStart(const gpio_num_t *pins, uint8_t count);
void pinProbeRead(uint32_t *counts); /* counts[i] for pins[i] since start or the last clear */
void pinProbeClear();
void pinProbeStop(); /* removes the interrupts; pins stay as they are */

/* Fraction of high readings in per mille over `samples` reads spaced `gapUs` apart. */
uint16_t pinProbeHighPermille(gpio_num_t pin, uint16_t samples, uint32_t gapUs);

/* ================================================================================================
 * Declarations: recovery
 * ================================================================================================ */
/*
 * recovery - boot-loop safe mode and crash record (recoverylogic has the rules).
 *
 * Safe mode starts only Wi-Fi, the web page, firmware update, the CLI and settings: no door
 * drivers, no Matter, no MQTT, and the network watchdog never reboots. Ways out: cycle the power,
 * "Restart normally" on the web page, `recovery normal` on the CLI, or install new firmware.
 */

void recoveryBegin();            /* after settingsBegin/logBegin, before anything else starts */
void recoveryLoop();             /* clears the count once a normal boot has run RECOVERY_STABLE_MS */
bool recoverySafeMode();
uint8_t recoveryCount();         /* unstable boots in a row */

/* Mark the coming esp_restart(): automatic = the firmware decided on its own (counted). */
void recoveryMarkRestart(bool automatic);
/* New firmware written: the next boot starts fresh (count 0), whatever mode this one is in. */
void recoveryClearForNewFirmware();
/* Leave safe mode (count 0) or enter it (count = threshold) at the next restart. */
bool recoveryRequestNormal();
bool recoveryRequestSafe();

String recoveryResetText();      /* how this boot was classified */
String recoveryCrashText();      /* saved crash dump summary, "none" when there is none */
bool recoveryEraseCrash();
String recoveryStatusText();     /* CLI */
String recoveryStatusJson();     /* web: {"safe":..,"count":..,"threshold":..,"boot":"..","crash":".."} */

/* ================================================================================================
 * Declarations: timesync
 * ================================================================================================ */
/*
 * timesync - SNTP with a settable primary / backup server and interval.
 * The firmware chooses the server (ntpsel): primary first, backup only when the primary misses,
 * back to the primary as soon as it answers.
 */

void timeSyncBegin();          /* call once the network stack is up */
void timeSyncLoop();           /* call from loop(); runs the server choice and all SNTP client calls */
void timeSyncApplySettings();  /* re-reads ntp.* and tz settings (any task) */
bool timeSyncNow();            /* request an immediate sync, primary first (any task) */
bool timeSyncHasSynced();
uint32_t timeSyncLastEpoch();
String timeSyncStatusText();
String timeSyncStatusJson();   /* {"started","synced","server","role","failing","checking","last","next"} */

/* ================================================================================================
 * Declarations: util
 * ================================================================================================ */
/*
 * util - small shared helpers.
 */

/* Print sink that collects output into a String (web console, JSON building). */
class StringPrint : public Print {
public:
    explicit StringPrint(size_t reserveBytes = 0) { if (reserveBytes) { buf.reserve(reserveBytes); } }
    size_t write(uint8_t c) override { buf += (char)c; return 1; }
    size_t write(const uint8_t *data, size_t len) override {
        buf.concat((const char *)data, len);
        return len;
    }
    String buf;
};

void jsonAppendEscaped(String &out, const char *s);
String jsonString(const char *s);
bool timeIsValid();
String formatTimestamp(uint32_t epoch, uint32_t uptimeS);
String formatUptime(uint32_t seconds);
String deviceIdHex();
void macToText(const uint8_t mac[6], char *out, size_t outSize); /* AA:BB:CC:DD:EE:FF */
bool textToMac(const char *text, uint8_t out[6]);                 /* false unless exactly that format */
bool parseLogLines(const char *text, uint16_t &out);              /* digits only, 1..LOG_LINES_MAX_SETTING */

/* ================================================================================================
 * Declarations: web
 * ================================================================================================ */
/*
 * web - local web interface, JSON API, web console, OTA upload, setup portal,
 * and the web server's own watchdog.
 */

bool webBegin();
bool webRunning();
bool webOtaInProgress();
String webStatusText();

/* ================================================================================================
 * Security+ encoder / decoder (secplus), used by both doors
 * ================================================================================================ */
/*
 * Copyright 2022 Clayton Smith (argilo@gmail.com)
 *
 * This file is part of secplus.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 */

int8_t encode_v1(const uint32_t rolling, uint32_t fixed, uint8_t *symbols1,
                 uint8_t *symbols2) {
  uint32_t rolling_reversed = 0;
  int8_t i, half;
  uint8_t acc;
  uint8_t *symbols;

  if (fixed >= 3486784401u) {
    return -1;
  }

  for (i = 1; i < 32; i++) {
    rolling_reversed |= ((rolling >> i) & 1) << (32 - i - 1);
  }

  for (half = 1; half >= 0; half--) {
    symbols = (half == 0 ? symbols1 : symbols2);

    for (i = 18; i >= 0; i -= 2) {
      symbols[i] = rolling_reversed % 3;
      rolling_reversed /= 3;
      symbols[i + 1] = fixed % 3;
      fixed /= 3;
    }

    acc = 0;
    for (i = 0; i < 20; i += 2) {
      acc += symbols[i];
      acc += symbols[i + 1];
      symbols[i + 1] = acc % 3;
    }
  }

  return 0;
}

int8_t decode_v1(const uint8_t *symbols1, const uint8_t *symbols2,
                 uint32_t *rolling, uint32_t *fixed) {
  uint32_t rolling_reversed = 0;
  uint8_t acc;
  uint8_t digit;
  int8_t i, half;
  const uint8_t *symbols;

  *rolling = 0;
  *fixed = 0;

  for (half = 0; half < 2; half++) {
    symbols = (half == 0 ? symbols1 : symbols2);
    acc = 0;
    for (i = 0; i < 20; i += 2) {
      digit = symbols[i];
      rolling_reversed = (rolling_reversed * 3) + digit;
      acc += digit;

      digit = (60 + symbols[i + 1] - acc) % 3;
      *fixed = (*fixed * 3) + digit;
      acc += digit;
    }
  }

  for (i = 0; i < 32; i++) {
    *rolling |= ((rolling_reversed >> i) & 1) << (32 - i - 1);
  }

  return 0;
}

static void v2_calc_parity(const uint64_t fixed, uint32_t *data) {
  uint32_t parity = (fixed >> 32) & 0xf;
  int8_t offset;

  *data &= 0xffff0fff;
  for (offset = 0; offset < 32; offset += 4) {
    parity ^= ((*data >> offset) & 0xf);
  }
  *data |= (parity << 12);
}

static int8_t v2_check_parity(const uint64_t fixed, const uint32_t data) {
  uint32_t parity = (fixed >> 32) & 0xf;
  int8_t offset;

  for (offset = 0; offset < 32; offset += 4) {
    parity ^= ((data >> offset) & 0xf);
  }

  if (parity != 0) {
    return -1;
  }

  return 0;
}

static void encode_v2_rolling(const uint32_t rolling,
                              uint32_t *rolling_halves) {
  uint32_t rolling_reversed = 0;
  int8_t i, half;

  for (i = 0; i < 28; i++) {
    rolling_reversed |= ((rolling >> i) & 1) << (28 - i - 1);
  }

  rolling_halves[0] = 0;
  rolling_halves[1] = 0;

  for (half = 0; half < 2; half++) {
    for (i = 0; i < 8; i += 2) {
      rolling_halves[half] |= rolling_reversed % 3 << i;
      rolling_reversed /= 3;
    }
  }

  for (half = 0; half < 2; half++) {
    for (i = 10; i < 18; i += 2) {
      rolling_halves[half] |= rolling_reversed % 3 << i;
      rolling_reversed /= 3;
    }
  }

  rolling_halves[0] |= (rolling_reversed % 3) << 8;
  rolling_reversed /= 3;

  rolling_halves[1] |= (rolling_reversed % 3) << 8;
}

static int8_t decode_v2_rolling(const uint32_t *rolling_halves,
                                uint32_t *rolling) {
  int8_t i, half;
  uint32_t rolling_reversed;

  rolling_reversed = (rolling_halves[1] >> 8) & 3;
  rolling_reversed = (rolling_reversed * 3) + ((rolling_halves[0] >> 8) & 3);

  for (half = 1; half >= 0; half--) {
    for (i = 16; i >= 10; i -= 2) {
      rolling_reversed =
          (rolling_reversed * 3) + ((rolling_halves[half] >> i) & 3);
    }
  }

  for (half = 1; half >= 0; half--) {
    for (i = 6; i >= 0; i -= 2) {
      rolling_reversed =
          (rolling_reversed * 3) + ((rolling_halves[half] >> i) & 3);
    }
  }

  if (rolling_reversed >= 0x10000000) {
    return -1;
  }

  *rolling = 0;
  for (i = 0; i < 28; i++) {
    *rolling |= ((rolling_reversed >> i) & 1) << (28 - i - 1);
  }

  return 0;
}

static int8_t v2_combine_halves(const uint8_t frame_type,
                                const uint32_t *rolling_halves,
                                const uint32_t *fixed_halves,
                                const uint16_t *data_halves, uint32_t *rolling,
                                uint64_t *fixed, uint32_t *data) {
  int8_t err = 0;

  err = decode_v2_rolling(rolling_halves, rolling);
  if (err < 0) {
    return err;
  }

  *fixed = ((uint64_t)fixed_halves[0] << 20) | fixed_halves[1];

  if (frame_type == 1) {
    *data = ((uint32_t)data_halves[0] << 16) | data_halves[1];

    err = v2_check_parity(*fixed, *data);
    if (err < 0) {
      return err;
    }
  }

  return 0;
}

static const int8_t ORDER[16] = {9,  33, 6, -1, 24, 18, 36, -1,
                                 24, 36, 6, -1, -1, -1, -1, -1};
static const int8_t INVERT[16] = {6, 2, 1, -1, 7,  5,  3,  -1,
                                  4, 0, 5, -1, -1, -1, -1, -1};

static void v2_scramble(const uint32_t *parts, const uint8_t frame_type,
                        uint8_t *packet_half) {
  const int8_t order = ORDER[packet_half[0] >> 4];
  const int8_t invert = INVERT[packet_half[0] & 0xf];
  int8_t i;
  uint8_t out_offset = 10;
  int8_t end;
  uint32_t parts_permuted[3];

  end = (frame_type == 0 ? 5 : 8);
  for (i = 1; i < end; i++) {
    packet_half[i] = 0;
  }

  parts_permuted[0] =
      (invert & 4) ? ~parts[(order >> 4) & 3] : parts[(order >> 4) & 3];
  parts_permuted[1] =
      (invert & 2) ? ~parts[(order >> 2) & 3] : parts[(order >> 2) & 3];
  parts_permuted[2] = (invert & 1) ? ~parts[order & 3] : parts[order & 3];

  end = (frame_type == 0 ? 8 : 0);
  for (i = 18 - 1; i >= end; i--) {
    packet_half[out_offset >> 3] |= ((parts_permuted[0] >> i) & 1)
                                    << (7 - (out_offset % 8));
    out_offset++;
    packet_half[out_offset >> 3] |= ((parts_permuted[1] >> i) & 1)
                                    << (7 - (out_offset % 8));
    out_offset++;
    packet_half[out_offset >> 3] |= ((parts_permuted[2] >> i) & 1)
                                    << (7 - (out_offset % 8));
    out_offset++;
  }
}

static int8_t v2_unscramble(const uint8_t frame_type, const uint8_t indicator,
                            const uint8_t *packet_half, uint32_t *parts) {
  const int8_t order = ORDER[indicator >> 4];
  const int8_t invert = INVERT[indicator & 0xf];
  int8_t i;
  uint8_t out_offset = 10;
  const int8_t end = (frame_type == 0 ? 8 : 0);
  uint32_t parts_permuted[3] = {0, 0, 0};

  if ((order == -1) || (invert == -1)) {
    return -1;
  }

  for (i = 18 - 1; i >= end; i--) {
    parts_permuted[0] |=
        (uint32_t)((packet_half[out_offset >> 3] >> (7 - (out_offset % 8))) & 1)
        << i;
    out_offset++;
    parts_permuted[1] |=
        (uint32_t)((packet_half[out_offset >> 3] >> (7 - (out_offset % 8))) & 1)
        << i;
    out_offset++;
    parts_permuted[2] |=
        (uint32_t)((packet_half[out_offset >> 3] >> (7 - (out_offset % 8))) & 1)
        << i;
    out_offset++;
  }

  parts[(order >> 4) & 3] =
      (invert & 4) ? ~parts_permuted[0] : parts_permuted[0];
  parts[(order >> 2) & 3] =
      (invert & 2) ? ~parts_permuted[1] : parts_permuted[1];
  parts[order & 3] = (invert & 1) ? ~parts_permuted[2] : parts_permuted[2];

  return 0;
}

static void encode_v2_half_parts(const uint32_t rolling, const uint32_t fixed,
                                 const uint16_t data, const uint8_t frame_type,
                                 uint8_t *packet_half) {
  uint32_t parts[3];

  parts[0] = ((fixed >> 10) << 8) | (data >> 8);
  parts[1] = ((fixed & 0x3ff) << 8) | (data & 0xff);
  parts[2] = rolling;

  packet_half[0] = (uint8_t)rolling;

  v2_scramble(parts, frame_type, packet_half);
}

static int8_t decode_v2_half_parts(const uint8_t frame_type,
                                   const uint8_t indicator,
                                   const uint8_t *packet_half,
                                   uint32_t *rolling, uint32_t *fixed,
                                   uint16_t *data) {
  int8_t err = 0;
  int8_t i;
  uint32_t parts[3];

  err = v2_unscramble(frame_type, indicator, packet_half, parts);
  if (err < 0) {
    return err;
  }

  if ((frame_type == 1) && ((parts[2] & 0xff) != indicator)) {
    return -1;
  }

  for (i = 8; i < 18; i += 2) {
    if (((parts[2] >> i) & 3) == 3) {
      return -1;
    }
  }

  *rolling = (parts[2] & 0x3ff00) | indicator;
  *fixed = ((parts[0] & 0x3ff00) << 2) | ((parts[1] & 0x3ff00) >> 8);
  *data = ((parts[0] & 0xff) << 8) | (parts[1] & 0xff);

  return 0;
}

static int8_t v2_check_limits(const uint32_t rolling, const uint64_t fixed) {
  if ((rolling >> 28) != 0) {
    return -1;
  }

  if ((fixed >> 40) != 0) {
    return -1;
  }

  return 0;
}

static void encode_v2_half(const uint32_t rolling, const uint32_t fixed,
                           const uint16_t data, const uint8_t frame_type,
                           uint8_t *packet_half) {
  encode_v2_half_parts(rolling, fixed, data, frame_type, packet_half);

  /* shift indicator two bits to the right */
  packet_half[1] |= (packet_half[0] & 0x3) << 6;
  packet_half[0] >>= 2;

  /* set frame type */
  packet_half[0] |= (frame_type << 6);
}

int8_t encode_v2(const uint32_t rolling, const uint64_t fixed, uint32_t data,
                 const uint8_t frame_type, uint8_t *packet1, uint8_t *packet2) {
  int8_t err = 0;
  uint32_t rolling_halves[2];

  err = v2_check_limits(rolling, fixed);
  if (err < 0) {
    return err;
  }

  encode_v2_rolling(rolling, rolling_halves);
  v2_calc_parity(fixed, &data);

  encode_v2_half(rolling_halves[0], fixed >> 20, data >> 16, frame_type,
                 packet1);
  encode_v2_half(rolling_halves[1], fixed & 0xfffff, data & 0xffff, frame_type,
                 packet2);

  return 0;
}

static int8_t decode_v2_half(const uint8_t frame_type,
                             const uint8_t *packet_half, uint32_t *rolling,
                             uint32_t *fixed, uint16_t *data) {
  int8_t err = 0;
  const uint8_t indicator = (packet_half[0] << 2) | (packet_half[1] >> 6);

  if ((packet_half[0] >> 6) != frame_type) {
    return -1;
  }

  err = decode_v2_half_parts(frame_type, indicator, packet_half, rolling, fixed,
                             data);
  if (err < 0) {
    return err;
  }

  return 0;
}

int8_t decode_v2(uint8_t frame_type, const uint8_t *packet1,
                 const uint8_t *packet2, uint32_t *rolling, uint64_t *fixed,
                 uint32_t *data) {
  int8_t err = 0;
  uint32_t rolling_halves[2];
  uint32_t fixed_halves[2];
  uint16_t data_halves[2];

  err = decode_v2_half(frame_type, packet1, &rolling_halves[0],
                       &fixed_halves[0], &data_halves[0]);
  if (err < 0) {
    return err;
  }

  err = decode_v2_half(frame_type, packet2, &rolling_halves[1],
                       &fixed_halves[1], &data_halves[1]);
  if (err < 0) {
    return err;
  }

  err = v2_combine_halves(frame_type, rolling_halves, fixed_halves, data_halves,
                          rolling, fixed, data);
  if (err < 0) {
    return err;
  }

  return 0;
}

static void encode_wireline_half(const uint32_t rolling, const uint32_t fixed,
                                 const uint16_t data, uint8_t *packet_half) {
  encode_v2_half_parts(rolling, fixed, data, 1, packet_half);
}

int8_t encode_wireline(const uint32_t rolling, const uint64_t fixed,
                       uint32_t data, uint8_t *packet) {
  int8_t err = 0;
  uint32_t rolling_halves[2];

  err = v2_check_limits(rolling, fixed);
  if (err < 0) {
    return err;
  }

  encode_v2_rolling(rolling, rolling_halves);
  v2_calc_parity(fixed, &data);

  packet[0] = 0x55;
  packet[1] = 0x01;
  packet[2] = 0x00;

  encode_wireline_half(rolling_halves[0], fixed >> 20, data >> 16, &packet[3]);
  encode_wireline_half(rolling_halves[1], fixed & 0xfffff, data & 0xffff,
                       &packet[11]);

  return 0;
}

static int8_t decode_wireline_half(const uint8_t *packet_half,
                                   uint32_t *rolling, uint32_t *fixed,
                                   uint16_t *data) {
  int8_t err = 0;
  const uint8_t indicator = packet_half[0];

  if ((packet_half[1] >> 6) != 0) {
    return -1;
  }

  err = decode_v2_half_parts(1, indicator, packet_half, rolling, fixed, data);
  if (err < 0) {
    return err;
  }

  return 0;
}

int8_t decode_wireline(const uint8_t *packet, uint32_t *rolling,
                       uint64_t *fixed, uint32_t *data) {
  int8_t err = 0;
  uint32_t rolling_halves[2];
  uint32_t fixed_halves[2];
  uint16_t data_halves[2];

  if ((packet[0] != 0x55) || (packet[1] != 0x01) || (packet[2] != 0x00)) {
    return -1;
  }

  err = decode_wireline_half(&packet[3], &rolling_halves[0], &fixed_halves[0],
                             &data_halves[0]);
  if (err < 0) {
    return err;
  }

  err = decode_wireline_half(&packet[11], &rolling_halves[1], &fixed_halves[1],
                             &data_halves[1]);
  if (err < 0) {
    return err;
  }

  err = v2_combine_halves(1, rolling_halves, fixed_halves, data_halves, rolling,
                          fixed, data);
  if (err < 0) {
    return err;
  }

  return 0;
}

/* ================================================================================================
 * Door library, copy for door 1. Both copies are the same code; only the log tag differs, so each
 * door keeps its own state. Change both together.
 * ================================================================================================ */
namespace door1 {

/**
 * @brief Initializes the GDO driver.
 * @param config The configuration for the GDO driver.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if task creation fails, ESP_ERR_INVALID_STATE if the driver is not initialized.
*/
esp_err_t gdo_init(const gdo_config_t *config);

/**
 * @brief Stops and deletes the GDO driver and resets all state values to defaults.
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if the driver is not initialized.
*/
esp_err_t gdo_deinit(void);

/**
 * @brief Starts the GDO driver and the UART.
 * @param event_callback The callback function to be called when an event occurs.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if task creation fails, other non-zero errors.
*/
esp_err_t gdo_start(gdo_event_callback_t event_callback, void *user_arg);

/**
 * @brief Gets the current status of the GDO.
 * @param status a pointer to the status structure to be filled.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if status is NULL.
 * @note This function is perfomred in a critical section and should be called with caution.
*/
esp_err_t gdo_get_status(gdo_status_t *status);

/**
 * @brief Starts the task that syncs the state of the GDO with the controller.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if task creation fails, ESP_ERR_NOT_FINISHED if the task is already running.
*/
esp_err_t gdo_sync(void);

/**
 * @brief Opens the door.
 * @return ESP_OK on success, other non-zero errors.
*/
esp_err_t gdo_door_open(void);

/**
 * @brief Closes the door.
 * @return ESP_OK on success, other non-zero errors.
*/
esp_err_t gdo_door_close(void);

/**
 * @brief Stops the door.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_door_stop(void);

/**
 * @brief Toggles the door.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_door_toggle(void);

/**
 * @brief Moves the door to a specific target.
 * @param target The target position to move the door to.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_door_move_to_target(uint32_t target);

/**
 * @brief Turns the light on.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_light_on(void);

/**
 * @brief Turns the light off.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_light_off(void);

/**
 * @brief Toggles the light.
 * @return ESP_OK on success, ESP_ERR_NOT_FOUND if current state is unknown,
 * ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_light_toggle(void);

/**
 * @brief Locks the door.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_lock(void);

/**
 * @brief Unlocks the door.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_unlock(void);

/**
 * @brief Toggles the lock.
 * @return ESP_OK on success, ESP_ERR_NOT_FOUND if current state is unknown,
 * ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_toggle_lock(void);

/**
 * @brief Activates the learn mode.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_activate_learn(void);

/**
 * @brief Deactivates the learn mode.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_deactivate_learn(void);

/**
 * @brief Clears the paired devices.
 * @param type The type of paired devices to clear.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_clear_paired_devices(gdo_paired_device_type_t type);

/**
 * @brief Get the door state as a string.
 * @param state The door state.
 * @return The door state as a string.
*/
const char *gdo_door_state_to_string(gdo_door_state_t state);

/**
 * @brief Get the light state as a string.
 * @param state The light state.
 * @return The light state as a string.
*/
const char *gdo_light_state_to_string(gdo_light_state_t state);

/**
 * @brief Get the lock state as a string.
 * @param state The lock state.
 * @return The lock state as a string.
*/
const char *gdo_lock_state_to_string(gdo_lock_state_t state);

/**
 * @brief Get the motion state as a string.
 * @param state The motion state.
 * @return The motion state as a string.
*/
const char *gdo_motion_state_to_string(gdo_motion_state_t state);

/**
 * @brief Get the obstruction state as a string.
 * @param state The obstruction state.
 * @return The obstruction state as a string.
*/
const char *gdo_obstruction_state_to_string(gdo_obstruction_state_t state);

/**
 * @brief Get the motor state as a string.
 * @param state The motor state.
 * @return The motor state as a string.
*/
const char *gdo_motor_state_to_string(gdo_motor_state_t state);

/**
 * @brief Get the button state as a string.
 * @param state The button state.
 * @return The button state as a string.
*/
const char *gdo_button_state_to_string(gdo_button_state_t state);

/**
 * @brief Get the battery state as a string.
 * @param state The battery state.
 * @return The battery state as a string.
*/
const char *gdo_battery_state_to_string(gdo_battery_state_t state);

/**
 * @brief Get the learn state as a string.
 * @param state The learn state.
 * @return The learn state as a string.
*/
const char *gdo_learn_state_to_string(gdo_learn_state_t state);

/**
 * @brief Get the paired device type as a string.
 * @param type The paired device type.
 * @return The paired device type as a string.
*/
const char *gdo_paired_device_type_to_string(gdo_paired_device_type_t type);

/**
 * @brief Get the protocol type as a string.
 * @param type The protocol type.
 * @return The protocol type as a string.
*/
const char *gdo_protocol_type_to_string(gdo_protocol_type_t type);

/**
 * @brief Sets the Security+ V2 rolling code.
 * @param rolling_code The rolling code to set.
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if the GDO is already synced.
*/
esp_err_t gdo_set_rolling_code(uint32_t rolling_code);

/**
 * @brief Sets the Security+ V2 client id.
 * @param client_id The client id to set.
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if the GDO is already synced.
*/
esp_err_t gdo_set_client_id(uint32_t client_id);

/**
 * @brief Sets the protocol to use to communicate with the GDO.
 * @param protocol The protocol to use.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the protocol is invalid,
 * ESP_ERR_INVALID_STATE if the protocol is already set.
*/
esp_err_t gdo_set_protocol(gdo_protocol_type_t protocol);

/**
 * @brief Sets the time the door takes to open from fully closed in milliseconds.
 * @param ms The time the door takes to open from fully closed in milliseconds.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the ms is invalid.
*/
esp_err_t gdo_set_open_duration(uint16_t ms);

/**
 * @brief Sets the time the door takes to close from fully open in milliseconds.
 * @param ms The time the door takes to close from fully open in milliseconds.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the ms is invalid.
*/
esp_err_t gdo_set_close_duration(uint16_t ms);

/**
 * @brief Sets the minimum time in milliseconds to wait between sending consecutive commands.
 * @param ms The minimum time in milliseconds.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the time is invalid.
*/
esp_err_t gdo_set_min_command_interval(uint32_t ms);

/**
 * @brief Enables or disables the toggle only mode, may be required by openers that do not have obstruction sensors connected.
 * @param toggle_only true to enable toggle only mode, false to disable.
 */
void gdo_set_toggle_only(bool toggle_only);

#define RX_BUFFER_SIZE 160
// Security+ 1.0 obstruction (0x39) reply bits, as decoded by homekit-ratgdo (comms.cpp):
// bit 0 = stable obstruction, bit 2 = beam broken or removed (motion). Only bit 0 is an obstruction.
#define V1_OBST_BIT_OBSTRUCTED 0x01
#define GDO_PACKET_SIZE ((g_status.protocol == GDO_PROTOCOL_SEC_PLUS_V2) ? 19UL : 2UL)

static const char *TAG = "door1";

typedef enum {
    GDO_CMD_UNKNOWN = 0x000,
    GDO_CMD_GET_STATUS = 0x080,
    GDO_CMD_STATUS = 0x081,
    GDO_CMD_OBST_1 = 0x084,
    GDO_CMD_OBST_2 = 0x085,
    GDO_CMD_BATTERY_STATUS = 0x09d,
    GDO_CMD_PAIR_3 = 0x0a0,
    GDO_CMD_PAIR_3_RESP = 0x0a1,
    GDO_CMD_LEARN = 0x181,
    GDO_CMD_LOCK = 0x18c,
    GDO_CMD_DOOR_ACTION = 0x280,
    GDO_CMD_LIGHT = 0x281,
    GDO_CMD_MOTOR_ON = 0x284,
    GDO_CMD_MOTION = 0x285,
    GDO_CMD_GET_PAIRED_DEVICES = 0x307,
    GDO_CMD_PAIRED_DEVICES = 0x308,
    GDO_CMD_CLEAR_PAIRED_DEVICES = 0x30D,
    GDO_CMD_LEARN_1 = 0x391,
    GDO_CMD_PING = 0x392,
    GDO_CMD_PING_RESP = 0x393,
    GDO_CMD_PAIR_2 = 0x400,
    GDO_CMD_PAIR_2_RESP = 0x401,
    GDO_CMD_SET_TTC = 0x402,
    GDO_CMD_CANCEL_TTC = 0x408,
    GDO_CMD_TTC = 0x40a,
    GDO_CMD_GET_OPENINGS = 0x48b,
    GDO_CMD_OPENINGS = 0x48c,
    GDO_CMD_MAX,
} gdo_command_t;

typedef enum {
    V1_CMD_MIN = 0x2F,
    V1_CMD_TOGGLE_DOOR_PRESS = 0x30,
    V1_CMD_TOGGLE_DOOR_RELEASE = 0x31,
    V1_CMD_TOGGLE_LIGHT_PRESS = 0x32,
    V1_CMD_TOGGLE_LIGHT_RELEASE = 0x33,
    V1_CMD_TOGGLE_LOCK_PRESS = 0x34,
    V1_CMD_TOGGLE_LOCK_RELEASE = 0x35,
    V1_CMD_TOGGLE_MAX = 0x36,
    V1_CMD_QUERY_DOOR_STATUS_0x37 = 0x37,
    V1_CMD_QUERY_DOOR_STATUS = 0x38,
    V1_CMD_OBSTRUCTION = 0x39,
    V1_CMD_QUERY_OTHER_STATUS = 0x3A,
    V1_CMD_MAX = 0x3B,
} gdo_v1_command_t;

typedef enum {
    GDO_EVENT_TX_PENDING = UART_EVENT_MAX + 1,
    GDO_EVENT_SYNC_COMPLETE,
    GDO_EVENT_OBST,
    GDO_EVENT_DOOR_POSITION_UPDATE,
    GDO_EVENT_LIGHT_UPDATE,
    GDO_EVENT_LOCK_UPDATE,
    GDO_EVENT_MOTOR_UPDATE,
    GDO_EVENT_BUTTON_UPDATE,
    GDO_EVENT_BATTERY_UPDATE,
    GDO_EVENT_LEARN_UPDATE,
    GDO_EVENT_OPENINGS_UPDATE,
    GDO_EVENT_MOTION_UPDATE,
    GDO_EVENT_TTC_UPDATE,
    GDO_EVENT_PAIRED_DEVICES_UPDATE,
    GDO_EVENT_DOOR_OPEN_DURATION_MEASUREMENT,
    GDO_EVENT_DOOR_CLOSE_DURATION_MEASUREMENT,
    GDO_EVENT_MAX,
} gdo_event_type_t;

typedef enum {
    GDO_LIGHT_ACTION_OFF = 0,
    GDO_LIGHT_ACTION_ON,
    GDO_LIGHT_ACTION_TOGGLE,
    GDO_LIGHT_ACTION_MAX,
} gdo_light_action_t;

typedef enum {
    GDO_LOCK_ACTION_UNLOCK,
    GDO_LOCK_ACTION_LOCK,
    GDO_LOCK_ACTION_TOGGLE,
    GDO_LOCK_ACTION_MAX,
} gdo_lock_action_t;

typedef enum {
    GDO_DOOR_ACTION_CLOSE = 0,
    GDO_DOOR_ACTION_OPEN,
    GDO_DOOR_ACTION_TOGGLE,
    GDO_DOOR_ACTION_STOP,
    GDO_DOOR_ACTION_MAX,
} gdo_door_action_t;

typedef enum {
    GDO_LEARN_ACTION_DEACTIVATE = 0,
    GDO_LEARN_ACTION_ACTIVATE,
    GDO_LEARN_ACTION_MAX,
} gdo_learn_action_t;

typedef struct {
    int64_t sleep_micros;
    uint8_t count;
} gdo_obstruction_stats_t;

typedef struct {
    gdo_command_t cmd;
    uint32_t sent_ms;
    uint8_t *packet;
} gdo_tx_message_t;

typedef struct {
    uint32_t cmd;
    bool door_cmd;
    uint8_t nibble;
    uint8_t byte1;
    uint8_t byte2;
    esp_timer_handle_t timer;
} gdo_sched_cmd_args_t;

typedef struct {
    gdo_event_type_t event;
    esp_timer_handle_t timer;
} gdo_sched_evt_args_t;

typedef union {
    gdo_event_type_t gdo_event;
    uart_event_t uart_event;
} gdo_event_t;

const char* cmd_to_string(gdo_command_t cmd);
const char* v1_cmd_to_string(gdo_v1_command_t cmd);
void print_buffer(gdo_protocol_type_t protocol, uint8_t* buf, bool is_tx);

extern const char *gdo_door_state_str[];
extern const char *gdo_light_state_str[];
extern const char *gdo_lock_state_str[];
extern const char *gdo_motion_state_str[];
extern const char *gdo_obstruction_state_str[];
extern const char *gdo_motor_state_str[];
extern const char *gdo_button_state_str[];
extern const char *gdo_battery_state_str[];
extern const char *gdo_learn_state_str[];
extern const char *gdo_paired_device_type_str[];
extern const char *gdo_light_action_str[];
extern const char *gdo_lock_action_str[];
extern const char *gdo_protocol_type_str[];

/***************************** LOCAL FUNCTION DECLARATIONS ****************************/
static void obst_isr_handler(void* arg);
static void gdo_main_task(void* arg);
static void gdo_sync_task(void* arg);
static void v1_status_timer_cb(void* arg);
static void motion_detect_timer_cb(void* arg);
static void door_position_sync_timer_cb(void* arg);
static void scheduled_cmd_timer_cb(void* arg);
static void scheduled_event_timer_cb(void* arg);
static void obst_timer_cb(void* arg);
static void obst_verify_timer_cb(void* arg);
static void close_stop_verify_timer_cb(void* arg);
static void get_paired_devices(gdo_paired_device_type_t type);
static void update_light_state(gdo_light_state_t light_state);
static void update_lock_state(gdo_lock_state_t lock_state);
static void update_learn_state(gdo_learn_state_t learn_state);
static void handle_light_action(gdo_light_action_t light_action);
static void update_obstruction_state(gdo_obstruction_state_t obs_state);
static void update_motion_state(gdo_motion_state_t motion_state);
static void update_motor_state(gdo_motor_state_t motor_state);
static void update_button_state(gdo_button_state_t button_state);
static void update_openings(uint8_t nibble, uint16_t openings);
static void update_ttc(uint16_t ttc_seconds);
static void update_paired_devices(gdo_paired_device_type_t type, uint8_t count);
static void update_battery_state(gdo_battery_state_t battery_state);
static void update_door_state(const gdo_door_state_t door_state);
static bool decode_packet(uint8_t *packet);
static esp_err_t get_status();
static esp_err_t get_openings();
static esp_err_t send_door_action(gdo_door_action_t action);
static esp_err_t transmit_packet(uint8_t *packet);
static esp_err_t queue_command(gdo_command_t command, uint8_t nibble, uint8_t byte1, uint8_t byte2);
static esp_err_t queue_v1_command(gdo_v1_command_t command);
static esp_err_t schedule_command(gdo_sched_cmd_args_t *cmd_args, uint32_t time_us);
static esp_err_t schedule_event(gdo_event_type_t event, uint32_t time_us);
static esp_err_t gdo_v1_toggle_cmd(gdo_v1_command_t cmd);
static esp_err_t queue_event(gdo_event_t event);

/******************************** GLOBAL VARIABLES ************************************/

static gdo_event_callback_t g_event_callback;

static gdo_status_t g_status = {
    .protocol = (gdo_protocol_type_t)0,
    .door = GDO_DOOR_STATE_UNKNOWN,
    .light = GDO_LIGHT_STATE_MAX,
    .lock = GDO_LOCK_STATE_MAX,
    .motion = GDO_MOTION_STATE_MAX,
    .obstruction = GDO_OBSTRUCTION_STATE_MAX,
    .motor = GDO_MOTOR_STATE_MAX,
    .button = GDO_BUTTON_STATE_MAX,
    .battery = GDO_BATT_STATE_UNKNOWN,
    .learn = GDO_LEARN_STATE_MAX,
    .paired_devices = {GDO_PAIRED_DEVICE_COUNT_UNKNOWN,
                       GDO_PAIRED_DEVICE_COUNT_UNKNOWN,
                       GDO_PAIRED_DEVICE_COUNT_UNKNOWN,
                       GDO_PAIRED_DEVICE_COUNT_UNKNOWN,
                       GDO_PAIRED_DEVICE_COUNT_UNKNOWN},
    .synced = false,
    .openings = 0,
    .ttc_seconds = 0,
    .open_ms = 0,
    .close_ms = 0,
    .door_position = -1,
    .door_target = -1,
    .client_id = 0x2908,
    .rolling_code = 0,
    .toggle_only = false,
    .last_move_direction = GDO_DOOR_STATE_UNKNOWN,
    .obst_raw = -1,
};

static bool g_protocol_forced;
static gdo_config_t g_config;
static uint32_t g_door_start_moving_ms;
static TaskHandle_t gdo_main_task_handle;
static TaskHandle_t gdo_sync_task_handle;
static QueueHandle_t gdo_tx_queue;
static QueueHandle_t gdo_event_queue;
static esp_timer_handle_t motion_detect_timer;
static esp_timer_handle_t door_position_sync_timer;
static esp_timer_handle_t obst_timer;
static esp_timer_handle_t obst_verify_timer;
static esp_timer_handle_t close_stop_verify_timer;
// V1 panel emulation timer: file scope so deinit can stop it (local fix; it was a local in the
// sync task and kept running after a successful emulation).
static esp_timer_handle_t v1_status_timer;
static void *g_user_cb_arg;
static uint32_t g_tx_delay_ms = 50;
static portMUX_TYPE gdo_spinlock = portMUX_INITIALIZER_UNLOCKED;

// Empirical offset added to the move-to-target STOP delay to compensate for the
// difference between OPEN and STOP command latencies. Default 0; tune on the
// bench by observing actual landing position vs. requested target.
static const uint32_t MOVE_TO_TARGET_STOP_OFFSET_MS = 0;
// Minimum commanded motion below which the OPEN->STOP sequence is too short for
// the GDO to reliably register motion. Reject moves with shorter duration.
static const uint32_t MOVE_TO_TARGET_MIN_DURATION_MS = 800;
// If the requested target is within this many units (0.01% per unit) of the
// current position, treat the call as a no-op rather than issuing a futile move.
static const uint32_t MOVE_TO_TARGET_NEAR_THRESHOLD = 200;
// Extra latency to add to the STOP delay when the toggle-only stop-then-open
// dance is taken - that dance schedules toggles at +500ms and +1000ms before
// motion starts, so STOP needs to be pushed out to align the motor pulse.
static const uint32_t MOVE_TO_TARGET_TOGGLE_DANCE_MS = 1000;
// Some jackshaft openers ignore STOP while closing; verify it this long after sending.
static const uint32_t MOVE_TO_TARGET_CLOSE_STOP_VERIFY_MS = 1500;
// Measured STOP command-to-stop latency.
static const uint32_t MOVE_TO_TARGET_STOP_LATENCY_MS = 1050;
static bool g_close_stop_verifying;
static bool g_close_reversing;

// Security+ 2.0 obstruction timing, measured on a live opener (see issue #28):
//   - each frame is retransmitted ~74ms apart (same rolling code);
//   - a genuine beam edge is >= ~1050ms from the next OBST_1;
//   - the clear-edge OBST_1 trails the PAIR_3_RESP 0x09 clear marker by ~471ms;
//   - the STATUS obstruction bit lags the beam by ~4.4s.
// One window collapses the retransmit AND suppresses the trailing clear-edge OBST_1
// that follows an authoritative 0x09/STATUS clear, while staying below the minimum
// real-edge spacing so a genuine fast edge is never swallowed.
static const uint32_t OBST_EDGE_DEBOUNCE_MS = 750;
// The STATUS obstruction bit lags the beam by ~4.4s, so a "clear" bit seen within this
// window of an obstruction event is stale and must not cancel it. Past the window the
// bit is trustworthy again, so it can repair a desynced state (the #27 stuck case).
static const uint32_t OBST_STATUS_CLEAR_GUARD_MS = 5000;
// An authoritative PAIR_3_RESP 0x09 clear is trailed by one more OBST_1 (the physical
// clear edge) which must not re-assert obstructed. Bench-measured at 471ms and 734ms on
// two runs, so OBST_EDGE_DEBOUNCE_MS alone left only 16ms of margin. Suppression is a
// *one-shot* flag rather than a wider debounce, bounded by this window so it self-expires:
// an unused flag can never swallow a later genuine trip. The window sits below the minimum
// observed real-edge spacing (~1055ms) so a genuine re-break still registers.
static const uint32_t OBST_TRAILING_EDGE_WINDOW_MS = 1000;
// Minimum spacing between GET_STATUS requests sent to recover from a misaligned Sec+ v2
// RX stream. Each request spends a rolling code, so a burst of line noise must not turn
// into a burst of transmissions.
static const uint32_t RX_RESYNC_STATUS_INTERVAL_MS = 3000;
// While "obstructed", poll STATUS this long after the last trip and keep polling until it
// reads clear. Every other repair path waits for a frame the opener sends unprompted, and
// the opener transmits nothing while idle -- so a desync (a dropped or coalesced OBST_1
// edge, a missing 0x09) would otherwise stick at "obstructed" until the next door move or
// a reboot. Longer than both the ~4.4s STATUS lag and OBST_STATUS_CLEAR_GUARD_MS, so the
// reply carries the current beam state and its "clear" is accepted.
static const uint32_t OBST_VERIFY_INTERVAL_MS = 6000;
// A Sec+ v2 opener is silent while idle, so probe it with GET_STATUS after this long
// without a frame, and resync if nothing arrives within the reply timeout.
static const uint32_t HEARTBEAT_INTERVAL_MS = 5 * 60 * 1000;
static const uint32_t HEARTBEAT_REPLY_TIMEOUT_MS = 2000;

static const uint32_t V1_SMART_PANEL_SYNC_TIMEOUT_MS = 5000;

/******************************* PUBLIC API FUNCTIONS **********************************/

/**
 * @brief Initializes the GDO driver.
 * @param config The configuration for the GDO driver.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the config is invalid, ESP_ERR_NO_MEM if memory allocation fails,
 * ESP_ERR_INVALID_STATE if the driver is already initialized.
*/
/**
 * @brief Puts the TX pin on the GPIO output register at the level that leaves the opener line
 * released (low when the line is driven through an inverting transistor, else high), no pulls.
 * The level is written before the output is enabled, so the pin never passes the other level.
 */
static esp_err_t gdo_tx_pin_release(gpio_num_t pin) {
    esp_err_t err = gpio_set_level(pin, g_config.invert_uart ? 0 : 1);
    if (err != ESP_OK) {
        return err;
    }
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << pin,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    return gpio_config(&io);
}

esp_err_t gdo_init(const gdo_config_t *config) {
    esp_err_t err = ESP_OK;

    if (!config || config->uart_num >= UART_NUM_MAX ||
        config->uart_tx_pin >= GPIO_NUM_MAX || config->uart_rx_pin >= GPIO_NUM_MAX) {
        return ESP_ERR_INVALID_ARG;
    }

    if (gdo_tx_queue) { // using this as a proxy for the driver being initialized
        return ESP_ERR_INVALID_STATE;
    }

    g_config = *config;

    esp_timer_create_args_t timer_args = {
        .callback = motion_detect_timer_cb,
        .arg = NULL,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "motion_detect_timer"
    };
    err = esp_timer_create(&timer_args, &motion_detect_timer);
    if (err != ESP_OK) {
        return err;
    }

    timer_args.callback = door_position_sync_timer_cb;
    timer_args.arg = NULL;
    timer_args.dispatch_method = ESP_TIMER_TASK;
    timer_args.name = "door_position_sync_timer";
    err = esp_timer_create(&timer_args, &door_position_sync_timer);
    if (err != ESP_OK) {
        return err;
    }

    if (g_config.obst_in_pin >= 0 && !g_config.obst_from_status) {
        gpio_config_t io_conf = {0};
        io_conf.intr_type = GPIO_INTR_NEGEDGE;
        io_conf.mode = GPIO_MODE_INPUT;
        io_conf.pin_bit_mask = (1ULL<<g_config.obst_in_pin);
        io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
        io_conf.pull_up_en = GPIO_PULLUP_ENABLE;
        gdo_obstruction_stats_t *obst_stats = (gdo_obstruction_stats_t*)calloc(1, sizeof(gdo_obstruction_stats_t));
        if (!obst_stats) {
            return ESP_ERR_NO_MEM;
        }

        err = gpio_install_isr_service(0);
        if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
            return err;
        }

        err = gpio_isr_handler_add(g_config.obst_in_pin, obst_isr_handler, (void*)obst_stats);
        if (err != ESP_OK) {
            return err;
        }

        err = gpio_config(&io_conf);
        if (err != ESP_OK) {
            return err;
        }

        timer_args.callback = obst_timer_cb;
        timer_args.arg = (void*)obst_stats;
        timer_args.dispatch_method = ESP_TIMER_TASK;
        timer_args.name = "obst_timer";
        err = esp_timer_create(&timer_args, &obst_timer);
        if (err != ESP_OK) {
            return err;
        }
    }

    if (g_config.obst_from_status) {
        timer_args.callback = obst_verify_timer_cb;
        timer_args.arg = NULL;
        timer_args.dispatch_method = ESP_TIMER_TASK;
        timer_args.name = "obst_verify_timer";
        err = esp_timer_create(&timer_args, &obst_verify_timer);
        if (err != ESP_OK) {
            return err;
        }
    }

    timer_args.callback = close_stop_verify_timer_cb;
    timer_args.arg = NULL;
    timer_args.dispatch_method = ESP_TIMER_TASK;
    timer_args.name = "close_stop_verify_timer";
    err = esp_timer_create(&timer_args, &close_stop_verify_timer);
    if (err != ESP_OK) {
        return err;
    }

    // Begin in secplus protocol v1 as its the easiest to detect.
    uart_config_t uart_config = {
        .baud_rate  = 1200,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_EVEN,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    // TX first: a plain GPIO output at the released level before the UART is touched. After an
    // ESP32 software restart the pin is still routed to this UART, whose reset cleared its inversion,
    // so it may be pulling the opener line until this point.
    err = gdo_tx_pin_release(g_config.uart_tx_pin);
    if (err != ESP_OK) {
        return err;
    }

    err = uart_param_config(g_config.uart_num, &uart_config);
    if (err != ESP_OK) {
        return err;
    }

    // Always set the inversion (also to none): the UART keeps it across a deinit/init on new pins.
    // TX is never inverted in the UART: a software restart resets the UART (inversion lost, TX idles
    // at 1) but keeps the GPIO matrix, which then holds the line pulled from the restart until the
    // next init (a Security+ 1.0 wall button press). TX inversion is done in the GPIO matrix below,
    // which keeps the line released through any software restart.
    uint32_t inverse_mask = UART_SIGNAL_INV_DISABLE;
    if (g_config.invert_uart && !g_config.rx_not_inverted) {
        inverse_mask = UART_SIGNAL_RXD_INV;
    }
    err = uart_set_line_inverse(g_config.uart_num, inverse_mask);
    if (err != ESP_OK) {
        return err;
    }

    // RX input only: the pin may have been a released (driven) TX pin of an earlier wiring try.
    err = gpio_set_direction(g_config.uart_rx_pin, GPIO_MODE_INPUT);
    if (err != ESP_OK) {
        return err;
    }

    err = uart_set_pin(g_config.uart_num, UART_PIN_NO_CHANGE, g_config.uart_rx_pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        return err;
    }

    // One GPIO matrix write routes the UART TX signal (idle 1) to the pin with the inversion, so the
    // pin goes from the released GPIO level straight to the released UART idle level.
    esp_rom_gpio_connect_out_signal(g_config.uart_tx_pin, UART_PERIPH_SIGNAL(g_config.uart_num, SOC_UART_PERIPH_SIGNAL_TX),
                                    g_config.invert_uart, false);

    gdo_tx_queue = xQueueCreate(16, sizeof(gdo_tx_message_t));
    if (!gdo_tx_queue) {
        return ESP_ERR_NO_MEM;
    }

    GDO_LOGI(TAG, "GDO initilized");
    return ESP_OK;
}

/**
 * @brief Stops and deletes the GDO driver and resets all state values to defaults.
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if the driver is not initialized.
*/
esp_err_t gdo_deinit(void) {
    esp_err_t err = ESP_OK;
    if (!gdo_tx_queue) { // using this as a proxy for the driver being initialized
        return ESP_ERR_INVALID_STATE;
    }

    if (gdo_main_task_handle) {
        vTaskDelete(gdo_main_task_handle);
        gdo_main_task_handle = NULL;
    }

    if (gdo_sync_task_handle) {
        vTaskDelete(gdo_sync_task_handle);
        gdo_sync_task_handle = NULL;
    }

    if (gdo_tx_queue) {
        vQueueDelete(gdo_tx_queue);
        gdo_tx_queue = NULL;
    }

    // gdo_event_queue belongs to the UART driver (created by uart_driver_install) and is freed by
    // uart_driver_delete below; deleting it here as well was a double free (local fix).

    // A running esp_timer cannot be deleted: stop each one first (local fix; stop on an idle
    // timer only returns ESP_ERR_INVALID_STATE).
    if (v1_status_timer) {
        esp_timer_stop(v1_status_timer);
        esp_timer_delete(v1_status_timer);
        v1_status_timer = NULL;
    }

    if (motion_detect_timer) {
        esp_timer_stop(motion_detect_timer);
        esp_timer_delete(motion_detect_timer);
        motion_detect_timer = NULL;
    }

    if (door_position_sync_timer) {
        esp_timer_stop(door_position_sync_timer);
        esp_timer_delete(door_position_sync_timer);
        door_position_sync_timer = NULL;
    }

    if (obst_timer) {
        esp_timer_stop(obst_timer);
        esp_timer_delete(obst_timer);
        obst_timer = NULL;
    }

    if (obst_verify_timer) {
        esp_timer_stop(obst_verify_timer);
        esp_timer_delete(obst_verify_timer);
        obst_verify_timer = NULL;
    }

    if (close_stop_verify_timer) {
        esp_timer_stop(close_stop_verify_timer);
        esp_timer_delete(close_stop_verify_timer);
        close_stop_verify_timer = NULL;
    }
    g_close_stop_verifying = false;
    g_close_reversing = false;

    g_protocol_forced = false;
    g_status.synced = false;
    g_status.protocol = (gdo_protocol_type_t)0;
    g_status.door = GDO_DOOR_STATE_UNKNOWN;
    g_status.light = GDO_LIGHT_STATE_MAX;
    g_status.lock = GDO_LOCK_STATE_MAX;
    g_status.motion = GDO_MOTION_STATE_MAX;
    g_status.motor = GDO_MOTOR_STATE_MAX;
    g_status.button = GDO_BUTTON_STATE_MAX;
    g_status.battery = GDO_BATT_STATE_UNKNOWN;
    g_status.learn = GDO_LEARN_STATE_MAX;
    g_status.paired_devices.total_remotes = GDO_PAIRED_DEVICE_COUNT_UNKNOWN;
    g_status.paired_devices.total_keypads = GDO_PAIRED_DEVICE_COUNT_UNKNOWN;
    g_status.paired_devices.total_wall_controls = GDO_PAIRED_DEVICE_COUNT_UNKNOWN;
    g_status.paired_devices.total_accessories = GDO_PAIRED_DEVICE_COUNT_UNKNOWN;
    g_status.paired_devices.total_all = GDO_PAIRED_DEVICE_COUNT_UNKNOWN;
    g_status.openings = 0;
    g_status.ttc_seconds = 0;
    g_status.open_ms = 0;
    g_status.close_ms = 0;
    g_status.door_position = -1;
    g_status.door_target = -1;

    // TX: released level as a plain GPIO output, not gpio_reset_pin (its pull-up can bias the
    // line transistor on). Stays so across a software restart until the next init.
    err = gdo_tx_pin_release(g_config.uart_tx_pin);
    if (err != ESP_OK) {
        goto done;
    }

    err = gpio_reset_pin(g_config.uart_rx_pin);
    if (err != ESP_OK) {
        goto done;
    }

    err = uart_driver_delete(g_config.uart_num);
    gdo_event_queue = NULL;

done:
    return err;
}

/**
 * @brief Starts the GDO driver and the UART.
 * @param event_callback The callback function to be called when an event occurs.
 * @param user_arg optional user argument to be passed to the callback.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if task creation fails, ESP_ERR_INVALID_STATE if the driver is not initialized.
*/
esp_err_t gdo_start(gdo_event_callback_t event_callback, void *user_arg) {
    if (!gdo_tx_queue) { // using this as a proxy for the driver being initialized
        return ESP_ERR_INVALID_STATE;
    }
    g_user_cb_arg = user_arg;

    esp_err_t err = uart_driver_install(g_config.uart_num, RX_BUFFER_SIZE, 0, 32, &gdo_event_queue, 0);
    if (err != ESP_OK) {
        return err;
    }

    uart_flush(g_config.uart_num);

    if (xTaskCreate(gdo_main_task, "gdo_main_task", 4096, NULL, 15, &gdo_main_task_handle) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    err = gdo_sync();
    if (err != ESP_OK) {
        return err;
    }

    g_event_callback = event_callback;
    GDO_LOGI(TAG, "GDO Started");
    return err;
}

/**
 * @brief Gets the current status of the GDO.
 * @param status a pointer to the status structure to be filled.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if status is NULL.
 * @note This function is performed in a critical section and should be called with caution.
*/
esp_err_t gdo_get_status(gdo_status_t *status) {
    if (!status) {
        return ESP_ERR_INVALID_ARG;
    }
    portENTER_CRITICAL(&gdo_spinlock);
    *status = g_status;
    portEXIT_CRITICAL(&gdo_spinlock);
    return ESP_OK;
}

/**
 * @brief Starts the task that syncs the state of the GDO with the controller.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if task creation fails, ESP_ERR_NOT_FINISHED if the task is already running,
 * ESP_ERR_INVALID_STATE if the driver is not started or already synced.
*/
esp_err_t gdo_sync(void) {
    if (!gdo_main_task_handle || g_status.synced) { // using this as a proxy for the driver being started
        return ESP_ERR_INVALID_STATE;
    }

    if (!gdo_sync_task_handle) {
        if (xTaskCreate(gdo_sync_task, "gdo_task", 4096, NULL, 15, &gdo_sync_task_handle) != pdPASS) {
            return ESP_ERR_NO_MEM;
        }
    } else {
        return ESP_ERR_NOT_FINISHED;
    }
    return ESP_OK;
}

/**
 * @brief Opens the door.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_door_open(void) {
    g_status.door_target = 0;

    if (g_status.door == GDO_DOOR_STATE_OPENING || g_status.door == GDO_DOOR_STATE_OPEN) {
        return ESP_OK;
    }

    if (g_status.toggle_only) {
        // If the door is stopped and the last move was opening, then the toggle command will make the door close.
        // So we need to send a toggle command to stop, then toggle again to open.
        if (g_status.door == GDO_DOOR_STATE_STOPPED && g_status.last_move_direction == GDO_DOOR_STATE_OPENING) {
            gdo_sched_cmd_args_t args = {
                .cmd = (uint32_t)GDO_DOOR_ACTION_TOGGLE,
                .door_cmd = true,
            };

            esp_err_t err = schedule_command(&args, 500 * 1000);
            if (err != ESP_OK) {
                return err;
            }

            err = schedule_command(&args, 1000 * 1000);
            if (err != ESP_OK) {
                return err;
            }
        }

        return gdo_door_toggle();
    }

    return send_door_action(GDO_DOOR_ACTION_OPEN);
}

/**
 * @brief Closes the door.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_door_close(void) {
    g_status.door_target = 10000;

    if (g_status.door == GDO_DOOR_STATE_CLOSING || g_status.door == GDO_DOOR_STATE_CLOSED) {
        return ESP_OK;
    }

    if (g_status.toggle_only) {
        return gdo_door_toggle();
    }

    return send_door_action(GDO_DOOR_ACTION_CLOSE);
}

/**
 * @brief Stops the door.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_door_stop(void) {
    if (g_status.door == GDO_DOOR_STATE_OPENING || g_status.door == GDO_DOOR_STATE_CLOSING) {
        return send_door_action(GDO_DOOR_ACTION_STOP);
    }

    return ESP_OK;
}

/**
 * @brief Toggles the door.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_door_toggle(void) {
    if (g_status.door == GDO_DOOR_STATE_OPENING || g_status.door == GDO_DOOR_STATE_CLOSING) {
        return gdo_door_stop();
    }

    return send_door_action(GDO_DOOR_ACTION_TOGGLE);
}

/**
 * @brief Moves the door to a specific target position.
 * @param target The target position to move the door to, 0-10000.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the target is out of range, ESP_ERR_NO_MEM if the queue
 * is full, ESP_ERR_INVALID_STATE if the door position or durations are unknown or the door is moving.
*/
esp_err_t gdo_door_move_to_target(uint32_t target) {
    esp_err_t err = ESP_OK;

    if (target > 10000) {
        return ESP_ERR_INVALID_ARG;
    }

    if (target == 0) {
        return gdo_door_open();
    }

    if (target == 10000) {
        return gdo_door_close();
    }

    if (g_status.door_position < 0 || g_status.close_ms == 0 || g_status.open_ms == 0 ||
        g_status.door == GDO_DOOR_STATE_OPENING || g_status.door == GDO_DOOR_STATE_CLOSING) {
        GDO_LOGW(TAG, "Unable to move to target, door position or durations are unknown or door is moving");
        return ESP_ERR_INVALID_STATE;
    }

    int delta = g_status.door_position - target;
    int abs_delta = delta < 0 ? -delta : delta;

    if ((uint32_t)abs_delta < MOVE_TO_TARGET_NEAR_THRESHOLD) {
        GDO_LOGI(TAG, "Move to target %.2f%% no-op: already within %.2f%% (current %.2f%%)",
                 target / 100.0f, MOVE_TO_TARGET_NEAR_THRESHOLD / 100.0f,
                 g_status.door_position / 100.0f);
        g_status.door_target = g_status.door_position;
        queue_event((gdo_event_t){GDO_EVENT_DOOR_POSITION_UPDATE});
        return ESP_OK;
    }

    float duration_ms;
    bool opening;
    if (delta > 0) {
        opening = true;
        duration_ms = (g_status.open_ms / 10000.f) * delta;
    } else {
        opening = false;
        duration_ms = (g_status.close_ms / 10000.f) * -delta;
    }

    if (duration_ms < MOVE_TO_TARGET_MIN_DURATION_MS) {
        GDO_LOGW(TAG, "Move to target %.2f%% rejected: duration %.0fms < min %" PRIu32
                 "ms (delta=%d, open_ms=%u, close_ms=%u). Resetting target to current "
                 "position %.2f%%.",
                 target / 100.0f, duration_ms, MOVE_TO_TARGET_MIN_DURATION_MS, delta,
                 g_status.open_ms, g_status.close_ms, g_status.door_position / 100.0f);
        // Reset the target to the current position and fire a position event so
        // the host (e.g. cover plugin) can revert any optimistic IS_OPENING /
        // IS_CLOSING state it set in anticipation of this move.
        g_status.door_target = g_status.door_position;
        queue_event((gdo_event_t){GDO_EVENT_DOOR_POSITION_UPDATE});
        return ESP_ERR_INVALID_ARG;
    }

    // Account for the toggle-only stop-then-open dance latency. gdo_door_open()
    // schedules toggles at +500 and +1000ms before motion actually starts when
    // the door is STOPPED with last_move_direction matching the requested
    // direction. The STOP must be pushed out by that same latency so the motor
    // sees the intended pulse width.
    uint32_t stop_delay_ms = (uint32_t)duration_ms + MOVE_TO_TARGET_STOP_OFFSET_MS;
    if (g_status.toggle_only && g_status.door == GDO_DOOR_STATE_STOPPED &&
        ((opening && g_status.last_move_direction == GDO_DOOR_STATE_OPENING) ||
         (!opening && g_status.last_move_direction == GDO_DOOR_STATE_CLOSING))) {
        stop_delay_ms += MOVE_TO_TARGET_TOGGLE_DANCE_MS;
    }

    GDO_LOGI(TAG, "Move to target %.2f%% from %.2f%%: %s for %.0fms, STOP scheduled at +%" PRIu32 "ms",
             target / 100.0f, g_status.door_position / 100.0f,
             opening ? "OPEN" : "CLOSE", duration_ms, stop_delay_ms);

    gdo_sched_cmd_args_t args = {
        .cmd = (uint32_t)GDO_DOOR_ACTION_STOP,
        .door_cmd = true,
    };
    err = schedule_command(&args, stop_delay_ms * 1000);
    if (err != ESP_OK) {
        return err;
    }

    if (!opening && g_status.protocol == GDO_PROTOCOL_SEC_PLUS_V2) {
        esp_timer_stop(close_stop_verify_timer);
        esp_timer_start_once(close_stop_verify_timer,
                             (uint64_t)(stop_delay_ms + MOVE_TO_TARGET_CLOSE_STOP_VERIFY_MS) * 1000);
    }

    // Route through gdo_door_open()/gdo_door_close() so toggle-only / Sec+ v1
    // openers get the stop-then-open dance for free. Both primitives set
    // door_target to 0 or 10000; we override with the partial target afterward.
    // The clamp at update_door_state() only fires when target is in the
    // *opposite* direction of motion, so the partial target is preserved
    // through the OPENING/CLOSING transition.
    err = opening ? gdo_door_open() : gdo_door_close();
    if (err == ESP_OK) {
        g_status.door_target = target;
    }
    return err;
}

/**
 * @brief Turns the light on.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_light_on(void) {
    esp_err_t err = ESP_OK;

    if (g_status.light == GDO_LIGHT_STATE_ON) {
        return err;
    }

    if (g_status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
        return gdo_v1_toggle_cmd(V1_CMD_TOGGLE_LIGHT_PRESS);
    }

    err = queue_command(GDO_CMD_LIGHT, GDO_LIGHT_ACTION_ON, 0, 0);
    if (err == ESP_OK) {
        err = get_status();
    }

    return err;
}

/**
 * @brief Turns the light off.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_light_off(void) {
    esp_err_t err = ESP_OK;

    if (g_status.light == GDO_LIGHT_STATE_OFF) {
        return err;
    }

    if (g_status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
        return gdo_v1_toggle_cmd(V1_CMD_TOGGLE_LIGHT_PRESS);
    }

    err = queue_command(GDO_CMD_LIGHT, GDO_LIGHT_ACTION_OFF, 0, 0);
    if (err == ESP_OK) {
        err = get_status();
    }

    return err;
}

/**
 * @brief Toggles the light.
 * @return ESP_OK on success, ESP_ERR_NOT_FOUND if current state is unknown,
 * ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_light_toggle(void) {
    esp_err_t err = ESP_OK;

    if (g_status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
        return gdo_v1_toggle_cmd(V1_CMD_TOGGLE_LIGHT_PRESS);
    }

    err = queue_command(GDO_CMD_LIGHT, GDO_LIGHT_ACTION_TOGGLE, 0, 0);
    if (err == ESP_OK) {
        err = get_status();
    }

    return err;
}

/**
 * @brief Locks the GDO.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_lock(void) {
    if (g_status.lock == GDO_LOCK_STATE_LOCKED) {
        return ESP_OK;
    }

    if (g_status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
        return gdo_v1_toggle_cmd(V1_CMD_TOGGLE_LOCK_PRESS);
    }

    return queue_command(GDO_CMD_LOCK, GDO_LOCK_ACTION_LOCK, 0, 0);
}

/**
 * @brief Unlocks the GDO.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_unlock(void) {
    if (g_status.lock == GDO_LOCK_STATE_UNLOCKED) {
        return ESP_OK;
    }

    if (g_status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
        return gdo_v1_toggle_cmd(V1_CMD_TOGGLE_LOCK_PRESS);
    }

    return queue_command(GDO_CMD_LOCK, GDO_LOCK_ACTION_UNLOCK, 0, 0);
}

/**
 * @brief Toggles the lock state of the GDO.
 * @return ESP_OK on success, ESP_ERR_NOT_FOUND if current state is unknown,
 * ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_lock_toggle(void) {
    if (g_status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
        return gdo_v1_toggle_cmd(V1_CMD_TOGGLE_LOCK_PRESS);
    }

    return queue_command(GDO_CMD_LOCK, GDO_LOCK_ACTION_TOGGLE, 0, 0);
}

/**
 * @brief Activates the learn mode on the GDO.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails,
 * ESP_ERR_NOT_SUPPORTED if the protocol is secplus v1.
*/
esp_err_t gdo_activate_learn(void) {
    if (g_status.protocol != GDO_PROTOCOL_SEC_PLUS_V2) {
        return ESP_ERR_NOT_SUPPORTED;
    }

    esp_err_t err = queue_command(GDO_CMD_LEARN, GDO_LEARN_ACTION_ACTIVATE, 0, 0);
    if (err == ESP_OK) {
        err = get_status();
    }

    return err;
}

/**
 * @brief Deactivates the learn mode on the GDO.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails,
 * ESP_ERR_NOT_SUPPORTED if the protocol is secplus v1.
*/
esp_err_t gdo_deactivate_learn(void) {
    if (g_status.protocol != GDO_PROTOCOL_SEC_PLUS_V2) {
        return ESP_ERR_NOT_SUPPORTED;
    }

    esp_err_t err = queue_command(GDO_CMD_LEARN, GDO_LEARN_ACTION_DEACTIVATE, 0, 0);
    if (err == ESP_OK) {
        err = get_status();
    }

    return err;
}

/**
 * @brief Clears the paired devices from the GDO.
 * @param type The type of paired devices to clear.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the type is invalid, ESP_ERR_NO_MEM if the queue is full,
 * ESP_FAIL if the encoding fails, ESP_ERR_NOT_SUPPORTED if the protocol is secplus v1.
*/
esp_err_t gdo_clear_paired_devices(gdo_paired_device_type_t type) {
    esp_err_t err = ESP_OK;

    if (g_status.protocol != GDO_PROTOCOL_SEC_PLUS_V2) {
        return ESP_ERR_NOT_SUPPORTED;
    }

    if (type >= GDO_PAIRED_DEVICE_TYPE_MAX) {
        return ESP_ERR_INVALID_ARG;
    }

    if (type == GDO_PAIRED_DEVICE_TYPE_ALL) {
        err = queue_command(GDO_CMD_CLEAR_PAIRED_DEVICES, (GDO_PAIRED_DEVICE_TYPE_REMOTE - 1), 0, 0);
        if (err != ESP_OK) {
            return err;
        }

        err = queue_command(GDO_CMD_CLEAR_PAIRED_DEVICES, (GDO_PAIRED_DEVICE_TYPE_KEYPAD - 1), 0, 0);
        if (err != ESP_OK) {
            return err;
        }

        err = queue_command(GDO_CMD_CLEAR_PAIRED_DEVICES, (GDO_PAIRED_DEVICE_TYPE_WALL_CONTROL - 1), 0, 0);
        if (err != ESP_OK) {
            return err;
        }

        err = queue_command(GDO_CMD_CLEAR_PAIRED_DEVICES, (GDO_PAIRED_DEVICE_TYPE_ACCESSORY - 1), 0, 0);
        if (err != ESP_OK) {
            return err;
        }
    } else {
        err = queue_command(GDO_CMD_CLEAR_PAIRED_DEVICES, (type - 1), 0, 0);
        if (err != ESP_OK) {
            return err;
        }
    }

    // return codes from theses do not indicate command success so skip the rc check
    get_status();
    get_paired_devices(type);
    return err;
}

/**
 * @brief Sets the Security+ V2 rolling code.
 * @param rolling_code The rolling code to set.
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if the GDO is already synced.
*/
esp_err_t gdo_set_rolling_code(uint32_t rolling_code) {
    if (g_status.synced) {
        return ESP_ERR_INVALID_STATE;
    }

    g_status.rolling_code = rolling_code;
    return ESP_OK;
}

/**
 * @brief Sets the Security+ V2 client id.
 * @param client_id The client id to set.
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if the GDO is already synced.
*/
esp_err_t gdo_set_client_id(uint32_t client_id) {
    if (g_status.synced) {
        return ESP_ERR_INVALID_STATE;
    }

    g_status.client_id = client_id;
    return ESP_OK;
}

/**
 * @brief Sets the protocol to use to communicate with the GDO.
 * @param protocol The protocol to use.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the protocol is invalid,
 * ESP_ERR_INVALID_STATE if the protocol is already set.
*/
esp_err_t gdo_set_protocol(gdo_protocol_type_t protocol) {
    if (g_status.protocol > 0 && g_status.protocol < GDO_PROTOCOL_MAX) {
        return ESP_ERR_INVALID_STATE;
    }

    if (protocol < GDO_PROTOCOL_MAX) {
        g_status.protocol = protocol;
        g_protocol_forced = protocol > 0;
        return ESP_OK;
    }
    return ESP_ERR_INVALID_ARG;
}

/**
 * @brief Sets the time the door takes to open from fully closed in milliseconds.
 * @param ms The time the door takes to open from fully closed in milliseconds.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the ms is invalid.
*/
esp_err_t gdo_set_open_duration(uint16_t ms) {
    if (ms < 1000 || ms > 65000) {
        return ESP_ERR_INVALID_ARG;
    }

    g_status.open_ms = ms;
    return ESP_OK;
}

/**
 * @brief Sets the time the door takes to close from fully open in milliseconds.
 * @param ms The time the door takes to close from fully open in milliseconds.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the ms is invalid.
*/
esp_err_t gdo_set_close_duration(uint16_t ms) {
    if (ms < 1000 || ms > 65000) {
        return ESP_ERR_INVALID_ARG;
    }

    g_status.close_ms = ms;
    return ESP_OK;
}

/**
 * @brief Sets the minimum time in milliseconds to wait between sending consecutive commands.
 * @param ms The minimum time in milliseconds.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the time is invalid.
*/
esp_err_t gdo_set_min_command_interval(uint32_t ms) {
    if (ms < 50) {
        GDO_LOGE(TAG, "Invalid minimum command interval: %" PRIu32, ms);
        return ESP_ERR_INVALID_ARG;
    }

    g_tx_delay_ms = ms;
    return ESP_OK;
}

/**
 * @brief Enables or disables the toggle only mode, may be required by openers that do not have obstruction sensors connected.
 * @param toggle_only true to enable toggle only mode, false to disable.
*/
void gdo_set_toggle_only(bool toggle_only) {
    g_status.toggle_only = toggle_only;
}

/************************************ LOCAL FUNCTIONS ************************************/

/**
 * @brief This task stated by `gdo_sync()` to sync the state of the GDO with the controller.
 * @details This task will query the GDO for the current state of the door, and device information
 * in a loop until timeout or all information is received. Once complete an event of GDO_SYNC_COMPLETE
 * is queued and The task will then delete itself. The status of the sync is stored in the g_status.synced.
*/
static void gdo_sync_task(void* arg) {
    bool synced = true;

    if (g_status.protocol != GDO_PROTOCOL_SEC_PLUS_V2) {
        uart_set_baudrate(g_config.uart_num, 1200);
        uart_set_parity(g_config.uart_num, UART_PARITY_EVEN);
        uart_flush(g_config.uart_num);
        xQueueReset(gdo_event_queue);

        if (g_protocol_forced && g_status.protocol == GDO_PROTOCOL_SEC_PLUS_V1_WITH_SMART_PANEL) {
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(V1_SMART_PANEL_SYNC_TIMEOUT_MS));
            if (g_status.door == GDO_DOOR_STATE_UNKNOWN) {
                GDO_LOGE(TAG, "Smart wall panel not detected within %" PRIu32 " ms", V1_SMART_PANEL_SYNC_TIMEOUT_MS);
                synced = false;
            } else {
                GDO_LOGI(TAG, "Smart wall panel found");
            }
            goto done;
        }

        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(2500));

        if (g_status.door == GDO_DOOR_STATE_UNKNOWN) {
            GDO_LOGW(TAG, "V1 panel not found, trying emulation");
            esp_timer_create_args_t timer_args = {
                .callback = v1_status_timer_cb,
                .arg = NULL,
                .dispatch_method = ESP_TIMER_TASK,
                .name = "v1_status_timer"
            };

            if (v1_status_timer) {
                esp_timer_stop(v1_status_timer); // a previous sync left emulation running
            }
            if (!v1_status_timer && esp_timer_create(&timer_args, &v1_status_timer) != ESP_OK) {
                GDO_LOGE(TAG, "Failed to create V1 status timer");
                v1_status_timer = NULL;
                synced = false;
                goto done;
            } else {
                uart_flush(g_config.uart_num);
                xQueueReset(gdo_event_queue);
                esp_timer_start_periodic(v1_status_timer, 250 * 1000);
            }

            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5000));

            if (g_status.door == GDO_DOOR_STATE_UNKNOWN && !g_protocol_forced) {
                GDO_LOGW(TAG, "secplus V1 panel emulation failed, trying secplus V2 panel emulation");
                esp_timer_stop(v1_status_timer);
                esp_timer_delete(v1_status_timer);
                v1_status_timer = NULL;
            } else {
                goto done;
            }
        } else {
            GDO_LOGI(TAG, "V1 panel found");
            g_status.protocol = GDO_PROTOCOL_SEC_PLUS_V1_WITH_SMART_PANEL;
            goto done;
        }
    }

    uint32_t timeout; // declared without a value: the gotos above jump over this line
    timeout = esp_timer_get_time() / 1000 + 5000;
    uint8_t sync_stage;
    sync_stage = 0;
    g_status.protocol = GDO_PROTOCOL_SEC_PLUS_V2;
    uart_set_baudrate(g_config.uart_num, 9600);
    uart_set_parity(g_config.uart_num, UART_PARITY_DISABLE);
    uart_flush(g_config.uart_num);
    xQueueReset(gdo_event_queue);

    for (;;) {
        if ((esp_timer_get_time() / 1000) > timeout) {
            synced = false;
            break;
        }

        vTaskDelay(pdMS_TO_TICKS((g_tx_delay_ms * 2 > 250) ? g_tx_delay_ms * 2 : 250));

        if (g_status.door == GDO_DOOR_STATE_UNKNOWN) {
            GDO_LOGV(TAG, "SYNC TASK: Getting status");
            get_status();
            continue;
        } else if (sync_stage < 1) {
            sync_stage = 1;
            timeout += 1000;
        }

        if (g_status.openings == 0) {
            GDO_LOGI(TAG, "SYNC TASK: Getting openings");
            get_openings();
            continue;
        } else if (sync_stage < 2) {
            sync_stage = 2;
            timeout += 1000;
        }

        if (g_status.paired_devices.total_all == GDO_PAIRED_DEVICE_COUNT_UNKNOWN) {
            GDO_LOGI(TAG, "SYNC TASK: Getting all paired devices");
            get_paired_devices(GDO_PAIRED_DEVICE_TYPE_ALL);
            continue;
        } else if (sync_stage < 3) {
            sync_stage = 3;
            timeout += 1000;
        }

        if (g_status.paired_devices.total_remotes == GDO_PAIRED_DEVICE_COUNT_UNKNOWN) {
            GDO_LOGI(TAG, "SYNC TASK: Getting remotes");
            get_paired_devices(GDO_PAIRED_DEVICE_TYPE_REMOTE);
            continue;
        } else if (sync_stage < 4) {
            sync_stage = 4;
            timeout += 1000;
        }

        if (g_status.paired_devices.total_keypads == GDO_PAIRED_DEVICE_COUNT_UNKNOWN) {
            GDO_LOGI(TAG, "SYNC TASK: Getting keypads");
            get_paired_devices(GDO_PAIRED_DEVICE_TYPE_KEYPAD);
            continue;
        } else if (sync_stage < 5) {
            sync_stage = 5;
            timeout += 1000;
        }

        if (g_status.paired_devices.total_wall_controls == GDO_PAIRED_DEVICE_COUNT_UNKNOWN) {
            GDO_LOGI(TAG, "SYNC TASK: Getting wall controls");
            get_paired_devices(GDO_PAIRED_DEVICE_TYPE_WALL_CONTROL);
            continue;
        } else if (sync_stage < 6) {
            sync_stage = 6;
            timeout += 1000;
        }

        if (g_status.paired_devices.total_accessories == GDO_PAIRED_DEVICE_COUNT_UNKNOWN) {
            GDO_LOGI(TAG, "SYNC TASK: Getting accessories");
            get_paired_devices(GDO_PAIRED_DEVICE_TYPE_ACCESSORY);
            continue;
        }

        queue_event((gdo_event_t){GDO_EVENT_PAIRED_DEVICES_UPDATE});
        break;
    }

done:
    g_status.synced = synced;

    if (synced) {
        if (g_status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
            g_status.toggle_only = true;
        }
    } else if (!g_protocol_forced) {
        g_status.protocol = (gdo_protocol_type_t)0;
    }

    queue_event((gdo_event_t){GDO_EVENT_SYNC_COMPLETE});
    gdo_sync_task_handle = NULL;
    vTaskDelete(NULL);
}

/**
 * @brief Handles the obstruction interrupt and increments the count in the stats struct.
*/
static void IRAM_ATTR obst_isr_handler(void* arg) {
    gdo_obstruction_stats_t *stats = (gdo_obstruction_stats_t*)arg;
    ++stats->count;
}

/******************************* TIMER CALLBACKS ************************************/

/**
 * @brief Runs every ~50ms and checks the count of obstruction interrupts.
 * @details 3 or more interrupts in 50ms is considered clear, 0 with the pin low is asleep,
 * and 0 with the pin high is obstructed.
 * When the obstruction state changes an event of GDO_EVENT_OBST is queued.
*/
static void obst_timer_cb(void* arg) {
    gdo_obstruction_stats_t *stats = (gdo_obstruction_stats_t*)arg;
    int64_t micros_now = esp_timer_get_time();
    gdo_obstruction_state_t obs_state = GDO_OBSTRUCTION_STATE_MAX;

    if (stats->count > 3) {
        stats->sleep_micros = 0;
        obs_state = GDO_OBSTRUCTION_STATE_CLEAR;
    } else if (stats->count == 0) {
        if (!gpio_get_level(g_config.obst_in_pin)) {
            stats->sleep_micros = micros_now;
            obs_state = GDO_OBSTRUCTION_STATE_CLEAR;
        } else if (micros_now - stats->sleep_micros > 700000) {
            obs_state = GDO_OBSTRUCTION_STATE_OBSTRUCTED;
        }
    }

    stats->count = 0;

    if (obs_state != GDO_OBSTRUCTION_STATE_MAX) {
        // update_obstruction_state() already no-ops on an unchanged state and queues
        // GDO_EVENT_OBST itself; the caller must not queue a second one (double callback).
        update_obstruction_state(obs_state);
    }
}

/**
 * @brief If we received a motion detection from the GDO it started a timer that will call this
 * after 3 seconds unless reset. This will clear the motion detected state if not reset.
*/
static void motion_detect_timer_cb(void* arg) {
    update_motion_state(GDO_MOTION_STATE_CLEAR);
}

/**
 * @brief Started when obstruction (from status) goes to obstructed. While still obstructed,
 * requests a STATUS every OBST_VERIFY_INTERVAL_MS so a desynced "obstructed" is repaired
 * even when the opener is idle and sending nothing. decode_packet applies the reply.
*/
static void obst_verify_timer_cb(void* arg) {
    if (g_status.obstruction != GDO_OBSTRUCTION_STATE_OBSTRUCTED ||
        g_status.protocol != GDO_PROTOCOL_SEC_PLUS_V2) {
        return;
    }

    GDO_LOGD(TAG, "Obstruction still set, requesting status to verify");
    get_status();
    esp_timer_start_once(obst_verify_timer, OBST_VERIFY_INTERVAL_MS * 1000);
}

/**
 * @brief Advances the door position estimate by the travel since g_door_start_moving_ms.
*/
static void integrate_door_position(void) {
    int32_t duration = (esp_timer_get_time() / 1000) - g_door_start_moving_ms;
    float direction_ms = g_status.door == GDO_DOOR_STATE_OPENING ? -g_status.open_ms : g_status.close_ms;
    float delta = (duration / direction_ms) * 10000.0f;

    g_status.door_position += delta;
    if (g_status.door_position < 0) {
        g_status.door_position = 0;
    } else if (g_status.door_position > 10000) {
        g_status.door_position = 10000;
    }

    g_door_start_moving_ms += duration;
}

/**
 * @brief For a partial-target move, clamps the estimate at the target once it is reached.
 * The motor keeps running until the scheduled STOP fires; letting the estimate sail past the
 * target is what makes a small physical overshoot look like 10%.
 * @return true if the target has been reached.
*/
static bool clamp_to_partial_target(void) {
    bool reached =
        (g_status.door == GDO_DOOR_STATE_OPENING &&
         g_status.door_target > 0 && g_status.door_position <= g_status.door_target) ||
        (g_status.door == GDO_DOOR_STATE_CLOSING &&
         g_status.door_target < 10000 && g_status.door_position >= g_status.door_target);

    if (reached) {
        // Wind the time base back by the overshoot, so a reversal of a close the opener
        // would not stop (see update_door_state) still knows how far past the target it went.
        int32_t overshoot = g_status.door_position - g_status.door_target;
        g_door_start_moving_ms -= (int32_t)((overshoot < 0 ? -overshoot : overshoot) / 10000.0f *
                                            (g_status.door == GDO_DOOR_STATE_OPENING ? g_status.open_ms : g_status.close_ms));
        g_status.door_position = g_status.door_target;
    }

    return reached;
}

/**
 * @brief Started after a partial close's STOP. If the door still reads as closing, ask the
 * opener; decode_packet() reverses the door if the reply confirms it.
*/
static void close_stop_verify_timer_cb(void* arg) {
    if (g_status.door != GDO_DOOR_STATE_CLOSING || g_status.door_target >= 10000) {
        return;
    }

    g_close_stop_verifying = true;
    get_status();
}

/**
 * @brief This timer is started when the door starts moving and will queue an event of
 * `GDO_EVENT_DOOR_POSITION_UPDATE` every 500ms until the door stops.
*/
static void door_position_sync_timer_cb(void* arg) {
    integrate_door_position();
    bool partial_target_reached = clamp_to_partial_target();

    if (g_status.door_position == 0 || g_status.door_position == 10000 || partial_target_reached) {
        esp_timer_stop(door_position_sync_timer);
    }

    queue_event((gdo_event_t){GDO_EVENT_DOOR_POSITION_UPDATE});
}

/**
 * @brief This timer is started when a command is scheduled to be sent at a specific time.
 * When the timer expires it will send the command to the GDO.
*/
static void scheduled_cmd_timer_cb(void* arg) {
    gdo_sched_cmd_args_t *args = (gdo_sched_cmd_args_t*)arg;

    if (args->door_cmd) {
        GDO_LOGI(TAG, "Scheduled door action %" PRIu32 " firing at %.2f%%",
                 args->cmd, g_status.door_position / 100.0f);
        send_door_action((gdo_door_action_t)args->cmd);
    } else {
        queue_command((gdo_command_t)args->cmd, args->nibble, args->byte1, args->byte2);
    }

    // Command timers are one-shot, delete the timer and free the args.
    esp_timer_delete(args->timer);
    free(args);
}

/**
 * @brief This timer is started when the GDO is in secplus v1 protocol and will send a status request
 * every 250ms if no wall panel is detected.
*/
static void v1_status_timer_cb(void* arg) {
    const char secplus1_cmds[] = { 0x35, 0x35, 0x35, 0x35, 0x33, 0x33, 0x53, 0x53, 0x38,
                                   0x3A, 0x3A, 0x3A, 0x39, 0x38, 0x3A, 0x38, 0x3A, 0x39, 0x3A };
    static uint8_t index = 0;
    queue_v1_command((gdo_v1_command_t)secplus1_cmds[index++]);
    if (index == 18) {
        index = 15;
    }
}

/**
 * @brief This timer is started when an event is scheduled to be sent at a specific time.
 * When the timer expires it will send the event to the main event queue.
*/
static void scheduled_event_timer_cb(void* arg) {
    gdo_sched_evt_args_t *args = (gdo_sched_evt_args_t*)arg;
    if (queue_event((gdo_event_t){args->event}) != ESP_OK) {
        GDO_LOGE(TAG, "Failed to queue scheduled event");
    }

    // Event timers are one-shot, delete the timer and free the args.
    esp_timer_delete(args->timer);
    free(arg);
}

/******************************* COMMAND FUNCTIONS ************************************/

/**
 * @brief Creates a timer to send a command at a specific time.
 * @param cmd_args A structure containing the command and arguments to send to the GDO.
 * @param time_us The time in microseconds to send the command, must be more than 50 microseconds.
*/
static esp_err_t schedule_command(gdo_sched_cmd_args_t *cmd_args, uint32_t time_us) {
    esp_err_t err = ESP_OK;
    if (!cmd_args || time_us < 50) {
        return ESP_ERR_INVALID_ARG;
    }

    /* Allocate the memory for the args and copy the data into it.
     * This is freed in the scheduled_cmd_timer_cb function.
    */
    gdo_sched_cmd_args_t *args = (gdo_sched_cmd_args_t*)malloc(sizeof(gdo_sched_cmd_args_t));
    if (!args) {
        return ESP_ERR_NO_MEM;
    }

    *args = *cmd_args;
    esp_timer_create_args_t timer_args = {
        .callback = scheduled_cmd_timer_cb,
        .arg = args,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "scheduled_cmd_timer"
    };

    err = esp_timer_create(&timer_args, &args->timer);
    if (err != ESP_OK) {
        free(args);
        return err;
    }

    err = esp_timer_start_once(args->timer, time_us);
    if (err != ESP_OK) {
        free(args);
    }

    return err;
}

/**
 * @brief Creates a timer to send an event at a specific time.
 * @param event The event to send to the main event queue.
 * @param time_us The time in microseconds to send the event, must be more than 50 microseconds.
*/
static esp_err_t schedule_event(gdo_event_type_t event, uint32_t time_us) {
    esp_err_t err = ESP_OK;
    if (time_us < 50) {
        return ESP_ERR_INVALID_ARG;
    }

    gdo_sched_evt_args_t *event_arg = (gdo_sched_evt_args_t*)malloc(sizeof(gdo_sched_evt_args_t));
    if (!event_arg) {
        return ESP_ERR_NO_MEM;
    }

    event_arg->event = event;
    esp_timer_create_args_t timer_args = {
        .callback = scheduled_event_timer_cb,
        .arg = event_arg,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "scheduled_event_timer"
    };

    err = esp_timer_create(&timer_args, &event_arg->timer);
    if (err != ESP_OK) {
        free(event_arg);
        return err;
    }

    err = esp_timer_start_once(event_arg->timer, time_us);
    if (err != ESP_OK) {
        free(event_arg);
    }

    return err;
}

/**
 * @brief Secplus V1 only has toggle commands, this function queues a press and its release together.
 * @details The release goes into the TX queue right behind the press, so no other press (light, door,
 * lock) can be sent while this button is held. The TX task spaces transmissions at least g_tx_delay_ms
 * apart, which keeps the press held for g_tx_delay_ms as before. (Upstream scheduled the release on a
 * timer, so a second press queued within g_tx_delay_ms was sent before the first release.)
 * @param cmd The press command to send to the GDO.
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if the driver is not initialized,
 * ESP_ERR_NO_MEM if the queue cannot take both press and release.
*/
static esp_err_t gdo_v1_toggle_cmd(gdo_v1_command_t cmd) {
    if (!gdo_tx_queue) {
        return ESP_ERR_INVALID_STATE;
    }
    // Both or neither: a press without its release would leave the button held.
    if (uxQueueSpacesAvailable(gdo_tx_queue) < 2) {
        return ESP_ERR_NO_MEM;
    }

    esp_err_t err = queue_v1_command(cmd);
    if (err == ESP_OK) {
        err = queue_v1_command((gdo_v1_command_t)((uint32_t)cmd + 1)); // release is always 1 higher than press
    }

    return err;
}

/**
 * @brief Wrapper for sending secplus v1 commands
 * @param command The command to send to the GDO.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full.
*/
static esp_err_t queue_v1_command(gdo_v1_command_t command) {
    return queue_command((gdo_command_t)command, 0, 0, 0);
}

/**
 * @brief Encodes and queues a command to be sent to the GDO.
 * @param command The command to send to the GDO.
 * @param nibble The nibble of the command.
 * @param byte1 The first byte of the command.
 * @param byte2 The second byte of the command.
 * @details The command is encoded into a packet and queued to be sent to the GDO.
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if the driver is not initialized,
 *  ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
static esp_err_t queue_command(gdo_command_t command, uint8_t nibble, uint8_t byte1, uint8_t byte2) {
    if (!gdo_tx_queue) {
        return ESP_ERR_INVALID_STATE;
    }

    gdo_tx_message_t message;
    message.cmd = command;
    message.sent_ms = esp_timer_get_time() / 1000;
    message.packet = (uint8_t*)malloc(19); // will be freed in the gdo_main_task
    if (!message.packet) {
        return ESP_ERR_NO_MEM;
    }

    // if we are here without a protocol defined then V1 testing failed, proceed with v2
    if (g_status.protocol == GDO_PROTOCOL_SEC_PLUS_V2) {
        uint64_t cmd = command;
        uint64_t fixed = ((cmd & ~0xff) << 24) | g_status.client_id;
        uint32_t data = (byte2 << 24) | (byte1 << 16) | (nibble << 8) | (cmd & 0xff);
        if (encode_wireline(g_status.rolling_code, fixed, data, message.packet) != 0) {
            free(message.packet);
            return ESP_FAIL;
        }

        g_status.rolling_code++;
    } else {
        *message.packet = command;
    }

    print_buffer(g_status.protocol, message.packet, true);
    if (xQueueSendToBack(gdo_tx_queue, &message, 0) == pdFALSE) {
        free(message.packet);
        return ESP_ERR_NO_MEM;
    }

    return queue_event((gdo_event_t){GDO_EVENT_TX_PENDING});
}

/**
 * @brief Transmits a packet to the GDO from the UART.
 * @param packet The packet to send to the GDO.
 * @return ESP_OK on success, other non-zero errors from the UART driver.
*/
static esp_err_t transmit_packet(uint8_t *packet) {
    esp_err_t err = ESP_OK;

    if (g_status.protocol == GDO_PROTOCOL_SEC_PLUS_V2) {
        // The packet transmission needs to start with a break, which is a low signal for approximately 13 bit times.
        // Since the UART driver does not support a break signal, we set the baud rate to 6900  and write a single
        // byte of 0x00 to simulate the break. 8 data bits + 1 start bit = ~1305us of low time, then 144us time high for the stop.
        // This is close enough to the 13 bit times required for a break.
        err = uart_set_baudrate(g_config.uart_num, 6900);
        if (err != ESP_OK) {
            return err;
        }

        uint8_t start = 0x0;
        if (uart_write_bytes(g_config.uart_num, &start, 1) < 0) {
            return ESP_FAIL;
        }

        // wait until sent then revert to 9600 baud to send the packet
        err = uart_wait_tx_done(g_config.uart_num, portMAX_DELAY);
        if (err != ESP_OK) {
            return err;
        }

        err = uart_set_baudrate(g_config.uart_num, 9600);
        if (err != ESP_OK) {
            return err;
        }

        if (uart_write_bytes(g_config.uart_num, packet, GDO_PACKET_SIZE) < 0) {
            return ESP_FAIL;
        }

        // make sure to finish this packet before returning incase there is another in the queue
        // so we don't change the baud rate in the middle of this packet
        err = uart_wait_tx_done(g_config.uart_num, portMAX_DELAY);
        if (err != ESP_OK) {
            return err;
        }

        // flush the rx buffer since it will now have the data we just sent.
        err = uart_flush_input(g_config.uart_num);
    } else { // secplus v1, just send the byte
        if (uart_write_bytes(g_config.uart_num, packet, 1) < 0) {
            return ESP_FAIL;
        }
    }

    return err;
}

/**
 * @brief Decodes a packet received from the GDO and updates the status.
 * @param packet The packet received from the GDO.
*/
static void decode_v1_packet(uint8_t *packet) {
    gdo_v1_command_t cmd = (gdo_v1_command_t)packet[0];
    uint8_t resp = packet[1];

    if (cmd == V1_CMD_QUERY_DOOR_STATUS) {
        gdo_door_state_t door_state = GDO_DOOR_STATE_UNKNOWN;
        uint8_t val = resp & 0x7;

        if (val == 0x2) {
            door_state = GDO_DOOR_STATE_OPEN;
        } else if (val == 0x5) {
            door_state = GDO_DOOR_STATE_CLOSED;
        } else if (val == 0x0 || val == 0x6) {
            door_state = GDO_DOOR_STATE_STOPPED;
        } else if (val == 0x1) {
            door_state = GDO_DOOR_STATE_OPENING;
        } else if (val == 0x4) {
            door_state = GDO_DOOR_STATE_CLOSING;
        }
        update_door_state(door_state);
    } else if (cmd == V1_CMD_QUERY_DOOR_STATUS_0x37) {
        queue_v1_command(V1_CMD_QUERY_OTHER_STATUS);
    } else if (cmd == V1_CMD_QUERY_OTHER_STATUS) {
        update_light_state((gdo_light_state_t)((resp >> 2) & 1));
        update_lock_state((gdo_lock_state_t)((~resp >> 3) & 1));
    } else if (cmd == V1_CMD_OBSTRUCTION) {
        g_status.obst_raw = (int16_t)resp;
        update_obstruction_state((resp & V1_OBST_BIT_OBSTRUCTED) ? GDO_OBSTRUCTION_STATE_OBSTRUCTED
                                                                 : GDO_OBSTRUCTION_STATE_CLEAR);
    } else if (cmd == V1_CMD_TOGGLE_DOOR_PRESS) {
        update_button_state(GDO_BUTTON_STATE_PRESSED);
    } else if (cmd == V1_CMD_TOGGLE_DOOR_RELEASE ) {
        update_button_state(GDO_BUTTON_STATE_RELEASED);
    } else {
        GDO_LOGD(TAG, "Unhandled command: %02x, resp: %02x", cmd, resp);
    }
}

/**
 * @brief Decodes a packet received from the GDO and updates the status.
 * @param packet The packet received from the GDO.
 * @return true if the packet was a valid frame sent by another device on the bus.
*/
static bool decode_packet(uint8_t *packet) {
    uint32_t rolling = 0;
    uint64_t fixed = 0;
    uint32_t data = 0;
    uint32_t time_now = esp_timer_get_time() / 1000;

    // Anchor for the STATUS stale-clear guard: the last time obstruction state was settled
    // by a *status-class* signal (STATUS bit or PAIR_3_RESP).
    static uint32_t last_obstruction_time = 0;
    // Anchor for the OBST_1 edge debounce. Deliberately separate from last_obstruction_time:
    // STATUS frames arrive continuously and unrelated to beam edges, so anchoring the edge
    // debounce to them lets a routine STATUS clear swallow a genuine break edge that happens
    // to land within OBST_EDGE_DEBOUNCE_MS of it, inverting the toggle phase. Only real
    // obstruction *edges* stamp this: an OBST_1 toggle, or an authoritative 0x0e/0x09 (whose
    // trailing clear-edge OBST_1 ~471ms later must still be suppressed).
    static uint32_t last_obst_edge_time = 0;
    // Set once the opener has confirmed a *sustained* obstruction (PAIR_3_RESP 0x0e or a
    // STATUS obstructed bit). While set, OBST_1 repeats are ignored and the clear is taken
    // from PAIR_3_RESP 0x09 / the STATUS bit rather than from an OBST_1 toggle.
    static bool obst_confirmed = false;
    // Armed by an authoritative PAIR_3_RESP 0x09 clear; consumed by the single trailing
    // clear-edge OBST_1 that follows it. One-shot and time-bounded (see
    // OBST_TRAILING_EDGE_WINDOW_MS) so it cannot swallow a later genuine obstruction.
    static bool obst_trailing_edge_pending = false;

    if (decode_wireline(packet, &rolling, &fixed, &data) != 0) {
        GDO_LOGD(TAG, "Failed to decode wireline frame; dropping");
        return false;
    }

    data &= ~0xf000;

    if ((fixed & 0xFFFFFFFF) == g_status.client_id) { // my commands
        GDO_LOGE(TAG, "received mine: rolling=%07" PRIx32 " fixed=%010" PRIx64 " data=%08" PRIx32, rolling, fixed, data);
        return false;
    } else {
        GDO_LOGI(TAG, "received rolling=%07" PRIx32 " fixed=%010" PRIx64 " data=%08" PRIx32, rolling, fixed, data);
    }

    gdo_command_t cmd = (gdo_command_t)(((fixed >> 24) & 0xf00) | (data & 0xff));
    uint8_t nibble = (data >> 8) & 0xff;
    uint8_t byte1 = (data >> 16) & 0xff;
    uint8_t byte2 = (data >> 24) & 0xff;

    GDO_LOGI(TAG, "cmd=%03x (%s) byte2=%02x byte1=%02x nibble=%01x", cmd, cmd_to_string(cmd), byte2, byte1, nibble);

    if (cmd == GDO_CMD_STATUS) {
        if (g_close_stop_verifying && nibble == GDO_DOOR_STATE_CLOSING && g_status.door_target < 10000) {
            GDO_LOGW(TAG, "Opener ignored STOP while closing; reversing to stop at %.2f%% on the way up",
                     g_status.door_target / 100.0f);
            g_close_reversing = true;
            send_door_action(g_status.toggle_only ? GDO_DOOR_ACTION_TOGGLE : GDO_DOOR_ACTION_OPEN);
        }
        g_close_stop_verifying = false;
        update_door_state((gdo_door_state_t)nibble);
        update_light_state((gdo_light_state_t)((byte2 >> 1) & 1));
        update_lock_state((gdo_lock_state_t)(byte2 & 1));
        update_learn_state((gdo_learn_state_t)((byte2 >> 5) & 1));
        if (g_config.obst_from_status) {
            // The STATUS obstruction bit (active-low: 1 = clear) lags the beam by ~4.4s
            // (issue #28), so it is a backstop, not a fast path. Trust "obstructed"
            // immediately (fail-safe). Only accept "clear" once a sustained obstruction
            // has been confirmed, on the first frame after boot, or once enough time has
            // passed that the bit is no longer racing a fresh OBST_1 trip -- that last
            // case lets a stale bit repair a desynced state without cancelling a real trip.
            gdo_obstruction_state_t status_obst = (gdo_obstruction_state_t)((byte1 >> 6) & 1);
            if (status_obst == GDO_OBSTRUCTION_STATE_OBSTRUCTED) {
                obst_confirmed = true;
                last_obstruction_time = time_now;
                update_obstruction_state(GDO_OBSTRUCTION_STATE_OBSTRUCTED);
            } else if (obst_confirmed ||
                       g_status.obstruction == GDO_OBSTRUCTION_STATE_MAX ||
                       time_now - last_obstruction_time > OBST_STATUS_CLEAR_GUARD_MS) {
                obst_confirmed = false;
                last_obstruction_time = time_now;
                update_obstruction_state(GDO_OBSTRUCTION_STATE_CLEAR);
            }
        }
    } else if (cmd == GDO_CMD_LIGHT) {
        handle_light_action((gdo_light_action_t)nibble);
    } else if (cmd == GDO_CMD_DOOR_ACTION) {
        update_button_state((gdo_button_state_t)((byte1 & 1) == 1) ?
                             GDO_BUTTON_STATE_PRESSED : GDO_BUTTON_STATE_RELEASED);
    } else if (cmd == GDO_CMD_MOTION) {
        update_motion_state(GDO_MOTION_STATE_DETECTED);
    } else if (cmd == GDO_CMD_OPENINGS) {
        update_openings(nibble, ((byte1 << 8) | byte2));
    } else if (cmd == GDO_CMD_SET_TTC) {
        update_ttc((byte1 << 8) | byte2);
    } else if (cmd == GDO_CMD_PAIRED_DEVICES) {
        update_paired_devices((gdo_paired_device_type_t)nibble, byte2);
    } else if (cmd == GDO_CMD_BATTERY_STATUS) {
        update_battery_state((gdo_battery_state_t)byte1);
    } else if (cmd == GDO_CMD_OBST_1) {
        /*
         * OBST_1 fires on both the trip and the clear edge with identical payload, and is
         * the only signal for brief/intermittent obstructions -- the STATUS bit and
         * PAIR_3_RESP only track *continuous* obstruction (issue #28) -- so we toggle on it.
         * Guarded three ways: OBST_EDGE_DEBOUNCE_MS collapses the ~74ms retransmit; a
         * one-shot flag absorbs the clear edge trailing an authoritative 0x09 (so it cannot
         * re-assert obstructed); and once a sustained obstruction is confirmed we stop
         * toggling entirely -- the clear then comes from 0x09/STATUS, not an OBST_1.
         */
        if (g_config.obst_from_status && obst_trailing_edge_pending &&
            time_now - last_obst_edge_time < OBST_TRAILING_EDGE_WINDOW_MS) {
            // The clear edge for an obstruction already cleared by 0x09. Absorb it once,
            // and re-anchor the debounce so this edge's own ~74ms retransmits fall inside
            // it -- otherwise the retransmit would fall through and toggle obstructed back on.
            obst_trailing_edge_pending = false;
            last_obst_edge_time = time_now;
        } else if (g_config.obst_from_status && !obst_confirmed &&
            time_now - last_obst_edge_time > OBST_EDGE_DEBOUNCE_MS) {
            obst_trailing_edge_pending = false;
            update_obstruction_state(g_status.obstruction == GDO_OBSTRUCTION_STATE_OBSTRUCTED ?
                                     GDO_OBSTRUCTION_STATE_CLEAR : GDO_OBSTRUCTION_STATE_OBSTRUCTED);
            last_obst_edge_time = time_now;
            // Also arm the STATUS stale-clear guard: the STATUS bit trails the beam by
            // ~4.4s, so without this a stale "clear" bit would cancel a fresh OBST_1 trip.
            last_obstruction_time = time_now;
        }
    } else if (g_config.obst_from_status && cmd == GDO_CMD_PAIR_3_RESP) {
        /*
         * The opener's explicit confirmed-obstruction edge markers for a *sustained*
         * obstruction, ~3.7s after the physical edge (issue #28). Authoritative: they also
         * repair an OBST_1 toggle desync. The 0x09 clear branch was previously dropped,
         * which left long obstructions with no explicit clear -- the root of issue #27.
         */
        if (byte1 == 0x0e) {
            GDO_LOGI(TAG, "Long duration obstruction detected");
            obst_confirmed = true;
            last_obstruction_time = time_now;
            last_obst_edge_time = time_now;
            update_obstruction_state(GDO_OBSTRUCTION_STATE_OBSTRUCTED);
        } else if (byte1 == 0x09) {
            GDO_LOGI(TAG, "Long duration obstruction cleared");
            obst_confirmed = false;
            last_obstruction_time = time_now;
            // Anchor and arm the one-shot suppression of the physical clear edge that
            // trails this marker (bench-measured 471ms and 734ms), so it cannot toggle
            // obstructed straight back on.
            last_obst_edge_time = time_now;
            obst_trailing_edge_pending = true;
            update_obstruction_state(GDO_OBSTRUCTION_STATE_CLEAR);
        }
    } else {
        GDO_LOGD(TAG, "Unhandled command: %03x (%s)", cmd, cmd_to_string(cmd));
    }

    return true;
}

/**
 * @brief Main task that handles all the events from the UART and other tasks.
*/
static void gdo_main_task(void* arg) {
    uint8_t rx_buffer[RX_BUFFER_SIZE * 2]; // double the size to prevent overflow
    uint16_t rx_buf_index = 0;
    uint8_t rx_pending = 0;
    gdo_tx_message_t tx_message = {};
    gdo_event_t event = {};
    gdo_cb_event_t cb_event = GDO_CB_EVENT_MAX;
    esp_err_t err = ESP_OK;
    uint32_t last_tx_time = 0;
    // Set when the Sec+ v2 RX stream was flushed to realign it after a framing error.
    bool fetch_status = false;
    uint32_t last_status_ms = 0;
    uint32_t last_rx_ms = esp_timer_get_time() / 1000;
    bool heartbeat_pending = false;
    uint32_t heartbeat_ms = 0;

    for (;;) {
        // The flush may have dropped a frame; the opener normally retransmits it, but ask
        // for status in case it didn't. Rate-limited since each request spends a rolling
        // code, and skipped before sync since the sync task is already querying the opener.
        if (fetch_status) {
            fetch_status = false;
            uint32_t now = esp_timer_get_time() / 1000;
            if (g_status.synced && now - last_status_ms >= RX_RESYNC_STATUS_INTERVAL_MS) {
                GDO_LOGW(TAG, "RX stream misaligned, flushed and requesting status");
                err = get_status();
                if (err == ESP_OK) {
                    last_status_ms = now;
                } else {
                    GDO_LOGE(TAG, "Failed to request status after RX resync: %s", esp_err_to_name(err));
                }
            }
        }

        TickType_t wait = portMAX_DELAY;
        if (g_status.synced && g_status.protocol == GDO_PROTOCOL_SEC_PLUS_V2) {
            uint32_t now = esp_timer_get_time() / 1000;
            if (!heartbeat_pending && now - last_rx_ms >= HEARTBEAT_INTERVAL_MS) {
                GDO_LOGI(TAG, "Opener idle for %" PRIu32 "s, requesting status", (now - last_rx_ms) / 1000);
                heartbeat_pending = true;
                heartbeat_ms = now;
                err = get_status();
                if (err != ESP_OK) {
                    GDO_LOGE(TAG, "Failed to request heartbeat status: %s", esp_err_to_name(err));
                }
            }

            if (heartbeat_pending && now - heartbeat_ms >= HEARTBEAT_REPLY_TIMEOUT_MS) {
                GDO_LOGE(TAG, "No reply from the opener, resyncing");
                heartbeat_pending = false;
                // Breaks from a floating line are never followed by data, so this would
                // otherwise stay non-zero and hold every sync command in the collision check.
                rx_pending = 0;
                g_status.synced = false;
                g_status.door = GDO_DOOR_STATE_UNKNOWN;
                g_status.openings = 0;
                memset(&g_status.paired_devices, GDO_PAIRED_DEVICE_COUNT_UNKNOWN, sizeof(g_status.paired_devices));
                err = gdo_sync();
                if (err != ESP_OK) {
                    GDO_LOGE(TAG, "Failed to start resync: %s", esp_err_to_name(err));
                }
            } else {
                uint32_t due = heartbeat_pending ? heartbeat_ms + HEARTBEAT_REPLY_TIMEOUT_MS
                                                 : last_rx_ms + HEARTBEAT_INTERVAL_MS;
                // Absolute deadlines, since a disconnected line reads as busy and the probe's
                // 150ms collision retries keep the queue from ever going quiet. +1 so a
                // sub-tick remainder doesn't spin on a zero timeout.
                wait = pdMS_TO_TICKS(due - now) + 1;
            }
        }

        if (xQueueReceive(gdo_event_queue, (void*)&event, wait)) {
            cb_event = GDO_CB_EVENT_MAX;

            switch ((int)event.gdo_event) {
            case UART_BREAK:
                // All messages from the GDO start with a break if using V2 protocol.
                if (g_status.protocol == GDO_PROTOCOL_SEC_PLUS_V2) {
                    ++rx_pending;
                }
                break;
            case UART_DATA: {
                uint16_t rx_packet_size = event.uart_event.size;
                if (!g_status.protocol) {
                    if (rx_packet_size == 2) {
                        GDO_LOGD(TAG, "Received 2 bytes, using protocol V1");
                        g_status.protocol = GDO_PROTOCOL_SEC_PLUS_V1;
                    } else if (rx_packet_size == 20 || rx_packet_size == 19 || rx_pending) {
                        GDO_LOGD(TAG, "Received %u bytes, using protocol V2", rx_packet_size);
                        g_status.protocol = GDO_PROTOCOL_SEC_PLUS_V2;
                    } else {
                        GDO_LOGD(TAG, "Received %u bytes, unknown protocol", rx_packet_size);
                        uart_flush(g_config.uart_num);
                    }
                }

                if (g_status.protocol == GDO_PROTOCOL_SEC_PLUS_V2) {
                    if (!rx_pending) {
                        // got a packet without a break first?
                        GDO_LOGI(TAG, "Unexpected data; received %u bytes, %s", rx_packet_size,
                                 rx_packet_size >= GDO_PACKET_SIZE ? "processing" : "ignoring");
                        if (rx_packet_size >= GDO_PACKET_SIZE) {
                            // If we have a usable packet then we should process it incase we just missed the break.
                            rx_pending++;
                        }
                    }

                    if (rx_packet_size < GDO_PACKET_SIZE) {
                        GDO_LOGW(TAG, "Ignoring RX packet size %u, pending: %u", rx_packet_size, rx_pending);
                        uart_read_bytes(g_config.uart_num, rx_buffer, rx_packet_size, 0);
                        if (rx_pending) {
                            --rx_pending;
                        }
                        break;
                    }

                    if (rx_packet_size > GDO_PACKET_SIZE) {
                        GDO_LOGW(TAG, "Oversized packet received: %u bytes, messages pending: %u", rx_packet_size, rx_pending);
                        // Sometimes the break is interperated as a 0 byte and added to the packet
                        // So lets just dump the first byte(s) until we have our packet size.
                        while (rx_packet_size > GDO_PACKET_SIZE) {
                            if (uart_read_bytes(g_config.uart_num, rx_buffer, 1, 0) < 0) {
                                GDO_LOGI(TAG, "RX buffer read error, flushing");
                                uart_flush(g_config.uart_num);
                                rx_pending = 0;
                                break;
                            }

                            --rx_packet_size;
                        }
                    }

                    while(rx_pending) {
                        int bytes_read = uart_read_bytes(g_config.uart_num, rx_buffer, GDO_PACKET_SIZE, 0);
                        if (bytes_read == GDO_PACKET_SIZE) {
                            // check for the GDO packet start (0x55 0x01 0x00)
                            if (memcmp(rx_buffer, "\x55\x01\x00", 3) != 0) {
                                GDO_LOGE(TAG, "RX data signature error: 0x%02x%02x%02x", rx_buffer[0], rx_buffer[1], rx_buffer[2]);
                                // Every later read would straddle two frames; flush to land the
                                // next one on a frame boundary.
                                uart_flush_input(g_config.uart_num);
                                rx_pending = 0;
                                fetch_status = true;
                                break;
                            }

                            print_buffer(g_status.protocol, rx_buffer, false);
                            if (decode_packet(rx_buffer)) {
                                last_rx_ms = esp_timer_get_time() / 1000;
                                heartbeat_pending = false;
                            }
                        } else if (bytes_read > 0) {
                            // Consumed part of a frame, so the next read would start mid-frame.
                            GDO_LOGE(TAG, "RX short read, %d bytes, %u pending messages.", bytes_read, rx_pending);
                            uart_flush_input(g_config.uart_num);
                            rx_pending = 0;
                            fetch_status = true;
                            break;
                        } else {
                            // Nothing buffered, so the stream is still aligned. rx_pending over-counts
                            // when line noise produces extra breaks, or when transmit_packet() flushed
                            // bytes whose UART events are still queued.
                            GDO_LOGD(TAG, "RX buffer empty, %u pending messages.", rx_pending);
                        }
                        --rx_pending;
                    }
                } else if (g_status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
                    GDO_LOGV(TAG, "RX Secplus V1 data packet; %u bytes", rx_packet_size);
                    int bytes_read = uart_read_bytes(g_config.uart_num, rx_buffer + rx_buf_index, rx_packet_size, 0);
                    if (bytes_read < 0) {
                        GDO_LOGE(TAG, "RX buffer read error");
                        rx_buf_index = 0;
                        break;
                    }

                    rx_buf_index += bytes_read;
                    uint8_t i = 0;
                    while (i < rx_buf_index) {
                        uint8_t pkt[2] = {rx_buffer[i], 0};
                        if (pkt[0] <= V1_CMD_MIN || pkt[0] >= V1_CMD_MAX) {
                            i++;
                            continue;
                        }

                        if (pkt[0] > V1_CMD_TOGGLE_MAX) { // Process command with response (two byte)
                            if (i + 1 < rx_buf_index) {
                                pkt[1] = rx_buffer[++i];
                            } else { // Incomplete packet, stop here and wait for more data
                                break;
                            }
                        }

                        i++;
                        print_buffer(g_status.protocol, pkt, false);
                        decode_v1_packet(pkt);
                    }

                    if (i < rx_buf_index) { // There are still unprocessed bytes in the buffer
                        memmove(rx_buffer, &rx_buffer[i], rx_buf_index - i);
                        rx_buf_index -= i;
                    } else {
                        rx_buf_index = 0;
                    }
                }

                break;
            }
            case UART_PARITY_ERR:
                GDO_LOGD(TAG, "Parity error, check wiring?");
                uart_flush_input(g_config.uart_num);
                rx_buf_index = 0;
                break;
            case UART_BUFFER_FULL:
                GDO_LOGE(TAG, "RX buffer full, flushing.");
                uart_flush_input(g_config.uart_num);
                xQueueReset(gdo_event_queue);
                rx_buf_index = 0;
                break;
            case UART_FIFO_OVF:
                GDO_LOGE(TAG, "RX FIFO overflow, flushing.");
                uart_flush_input(g_config.uart_num);
                rx_buf_index = 0;
                xQueueReset(gdo_event_queue);
                break;
            case GDO_EVENT_TX_PENDING: {
                uint32_t now = esp_timer_get_time() / 1000;
                if (now - last_tx_time < g_tx_delay_ms) {
                    GDO_LOGD(TAG, "TX pending, waiting, %" PRIu32 "ms since last TX", now - last_tx_time);
                    err = schedule_event(GDO_EVENT_TX_PENDING,(g_tx_delay_ms - (now - last_tx_time)) * 1000);
                    if (err != ESP_OK) {
                        GDO_LOGE(TAG, "Failed to schedule TX pending event, %s", esp_err_to_name(err));
                    }
                    break;
                }

                if (rx_pending || gpio_get_level(g_config.uart_rx_pin)) {
                    // If not synced yet just delete the message as the sync loop will resend it
                    if (!g_status.synced) {
                        xQueueReceive(gdo_tx_queue, &tx_message, 0);
                        free(tx_message.packet);
                        break;
                    }

                    GDO_LOGD(TAG, "Collision detected, requeuing command");
                    // Wait 150ms for the collision to clear
                    if (schedule_event(GDO_EVENT_TX_PENDING, 150 * 1000) != ESP_OK) {
                        GDO_LOGE(TAG, "Failed to requeue command");
                    }
                    break;
                }

                err = ESP_OK;
                if (xQueueReceive(gdo_tx_queue, &tx_message, 0) == pdTRUE) {
                    if (now - tx_message.sent_ms > 3000) {
                        err = ESP_ERR_TIMEOUT;
                    } else {
                        uint8_t retry_count = 2;
                        do {
                            err = transmit_packet(tx_message.packet);
                        } while (err != ESP_OK && --retry_count);
                    }

                    free(tx_message.packet);
                } else {
                    GDO_LOGE(TAG, "TX queue empty, no message to send.");
                    err = ESP_ERR_INVALID_ARG;
                }

                if (err != ESP_OK) {
                    GDO_LOGE(TAG, "Failed to TX message: %s - %s", g_status.protocol == GDO_PROTOCOL_SEC_PLUS_V2 ?
                             cmd_to_string(tx_message.cmd) : v1_cmd_to_string((gdo_v1_command_t)tx_message.cmd), esp_err_to_name(err));
                    // TODO: send message to app about the failure
                } else {
                    GDO_LOGD(TAG, "Sent command: %s", g_status.protocol == GDO_PROTOCOL_SEC_PLUS_V2 ?
                             cmd_to_string(tx_message.cmd) : v1_cmd_to_string((gdo_v1_command_t)tx_message.cmd));
                    last_tx_time = esp_timer_get_time() / 1000;
                }

                break;
            }
            case GDO_EVENT_SYNC_COMPLETE:
                cb_event = GDO_CB_EVENT_SYNCED;
                break;
            case GDO_EVENT_OBST:
                cb_event = GDO_CB_EVENT_OBSTRUCTION;
                break;
            case GDO_EVENT_DOOR_POSITION_UPDATE:
                cb_event = GDO_CB_EVENT_DOOR_POSITION;
                break;
            case GDO_EVENT_LIGHT_UPDATE:
                cb_event = GDO_CB_EVENT_LIGHT;
                break;
            case GDO_EVENT_LOCK_UPDATE:
                cb_event = GDO_CB_EVENT_LOCK;
                break;
            case GDO_EVENT_MOTOR_UPDATE:
                cb_event = GDO_CB_EVENT_MOTOR;
                break;
            case GDO_EVENT_BUTTON_UPDATE:
                cb_event = GDO_CB_EVENT_BUTTON;
                break;
            case GDO_EVENT_BATTERY_UPDATE:
                cb_event = GDO_CB_EVENT_BATTERY;
                break;
            case GDO_EVENT_LEARN_UPDATE:
                cb_event = GDO_CB_EVENT_LEARN;
                break;
            case GDO_EVENT_OPENINGS_UPDATE:
                cb_event = GDO_CB_EVENT_OPENINGS;
                break;
            case GDO_EVENT_MOTION_UPDATE:
                cb_event = GDO_CB_EVENT_MOTION;
                break;
            case GDO_EVENT_TTC_UPDATE:
                cb_event = GDO_CB_EVENT_TTC;
                break;
            case GDO_EVENT_PAIRED_DEVICES_UPDATE:
                cb_event = GDO_CB_EVENT_PAIRED_DEVICES;
                break;
            case GDO_EVENT_DOOR_OPEN_DURATION_MEASUREMENT:
                cb_event = GDO_CB_EVENT_OPEN_DURATION_MEASUREMENT;
                break;
            case GDO_EVENT_DOOR_CLOSE_DURATION_MEASUREMENT:
                cb_event = GDO_CB_EVENT_CLOSE_DURATION_MEASUREMENT;
                break;
            default:
                GDO_LOGD(TAG, "Unhandled gdo event: %d", event.gdo_event);
                break;
            }

            if (cb_event < GDO_CB_EVENT_MAX && g_event_callback) {
                g_event_callback(&g_status, cb_event, g_user_cb_arg);
            }
        }
    }

    vTaskDelete(NULL);
}

/******************************* STATUS FUNCTIONS ************************************/

static void update_door_state(const gdo_door_state_t door_state) {
    static int64_t start_opening;
    static int64_t start_closing;

    if (door_state >= GDO_DOOR_STATE_MAX) {
        GDO_LOGE(TAG, "Invalid door state %d; requesting status", door_state);
        get_status();
        return;
    }

    if (door_state == g_status.door) {
        return;
    }

    bool was_door_unknown = g_status.door == GDO_DOOR_STATE_UNKNOWN;

    GDO_LOGD(TAG, "Door state: %s", gdo_door_state_to_string(door_state));

    bool close_reversed = g_close_reversing && door_state == GDO_DOOR_STATE_OPENING;
    g_close_reversing = false;
    if (door_state != GDO_DOOR_STATE_CLOSING) {
        esp_timer_stop(close_stop_verify_timer);
        g_close_stop_verifying = false;
    }

    if (!g_status.open_ms) {
        if (door_state == GDO_DOOR_STATE_OPENING && g_status.door == GDO_DOOR_STATE_CLOSED) {
            start_opening = esp_timer_get_time();
        }
        if (door_state == GDO_DOOR_STATE_OPEN && g_status.door == GDO_DOOR_STATE_OPENING && start_opening != 0) {
            g_status.open_ms = (uint16_t)((esp_timer_get_time() - start_opening) / 1000ULL);
            GDO_LOGV(TAG, "Open time: %u", g_status.open_ms);
            queue_event((gdo_event_t){GDO_EVENT_DOOR_OPEN_DURATION_MEASUREMENT});
        }
        if (door_state == GDO_DOOR_STATE_STOPPED) {
            start_opening = -1;
        }
    }

    if (!g_status.close_ms) {
        if (door_state == GDO_DOOR_STATE_CLOSING && g_status.door == GDO_DOOR_STATE_OPEN) {
            start_closing = esp_timer_get_time();
        }
        if (door_state == GDO_DOOR_STATE_CLOSED && g_status.door == GDO_DOOR_STATE_CLOSING && start_closing != 0) {
            g_status.close_ms = (uint16_t)((esp_timer_get_time() - start_closing) / 1000ULL);
            GDO_LOGV(TAG, "Close time: %u", g_status.close_ms);
            queue_event((gdo_event_t){GDO_EVENT_DOOR_CLOSE_DURATION_MEASUREMENT});
        }
        if (door_state == GDO_DOOR_STATE_STOPPED) {
            start_closing = -1;
        }
    }

    if (door_state == GDO_DOOR_STATE_OPENING || door_state == GDO_DOOR_STATE_CLOSING) {
        update_motor_state(GDO_MOTOR_STATE_ON);
        if (g_status.door_position >= 0 && g_status.close_ms > 0 && g_status.open_ms > 0) {
            if (g_door_start_moving_ms) { // reversed without stopping first
                integrate_door_position();
            }
            g_door_start_moving_ms = (uint32_t)(esp_timer_get_time() / 1000);
            esp_timer_stop(door_position_sync_timer);
            if (esp_timer_start_periodic(door_position_sync_timer, 500 * 1000) != ESP_OK) {
                GDO_LOGE(TAG, "Failed to start door position sync timer");
            }
        }

        if (door_state == GDO_DOOR_STATE_OPENING && g_status.door_target >= g_status.door_position) {
            g_status.door_target = 0;
        } else if (door_state == GDO_DOOR_STATE_CLOSING && g_status.door_target <= g_status.door_position) {
            g_status.door_target = 10000;
        }

        if (close_reversed && g_status.door_target > 0 && g_status.door_target < g_status.door_position) {
            uint32_t up_ms = (uint32_t)((g_status.door_position - g_status.door_target) / 10000.0f * g_status.open_ms);
            uint32_t stop_delay_ms = up_ms > MOVE_TO_TARGET_STOP_LATENCY_MS ? up_ms - MOVE_TO_TARGET_STOP_LATENCY_MS : 1;
            GDO_LOGI(TAG, "Reversed at %.2f%%: STOP scheduled at +%" PRIu32 "ms",
                     g_status.door_position / 100.0f, stop_delay_ms);
            gdo_sched_cmd_args_t args = {
                .cmd = (uint32_t)GDO_DOOR_ACTION_STOP,
                .door_cmd = true,
            };
            if (schedule_command(&args, stop_delay_ms * 1000) != ESP_OK) {
                GDO_LOGE(TAG, "Failed to schedule STOP after reversing");
            }
        }

        g_status.last_move_direction = door_state;
    } else {
        esp_timer_stop(door_position_sync_timer);

        if (door_state == GDO_DOOR_STATE_STOPPED) {
            if (g_status.door_position < 0) {
                GDO_LOGW(TAG, "Unknown door position");
            } else if (g_door_start_moving_ms) { // count the travel since the last 500ms tick
                integrate_door_position();
                clamp_to_partial_target();
            }
        } else if (door_state == GDO_DOOR_STATE_OPEN) {
            g_status.door_position = 0;
        } else if (door_state == GDO_DOOR_STATE_CLOSED) {
            g_status.door_position = 10000;
            if (g_status.protocol == GDO_PROTOCOL_SEC_PLUS_V2) {
                gdo_sched_cmd_args_t args = {
                    .cmd = (uint32_t)GDO_CMD_GET_OPENINGS,
                };
                esp_err_t err = schedule_command(&args, 250 * 1000);
                if (err != ESP_OK) {
                    GDO_LOGE(TAG, "Failed to schedule openings refresh: %s", esp_err_to_name(err));
                }
            }
        } else {
            GDO_LOGE(TAG, "Unknown door state: %d", door_state);
            get_status();
            return;
        }

        g_door_start_moving_ms = 0;
        update_motor_state(GDO_MOTOR_STATE_OFF);
        g_status.door_target = g_status.door_position;
    }

    g_status.door = door_state;

    if (was_door_unknown && g_status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
        if (gdo_sync_task_handle) {
            xTaskNotifyGive(gdo_sync_task_handle);
        } else if (g_protocol_forced &&
                   g_status.protocol == GDO_PROTOCOL_SEC_PLUS_V1_WITH_SMART_PANEL &&
                   !g_status.synced) {
            // The panel came up after the sync task gave up, and nothing else retries
            GDO_LOGI(TAG, "Smart wall panel found after sync timeout");
            g_status.synced = true;
            g_status.toggle_only = true;
            queue_event((gdo_event_t){GDO_EVENT_SYNC_COMPLETE});
        }
    }

    queue_event((gdo_event_t){GDO_EVENT_DOOR_POSITION_UPDATE});
}

/**
 * @brief Gets the total number of paired devices with the GDO for the specified type.
 * @param type The type of paired devices to get the total for.
*/
static void get_paired_devices(gdo_paired_device_type_t type) {
    if (type >= GDO_PAIRED_DEVICE_TYPE_MAX) {
        GDO_LOGE(TAG, "Invalid paired device type");
        return;
    }

    queue_command(GDO_CMD_GET_PAIRED_DEVICES, type, 0, 0);
}

/************************************ INLINE UTILITIES **********************************/

/**
 * @brief Gets the current status of the GDO.
*/
inline static esp_err_t get_status() {
    // Security+ 1.0 has no status request: the wall panel (or the emulation timer) polls
    // status. Like learn and clear-paired, this is a Security+ 2.0-only command.
    if (g_status.protocol != GDO_PROTOCOL_SEC_PLUS_V2) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    return queue_command(GDO_CMD_GET_STATUS, 0, 0, 0);
}

/**
 * @brief Gets the current total openings of the GDO.
*/
inline static esp_err_t get_openings() {
    return queue_command(GDO_CMD_GET_OPENINGS,0, 0, 0);
}

/**
 * @brief Sends a door action command to the GDO.
 * @param action The action to send to the GDO.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
inline static esp_err_t send_door_action(gdo_door_action_t action) {
    esp_err_t err = ESP_OK;
    if (g_status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
        return gdo_v1_toggle_cmd(V1_CMD_TOGGLE_DOOR_PRESS);
    } else {
        err = queue_command(GDO_CMD_DOOR_ACTION, action, 1, 1);
        if (err == ESP_OK) {
            --g_status.rolling_code; // only increment after the second command
            err = queue_command(GDO_CMD_DOOR_ACTION, action, 0, 1);
        }
    }

    return err;
}

/**
 * @brief Updates the local light state and queues an event if it has changed.
 * @param light_state The new light state to update to.
*/
inline static void update_light_state(gdo_light_state_t light_state) {
    if (light_state == g_status.light) {
        return;
    }

    GDO_LOGD(TAG, "Light state: %s", gdo_light_state_to_string(light_state));
    g_status.light = light_state;
    queue_event((gdo_event_t){GDO_EVENT_LIGHT_UPDATE});
}

/**
 * @brief Updates the local lock state and queues an event if it has changed.
 * @param lock_state The new lock state to update to.
*/
inline static void update_lock_state(gdo_lock_state_t lock_state) {
    if (lock_state == g_status.lock) {
        return;
    }

    GDO_LOGD(TAG, "Lock state: %s", gdo_lock_state_to_string(lock_state));
    g_status.lock = lock_state;
    queue_event((gdo_event_t){GDO_EVENT_LOCK_UPDATE});
}

/**
 * @brief Updates the local obstruction state and queues an event if it has changed.
 * @param obstruction_state The new obstruction state to update to.
*/
inline static void update_obstruction_state(gdo_obstruction_state_t obstruction_state) {
    if (obstruction_state == g_status.obstruction) {
        return;
    }

    GDO_LOGD(TAG, "Obstruction state: %s", gdo_obstruction_state_to_string(obstruction_state));
    g_status.obstruction = obstruction_state;
    queue_event((gdo_event_t){GDO_EVENT_OBST});

    // (Re)start the verify poll from this trip, so its first STATUS lands past the lag.
    if (obstruction_state == GDO_OBSTRUCTION_STATE_OBSTRUCTED && obst_verify_timer) {
        esp_timer_stop(obst_verify_timer);
        esp_timer_start_once(obst_verify_timer, OBST_VERIFY_INTERVAL_MS * 1000);
    }
}

/**
 * @brief Updates the local learn state and queues an event if it has changed.
 * Also gets the total paired devices if the learn state changed to inactive to check for new paired devices.
 * @param learn_state The new learn state to update to.
*/
inline static void update_learn_state(gdo_learn_state_t learn_state) {
    if (learn_state == g_status.learn) {
        return;
    }

    GDO_LOGD(TAG, "Learn state: %s", gdo_learn_state_to_string(learn_state));
    g_status.learn = learn_state;
    queue_event((gdo_event_t){GDO_EVENT_LEARN_UPDATE});
    if (learn_state == GDO_LEARN_STATE_INACTIVE && g_status.protocol == GDO_PROTOCOL_SEC_PLUS_V2) {
        get_paired_devices(GDO_PAIRED_DEVICE_TYPE_ALL);
    }
}

/**
 * @brief Handles the light state when it was changed by a command from the GDO.
 * @param light_action The action the GDO sent to change the light state.
*/
inline static void handle_light_action(gdo_light_action_t light_action) {
    gdo_light_state_t light_state = g_status.light;
    switch(light_action) {
    case GDO_LIGHT_ACTION_OFF:
        light_state = GDO_LIGHT_STATE_OFF;
        break;
    case GDO_LIGHT_ACTION_ON:
        light_state = GDO_LIGHT_STATE_ON;
        break;
    case GDO_LIGHT_ACTION_TOGGLE:
        if (light_state < GDO_LIGHT_STATE_MAX) {
            light_state = light_state == GDO_LIGHT_STATE_OFF ? GDO_LIGHT_STATE_ON : GDO_LIGHT_STATE_OFF;
        }
        break;
    default:
        light_state = GDO_LIGHT_STATE_MAX;
        break;
    }

    update_light_state(light_state);
}

/**
 * @brief Handles the lock state when it was changed by a command from the GDO.
 * @param lock_action The action the GDO sent to change the lock state.
*/
inline static void handle_lock_action(gdo_lock_action_t lock_action) {
    gdo_lock_state_t lock_state = g_status.lock;
    switch(lock_action) {
    case GDO_LOCK_ACTION_LOCK:
        lock_state = GDO_LOCK_STATE_LOCKED;
        break;
    case GDO_LOCK_ACTION_UNLOCK:
        lock_state = GDO_LOCK_STATE_UNLOCKED;
        break;
    case GDO_LOCK_ACTION_TOGGLE:
        if (lock_state < GDO_LOCK_STATE_MAX) {
            lock_state = lock_state == GDO_LOCK_STATE_LOCKED ? GDO_LOCK_STATE_UNLOCKED : GDO_LOCK_STATE_LOCKED;
        }
        break;
    default:
        lock_state = GDO_LOCK_STATE_MAX;
        break;
    }

    update_lock_state(lock_state);
}

/**
 * @brief Updates the local motor state and queues an event if it has changed.
 * @param motor_state The new motor state to update to.
*/
inline static void update_motor_state(gdo_motor_state_t motor_state) {
    GDO_LOGD(TAG, "Motor state: %s", gdo_motor_state_to_string(motor_state));
    if (motor_state != g_status.motor) {
        g_status.motor = motor_state;
        queue_event((gdo_event_t){GDO_EVENT_MOTOR_UPDATE});
    }
}

/**
 * @brief Updates the local button state and queues an event if it has changed.
 * @param button_state The new button state to update to.
*/
inline static void update_button_state(gdo_button_state_t button_state) {
    GDO_LOGD(TAG, "Button state: %s", gdo_button_state_to_string(button_state));
    if (button_state == GDO_BUTTON_STATE_RELEASED) {
        get_status();
    }

    if (button_state != g_status.button) {
        g_status.button = button_state;
        queue_event((gdo_event_t){GDO_EVENT_BUTTON_UPDATE});
    }
}

/**
 * @brief Updates the local motion state and queues an event if it has changed.
 * Also starts a timer to clear the motion state if not reset.
 * @param motion_state The new motion state to update to.
 * @details Motion is a Security+ 2.0 only concept. `gdo_sync_task()` probes for a V2
 * opener by optimistically setting the protocol to V2 and running the V2 decoder against
 * a bus that may still turn out to be V1, so the protocol alone does not prove we are
 * talking to a V2 opener; only a completed sync does. Without the `synced` check a
 * corrupt V1 frame that happens to satisfy the wireline signature and parity checks can
 * decode as GDO_CMD_MOTION and publish a motion event on an opener that has no motion
 * sensor at all.
*/
inline static void update_motion_state(gdo_motion_state_t motion_state) {
    if (g_status.protocol != GDO_PROTOCOL_SEC_PLUS_V2 || !g_status.synced) {
        GDO_LOGD(TAG, "Ignoring motion state on unsynced or non-secplus-v2 opener");
        return;
    }

    GDO_LOGD(TAG, "Motion state: %s", gdo_motion_state_to_string(motion_state));
    if (motion_state == GDO_MOTION_STATE_DETECTED) {
        esp_timer_stop(motion_detect_timer);
        esp_timer_start_once(motion_detect_timer, 3000 * 1000);
    }

    if (g_status.motion != motion_state) {
        g_status.motion = motion_state;
        queue_event((gdo_event_t){GDO_EVENT_MOTION_UPDATE});
    }

    get_status();
}

/**
 * @brief Updates the local openings count and queues an event if it has changed.
 * @param flag The flag from the GDO to indicate if the openings count is from our request.
 * @param count The new openings count to update to.
*/
inline static void update_openings(uint8_t flag, uint16_t count) {
    GDO_LOGD(TAG, "Openings: %u", count);
    if (flag == 0 || g_status.openings != 0) {
        if (g_status.openings != count) {
            g_status.openings = count;
            queue_event((gdo_event_t){GDO_EVENT_OPENINGS_UPDATE});
        }
    }
    // Ignoring openings, not from our request
}

/**
 * @brief Updates the local TTC and queues an event if it has changed.
 * @param ttc The new TTC to update to.
*/
inline static void update_ttc(uint16_t ttc) {
    GDO_LOGD(TAG, "TTC: %u", ttc);
    if (g_status.ttc_seconds != ttc) {
        g_status.ttc_seconds = ttc;
        queue_event((gdo_event_t){GDO_EVENT_TTC_UPDATE});
    }
}

/**
 * @brief Updates the local paired devices count and queues an event if it has changed.
 * @param type The type of paired devices to update.
*/
inline static void update_paired_devices(gdo_paired_device_type_t type, uint8_t count) {
    GDO_LOGD(TAG, "Paired devices: %u", count);
    bool changed = false;
    if (type == GDO_PAIRED_DEVICE_TYPE_ALL && g_status.paired_devices.total_all != count) {
        changed = true;
        g_status.paired_devices.total_all = count;
    } else if (type == GDO_PAIRED_DEVICE_TYPE_REMOTE && g_status.paired_devices.total_remotes != count) {
        changed = true;
        g_status.paired_devices.total_remotes = count;
    } else if (type == GDO_PAIRED_DEVICE_TYPE_KEYPAD && g_status.paired_devices.total_keypads != count) {
        changed = true;
        g_status.paired_devices.total_keypads = count;
    } else if (type == GDO_PAIRED_DEVICE_TYPE_WALL_CONTROL && g_status.paired_devices.total_wall_controls != count) {
        changed = true;
        g_status.paired_devices.total_wall_controls = count;
    } else if (type == GDO_PAIRED_DEVICE_TYPE_ACCESSORY && g_status.paired_devices.total_accessories != count) {
        changed = true;
        g_status.paired_devices.total_accessories = count;
    }

    if (g_status.synced && changed) {
        queue_event((gdo_event_t){GDO_EVENT_PAIRED_DEVICES_UPDATE});
    }
}

/**
 * @brief Updates the local battery state and queues an event if it has changed.
 * @param battery_state The new battery state to update to.
*/
inline static void update_battery_state(gdo_battery_state_t battery_state) {
    GDO_LOGD(TAG, "Battery state: %s", gdo_battery_state_to_string(battery_state));
    if (battery_state != g_status.battery) {
        g_status.battery = battery_state;
        queue_event((gdo_event_t){GDO_EVENT_BATTERY_UPDATE});
    }
}

/**
 * @brief Queues an event to the event queue.
 * @param event The event to queue.
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if the gdo event queue hasn't been created yet,
 * ESP_ERR_NO_MEM if the queue is full.
*/
inline static esp_err_t queue_event(gdo_event_t event) {
    if (!gdo_event_queue) {
        GDO_LOGE(TAG, "Event Queue not created!");
        return ESP_ERR_INVALID_STATE;
    }

    if (xQueueSend(gdo_event_queue, &event, 0) == pdFALSE) {
        GDO_LOGE(TAG, "Event Queue Full!");
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

const char *gdo_door_state_str[] = {
    "Unknown",
    "Open",
    "Closed",
    "Stopped",
    "Opening",
    "Closing",
};

const char *gdo_light_state_str[] = {
    "Off",
    "On",
    "Unknown",
};

const char *gdo_lock_state_str[] = {
    "Unlocked",
    "Locked",
    "Unknown",
};

const char *gdo_motion_state_str[] = {
    "Clear",
    "Detected",
    "Unknown",
};

const char *gdo_obstruction_state_str[] = {
    "Obstructed",
    "Clear",
    "Unknown",
};

const char *gdo_motor_state_str[] = {
    "Off",
    "On",
    "Unknown",
};

const char *gdo_button_state_str[] = {
    "Pressed",
    "Released",
    "Unknown",
};

const char *gdo_battery_state_str[] = {
    "Unknown",
    "Charging",
    "Full",
};

const char *gdo_learn_state_str[] = {
    "Inactive",
    "Active",
    "Unknown",
};

const char *gdo_paired_device_type_str[] = {
    "All",
    "Remote",
    "Keypad",
    "Wall Control",
    "Accessory",
    "Unknown",
};

const char *gdo_light_action_str[] = {
    "Off",
    "On",
    "Toggle",
    "Unknown",
};

const char *gdo_lock_action_str[] = {
    "Unlock",
    "Lock",
    "Toggle",
    "Unknown",
};

const char *gdo_door_action_str[] = {
    "Close",
    "Open",
    "Toggle",
    "Stop",
    "Unknown",
};

const char *gdo_protocol_type_str[] = {
    "Unknown",
    "Security+ 1.0",
    "Security+ 2.0",
    "Security+ 1.0 with smart panel",
};

const char* cmd_to_string(gdo_command_t cmd) {
    switch (cmd) {
        case GDO_CMD_GET_STATUS:
            return "GET_STATUS";
        case GDO_CMD_STATUS:
            return "STATUS";
        case GDO_CMD_OBST_1:
            return "OBST_1";
        case GDO_CMD_OBST_2:
            return "OBST_2";
        case GDO_CMD_BATTERY_STATUS:
            return "BATTERY_STATUS";
        case GDO_CMD_PAIR_3:
            return "PAIR_3";
        case GDO_CMD_PAIR_3_RESP:
            return "PAIR_3_RESP";
        case GDO_CMD_LEARN:
            return "LEARN";
        case GDO_CMD_LOCK:
            return "LOCK";
        case GDO_CMD_DOOR_ACTION:
            return "DOOR_ACTION";
        case GDO_CMD_LIGHT:
            return "LIGHT";
        case GDO_CMD_MOTOR_ON:
            return "MOTOR_ON";
        case GDO_CMD_MOTION:
            return "MOTION";
        case GDO_CMD_GET_PAIRED_DEVICES:
            return "GET_PAIRED_DEVICES";
        case GDO_CMD_PAIRED_DEVICES:
            return "PAIRED_DEVICES";
        case GDO_CMD_CLEAR_PAIRED_DEVICES:
            return "CLEAR_PAIRED_DEVICES";
        case GDO_CMD_LEARN_1:
            return "LEARN_1";
        case GDO_CMD_PING:
            return "PING";
        case GDO_CMD_PING_RESP:
            return "PING_RESP";
        case GDO_CMD_PAIR_2:
            return "PAIR_2";
        case GDO_CMD_PAIR_2_RESP:
            return "PAIR_2_RESP";
        case GDO_CMD_SET_TTC:
            return "SET_TTC";
        case GDO_CMD_CANCEL_TTC:
            return "CANCEL_TTC";
        case GDO_CMD_TTC:
            return "TTC";
        case GDO_CMD_GET_OPENINGS:
            return "GET_OPENINGS";
        case GDO_CMD_OPENINGS:
            return "OPENINGS";
        default:
            return "UNKNOWN";
    }
}

const char* v1_cmd_to_string(gdo_v1_command_t cmd) {
    switch (cmd) {
        case V1_CMD_TOGGLE_DOOR_PRESS:
            return "TOGGLE_DOOR_PRESS";
        case V1_CMD_TOGGLE_DOOR_RELEASE:
            return "TOGGLE_DOOR_RELEASE";
        case V1_CMD_TOGGLE_LIGHT_PRESS:
            return "TOGGLE_LIGHT_PRESS";
        case V1_CMD_TOGGLE_LIGHT_RELEASE:
            return "TOGGLE_LIGHT_RELEASE";
        case V1_CMD_TOGGLE_LOCK_PRESS:
            return "TOGGLE_LOCK_PRESS";
        case V1_CMD_TOGGLE_LOCK_RELEASE:
            return "TOGGLE_LOCK_RELEASE";
        case V1_CMD_QUERY_DOOR_STATUS_0x37:
            return "QUERY_DOOR_STATUS_0x37";
        case V1_CMD_QUERY_DOOR_STATUS:
            return "QUERY_DOOR_STATUS";
        case V1_CMD_OBSTRUCTION:
            return "OBSTRUCTION";
        case V1_CMD_QUERY_OTHER_STATUS:
            return "QUERY_OTHER_STATUS";
        default:
            return "UNKNOWN";
    }
}

void print_buffer(gdo_protocol_type_t protocol, uint8_t* buf, bool is_tx) {
    if (protocol == GDO_PROTOCOL_SEC_PLUS_V2) {
        GDO_LOGD(TAG, "%s: "
                 "[%02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X]",
                 is_tx ? "TX" : "RX",
                 buf[0], buf[1], buf[2], buf[3], buf[4], buf[5], buf[6], buf[7], buf[8], buf[9],
                 buf[10], buf[11], buf[12],buf[13], buf[14], buf[15], buf[16], buf[17], buf[18]);
    } else if (is_tx) {
        GDO_LOGD(TAG, "TX [%02X]", buf[0]);
    } else {
        GDO_LOGD(TAG, "RX [%02X %02X]", buf[0], buf[1]);
    }
}

/*
 * Bounds-clamped table lookup. Packet-derived values are routed through these
 * helpers, so any out-of-range index (corrupt frame, unmapped opener state)
 * must return a safe sentinel rather than reading past the end of the table.
 * The count is derived from the array itself so it stays correct if entries
 * are added or removed.
 */
#define GDO_STR_LOOKUP(arr, idx) \
    (((size_t)(idx) < (sizeof(arr) / sizeof((arr)[0])) ? (arr)[(idx)] : "Invalid"))

const char* gdo_door_state_to_string(gdo_door_state_t state) {
    return GDO_STR_LOOKUP(gdo_door_state_str, state);
}

const char* gdo_light_state_to_string(gdo_light_state_t state) {
    return GDO_STR_LOOKUP(gdo_light_state_str, state);
}

const char* gdo_lock_state_to_string(gdo_lock_state_t state) {
    return GDO_STR_LOOKUP(gdo_lock_state_str, state);
}

const char* gdo_motion_state_to_string(gdo_motion_state_t state) {
    return GDO_STR_LOOKUP(gdo_motion_state_str, state);
}

const char* gdo_obstruction_state_to_string(gdo_obstruction_state_t state) {
    return GDO_STR_LOOKUP(gdo_obstruction_state_str, state);
}

const char* gdo_motor_state_to_string(gdo_motor_state_t state) {
    return GDO_STR_LOOKUP(gdo_motor_state_str, state);
}

const char* gdo_button_state_to_string(gdo_button_state_t state) {
    return GDO_STR_LOOKUP(gdo_button_state_str, state);
}

const char* gdo_battery_state_to_string(gdo_battery_state_t state) {
    // gdo_battery_state_t holds the opener's wire values (0, 0x6, 0x8), not
    // sequential indices, so it cannot index gdo_battery_state_str[] directly.
    switch (state) {
        case GDO_BATT_STATE_UNKNOWN:  return gdo_battery_state_str[0];
        case GDO_BATT_STATE_CHARGING: return gdo_battery_state_str[1];
        case GDO_BATT_STATE_FULL:     return gdo_battery_state_str[2];
        default:                      return "Invalid";
    }
}

const char* gdo_learn_state_to_string(gdo_learn_state_t state) {
    return GDO_STR_LOOKUP(gdo_learn_state_str, state);
}

const char* gdo_paired_device_type_to_string(gdo_paired_device_type_t type) {
    return GDO_STR_LOOKUP(gdo_paired_device_type_str, type);
}

const char* gdo_light_action_to_string(gdo_light_action_t action) {
    return GDO_STR_LOOKUP(gdo_light_action_str, action);
}

const char* gdo_lock_action_to_string(gdo_lock_action_t action) {
    return GDO_STR_LOOKUP(gdo_lock_action_str, action);
}

const char* gdo_door_action_to_string(gdo_door_action_t action) {
    return GDO_STR_LOOKUP(gdo_door_action_str, action);
}

const char* gdo_protocol_type_to_string(gdo_protocol_type_t protocol) {
    return GDO_STR_LOOKUP(gdo_protocol_type_str, protocol);
}

} /* namespace door1 */

const gdo_api_t gdo_api_door1 = {
    .init = door1::gdo_init,
    .deinit = door1::gdo_deinit,
    .start = door1::gdo_start,
    .get_status = door1::gdo_get_status,
    .sync = door1::gdo_sync,
    .door_open = door1::gdo_door_open,
    .door_close = door1::gdo_door_close,
    .door_stop = door1::gdo_door_stop,
    .door_toggle = door1::gdo_door_toggle,
    .door_move_to_target = door1::gdo_door_move_to_target,
    .light_on = door1::gdo_light_on,
    .light_off = door1::gdo_light_off,
    .light_toggle = door1::gdo_light_toggle,
    .lock = door1::gdo_lock,
    .unlock = door1::gdo_unlock,
    .lock_toggle = door1::gdo_lock_toggle,
    .activate_learn = door1::gdo_activate_learn,
    .deactivate_learn = door1::gdo_deactivate_learn,
    .clear_paired_devices = door1::gdo_clear_paired_devices,
    .set_rolling_code = door1::gdo_set_rolling_code,
    .set_client_id = door1::gdo_set_client_id,
    .set_protocol = door1::gdo_set_protocol,
    .set_open_duration = door1::gdo_set_open_duration,
    .set_close_duration = door1::gdo_set_close_duration,
    .set_min_command_interval = door1::gdo_set_min_command_interval,
    .set_toggle_only = door1::gdo_set_toggle_only,
    .door_state_to_string = door1::gdo_door_state_to_string,
    .light_state_to_string = door1::gdo_light_state_to_string,
    .lock_state_to_string = door1::gdo_lock_state_to_string,
    .motion_state_to_string = door1::gdo_motion_state_to_string,
    .obstruction_state_to_string = door1::gdo_obstruction_state_to_string,
    .motor_state_to_string = door1::gdo_motor_state_to_string,
    .button_state_to_string = door1::gdo_button_state_to_string,
    .learn_state_to_string = door1::gdo_learn_state_to_string,
    .protocol_type_to_string = door1::gdo_protocol_type_to_string,
};

/* ================================================================================================
 * Door library, copy for door 2. Both copies are the same code; only the log tag differs, so each
 * door keeps its own state. Change both together.
 * ================================================================================================ */
namespace door2 {

/**
 * @brief Initializes the GDO driver.
 * @param config The configuration for the GDO driver.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if task creation fails, ESP_ERR_INVALID_STATE if the driver is not initialized.
*/
esp_err_t gdo_init(const gdo_config_t *config);

/**
 * @brief Stops and deletes the GDO driver and resets all state values to defaults.
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if the driver is not initialized.
*/
esp_err_t gdo_deinit(void);

/**
 * @brief Starts the GDO driver and the UART.
 * @param event_callback The callback function to be called when an event occurs.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if task creation fails, other non-zero errors.
*/
esp_err_t gdo_start(gdo_event_callback_t event_callback, void *user_arg);

/**
 * @brief Gets the current status of the GDO.
 * @param status a pointer to the status structure to be filled.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if status is NULL.
 * @note This function is perfomred in a critical section and should be called with caution.
*/
esp_err_t gdo_get_status(gdo_status_t *status);

/**
 * @brief Starts the task that syncs the state of the GDO with the controller.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if task creation fails, ESP_ERR_NOT_FINISHED if the task is already running.
*/
esp_err_t gdo_sync(void);

/**
 * @brief Opens the door.
 * @return ESP_OK on success, other non-zero errors.
*/
esp_err_t gdo_door_open(void);

/**
 * @brief Closes the door.
 * @return ESP_OK on success, other non-zero errors.
*/
esp_err_t gdo_door_close(void);

/**
 * @brief Stops the door.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_door_stop(void);

/**
 * @brief Toggles the door.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_door_toggle(void);

/**
 * @brief Moves the door to a specific target.
 * @param target The target position to move the door to.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_door_move_to_target(uint32_t target);

/**
 * @brief Turns the light on.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_light_on(void);

/**
 * @brief Turns the light off.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_light_off(void);

/**
 * @brief Toggles the light.
 * @return ESP_OK on success, ESP_ERR_NOT_FOUND if current state is unknown,
 * ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_light_toggle(void);

/**
 * @brief Locks the door.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_lock(void);

/**
 * @brief Unlocks the door.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_unlock(void);

/**
 * @brief Toggles the lock.
 * @return ESP_OK on success, ESP_ERR_NOT_FOUND if current state is unknown,
 * ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_toggle_lock(void);

/**
 * @brief Activates the learn mode.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_activate_learn(void);

/**
 * @brief Deactivates the learn mode.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_deactivate_learn(void);

/**
 * @brief Clears the paired devices.
 * @param type The type of paired devices to clear.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_clear_paired_devices(gdo_paired_device_type_t type);

/**
 * @brief Get the door state as a string.
 * @param state The door state.
 * @return The door state as a string.
*/
const char *gdo_door_state_to_string(gdo_door_state_t state);

/**
 * @brief Get the light state as a string.
 * @param state The light state.
 * @return The light state as a string.
*/
const char *gdo_light_state_to_string(gdo_light_state_t state);

/**
 * @brief Get the lock state as a string.
 * @param state The lock state.
 * @return The lock state as a string.
*/
const char *gdo_lock_state_to_string(gdo_lock_state_t state);

/**
 * @brief Get the motion state as a string.
 * @param state The motion state.
 * @return The motion state as a string.
*/
const char *gdo_motion_state_to_string(gdo_motion_state_t state);

/**
 * @brief Get the obstruction state as a string.
 * @param state The obstruction state.
 * @return The obstruction state as a string.
*/
const char *gdo_obstruction_state_to_string(gdo_obstruction_state_t state);

/**
 * @brief Get the motor state as a string.
 * @param state The motor state.
 * @return The motor state as a string.
*/
const char *gdo_motor_state_to_string(gdo_motor_state_t state);

/**
 * @brief Get the button state as a string.
 * @param state The button state.
 * @return The button state as a string.
*/
const char *gdo_button_state_to_string(gdo_button_state_t state);

/**
 * @brief Get the battery state as a string.
 * @param state The battery state.
 * @return The battery state as a string.
*/
const char *gdo_battery_state_to_string(gdo_battery_state_t state);

/**
 * @brief Get the learn state as a string.
 * @param state The learn state.
 * @return The learn state as a string.
*/
const char *gdo_learn_state_to_string(gdo_learn_state_t state);

/**
 * @brief Get the paired device type as a string.
 * @param type The paired device type.
 * @return The paired device type as a string.
*/
const char *gdo_paired_device_type_to_string(gdo_paired_device_type_t type);

/**
 * @brief Get the protocol type as a string.
 * @param type The protocol type.
 * @return The protocol type as a string.
*/
const char *gdo_protocol_type_to_string(gdo_protocol_type_t type);

/**
 * @brief Sets the Security+ V2 rolling code.
 * @param rolling_code The rolling code to set.
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if the GDO is already synced.
*/
esp_err_t gdo_set_rolling_code(uint32_t rolling_code);

/**
 * @brief Sets the Security+ V2 client id.
 * @param client_id The client id to set.
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if the GDO is already synced.
*/
esp_err_t gdo_set_client_id(uint32_t client_id);

/**
 * @brief Sets the protocol to use to communicate with the GDO.
 * @param protocol The protocol to use.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the protocol is invalid,
 * ESP_ERR_INVALID_STATE if the protocol is already set.
*/
esp_err_t gdo_set_protocol(gdo_protocol_type_t protocol);

/**
 * @brief Sets the time the door takes to open from fully closed in milliseconds.
 * @param ms The time the door takes to open from fully closed in milliseconds.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the ms is invalid.
*/
esp_err_t gdo_set_open_duration(uint16_t ms);

/**
 * @brief Sets the time the door takes to close from fully open in milliseconds.
 * @param ms The time the door takes to close from fully open in milliseconds.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the ms is invalid.
*/
esp_err_t gdo_set_close_duration(uint16_t ms);

/**
 * @brief Sets the minimum time in milliseconds to wait between sending consecutive commands.
 * @param ms The minimum time in milliseconds.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the time is invalid.
*/
esp_err_t gdo_set_min_command_interval(uint32_t ms);

/**
 * @brief Enables or disables the toggle only mode, may be required by openers that do not have obstruction sensors connected.
 * @param toggle_only true to enable toggle only mode, false to disable.
 */
void gdo_set_toggle_only(bool toggle_only);

#define RX_BUFFER_SIZE 160
// Security+ 1.0 obstruction (0x39) reply bits, as decoded by homekit-ratgdo (comms.cpp):
// bit 0 = stable obstruction, bit 2 = beam broken or removed (motion). Only bit 0 is an obstruction.
#define V1_OBST_BIT_OBSTRUCTED 0x01
#define GDO_PACKET_SIZE ((g_status.protocol == GDO_PROTOCOL_SEC_PLUS_V2) ? 19UL : 2UL)

static const char *TAG = "door2";

typedef enum {
    GDO_CMD_UNKNOWN = 0x000,
    GDO_CMD_GET_STATUS = 0x080,
    GDO_CMD_STATUS = 0x081,
    GDO_CMD_OBST_1 = 0x084,
    GDO_CMD_OBST_2 = 0x085,
    GDO_CMD_BATTERY_STATUS = 0x09d,
    GDO_CMD_PAIR_3 = 0x0a0,
    GDO_CMD_PAIR_3_RESP = 0x0a1,
    GDO_CMD_LEARN = 0x181,
    GDO_CMD_LOCK = 0x18c,
    GDO_CMD_DOOR_ACTION = 0x280,
    GDO_CMD_LIGHT = 0x281,
    GDO_CMD_MOTOR_ON = 0x284,
    GDO_CMD_MOTION = 0x285,
    GDO_CMD_GET_PAIRED_DEVICES = 0x307,
    GDO_CMD_PAIRED_DEVICES = 0x308,
    GDO_CMD_CLEAR_PAIRED_DEVICES = 0x30D,
    GDO_CMD_LEARN_1 = 0x391,
    GDO_CMD_PING = 0x392,
    GDO_CMD_PING_RESP = 0x393,
    GDO_CMD_PAIR_2 = 0x400,
    GDO_CMD_PAIR_2_RESP = 0x401,
    GDO_CMD_SET_TTC = 0x402,
    GDO_CMD_CANCEL_TTC = 0x408,
    GDO_CMD_TTC = 0x40a,
    GDO_CMD_GET_OPENINGS = 0x48b,
    GDO_CMD_OPENINGS = 0x48c,
    GDO_CMD_MAX,
} gdo_command_t;

typedef enum {
    V1_CMD_MIN = 0x2F,
    V1_CMD_TOGGLE_DOOR_PRESS = 0x30,
    V1_CMD_TOGGLE_DOOR_RELEASE = 0x31,
    V1_CMD_TOGGLE_LIGHT_PRESS = 0x32,
    V1_CMD_TOGGLE_LIGHT_RELEASE = 0x33,
    V1_CMD_TOGGLE_LOCK_PRESS = 0x34,
    V1_CMD_TOGGLE_LOCK_RELEASE = 0x35,
    V1_CMD_TOGGLE_MAX = 0x36,
    V1_CMD_QUERY_DOOR_STATUS_0x37 = 0x37,
    V1_CMD_QUERY_DOOR_STATUS = 0x38,
    V1_CMD_OBSTRUCTION = 0x39,
    V1_CMD_QUERY_OTHER_STATUS = 0x3A,
    V1_CMD_MAX = 0x3B,
} gdo_v1_command_t;

typedef enum {
    GDO_EVENT_TX_PENDING = UART_EVENT_MAX + 1,
    GDO_EVENT_SYNC_COMPLETE,
    GDO_EVENT_OBST,
    GDO_EVENT_DOOR_POSITION_UPDATE,
    GDO_EVENT_LIGHT_UPDATE,
    GDO_EVENT_LOCK_UPDATE,
    GDO_EVENT_MOTOR_UPDATE,
    GDO_EVENT_BUTTON_UPDATE,
    GDO_EVENT_BATTERY_UPDATE,
    GDO_EVENT_LEARN_UPDATE,
    GDO_EVENT_OPENINGS_UPDATE,
    GDO_EVENT_MOTION_UPDATE,
    GDO_EVENT_TTC_UPDATE,
    GDO_EVENT_PAIRED_DEVICES_UPDATE,
    GDO_EVENT_DOOR_OPEN_DURATION_MEASUREMENT,
    GDO_EVENT_DOOR_CLOSE_DURATION_MEASUREMENT,
    GDO_EVENT_MAX,
} gdo_event_type_t;

typedef enum {
    GDO_LIGHT_ACTION_OFF = 0,
    GDO_LIGHT_ACTION_ON,
    GDO_LIGHT_ACTION_TOGGLE,
    GDO_LIGHT_ACTION_MAX,
} gdo_light_action_t;

typedef enum {
    GDO_LOCK_ACTION_UNLOCK,
    GDO_LOCK_ACTION_LOCK,
    GDO_LOCK_ACTION_TOGGLE,
    GDO_LOCK_ACTION_MAX,
} gdo_lock_action_t;

typedef enum {
    GDO_DOOR_ACTION_CLOSE = 0,
    GDO_DOOR_ACTION_OPEN,
    GDO_DOOR_ACTION_TOGGLE,
    GDO_DOOR_ACTION_STOP,
    GDO_DOOR_ACTION_MAX,
} gdo_door_action_t;

typedef enum {
    GDO_LEARN_ACTION_DEACTIVATE = 0,
    GDO_LEARN_ACTION_ACTIVATE,
    GDO_LEARN_ACTION_MAX,
} gdo_learn_action_t;

typedef struct {
    int64_t sleep_micros;
    uint8_t count;
} gdo_obstruction_stats_t;

typedef struct {
    gdo_command_t cmd;
    uint32_t sent_ms;
    uint8_t *packet;
} gdo_tx_message_t;

typedef struct {
    uint32_t cmd;
    bool door_cmd;
    uint8_t nibble;
    uint8_t byte1;
    uint8_t byte2;
    esp_timer_handle_t timer;
} gdo_sched_cmd_args_t;

typedef struct {
    gdo_event_type_t event;
    esp_timer_handle_t timer;
} gdo_sched_evt_args_t;

typedef union {
    gdo_event_type_t gdo_event;
    uart_event_t uart_event;
} gdo_event_t;

const char* cmd_to_string(gdo_command_t cmd);
const char* v1_cmd_to_string(gdo_v1_command_t cmd);
void print_buffer(gdo_protocol_type_t protocol, uint8_t* buf, bool is_tx);

extern const char *gdo_door_state_str[];
extern const char *gdo_light_state_str[];
extern const char *gdo_lock_state_str[];
extern const char *gdo_motion_state_str[];
extern const char *gdo_obstruction_state_str[];
extern const char *gdo_motor_state_str[];
extern const char *gdo_button_state_str[];
extern const char *gdo_battery_state_str[];
extern const char *gdo_learn_state_str[];
extern const char *gdo_paired_device_type_str[];
extern const char *gdo_light_action_str[];
extern const char *gdo_lock_action_str[];
extern const char *gdo_protocol_type_str[];

/***************************** LOCAL FUNCTION DECLARATIONS ****************************/
static void obst_isr_handler(void* arg);
static void gdo_main_task(void* arg);
static void gdo_sync_task(void* arg);
static void v1_status_timer_cb(void* arg);
static void motion_detect_timer_cb(void* arg);
static void door_position_sync_timer_cb(void* arg);
static void scheduled_cmd_timer_cb(void* arg);
static void scheduled_event_timer_cb(void* arg);
static void obst_timer_cb(void* arg);
static void obst_verify_timer_cb(void* arg);
static void close_stop_verify_timer_cb(void* arg);
static void get_paired_devices(gdo_paired_device_type_t type);
static void update_light_state(gdo_light_state_t light_state);
static void update_lock_state(gdo_lock_state_t lock_state);
static void update_learn_state(gdo_learn_state_t learn_state);
static void handle_light_action(gdo_light_action_t light_action);
static void update_obstruction_state(gdo_obstruction_state_t obs_state);
static void update_motion_state(gdo_motion_state_t motion_state);
static void update_motor_state(gdo_motor_state_t motor_state);
static void update_button_state(gdo_button_state_t button_state);
static void update_openings(uint8_t nibble, uint16_t openings);
static void update_ttc(uint16_t ttc_seconds);
static void update_paired_devices(gdo_paired_device_type_t type, uint8_t count);
static void update_battery_state(gdo_battery_state_t battery_state);
static void update_door_state(const gdo_door_state_t door_state);
static bool decode_packet(uint8_t *packet);
static esp_err_t get_status();
static esp_err_t get_openings();
static esp_err_t send_door_action(gdo_door_action_t action);
static esp_err_t transmit_packet(uint8_t *packet);
static esp_err_t queue_command(gdo_command_t command, uint8_t nibble, uint8_t byte1, uint8_t byte2);
static esp_err_t queue_v1_command(gdo_v1_command_t command);
static esp_err_t schedule_command(gdo_sched_cmd_args_t *cmd_args, uint32_t time_us);
static esp_err_t schedule_event(gdo_event_type_t event, uint32_t time_us);
static esp_err_t gdo_v1_toggle_cmd(gdo_v1_command_t cmd);
static esp_err_t queue_event(gdo_event_t event);

/******************************** GLOBAL VARIABLES ************************************/

static gdo_event_callback_t g_event_callback;

static gdo_status_t g_status = {
    .protocol = (gdo_protocol_type_t)0,
    .door = GDO_DOOR_STATE_UNKNOWN,
    .light = GDO_LIGHT_STATE_MAX,
    .lock = GDO_LOCK_STATE_MAX,
    .motion = GDO_MOTION_STATE_MAX,
    .obstruction = GDO_OBSTRUCTION_STATE_MAX,
    .motor = GDO_MOTOR_STATE_MAX,
    .button = GDO_BUTTON_STATE_MAX,
    .battery = GDO_BATT_STATE_UNKNOWN,
    .learn = GDO_LEARN_STATE_MAX,
    .paired_devices = {GDO_PAIRED_DEVICE_COUNT_UNKNOWN,
                       GDO_PAIRED_DEVICE_COUNT_UNKNOWN,
                       GDO_PAIRED_DEVICE_COUNT_UNKNOWN,
                       GDO_PAIRED_DEVICE_COUNT_UNKNOWN,
                       GDO_PAIRED_DEVICE_COUNT_UNKNOWN},
    .synced = false,
    .openings = 0,
    .ttc_seconds = 0,
    .open_ms = 0,
    .close_ms = 0,
    .door_position = -1,
    .door_target = -1,
    .client_id = 0x2908,
    .rolling_code = 0,
    .toggle_only = false,
    .last_move_direction = GDO_DOOR_STATE_UNKNOWN,
    .obst_raw = -1,
};

static bool g_protocol_forced;
static gdo_config_t g_config;
static uint32_t g_door_start_moving_ms;
static TaskHandle_t gdo_main_task_handle;
static TaskHandle_t gdo_sync_task_handle;
static QueueHandle_t gdo_tx_queue;
static QueueHandle_t gdo_event_queue;
static esp_timer_handle_t motion_detect_timer;
static esp_timer_handle_t door_position_sync_timer;
static esp_timer_handle_t obst_timer;
static esp_timer_handle_t obst_verify_timer;
static esp_timer_handle_t close_stop_verify_timer;
// V1 panel emulation timer: file scope so deinit can stop it (local fix; it was a local in the
// sync task and kept running after a successful emulation).
static esp_timer_handle_t v1_status_timer;
static void *g_user_cb_arg;
static uint32_t g_tx_delay_ms = 50;
static portMUX_TYPE gdo_spinlock = portMUX_INITIALIZER_UNLOCKED;

// Empirical offset added to the move-to-target STOP delay to compensate for the
// difference between OPEN and STOP command latencies. Default 0; tune on the
// bench by observing actual landing position vs. requested target.
static const uint32_t MOVE_TO_TARGET_STOP_OFFSET_MS = 0;
// Minimum commanded motion below which the OPEN->STOP sequence is too short for
// the GDO to reliably register motion. Reject moves with shorter duration.
static const uint32_t MOVE_TO_TARGET_MIN_DURATION_MS = 800;
// If the requested target is within this many units (0.01% per unit) of the
// current position, treat the call as a no-op rather than issuing a futile move.
static const uint32_t MOVE_TO_TARGET_NEAR_THRESHOLD = 200;
// Extra latency to add to the STOP delay when the toggle-only stop-then-open
// dance is taken - that dance schedules toggles at +500ms and +1000ms before
// motion starts, so STOP needs to be pushed out to align the motor pulse.
static const uint32_t MOVE_TO_TARGET_TOGGLE_DANCE_MS = 1000;
// Some jackshaft openers ignore STOP while closing; verify it this long after sending.
static const uint32_t MOVE_TO_TARGET_CLOSE_STOP_VERIFY_MS = 1500;
// Measured STOP command-to-stop latency.
static const uint32_t MOVE_TO_TARGET_STOP_LATENCY_MS = 1050;
static bool g_close_stop_verifying;
static bool g_close_reversing;

// Security+ 2.0 obstruction timing, measured on a live opener (see issue #28):
//   - each frame is retransmitted ~74ms apart (same rolling code);
//   - a genuine beam edge is >= ~1050ms from the next OBST_1;
//   - the clear-edge OBST_1 trails the PAIR_3_RESP 0x09 clear marker by ~471ms;
//   - the STATUS obstruction bit lags the beam by ~4.4s.
// One window collapses the retransmit AND suppresses the trailing clear-edge OBST_1
// that follows an authoritative 0x09/STATUS clear, while staying below the minimum
// real-edge spacing so a genuine fast edge is never swallowed.
static const uint32_t OBST_EDGE_DEBOUNCE_MS = 750;
// The STATUS obstruction bit lags the beam by ~4.4s, so a "clear" bit seen within this
// window of an obstruction event is stale and must not cancel it. Past the window the
// bit is trustworthy again, so it can repair a desynced state (the #27 stuck case).
static const uint32_t OBST_STATUS_CLEAR_GUARD_MS = 5000;
// An authoritative PAIR_3_RESP 0x09 clear is trailed by one more OBST_1 (the physical
// clear edge) which must not re-assert obstructed. Bench-measured at 471ms and 734ms on
// two runs, so OBST_EDGE_DEBOUNCE_MS alone left only 16ms of margin. Suppression is a
// *one-shot* flag rather than a wider debounce, bounded by this window so it self-expires:
// an unused flag can never swallow a later genuine trip. The window sits below the minimum
// observed real-edge spacing (~1055ms) so a genuine re-break still registers.
static const uint32_t OBST_TRAILING_EDGE_WINDOW_MS = 1000;
// Minimum spacing between GET_STATUS requests sent to recover from a misaligned Sec+ v2
// RX stream. Each request spends a rolling code, so a burst of line noise must not turn
// into a burst of transmissions.
static const uint32_t RX_RESYNC_STATUS_INTERVAL_MS = 3000;
// While "obstructed", poll STATUS this long after the last trip and keep polling until it
// reads clear. Every other repair path waits for a frame the opener sends unprompted, and
// the opener transmits nothing while idle -- so a desync (a dropped or coalesced OBST_1
// edge, a missing 0x09) would otherwise stick at "obstructed" until the next door move or
// a reboot. Longer than both the ~4.4s STATUS lag and OBST_STATUS_CLEAR_GUARD_MS, so the
// reply carries the current beam state and its "clear" is accepted.
static const uint32_t OBST_VERIFY_INTERVAL_MS = 6000;
// A Sec+ v2 opener is silent while idle, so probe it with GET_STATUS after this long
// without a frame, and resync if nothing arrives within the reply timeout.
static const uint32_t HEARTBEAT_INTERVAL_MS = 5 * 60 * 1000;
static const uint32_t HEARTBEAT_REPLY_TIMEOUT_MS = 2000;

static const uint32_t V1_SMART_PANEL_SYNC_TIMEOUT_MS = 5000;

/******************************* PUBLIC API FUNCTIONS **********************************/

/**
 * @brief Initializes the GDO driver.
 * @param config The configuration for the GDO driver.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the config is invalid, ESP_ERR_NO_MEM if memory allocation fails,
 * ESP_ERR_INVALID_STATE if the driver is already initialized.
*/
/**
 * @brief Puts the TX pin on the GPIO output register at the level that leaves the opener line
 * released (low when the line is driven through an inverting transistor, else high), no pulls.
 * The level is written before the output is enabled, so the pin never passes the other level.
 */
static esp_err_t gdo_tx_pin_release(gpio_num_t pin) {
    esp_err_t err = gpio_set_level(pin, g_config.invert_uart ? 0 : 1);
    if (err != ESP_OK) {
        return err;
    }
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << pin,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    return gpio_config(&io);
}

esp_err_t gdo_init(const gdo_config_t *config) {
    esp_err_t err = ESP_OK;

    if (!config || config->uart_num >= UART_NUM_MAX ||
        config->uart_tx_pin >= GPIO_NUM_MAX || config->uart_rx_pin >= GPIO_NUM_MAX) {
        return ESP_ERR_INVALID_ARG;
    }

    if (gdo_tx_queue) { // using this as a proxy for the driver being initialized
        return ESP_ERR_INVALID_STATE;
    }

    g_config = *config;

    esp_timer_create_args_t timer_args = {
        .callback = motion_detect_timer_cb,
        .arg = NULL,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "motion_detect_timer"
    };
    err = esp_timer_create(&timer_args, &motion_detect_timer);
    if (err != ESP_OK) {
        return err;
    }

    timer_args.callback = door_position_sync_timer_cb;
    timer_args.arg = NULL;
    timer_args.dispatch_method = ESP_TIMER_TASK;
    timer_args.name = "door_position_sync_timer";
    err = esp_timer_create(&timer_args, &door_position_sync_timer);
    if (err != ESP_OK) {
        return err;
    }

    if (g_config.obst_in_pin >= 0 && !g_config.obst_from_status) {
        gpio_config_t io_conf = {0};
        io_conf.intr_type = GPIO_INTR_NEGEDGE;
        io_conf.mode = GPIO_MODE_INPUT;
        io_conf.pin_bit_mask = (1ULL<<g_config.obst_in_pin);
        io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
        io_conf.pull_up_en = GPIO_PULLUP_ENABLE;
        gdo_obstruction_stats_t *obst_stats = (gdo_obstruction_stats_t*)calloc(1, sizeof(gdo_obstruction_stats_t));
        if (!obst_stats) {
            return ESP_ERR_NO_MEM;
        }

        err = gpio_install_isr_service(0);
        if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
            return err;
        }

        err = gpio_isr_handler_add(g_config.obst_in_pin, obst_isr_handler, (void*)obst_stats);
        if (err != ESP_OK) {
            return err;
        }

        err = gpio_config(&io_conf);
        if (err != ESP_OK) {
            return err;
        }

        timer_args.callback = obst_timer_cb;
        timer_args.arg = (void*)obst_stats;
        timer_args.dispatch_method = ESP_TIMER_TASK;
        timer_args.name = "obst_timer";
        err = esp_timer_create(&timer_args, &obst_timer);
        if (err != ESP_OK) {
            return err;
        }
    }

    if (g_config.obst_from_status) {
        timer_args.callback = obst_verify_timer_cb;
        timer_args.arg = NULL;
        timer_args.dispatch_method = ESP_TIMER_TASK;
        timer_args.name = "obst_verify_timer";
        err = esp_timer_create(&timer_args, &obst_verify_timer);
        if (err != ESP_OK) {
            return err;
        }
    }

    timer_args.callback = close_stop_verify_timer_cb;
    timer_args.arg = NULL;
    timer_args.dispatch_method = ESP_TIMER_TASK;
    timer_args.name = "close_stop_verify_timer";
    err = esp_timer_create(&timer_args, &close_stop_verify_timer);
    if (err != ESP_OK) {
        return err;
    }

    // Begin in secplus protocol v1 as its the easiest to detect.
    uart_config_t uart_config = {
        .baud_rate  = 1200,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_EVEN,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    // TX first: a plain GPIO output at the released level before the UART is touched. After an
    // ESP32 software restart the pin is still routed to this UART, whose reset cleared its inversion,
    // so it may be pulling the opener line until this point.
    err = gdo_tx_pin_release(g_config.uart_tx_pin);
    if (err != ESP_OK) {
        return err;
    }

    err = uart_param_config(g_config.uart_num, &uart_config);
    if (err != ESP_OK) {
        return err;
    }

    // Always set the inversion (also to none): the UART keeps it across a deinit/init on new pins.
    // TX is never inverted in the UART: a software restart resets the UART (inversion lost, TX idles
    // at 1) but keeps the GPIO matrix, which then holds the line pulled from the restart until the
    // next init (a Security+ 1.0 wall button press). TX inversion is done in the GPIO matrix below,
    // which keeps the line released through any software restart.
    uint32_t inverse_mask = UART_SIGNAL_INV_DISABLE;
    if (g_config.invert_uart && !g_config.rx_not_inverted) {
        inverse_mask = UART_SIGNAL_RXD_INV;
    }
    err = uart_set_line_inverse(g_config.uart_num, inverse_mask);
    if (err != ESP_OK) {
        return err;
    }

    // RX input only: the pin may have been a released (driven) TX pin of an earlier wiring try.
    err = gpio_set_direction(g_config.uart_rx_pin, GPIO_MODE_INPUT);
    if (err != ESP_OK) {
        return err;
    }

    err = uart_set_pin(g_config.uart_num, UART_PIN_NO_CHANGE, g_config.uart_rx_pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        return err;
    }

    // One GPIO matrix write routes the UART TX signal (idle 1) to the pin with the inversion, so the
    // pin goes from the released GPIO level straight to the released UART idle level.
    esp_rom_gpio_connect_out_signal(g_config.uart_tx_pin, UART_PERIPH_SIGNAL(g_config.uart_num, SOC_UART_PERIPH_SIGNAL_TX),
                                    g_config.invert_uart, false);

    gdo_tx_queue = xQueueCreate(16, sizeof(gdo_tx_message_t));
    if (!gdo_tx_queue) {
        return ESP_ERR_NO_MEM;
    }

    GDO_LOGI(TAG, "GDO initilized");
    return ESP_OK;
}

/**
 * @brief Stops and deletes the GDO driver and resets all state values to defaults.
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if the driver is not initialized.
*/
esp_err_t gdo_deinit(void) {
    esp_err_t err = ESP_OK;
    if (!gdo_tx_queue) { // using this as a proxy for the driver being initialized
        return ESP_ERR_INVALID_STATE;
    }

    if (gdo_main_task_handle) {
        vTaskDelete(gdo_main_task_handle);
        gdo_main_task_handle = NULL;
    }

    if (gdo_sync_task_handle) {
        vTaskDelete(gdo_sync_task_handle);
        gdo_sync_task_handle = NULL;
    }

    if (gdo_tx_queue) {
        vQueueDelete(gdo_tx_queue);
        gdo_tx_queue = NULL;
    }

    // gdo_event_queue belongs to the UART driver (created by uart_driver_install) and is freed by
    // uart_driver_delete below; deleting it here as well was a double free (local fix).

    // A running esp_timer cannot be deleted: stop each one first (local fix; stop on an idle
    // timer only returns ESP_ERR_INVALID_STATE).
    if (v1_status_timer) {
        esp_timer_stop(v1_status_timer);
        esp_timer_delete(v1_status_timer);
        v1_status_timer = NULL;
    }

    if (motion_detect_timer) {
        esp_timer_stop(motion_detect_timer);
        esp_timer_delete(motion_detect_timer);
        motion_detect_timer = NULL;
    }

    if (door_position_sync_timer) {
        esp_timer_stop(door_position_sync_timer);
        esp_timer_delete(door_position_sync_timer);
        door_position_sync_timer = NULL;
    }

    if (obst_timer) {
        esp_timer_stop(obst_timer);
        esp_timer_delete(obst_timer);
        obst_timer = NULL;
    }

    if (obst_verify_timer) {
        esp_timer_stop(obst_verify_timer);
        esp_timer_delete(obst_verify_timer);
        obst_verify_timer = NULL;
    }

    if (close_stop_verify_timer) {
        esp_timer_stop(close_stop_verify_timer);
        esp_timer_delete(close_stop_verify_timer);
        close_stop_verify_timer = NULL;
    }
    g_close_stop_verifying = false;
    g_close_reversing = false;

    g_protocol_forced = false;
    g_status.synced = false;
    g_status.protocol = (gdo_protocol_type_t)0;
    g_status.door = GDO_DOOR_STATE_UNKNOWN;
    g_status.light = GDO_LIGHT_STATE_MAX;
    g_status.lock = GDO_LOCK_STATE_MAX;
    g_status.motion = GDO_MOTION_STATE_MAX;
    g_status.motor = GDO_MOTOR_STATE_MAX;
    g_status.button = GDO_BUTTON_STATE_MAX;
    g_status.battery = GDO_BATT_STATE_UNKNOWN;
    g_status.learn = GDO_LEARN_STATE_MAX;
    g_status.paired_devices.total_remotes = GDO_PAIRED_DEVICE_COUNT_UNKNOWN;
    g_status.paired_devices.total_keypads = GDO_PAIRED_DEVICE_COUNT_UNKNOWN;
    g_status.paired_devices.total_wall_controls = GDO_PAIRED_DEVICE_COUNT_UNKNOWN;
    g_status.paired_devices.total_accessories = GDO_PAIRED_DEVICE_COUNT_UNKNOWN;
    g_status.paired_devices.total_all = GDO_PAIRED_DEVICE_COUNT_UNKNOWN;
    g_status.openings = 0;
    g_status.ttc_seconds = 0;
    g_status.open_ms = 0;
    g_status.close_ms = 0;
    g_status.door_position = -1;
    g_status.door_target = -1;

    // TX: released level as a plain GPIO output, not gpio_reset_pin (its pull-up can bias the
    // line transistor on). Stays so across a software restart until the next init.
    err = gdo_tx_pin_release(g_config.uart_tx_pin);
    if (err != ESP_OK) {
        goto done;
    }

    err = gpio_reset_pin(g_config.uart_rx_pin);
    if (err != ESP_OK) {
        goto done;
    }

    err = uart_driver_delete(g_config.uart_num);
    gdo_event_queue = NULL;

done:
    return err;
}

/**
 * @brief Starts the GDO driver and the UART.
 * @param event_callback The callback function to be called when an event occurs.
 * @param user_arg optional user argument to be passed to the callback.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if task creation fails, ESP_ERR_INVALID_STATE if the driver is not initialized.
*/
esp_err_t gdo_start(gdo_event_callback_t event_callback, void *user_arg) {
    if (!gdo_tx_queue) { // using this as a proxy for the driver being initialized
        return ESP_ERR_INVALID_STATE;
    }
    g_user_cb_arg = user_arg;

    esp_err_t err = uart_driver_install(g_config.uart_num, RX_BUFFER_SIZE, 0, 32, &gdo_event_queue, 0);
    if (err != ESP_OK) {
        return err;
    }

    uart_flush(g_config.uart_num);

    if (xTaskCreate(gdo_main_task, "gdo_main_task", 4096, NULL, 15, &gdo_main_task_handle) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    err = gdo_sync();
    if (err != ESP_OK) {
        return err;
    }

    g_event_callback = event_callback;
    GDO_LOGI(TAG, "GDO Started");
    return err;
}

/**
 * @brief Gets the current status of the GDO.
 * @param status a pointer to the status structure to be filled.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if status is NULL.
 * @note This function is performed in a critical section and should be called with caution.
*/
esp_err_t gdo_get_status(gdo_status_t *status) {
    if (!status) {
        return ESP_ERR_INVALID_ARG;
    }
    portENTER_CRITICAL(&gdo_spinlock);
    *status = g_status;
    portEXIT_CRITICAL(&gdo_spinlock);
    return ESP_OK;
}

/**
 * @brief Starts the task that syncs the state of the GDO with the controller.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if task creation fails, ESP_ERR_NOT_FINISHED if the task is already running,
 * ESP_ERR_INVALID_STATE if the driver is not started or already synced.
*/
esp_err_t gdo_sync(void) {
    if (!gdo_main_task_handle || g_status.synced) { // using this as a proxy for the driver being started
        return ESP_ERR_INVALID_STATE;
    }

    if (!gdo_sync_task_handle) {
        if (xTaskCreate(gdo_sync_task, "gdo_task", 4096, NULL, 15, &gdo_sync_task_handle) != pdPASS) {
            return ESP_ERR_NO_MEM;
        }
    } else {
        return ESP_ERR_NOT_FINISHED;
    }
    return ESP_OK;
}

/**
 * @brief Opens the door.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_door_open(void) {
    g_status.door_target = 0;

    if (g_status.door == GDO_DOOR_STATE_OPENING || g_status.door == GDO_DOOR_STATE_OPEN) {
        return ESP_OK;
    }

    if (g_status.toggle_only) {
        // If the door is stopped and the last move was opening, then the toggle command will make the door close.
        // So we need to send a toggle command to stop, then toggle again to open.
        if (g_status.door == GDO_DOOR_STATE_STOPPED && g_status.last_move_direction == GDO_DOOR_STATE_OPENING) {
            gdo_sched_cmd_args_t args = {
                .cmd = (uint32_t)GDO_DOOR_ACTION_TOGGLE,
                .door_cmd = true,
            };

            esp_err_t err = schedule_command(&args, 500 * 1000);
            if (err != ESP_OK) {
                return err;
            }

            err = schedule_command(&args, 1000 * 1000);
            if (err != ESP_OK) {
                return err;
            }
        }

        return gdo_door_toggle();
    }

    return send_door_action(GDO_DOOR_ACTION_OPEN);
}

/**
 * @brief Closes the door.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_door_close(void) {
    g_status.door_target = 10000;

    if (g_status.door == GDO_DOOR_STATE_CLOSING || g_status.door == GDO_DOOR_STATE_CLOSED) {
        return ESP_OK;
    }

    if (g_status.toggle_only) {
        return gdo_door_toggle();
    }

    return send_door_action(GDO_DOOR_ACTION_CLOSE);
}

/**
 * @brief Stops the door.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_door_stop(void) {
    if (g_status.door == GDO_DOOR_STATE_OPENING || g_status.door == GDO_DOOR_STATE_CLOSING) {
        return send_door_action(GDO_DOOR_ACTION_STOP);
    }

    return ESP_OK;
}

/**
 * @brief Toggles the door.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_door_toggle(void) {
    if (g_status.door == GDO_DOOR_STATE_OPENING || g_status.door == GDO_DOOR_STATE_CLOSING) {
        return gdo_door_stop();
    }

    return send_door_action(GDO_DOOR_ACTION_TOGGLE);
}

/**
 * @brief Moves the door to a specific target position.
 * @param target The target position to move the door to, 0-10000.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the target is out of range, ESP_ERR_NO_MEM if the queue
 * is full, ESP_ERR_INVALID_STATE if the door position or durations are unknown or the door is moving.
*/
esp_err_t gdo_door_move_to_target(uint32_t target) {
    esp_err_t err = ESP_OK;

    if (target > 10000) {
        return ESP_ERR_INVALID_ARG;
    }

    if (target == 0) {
        return gdo_door_open();
    }

    if (target == 10000) {
        return gdo_door_close();
    }

    if (g_status.door_position < 0 || g_status.close_ms == 0 || g_status.open_ms == 0 ||
        g_status.door == GDO_DOOR_STATE_OPENING || g_status.door == GDO_DOOR_STATE_CLOSING) {
        GDO_LOGW(TAG, "Unable to move to target, door position or durations are unknown or door is moving");
        return ESP_ERR_INVALID_STATE;
    }

    int delta = g_status.door_position - target;
    int abs_delta = delta < 0 ? -delta : delta;

    if ((uint32_t)abs_delta < MOVE_TO_TARGET_NEAR_THRESHOLD) {
        GDO_LOGI(TAG, "Move to target %.2f%% no-op: already within %.2f%% (current %.2f%%)",
                 target / 100.0f, MOVE_TO_TARGET_NEAR_THRESHOLD / 100.0f,
                 g_status.door_position / 100.0f);
        g_status.door_target = g_status.door_position;
        queue_event((gdo_event_t){GDO_EVENT_DOOR_POSITION_UPDATE});
        return ESP_OK;
    }

    float duration_ms;
    bool opening;
    if (delta > 0) {
        opening = true;
        duration_ms = (g_status.open_ms / 10000.f) * delta;
    } else {
        opening = false;
        duration_ms = (g_status.close_ms / 10000.f) * -delta;
    }

    if (duration_ms < MOVE_TO_TARGET_MIN_DURATION_MS) {
        GDO_LOGW(TAG, "Move to target %.2f%% rejected: duration %.0fms < min %" PRIu32
                 "ms (delta=%d, open_ms=%u, close_ms=%u). Resetting target to current "
                 "position %.2f%%.",
                 target / 100.0f, duration_ms, MOVE_TO_TARGET_MIN_DURATION_MS, delta,
                 g_status.open_ms, g_status.close_ms, g_status.door_position / 100.0f);
        // Reset the target to the current position and fire a position event so
        // the host (e.g. cover plugin) can revert any optimistic IS_OPENING /
        // IS_CLOSING state it set in anticipation of this move.
        g_status.door_target = g_status.door_position;
        queue_event((gdo_event_t){GDO_EVENT_DOOR_POSITION_UPDATE});
        return ESP_ERR_INVALID_ARG;
    }

    // Account for the toggle-only stop-then-open dance latency. gdo_door_open()
    // schedules toggles at +500 and +1000ms before motion actually starts when
    // the door is STOPPED with last_move_direction matching the requested
    // direction. The STOP must be pushed out by that same latency so the motor
    // sees the intended pulse width.
    uint32_t stop_delay_ms = (uint32_t)duration_ms + MOVE_TO_TARGET_STOP_OFFSET_MS;
    if (g_status.toggle_only && g_status.door == GDO_DOOR_STATE_STOPPED &&
        ((opening && g_status.last_move_direction == GDO_DOOR_STATE_OPENING) ||
         (!opening && g_status.last_move_direction == GDO_DOOR_STATE_CLOSING))) {
        stop_delay_ms += MOVE_TO_TARGET_TOGGLE_DANCE_MS;
    }

    GDO_LOGI(TAG, "Move to target %.2f%% from %.2f%%: %s for %.0fms, STOP scheduled at +%" PRIu32 "ms",
             target / 100.0f, g_status.door_position / 100.0f,
             opening ? "OPEN" : "CLOSE", duration_ms, stop_delay_ms);

    gdo_sched_cmd_args_t args = {
        .cmd = (uint32_t)GDO_DOOR_ACTION_STOP,
        .door_cmd = true,
    };
    err = schedule_command(&args, stop_delay_ms * 1000);
    if (err != ESP_OK) {
        return err;
    }

    if (!opening && g_status.protocol == GDO_PROTOCOL_SEC_PLUS_V2) {
        esp_timer_stop(close_stop_verify_timer);
        esp_timer_start_once(close_stop_verify_timer,
                             (uint64_t)(stop_delay_ms + MOVE_TO_TARGET_CLOSE_STOP_VERIFY_MS) * 1000);
    }

    // Route through gdo_door_open()/gdo_door_close() so toggle-only / Sec+ v1
    // openers get the stop-then-open dance for free. Both primitives set
    // door_target to 0 or 10000; we override with the partial target afterward.
    // The clamp at update_door_state() only fires when target is in the
    // *opposite* direction of motion, so the partial target is preserved
    // through the OPENING/CLOSING transition.
    err = opening ? gdo_door_open() : gdo_door_close();
    if (err == ESP_OK) {
        g_status.door_target = target;
    }
    return err;
}

/**
 * @brief Turns the light on.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_light_on(void) {
    esp_err_t err = ESP_OK;

    if (g_status.light == GDO_LIGHT_STATE_ON) {
        return err;
    }

    if (g_status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
        return gdo_v1_toggle_cmd(V1_CMD_TOGGLE_LIGHT_PRESS);
    }

    err = queue_command(GDO_CMD_LIGHT, GDO_LIGHT_ACTION_ON, 0, 0);
    if (err == ESP_OK) {
        err = get_status();
    }

    return err;
}

/**
 * @brief Turns the light off.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_light_off(void) {
    esp_err_t err = ESP_OK;

    if (g_status.light == GDO_LIGHT_STATE_OFF) {
        return err;
    }

    if (g_status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
        return gdo_v1_toggle_cmd(V1_CMD_TOGGLE_LIGHT_PRESS);
    }

    err = queue_command(GDO_CMD_LIGHT, GDO_LIGHT_ACTION_OFF, 0, 0);
    if (err == ESP_OK) {
        err = get_status();
    }

    return err;
}

/**
 * @brief Toggles the light.
 * @return ESP_OK on success, ESP_ERR_NOT_FOUND if current state is unknown,
 * ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_light_toggle(void) {
    esp_err_t err = ESP_OK;

    if (g_status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
        return gdo_v1_toggle_cmd(V1_CMD_TOGGLE_LIGHT_PRESS);
    }

    err = queue_command(GDO_CMD_LIGHT, GDO_LIGHT_ACTION_TOGGLE, 0, 0);
    if (err == ESP_OK) {
        err = get_status();
    }

    return err;
}

/**
 * @brief Locks the GDO.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_lock(void) {
    if (g_status.lock == GDO_LOCK_STATE_LOCKED) {
        return ESP_OK;
    }

    if (g_status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
        return gdo_v1_toggle_cmd(V1_CMD_TOGGLE_LOCK_PRESS);
    }

    return queue_command(GDO_CMD_LOCK, GDO_LOCK_ACTION_LOCK, 0, 0);
}

/**
 * @brief Unlocks the GDO.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_unlock(void) {
    if (g_status.lock == GDO_LOCK_STATE_UNLOCKED) {
        return ESP_OK;
    }

    if (g_status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
        return gdo_v1_toggle_cmd(V1_CMD_TOGGLE_LOCK_PRESS);
    }

    return queue_command(GDO_CMD_LOCK, GDO_LOCK_ACTION_UNLOCK, 0, 0);
}

/**
 * @brief Toggles the lock state of the GDO.
 * @return ESP_OK on success, ESP_ERR_NOT_FOUND if current state is unknown,
 * ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
esp_err_t gdo_lock_toggle(void) {
    if (g_status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
        return gdo_v1_toggle_cmd(V1_CMD_TOGGLE_LOCK_PRESS);
    }

    return queue_command(GDO_CMD_LOCK, GDO_LOCK_ACTION_TOGGLE, 0, 0);
}

/**
 * @brief Activates the learn mode on the GDO.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails,
 * ESP_ERR_NOT_SUPPORTED if the protocol is secplus v1.
*/
esp_err_t gdo_activate_learn(void) {
    if (g_status.protocol != GDO_PROTOCOL_SEC_PLUS_V2) {
        return ESP_ERR_NOT_SUPPORTED;
    }

    esp_err_t err = queue_command(GDO_CMD_LEARN, GDO_LEARN_ACTION_ACTIVATE, 0, 0);
    if (err == ESP_OK) {
        err = get_status();
    }

    return err;
}

/**
 * @brief Deactivates the learn mode on the GDO.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails,
 * ESP_ERR_NOT_SUPPORTED if the protocol is secplus v1.
*/
esp_err_t gdo_deactivate_learn(void) {
    if (g_status.protocol != GDO_PROTOCOL_SEC_PLUS_V2) {
        return ESP_ERR_NOT_SUPPORTED;
    }

    esp_err_t err = queue_command(GDO_CMD_LEARN, GDO_LEARN_ACTION_DEACTIVATE, 0, 0);
    if (err == ESP_OK) {
        err = get_status();
    }

    return err;
}

/**
 * @brief Clears the paired devices from the GDO.
 * @param type The type of paired devices to clear.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the type is invalid, ESP_ERR_NO_MEM if the queue is full,
 * ESP_FAIL if the encoding fails, ESP_ERR_NOT_SUPPORTED if the protocol is secplus v1.
*/
esp_err_t gdo_clear_paired_devices(gdo_paired_device_type_t type) {
    esp_err_t err = ESP_OK;

    if (g_status.protocol != GDO_PROTOCOL_SEC_PLUS_V2) {
        return ESP_ERR_NOT_SUPPORTED;
    }

    if (type >= GDO_PAIRED_DEVICE_TYPE_MAX) {
        return ESP_ERR_INVALID_ARG;
    }

    if (type == GDO_PAIRED_DEVICE_TYPE_ALL) {
        err = queue_command(GDO_CMD_CLEAR_PAIRED_DEVICES, (GDO_PAIRED_DEVICE_TYPE_REMOTE - 1), 0, 0);
        if (err != ESP_OK) {
            return err;
        }

        err = queue_command(GDO_CMD_CLEAR_PAIRED_DEVICES, (GDO_PAIRED_DEVICE_TYPE_KEYPAD - 1), 0, 0);
        if (err != ESP_OK) {
            return err;
        }

        err = queue_command(GDO_CMD_CLEAR_PAIRED_DEVICES, (GDO_PAIRED_DEVICE_TYPE_WALL_CONTROL - 1), 0, 0);
        if (err != ESP_OK) {
            return err;
        }

        err = queue_command(GDO_CMD_CLEAR_PAIRED_DEVICES, (GDO_PAIRED_DEVICE_TYPE_ACCESSORY - 1), 0, 0);
        if (err != ESP_OK) {
            return err;
        }
    } else {
        err = queue_command(GDO_CMD_CLEAR_PAIRED_DEVICES, (type - 1), 0, 0);
        if (err != ESP_OK) {
            return err;
        }
    }

    // return codes from theses do not indicate command success so skip the rc check
    get_status();
    get_paired_devices(type);
    return err;
}

/**
 * @brief Sets the Security+ V2 rolling code.
 * @param rolling_code The rolling code to set.
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if the GDO is already synced.
*/
esp_err_t gdo_set_rolling_code(uint32_t rolling_code) {
    if (g_status.synced) {
        return ESP_ERR_INVALID_STATE;
    }

    g_status.rolling_code = rolling_code;
    return ESP_OK;
}

/**
 * @brief Sets the Security+ V2 client id.
 * @param client_id The client id to set.
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if the GDO is already synced.
*/
esp_err_t gdo_set_client_id(uint32_t client_id) {
    if (g_status.synced) {
        return ESP_ERR_INVALID_STATE;
    }

    g_status.client_id = client_id;
    return ESP_OK;
}

/**
 * @brief Sets the protocol to use to communicate with the GDO.
 * @param protocol The protocol to use.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the protocol is invalid,
 * ESP_ERR_INVALID_STATE if the protocol is already set.
*/
esp_err_t gdo_set_protocol(gdo_protocol_type_t protocol) {
    if (g_status.protocol > 0 && g_status.protocol < GDO_PROTOCOL_MAX) {
        return ESP_ERR_INVALID_STATE;
    }

    if (protocol < GDO_PROTOCOL_MAX) {
        g_status.protocol = protocol;
        g_protocol_forced = protocol > 0;
        return ESP_OK;
    }
    return ESP_ERR_INVALID_ARG;
}

/**
 * @brief Sets the time the door takes to open from fully closed in milliseconds.
 * @param ms The time the door takes to open from fully closed in milliseconds.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the ms is invalid.
*/
esp_err_t gdo_set_open_duration(uint16_t ms) {
    if (ms < 1000 || ms > 65000) {
        return ESP_ERR_INVALID_ARG;
    }

    g_status.open_ms = ms;
    return ESP_OK;
}

/**
 * @brief Sets the time the door takes to close from fully open in milliseconds.
 * @param ms The time the door takes to close from fully open in milliseconds.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the ms is invalid.
*/
esp_err_t gdo_set_close_duration(uint16_t ms) {
    if (ms < 1000 || ms > 65000) {
        return ESP_ERR_INVALID_ARG;
    }

    g_status.close_ms = ms;
    return ESP_OK;
}

/**
 * @brief Sets the minimum time in milliseconds to wait between sending consecutive commands.
 * @param ms The minimum time in milliseconds.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if the time is invalid.
*/
esp_err_t gdo_set_min_command_interval(uint32_t ms) {
    if (ms < 50) {
        GDO_LOGE(TAG, "Invalid minimum command interval: %" PRIu32, ms);
        return ESP_ERR_INVALID_ARG;
    }

    g_tx_delay_ms = ms;
    return ESP_OK;
}

/**
 * @brief Enables or disables the toggle only mode, may be required by openers that do not have obstruction sensors connected.
 * @param toggle_only true to enable toggle only mode, false to disable.
*/
void gdo_set_toggle_only(bool toggle_only) {
    g_status.toggle_only = toggle_only;
}

/************************************ LOCAL FUNCTIONS ************************************/

/**
 * @brief This task stated by `gdo_sync()` to sync the state of the GDO with the controller.
 * @details This task will query the GDO for the current state of the door, and device information
 * in a loop until timeout or all information is received. Once complete an event of GDO_SYNC_COMPLETE
 * is queued and The task will then delete itself. The status of the sync is stored in the g_status.synced.
*/
static void gdo_sync_task(void* arg) {
    bool synced = true;

    if (g_status.protocol != GDO_PROTOCOL_SEC_PLUS_V2) {
        uart_set_baudrate(g_config.uart_num, 1200);
        uart_set_parity(g_config.uart_num, UART_PARITY_EVEN);
        uart_flush(g_config.uart_num);
        xQueueReset(gdo_event_queue);

        if (g_protocol_forced && g_status.protocol == GDO_PROTOCOL_SEC_PLUS_V1_WITH_SMART_PANEL) {
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(V1_SMART_PANEL_SYNC_TIMEOUT_MS));
            if (g_status.door == GDO_DOOR_STATE_UNKNOWN) {
                GDO_LOGE(TAG, "Smart wall panel not detected within %" PRIu32 " ms", V1_SMART_PANEL_SYNC_TIMEOUT_MS);
                synced = false;
            } else {
                GDO_LOGI(TAG, "Smart wall panel found");
            }
            goto done;
        }

        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(2500));

        if (g_status.door == GDO_DOOR_STATE_UNKNOWN) {
            GDO_LOGW(TAG, "V1 panel not found, trying emulation");
            esp_timer_create_args_t timer_args = {
                .callback = v1_status_timer_cb,
                .arg = NULL,
                .dispatch_method = ESP_TIMER_TASK,
                .name = "v1_status_timer"
            };

            if (v1_status_timer) {
                esp_timer_stop(v1_status_timer); // a previous sync left emulation running
            }
            if (!v1_status_timer && esp_timer_create(&timer_args, &v1_status_timer) != ESP_OK) {
                GDO_LOGE(TAG, "Failed to create V1 status timer");
                v1_status_timer = NULL;
                synced = false;
                goto done;
            } else {
                uart_flush(g_config.uart_num);
                xQueueReset(gdo_event_queue);
                esp_timer_start_periodic(v1_status_timer, 250 * 1000);
            }

            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5000));

            if (g_status.door == GDO_DOOR_STATE_UNKNOWN && !g_protocol_forced) {
                GDO_LOGW(TAG, "secplus V1 panel emulation failed, trying secplus V2 panel emulation");
                esp_timer_stop(v1_status_timer);
                esp_timer_delete(v1_status_timer);
                v1_status_timer = NULL;
            } else {
                goto done;
            }
        } else {
            GDO_LOGI(TAG, "V1 panel found");
            g_status.protocol = GDO_PROTOCOL_SEC_PLUS_V1_WITH_SMART_PANEL;
            goto done;
        }
    }

    uint32_t timeout; // declared without a value: the gotos above jump over this line
    timeout = esp_timer_get_time() / 1000 + 5000;
    uint8_t sync_stage;
    sync_stage = 0;
    g_status.protocol = GDO_PROTOCOL_SEC_PLUS_V2;
    uart_set_baudrate(g_config.uart_num, 9600);
    uart_set_parity(g_config.uart_num, UART_PARITY_DISABLE);
    uart_flush(g_config.uart_num);
    xQueueReset(gdo_event_queue);

    for (;;) {
        if ((esp_timer_get_time() / 1000) > timeout) {
            synced = false;
            break;
        }

        vTaskDelay(pdMS_TO_TICKS((g_tx_delay_ms * 2 > 250) ? g_tx_delay_ms * 2 : 250));

        if (g_status.door == GDO_DOOR_STATE_UNKNOWN) {
            GDO_LOGV(TAG, "SYNC TASK: Getting status");
            get_status();
            continue;
        } else if (sync_stage < 1) {
            sync_stage = 1;
            timeout += 1000;
        }

        if (g_status.openings == 0) {
            GDO_LOGI(TAG, "SYNC TASK: Getting openings");
            get_openings();
            continue;
        } else if (sync_stage < 2) {
            sync_stage = 2;
            timeout += 1000;
        }

        if (g_status.paired_devices.total_all == GDO_PAIRED_DEVICE_COUNT_UNKNOWN) {
            GDO_LOGI(TAG, "SYNC TASK: Getting all paired devices");
            get_paired_devices(GDO_PAIRED_DEVICE_TYPE_ALL);
            continue;
        } else if (sync_stage < 3) {
            sync_stage = 3;
            timeout += 1000;
        }

        if (g_status.paired_devices.total_remotes == GDO_PAIRED_DEVICE_COUNT_UNKNOWN) {
            GDO_LOGI(TAG, "SYNC TASK: Getting remotes");
            get_paired_devices(GDO_PAIRED_DEVICE_TYPE_REMOTE);
            continue;
        } else if (sync_stage < 4) {
            sync_stage = 4;
            timeout += 1000;
        }

        if (g_status.paired_devices.total_keypads == GDO_PAIRED_DEVICE_COUNT_UNKNOWN) {
            GDO_LOGI(TAG, "SYNC TASK: Getting keypads");
            get_paired_devices(GDO_PAIRED_DEVICE_TYPE_KEYPAD);
            continue;
        } else if (sync_stage < 5) {
            sync_stage = 5;
            timeout += 1000;
        }

        if (g_status.paired_devices.total_wall_controls == GDO_PAIRED_DEVICE_COUNT_UNKNOWN) {
            GDO_LOGI(TAG, "SYNC TASK: Getting wall controls");
            get_paired_devices(GDO_PAIRED_DEVICE_TYPE_WALL_CONTROL);
            continue;
        } else if (sync_stage < 6) {
            sync_stage = 6;
            timeout += 1000;
        }

        if (g_status.paired_devices.total_accessories == GDO_PAIRED_DEVICE_COUNT_UNKNOWN) {
            GDO_LOGI(TAG, "SYNC TASK: Getting accessories");
            get_paired_devices(GDO_PAIRED_DEVICE_TYPE_ACCESSORY);
            continue;
        }

        queue_event((gdo_event_t){GDO_EVENT_PAIRED_DEVICES_UPDATE});
        break;
    }

done:
    g_status.synced = synced;

    if (synced) {
        if (g_status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
            g_status.toggle_only = true;
        }
    } else if (!g_protocol_forced) {
        g_status.protocol = (gdo_protocol_type_t)0;
    }

    queue_event((gdo_event_t){GDO_EVENT_SYNC_COMPLETE});
    gdo_sync_task_handle = NULL;
    vTaskDelete(NULL);
}

/**
 * @brief Handles the obstruction interrupt and increments the count in the stats struct.
*/
static void IRAM_ATTR obst_isr_handler(void* arg) {
    gdo_obstruction_stats_t *stats = (gdo_obstruction_stats_t*)arg;
    ++stats->count;
}

/******************************* TIMER CALLBACKS ************************************/

/**
 * @brief Runs every ~50ms and checks the count of obstruction interrupts.
 * @details 3 or more interrupts in 50ms is considered clear, 0 with the pin low is asleep,
 * and 0 with the pin high is obstructed.
 * When the obstruction state changes an event of GDO_EVENT_OBST is queued.
*/
static void obst_timer_cb(void* arg) {
    gdo_obstruction_stats_t *stats = (gdo_obstruction_stats_t*)arg;
    int64_t micros_now = esp_timer_get_time();
    gdo_obstruction_state_t obs_state = GDO_OBSTRUCTION_STATE_MAX;

    if (stats->count > 3) {
        stats->sleep_micros = 0;
        obs_state = GDO_OBSTRUCTION_STATE_CLEAR;
    } else if (stats->count == 0) {
        if (!gpio_get_level(g_config.obst_in_pin)) {
            stats->sleep_micros = micros_now;
            obs_state = GDO_OBSTRUCTION_STATE_CLEAR;
        } else if (micros_now - stats->sleep_micros > 700000) {
            obs_state = GDO_OBSTRUCTION_STATE_OBSTRUCTED;
        }
    }

    stats->count = 0;

    if (obs_state != GDO_OBSTRUCTION_STATE_MAX) {
        // update_obstruction_state() already no-ops on an unchanged state and queues
        // GDO_EVENT_OBST itself; the caller must not queue a second one (double callback).
        update_obstruction_state(obs_state);
    }
}

/**
 * @brief If we received a motion detection from the GDO it started a timer that will call this
 * after 3 seconds unless reset. This will clear the motion detected state if not reset.
*/
static void motion_detect_timer_cb(void* arg) {
    update_motion_state(GDO_MOTION_STATE_CLEAR);
}

/**
 * @brief Started when obstruction (from status) goes to obstructed. While still obstructed,
 * requests a STATUS every OBST_VERIFY_INTERVAL_MS so a desynced "obstructed" is repaired
 * even when the opener is idle and sending nothing. decode_packet applies the reply.
*/
static void obst_verify_timer_cb(void* arg) {
    if (g_status.obstruction != GDO_OBSTRUCTION_STATE_OBSTRUCTED ||
        g_status.protocol != GDO_PROTOCOL_SEC_PLUS_V2) {
        return;
    }

    GDO_LOGD(TAG, "Obstruction still set, requesting status to verify");
    get_status();
    esp_timer_start_once(obst_verify_timer, OBST_VERIFY_INTERVAL_MS * 1000);
}

/**
 * @brief Advances the door position estimate by the travel since g_door_start_moving_ms.
*/
static void integrate_door_position(void) {
    int32_t duration = (esp_timer_get_time() / 1000) - g_door_start_moving_ms;
    float direction_ms = g_status.door == GDO_DOOR_STATE_OPENING ? -g_status.open_ms : g_status.close_ms;
    float delta = (duration / direction_ms) * 10000.0f;

    g_status.door_position += delta;
    if (g_status.door_position < 0) {
        g_status.door_position = 0;
    } else if (g_status.door_position > 10000) {
        g_status.door_position = 10000;
    }

    g_door_start_moving_ms += duration;
}

/**
 * @brief For a partial-target move, clamps the estimate at the target once it is reached.
 * The motor keeps running until the scheduled STOP fires; letting the estimate sail past the
 * target is what makes a small physical overshoot look like 10%.
 * @return true if the target has been reached.
*/
static bool clamp_to_partial_target(void) {
    bool reached =
        (g_status.door == GDO_DOOR_STATE_OPENING &&
         g_status.door_target > 0 && g_status.door_position <= g_status.door_target) ||
        (g_status.door == GDO_DOOR_STATE_CLOSING &&
         g_status.door_target < 10000 && g_status.door_position >= g_status.door_target);

    if (reached) {
        // Wind the time base back by the overshoot, so a reversal of a close the opener
        // would not stop (see update_door_state) still knows how far past the target it went.
        int32_t overshoot = g_status.door_position - g_status.door_target;
        g_door_start_moving_ms -= (int32_t)((overshoot < 0 ? -overshoot : overshoot) / 10000.0f *
                                            (g_status.door == GDO_DOOR_STATE_OPENING ? g_status.open_ms : g_status.close_ms));
        g_status.door_position = g_status.door_target;
    }

    return reached;
}

/**
 * @brief Started after a partial close's STOP. If the door still reads as closing, ask the
 * opener; decode_packet() reverses the door if the reply confirms it.
*/
static void close_stop_verify_timer_cb(void* arg) {
    if (g_status.door != GDO_DOOR_STATE_CLOSING || g_status.door_target >= 10000) {
        return;
    }

    g_close_stop_verifying = true;
    get_status();
}

/**
 * @brief This timer is started when the door starts moving and will queue an event of
 * `GDO_EVENT_DOOR_POSITION_UPDATE` every 500ms until the door stops.
*/
static void door_position_sync_timer_cb(void* arg) {
    integrate_door_position();
    bool partial_target_reached = clamp_to_partial_target();

    if (g_status.door_position == 0 || g_status.door_position == 10000 || partial_target_reached) {
        esp_timer_stop(door_position_sync_timer);
    }

    queue_event((gdo_event_t){GDO_EVENT_DOOR_POSITION_UPDATE});
}

/**
 * @brief This timer is started when a command is scheduled to be sent at a specific time.
 * When the timer expires it will send the command to the GDO.
*/
static void scheduled_cmd_timer_cb(void* arg) {
    gdo_sched_cmd_args_t *args = (gdo_sched_cmd_args_t*)arg;

    if (args->door_cmd) {
        GDO_LOGI(TAG, "Scheduled door action %" PRIu32 " firing at %.2f%%",
                 args->cmd, g_status.door_position / 100.0f);
        send_door_action((gdo_door_action_t)args->cmd);
    } else {
        queue_command((gdo_command_t)args->cmd, args->nibble, args->byte1, args->byte2);
    }

    // Command timers are one-shot, delete the timer and free the args.
    esp_timer_delete(args->timer);
    free(args);
}

/**
 * @brief This timer is started when the GDO is in secplus v1 protocol and will send a status request
 * every 250ms if no wall panel is detected.
*/
static void v1_status_timer_cb(void* arg) {
    const char secplus1_cmds[] = { 0x35, 0x35, 0x35, 0x35, 0x33, 0x33, 0x53, 0x53, 0x38,
                                   0x3A, 0x3A, 0x3A, 0x39, 0x38, 0x3A, 0x38, 0x3A, 0x39, 0x3A };
    static uint8_t index = 0;
    queue_v1_command((gdo_v1_command_t)secplus1_cmds[index++]);
    if (index == 18) {
        index = 15;
    }
}

/**
 * @brief This timer is started when an event is scheduled to be sent at a specific time.
 * When the timer expires it will send the event to the main event queue.
*/
static void scheduled_event_timer_cb(void* arg) {
    gdo_sched_evt_args_t *args = (gdo_sched_evt_args_t*)arg;
    if (queue_event((gdo_event_t){args->event}) != ESP_OK) {
        GDO_LOGE(TAG, "Failed to queue scheduled event");
    }

    // Event timers are one-shot, delete the timer and free the args.
    esp_timer_delete(args->timer);
    free(arg);
}

/******************************* COMMAND FUNCTIONS ************************************/

/**
 * @brief Creates a timer to send a command at a specific time.
 * @param cmd_args A structure containing the command and arguments to send to the GDO.
 * @param time_us The time in microseconds to send the command, must be more than 50 microseconds.
*/
static esp_err_t schedule_command(gdo_sched_cmd_args_t *cmd_args, uint32_t time_us) {
    esp_err_t err = ESP_OK;
    if (!cmd_args || time_us < 50) {
        return ESP_ERR_INVALID_ARG;
    }

    /* Allocate the memory for the args and copy the data into it.
     * This is freed in the scheduled_cmd_timer_cb function.
    */
    gdo_sched_cmd_args_t *args = (gdo_sched_cmd_args_t*)malloc(sizeof(gdo_sched_cmd_args_t));
    if (!args) {
        return ESP_ERR_NO_MEM;
    }

    *args = *cmd_args;
    esp_timer_create_args_t timer_args = {
        .callback = scheduled_cmd_timer_cb,
        .arg = args,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "scheduled_cmd_timer"
    };

    err = esp_timer_create(&timer_args, &args->timer);
    if (err != ESP_OK) {
        free(args);
        return err;
    }

    err = esp_timer_start_once(args->timer, time_us);
    if (err != ESP_OK) {
        free(args);
    }

    return err;
}

/**
 * @brief Creates a timer to send an event at a specific time.
 * @param event The event to send to the main event queue.
 * @param time_us The time in microseconds to send the event, must be more than 50 microseconds.
*/
static esp_err_t schedule_event(gdo_event_type_t event, uint32_t time_us) {
    esp_err_t err = ESP_OK;
    if (time_us < 50) {
        return ESP_ERR_INVALID_ARG;
    }

    gdo_sched_evt_args_t *event_arg = (gdo_sched_evt_args_t*)malloc(sizeof(gdo_sched_evt_args_t));
    if (!event_arg) {
        return ESP_ERR_NO_MEM;
    }

    event_arg->event = event;
    esp_timer_create_args_t timer_args = {
        .callback = scheduled_event_timer_cb,
        .arg = event_arg,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "scheduled_event_timer"
    };

    err = esp_timer_create(&timer_args, &event_arg->timer);
    if (err != ESP_OK) {
        free(event_arg);
        return err;
    }

    err = esp_timer_start_once(event_arg->timer, time_us);
    if (err != ESP_OK) {
        free(event_arg);
    }

    return err;
}

/**
 * @brief Secplus V1 only has toggle commands, this function queues a press and its release together.
 * @details The release goes into the TX queue right behind the press, so no other press (light, door,
 * lock) can be sent while this button is held. The TX task spaces transmissions at least g_tx_delay_ms
 * apart, which keeps the press held for g_tx_delay_ms as before. (Upstream scheduled the release on a
 * timer, so a second press queued within g_tx_delay_ms was sent before the first release.)
 * @param cmd The press command to send to the GDO.
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if the driver is not initialized,
 * ESP_ERR_NO_MEM if the queue cannot take both press and release.
*/
static esp_err_t gdo_v1_toggle_cmd(gdo_v1_command_t cmd) {
    if (!gdo_tx_queue) {
        return ESP_ERR_INVALID_STATE;
    }
    // Both or neither: a press without its release would leave the button held.
    if (uxQueueSpacesAvailable(gdo_tx_queue) < 2) {
        return ESP_ERR_NO_MEM;
    }

    esp_err_t err = queue_v1_command(cmd);
    if (err == ESP_OK) {
        err = queue_v1_command((gdo_v1_command_t)((uint32_t)cmd + 1)); // release is always 1 higher than press
    }

    return err;
}

/**
 * @brief Wrapper for sending secplus v1 commands
 * @param command The command to send to the GDO.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full.
*/
static esp_err_t queue_v1_command(gdo_v1_command_t command) {
    return queue_command((gdo_command_t)command, 0, 0, 0);
}

/**
 * @brief Encodes and queues a command to be sent to the GDO.
 * @param command The command to send to the GDO.
 * @param nibble The nibble of the command.
 * @param byte1 The first byte of the command.
 * @param byte2 The second byte of the command.
 * @details The command is encoded into a packet and queued to be sent to the GDO.
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if the driver is not initialized,
 *  ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
static esp_err_t queue_command(gdo_command_t command, uint8_t nibble, uint8_t byte1, uint8_t byte2) {
    if (!gdo_tx_queue) {
        return ESP_ERR_INVALID_STATE;
    }

    gdo_tx_message_t message;
    message.cmd = command;
    message.sent_ms = esp_timer_get_time() / 1000;
    message.packet = (uint8_t*)malloc(19); // will be freed in the gdo_main_task
    if (!message.packet) {
        return ESP_ERR_NO_MEM;
    }

    // if we are here without a protocol defined then V1 testing failed, proceed with v2
    if (g_status.protocol == GDO_PROTOCOL_SEC_PLUS_V2) {
        uint64_t cmd = command;
        uint64_t fixed = ((cmd & ~0xff) << 24) | g_status.client_id;
        uint32_t data = (byte2 << 24) | (byte1 << 16) | (nibble << 8) | (cmd & 0xff);
        if (encode_wireline(g_status.rolling_code, fixed, data, message.packet) != 0) {
            free(message.packet);
            return ESP_FAIL;
        }

        g_status.rolling_code++;
    } else {
        *message.packet = command;
    }

    print_buffer(g_status.protocol, message.packet, true);
    if (xQueueSendToBack(gdo_tx_queue, &message, 0) == pdFALSE) {
        free(message.packet);
        return ESP_ERR_NO_MEM;
    }

    return queue_event((gdo_event_t){GDO_EVENT_TX_PENDING});
}

/**
 * @brief Transmits a packet to the GDO from the UART.
 * @param packet The packet to send to the GDO.
 * @return ESP_OK on success, other non-zero errors from the UART driver.
*/
static esp_err_t transmit_packet(uint8_t *packet) {
    esp_err_t err = ESP_OK;

    if (g_status.protocol == GDO_PROTOCOL_SEC_PLUS_V2) {
        // The packet transmission needs to start with a break, which is a low signal for approximately 13 bit times.
        // Since the UART driver does not support a break signal, we set the baud rate to 6900  and write a single
        // byte of 0x00 to simulate the break. 8 data bits + 1 start bit = ~1305us of low time, then 144us time high for the stop.
        // This is close enough to the 13 bit times required for a break.
        err = uart_set_baudrate(g_config.uart_num, 6900);
        if (err != ESP_OK) {
            return err;
        }

        uint8_t start = 0x0;
        if (uart_write_bytes(g_config.uart_num, &start, 1) < 0) {
            return ESP_FAIL;
        }

        // wait until sent then revert to 9600 baud to send the packet
        err = uart_wait_tx_done(g_config.uart_num, portMAX_DELAY);
        if (err != ESP_OK) {
            return err;
        }

        err = uart_set_baudrate(g_config.uart_num, 9600);
        if (err != ESP_OK) {
            return err;
        }

        if (uart_write_bytes(g_config.uart_num, packet, GDO_PACKET_SIZE) < 0) {
            return ESP_FAIL;
        }

        // make sure to finish this packet before returning incase there is another in the queue
        // so we don't change the baud rate in the middle of this packet
        err = uart_wait_tx_done(g_config.uart_num, portMAX_DELAY);
        if (err != ESP_OK) {
            return err;
        }

        // flush the rx buffer since it will now have the data we just sent.
        err = uart_flush_input(g_config.uart_num);
    } else { // secplus v1, just send the byte
        if (uart_write_bytes(g_config.uart_num, packet, 1) < 0) {
            return ESP_FAIL;
        }
    }

    return err;
}

/**
 * @brief Decodes a packet received from the GDO and updates the status.
 * @param packet The packet received from the GDO.
*/
static void decode_v1_packet(uint8_t *packet) {
    gdo_v1_command_t cmd = (gdo_v1_command_t)packet[0];
    uint8_t resp = packet[1];

    if (cmd == V1_CMD_QUERY_DOOR_STATUS) {
        gdo_door_state_t door_state = GDO_DOOR_STATE_UNKNOWN;
        uint8_t val = resp & 0x7;

        if (val == 0x2) {
            door_state = GDO_DOOR_STATE_OPEN;
        } else if (val == 0x5) {
            door_state = GDO_DOOR_STATE_CLOSED;
        } else if (val == 0x0 || val == 0x6) {
            door_state = GDO_DOOR_STATE_STOPPED;
        } else if (val == 0x1) {
            door_state = GDO_DOOR_STATE_OPENING;
        } else if (val == 0x4) {
            door_state = GDO_DOOR_STATE_CLOSING;
        }
        update_door_state(door_state);
    } else if (cmd == V1_CMD_QUERY_DOOR_STATUS_0x37) {
        queue_v1_command(V1_CMD_QUERY_OTHER_STATUS);
    } else if (cmd == V1_CMD_QUERY_OTHER_STATUS) {
        update_light_state((gdo_light_state_t)((resp >> 2) & 1));
        update_lock_state((gdo_lock_state_t)((~resp >> 3) & 1));
    } else if (cmd == V1_CMD_OBSTRUCTION) {
        g_status.obst_raw = (int16_t)resp;
        update_obstruction_state((resp & V1_OBST_BIT_OBSTRUCTED) ? GDO_OBSTRUCTION_STATE_OBSTRUCTED
                                                                 : GDO_OBSTRUCTION_STATE_CLEAR);
    } else if (cmd == V1_CMD_TOGGLE_DOOR_PRESS) {
        update_button_state(GDO_BUTTON_STATE_PRESSED);
    } else if (cmd == V1_CMD_TOGGLE_DOOR_RELEASE ) {
        update_button_state(GDO_BUTTON_STATE_RELEASED);
    } else {
        GDO_LOGD(TAG, "Unhandled command: %02x, resp: %02x", cmd, resp);
    }
}

/**
 * @brief Decodes a packet received from the GDO and updates the status.
 * @param packet The packet received from the GDO.
 * @return true if the packet was a valid frame sent by another device on the bus.
*/
static bool decode_packet(uint8_t *packet) {
    uint32_t rolling = 0;
    uint64_t fixed = 0;
    uint32_t data = 0;
    uint32_t time_now = esp_timer_get_time() / 1000;

    // Anchor for the STATUS stale-clear guard: the last time obstruction state was settled
    // by a *status-class* signal (STATUS bit or PAIR_3_RESP).
    static uint32_t last_obstruction_time = 0;
    // Anchor for the OBST_1 edge debounce. Deliberately separate from last_obstruction_time:
    // STATUS frames arrive continuously and unrelated to beam edges, so anchoring the edge
    // debounce to them lets a routine STATUS clear swallow a genuine break edge that happens
    // to land within OBST_EDGE_DEBOUNCE_MS of it, inverting the toggle phase. Only real
    // obstruction *edges* stamp this: an OBST_1 toggle, or an authoritative 0x0e/0x09 (whose
    // trailing clear-edge OBST_1 ~471ms later must still be suppressed).
    static uint32_t last_obst_edge_time = 0;
    // Set once the opener has confirmed a *sustained* obstruction (PAIR_3_RESP 0x0e or a
    // STATUS obstructed bit). While set, OBST_1 repeats are ignored and the clear is taken
    // from PAIR_3_RESP 0x09 / the STATUS bit rather than from an OBST_1 toggle.
    static bool obst_confirmed = false;
    // Armed by an authoritative PAIR_3_RESP 0x09 clear; consumed by the single trailing
    // clear-edge OBST_1 that follows it. One-shot and time-bounded (see
    // OBST_TRAILING_EDGE_WINDOW_MS) so it cannot swallow a later genuine obstruction.
    static bool obst_trailing_edge_pending = false;

    if (decode_wireline(packet, &rolling, &fixed, &data) != 0) {
        GDO_LOGD(TAG, "Failed to decode wireline frame; dropping");
        return false;
    }

    data &= ~0xf000;

    if ((fixed & 0xFFFFFFFF) == g_status.client_id) { // my commands
        GDO_LOGE(TAG, "received mine: rolling=%07" PRIx32 " fixed=%010" PRIx64 " data=%08" PRIx32, rolling, fixed, data);
        return false;
    } else {
        GDO_LOGI(TAG, "received rolling=%07" PRIx32 " fixed=%010" PRIx64 " data=%08" PRIx32, rolling, fixed, data);
    }

    gdo_command_t cmd = (gdo_command_t)(((fixed >> 24) & 0xf00) | (data & 0xff));
    uint8_t nibble = (data >> 8) & 0xff;
    uint8_t byte1 = (data >> 16) & 0xff;
    uint8_t byte2 = (data >> 24) & 0xff;

    GDO_LOGI(TAG, "cmd=%03x (%s) byte2=%02x byte1=%02x nibble=%01x", cmd, cmd_to_string(cmd), byte2, byte1, nibble);

    if (cmd == GDO_CMD_STATUS) {
        if (g_close_stop_verifying && nibble == GDO_DOOR_STATE_CLOSING && g_status.door_target < 10000) {
            GDO_LOGW(TAG, "Opener ignored STOP while closing; reversing to stop at %.2f%% on the way up",
                     g_status.door_target / 100.0f);
            g_close_reversing = true;
            send_door_action(g_status.toggle_only ? GDO_DOOR_ACTION_TOGGLE : GDO_DOOR_ACTION_OPEN);
        }
        g_close_stop_verifying = false;
        update_door_state((gdo_door_state_t)nibble);
        update_light_state((gdo_light_state_t)((byte2 >> 1) & 1));
        update_lock_state((gdo_lock_state_t)(byte2 & 1));
        update_learn_state((gdo_learn_state_t)((byte2 >> 5) & 1));
        if (g_config.obst_from_status) {
            // The STATUS obstruction bit (active-low: 1 = clear) lags the beam by ~4.4s
            // (issue #28), so it is a backstop, not a fast path. Trust "obstructed"
            // immediately (fail-safe). Only accept "clear" once a sustained obstruction
            // has been confirmed, on the first frame after boot, or once enough time has
            // passed that the bit is no longer racing a fresh OBST_1 trip -- that last
            // case lets a stale bit repair a desynced state without cancelling a real trip.
            gdo_obstruction_state_t status_obst = (gdo_obstruction_state_t)((byte1 >> 6) & 1);
            if (status_obst == GDO_OBSTRUCTION_STATE_OBSTRUCTED) {
                obst_confirmed = true;
                last_obstruction_time = time_now;
                update_obstruction_state(GDO_OBSTRUCTION_STATE_OBSTRUCTED);
            } else if (obst_confirmed ||
                       g_status.obstruction == GDO_OBSTRUCTION_STATE_MAX ||
                       time_now - last_obstruction_time > OBST_STATUS_CLEAR_GUARD_MS) {
                obst_confirmed = false;
                last_obstruction_time = time_now;
                update_obstruction_state(GDO_OBSTRUCTION_STATE_CLEAR);
            }
        }
    } else if (cmd == GDO_CMD_LIGHT) {
        handle_light_action((gdo_light_action_t)nibble);
    } else if (cmd == GDO_CMD_DOOR_ACTION) {
        update_button_state((gdo_button_state_t)((byte1 & 1) == 1) ?
                             GDO_BUTTON_STATE_PRESSED : GDO_BUTTON_STATE_RELEASED);
    } else if (cmd == GDO_CMD_MOTION) {
        update_motion_state(GDO_MOTION_STATE_DETECTED);
    } else if (cmd == GDO_CMD_OPENINGS) {
        update_openings(nibble, ((byte1 << 8) | byte2));
    } else if (cmd == GDO_CMD_SET_TTC) {
        update_ttc((byte1 << 8) | byte2);
    } else if (cmd == GDO_CMD_PAIRED_DEVICES) {
        update_paired_devices((gdo_paired_device_type_t)nibble, byte2);
    } else if (cmd == GDO_CMD_BATTERY_STATUS) {
        update_battery_state((gdo_battery_state_t)byte1);
    } else if (cmd == GDO_CMD_OBST_1) {
        /*
         * OBST_1 fires on both the trip and the clear edge with identical payload, and is
         * the only signal for brief/intermittent obstructions -- the STATUS bit and
         * PAIR_3_RESP only track *continuous* obstruction (issue #28) -- so we toggle on it.
         * Guarded three ways: OBST_EDGE_DEBOUNCE_MS collapses the ~74ms retransmit; a
         * one-shot flag absorbs the clear edge trailing an authoritative 0x09 (so it cannot
         * re-assert obstructed); and once a sustained obstruction is confirmed we stop
         * toggling entirely -- the clear then comes from 0x09/STATUS, not an OBST_1.
         */
        if (g_config.obst_from_status && obst_trailing_edge_pending &&
            time_now - last_obst_edge_time < OBST_TRAILING_EDGE_WINDOW_MS) {
            // The clear edge for an obstruction already cleared by 0x09. Absorb it once,
            // and re-anchor the debounce so this edge's own ~74ms retransmits fall inside
            // it -- otherwise the retransmit would fall through and toggle obstructed back on.
            obst_trailing_edge_pending = false;
            last_obst_edge_time = time_now;
        } else if (g_config.obst_from_status && !obst_confirmed &&
            time_now - last_obst_edge_time > OBST_EDGE_DEBOUNCE_MS) {
            obst_trailing_edge_pending = false;
            update_obstruction_state(g_status.obstruction == GDO_OBSTRUCTION_STATE_OBSTRUCTED ?
                                     GDO_OBSTRUCTION_STATE_CLEAR : GDO_OBSTRUCTION_STATE_OBSTRUCTED);
            last_obst_edge_time = time_now;
            // Also arm the STATUS stale-clear guard: the STATUS bit trails the beam by
            // ~4.4s, so without this a stale "clear" bit would cancel a fresh OBST_1 trip.
            last_obstruction_time = time_now;
        }
    } else if (g_config.obst_from_status && cmd == GDO_CMD_PAIR_3_RESP) {
        /*
         * The opener's explicit confirmed-obstruction edge markers for a *sustained*
         * obstruction, ~3.7s after the physical edge (issue #28). Authoritative: they also
         * repair an OBST_1 toggle desync. The 0x09 clear branch was previously dropped,
         * which left long obstructions with no explicit clear -- the root of issue #27.
         */
        if (byte1 == 0x0e) {
            GDO_LOGI(TAG, "Long duration obstruction detected");
            obst_confirmed = true;
            last_obstruction_time = time_now;
            last_obst_edge_time = time_now;
            update_obstruction_state(GDO_OBSTRUCTION_STATE_OBSTRUCTED);
        } else if (byte1 == 0x09) {
            GDO_LOGI(TAG, "Long duration obstruction cleared");
            obst_confirmed = false;
            last_obstruction_time = time_now;
            // Anchor and arm the one-shot suppression of the physical clear edge that
            // trails this marker (bench-measured 471ms and 734ms), so it cannot toggle
            // obstructed straight back on.
            last_obst_edge_time = time_now;
            obst_trailing_edge_pending = true;
            update_obstruction_state(GDO_OBSTRUCTION_STATE_CLEAR);
        }
    } else {
        GDO_LOGD(TAG, "Unhandled command: %03x (%s)", cmd, cmd_to_string(cmd));
    }

    return true;
}

/**
 * @brief Main task that handles all the events from the UART and other tasks.
*/
static void gdo_main_task(void* arg) {
    uint8_t rx_buffer[RX_BUFFER_SIZE * 2]; // double the size to prevent overflow
    uint16_t rx_buf_index = 0;
    uint8_t rx_pending = 0;
    gdo_tx_message_t tx_message = {};
    gdo_event_t event = {};
    gdo_cb_event_t cb_event = GDO_CB_EVENT_MAX;
    esp_err_t err = ESP_OK;
    uint32_t last_tx_time = 0;
    // Set when the Sec+ v2 RX stream was flushed to realign it after a framing error.
    bool fetch_status = false;
    uint32_t last_status_ms = 0;
    uint32_t last_rx_ms = esp_timer_get_time() / 1000;
    bool heartbeat_pending = false;
    uint32_t heartbeat_ms = 0;

    for (;;) {
        // The flush may have dropped a frame; the opener normally retransmits it, but ask
        // for status in case it didn't. Rate-limited since each request spends a rolling
        // code, and skipped before sync since the sync task is already querying the opener.
        if (fetch_status) {
            fetch_status = false;
            uint32_t now = esp_timer_get_time() / 1000;
            if (g_status.synced && now - last_status_ms >= RX_RESYNC_STATUS_INTERVAL_MS) {
                GDO_LOGW(TAG, "RX stream misaligned, flushed and requesting status");
                err = get_status();
                if (err == ESP_OK) {
                    last_status_ms = now;
                } else {
                    GDO_LOGE(TAG, "Failed to request status after RX resync: %s", esp_err_to_name(err));
                }
            }
        }

        TickType_t wait = portMAX_DELAY;
        if (g_status.synced && g_status.protocol == GDO_PROTOCOL_SEC_PLUS_V2) {
            uint32_t now = esp_timer_get_time() / 1000;
            if (!heartbeat_pending && now - last_rx_ms >= HEARTBEAT_INTERVAL_MS) {
                GDO_LOGI(TAG, "Opener idle for %" PRIu32 "s, requesting status", (now - last_rx_ms) / 1000);
                heartbeat_pending = true;
                heartbeat_ms = now;
                err = get_status();
                if (err != ESP_OK) {
                    GDO_LOGE(TAG, "Failed to request heartbeat status: %s", esp_err_to_name(err));
                }
            }

            if (heartbeat_pending && now - heartbeat_ms >= HEARTBEAT_REPLY_TIMEOUT_MS) {
                GDO_LOGE(TAG, "No reply from the opener, resyncing");
                heartbeat_pending = false;
                // Breaks from a floating line are never followed by data, so this would
                // otherwise stay non-zero and hold every sync command in the collision check.
                rx_pending = 0;
                g_status.synced = false;
                g_status.door = GDO_DOOR_STATE_UNKNOWN;
                g_status.openings = 0;
                memset(&g_status.paired_devices, GDO_PAIRED_DEVICE_COUNT_UNKNOWN, sizeof(g_status.paired_devices));
                err = gdo_sync();
                if (err != ESP_OK) {
                    GDO_LOGE(TAG, "Failed to start resync: %s", esp_err_to_name(err));
                }
            } else {
                uint32_t due = heartbeat_pending ? heartbeat_ms + HEARTBEAT_REPLY_TIMEOUT_MS
                                                 : last_rx_ms + HEARTBEAT_INTERVAL_MS;
                // Absolute deadlines, since a disconnected line reads as busy and the probe's
                // 150ms collision retries keep the queue from ever going quiet. +1 so a
                // sub-tick remainder doesn't spin on a zero timeout.
                wait = pdMS_TO_TICKS(due - now) + 1;
            }
        }

        if (xQueueReceive(gdo_event_queue, (void*)&event, wait)) {
            cb_event = GDO_CB_EVENT_MAX;

            switch ((int)event.gdo_event) {
            case UART_BREAK:
                // All messages from the GDO start with a break if using V2 protocol.
                if (g_status.protocol == GDO_PROTOCOL_SEC_PLUS_V2) {
                    ++rx_pending;
                }
                break;
            case UART_DATA: {
                uint16_t rx_packet_size = event.uart_event.size;
                if (!g_status.protocol) {
                    if (rx_packet_size == 2) {
                        GDO_LOGD(TAG, "Received 2 bytes, using protocol V1");
                        g_status.protocol = GDO_PROTOCOL_SEC_PLUS_V1;
                    } else if (rx_packet_size == 20 || rx_packet_size == 19 || rx_pending) {
                        GDO_LOGD(TAG, "Received %u bytes, using protocol V2", rx_packet_size);
                        g_status.protocol = GDO_PROTOCOL_SEC_PLUS_V2;
                    } else {
                        GDO_LOGD(TAG, "Received %u bytes, unknown protocol", rx_packet_size);
                        uart_flush(g_config.uart_num);
                    }
                }

                if (g_status.protocol == GDO_PROTOCOL_SEC_PLUS_V2) {
                    if (!rx_pending) {
                        // got a packet without a break first?
                        GDO_LOGI(TAG, "Unexpected data; received %u bytes, %s", rx_packet_size,
                                 rx_packet_size >= GDO_PACKET_SIZE ? "processing" : "ignoring");
                        if (rx_packet_size >= GDO_PACKET_SIZE) {
                            // If we have a usable packet then we should process it incase we just missed the break.
                            rx_pending++;
                        }
                    }

                    if (rx_packet_size < GDO_PACKET_SIZE) {
                        GDO_LOGW(TAG, "Ignoring RX packet size %u, pending: %u", rx_packet_size, rx_pending);
                        uart_read_bytes(g_config.uart_num, rx_buffer, rx_packet_size, 0);
                        if (rx_pending) {
                            --rx_pending;
                        }
                        break;
                    }

                    if (rx_packet_size > GDO_PACKET_SIZE) {
                        GDO_LOGW(TAG, "Oversized packet received: %u bytes, messages pending: %u", rx_packet_size, rx_pending);
                        // Sometimes the break is interperated as a 0 byte and added to the packet
                        // So lets just dump the first byte(s) until we have our packet size.
                        while (rx_packet_size > GDO_PACKET_SIZE) {
                            if (uart_read_bytes(g_config.uart_num, rx_buffer, 1, 0) < 0) {
                                GDO_LOGI(TAG, "RX buffer read error, flushing");
                                uart_flush(g_config.uart_num);
                                rx_pending = 0;
                                break;
                            }

                            --rx_packet_size;
                        }
                    }

                    while(rx_pending) {
                        int bytes_read = uart_read_bytes(g_config.uart_num, rx_buffer, GDO_PACKET_SIZE, 0);
                        if (bytes_read == GDO_PACKET_SIZE) {
                            // check for the GDO packet start (0x55 0x01 0x00)
                            if (memcmp(rx_buffer, "\x55\x01\x00", 3) != 0) {
                                GDO_LOGE(TAG, "RX data signature error: 0x%02x%02x%02x", rx_buffer[0], rx_buffer[1], rx_buffer[2]);
                                // Every later read would straddle two frames; flush to land the
                                // next one on a frame boundary.
                                uart_flush_input(g_config.uart_num);
                                rx_pending = 0;
                                fetch_status = true;
                                break;
                            }

                            print_buffer(g_status.protocol, rx_buffer, false);
                            if (decode_packet(rx_buffer)) {
                                last_rx_ms = esp_timer_get_time() / 1000;
                                heartbeat_pending = false;
                            }
                        } else if (bytes_read > 0) {
                            // Consumed part of a frame, so the next read would start mid-frame.
                            GDO_LOGE(TAG, "RX short read, %d bytes, %u pending messages.", bytes_read, rx_pending);
                            uart_flush_input(g_config.uart_num);
                            rx_pending = 0;
                            fetch_status = true;
                            break;
                        } else {
                            // Nothing buffered, so the stream is still aligned. rx_pending over-counts
                            // when line noise produces extra breaks, or when transmit_packet() flushed
                            // bytes whose UART events are still queued.
                            GDO_LOGD(TAG, "RX buffer empty, %u pending messages.", rx_pending);
                        }
                        --rx_pending;
                    }
                } else if (g_status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
                    GDO_LOGV(TAG, "RX Secplus V1 data packet; %u bytes", rx_packet_size);
                    int bytes_read = uart_read_bytes(g_config.uart_num, rx_buffer + rx_buf_index, rx_packet_size, 0);
                    if (bytes_read < 0) {
                        GDO_LOGE(TAG, "RX buffer read error");
                        rx_buf_index = 0;
                        break;
                    }

                    rx_buf_index += bytes_read;
                    uint8_t i = 0;
                    while (i < rx_buf_index) {
                        uint8_t pkt[2] = {rx_buffer[i], 0};
                        if (pkt[0] <= V1_CMD_MIN || pkt[0] >= V1_CMD_MAX) {
                            i++;
                            continue;
                        }

                        if (pkt[0] > V1_CMD_TOGGLE_MAX) { // Process command with response (two byte)
                            if (i + 1 < rx_buf_index) {
                                pkt[1] = rx_buffer[++i];
                            } else { // Incomplete packet, stop here and wait for more data
                                break;
                            }
                        }

                        i++;
                        print_buffer(g_status.protocol, pkt, false);
                        decode_v1_packet(pkt);
                    }

                    if (i < rx_buf_index) { // There are still unprocessed bytes in the buffer
                        memmove(rx_buffer, &rx_buffer[i], rx_buf_index - i);
                        rx_buf_index -= i;
                    } else {
                        rx_buf_index = 0;
                    }
                }

                break;
            }
            case UART_PARITY_ERR:
                GDO_LOGD(TAG, "Parity error, check wiring?");
                uart_flush_input(g_config.uart_num);
                rx_buf_index = 0;
                break;
            case UART_BUFFER_FULL:
                GDO_LOGE(TAG, "RX buffer full, flushing.");
                uart_flush_input(g_config.uart_num);
                xQueueReset(gdo_event_queue);
                rx_buf_index = 0;
                break;
            case UART_FIFO_OVF:
                GDO_LOGE(TAG, "RX FIFO overflow, flushing.");
                uart_flush_input(g_config.uart_num);
                rx_buf_index = 0;
                xQueueReset(gdo_event_queue);
                break;
            case GDO_EVENT_TX_PENDING: {
                uint32_t now = esp_timer_get_time() / 1000;
                if (now - last_tx_time < g_tx_delay_ms) {
                    GDO_LOGD(TAG, "TX pending, waiting, %" PRIu32 "ms since last TX", now - last_tx_time);
                    err = schedule_event(GDO_EVENT_TX_PENDING,(g_tx_delay_ms - (now - last_tx_time)) * 1000);
                    if (err != ESP_OK) {
                        GDO_LOGE(TAG, "Failed to schedule TX pending event, %s", esp_err_to_name(err));
                    }
                    break;
                }

                if (rx_pending || gpio_get_level(g_config.uart_rx_pin)) {
                    // If not synced yet just delete the message as the sync loop will resend it
                    if (!g_status.synced) {
                        xQueueReceive(gdo_tx_queue, &tx_message, 0);
                        free(tx_message.packet);
                        break;
                    }

                    GDO_LOGD(TAG, "Collision detected, requeuing command");
                    // Wait 150ms for the collision to clear
                    if (schedule_event(GDO_EVENT_TX_PENDING, 150 * 1000) != ESP_OK) {
                        GDO_LOGE(TAG, "Failed to requeue command");
                    }
                    break;
                }

                err = ESP_OK;
                if (xQueueReceive(gdo_tx_queue, &tx_message, 0) == pdTRUE) {
                    if (now - tx_message.sent_ms > 3000) {
                        err = ESP_ERR_TIMEOUT;
                    } else {
                        uint8_t retry_count = 2;
                        do {
                            err = transmit_packet(tx_message.packet);
                        } while (err != ESP_OK && --retry_count);
                    }

                    free(tx_message.packet);
                } else {
                    GDO_LOGE(TAG, "TX queue empty, no message to send.");
                    err = ESP_ERR_INVALID_ARG;
                }

                if (err != ESP_OK) {
                    GDO_LOGE(TAG, "Failed to TX message: %s - %s", g_status.protocol == GDO_PROTOCOL_SEC_PLUS_V2 ?
                             cmd_to_string(tx_message.cmd) : v1_cmd_to_string((gdo_v1_command_t)tx_message.cmd), esp_err_to_name(err));
                    // TODO: send message to app about the failure
                } else {
                    GDO_LOGD(TAG, "Sent command: %s", g_status.protocol == GDO_PROTOCOL_SEC_PLUS_V2 ?
                             cmd_to_string(tx_message.cmd) : v1_cmd_to_string((gdo_v1_command_t)tx_message.cmd));
                    last_tx_time = esp_timer_get_time() / 1000;
                }

                break;
            }
            case GDO_EVENT_SYNC_COMPLETE:
                cb_event = GDO_CB_EVENT_SYNCED;
                break;
            case GDO_EVENT_OBST:
                cb_event = GDO_CB_EVENT_OBSTRUCTION;
                break;
            case GDO_EVENT_DOOR_POSITION_UPDATE:
                cb_event = GDO_CB_EVENT_DOOR_POSITION;
                break;
            case GDO_EVENT_LIGHT_UPDATE:
                cb_event = GDO_CB_EVENT_LIGHT;
                break;
            case GDO_EVENT_LOCK_UPDATE:
                cb_event = GDO_CB_EVENT_LOCK;
                break;
            case GDO_EVENT_MOTOR_UPDATE:
                cb_event = GDO_CB_EVENT_MOTOR;
                break;
            case GDO_EVENT_BUTTON_UPDATE:
                cb_event = GDO_CB_EVENT_BUTTON;
                break;
            case GDO_EVENT_BATTERY_UPDATE:
                cb_event = GDO_CB_EVENT_BATTERY;
                break;
            case GDO_EVENT_LEARN_UPDATE:
                cb_event = GDO_CB_EVENT_LEARN;
                break;
            case GDO_EVENT_OPENINGS_UPDATE:
                cb_event = GDO_CB_EVENT_OPENINGS;
                break;
            case GDO_EVENT_MOTION_UPDATE:
                cb_event = GDO_CB_EVENT_MOTION;
                break;
            case GDO_EVENT_TTC_UPDATE:
                cb_event = GDO_CB_EVENT_TTC;
                break;
            case GDO_EVENT_PAIRED_DEVICES_UPDATE:
                cb_event = GDO_CB_EVENT_PAIRED_DEVICES;
                break;
            case GDO_EVENT_DOOR_OPEN_DURATION_MEASUREMENT:
                cb_event = GDO_CB_EVENT_OPEN_DURATION_MEASUREMENT;
                break;
            case GDO_EVENT_DOOR_CLOSE_DURATION_MEASUREMENT:
                cb_event = GDO_CB_EVENT_CLOSE_DURATION_MEASUREMENT;
                break;
            default:
                GDO_LOGD(TAG, "Unhandled gdo event: %d", event.gdo_event);
                break;
            }

            if (cb_event < GDO_CB_EVENT_MAX && g_event_callback) {
                g_event_callback(&g_status, cb_event, g_user_cb_arg);
            }
        }
    }

    vTaskDelete(NULL);
}

/******************************* STATUS FUNCTIONS ************************************/

static void update_door_state(const gdo_door_state_t door_state) {
    static int64_t start_opening;
    static int64_t start_closing;

    if (door_state >= GDO_DOOR_STATE_MAX) {
        GDO_LOGE(TAG, "Invalid door state %d; requesting status", door_state);
        get_status();
        return;
    }

    if (door_state == g_status.door) {
        return;
    }

    bool was_door_unknown = g_status.door == GDO_DOOR_STATE_UNKNOWN;

    GDO_LOGD(TAG, "Door state: %s", gdo_door_state_to_string(door_state));

    bool close_reversed = g_close_reversing && door_state == GDO_DOOR_STATE_OPENING;
    g_close_reversing = false;
    if (door_state != GDO_DOOR_STATE_CLOSING) {
        esp_timer_stop(close_stop_verify_timer);
        g_close_stop_verifying = false;
    }

    if (!g_status.open_ms) {
        if (door_state == GDO_DOOR_STATE_OPENING && g_status.door == GDO_DOOR_STATE_CLOSED) {
            start_opening = esp_timer_get_time();
        }
        if (door_state == GDO_DOOR_STATE_OPEN && g_status.door == GDO_DOOR_STATE_OPENING && start_opening != 0) {
            g_status.open_ms = (uint16_t)((esp_timer_get_time() - start_opening) / 1000ULL);
            GDO_LOGV(TAG, "Open time: %u", g_status.open_ms);
            queue_event((gdo_event_t){GDO_EVENT_DOOR_OPEN_DURATION_MEASUREMENT});
        }
        if (door_state == GDO_DOOR_STATE_STOPPED) {
            start_opening = -1;
        }
    }

    if (!g_status.close_ms) {
        if (door_state == GDO_DOOR_STATE_CLOSING && g_status.door == GDO_DOOR_STATE_OPEN) {
            start_closing = esp_timer_get_time();
        }
        if (door_state == GDO_DOOR_STATE_CLOSED && g_status.door == GDO_DOOR_STATE_CLOSING && start_closing != 0) {
            g_status.close_ms = (uint16_t)((esp_timer_get_time() - start_closing) / 1000ULL);
            GDO_LOGV(TAG, "Close time: %u", g_status.close_ms);
            queue_event((gdo_event_t){GDO_EVENT_DOOR_CLOSE_DURATION_MEASUREMENT});
        }
        if (door_state == GDO_DOOR_STATE_STOPPED) {
            start_closing = -1;
        }
    }

    if (door_state == GDO_DOOR_STATE_OPENING || door_state == GDO_DOOR_STATE_CLOSING) {
        update_motor_state(GDO_MOTOR_STATE_ON);
        if (g_status.door_position >= 0 && g_status.close_ms > 0 && g_status.open_ms > 0) {
            if (g_door_start_moving_ms) { // reversed without stopping first
                integrate_door_position();
            }
            g_door_start_moving_ms = (uint32_t)(esp_timer_get_time() / 1000);
            esp_timer_stop(door_position_sync_timer);
            if (esp_timer_start_periodic(door_position_sync_timer, 500 * 1000) != ESP_OK) {
                GDO_LOGE(TAG, "Failed to start door position sync timer");
            }
        }

        if (door_state == GDO_DOOR_STATE_OPENING && g_status.door_target >= g_status.door_position) {
            g_status.door_target = 0;
        } else if (door_state == GDO_DOOR_STATE_CLOSING && g_status.door_target <= g_status.door_position) {
            g_status.door_target = 10000;
        }

        if (close_reversed && g_status.door_target > 0 && g_status.door_target < g_status.door_position) {
            uint32_t up_ms = (uint32_t)((g_status.door_position - g_status.door_target) / 10000.0f * g_status.open_ms);
            uint32_t stop_delay_ms = up_ms > MOVE_TO_TARGET_STOP_LATENCY_MS ? up_ms - MOVE_TO_TARGET_STOP_LATENCY_MS : 1;
            GDO_LOGI(TAG, "Reversed at %.2f%%: STOP scheduled at +%" PRIu32 "ms",
                     g_status.door_position / 100.0f, stop_delay_ms);
            gdo_sched_cmd_args_t args = {
                .cmd = (uint32_t)GDO_DOOR_ACTION_STOP,
                .door_cmd = true,
            };
            if (schedule_command(&args, stop_delay_ms * 1000) != ESP_OK) {
                GDO_LOGE(TAG, "Failed to schedule STOP after reversing");
            }
        }

        g_status.last_move_direction = door_state;
    } else {
        esp_timer_stop(door_position_sync_timer);

        if (door_state == GDO_DOOR_STATE_STOPPED) {
            if (g_status.door_position < 0) {
                GDO_LOGW(TAG, "Unknown door position");
            } else if (g_door_start_moving_ms) { // count the travel since the last 500ms tick
                integrate_door_position();
                clamp_to_partial_target();
            }
        } else if (door_state == GDO_DOOR_STATE_OPEN) {
            g_status.door_position = 0;
        } else if (door_state == GDO_DOOR_STATE_CLOSED) {
            g_status.door_position = 10000;
            if (g_status.protocol == GDO_PROTOCOL_SEC_PLUS_V2) {
                gdo_sched_cmd_args_t args = {
                    .cmd = (uint32_t)GDO_CMD_GET_OPENINGS,
                };
                esp_err_t err = schedule_command(&args, 250 * 1000);
                if (err != ESP_OK) {
                    GDO_LOGE(TAG, "Failed to schedule openings refresh: %s", esp_err_to_name(err));
                }
            }
        } else {
            GDO_LOGE(TAG, "Unknown door state: %d", door_state);
            get_status();
            return;
        }

        g_door_start_moving_ms = 0;
        update_motor_state(GDO_MOTOR_STATE_OFF);
        g_status.door_target = g_status.door_position;
    }

    g_status.door = door_state;

    if (was_door_unknown && g_status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
        if (gdo_sync_task_handle) {
            xTaskNotifyGive(gdo_sync_task_handle);
        } else if (g_protocol_forced &&
                   g_status.protocol == GDO_PROTOCOL_SEC_PLUS_V1_WITH_SMART_PANEL &&
                   !g_status.synced) {
            // The panel came up after the sync task gave up, and nothing else retries
            GDO_LOGI(TAG, "Smart wall panel found after sync timeout");
            g_status.synced = true;
            g_status.toggle_only = true;
            queue_event((gdo_event_t){GDO_EVENT_SYNC_COMPLETE});
        }
    }

    queue_event((gdo_event_t){GDO_EVENT_DOOR_POSITION_UPDATE});
}

/**
 * @brief Gets the total number of paired devices with the GDO for the specified type.
 * @param type The type of paired devices to get the total for.
*/
static void get_paired_devices(gdo_paired_device_type_t type) {
    if (type >= GDO_PAIRED_DEVICE_TYPE_MAX) {
        GDO_LOGE(TAG, "Invalid paired device type");
        return;
    }

    queue_command(GDO_CMD_GET_PAIRED_DEVICES, type, 0, 0);
}

/************************************ INLINE UTILITIES **********************************/

/**
 * @brief Gets the current status of the GDO.
*/
inline static esp_err_t get_status() {
    // Security+ 1.0 has no status request: the wall panel (or the emulation timer) polls
    // status. Like learn and clear-paired, this is a Security+ 2.0-only command.
    if (g_status.protocol != GDO_PROTOCOL_SEC_PLUS_V2) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    return queue_command(GDO_CMD_GET_STATUS, 0, 0, 0);
}

/**
 * @brief Gets the current total openings of the GDO.
*/
inline static esp_err_t get_openings() {
    return queue_command(GDO_CMD_GET_OPENINGS,0, 0, 0);
}

/**
 * @brief Sends a door action command to the GDO.
 * @param action The action to send to the GDO.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the queue is full, ESP_FAIL if the encoding fails.
*/
inline static esp_err_t send_door_action(gdo_door_action_t action) {
    esp_err_t err = ESP_OK;
    if (g_status.protocol & GDO_PROTOCOL_SEC_PLUS_V1) {
        return gdo_v1_toggle_cmd(V1_CMD_TOGGLE_DOOR_PRESS);
    } else {
        err = queue_command(GDO_CMD_DOOR_ACTION, action, 1, 1);
        if (err == ESP_OK) {
            --g_status.rolling_code; // only increment after the second command
            err = queue_command(GDO_CMD_DOOR_ACTION, action, 0, 1);
        }
    }

    return err;
}

/**
 * @brief Updates the local light state and queues an event if it has changed.
 * @param light_state The new light state to update to.
*/
inline static void update_light_state(gdo_light_state_t light_state) {
    if (light_state == g_status.light) {
        return;
    }

    GDO_LOGD(TAG, "Light state: %s", gdo_light_state_to_string(light_state));
    g_status.light = light_state;
    queue_event((gdo_event_t){GDO_EVENT_LIGHT_UPDATE});
}

/**
 * @brief Updates the local lock state and queues an event if it has changed.
 * @param lock_state The new lock state to update to.
*/
inline static void update_lock_state(gdo_lock_state_t lock_state) {
    if (lock_state == g_status.lock) {
        return;
    }

    GDO_LOGD(TAG, "Lock state: %s", gdo_lock_state_to_string(lock_state));
    g_status.lock = lock_state;
    queue_event((gdo_event_t){GDO_EVENT_LOCK_UPDATE});
}

/**
 * @brief Updates the local obstruction state and queues an event if it has changed.
 * @param obstruction_state The new obstruction state to update to.
*/
inline static void update_obstruction_state(gdo_obstruction_state_t obstruction_state) {
    if (obstruction_state == g_status.obstruction) {
        return;
    }

    GDO_LOGD(TAG, "Obstruction state: %s", gdo_obstruction_state_to_string(obstruction_state));
    g_status.obstruction = obstruction_state;
    queue_event((gdo_event_t){GDO_EVENT_OBST});

    // (Re)start the verify poll from this trip, so its first STATUS lands past the lag.
    if (obstruction_state == GDO_OBSTRUCTION_STATE_OBSTRUCTED && obst_verify_timer) {
        esp_timer_stop(obst_verify_timer);
        esp_timer_start_once(obst_verify_timer, OBST_VERIFY_INTERVAL_MS * 1000);
    }
}

/**
 * @brief Updates the local learn state and queues an event if it has changed.
 * Also gets the total paired devices if the learn state changed to inactive to check for new paired devices.
 * @param learn_state The new learn state to update to.
*/
inline static void update_learn_state(gdo_learn_state_t learn_state) {
    if (learn_state == g_status.learn) {
        return;
    }

    GDO_LOGD(TAG, "Learn state: %s", gdo_learn_state_to_string(learn_state));
    g_status.learn = learn_state;
    queue_event((gdo_event_t){GDO_EVENT_LEARN_UPDATE});
    if (learn_state == GDO_LEARN_STATE_INACTIVE && g_status.protocol == GDO_PROTOCOL_SEC_PLUS_V2) {
        get_paired_devices(GDO_PAIRED_DEVICE_TYPE_ALL);
    }
}

/**
 * @brief Handles the light state when it was changed by a command from the GDO.
 * @param light_action The action the GDO sent to change the light state.
*/
inline static void handle_light_action(gdo_light_action_t light_action) {
    gdo_light_state_t light_state = g_status.light;
    switch(light_action) {
    case GDO_LIGHT_ACTION_OFF:
        light_state = GDO_LIGHT_STATE_OFF;
        break;
    case GDO_LIGHT_ACTION_ON:
        light_state = GDO_LIGHT_STATE_ON;
        break;
    case GDO_LIGHT_ACTION_TOGGLE:
        if (light_state < GDO_LIGHT_STATE_MAX) {
            light_state = light_state == GDO_LIGHT_STATE_OFF ? GDO_LIGHT_STATE_ON : GDO_LIGHT_STATE_OFF;
        }
        break;
    default:
        light_state = GDO_LIGHT_STATE_MAX;
        break;
    }

    update_light_state(light_state);
}

/**
 * @brief Handles the lock state when it was changed by a command from the GDO.
 * @param lock_action The action the GDO sent to change the lock state.
*/
inline static void handle_lock_action(gdo_lock_action_t lock_action) {
    gdo_lock_state_t lock_state = g_status.lock;
    switch(lock_action) {
    case GDO_LOCK_ACTION_LOCK:
        lock_state = GDO_LOCK_STATE_LOCKED;
        break;
    case GDO_LOCK_ACTION_UNLOCK:
        lock_state = GDO_LOCK_STATE_UNLOCKED;
        break;
    case GDO_LOCK_ACTION_TOGGLE:
        if (lock_state < GDO_LOCK_STATE_MAX) {
            lock_state = lock_state == GDO_LOCK_STATE_LOCKED ? GDO_LOCK_STATE_UNLOCKED : GDO_LOCK_STATE_LOCKED;
        }
        break;
    default:
        lock_state = GDO_LOCK_STATE_MAX;
        break;
    }

    update_lock_state(lock_state);
}

/**
 * @brief Updates the local motor state and queues an event if it has changed.
 * @param motor_state The new motor state to update to.
*/
inline static void update_motor_state(gdo_motor_state_t motor_state) {
    GDO_LOGD(TAG, "Motor state: %s", gdo_motor_state_to_string(motor_state));
    if (motor_state != g_status.motor) {
        g_status.motor = motor_state;
        queue_event((gdo_event_t){GDO_EVENT_MOTOR_UPDATE});
    }
}

/**
 * @brief Updates the local button state and queues an event if it has changed.
 * @param button_state The new button state to update to.
*/
inline static void update_button_state(gdo_button_state_t button_state) {
    GDO_LOGD(TAG, "Button state: %s", gdo_button_state_to_string(button_state));
    if (button_state == GDO_BUTTON_STATE_RELEASED) {
        get_status();
    }

    if (button_state != g_status.button) {
        g_status.button = button_state;
        queue_event((gdo_event_t){GDO_EVENT_BUTTON_UPDATE});
    }
}

/**
 * @brief Updates the local motion state and queues an event if it has changed.
 * Also starts a timer to clear the motion state if not reset.
 * @param motion_state The new motion state to update to.
 * @details Motion is a Security+ 2.0 only concept. `gdo_sync_task()` probes for a V2
 * opener by optimistically setting the protocol to V2 and running the V2 decoder against
 * a bus that may still turn out to be V1, so the protocol alone does not prove we are
 * talking to a V2 opener; only a completed sync does. Without the `synced` check a
 * corrupt V1 frame that happens to satisfy the wireline signature and parity checks can
 * decode as GDO_CMD_MOTION and publish a motion event on an opener that has no motion
 * sensor at all.
*/
inline static void update_motion_state(gdo_motion_state_t motion_state) {
    if (g_status.protocol != GDO_PROTOCOL_SEC_PLUS_V2 || !g_status.synced) {
        GDO_LOGD(TAG, "Ignoring motion state on unsynced or non-secplus-v2 opener");
        return;
    }

    GDO_LOGD(TAG, "Motion state: %s", gdo_motion_state_to_string(motion_state));
    if (motion_state == GDO_MOTION_STATE_DETECTED) {
        esp_timer_stop(motion_detect_timer);
        esp_timer_start_once(motion_detect_timer, 3000 * 1000);
    }

    if (g_status.motion != motion_state) {
        g_status.motion = motion_state;
        queue_event((gdo_event_t){GDO_EVENT_MOTION_UPDATE});
    }

    get_status();
}

/**
 * @brief Updates the local openings count and queues an event if it has changed.
 * @param flag The flag from the GDO to indicate if the openings count is from our request.
 * @param count The new openings count to update to.
*/
inline static void update_openings(uint8_t flag, uint16_t count) {
    GDO_LOGD(TAG, "Openings: %u", count);
    if (flag == 0 || g_status.openings != 0) {
        if (g_status.openings != count) {
            g_status.openings = count;
            queue_event((gdo_event_t){GDO_EVENT_OPENINGS_UPDATE});
        }
    }
    // Ignoring openings, not from our request
}

/**
 * @brief Updates the local TTC and queues an event if it has changed.
 * @param ttc The new TTC to update to.
*/
inline static void update_ttc(uint16_t ttc) {
    GDO_LOGD(TAG, "TTC: %u", ttc);
    if (g_status.ttc_seconds != ttc) {
        g_status.ttc_seconds = ttc;
        queue_event((gdo_event_t){GDO_EVENT_TTC_UPDATE});
    }
}

/**
 * @brief Updates the local paired devices count and queues an event if it has changed.
 * @param type The type of paired devices to update.
*/
inline static void update_paired_devices(gdo_paired_device_type_t type, uint8_t count) {
    GDO_LOGD(TAG, "Paired devices: %u", count);
    bool changed = false;
    if (type == GDO_PAIRED_DEVICE_TYPE_ALL && g_status.paired_devices.total_all != count) {
        changed = true;
        g_status.paired_devices.total_all = count;
    } else if (type == GDO_PAIRED_DEVICE_TYPE_REMOTE && g_status.paired_devices.total_remotes != count) {
        changed = true;
        g_status.paired_devices.total_remotes = count;
    } else if (type == GDO_PAIRED_DEVICE_TYPE_KEYPAD && g_status.paired_devices.total_keypads != count) {
        changed = true;
        g_status.paired_devices.total_keypads = count;
    } else if (type == GDO_PAIRED_DEVICE_TYPE_WALL_CONTROL && g_status.paired_devices.total_wall_controls != count) {
        changed = true;
        g_status.paired_devices.total_wall_controls = count;
    } else if (type == GDO_PAIRED_DEVICE_TYPE_ACCESSORY && g_status.paired_devices.total_accessories != count) {
        changed = true;
        g_status.paired_devices.total_accessories = count;
    }

    if (g_status.synced && changed) {
        queue_event((gdo_event_t){GDO_EVENT_PAIRED_DEVICES_UPDATE});
    }
}

/**
 * @brief Updates the local battery state and queues an event if it has changed.
 * @param battery_state The new battery state to update to.
*/
inline static void update_battery_state(gdo_battery_state_t battery_state) {
    GDO_LOGD(TAG, "Battery state: %s", gdo_battery_state_to_string(battery_state));
    if (battery_state != g_status.battery) {
        g_status.battery = battery_state;
        queue_event((gdo_event_t){GDO_EVENT_BATTERY_UPDATE});
    }
}

/**
 * @brief Queues an event to the event queue.
 * @param event The event to queue.
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if the gdo event queue hasn't been created yet,
 * ESP_ERR_NO_MEM if the queue is full.
*/
inline static esp_err_t queue_event(gdo_event_t event) {
    if (!gdo_event_queue) {
        GDO_LOGE(TAG, "Event Queue not created!");
        return ESP_ERR_INVALID_STATE;
    }

    if (xQueueSend(gdo_event_queue, &event, 0) == pdFALSE) {
        GDO_LOGE(TAG, "Event Queue Full!");
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

const char *gdo_door_state_str[] = {
    "Unknown",
    "Open",
    "Closed",
    "Stopped",
    "Opening",
    "Closing",
};

const char *gdo_light_state_str[] = {
    "Off",
    "On",
    "Unknown",
};

const char *gdo_lock_state_str[] = {
    "Unlocked",
    "Locked",
    "Unknown",
};

const char *gdo_motion_state_str[] = {
    "Clear",
    "Detected",
    "Unknown",
};

const char *gdo_obstruction_state_str[] = {
    "Obstructed",
    "Clear",
    "Unknown",
};

const char *gdo_motor_state_str[] = {
    "Off",
    "On",
    "Unknown",
};

const char *gdo_button_state_str[] = {
    "Pressed",
    "Released",
    "Unknown",
};

const char *gdo_battery_state_str[] = {
    "Unknown",
    "Charging",
    "Full",
};

const char *gdo_learn_state_str[] = {
    "Inactive",
    "Active",
    "Unknown",
};

const char *gdo_paired_device_type_str[] = {
    "All",
    "Remote",
    "Keypad",
    "Wall Control",
    "Accessory",
    "Unknown",
};

const char *gdo_light_action_str[] = {
    "Off",
    "On",
    "Toggle",
    "Unknown",
};

const char *gdo_lock_action_str[] = {
    "Unlock",
    "Lock",
    "Toggle",
    "Unknown",
};

const char *gdo_door_action_str[] = {
    "Close",
    "Open",
    "Toggle",
    "Stop",
    "Unknown",
};

const char *gdo_protocol_type_str[] = {
    "Unknown",
    "Security+ 1.0",
    "Security+ 2.0",
    "Security+ 1.0 with smart panel",
};

const char* cmd_to_string(gdo_command_t cmd) {
    switch (cmd) {
        case GDO_CMD_GET_STATUS:
            return "GET_STATUS";
        case GDO_CMD_STATUS:
            return "STATUS";
        case GDO_CMD_OBST_1:
            return "OBST_1";
        case GDO_CMD_OBST_2:
            return "OBST_2";
        case GDO_CMD_BATTERY_STATUS:
            return "BATTERY_STATUS";
        case GDO_CMD_PAIR_3:
            return "PAIR_3";
        case GDO_CMD_PAIR_3_RESP:
            return "PAIR_3_RESP";
        case GDO_CMD_LEARN:
            return "LEARN";
        case GDO_CMD_LOCK:
            return "LOCK";
        case GDO_CMD_DOOR_ACTION:
            return "DOOR_ACTION";
        case GDO_CMD_LIGHT:
            return "LIGHT";
        case GDO_CMD_MOTOR_ON:
            return "MOTOR_ON";
        case GDO_CMD_MOTION:
            return "MOTION";
        case GDO_CMD_GET_PAIRED_DEVICES:
            return "GET_PAIRED_DEVICES";
        case GDO_CMD_PAIRED_DEVICES:
            return "PAIRED_DEVICES";
        case GDO_CMD_CLEAR_PAIRED_DEVICES:
            return "CLEAR_PAIRED_DEVICES";
        case GDO_CMD_LEARN_1:
            return "LEARN_1";
        case GDO_CMD_PING:
            return "PING";
        case GDO_CMD_PING_RESP:
            return "PING_RESP";
        case GDO_CMD_PAIR_2:
            return "PAIR_2";
        case GDO_CMD_PAIR_2_RESP:
            return "PAIR_2_RESP";
        case GDO_CMD_SET_TTC:
            return "SET_TTC";
        case GDO_CMD_CANCEL_TTC:
            return "CANCEL_TTC";
        case GDO_CMD_TTC:
            return "TTC";
        case GDO_CMD_GET_OPENINGS:
            return "GET_OPENINGS";
        case GDO_CMD_OPENINGS:
            return "OPENINGS";
        default:
            return "UNKNOWN";
    }
}

const char* v1_cmd_to_string(gdo_v1_command_t cmd) {
    switch (cmd) {
        case V1_CMD_TOGGLE_DOOR_PRESS:
            return "TOGGLE_DOOR_PRESS";
        case V1_CMD_TOGGLE_DOOR_RELEASE:
            return "TOGGLE_DOOR_RELEASE";
        case V1_CMD_TOGGLE_LIGHT_PRESS:
            return "TOGGLE_LIGHT_PRESS";
        case V1_CMD_TOGGLE_LIGHT_RELEASE:
            return "TOGGLE_LIGHT_RELEASE";
        case V1_CMD_TOGGLE_LOCK_PRESS:
            return "TOGGLE_LOCK_PRESS";
        case V1_CMD_TOGGLE_LOCK_RELEASE:
            return "TOGGLE_LOCK_RELEASE";
        case V1_CMD_QUERY_DOOR_STATUS_0x37:
            return "QUERY_DOOR_STATUS_0x37";
        case V1_CMD_QUERY_DOOR_STATUS:
            return "QUERY_DOOR_STATUS";
        case V1_CMD_OBSTRUCTION:
            return "OBSTRUCTION";
        case V1_CMD_QUERY_OTHER_STATUS:
            return "QUERY_OTHER_STATUS";
        default:
            return "UNKNOWN";
    }
}

void print_buffer(gdo_protocol_type_t protocol, uint8_t* buf, bool is_tx) {
    if (protocol == GDO_PROTOCOL_SEC_PLUS_V2) {
        GDO_LOGD(TAG, "%s: "
                 "[%02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X]",
                 is_tx ? "TX" : "RX",
                 buf[0], buf[1], buf[2], buf[3], buf[4], buf[5], buf[6], buf[7], buf[8], buf[9],
                 buf[10], buf[11], buf[12],buf[13], buf[14], buf[15], buf[16], buf[17], buf[18]);
    } else if (is_tx) {
        GDO_LOGD(TAG, "TX [%02X]", buf[0]);
    } else {
        GDO_LOGD(TAG, "RX [%02X %02X]", buf[0], buf[1]);
    }
}

/*
 * Bounds-clamped table lookup. Packet-derived values are routed through these
 * helpers, so any out-of-range index (corrupt frame, unmapped opener state)
 * must return a safe sentinel rather than reading past the end of the table.
 * The count is derived from the array itself so it stays correct if entries
 * are added or removed.
 */
#define GDO_STR_LOOKUP(arr, idx) \
    (((size_t)(idx) < (sizeof(arr) / sizeof((arr)[0])) ? (arr)[(idx)] : "Invalid"))

const char* gdo_door_state_to_string(gdo_door_state_t state) {
    return GDO_STR_LOOKUP(gdo_door_state_str, state);
}

const char* gdo_light_state_to_string(gdo_light_state_t state) {
    return GDO_STR_LOOKUP(gdo_light_state_str, state);
}

const char* gdo_lock_state_to_string(gdo_lock_state_t state) {
    return GDO_STR_LOOKUP(gdo_lock_state_str, state);
}

const char* gdo_motion_state_to_string(gdo_motion_state_t state) {
    return GDO_STR_LOOKUP(gdo_motion_state_str, state);
}

const char* gdo_obstruction_state_to_string(gdo_obstruction_state_t state) {
    return GDO_STR_LOOKUP(gdo_obstruction_state_str, state);
}

const char* gdo_motor_state_to_string(gdo_motor_state_t state) {
    return GDO_STR_LOOKUP(gdo_motor_state_str, state);
}

const char* gdo_button_state_to_string(gdo_button_state_t state) {
    return GDO_STR_LOOKUP(gdo_button_state_str, state);
}

const char* gdo_battery_state_to_string(gdo_battery_state_t state) {
    // gdo_battery_state_t holds the opener's wire values (0, 0x6, 0x8), not
    // sequential indices, so it cannot index gdo_battery_state_str[] directly.
    switch (state) {
        case GDO_BATT_STATE_UNKNOWN:  return gdo_battery_state_str[0];
        case GDO_BATT_STATE_CHARGING: return gdo_battery_state_str[1];
        case GDO_BATT_STATE_FULL:     return gdo_battery_state_str[2];
        default:                      return "Invalid";
    }
}

const char* gdo_learn_state_to_string(gdo_learn_state_t state) {
    return GDO_STR_LOOKUP(gdo_learn_state_str, state);
}

const char* gdo_paired_device_type_to_string(gdo_paired_device_type_t type) {
    return GDO_STR_LOOKUP(gdo_paired_device_type_str, type);
}

const char* gdo_light_action_to_string(gdo_light_action_t action) {
    return GDO_STR_LOOKUP(gdo_light_action_str, action);
}

const char* gdo_lock_action_to_string(gdo_lock_action_t action) {
    return GDO_STR_LOOKUP(gdo_lock_action_str, action);
}

const char* gdo_door_action_to_string(gdo_door_action_t action) {
    return GDO_STR_LOOKUP(gdo_door_action_str, action);
}

const char* gdo_protocol_type_to_string(gdo_protocol_type_t protocol) {
    return GDO_STR_LOOKUP(gdo_protocol_type_str, protocol);
}

} /* namespace door2 */

const gdo_api_t gdo_api_door2 = {
    .init = door2::gdo_init,
    .deinit = door2::gdo_deinit,
    .start = door2::gdo_start,
    .get_status = door2::gdo_get_status,
    .sync = door2::gdo_sync,
    .door_open = door2::gdo_door_open,
    .door_close = door2::gdo_door_close,
    .door_stop = door2::gdo_door_stop,
    .door_toggle = door2::gdo_door_toggle,
    .door_move_to_target = door2::gdo_door_move_to_target,
    .light_on = door2::gdo_light_on,
    .light_off = door2::gdo_light_off,
    .light_toggle = door2::gdo_light_toggle,
    .lock = door2::gdo_lock,
    .unlock = door2::gdo_unlock,
    .lock_toggle = door2::gdo_lock_toggle,
    .activate_learn = door2::gdo_activate_learn,
    .deactivate_learn = door2::gdo_deactivate_learn,
    .clear_paired_devices = door2::gdo_clear_paired_devices,
    .set_rolling_code = door2::gdo_set_rolling_code,
    .set_client_id = door2::gdo_set_client_id,
    .set_protocol = door2::gdo_set_protocol,
    .set_open_duration = door2::gdo_set_open_duration,
    .set_close_duration = door2::gdo_set_close_duration,
    .set_min_command_interval = door2::gdo_set_min_command_interval,
    .set_toggle_only = door2::gdo_set_toggle_only,
    .door_state_to_string = door2::gdo_door_state_to_string,
    .light_state_to_string = door2::gdo_light_state_to_string,
    .lock_state_to_string = door2::gdo_lock_state_to_string,
    .motion_state_to_string = door2::gdo_motion_state_to_string,
    .obstruction_state_to_string = door2::gdo_obstruction_state_to_string,
    .motor_state_to_string = door2::gdo_motor_state_to_string,
    .button_state_to_string = door2::gdo_button_state_to_string,
    .learn_state_to_string = door2::gdo_learn_state_to_string,
    .protocol_type_to_string = door2::gdo_protocol_type_to_string,
};

/* ================================================================================================
 * util
 * ================================================================================================ */
/*
 * util - small shared helpers.
 */

void jsonAppendEscaped(String &out, const char *s) {
    out += '"';
    for (const char *p = s; p && *p; p++) {
        unsigned char c = (unsigned char)*p;
        switch (c) {
        case '"': out += "\\\""; break;
        case '\\': out += "\\\\"; break;
        case '\n': out += "\\n"; break;
        case '\r': out += "\\r"; break;
        case '\t': out += "\\t"; break;
        default:
            if (c < 0x20) {
                char esc[8];
                snprintf(esc, sizeof(esc), "\\u%04x", c);
                out += esc;
            } else {
                out += (char)c;
            }
        }
    }
    out += '"';
}

String jsonString(const char *s) {
    String out;
    jsonAppendEscaped(out, s);
    return out;
}

bool timeIsValid() {
    return time(nullptr) > 1704067200; /* 2024-01-01 */
}

String formatTimestamp(uint32_t epoch, uint32_t uptimeS) {
    char buf[32];
    if (epoch > 1704067200UL) {
        time_t t = (time_t)epoch;
        struct tm tmv;
        localtime_r(&t, &tmv);
        strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", &tmv);
    } else {
        snprintf(buf, sizeof(buf), "+%lus", (unsigned long)uptimeS);
    }
    return String(buf);
}

String formatUptime(uint32_t seconds) {
    char buf[32];
    snprintf(buf, sizeof(buf), "%lud %02lu:%02lu:%02lu", (unsigned long)(seconds / 86400), (unsigned long)((seconds / 3600) % 24),
             (unsigned long)((seconds / 60) % 60), (unsigned long)(seconds % 60));
    return String(buf);
}

String deviceIdHex() {
    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    char buf[13];
    snprintf(buf, sizeof(buf), "%02X%02X%02X%02X%02X%02X", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    return String(buf);
}

void macToText(const uint8_t mac[6], char *out, size_t outSize) {
    snprintf(out, outSize, "%02X:%02X:%02X:%02X:%02X:%02X", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

static int hexNibble(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

bool textToMac(const char *text, uint8_t out[6]) {
    if (!text || strlen(text) != 17) {
        return false;
    }
    for (int i = 0; i < 6; i++) {
        int hi = hexNibble(text[i * 3]);
        int lo = hexNibble(text[i * 3 + 1]);
        if (hi < 0 || lo < 0 || (i < 5 && text[i * 3 + 2] != ':')) {
            return false;
        }
        out[i] = (uint8_t)(hi * 16 + lo);
    }
    return true;
}

bool parseLogLines(const char *text, uint16_t &out) {
    if (!text || !*text) {
        return false;
    }
    uint32_t n = 0;
    for (const char *p = text; *p; p++) {
        if (*p < '0' || *p > '9' || n > LOG_LINES_MAX_SETTING) {
            return false;
        }
        n = n * 10 + (uint32_t)(*p - '0');
    }
    if (n < 1 || n > LOG_LINES_MAX_SETTING) {
        return false;
    }
    out = (uint16_t)n;
    return true;
}

/* ================================================================================================
 * logbuf
 * ================================================================================================ */
/*
 * logbuf - persistent log of at most LOG_LINES_MAX_SETTING (10) lines, stored in NVS.
 *
 * The board uses the core's standard no_fs partition table, which has no log partition, so
 * the log lives in the NVS partition (namespace LOG_NVS_NAMESPACE). There are exactly 10 slot
 * keys "r0".."r9"; record N goes to slot N % 10, so writing line N overwrites line N - 10 and
 * the log can never hold more than 10 lines. NVS does its own wear levelling and writes each
 * entry atomically. Each record still carries a sequence number and CRC.
 *
 * log.lines (1..10) is how many lines are kept: when it is below 10, slots holding lines older
 * than the newest log.lines are erased after every write, on boot and when log.lines changes.
 */

#define LOG_MAGIC 0x4C47u

struct __attribute__((packed)) LogRecord {
    uint16_t magic;
    uint16_t crc;
    uint32_t seq;
    uint32_t epoch;
    uint32_t uptimeLevel; /* uptime seconds in bits 0..27, level in bits 28..31 */
    char text[LOG_TEXT_MAX];
};
static_assert(sizeof(LogRecord) == LOG_RECORD_SIZE, "log record size");

struct LogQueueItem {
    uint8_t level;
    uint32_t epoch;
    uint32_t uptimeS;
    char text[LOG_TEXT_MAX];
};

static nvs_handle_t s_logNvs;
static bool s_logNvsOpen;
static uint32_t s_nextSeq = 1;
static QueueHandle_t s_logQueue;
static SemaphoreHandle_t s_flashMutex;
static volatile uint8_t s_level = LL_INFO;
static volatile uint16_t s_lines = 10;
static std::atomic<uint32_t> s_dropped{0};
static std::atomic<uint32_t> s_suppressed{0};
static bool s_flashOk;
static vprintf_like_t s_origVprintf;

static const char kLevelChar[4] = {'E', 'W', 'I', 'D'};

static uint16_t crc16(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static uint16_t recordCrc(const LogRecord &r) {
    return crc16((const uint8_t *)&r + 4, sizeof(LogRecord) - 4);
}

static bool recordValid(const LogRecord &r) {
    return r.magic == LOG_MAGIC && r.seq != 0xFFFFFFFFu && r.seq != 0 && recordCrc(r) == r.crc;
}

static void slotKey(uint32_t slot, char key[4]) {
    key[0] = 'r';
    key[1] = (char)('0' + (slot % LOG_LINES_MAX_SETTING));
    key[2] = '\0';
}

/* Reads one slot; true only for a complete record with a good CRC. */
static bool readSlot(uint32_t slot, LogRecord &r) {
    char key[4];
    slotKey(slot, key);
    size_t len = sizeof(r);
    return nvs_get_blob(s_logNvs, key, &r, &len) == ESP_OK && len == sizeof(r) && recordValid(r);
}

/* Erases every slot that is empty of a valid record or holds a line older than the newest
 * `keep` lines. Caller holds s_flashMutex. Returns false when NVS refuses. */
static bool trimLocked(uint16_t keep) {
    if (!s_logNvsOpen) {
        return false;
    }
    uint32_t newest = s_nextSeq - 1;
    LogRecord r;
    bool changed = false;
    for (uint32_t slot = 0; slot < LOG_LINES_MAX_SETTING; slot++) {
        char key[4];
        slotKey(slot, key);
        size_t len = 0;
        if (nvs_get_blob(s_logNvs, key, nullptr, &len) != ESP_OK) {
            continue; /* no such key */
        }
        if (readSlot(slot, r) && newest >= r.seq && newest - r.seq < keep) {
            continue;
        }
        esp_err_t e = nvs_erase_key(s_logNvs, key);
        if (e != ESP_OK && e != ESP_ERR_NVS_NOT_FOUND) {
            return false;
        }
        changed = true;
    }
    return !changed || nvs_commit(s_logNvs) == ESP_OK;
}

static void flashWrite(const LogQueueItem &item) {
    if (!s_flashOk) {
        return;
    }
    LogRecord r;
    memset(&r, 0, sizeof(r));
    r.magic = LOG_MAGIC;
    r.epoch = item.epoch;
    r.uptimeLevel = (item.uptimeS & 0x0FFFFFFFu) | ((uint32_t)(item.level & 0x0F) << 28);
    strncpy(r.text, item.text, sizeof(r.text));
    xSemaphoreTake(s_flashMutex, portMAX_DELAY);
    r.seq = s_nextSeq;
    r.crc = recordCrc(r);
    char key[4];
    slotKey(r.seq, key);
    if (nvs_set_blob(s_logNvs, key, &r, sizeof(r)) == ESP_OK && nvs_commit(s_logNvs) == ESP_OK) {
        s_nextSeq++;
        if (s_lines < LOG_LINES_MAX_SETTING && !trimLocked(s_lines)) {
            s_flashOk = false;
        }
    } else {
        s_flashOk = false;
    }
    xSemaphoreGive(s_flashMutex);
}

static void writerTask(void *arg) {
    (void)arg;
    uint32_t windowStart = millis();
    uint32_t writesInWindow = 0;
    LogQueueItem item;
    for (;;) {
        if (xQueueReceive(s_logQueue, &item, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        uint32_t now = millis();
        if (now - windowStart >= 60000UL) {
            if (s_suppressed) {
                LogQueueItem note;
                note.level = LL_WARN;
                note.epoch = timeIsValid() ? (uint32_t)time(nullptr) : 0;
                note.uptimeS = now / 1000;
                snprintf(note.text, sizeof(note.text), "log: %lu lines not stored (rate limit)", (unsigned long)s_suppressed.load());
                s_suppressed = 0;
                flashWrite(note);
            }
            windowStart = now;
            writesInWindow = 0;
        }
        if (writesInWindow >= LOG_FLASH_WRITES_PER_MIN) {
            s_suppressed++;
            continue;
        }
        writesInWindow++;
        flashWrite(item);
    }
}

static void enqueue(uint8_t level, const char *text) {
    if (!s_logQueue) {
        return;
    }
    LogQueueItem item;
    item.level = level;
    item.uptimeS = millis() / 1000;
    item.epoch = timeIsValid() ? (uint32_t)time(nullptr) : 0;
    strlcpy(item.text, text, sizeof(item.text));
    if (xQueueSendToBack(s_logQueue, &item, 0) != pdTRUE) {
        s_dropped++;
    }
}

/* Some framework code (the Wi-Fi driver, Matter) writes one log line in several pieces: the
 * "E (123) tag: " header first, the message and newline afterwards. Pieces from the same task
 * are joined until the newline; a header from another task, or a new header, flushes what is
 * pending, so nothing is ever lost and nothing waits forever. */
static portMUX_TYPE s_pendMux = portMUX_INITIALIZER_UNLOCKED;
static char s_pend[LOG_PIECE_MAX];
static size_t s_pendLen;
static TaskHandle_t s_pendTask;
static uint8_t s_pendLevel;

static void emitIdfLine(uint8_t level, const char *line) {
    if (level > s_level) {
        return;
    }
    /* Strip "E (12345) " prefix and trailing newline. */
    const char *body = strchr(line, ')');
    body = body ? body + 1 : line;
    while (*body == ' ') {
        body++;
    }
    char clean[LOG_TEXT_MAX];
    strlcpy(clean, body, sizeof(clean));
    size_t len = strlen(clean);
    while (len && (clean[len - 1] == '\n' || clean[len - 1] == '\r' || clean[len - 1] == ' ')) {
        clean[--len] = '\0';
    }
    enqueue(level, clean);
}

/* Takes the pending piece out under the lock; returns false when there is none. */
static bool takePending(char *out, size_t outSize, uint8_t &level) {
    bool have = false;
    portENTER_CRITICAL(&s_pendMux);
    if (s_pendLen) {
        size_t n = s_pendLen < outSize - 1 ? s_pendLen : outSize - 1;
        memcpy(out, s_pend, n);
        out[n] = '\0';
        level = s_pendLevel;
        s_pendLen = 0;
        s_pendTask = nullptr;
        have = true;
    }
    portEXIT_CRITICAL(&s_pendMux);
    return have;
}

/* Captures ESP-IDF / gdolib / Matter warnings and errors into the flash log. */
static int idfLogHook(const char *fmt, va_list args) {
    char line[LOG_PIECE_MAX];
    va_list copy;
    va_copy(copy, args);
    int n = vsnprintf(line, sizeof(line), fmt, copy);
    va_end(copy);
    /* Serial is the command line only: framework messages go to the stored log, not the console. */
    if (n <= 0) {
        return n;
    }
    size_t len = strlen(line);
    bool complete = line[len - 1] == '\n';
    bool header = len > 3 && (line[0] == 'E' || line[0] == 'W') && line[1] == ' ' && line[2] == '(';
    TaskHandle_t me = xTaskGetCurrentTaskHandle();
    char joined[LOG_PIECE_MAX];
    uint8_t level = LL_WARN;

    if (header) {
        if (takePending(joined, sizeof(joined), level)) {
            emitIdfLine(level, joined); /* previous line never got its end */
        }
        uint8_t myLevel = line[0] == 'E' ? LL_ERROR : LL_WARN;
        if (complete) {
            emitIdfLine(myLevel, line);
        } else {
            portENTER_CRITICAL(&s_pendMux);
            memcpy(s_pend, line, len);
            s_pendLen = len;
            s_pendTask = me;
            s_pendLevel = myLevel;
            portEXIT_CRITICAL(&s_pendMux);
        }
        return n;
    }
    /* A continuation piece: only joined when it comes from the task that wrote the header. */
    bool mine = false;
    portENTER_CRITICAL(&s_pendMux);
    if (s_pendLen && s_pendTask == me) {
        mine = true;
        size_t room = sizeof(s_pend) - 1 - s_pendLen;
        size_t k = len < room ? len : room;
        memcpy(s_pend + s_pendLen, line, k);
        s_pendLen += k;
    }
    portEXIT_CRITICAL(&s_pendMux);
    if (mine && complete && takePending(joined, sizeof(joined), level)) {
        emitIdfLine(level, joined);
    }
    return n;
}

bool logBegin() {
    s_flashMutex = xSemaphoreCreateMutex();
    s_logQueue = xQueueCreate(LOG_QUEUE_DEPTH, sizeof(LogQueueItem));
    if (!s_flashMutex || !s_logQueue) {
        return false;
    }
    if (nvs_open(LOG_NVS_NAMESPACE, NVS_READWRITE, &s_logNvs) == ESP_OK) {
        s_logNvsOpen = true;
        uint32_t bestSeq = 0;
        LogRecord r;
        for (uint32_t slot = 0; slot < LOG_LINES_MAX_SETTING; slot++) {
            if (readSlot(slot, r) && r.seq > bestSeq) {
                bestSeq = r.seq;
            }
        }
        s_nextSeq = bestSeq + 1;
        s_flashOk = true;
    }
    if (xTaskCreatePinnedToCore(writerTask, "logw", LOG_WRITER_STACK, nullptr, 2, nullptr, tskNO_AFFINITY) != pdPASS) {
        return false;
    }
    s_origVprintf = esp_log_set_vprintf(idfLogHook);
    return s_flashOk;
}

void logSetLevel(uint8_t level) { s_level = level > (uint8_t)LL_DEBUG ? (uint8_t)LL_DEBUG : level; }

void logSetLines(uint16_t lines) {
    if (lines < 1) {
        lines = 1;
    }
    if (lines > LOG_LINES_MAX_SETTING) {
        lines = LOG_LINES_MAX_SETTING;
    }
    s_lines = lines;
    if (s_flashOk) {
        xSemaphoreTake(s_flashMutex, portMAX_DELAY);
        if (!trimLocked(lines)) {
            s_flashOk = false;
        }
        xSemaphoreGive(s_flashMutex);
    }
}

void logWrite(LogLevel level, const char *tag, const char *fmt, ...) {
    if (level > s_level) {
        return;
    }
    char msg[LOG_TEXT_MAX];
    int off = snprintf(msg, sizeof(msg), "%s: ", tag ? tag : "app");
    if (off < 0 || off >= (int)sizeof(msg)) {
        off = 0;
    }
    va_list args;
    va_start(args, fmt);
    vsnprintf(msg + off, sizeof(msg) - off, fmt, args);
    va_end(args);
    enqueue(level, msg);
}

/* Visits the newest `lines` valid records (never more than log.lines), oldest first. */
template <typename Fn> static void forEachRecent(uint16_t lines, Fn fn) {
    if (lines == 0 || lines > s_lines) {
        lines = s_lines;
    }
    if (!s_flashOk || !s_logNvsOpen) {
        return;
    }
    xSemaphoreTake(s_flashMutex, portMAX_DELAY);
    uint32_t seqs[LOG_LINES_MAX_SETTING];
    uint32_t slots[LOG_LINES_MAX_SETTING];
    uint16_t n = 0;
    LogRecord r;
    for (uint32_t slot = 0; slot < LOG_LINES_MAX_SETTING; slot++) {
        if (readSlot(slot, r)) {
            seqs[n] = r.seq;
            slots[n] = slot;
            n++;
        }
    }
    /* sort by sequence, oldest first (at most 10 entries) */
    for (uint16_t i = 1; i < n; i++) {
        for (uint16_t j = i; j > 0 && seqs[j - 1] > seqs[j]; j--) {
            uint32_t t = seqs[j]; seqs[j] = seqs[j - 1]; seqs[j - 1] = t;
            t = slots[j]; slots[j] = slots[j - 1]; slots[j - 1] = t;
        }
    }
    uint16_t first = n > lines ? (uint16_t)(n - lines) : 0;
    for (uint16_t i = first; i < n; i++) {
        if (readSlot(slots[i], r) && r.seq == seqs[i]) {
            fn(r);
        }
    }
    xSemaphoreGive(s_flashMutex);
}

static void recordText(const LogRecord &r, char *out, size_t outSize) {
    size_t n = 0;
    while (n < sizeof(r.text) && r.text[n]) {
        n++;
    }
    size_t c = n < outSize - 1 ? n : outSize - 1;
    memcpy(out, r.text, c);
    out[c] = '\0';
}

void logDump(Print &out, uint16_t lines) {
    if (!s_flashOk) {
        out.println("log partition not available");
        return;
    }
    if (lines == 0) {
        lines = s_lines;
    }
    forEachRecent(lines, [&](const LogRecord &r) {
        char text[LOG_TEXT_MAX + 1];
        recordText(r, text, sizeof(text));
        uint8_t lvl = (uint8_t)(r.uptimeLevel >> 28);
        out.printf("%c %s %s\r\n", kLevelChar[lvl > 3 ? 3 : lvl],
                   formatTimestamp(r.epoch, r.uptimeLevel & 0x0FFFFFFFu).c_str(), text);
    });
}

void logDumpJson(Print &out, uint16_t lines) {
    out.print('[');
    if (lines == 0) {
        lines = s_lines;
    }
    bool first = true;
    forEachRecent(lines, [&](const LogRecord &r) {
        char text[LOG_TEXT_MAX + 1];
        recordText(r, text, sizeof(text));
        uint8_t lvl = (uint8_t)(r.uptimeLevel >> 28);
        String item = first ? "{\"l\":\"" : ",{\"l\":\"";
        first = false;
        item += kLevelChar[lvl > 3 ? 3 : lvl];
        item += "\",\"t\":";
        jsonAppendEscaped(item, formatTimestamp(r.epoch, r.uptimeLevel & 0x0FFFFFFFu).c_str());
        item += ",\"m\":";
        jsonAppendEscaped(item, text);
        item += '}';
        out.print(item);
    });
    out.print(']');
}

bool logClear() {
    if (!s_logNvsOpen) {
        return false;
    }
    xSemaphoreTake(s_flashMutex, portMAX_DELAY);
    bool ok = nvs_erase_all(s_logNvs) == ESP_OK && nvs_commit(s_logNvs) == ESP_OK;
    s_nextSeq = 1;
    s_flashOk = ok;
    xSemaphoreGive(s_flashMutex);
    return ok;
}

bool logFlashOk() { return s_flashOk; }
uint32_t logDroppedCount() { return s_dropped.load(); }

/* ================================================================================================
 * settings
 * ================================================================================================ */
/*
 * settings - persistent, validated runtime settings (NVS backed).
 */

static const char *const kLogLevelOptions[] = {"error", "warn", "info", "debug"};
static const char *const kMatterTypeOptions[] = {"covering", "switch", "closure"};
static const char *const kProtocolOptions[] = {"v2", "v1", "v1panel", "auto"};

#define ENUM_OPTS(a) a, (uint8_t)(sizeof(a) / sizeof(a[0]))
#define NO_OPTS nullptr, 0

struct SettingDef {
    SettingInfo info;
    const char *nvsKey;
    int32_t defInt;
    const char *defStr;
};

#define DOOR_DEFS(n, nameDefault)                                                                                        \
    {{"door" #n ".name", ST_STR, 1, 24, 0, "Door name shown on the web page and in logs", NO_OPTS}, "d" #n "_name", 0,      \
     nameDefault},                                                                                                       \
    {{"door" #n ".protocol", ST_ENUM, 0, 3, 0,                                                                           \
      "Opener protocol: auto (detect, 1.0 first), v2 (Security+ 2.0), v1 (Security+ 1.0), v1panel (1.0 with smart panel)", \
      ENUM_OPTS(kProtocolOptions)}, "d" #n "_proto", DPROTO_AUTO, nullptr},                                                \
    {{"door" #n ".open_ms", ST_INT, 0, 65000, 0, "Full open travel time in ms (0 = learn on next full open)", NO_OPTS},   \
     "d" #n "_open", 0, nullptr},                                                                                         \
    {{"door" #n ".close_ms", ST_INT, 0, 65000, 0, "Full close travel time in ms (0 = learn on next full close)", NO_OPTS}, \
     "d" #n "_close", 0, nullptr},                                                                                        \
    {{"door" #n ".learn", ST_BOOL, 0, 1, 0, "Save measured travel times automatically after full runs", NO_OPTS},         \
     "d" #n "_learn", 1, nullptr},                                                                                        \
    {{"door" #n ".cmd_ms", ST_INT, 50, 1000, 0, "Minimum gap between commands sent to the opener in ms", NO_OPTS},        \
     "d" #n "_cmd", 50, nullptr},                                                                                         \
    {{"door" #n ".toggle_only", ST_BOOL, 0, 1, 0, "Send toggle instead of open/close (openers without photo eyes)",       \
      NO_OPTS}, "d" #n "_tog", 0, nullptr},                                                                               \
    {{"door" #n ".obst_status", ST_BOOL, 0, 1, SF_REBOOT, "Read obstruction from opener status packets (no black wire)",  \
      NO_OPTS}, "d" #n "_obst", 1, nullptr}

static const SettingDef kDefs[] = {
    {{"device.name", ST_STR, 1, 32, 0, "Device name (web title, Matter node label)", NO_OPTS}, "dev_name", 0, "Garage Door"},
    {{"hostname", ST_STR, 1, 32, SF_REBOOT, "Network hostname (letters, digits, dash)", NO_OPTS}, "host", 0, "garage-door"},
    {{"doors", ST_INT, 1, DOOR_MAX_COUNT, SF_REBOOT, "Number of doors connected (1 or 2)", NO_OPTS}, "doors", 2, nullptr},
    {{"wifi.ssid", ST_STR, 0, 32, SF_REBOOT, "Wi-Fi network name", NO_OPTS}, "w_ssid", 0, ""},
    {{"wifi.pass", ST_SECRET, 0, 64, SF_REBOOT, "Wi-Fi password (empty for open network)", NO_OPTS}, "w_pass", 0, ""},
    {{"wifi.portal_after", ST_INT, 0, 3600, 0, "Seconds without Wi-Fi before the setup portal opens (0 = never)",
      NO_OPTS}, "w_portal", 300, nullptr},
    {{"wifi.ap_pass", ST_SECRET, 0, 63, 0, "Setup portal password (empty = open portal, else 8-63 chars)", NO_OPTS},
     "w_appass", 0, ""},
    {{"web.pass", ST_SECRET, 0, 64, 0, "Web page password for user admin (empty = no login)", NO_OPTS}, "web_pass", 0, ""},
    {{"ntp.primary", ST_STR, 1, 63, 0, "Primary NTP server hostname", NO_OPTS}, "ntp1", 0, "time.nrc.ca"},
    {{"ntp.backup", ST_STR, 0, 63, 0, "Backup NTP server hostname (empty = none)", NO_OPTS}, "ntp2", 0, "time.chu.nrc.ca"},
    {{"ntp.interval", ST_INT, 1, 10080, 0, "NTP sync interval in minutes", NO_OPTS}, "ntp_int", 60, nullptr},
    {{"tz", ST_STR, 1, 63, 0, "POSIX time zone string", NO_OPTS}, "tz", 0, "EST5EDT,M3.2.0,M11.1.0"},
    {{"log.level", ST_ENUM, 0, 3, 0, "Lowest level written to the log", ENUM_OPTS(kLogLevelOptions)}, "log_lvl",
     LOGLVL_INFO, nullptr},
    {{"log.lines", ST_INT, 1, LOG_LINES_MAX_SETTING, 0, "Log lines kept (oldest dropped)", NO_OPTS}, "log_lines", 10,
     nullptr},
    {{"matter.type", ST_ENUM, 0, 2, SF_REBOOT,
      "Google Home device type: covering (blind, open/close/%), switch (on/off + contact), closure (Matter 1.5 garage "
      "door, open/close; re-pair after changing)",
      ENUM_OPTS(kMatterTypeOptions)}, "m_type", MATTER_TYPE_COVERING, nullptr},
    {{"matter.vendor", ST_STR, 1, 32, SF_REBOOT, "Vendor name reported to Matter", NO_OPTS}, "m_vendor", 0,
     FW_DEFAULT_VENDOR_NAME},
    {{"warn.enable", ST_BOOL, 0, 1, 0, "Flash the opener light before a remote close", NO_OPTS}, "warn_en", 1, nullptr},
    {{"warn.seconds", ST_INT, 1, 30, 0, "Seconds of light flashing before a remote close", NO_OPTS}, "warn_s", 5, nullptr},
    DOOR_DEFS(1, "Door 1"),
    DOOR_DEFS(2, "Door 2"),
    {{"wifi.roam", ST_BOOL, 0, 1, 0, "Move to a clearly stronger access point of the same network after connecting",
      NO_OPTS}, "w_roam", 1, nullptr},
    {{"wifi.bssid", ST_STR, 0, 17, SF_REBOOT,
      "Stay on this access point (AA:BB:CC:DD:EE:FF, empty = any); falls back to any if it is gone", NO_OPTS},
     "w_bssid", 0, ""},
    {{"wifi.watchdog", ST_BOOL, 0, 1, 0, "Check the network every 30 s; reconnect, then reboot, if it stops answering",
      NO_OPTS}, "w_wdt", 1, nullptr},
    {{"wifi.check_ip", ST_STR, 0, 15, 0, "Address the network check pings (empty = the gateway)", NO_OPTS}, "w_chkip", 0,
     ""},
    {{"mqtt.enable", ST_BOOL, 0, 1, 0, "Connect to an MQTT broker (Home Assistant and others)", NO_OPTS}, "mq_en", 0,
     nullptr},
    {{"mqtt.host", ST_STR, 0, 63, 0, "MQTT broker hostname or IPv4 address", NO_OPTS}, "mq_host", 0, ""},
    {{"mqtt.port", ST_INT, 1, 65535, 0, "MQTT broker TCP port", NO_OPTS}, "mq_port", 1883, nullptr},
    {{"mqtt.user", ST_STR, 0, 64, 0, "MQTT user name (empty = none)", NO_OPTS}, "mq_user", 0, ""},
    {{"mqtt.pass", ST_SECRET, 0, 64, 0, "MQTT password (empty = none)", NO_OPTS}, "mq_pass", 0, ""},
    {{"mqtt.topic", ST_STR, 0, 48, 0, "Topic prefix for this controller (empty = the hostname)", NO_OPTS}, "mq_topic", 0,
     ""},
    {{"mqtt.discovery", ST_BOOL, 0, 1, 0, "Publish Home Assistant discovery so the doors appear automatically", NO_OPTS},
     "mq_disc", 1, nullptr},
    {{"mqtt.disc_prefix", ST_STR, 1, 32, 0, "Home Assistant discovery prefix", NO_OPTS}, "mq_dpfx", 0, "homeassistant"},
    {{"mqtt.control", ST_BOOL, 0, 1, 0, "Accept door, light, lock and restart commands over MQTT (off = report only)",
      NO_OPTS}, "mq_ctl", 1, nullptr},
    {{"doors.autowire", ST_BOOL, 0, 1, 0, "Check the door wiring when a door does not answer, and correct swapped lines",
      NO_OPTS}, "autowire", 1, nullptr},
    {{"matter.faults", ST_BOOL, 0, 1, 0,
      "Report door faults to the smart home (obstruction, left open, stopped part way, did not move, no reply)",
      NO_OPTS}, "m_faults", MATTER_FAULTS_DEFAULT, nullptr},
    {{"alert.open_min", ST_INT, 0, ALERT_MIN_MAX, 0, "Minutes a door may stay open before it is a fault (0 = off)",
      NO_OPTS}, "al_open", ALERT_OPEN_MIN_DEFAULT, nullptr},
    {{"alert.partial_min", ST_INT, 0, ALERT_MIN_MAX, 0,
      "Minutes a door may stay stopped part way before it is a fault (0 = off)", NO_OPTS}, "al_part",
     ALERT_PARTIAL_MIN_DEFAULT, nullptr},
    {{"matter.alert_sensors", ST_BOOL, 0, 1, SF_REBOOT,
      "Per door left-open and part-open alert sensors in the smart home, for notification automations", NO_OPTS},
     "m_alrt", MATTER_ALERT_SENSORS_DEFAULT, nullptr},
};

static_assert(sizeof(kDefs) / sizeof(kDefs[0]) == S_COUNT, "kDefs must have one entry per SettingId");

/* Values: one int per setting, text storage only for the text settings (data RAM is scarce:
 * a text slot for every setting would waste about 2 KB). Text slots are allocated once in
 * settingsBegin(). */
typedef char SettingText[SETTING_STR_MAX + 1];
static int32_t s_ints[S_COUNT];
static int8_t s_textSlot[S_COUNT];        /* index into s_texts, -1 for non-text settings */
static SettingText *s_texts;
static SettingText s_noText;              /* stands in for non-text settings, always "" */

static char *strOf(SettingId id) {
    int8_t slot = s_textSlot[id];
    if (slot < 0 || !s_texts) {
        s_noText[0] = '\0';
        return s_noText;
    }
    return s_texts[slot];
}
static SemaphoreHandle_t s_settingsMutex;
static SettingChangedFn s_hook;
static Preferences s_prefs;
static bool s_open;

static void lock() { xSemaphoreTakeRecursive(s_settingsMutex, portMAX_DELAY); }
static void unlock() { xSemaphoreGiveRecursive(s_settingsMutex); }

static bool isStrType(SettingType t) { return t == ST_STR || t == ST_SECRET; }

static bool isDoorTravelSetting(SettingId id) {
    return id == S_D1_OPEN_MS || id == S_D1_CLOSE_MS || id == S_D2_OPEN_MS || id == S_D2_CLOSE_MS;
}

static bool hostnameLabelValid(const char *v) {
    size_t n = strlen(v);
    if (n < 1 || n > 32 || v[0] == '-' || v[n - 1] == '-') {
        return false;
    }
    for (size_t i = 0; i < n; i++) {
        char c = v[i];
        if (!(isalnum((unsigned char)c) || c == '-')) {
            return false;
        }
    }
    return true;
}

static bool dnsNameValid(const char *v) {
    size_t n = strlen(v);
    if (n < 1 || n > 63 || v[0] == '.' || v[0] == '-' || v[n - 1] == '.' || v[n - 1] == '-') {
        return false;
    }
    for (size_t i = 0; i < n; i++) {
        char c = v[i];
        if (!(isalnum((unsigned char)c) || c == '-' || c == '.')) {
            return false;
        }
    }
    return true;
}

static bool printableNoControl(const char *v) {
    for (const char *p = v; *p; p++) {
        if ((unsigned char)*p < 0x20 || (unsigned char)*p == 0x7F) {
            return false;
        }
    }
    return true;
}

static bool allHex(const char *v) {
    for (const char *p = v; *p; p++) {
        if (!isxdigit((unsigned char)*p)) {
            return false;
        }
    }
    return true;
}

/* AA:BB:CC:DD:EE:FF, hex digits either case. */
static bool macTextValid(const char *v) {
    if (strlen(v) != 17) {
        return false;
    }
    for (int i = 0; i < 17; i++) {
        if (i % 3 == 2 ? v[i] != ':' : !isxdigit((unsigned char)v[i])) {
            return false;
        }
    }
    return true;
}

static bool ipv4TextValid(const char *v) {
    int parts = 0;
    const char *p = v;
    while (*p) {
        if (!isdigit((unsigned char)*p)) {
            return false;
        }
        int val = 0, digits = 0;
        while (isdigit((unsigned char)*p)) {
            val = val * 10 + (*p - '0');
            if (++digits > 3 || val > 255) {
                return false;
            }
            p++;
        }
        parts++;
        if (*p == '.') {
            p++;
            if (!*p) {
                return false;
            }
        } else if (*p) {
            return false;
        }
    }
    return parts == 4;
}

/* MQTT topic level text: no wildcards, no spaces, no leading/trailing/double slash. */
static bool mqttTopicValid(const char *v) {
    size_t n = strlen(v);
    if (n == 0) {
        return true;
    }
    if (v[0] == '/' || v[n - 1] == '/' || strstr(v, "//")) {
        return false;
    }
    for (const char *p = v; *p; p++) {
        if (*p == '+' || *p == '#' || *p == ' ' || (unsigned char)*p > 0x7E) {
            return false;
        }
    }
    return true;
}

static bool validateStr(SettingId id, const char *v, String &err) {
    const SettingDef &d = kDefs[id];
    size_t n = strlen(v);
    if ((int32_t)n < d.info.min || (int32_t)n > d.info.max) {
        err = String(d.info.name) + ": length must be " + d.info.min + ".." + d.info.max;
        return false;
    }
    if (!printableNoControl(v)) {
        err = String(d.info.name) + ": control characters are not allowed";
        return false;
    }
    switch (id) {
    case S_HOSTNAME:
        if (!hostnameLabelValid(v)) {
            err = "hostname: letters, digits and dash only, not starting or ending with dash";
            return false;
        }
        break;
    case S_NTP_PRIMARY:
    case S_NTP_BACKUP:
        if (n == 0) {
            break;
        }
        if (!dnsNameValid(v)) {
            err = String(d.info.name) + ": must be a hostname (letters, digits, dot, dash)";
            return false;
        }
        break;
    case S_WIFI_PASS:
        if (n != 0 && n < 8) {
            err = "wifi.pass: must be empty or 8-63 characters (or 64 hex digits)";
            return false;
        }
        if (n == 64 && !allHex(v)) {
            err = "wifi.pass: a 64 character key must be hex digits";
            return false;
        }
        break;
    case S_WIFI_AP_PASS:
        if (n != 0 && n < 8) {
            err = "wifi.ap_pass: must be empty or 8-63 characters";
            return false;
        }
        break;
    case S_WIFI_BSSID:
        if (n != 0 && !macTextValid(v)) {
            err = "wifi.bssid: must be empty or AA:BB:CC:DD:EE:FF";
            return false;
        }
        break;
    case S_WIFI_CHECK_IP:
        if (n != 0 && !ipv4TextValid(v)) {
            err = "wifi.check_ip: must be empty or an IPv4 address like 192.168.1.10";
            return false;
        }
        break;
    case S_MQTT_HOST:
        if (n != 0 && !dnsNameValid(v)) {
            err = "mqtt.host: must be a hostname or IPv4 address (letters, digits, dot, dash)";
            return false;
        }
        break;
    case S_MQTT_TOPIC:
    case S_MQTT_DISC_PREFIX:
        if (!mqttTopicValid(v)) {
            err = String(d.info.name) + ": no + # or spaces, and no leading, trailing or double /";
            return false;
        }
        break;
    case S_TZ:
        for (size_t i = 0; i < n; i++) {
            if (isspace((unsigned char)v[i])) {
                err = "tz: POSIX time zone strings contain no spaces";
                return false;
            }
        }
        break;
    default:
        break;
    }
    return true;
}

static bool parseBool(const char *v, int32_t &out) {
    if (!strcasecmp(v, "1") || !strcasecmp(v, "on") || !strcasecmp(v, "true") || !strcasecmp(v, "yes") ||
        !strcasecmp(v, "enable") || !strcasecmp(v, "enabled")) {
        out = 1;
        return true;
    }
    if (!strcasecmp(v, "0") || !strcasecmp(v, "off") || !strcasecmp(v, "false") || !strcasecmp(v, "no") ||
        !strcasecmp(v, "disable") || !strcasecmp(v, "disabled")) {
        out = 0;
        return true;
    }
    return false;
}

static bool parseInt(const char *v, int32_t &out) {
    if (!v || !*v) {
        return false;
    }
    char *end = nullptr;
    long val = strtol(v, &end, 10);
    if (!end || *end != '\0') {
        return false;
    }
    if (val < INT32_MIN || val > INT32_MAX) {
        return false;
    }
    out = (int32_t)val;
    return true;
}

static bool persist(SettingId id) {
    const SettingDef &d = kDefs[id];
    if (!s_open) {
        return false;
    }
    if (isStrType(d.info.type)) {
        s_prefs.putString(d.nvsKey, strOf(id));
        /* putString() cannot report failure for an empty string, so verify by reading back. */
        return s_prefs.isKey(d.nvsKey) && s_prefs.getString(d.nvsKey, "\x01").equals(strOf(id));
    }
    return s_prefs.putInt(d.nvsKey, s_ints[id]) == sizeof(int32_t);
}

static void loadDefault(SettingId id) {
    const SettingDef &d = kDefs[id];
    if (isStrType(d.info.type)) {
        strlcpy(strOf(id), d.defStr ? d.defStr : "", sizeof(SettingText));
        s_ints[id] = 0;
    } else {
        s_ints[id] = d.defInt;
        strOf(id)[0] = '\0';
    }
}

bool settingsBegin() {
    if (!s_settingsMutex) {
        s_settingsMutex = xSemaphoreCreateRecursiveMutex();
        if (!s_settingsMutex) {
            return false;
        }
    }
    if (!s_texts) {
        int8_t n = 0;
        for (uint8_t i = 0; i < S_COUNT; i++) {
            s_textSlot[i] = isStrType(kDefs[i].info.type) ? n++ : -1;
        }
        s_texts = (SettingText *)calloc((size_t)n, sizeof(SettingText));
        if (!s_texts) {
            return false; /* text settings then read as empty; nothing is written */
        }
    }
    lock();
    s_open = s_prefs.begin("cfg", false);
    for (uint8_t i = 0; i < S_COUNT; i++) {
        SettingId id = (SettingId)i;
        const SettingDef &d = kDefs[i];
        loadDefault(id);
        if (!s_open || !s_prefs.isKey(d.nvsKey)) {
            continue;
        }
        String unused;
        if (isStrType(d.info.type)) {
            String v = s_prefs.getString(d.nvsKey, d.defStr ? d.defStr : "");
            if (v.length() <= SETTING_STR_MAX && validateStr(id, v.c_str(), unused)) {
                strlcpy(strOf((SettingId)i), v.c_str(), sizeof(SettingText));
            }
        } else {
            int32_t v = s_prefs.getInt(d.nvsKey, d.defInt);
            if (v >= d.info.min && v <= d.info.max) {
                s_ints[i] = v;
            }
        }
    }
    unlock();
    return s_open;
}

void settingsSetChangeHook(SettingChangedFn fn) { s_hook = fn; }

int32_t settingsGetInt(SettingId id) {
    lock();
    int32_t v = s_ints[id];
    unlock();
    return v;
}

bool settingsGetBool(SettingId id) { return settingsGetInt(id) != 0; }

void settingsGetStr(SettingId id, char *out, size_t outSize) {
    lock();
    strlcpy(out, strOf(id), outSize);
    unlock();
}

String settingsGetString(SettingId id) {
    char buf[SETTING_STR_MAX + 1];
    settingsGetStr(id, buf, sizeof(buf));
    return String(buf);
}

const SettingInfo &settingsInfo(SettingId id) { return kDefs[id].info; }

bool settingsSetInt(SettingId id, int32_t value, String &err) {
    const SettingDef &d = kDefs[id];
    if (isStrType(d.info.type)) {
        err = String(d.info.name) + ": is a text setting";
        return false;
    }
    if (value < d.info.min || value > d.info.max) {
        err = String(d.info.name) + ": out of range " + settingsRangeText(id);
        return false;
    }
    if (isDoorTravelSetting(id) && value != 0 && value < 1000) {
        err = String(d.info.name) + ": must be 0 (learn) or 1000..65000 ms";
        return false;
    }
    lock();
    bool changed = s_ints[id] != value;
    int32_t old = s_ints[id];
    s_ints[id] = value;
    if (changed && !persist(id)) {
        s_ints[id] = old;
        unlock();
        err = String(d.info.name) + ": could not be saved to flash";
        return false;
    }
    unlock();
    if (changed && s_hook) {
        s_hook(id);
    }
    return true;
}

bool settingsSetStr(SettingId id, const char *value, String &err) {
    const SettingDef &d = kDefs[id];
    if (!isStrType(d.info.type)) {
        err = String(d.info.name) + ": is not a text setting";
        return false;
    }
    if (!validateStr(id, value, err)) {
        return false;
    }
    lock();
    bool changed = strcmp(strOf(id), value) != 0;
    char old[SETTING_STR_MAX + 1];
    strlcpy(old, strOf(id), sizeof(old));
    strlcpy(strOf(id), value, sizeof(SettingText));
    if (changed && !persist(id)) {
        strlcpy(strOf(id), old, sizeof(SettingText));
        unlock();
        err = String(d.info.name) + ": could not be saved to flash";
        return false;
    }
    unlock();
    if (changed && s_hook) {
        s_hook(id);
    }
    return true;
}

bool settingsValidateStr(SettingId id, const char *value, String &err) {
    return isStrType(kDefs[id].info.type) && value && validateStr(id, value, err);
}

int settingsFind(const char *name) {
    for (uint8_t i = 0; i < S_COUNT; i++) {
        if (strcasecmp(kDefs[i].info.name, name) == 0) {
            return i;
        }
    }
    return -1;
}

bool settingsSetByName(const char *name, const char *value, String &err, bool &rebootNeeded) {
    rebootNeeded = false;
    int idx = settingsFind(name);
    if (idx < 0) {
        err = String("unknown setting: ") + name;
        return false;
    }
    SettingId id = (SettingId)idx;
    const SettingDef &d = kDefs[idx];
    int32_t iv = 0;
    bool ok;
    switch (d.info.type) {
    case ST_BOOL:
        if (!parseBool(value, iv)) {
            err = String(d.info.name) + ": expected on/off";
            return false;
        }
        ok = settingsSetInt(id, iv, err);
        break;
    case ST_INT:
        if (!parseInt(value, iv)) {
            err = String(d.info.name) + ": expected a whole number";
            return false;
        }
        ok = settingsSetInt(id, iv, err);
        break;
    case ST_ENUM: {
        int found = -1;
        for (uint8_t o = 0; o < d.info.optionCount; o++) {
            if (strcasecmp(d.info.options[o], value) == 0) {
                found = o;
                break;
            }
        }
        if (found < 0) {
            err = String(d.info.name) + ": expected one of " + settingsRangeText(id);
            return false;
        }
        ok = settingsSetInt(id, found, err);
        break;
    }
    default:
        ok = settingsSetStr(id, value, err);
        break;
    }
    if (ok) {
        /* Travel time 0 means "learn again", which the opener driver can only start from boot. */
        rebootNeeded = (d.info.flags & SF_REBOOT) != 0 || (isDoorTravelSetting(id) && settingsGetInt(id) == 0);
    }
    return ok;
}

bool settingsResetByName(const char *name, String &err, bool &rebootNeeded) {
    int idx = settingsFind(name);
    if (idx < 0) {
        err = String("unknown setting: ") + name;
        return false;
    }
    const SettingDef &d = kDefs[idx];
    bool ok = isStrType(d.info.type) ? settingsSetStr((SettingId)idx, d.defStr ? d.defStr : "", err)
                                     : settingsSetInt((SettingId)idx, d.defInt, err);
    rebootNeeded = ok && ((d.info.flags & SF_REBOOT) || (isDoorTravelSetting((SettingId)idx) && d.defInt == 0));
    return ok;
}

String settingsValueText(SettingId id, bool revealSecrets) {
    const SettingDef &d = kDefs[id];
    lock();
    String out;
    switch (d.info.type) {
    case ST_BOOL:
        out = s_ints[id] ? "on" : "off";
        break;
    case ST_INT:
        out = String(s_ints[id]);
        break;
    case ST_ENUM:
        out = (s_ints[id] >= 0 && s_ints[id] < d.info.optionCount) ? d.info.options[s_ints[id]] : "?";
        break;
    case ST_SECRET:
        out = revealSecrets ? String(strOf(id)) : (strOf(id)[0] ? String("(set)") : String("(empty)"));
        break;
    default:
        out = strOf(id);
        break;
    }
    unlock();
    return out;
}

String settingsRangeText(SettingId id) {
    const SettingDef &d = kDefs[id];
    switch (d.info.type) {
    case ST_BOOL:
        return "on|off";
    case ST_INT:
        return String(d.info.min) + ".." + d.info.max;
    case ST_ENUM: {
        String s;
        for (uint8_t o = 0; o < d.info.optionCount; o++) {
            if (o) {
                s += "|";
            }
            s += d.info.options[o];
        }
        return s;
    }
    default:
        return String("text ") + d.info.min + ".." + d.info.max + " chars";
    }
}

bool settingsEraseAll() {
    lock();
    bool ok = s_open && s_prefs.clear();
    for (uint8_t i = 0; i < S_COUNT; i++) {
        loadDefault((SettingId)i);
    }
    unlock();
    return ok;
}

/* ================================================================================================
 * diag
 * ================================================================================================ */
/*
 * diag - progress marker ring (see diag). Lock-free writers: each slot is claimed with an
 * atomic index; readers copy slots and may see a slot being rewritten, which only affects the
 * diagnostic text of that one entry.
 */

struct DiagEntry {
    TaskHandle_t task;   /* compared only, never dereferenced (the task may be gone) */
    const char *where;
    uint32_t ms;
    char name[12];       /* task name copied when the marker is written */
};

static DiagEntry s_ring[DIAG_RING_SIZE];
static std::atomic<uint32_t> s_next{0};

void diagMark(const char *where) {
    uint32_t i = s_next.fetch_add(1) % DIAG_RING_SIZE;
    s_ring[i].task = xTaskGetCurrentTaskHandle();
    s_ring[i].where = where;
    s_ring[i].ms = millis();
    const char *nm = pcTaskGetName(nullptr);
    strlcpy(s_ring[i].name, nm ? nm : "?", sizeof(s_ring[i].name));
}

const char *diagLastFor(TaskHandle_t task, uint32_t &ageMs) {
    uint32_t n = s_next.load();
    uint32_t count = n < DIAG_RING_SIZE ? n : DIAG_RING_SIZE;
    for (uint32_t k = 1; k <= count; k++) {
        const DiagEntry &e = s_ring[(n - k) % DIAG_RING_SIZE];
        if (e.task == task && e.where) {
            ageMs = millis() - e.ms;
            return e.where;
        }
    }
    ageMs = 0;
    return nullptr;
}

void diagPrint(Print &out) {
    uint32_t n = s_next.load();
    uint32_t count = n < DIAG_RING_SIZE ? n : DIAG_RING_SIZE;
    uint32_t now = millis();
    out.printf("last %lu progress markers (newest first):\r\n", (unsigned long)count);
    for (uint32_t k = 1; k <= count; k++) {
        const DiagEntry e = s_ring[(n - k) % DIAG_RING_SIZE];
        if (!e.where) {
            continue;
        }
        out.printf("  %8lu ms ago  %-12s %s\r\n", (unsigned long)(now - e.ms), e.name, e.where);
    }
}

/* ================================================================================================
 * pinprobe
 * ================================================================================================ */
/*
 * pinprobe - line edge counting and idle level sampling on GPIO pins (door wiring check).
 */

static gpio_num_t s_pins[PINPROBE_MAX_PINS];
static volatile uint32_t s_counts[PINPROBE_MAX_PINS];
static uint8_t s_probeCount;
static bool s_probeActive;

static void IRAM_ATTR edgeIsr(void *arg) {
    uint32_t i = (uint32_t)(uintptr_t)arg;
    if (i < PINPROBE_MAX_PINS) {
        s_counts[i] = s_counts[i] + 1;
    }
}

void pinProbeSafe(gpio_num_t pin) {
    gpio_intr_disable(pin);
    gpio_set_intr_type(pin, GPIO_INTR_DISABLE);
    gpio_reset_pin(pin); /* back to plain GPIO, detaches any UART signal from the pin */
    gpio_set_direction(pin, GPIO_MODE_INPUT);
    gpio_set_pull_mode(pin, GPIO_FLOATING); /* gpio_reset_pin turns the pull-up on: a pull-up on a
                                               TX pin can switch the line transistor on */
}

bool pinProbeStart(const gpio_num_t *pins, uint8_t count) {
    if (s_probeActive || count == 0 || count > PINPROBE_MAX_PINS) {
        return false;
    }
    esp_err_t err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return false; /* ESP_ERR_INVALID_STATE: already installed, which is fine */
    }
    s_probeCount = 0;
    for (uint8_t i = 0; i < count; i++) {
        s_pins[i] = pins[i];
        s_counts[i] = 0;
        gpio_input_enable(pins[i]); /* keeps an attached UART RX signal, adds the input path if missing */
        if (gpio_set_intr_type(pins[i], GPIO_INTR_ANYEDGE) != ESP_OK ||
            gpio_isr_handler_add(pins[i], edgeIsr, (void *)(uintptr_t)i) != ESP_OK ||
            gpio_intr_enable(pins[i]) != ESP_OK) {
            s_probeCount = i + 1;
            pinProbeStop();
            return false;
        }
        s_probeCount = i + 1;
    }
    s_probeActive = true;
    return true;
}

void pinProbeRead(uint32_t *counts) {
    for (uint8_t i = 0; i < s_probeCount; i++) {
        counts[i] = s_counts[i];
    }
}

void pinProbeClear() {
    for (uint8_t i = 0; i < s_probeCount; i++) {
        s_counts[i] = 0;
    }
}

void pinProbeStop() {
    for (uint8_t i = 0; i < s_probeCount; i++) {
        gpio_intr_disable(s_pins[i]);
        gpio_set_intr_type(s_pins[i], GPIO_INTR_DISABLE);
        gpio_isr_handler_remove(s_pins[i]);
    }
    s_probeCount = 0;
    s_probeActive = false;
}

uint16_t pinProbeHighPermille(gpio_num_t pin, uint16_t samples, uint32_t gapUs) {
    if (samples == 0) {
        return 0;
    }
    uint32_t high = 0;
    for (uint16_t i = 0; i < samples; i++) {
        high += gpio_get_level(pin) ? 1 : 0;
        ets_delay_us(gapUs);
    }
    return (uint16_t)(high * 1000UL / samples);
}

/* ================================================================================================
 * doors
 * ================================================================================================ */
/*
 * doors - garage door control through the Security+ wall wire (gdolib instances).
 *
 * gdolib events arrive on each driver's own task; they are copied into a snapshot
 * here and everything else (commands, pre-close warning, rolling code persistence,
 * sync retries, Matter updates) runs on the single door task, so the drivers are
 * only ever called from one place.
 */

static const char *TAG_DOOR = "door";

#define DC_INTERNAL_APPLY       0xF0
#define DC_INTERNAL_REPAIR      0xF1
#define DC_INTERNAL_RESET_TIMES 0xF2
#define DC_INTERNAL_SWAP        0xF3
#define DC_INTERNAL_DETECT      0xF4
#define DC_INTERNAL_PROTO       0xF5

/* Set once a maintenance restart is pending: housekeeping (rolling-code saving, sync retries)
 * and door commands stop so nothing overwrites the values written for the restart. */
static std::atomic<bool> s_maintPending{false};
static bool s_rebootScheduled; /* door task only */
/* Set while the wiring check has the door drivers stopped: door commands are refused. */
static std::atomic<bool> s_probing{false};
static bool s_autoProbeDone; /* door task only: the automatic check runs at most once per boot */
static bool s_autoProbeWanted; /* door task only */
static char s_wireResult[200]; /* last wiring check result, guarded by s_mux */

struct DoorQueueItem {
    uint8_t door;
    uint8_t cmd;
    uint8_t src;
    uint32_t arg;
};

struct DoorCtx {
    const gdo_api_t *api;
    bool present;
    bool started;
    gpio_num_t txPin;         /* wiring in use (config defaults, or corrected by the wiring check) */
    gpio_num_t rxPin;
    bool rxPlain;             /* RX line not inverted (interface other than the 2N3904 stage) */
    gdo_protocol_type_t detected; /* auto mode: protocol found on the last successful sync (saved) */
    bool silent;              /* stopped sending after repeated failed syncs (door task only) */
    gdo_status_t status;      /* guarded by s_mux */
    bool dirty;               /* guarded by s_mux */
    bool syncEvent;           /* guarded by s_mux */
    bool syncOk;              /* guarded by s_mux */
    uint16_t measuredOpen;    /* guarded by s_mux */
    uint16_t measuredClose;   /* guarded by s_mux */
    uint32_t lastEventMs;     /* guarded by s_mux */
    TravelLock lock;          /* travel lock (travellock), guarded by s_mux */
    uint16_t faultBits;       /* SafetyStatus bits from DoorFault, guarded by s_mux */
    uint8_t faultReasons;     /* DoorFaultReason flags, guarded by s_mux */
    uint32_t faultSinceMs;    /* how long the door has been in its current state, guarded by s_mux */

    /* door task only */
    DoorFault fault;          /* faults reported to the smart home (doorfault) */
    gdo_door_state_t loggedDoor;
    gdo_obstruction_state_t loggedObst;
    int16_t loggedObstRaw;    /* last Security+ 1.0 obstruction reply byte logged, -1 none */
    bool loggedSynced;
    uint32_t savedRolling;
    uint32_t lastRollingSeen;
    uint32_t rollingChangedMs;
    uint32_t nextSyncAtMs;
    uint32_t syncFailures;
    bool warnActive;
    uint32_t warnEndMs;
    uint32_t warnNextToggleMs;
    uint8_t warnPendingCmd;
    uint32_t warnPendingArg;
    bool warnLightWasOn;
};

static DoorCtx s_door[DOOR_MAX_COUNT];
static uint8_t s_doorCount;
static portMUX_TYPE s_doorMux = portMUX_INITIALIZER_UNLOCKED;
static QueueHandle_t s_doorQueue;
static TaskHandle_t s_doorTask;
static DoorChangedFn s_listeners[DOOR_MAX_LISTENERS];
static uint8_t s_listenerCount;
static Preferences s_doorNvs;
static bool s_doorNvsOpen;

static const char *const kCmdNames[DC_COUNT] = {"open", "close", "stop", "toggle", "move", "light-on", "light-off",
                                                "light-toggle", "lock", "unlock", "learn-on", "learn-off",
                                                "clear-remotes", "resync"};
static const char *const kSrcNames[] = {"cli", "web", "matter", "mqtt"};
/* Names of door<n>.protocol values, same order as DoorProtocolValue in settings. */
static const char *const kProtoSettingNames[] = {"v2", "v1", "v1panel", "auto"};

static uint8_t travelState(gdo_door_state_t s) {
    switch (s) {
    case GDO_DOOR_STATE_OPEN: return TS_OPEN;
    case GDO_DOOR_STATE_CLOSED: return TS_CLOSED;
    case GDO_DOOR_STATE_STOPPED: return TS_STOPPED;
    case GDO_DOOR_STATE_OPENING: return TS_OPENING;
    case GDO_DOOR_STATE_CLOSING: return TS_CLOSING;
    default: return TS_UNKNOWN;
    }
}

/* Commands that move (or stop) the door; these are refused while the travel lock is active. */
static bool isMoveCommand(uint8_t cmd) {
    return cmd == DC_OPEN || cmd == DC_CLOSE || cmd == DC_STOP || cmd == DC_TOGGLE || cmd == DC_MOVE;
}

/* Open percentage for log lines, -1 when the position is not known. */
static int openPercentOf(const gdo_status_t &st) {
    return st.door_position < 0 ? -1 : 100 - (int)((st.door_position + 50) / 100);
}

static const char *nvsKey(uint8_t door, const char *suffix, char *buf, size_t n) {
    snprintf(buf, n, "d%u_%s", (unsigned)(door + 1), suffix);
    return buf;
}

static void copyStatus(uint8_t d, gdo_status_t &out) {
    portENTER_CRITICAL(&s_doorMux);
    out = s_door[d].status;
    portEXIT_CRITICAL(&s_doorMux);
}

static void gdoEvent(const gdo_status_t *status, gdo_cb_event_t event, void *userArg) {
    uint8_t d = (uint8_t)(uintptr_t)userArg;
    if (d >= DOOR_MAX_COUNT || !status) {
        return;
    }
    uint32_t now = millis();
    portENTER_CRITICAL(&s_doorMux);
    DoorCtx &c = s_door[d];
    c.status = *status;
    c.dirty = true;
    c.lastEventMs = now;
    if (event == GDO_CB_EVENT_SYNCED) {
        c.syncEvent = true;
        c.syncOk = status->synced;
    } else if (event == GDO_CB_EVENT_OPEN_DURATION_MEASUREMENT) {
        c.measuredOpen = status->open_ms;
    } else if (event == GDO_CB_EVENT_CLOSE_DURATION_MEASUREMENT) {
        c.measuredClose = status->close_ms;
    }
    portEXIT_CRITICAL(&s_doorMux);
}

static void saveRolling(uint8_t d, uint32_t rolling) {
    char key[12];
    if (s_doorNvsOpen && s_doorNvs.putUInt(nvsKey(d, "roll", key, sizeof(key)), rolling) == sizeof(uint32_t)) {
        s_door[d].savedRolling = rolling;
    } else {
        LOGE(TAG_DOOR, "door %u: could not save rolling code", (unsigned)(d + 1));
    }
}

static gdo_protocol_type_t protocolFromSetting(int32_t v) {
    switch (v) {
    case DPROTO_V1: return GDO_PROTOCOL_SEC_PLUS_V1;
    case DPROTO_V1_PANEL: return GDO_PROTOCOL_SEC_PLUS_V1_WITH_SMART_PANEL;
    case DPROTO_AUTO: return GDO_PROTOCOL_UNKNOWN;
    default: return GDO_PROTOCOL_SEC_PLUS_V2;
    }
}

static void applyRuntimeSettings(uint8_t d) {
    DoorCtx &c = s_door[d];
    if (!c.started) {
        return;
    }
    int32_t openMs = settingsGetInt(doorSetting(d, DS_OPEN_MS));
    int32_t closeMs = settingsGetInt(doorSetting(d, DS_CLOSE_MS));
    if (openMs >= 1000) {
        c.api->set_open_duration((uint16_t)openMs);
    }
    if (closeMs >= 1000) {
        c.api->set_close_duration((uint16_t)closeMs);
    }
    if (c.api->set_min_command_interval((uint32_t)settingsGetInt(doorSetting(d, DS_CMD_MS))) != ESP_OK) {
        LOGW(TAG_DOOR, "door %u: command interval rejected", (unsigned)(d + 1));
    }
    c.api->set_toggle_only(settingsGetBool(doorSetting(d, DS_TOGGLE_ONLY)));
}

static const gpio_num_t kWirePins[WIRE_PIN_COUNT] = WIRE_PINS;
static const gpio_num_t kWireTxPins[WIRE_TX_PIN_COUNT] = WIRE_TX_PINS;

static bool wirePinValid(int32_t pin) {
    for (uint8_t i = 0; i < WIRE_PIN_COUNT; i++) {
        if (kWirePins[i] == pin) {
            return true;
        }
    }
    return false;
}

static bool wireTxPinValid(int32_t pin) {
    for (uint8_t i = 0; i < WIRE_TX_PIN_COUNT; i++) {
        if (kWireTxPins[i] == pin) {
            return true;
        }
    }
    return false;
}

static gpio_num_t defaultTx(uint8_t d) { return d == 0 ? DOOR1_TX_PIN : DOOR2_TX_PIN; }
static gpio_num_t defaultRx(uint8_t d) { return d == 0 ? DOOR1_RX_PIN : DOOR2_RX_PIN; }

/* Loads the saved wiring of every door; anything missing or invalid falls back to config. */
static void loadWiring() {
    char key[12];
    for (uint8_t d = 0; d < DOOR_MAX_COUNT; d++) {
        DoorCtx &c = s_door[d];
        int32_t tx = s_doorNvsOpen ? (int32_t)s_doorNvs.getInt(nvsKey(d, "tx", key, sizeof(key)), -1) : -1;
        int32_t rx = s_doorNvsOpen ? (int32_t)s_doorNvs.getInt(nvsKey(d, "rx", key, sizeof(key)), -1) : -1;
        bool valid = wireTxPinValid(tx) && wirePinValid(rx) && tx != rx;
        c.txPin = valid ? (gpio_num_t)tx : defaultTx(d);
        c.rxPin = valid ? (gpio_num_t)rx : defaultRx(d);
        c.rxPlain = valid && s_doorNvsOpen && s_doorNvs.getBool(nvsKey(d, "rpl", key, sizeof(key)), false);
    }
    /* Two doors must never share a pin: a damaged store falls back to the default map. */
    if (s_door[0].txPin == s_door[1].txPin || s_door[0].rxPin == s_door[1].rxPin || s_door[0].txPin == s_door[1].rxPin ||
        s_door[0].rxPin == s_door[1].txPin) {
        for (uint8_t d = 0; d < DOOR_MAX_COUNT; d++) {
            s_door[d].txPin = defaultTx(d);
            s_door[d].rxPin = defaultRx(d);
            s_door[d].rxPlain = false;
        }
        LOGW(TAG_DOOR, "saved door wiring was inconsistent, using the default pins");
    }
}

static bool saveWiring(uint8_t d) {
    char key[12];
    DoorCtx &c = s_door[d];
    if (!s_doorNvsOpen) {
        return false;
    }
    if (c.txPin == defaultTx(d) && c.rxPin == defaultRx(d) && !c.rxPlain) {
        /* Default wiring: remove the keys so a firmware with new defaults is not overridden. */
        s_doorNvs.remove(nvsKey(d, "tx", key, sizeof(key)));
        s_doorNvs.remove(nvsKey(d, "rx", key, sizeof(key)));
        s_doorNvs.remove(nvsKey(d, "rpl", key, sizeof(key)));
        return true;
    }
    return s_doorNvs.putInt(nvsKey(d, "tx", key, sizeof(key)), (int32_t)c.txPin) == sizeof(int32_t) &&
           s_doorNvs.putInt(nvsKey(d, "rx", key, sizeof(key)), (int32_t)c.rxPin) == sizeof(int32_t) &&
           s_doorNvs.putBool(nvsKey(d, "rpl", key, sizeof(key)), c.rxPlain) == sizeof(bool);
}

/* New Security+ 2.0 client ID in Konnected's format, different from avoidA and avoidB. */
static uint32_t newClientId(uint32_t avoidA, uint32_t avoidB) {
    uint32_t id;
    do {
        id = ((esp_random() & DOOR_CLIENT_ID_RAND_MASK) << 16) | DOOR_CLIENT_ID_SUFFIX;
    } while (id == avoidA || id == avoidB);
    return id;
}

static bool protocolIsAuto(uint8_t d) { return settingsGetInt(doorSetting(d, DS_PROTOCOL)) == DPROTO_AUTO; }

static void saveDetected(uint8_t d, gdo_protocol_type_t p) {
    char key[12];
    s_door[d].detected = p;
    if (!s_doorNvsOpen) {
        return;
    }
    if (p == GDO_PROTOCOL_UNKNOWN) {
        s_doorNvs.remove(nvsKey(d, "dp", key, sizeof(key)));
    } else if (s_doorNvs.putUChar(nvsKey(d, "dp", key, sizeof(key)), (uint8_t)p) != sizeof(uint8_t)) {
        LOGE(TAG_DOOR, "door %u: could not save the detected protocol", (unsigned)(d + 1));
    }
}

static void loadDetected(uint8_t d) {
    char key[12];
    uint8_t v = s_doorNvsOpen ? s_doorNvs.getUChar(nvsKey(d, "dp", key, sizeof(key)), 0) : 0;
    s_door[d].detected = v > GDO_PROTOCOL_UNKNOWN && v < GDO_PROTOCOL_MAX ? (gdo_protocol_type_t)v : GDO_PROTOCOL_UNKNOWN;
}

static bool initDoor(uint8_t d);
static void stopDoor(uint8_t d);

/* Restarts one door driver with its current settings (protocol change, Re-sync of a silent door). */
static void restartDoor(uint8_t d, const char *why) {
    DoorCtx &c = s_door[d];
    stopDoor(d);
    c.syncFailures = 0;
    c.nextSyncAtMs = 0;
    c.silent = false;
    if (initDoor(d)) {
        LOGI(TAG_DOOR, "door %u: driver restarted (%s)", (unsigned)(d + 1), why);
    } else {
        LOGE(TAG_DOOR, "door %u: driver did not restart (%s)", (unsigned)(d + 1), why);
    }
}

static bool initDoor(uint8_t d) {
    DoorCtx &c = s_door[d];
    c.api = d == 0 ? &gdo_api_door1 : &gdo_api_door2;
    gdo_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.uart_num = d == 0 ? DOOR1_UART : DOOR2_UART;
    cfg.uart_tx_pin = c.txPin;
    cfg.uart_rx_pin = c.rxPin;
    cfg.invert_uart = DOOR_UART_INVERTED;
    cfg.rx_not_inverted = c.rxPlain;
    cfg.obst_from_status = settingsGetBool(doorSetting(d, DS_OBST_STATUS));
    cfg.obst_in_pin = GPIO_NUM_NC;

    gdo_protocol_type_t proto = protocolFromSetting(settingsGetInt(doorSetting(d, DS_PROTOCOL)));
    if (proto == GDO_PROTOCOL_UNKNOWN && c.detected != GDO_PROTOCOL_UNKNOWN) {
        proto = c.detected; /* auto: use what was found before instead of probing again */
    }
    if (proto != GDO_PROTOCOL_UNKNOWN && c.api->set_protocol(proto) != ESP_OK) {
        LOGE(TAG_DOOR, "door %u: set protocol failed", (unsigned)(d + 1));
        return false;
    }
    esp_err_t err = c.api->init(&cfg);
    if (err != ESP_OK) {
        LOGE(TAG_DOOR, "door %u: init failed (%s)", (unsigned)(d + 1), esp_err_to_name(err));
        return false;
    }

    char key[12];
    uint32_t clientId = s_doorNvsOpen ? s_doorNvs.getUInt(nvsKey(d, "cid", key, sizeof(key)), 0) : 0;
    if (clientId == 0) {
        uint32_t other = 0;
        if (s_doorNvsOpen) {
            other = s_doorNvs.getUInt(nvsKey(d == 0 ? 1 : 0, "cid", key, sizeof(key)), 0);
        }
        clientId = newClientId(other, 0);
        if (!s_doorNvsOpen || s_doorNvs.putUInt(nvsKey(d, "cid", key, sizeof(key)), clientId) != sizeof(uint32_t)) {
            LOGE(TAG_DOOR, "door %u: could not save client id", (unsigned)(d + 1));
        }
        LOGI(TAG_DOOR, "door %u: new client id 0x%08lX", (unsigned)(d + 1), (unsigned long)clientId);
    }
    uint32_t rolling = s_doorNvsOpen ? s_doorNvs.getUInt(nvsKey(d, "roll", key, sizeof(key)), 0) : 0;
    rolling += DOOR_ROLLING_BOOT_MARGIN;

    if (c.api->set_client_id(clientId) != ESP_OK || c.api->set_rolling_code(rolling) != ESP_OK) {
        LOGE(TAG_DOOR, "door %u: could not set client id / rolling code", (unsigned)(d + 1));
        return false;
    }
    saveRolling(d, rolling);
    c.lastRollingSeen = rolling;

    int32_t openMs = settingsGetInt(doorSetting(d, DS_OPEN_MS));
    int32_t closeMs = settingsGetInt(doorSetting(d, DS_CLOSE_MS));
    if (openMs >= 1000) {
        c.api->set_open_duration((uint16_t)openMs);
    }
    if (closeMs >= 1000) {
        c.api->set_close_duration((uint16_t)closeMs);
    }
    c.api->set_min_command_interval((uint32_t)settingsGetInt(doorSetting(d, DS_CMD_MS)));
    c.api->set_toggle_only(settingsGetBool(doorSetting(d, DS_TOGGLE_ONLY)));

    err = c.api->start(gdoEvent, (void *)(uintptr_t)d);
    if (err != ESP_OK) {
        LOGE(TAG_DOOR, "door %u: start failed (%s)", (unsigned)(d + 1), esp_err_to_name(err));
        return false;
    }
    gpio_set_drive_capability(c.txPin, WIRE_RUN_DRIVE);
    c.started = true;
    gdo_status_t initial;
    if (c.api->get_status(&initial) == ESP_OK) {
        portENTER_CRITICAL(&s_doorMux);
        if (!c.dirty) {
            c.status = initial;
        }
        portEXIT_CRITICAL(&s_doorMux);
    }
    /* gdo start() already launches the opener sync; its result arrives as a SYNCED event. */
    LOGI(TAG_DOOR, "door %u: started on UART%d (tx %d, rx %d%s), client 0x%08lX", (unsigned)(d + 1), (int)cfg.uart_num,
         (int)cfg.uart_tx_pin, (int)cfg.uart_rx_pin, c.rxPlain ? " not inverted" : "", (unsigned long)clientId);
    return true;
}

static bool closingCommand(uint8_t d, uint8_t cmd, uint32_t arg) {
    gdo_status_t st;
    copyStatus(d, st);
    switch (cmd) {
    case DC_CLOSE:
        return st.door != GDO_DOOR_STATE_CLOSED && st.door != GDO_DOOR_STATE_CLOSING;
    case DC_MOVE:
        return arg == 10000 ? (st.door != GDO_DOOR_STATE_CLOSED && st.door != GDO_DOOR_STATE_CLOSING)
                            : (st.door_position >= 0 && (int32_t)arg > st.door_position);
    default:
        return false;
    }
}

static esp_err_t sendCommand(uint8_t d, uint8_t cmd, uint32_t arg) {
    const gdo_api_t *a = s_door[d].api;
    switch (cmd) {
    case DC_OPEN: return a->door_open();
    case DC_CLOSE: return a->door_close();
    case DC_STOP: return a->door_stop();
    case DC_MOVE: return a->door_move_to_target(arg);
    case DC_LIGHT_ON: return a->light_on();
    case DC_LIGHT_OFF: return a->light_off();
    case DC_LIGHT_TOGGLE: return a->light_toggle();
    case DC_LOCK: return a->lock();
    case DC_UNLOCK: return a->unlock();
    case DC_LEARN_ON: return a->activate_learn();
    case DC_LEARN_OFF: return a->deactivate_learn();
    case DC_CLEAR_REMOTES: return a->clear_paired_devices((gdo_paired_device_type_t)arg);
    case DC_RESYNC: return a->sync();
    default: return ESP_ERR_INVALID_ARG;
    }
}

static void cancelWarning(uint8_t d, const char *why) {
    DoorCtx &c = s_door[d];
    if (!c.warnActive) {
        return;
    }
    c.warnActive = false;
    gdo_status_t st;
    copyStatus(d, st);
    bool lightOn = st.light == GDO_LIGHT_STATE_ON;
    if (lightOn != c.warnLightWasOn) {
        c.api->light_toggle();
    }
    LOGI(TAG_DOOR, "door %u: close warning cancelled (%s)", (unsigned)(d + 1), why);
    portENTER_CRITICAL(&s_doorMux);
    c.dirty = true;
    portEXIT_CRITICAL(&s_doorMux);
}

/* Exchanges which physical opener is door 1 and which is door 2. What belongs to the opener moves
 * with it: wiring, client ID, rolling code, protocol, travel times, learn, command interval,
 * toggle-only and obstruction source. Names stay with the door number. Needs a restart (gdolib
 * takes a client ID only before its first sync). Door task only. */
static bool swapDoors(const char *from) {
    if (s_doorCount < 2 || !s_doorNvsOpen) {
        LOGE(TAG_DOOR, "swap needs two doors and door storage");
        return false;
    }
    char k0[12], k1[12];
    /* Rolling codes: the newest value seen, never one the opener may already have used. */
    uint32_t roll[2], cid[2];
    for (uint8_t d = 0; d < 2; d++) {
        uint32_t saved = s_doorNvs.getUInt(nvsKey(d, "roll", k0, sizeof(k0)), 0);
        roll[d] = s_door[d].lastRollingSeen > saved ? s_door[d].lastRollingSeen : saved;
        cid[d] = s_doorNvs.getUInt(nvsKey(d, "cid", k0, sizeof(k0)), 0);
    }
    bool ok = s_doorNvs.putUInt(nvsKey(0, "cid", k0, sizeof(k0)), cid[1]) == sizeof(uint32_t) &&
              s_doorNvs.putUInt(nvsKey(1, "cid", k1, sizeof(k1)), cid[0]) == sizeof(uint32_t) &&
              s_doorNvs.putUInt(nvsKey(0, "roll", k0, sizeof(k0)), roll[1]) == sizeof(uint32_t) &&
              s_doorNvs.putUInt(nvsKey(1, "roll", k1, sizeof(k1)), roll[0]) == sizeof(uint32_t);
    if (ok) {
        s_door[0].savedRolling = roll[1];
        s_door[1].savedRolling = roll[0];
        s_door[0].lastRollingSeen = roll[1];
        s_door[1].lastRollingSeen = roll[0];
        gpio_num_t tx = s_door[0].txPin, rx = s_door[0].rxPin;
        bool plain = s_door[0].rxPlain;
        s_door[0].txPin = s_door[1].txPin;
        s_door[0].rxPin = s_door[1].rxPin;
        s_door[0].rxPlain = s_door[1].rxPlain;
        s_door[1].txPin = tx;
        s_door[1].rxPin = rx;
        s_door[1].rxPlain = plain;
        ok = saveWiring(0) && saveWiring(1);
    }
    if (ok) {
        static const DoorSettingOffset kSwap[] = DOOR_MAINT_SWAP_SETTINGS;
        for (size_t i = 0; i < sizeof(kSwap) / sizeof(kSwap[0]) && ok; i++) {
            int32_t v0 = settingsGetInt(doorSetting(0, kSwap[i]));
            int32_t v1 = settingsGetInt(doorSetting(1, kSwap[i]));
            String err;
            if (!settingsSetInt(doorSetting(0, kSwap[i]), v1, err) || !settingsSetInt(doorSetting(1, kSwap[i]), v0, err)) {
                LOGE(TAG_DOOR, "swap: %s", err.c_str());
                ok = false;
            }
        }
    }
    if (ok) {
        LOGW(TAG_DOOR, "doors swapped from %s: door 1 now tx %d rx %d, door 2 tx %d rx %d", from, (int)s_door[0].txPin,
             (int)s_door[0].rxPin, (int)s_door[1].txPin, (int)s_door[1].rxPin);
    } else {
        LOGE(TAG_DOOR, "door swap failed part way; check door settings and run: doors detect");
    }
    return ok;
}

static void setWireResult(const String &text) {
    portENTER_CRITICAL(&s_doorMux);
    strlcpy(s_wireResult, text.c_str(), sizeof(s_wireResult));
    portEXIT_CRITICAL(&s_doorMux);
}

static void stopDoor(uint8_t d) {
    DoorCtx &c = s_door[d];
    if (c.started) {
        cancelWarning(d, "wiring check");
        c.api->deinit();
        c.started = false;
    }
    if (c.lastRollingSeen != c.savedRolling) {
        saveRolling(d, c.lastRollingSeen);
    }
    portENTER_CRITICAL(&s_doorMux);
    c.syncEvent = false;
    c.status.synced = false;
    c.status.door = GDO_DOOR_STATE_UNKNOWN;
    c.lock.reset();
    c.faultBits = 0;
    c.faultReasons = 0;
    c.dirty = true;
    portEXIT_CRITICAL(&s_doorMux);
    c.fault.reset(millis());
}

/* Waits for the result of the sync gdolib starts in start(); feeds the task watchdog. */
static bool waitSync(uint8_t d, uint32_t timeoutMs) {
    uint32_t t0 = millis();
    for (;;) {
        bool ev, ok;
        portENTER_CRITICAL(&s_doorMux);
        ev = s_door[d].syncEvent;
        ok = s_door[d].syncOk;
        s_door[d].syncEvent = false;
        portEXIT_CRITICAL(&s_doorMux);
        if (ev) {
            return ok;
        }
        if (millis() - t0 >= timeoutMs) {
            return false;
        }
        esp_task_wdt_reset();
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

/* Runs one door driver on the given pins until its first sync completes. Returns true if the
 * opener answered with valid packets. The driver is stopped again afterwards. */
static bool trySync(uint8_t inst, gpio_num_t tx, gpio_num_t rx, bool plain, bool probeDrive) {
    DoorCtx &c = s_door[inst];
    c.txPin = tx;
    c.rxPin = rx;
    c.rxPlain = plain;
    portENTER_CRITICAL(&s_doorMux);
    c.syncEvent = false;
    portEXIT_CRITICAL(&s_doorMux);
    if (!initDoor(inst)) {
        stopDoor(inst);
        return false;
    }
    if (probeDrive) {
        gpio_set_drive_capability(tx, WIRE_PROBE_DRIVE);
    }
    bool ok = waitSync(inst, WIRE_SYNC_WAIT_MS);
    gdo_status_t st;
    if (c.api->get_status(&st) == ESP_OK) {
        c.lastRollingSeen = st.rolling_code;
    }
    stopDoor(inst);
    pinProbeSafe(tx);
    pinProbeSafe(rx);
    return ok;
}

/* The wiring check. Door task only; every door driver is stopped while it runs. */
static void detectWiring(const char *from) {
    s_probing = true;
    LOGI(TAG_DOOR, "wiring check from %s: door commands paused", from);
    gpio_num_t origTx[DOOR_MAX_COUNT], origRx[DOOR_MAX_COUNT];
    bool origPlain[DOOR_MAX_COUNT];
    for (uint8_t d = 0; d < DOOR_MAX_COUNT; d++) {
        origTx[d] = s_door[d].txPin;
        origRx[d] = s_door[d].rxPin;
        origPlain[d] = s_door[d].rxPlain;
    }
    for (uint8_t d = 0; d < s_doorCount; d++) {
        stopDoor(d);
    }
    for (uint8_t i = 0; i < WIRE_PIN_COUNT; i++) {
        pinProbeSafe(kWirePins[i]);
    }
    vTaskDelay(pdMS_TO_TICKS(50));

    /* Idle levels: a powered opener holds its RX node low through the 2N3904; a dead or missing
     * red wire leaves it at the pull-up (high). */
    uint16_t highPm[WIRE_PIN_COUNT];
    for (uint8_t i = 0; i < WIRE_PIN_COUNT; i++) {
        highPm[i] = pinProbeHighPermille(kWirePins[i], 200, 500);
    }

    struct Channel {
        bool found;
        gpio_num_t rx;
        bool plain;
        bool synced;
        uint32_t edges;
    } ch[WIRE_TX_PIN_COUNT];
    memset(ch, 0, sizeof(ch));
    String notes;

    for (uint8_t t = 0; t < WIRE_TX_PIN_COUNT; t++) {
        gpio_num_t tx = kWireTxPins[t];
        /* Driver instance: the door that currently sends on this pin keeps its client ID. */
        uint8_t inst = 0xFF;
        for (uint8_t d = 0; d < s_doorCount; d++) {
            if (s_door[d].txPin == tx) {
                inst = d;
            }
        }
        if (inst == 0xFF) {
            inst = s_doorCount > 1 ? t : 0;
        }
        gpio_num_t cand[WIRE_PIN_COUNT];
        uint8_t nc = 0;
        for (uint8_t i = 0; i < WIRE_PIN_COUNT; i++) {
            if (kWirePins[i] != tx) {
                cand[nc++] = kWirePins[i];
            }
        }
        /* First receive pin to try: where this door's RX is now, else the default partner. */
        gpio_num_t first = s_door[inst].txPin == tx ? s_door[inst].rxPin : defaultRx(t < 2 ? t : 0);
        if (first == tx) {
            first = cand[0];
        }

        uint32_t base[WIRE_PIN_COUNT] = {0}, burst[WIRE_PIN_COUNT] = {0};
        if (!pinProbeStart(cand, nc)) {
            notes += "edge counter failed; ";
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(WIRE_BASELINE_MS));
        pinProbeRead(base);
        pinProbeClear();
        bool synced = trySync(inst, tx, first, false, true);
        pinProbeRead(burst);
        pinProbeStop();

        /* Edges caused by our requests: edges while sending minus the opener chatter counted in
         * the baseline. */
        bool ambiguous;
        uint32_t edges;
        int best = wirePickPartner(base, burst, nc, WIRE_MIN_EDGES, WIRE_EDGE_RATIO, ambiguous, edges);
        if (synced) {
            ch[t].found = true;
            ch[t].rx = first;
            ch[t].plain = false;
            ch[t].synced = true;
            ch[t].edges = edges;
        } else if (best >= 0) {
            ch[t].found = true;
            ch[t].rx = cand[best];
            ch[t].edges = edges;
            /* Confirm with real packets on the pin that carried the line, inverted RX first. */
            if (cand[best] == first) {
                ch[t].synced = false;
            } else {
                ch[t].synced = trySync(inst, tx, cand[best], false, false);
            }
            if (!ch[t].synced) {
                ch[t].synced = trySync(inst, tx, cand[best], true, false);
                ch[t].plain = ch[t].synced;
            }
        } else if (ambiguous) {
            notes += "GPIO" + String((int)tx) + ": activity on several pins, not changed; ";
        }
        esp_task_wdt_reset();
    }

    /* The probes changed the pins of the driver instances: back to the wiring in use. */
    for (uint8_t d = 0; d < DOOR_MAX_COUNT; d++) {
        s_door[d].txPin = origTx[d];
        s_door[d].rxPin = origRx[d];
        s_door[d].rxPlain = origPlain[d];
    }

    /* Assign channels to doors (wiremap): a door keeps its TX pin when a line answered there. */
    int8_t doorTx[DOOR_MAX_COUNT], pick[DOOR_MAX_COUNT];
    bool chOk[WIRE_TX_PIN_COUNT];
    int16_t chRx[WIRE_TX_PIN_COUNT];
    for (uint8_t d = 0; d < DOOR_MAX_COUNT; d++) {
        doorTx[d] = -1;
        for (uint8_t t = 0; t < WIRE_TX_PIN_COUNT; t++) {
            if (kWireTxPins[t] == s_door[d].txPin) {
                doorTx[d] = (int8_t)t;
            }
        }
    }
    for (uint8_t t = 0; t < WIRE_TX_PIN_COUNT; t++) {
        chOk[t] = ch[t].synced;
        chRx[t] = (int16_t)ch[t].rx;
    }
    bool conflict;
    wireAssign(s_doorCount, doorTx, chOk, chRx, WIRE_TX_PIN_COUNT, pick, conflict);
    if (conflict) {
        notes += "both TX pins reach the same receive pin, not changed; ";
    }
    gpio_num_t newTx[DOOR_MAX_COUNT], newRx[DOOR_MAX_COUNT];
    bool newPlain[DOOR_MAX_COUNT], have[DOOR_MAX_COUNT];
    for (uint8_t d = 0; d < DOOR_MAX_COUNT; d++) {
        have[d] = d < s_doorCount && pick[d] >= 0;
        newTx[d] = have[d] ? kWireTxPins[pick[d]] : s_door[d].txPin;
        newRx[d] = have[d] ? ch[pick[d]].rx : s_door[d].rxPin;
        newPlain[d] = have[d] ? ch[pick[d]].plain : s_door[d].rxPlain;
    }

    String result;
    bool changed = false;
    bool manual = strcmp(from, "auto") != 0;
    bool apply = manual || settingsGetBool(S_DOORS_AUTOWIRE);
    for (uint8_t d = 0; d < s_doorCount; d++) {
        DoorCtx &c = s_door[d];
        char line[120];
        if (have[d]) {
            bool diff = newTx[d] != c.txPin || newRx[d] != c.rxPin || newPlain[d] != c.rxPlain;
            if (diff && apply) {
                snprintf(line, sizeof(line), "door %u: corrected to tx %d rx %d%s (was tx %d rx %d)", (unsigned)(d + 1),
                         (int)newTx[d], (int)newRx[d], newPlain[d] ? " not inverted" : "", (int)c.txPin, (int)c.rxPin);
                c.txPin = newTx[d];
                c.rxPin = newRx[d];
                c.rxPlain = newPlain[d];
                changed = true;
                if (!saveWiring(d)) {
                    LOGE(TAG_DOOR, "door %u: could not save the corrected wiring", (unsigned)(d + 1));
                }
                LOGW(TAG_DOOR, "%s", line);
            } else if (diff) {
                snprintf(line, sizeof(line), "door %u: should be tx %d rx %d%s (doors.autowire is off, not changed)",
                         (unsigned)(d + 1), (int)newTx[d], (int)newRx[d], newPlain[d] ? " not inverted" : "");
                LOGW(TAG_DOOR, "%s", line);
            } else {
                snprintf(line, sizeof(line), "door %u: wiring OK (tx %d rx %d)", (unsigned)(d + 1), (int)c.txPin, (int)c.rxPin);
            }
        } else {
            /* No opener answered for this door. Explain what the pins showed. */
            int rxIdx = -1;
            for (uint8_t i = 0; i < WIRE_PIN_COUNT; i++) {
                if (kWirePins[i] == c.rxPin) {
                    rxIdx = i;
                }
            }
            bool lineHigh = rxIdx >= 0 && highPm[rxIdx] > 900;
            bool lineNoReply = false;
            for (uint8_t t = 0; t < WIRE_TX_PIN_COUNT; t++) {
                if (ch[t].found && !ch[t].synced) {
                    lineNoReply = true;
                }
            }
            snprintf(line, sizeof(line), "door %u: no opener answered (tx %d rx %d)%s", (unsigned)(d + 1), (int)c.txPin,
                     (int)c.rxPin,
                     lineHigh ? ": RX idles high, red wire not connected or opener off"
                     : lineNoReply ? ": line seen but no valid reply, check protocol and interface"
                                 : ": check the red wire, and that RX/TX are not swapped (GPIO34/35 cannot send)");
            LOGW(TAG_DOOR, "%s", line);
        }
        if (result.length()) {
            result += "; ";
        }
        result += line;
    }
    if (notes.length()) {
        result += "; " + notes;
        LOGW(TAG_DOOR, "wiring check: %s", notes.c_str());
    }

    for (uint8_t i = 0; i < WIRE_PIN_COUNT; i++) {
        pinProbeSafe(kWirePins[i]);
    }
    for (uint8_t d = 0; d < s_doorCount; d++) {
        DoorCtx &c = s_door[d];
        c.syncFailures = 0;
        c.nextSyncAtMs = 0;
        c.silent = false;
        portENTER_CRITICAL(&s_doorMux);
        c.syncEvent = false;
        portEXIT_CRITICAL(&s_doorMux);
        if (!initDoor(d)) {
            LOGE(TAG_DOOR, "door %u: driver did not restart after the wiring check", (unsigned)(d + 1));
        }
    }
    setWireResult(result);
    s_probing = false;
    LOGI(TAG_DOOR, "wiring check done%s", changed ? ", wiring corrected" : "");
    for (uint8_t d = 0; d < s_doorCount; d++) {
        for (uint8_t i = 0; i < s_listenerCount; i++) {
            s_listeners[i](d);
        }
    }
}

/* Runs on the door task. Writes the new values; on success schedules the restart. */
static void maintenance(uint8_t d, uint8_t cmd, uint8_t src) {
    static const char *const kSrc[] = {"cli", "web", "matter"};
    const char *from = src < 3 ? kSrc[src] : "?";
    s_maintPending = true;
    bool ok = false;
    if (cmd == DC_INTERNAL_REPAIR) {
        char key[12];
        uint32_t oldId = s_doorNvsOpen ? s_doorNvs.getUInt(nvsKey(d, "cid", key, sizeof(key)), 0) : 0;
        uint32_t otherId = 0;
        if (s_doorNvsOpen && s_doorCount > 1) {
            otherId = s_doorNvs.getUInt(nvsKey(d == 0 ? 1 : 0, "cid", key, sizeof(key)), 0);
        }
        uint32_t newId = newClientId(oldId, otherId);
        ok = s_doorNvsOpen && s_doorNvs.putUInt(nvsKey(d, "cid", key, sizeof(key)), newId) == sizeof(uint32_t) &&
             s_doorNvs.putUInt(nvsKey(d, "roll", key, sizeof(key)), 0) == sizeof(uint32_t) &&
             s_doorNvs.getUInt(nvsKey(d, "cid", key, sizeof(key)), 0) == newId;
        if (ok) {
            s_door[d].savedRolling = 0;
            LOGW(TAG_DOOR, "door %u: re-pair from %s: client id 0x%08lX (was 0x%08lX), rolling code 0", (unsigned)(d + 1),
                 from, (unsigned long)newId, (unsigned long)oldId);
        } else {
            LOGE(TAG_DOOR, "door %u: re-pair failed, could not save the new client id", (unsigned)(d + 1));
        }
    } else if (cmd == DC_INTERNAL_SWAP) {
        ok = swapDoors(from);
    } else {
        String err;
        ok = settingsSetInt(doorSetting(d, DS_OPEN_MS), 0, err) && settingsSetInt(doorSetting(d, DS_CLOSE_MS), 0, err);
        if (ok) {
            LOGW(TAG_DOOR, "door %u: travel times reset from %s", (unsigned)(d + 1), from);
        } else {
            LOGE(TAG_DOOR, "door %u: travel time reset failed: %s", (unsigned)(d + 1), err.c_str());
        }
    }
    if (ok) {
        if (!s_rebootScheduled) {
            s_rebootScheduled = true;
            healthScheduleReboot(DOOR_MAINT_REBOOT_MS, cmd == DC_INTERNAL_REPAIR ? "door re-pair"
                                                        : cmd == DC_INTERNAL_SWAP ? "doors swapped"
                                                                                  : "door travel time reset");
        }
    } else {
        s_maintPending = s_rebootScheduled; /* stay frozen only if another change is waiting for the restart */
    }
}

static void execute(const DoorQueueItem &item) {
    uint8_t d = item.door;
    DoorCtx &c = s_door[d];
    if (item.cmd == DC_INTERNAL_APPLY) {
        applyRuntimeSettings(d);
        return;
    }
    if (item.cmd == DC_INTERNAL_REPAIR || item.cmd == DC_INTERNAL_RESET_TIMES || item.cmd == DC_INTERNAL_SWAP) {
        maintenance(d, item.cmd, item.src);
        return;
    }
    if (item.cmd == DC_INTERNAL_PROTO) {
        if (!s_maintPending && !s_probing && c.present) {
            saveDetected(d, GDO_PROTOCOL_UNKNOWN); /* a new choice starts from scratch */
            restartDoor(d, (String("protocol ") + kProtoSettingNames[settingsGetInt(doorSetting(d, DS_PROTOCOL)) & 3]).c_str());
        }
        return;
    }
    if (item.cmd == DC_INTERNAL_DETECT) {
        if (!s_maintPending) {
            s_autoProbeDone = true; /* a manual check covers the automatic one */
            detectWiring(item.src < 4 ? kSrcNames[item.src] : "?");
        }
        return;
    }
    if (s_maintPending) {
        LOGW(TAG_DOOR, "door %u: %s ignored, controller is restarting", (unsigned)(d + 1),
             item.cmd < DC_COUNT ? kCmdNames[item.cmd] : "command");
        return;
    }
    if (!c.started) {
        return;
    }
    if (item.cmd == DC_RESYNC) {
        bool wasSilent = c.silent;
        c.silent = false;
        c.syncFailures = 0;
        c.nextSyncAtMs = 0;
        esp_err_t err = c.api->sync();
        LOGI(TAG_DOOR, "door %u: re-sync from %s%s%s", (unsigned)(d + 1), kSrcNames[item.src < 4 ? item.src : 0],
             wasSilent ? " (sending again)" : "", err == ESP_OK || err == ESP_ERR_INVALID_STATE ? "" : " failed");
        return;
    }
    if (isMoveCommand(item.cmd)) {
        bool locked, first = false;
        portENTER_CRITICAL(&s_doorMux);
        locked = c.lock.active();
        if (locked) {
            first = c.lock.noteBlocked();
            c.dirty = true; /* republish the real state to Google and the web page */
        }
        portEXIT_CRITICAL(&s_doorMux);
        if (locked) {
            if (first) {
                LOGI(TAG_DOOR, "door %u: %s from %s ignored, the door is moving (more taps ignored until it stops)",
                     (unsigned)(d + 1), kCmdNames[item.cmd], kSrcNames[item.src < 4 ? item.src : 0]);
            }
            return;
        }
    }
    uint8_t cmd = item.cmd;
    uint32_t arg = item.arg;
    if (cmd == DC_TOGGLE) {
        gdo_status_t st;
        copyStatus(d, st);
        if (st.door == GDO_DOOR_STATE_CLOSED) {
            cmd = DC_OPEN;
        } else if (st.door == GDO_DOOR_STATE_OPENING || st.door == GDO_DOOR_STATE_CLOSING) {
            cmd = DC_STOP;
        } else {
            cmd = DC_CLOSE;
        }
    }
    if (c.warnActive) {
        if (cmd == DC_CLOSE || (cmd == DC_MOVE && closingCommand(d, cmd, arg))) {
            c.warnPendingCmd = cmd; /* newest closing target wins, warning keeps running */
            c.warnPendingArg = arg;
            return;
        }
        if (cmd == DC_OPEN || cmd == DC_STOP || cmd == DC_MOVE) {
            cancelWarning(d, kCmdNames[cmd]);
            if (cmd == DC_STOP) {
                return;
            }
        }
    }
    bool isClose = closingCommand(d, cmd, arg);
    if (isClose && settingsGetBool(S_WARN_ENABLE)) {
        gdo_status_t st;
        copyStatus(d, st);
        uint32_t now = millis();
        c.warnActive = true;
        c.warnPendingCmd = cmd;
        c.warnPendingArg = arg;
        c.warnLightWasOn = st.light == GDO_LIGHT_STATE_ON;
        c.warnEndMs = now + (uint32_t)settingsGetInt(S_WARN_SECONDS) * 1000UL;
        c.warnNextToggleMs = now + DOOR_WARN_TOGGLE_MS;
        c.api->light_toggle();
        LOGI(TAG_DOOR, "door %u: %s from %s - flashing light for %lds first", (unsigned)(d + 1), kCmdNames[cmd],
             kSrcNames[item.src], (long)settingsGetInt(S_WARN_SECONDS));
        portENTER_CRITICAL(&s_doorMux);
        c.lock.onCommand(now, c.warnEndMs - now, st.close_ms, travelState(st.door));
        c.dirty = true;
        portEXIT_CRITICAL(&s_doorMux);
        return;
    }
    gdo_status_t before;
    copyStatus(d, before);
    esp_err_t err = sendCommand(d, cmd, arg);
    if (err == ESP_OK) {
        /* Lock for the travel the command starts (none for a stop or a door already there). */
        uint32_t travelMs = 0;
        bool moves = false;
        if (cmd == DC_OPEN || (cmd == DC_MOVE && arg == 0)) {
            moves = before.door != GDO_DOOR_STATE_OPEN && before.door != GDO_DOOR_STATE_OPENING;
            travelMs = before.open_ms;
        } else if (cmd == DC_CLOSE || (cmd == DC_MOVE && arg == 10000)) {
            moves = before.door != GDO_DOOR_STATE_CLOSED && before.door != GDO_DOOR_STATE_CLOSING;
            travelMs = before.close_ms;
        } else if (cmd == DC_MOVE && before.door_position >= 0 && (int32_t)arg != before.door_position) {
            moves = true;
            travelMs = (int32_t)arg > before.door_position ? before.close_ms : before.open_ms;
        }
        portENTER_CRITICAL(&s_doorMux);
        if (moves) {
            c.lock.onCommand(millis(), 0, travelMs, travelState(before.door));
        }
        /* Republish after every command: a controller that showed "waiting for motion" (Matter
         * Closure) learns at once whether the door will move or was already there. */
        c.dirty = true;
        portEXIT_CRITICAL(&s_doorMux);
        LOGI(TAG_DOOR, "door %u: %s from %s", (unsigned)(d + 1), kCmdNames[cmd], kSrcNames[item.src]);
    } else {
        LOGW(TAG_DOOR, "door %u: %s from %s failed (%s)", (unsigned)(d + 1), kCmdNames[cmd], kSrcNames[item.src],
             esp_err_to_name(err));
    }
}

static void housekeeping(uint8_t d, uint32_t now) {
    DoorCtx &c = s_door[d];
    if (!c.started || s_maintPending) {
        return;
    }
    gdo_status_t st;
    bool dirty, syncEvent, syncOk;
    uint16_t measOpen, measClose;
    portENTER_CRITICAL(&s_doorMux);
    st = c.status;
    dirty = c.dirty;
    c.dirty = false;
    syncEvent = c.syncEvent;
    c.syncEvent = false;
    syncOk = c.syncOk;
    measOpen = c.measuredOpen;
    c.measuredOpen = 0;
    measClose = c.measuredClose;
    c.measuredClose = 0;
    portEXIT_CRITICAL(&s_doorMux);

    if (syncEvent) {
        if (syncOk) {
            c.syncFailures = 0;
            c.nextSyncAtMs = 0;
            c.silent = false;
            LOGI(TAG_DOOR, "door %u: synced with opener (%s)", (unsigned)(d + 1), c.api->protocol_type_to_string(st.protocol));
            if (protocolIsAuto(d) && st.protocol > GDO_PROTOCOL_UNKNOWN && st.protocol < GDO_PROTOCOL_MAX &&
                st.protocol != c.detected) {
                saveDetected(d, st.protocol);
                LOGI(TAG_DOOR, "door %u: auto protocol found %s, kept for the next syncs", (unsigned)(d + 1),
                     c.api->protocol_type_to_string(st.protocol));
            }
        } else {
            c.syncFailures++;
            uint32_t bumped = st.rolling_code + DOOR_SYNC_ROLLING_BUMP;
            if (c.api->set_rolling_code(bumped) == ESP_OK) {
                saveRolling(d, bumped);
                c.lastRollingSeen = bumped;
            }
            if (!s_autoProbeDone && c.syncFailures >= WIRE_AUTO_AFTER_FAILS && settingsGetBool(S_DOORS_AUTOWIRE)) {
                s_autoProbeWanted = true;
            }
            if (c.syncFailures >= DOOR_SYNC_MAX_TRIES) {
                /* Safety: a line that does not answer is not sent to again. On an opener that speaks
                 * another protocol, or a plain push-button input, every request burst can look like a
                 * button press and move the door. Only Re-sync, a protocol change or the wiring check
                 * starts sending again. */
                c.silent = true;
                c.nextSyncAtMs = 0;
                if (protocolIsAuto(d) && c.detected != GDO_PROTOCOL_UNKNOWN) {
                    saveDetected(d, GDO_PROTOCOL_UNKNOWN); /* found protocol stopped working: detect again next time */
                }
                LOGW(TAG_DOOR, "door %u: no reply after %lu attempts, stopped sending (protocol %s); check door%u.protocol and wiring, then Re-sync",
                     (unsigned)(d + 1), (unsigned long)c.syncFailures, kProtoSettingNames[settingsGetInt(doorSetting(d, DS_PROTOCOL)) & 3],
                     (unsigned)(d + 1));
            } else {
                c.nextSyncAtMs = now + 5000UL;
                LOGW(TAG_DOOR, "door %u: no reply from opener (%lu of %u attempts), next try in 5s", (unsigned)(d + 1),
                     (unsigned long)c.syncFailures, (unsigned)DOOR_SYNC_MAX_TRIES);
            }
        }
    }
    if (c.nextSyncAtMs && !c.silent && (int32_t)(now - c.nextSyncAtMs) >= 0) {
        c.nextSyncAtMs = 0;
        esp_err_t err = c.api->sync();
        if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
            c.nextSyncAtMs = now + 5000;
        }
    }

    if (measOpen) {
        if (settingsGetBool(doorSetting(d, DS_LEARN)) && settingsGetInt(doorSetting(d, DS_OPEN_MS)) == 0) {
            String err;
            settingsSetInt(doorSetting(d, DS_OPEN_MS), measOpen, err);
        }
        LOGI(TAG_DOOR, "door %u: measured open time %u ms", (unsigned)(d + 1), (unsigned)measOpen);
    }
    if (measClose) {
        if (settingsGetBool(doorSetting(d, DS_LEARN)) && settingsGetInt(doorSetting(d, DS_CLOSE_MS)) == 0) {
            String err;
            settingsSetInt(doorSetting(d, DS_CLOSE_MS), measClose, err);
        }
        LOGI(TAG_DOOR, "door %u: measured close time %u ms", (unsigned)(d + 1), (unsigned)measClose);
    }

    if (st.rolling_code != c.lastRollingSeen) {
        c.lastRollingSeen = st.rolling_code;
        c.rollingChangedMs = now;
    }
    if (c.lastRollingSeen != c.savedRolling && now - c.rollingChangedMs >= DOOR_ROLLING_SAVE_DELAY_MS) {
        saveRolling(d, c.lastRollingSeen);
    }

    if (c.warnActive) {
        if ((int32_t)(now - c.warnEndMs) >= 0) {
            c.warnActive = false;
            bool lightOn = st.light == GDO_LIGHT_STATE_ON;
            if (lightOn != c.warnLightWasOn) {
                c.api->light_toggle();
            }
            esp_err_t err = sendCommand(d, c.warnPendingCmd, c.warnPendingArg);
            LOGI(TAG_DOOR, "door %u: %s after warning%s", (unsigned)(d + 1), kCmdNames[c.warnPendingCmd],
                 err == ESP_OK ? "" : " failed");
            dirty = true;
        } else if ((int32_t)(now - c.warnNextToggleMs) >= 0) {
            c.warnNextToggleMs += DOOR_WARN_TOGGLE_MS;
            c.api->light_toggle();
        }
    }

    if (st.door != c.loggedDoor) {
        bool opening = st.door == GDO_DOOR_STATE_OPENING;
        portENTER_CRITICAL(&s_doorMux);
        c.lock.onState(now, travelState(st.door), opening ? st.open_ms : st.close_ms);
        portEXIT_CRITICAL(&s_doorMux);
        c.fault.onState(now, travelState(st.door));
        if (st.door == GDO_DOOR_STATE_STOPPED) {
            int pct = openPercentOf(st);
            if (pct >= 0) {
                LOGI(TAG_DOOR, "door %u: Stopped at %d%% open", (unsigned)(d + 1), pct);
            } else {
                LOGI(TAG_DOOR, "door %u: Stopped, position unknown", (unsigned)(d + 1));
            }
        } else {
            LOGI(TAG_DOOR, "door %u: %s", (unsigned)(d + 1), c.api->door_state_to_string(st.door));
        }
        c.loggedDoor = st.door;
        dirty = true;
    }
    {
        bool moving = st.door == GDO_DOOR_STATE_OPENING || st.door == GDO_DOOR_STATE_CLOSING;
        bool released;
        portENTER_CRITICAL(&s_doorMux);
        released = c.lock.tick(now, c.warnActive, moving);
        portEXIT_CRITICAL(&s_doorMux);
        if (released) {
            if (moving) {
                c.fault.onNotFinished();
                LOGW(TAG_DOOR, "door %u: still reported %s after twice its travel time, commands allowed again",
                     (unsigned)(d + 1), c.api->door_state_to_string(st.door));
            } else {
                c.fault.onNoMotion();
                LOGW(TAG_DOOR, "door %u: no movement reported after the command, commands allowed again", (unsigned)(d + 1));
            }
            dirty = true;
        }
    }
    if (st.obstruction != c.loggedObst && st.obstruction != GDO_OBSTRUCTION_STATE_MAX) {
        if (st.obstruction == GDO_OBSTRUCTION_STATE_OBSTRUCTED) {
            LOGW(TAG_DOOR, "door %u: obstruction detected", (unsigned)(d + 1));
        } else if (c.loggedObst == GDO_OBSTRUCTION_STATE_OBSTRUCTED) {
            LOGI(TAG_DOOR, "door %u: obstruction cleared", (unsigned)(d + 1));
        }
        c.loggedObst = st.obstruction;
    }
    if (st.obst_raw != c.loggedObstRaw && st.obst_raw >= 0) {
        LOGI(TAG_DOOR, "door %u: opener obstruction reply 0x%02X (%s)", (unsigned)(d + 1), (unsigned)st.obst_raw,
             st.obstruction == GDO_OBSTRUCTION_STATE_OBSTRUCTED ? "obstructed" : "clear");
        c.loggedObstRaw = st.obst_raw;
    }
    if (st.synced != c.loggedSynced) {
        c.loggedSynced = st.synced;
        dirty = true;
    }
    {
        /* Faults for the smart home (doorfault). No reply = the opener stopped answering (a failed
         * sync since the last good one, or sending stopped after DOOR_SYNC_MAX_TRIES); a first sync still
         * in progress after boot is not a fault. */
        uint32_t openMin = (uint32_t)settingsGetInt(S_ALERT_OPEN_MIN);
        uint32_t partialMin = (uint32_t)settingsGetInt(S_ALERT_PARTIAL_MIN);
        bool obstructed = st.obstruction == GDO_OBSTRUCTION_STATE_OBSTRUCTED;
        bool noReply = c.silent || (!st.synced && c.syncFailures > 0);
        uint8_t was = c.fault.reasons();
        bool changed = c.fault.tick(now, openMin * 60000UL, partialMin * 60000UL, obstructed, noReply);
        uint8_t is = c.fault.reasons();
        if ((is & DFR_OPEN_LONG) && !(was & DFR_OPEN_LONG)) {
            LOGW(TAG_DOOR, "door %u: open for %lu min", (unsigned)(d + 1), (unsigned long)openMin);
        }
        if ((is & DFR_STOPPED_LONG) && !(was & DFR_STOPPED_LONG)) {
            LOGW(TAG_DOOR, "door %u: stopped part way for %lu min", (unsigned)(d + 1), (unsigned long)partialMin);
        }
        portENTER_CRITICAL(&s_doorMux);
        c.faultBits = c.fault.bits();
        c.faultReasons = is;
        c.faultSinceMs = c.fault.inStateMs(now);
        portEXIT_CRITICAL(&s_doorMux);
        if (changed) {
            dirty = true;
        }
    }

    if (dirty) {
        for (uint8_t i = 0; i < s_listenerCount; i++) {
            s_listeners[i](d);
        }
    }
}

static void doorTask(void *arg) {
    (void)arg;
    esp_task_wdt_add(nullptr);
    DoorQueueItem item;
    for (;;) {
        if (xQueueReceive(s_doorQueue, &item, pdMS_TO_TICKS(100)) == pdTRUE && item.door < s_doorCount) {
            execute(item);
        }
        uint32_t now = millis();
        for (uint8_t d = 0; d < s_doorCount; d++) {
            housekeeping(d, now);
        }
        if (s_autoProbeWanted && !s_autoProbeDone && !s_maintPending) {
            s_autoProbeWanted = false;
            s_autoProbeDone = true;
            bool moving = false;
            for (uint8_t d = 0; d < s_doorCount; d++) {
                gdo_status_t st;
                copyStatus(d, st);
                moving = moving || st.door == GDO_DOOR_STATE_OPENING || st.door == GDO_DOOR_STATE_CLOSING ||
                         s_door[d].warnActive;
            }
            if (!moving) {
                LOGW(TAG_DOOR, "a door does not answer: checking the wiring");
                detectWiring("auto");
            }
        }
        esp_task_wdt_reset();
    }
}

void doorsReleaseTxPins() {
    static const gpio_num_t kTx[WIRE_TX_PIN_COUNT] = WIRE_TX_PINS;
    for (uint8_t i = 0; i < WIRE_TX_PIN_COUNT; i++) {
        gpio_set_level(kTx[i], DOOR_UART_INVERTED ? 0 : 1);
        gpio_config_t io = {};
        io.pin_bit_mask = 1ULL << kTx[i];
        io.mode = GPIO_MODE_OUTPUT;
        io.pull_up_en = GPIO_PULLUP_DISABLE;
        io.pull_down_en = GPIO_PULLDOWN_DISABLE;
        io.intr_type = GPIO_INTR_DISABLE;
        gpio_config(&io);
    }
}

bool doorsBegin(uint8_t count) {
    s_doorCount = count > DOOR_MAX_COUNT ? DOOR_MAX_COUNT : count;
    s_doorNvsOpen = s_doorNvs.begin("gdo", false);
    if (!s_doorNvsOpen) {
        LOGE(TAG_DOOR, "door storage unavailable");
    }
    s_doorQueue = xQueueCreate(DOOR_CMD_QUEUE_DEPTH, sizeof(DoorQueueItem));
    if (!s_doorQueue) {
        return false;
    }
    loadWiring();
    for (uint8_t d = 0; d < DOOR_MAX_COUNT; d++) {
        loadDetected(d);
    }
    bool ok = true;
    for (uint8_t d = 0; d < DOOR_MAX_COUNT; d++) {
        DoorCtx &c = s_door[d];
        c.present = d < s_doorCount;
        c.loggedDoor = GDO_DOOR_STATE_UNKNOWN;
        c.loggedObst = GDO_OBSTRUCTION_STATE_MAX;
        c.loggedObstRaw = -1;
        c.status.door_position = -1;
        c.status.obst_raw = -1;
        if (c.present && !initDoor(d)) {
            ok = false;
        }
    }
    if (xTaskCreatePinnedToCore(doorTask, "doors", DOOR_TASK_STACK, nullptr, DOOR_TASK_PRIORITY, &s_doorTask, 1) != pdPASS) {
        return false;
    }
    return ok;
}

uint8_t doorsCount() { return s_doorCount; }

bool doorsCommand(uint8_t door, DoorCmd cmd, uint32_t arg, DoorCmdSource src, String &err, bool *lockRejected) {
    if (lockRejected) {
        *lockRejected = false;
    }
    if (door >= s_doorCount) {
        err = "no such door";
        return false;
    }
    if (s_probing) {
        err = "wiring check running, try again in a minute";
        return false;
    }
    if (!s_door[door].started) {
        err = "door driver not running";
        return false;
    }
    if (cmd >= DC_COUNT) {
        err = "unknown command";
        return false;
    }
    if (cmd != DC_RESYNC) {
        bool synced;
        portENTER_CRITICAL(&s_doorMux);
        synced = s_door[door].status.synced;
        portEXIT_CRITICAL(&s_doorMux);
        if (!synced) {
            err = "door is not synced with its opener (check the protocol and wiring, then Re-sync)";
            return false;
        }
    }
    if (s_maintPending) {
        err = "controller is restarting";
        return false;
    }
    if (cmd == DC_MOVE && arg > 10000) {
        err = "position out of range";
        return false;
    }
    if (isMoveCommand(cmd)) {
        bool locked, first = false;
        portENTER_CRITICAL(&s_doorMux);
        locked = s_door[door].lock.active();
        if (locked) {
            first = s_door[door].lock.noteBlocked();
            s_door[door].dirty = true; /* republish the real state to Google and the web page */
        }
        portEXIT_CRITICAL(&s_doorMux);
        if (locked) {
            if (first) {
                LOGI(TAG_DOOR, "door %u: %s from %s ignored, the door is moving (more taps ignored until it stops)",
                     (unsigned)(door + 1), kCmdNames[cmd], kSrcNames[src < 4 ? src : 0]);
            }
            err = "the door is moving; commands are ignored until it is fully open, closed or stopped";
            if (lockRejected) {
                *lockRejected = true;
            }
            return false;
        }
    }
    DoorQueueItem item = {door, (uint8_t)cmd, (uint8_t)src, arg};
    if (xQueueSendToBack(s_doorQueue, &item, 0) != pdTRUE) {
        err = "busy, try again";
        return false;
    }
    return true;
}

bool doorsSnapshot(uint8_t door, DoorSnapshot &out) {
    memset(&out, 0, sizeof(out));
    if (door >= DOOR_MAX_COUNT) {
        return false;
    }
    DoorCtx &c = s_door[door];
    out.present = c.present;
    out.started = c.started;
    portENTER_CRITICAL(&s_doorMux);
    out.status = c.status;
    out.lastEventMs = c.lastEventMs;
    out.travelLock = c.lock.active();
    out.faultBits = c.faultBits;
    out.faultReasons = c.faultReasons;
    out.inStateMs = c.faultSinceMs;
    portEXIT_CRITICAL(&s_doorMux);
    out.warning = c.warnActive;
    uint32_t now = millis();
    out.warningLeftMs = c.warnActive && (int32_t)(c.warnEndMs - now) > 0 ? c.warnEndMs - now : 0;
    out.syncFailures = c.syncFailures;
    settingsGetStr(doorSetting(door, DS_NAME), out.name, sizeof(out.name));
    return true;
}

void doorsNotifyChanged(uint8_t door) {
    if (door >= s_doorCount) {
        return;
    }
    portENTER_CRITICAL(&s_doorMux);
    s_door[door].dirty = true;
    portEXIT_CRITICAL(&s_doorMux);
}

bool doorsAddListener(DoorChangedFn fn) {
    /* Called during setup, before the door task starts calling listeners. */
    if (!fn || s_listenerCount >= DOOR_MAX_LISTENERS) {
        return false;
    }
    s_listeners[s_listenerCount++] = fn;
    return true;
}

bool doorsMaintenance(uint8_t door, DoorMaint what, DoorCmdSource src, String &err) {
    if (door >= s_doorCount || !s_door[door].present) {
        err = "no such door";
        return false;
    }
    if (!s_doorQueue) {
        err = "door task not running";
        return false;
    }
    if (what == DM_SWAP && s_doorCount < 2) {
        err = "swap needs two doors";
        return false;
    }
    if (s_probing) {
        err = "wiring check running, try again in a minute";
        return false;
    }
    uint8_t cmd = what == DM_REPAIR ? DC_INTERNAL_REPAIR : what == DM_SWAP ? DC_INTERNAL_SWAP : DC_INTERNAL_RESET_TIMES;
    DoorQueueItem item = {door, cmd, (uint8_t)src, 0};
    if (xQueueSendToBack(s_doorQueue, &item, pdMS_TO_TICKS(100)) != pdTRUE) {
        err = "busy, try again";
        return false;
    }
    return true;
}

bool doorsRestartPending() { return s_maintPending; }

void doorsApplySetting(SettingId id) {
    for (uint8_t d = 0; d < s_doorCount; d++) {
        if (id >= doorSetting(d, DS_NAME) && (int)id < (int)doorSetting(d, DS_NAME) + (int)DS_COUNT) {
            DoorQueueItem item = {d, (uint8_t)(id == doorSetting(d, DS_PROTOCOL) ? DC_INTERNAL_PROTO : DC_INTERNAL_APPLY), SRC_CLI, 0};
            if (s_doorQueue) {
                xQueueSendToBack(s_doorQueue, &item, pdMS_TO_TICKS(50));
            }
        }
    }
}

const char *doorsCmdName(DoorCmd cmd) { return cmd < DC_COUNT ? kCmdNames[cmd] : "?"; }

int doorsParseCmd(const char *word) {
    for (uint8_t i = 0; i < DC_COUNT; i++) {
        if (strcasecmp(word, kCmdNames[i]) == 0) {
            return i;
        }
    }
    return -1;
}

static int doorOpenPercent(const gdo_status_t &st) {
    if (st.door_position < 0) {
        return -1;
    }
    return 100 - (int)((st.door_position + 50) / 100);
}

String doorsStatusLine(uint8_t door) {
    DoorSnapshot s;
    if (!doorsSnapshot(door, s) || !s.present) {
        return "not configured";
    }
    if (!s.started) {
        return "driver not running";
    }
    const gdo_api_t *a = s_door[door].api;
    String line = String(s.name) + ": " + a->door_state_to_string(s.status.door);
    int pct = doorOpenPercent(s.status);
    if (pct >= 0) {
        line += " (" + String(pct) + "% open)";
    }
    if (s.warning) {
        line += " [closing after warning, " + String((s.warningLeftMs + 999) / 1000) + "s]";
    }
    line += ", light " + String(a->light_state_to_string(s.status.light));
    line += ", lock " + String(a->lock_state_to_string(s.status.lock));
    line += ", obstruction " + String(a->obstruction_state_to_string(s.status.obstruction));
    if (s.status.obst_raw >= 0) {
        char rb[8];
        snprintf(rb, sizeof(rb), "0x%02X", (unsigned)s.status.obst_raw);
        line += " (reply " + String(rb) + ")";
    }
    line += s.status.synced ? ", synced" : ", NOT synced";
    line += ", protocol " + String(kProtoSettingNames[settingsGetInt(doorSetting(door, DS_PROTOCOL)) & 3]);
    if (s_door[door].detected != GDO_PROTOCOL_UNKNOWN) {
        line += " (found " + String(a->protocol_type_to_string(s_door[door].detected)) + ")";
    }
    if (s_door[door].silent) {
        line += ", STOPPED SENDING (Re-sync to try again)";
    }
    if (s.faultReasons) {
        line += ", alerts: " + doorsAlertText(s.faultReasons);
    }
    return line;
}

String doorsAlertText(uint8_t reasons) {
    static const struct {
        uint8_t r;
        const char *text;
    } kText[] = {{DFR_OPEN_LONG, "left open"},           {DFR_STOPPED_LONG, "stopped part way"},
                 {DFR_NOT_FINISHED, "did not finish moving"}, {DFR_NO_MOTION, "did not move"},
                 {DFR_OBSTRUCTED, "obstruction"},       {DFR_NO_REPLY, "opener not answering"}};
    String t;
    for (size_t i = 0; i < sizeof(kText) / sizeof(kText[0]); i++) {
        if (reasons & kText[i].r) {
            t += t.length() ? ", " : "";
            t += kText[i].text;
        }
    }
    return t.length() ? t : String("none");
}

String doorsStatusJson(uint8_t door) {
    DoorSnapshot s;
    doorsSnapshot(door, s);
    String j = "{\"door\":" + String(door + 1) + ",\"present\":" + (s.present ? "true" : "false");
    j += ",\"name\":";
    jsonAppendEscaped(j, s.name);
    if (s.present && s.started) {
        const gdo_api_t *a = s_door[door].api;
        j += ",\"running\":true,\"synced\":" + String(s.status.synced ? "true" : "false");
        j += ",\"state\":" + jsonString(a->door_state_to_string(s.status.door));
        j += ",\"open_pct\":" + String(doorOpenPercent(s.status));
        j += ",\"light\":" + jsonString(a->light_state_to_string(s.status.light));
        j += ",\"lock\":" + jsonString(a->lock_state_to_string(s.status.lock));
        j += ",\"obstruction\":" + jsonString(a->obstruction_state_to_string(s.status.obstruction));
        j += ",\"obstruction_reply\":" + String((int)s.status.obst_raw);
        j += ",\"motion\":" + jsonString(a->motion_state_to_string(s.status.motion));
        j += ",\"motor\":" + jsonString(a->motor_state_to_string(s.status.motor));
        j += ",\"learn\":" + jsonString(a->learn_state_to_string(s.status.learn));
        j += ",\"protocol\":" + jsonString(a->protocol_type_to_string(s.status.protocol));
        j += ",\"protocol_setting\":" + jsonString(kProtoSettingNames[settingsGetInt(doorSetting(door, DS_PROTOCOL)) & 3]);
        j += ",\"auto_found\":" +
             jsonString(s_door[door].detected != GDO_PROTOCOL_UNKNOWN ? a->protocol_type_to_string(s_door[door].detected) : "");
        j += ",\"silent\":" + String(s_door[door].silent ? "true" : "false");
        j += ",\"openings\":" + String(s.status.openings);
        j += ",\"open_ms\":" + String(s.status.open_ms) + ",\"close_ms\":" + String(s.status.close_ms);
        j += ",\"warning\":" + String(s.warning ? "true" : "false");
        j += ",\"travel_lock\":" + String(s.travelLock ? "true" : "false");
        j += ",\"faults\":" + String(s.faultBits);
        j += ",\"alerts\":[";
        static const struct { uint8_t r; const char *key; } kAlert[] = {
            {DFR_OPEN_LONG, "open_long"}, {DFR_STOPPED_LONG, "stopped_long"}, {DFR_NOT_FINISHED, "not_finished"},
            {DFR_NO_MOTION, "no_motion"}, {DFR_OBSTRUCTED, "obstructed"}, {DFR_NO_REPLY, "no_reply"}};
        bool firstAlert = true;
        for (size_t i = 0; i < sizeof(kAlert) / sizeof(kAlert[0]); i++) {
            if (s.faultReasons & kAlert[i].r) {
                j += firstAlert ? "" : ",";
                j += jsonString(kAlert[i].key);
                firstAlert = false;
            }
        }
        j += "],\"state_s\":" + String(s.inStateMs / 1000);
        j += ",\"warning_left_s\":" + String((s.warningLeftMs + 999) / 1000);
        j += ",\"sync_failures\":" + String(s.syncFailures);
        char cid[12];
        snprintf(cid, sizeof(cid), "0x%08lX", (unsigned long)s.status.client_id);
        j += ",\"client_id\":" + jsonString(cid) + ",\"rolling\":" + String(s.status.rolling_code);
        j += ",\"last_event_s\":" + String(s.lastEventMs ? (millis() - s.lastEventMs) / 1000 : 0);
    } else {
        j += ",\"running\":false";
    }
    j += '}';
    return j;
}

bool doorsHealthy() {
    for (uint8_t d = 0; d < s_doorCount; d++) {
        if (!s_door[d].started) {
            return false;
        }
    }
    return true;
}

bool doorsDetectWiring(DoorCmdSource src, String &err) {
    if (!s_doorQueue || s_doorCount == 0) {
        err = "door task not running";
        return false;
    }
    if (s_maintPending) {
        err = "controller is restarting";
        return false;
    }
    if (s_probing) {
        err = "wiring check already running";
        return false;
    }
    DoorQueueItem item = {0, DC_INTERNAL_DETECT, (uint8_t)src, 0};
    if (xQueueSendToBack(s_doorQueue, &item, pdMS_TO_TICKS(100)) != pdTRUE) {
        err = "busy, try again";
        return false;
    }
    return true;
}

bool doorsWiringCheckRunning() { return s_probing; }

String doorsWiringText() {
    String s;
    for (uint8_t d = 0; d < s_doorCount; d++) {
        const DoorCtx &c = s_door[d];
        s += "door " + String(d + 1) + ": tx GPIO" + String((int)c.txPin) + ", rx GPIO" + String((int)c.rxPin);
        if (c.rxPlain) {
            s += " (rx not inverted)";
        }
        if (c.txPin == defaultTx(d) && c.rxPin == defaultRx(d) && !c.rxPlain) {
            s += " (default)";
        }
        s += "\r\n";
    }
    s += "auto check: " + String(settingsGetBool(S_DOORS_AUTOWIRE) ? "on" : "off");
    if (s_probing) {
        s += ", running now";
    }
    char last[sizeof(s_wireResult)];
    portENTER_CRITICAL(&s_doorMux);
    strlcpy(last, s_wireResult, sizeof(last));
    portEXIT_CRITICAL(&s_doorMux);
    s += "\r\nlast check: " + String(last[0] ? last : "not run since restart");
    return s;
}

String doorsWiringJson() {
    String j = "{\"auto\":" + String(settingsGetBool(S_DOORS_AUTOWIRE) ? "true" : "false");
    j += ",\"running\":" + String(s_probing ? "true" : "false") + ",\"doors\":[";
    for (uint8_t d = 0; d < s_doorCount; d++) {
        const DoorCtx &c = s_door[d];
        if (d) {
            j += ',';
        }
        j += "{\"tx\":" + String((int)c.txPin) + ",\"rx\":" + String((int)c.rxPin) +
             ",\"rx_inverted\":" + String(c.rxPlain ? "false" : "true") + ",\"default\":" +
             String(c.txPin == defaultTx(d) && c.rxPin == defaultRx(d) && !c.rxPlain ? "true" : "false") + "}";
    }
    char last[sizeof(s_wireResult)];
    portENTER_CRITICAL(&s_doorMux);
    strlcpy(last, s_wireResult, sizeof(last));
    portEXIT_CRITICAL(&s_doorMux);
    j += "],\"last\":";
    jsonAppendEscaped(j, last);
    j += '}';
    return j;
}

/* ================================================================================================
 * recovery
 * ================================================================================================ */
/*
 * recovery - boot-loop safe mode and crash record (see recovery, recoverylogic).
 *
 * The unstable-boot count lives in NVS (survives power loss). Whether a software restart was asked
 * for by a person or done by the firmware on its own is passed to the next boot in RTC memory that
 * the C runtime does not clear; a power-on leaves that memory undefined, so it carries a magic value.
 * The crash summary is read from the core dump the panic handler writes to the coredump partition.
 */

static const char *TAG_RECOVERY = "recovery";

#define REC_RTC_MAGIC 0x52435652u /* "RCVR" */
#define REC_RTC_USER 1u
#define REC_RTC_AUTO 2u

RTC_NOINIT_ATTR static uint32_t s_rtcMagic;
RTC_NOINIT_ATTR static uint32_t s_rtcKind;

static bool s_safe;
static uint8_t s_recoveryCount;
static bool s_cleared;
static RecReset s_reset = RR_OTHER;
static String s_crash;

static bool storeCount(uint8_t c) {
    Preferences p;
    if (!p.begin(RECOVERY_NVS_NAMESPACE, false)) {
        return false;
    }
    bool ok = p.putUChar("unst", c) == sizeof(uint8_t);
    p.end();
    return ok;
}

static uint8_t loadCount() {
    Preferences p;
    if (!p.begin(RECOVERY_NVS_NAMESPACE, true)) {
        return 0; /* namespace not created yet: nothing counted so far */
    }
    uint8_t c = p.getUChar("unst", 0);
    p.end();
    return c;
}

static RecReset classify(esp_reset_reason_t r, bool markValid, uint32_t kind) {
    switch (r) {
    case ESP_RST_POWERON:
    case ESP_RST_BROWNOUT: return RR_POWER;
    case ESP_RST_PANIC:
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT: return RR_CRASH;
    case ESP_RST_SW: return (markValid && kind == REC_RTC_USER) ? RR_SW_USER : RR_SW_AUTO;
    default: return RR_OTHER;
    }
}

static const char *resetName(RecReset r) {
    switch (r) {
    case RR_POWER: return "power on (not counted, clears the count)";
    case RR_CRASH: return "crash or watchdog (counted)";
    case RR_SW_AUTO: return "automatic restart (counted)";
    case RR_SW_USER: return "requested restart (not counted)";
    default: return "other reset (not counted)";
    }
}

/* Summary of the saved core dump: task, crash point, call chain, panic reason, build. */
static String readCrash() {
    if (esp_core_dump_image_check() != ESP_OK) {
        return String("");
    }
    esp_core_dump_summary_t *sum = (esp_core_dump_summary_t *)malloc(sizeof(esp_core_dump_summary_t));
    if (sum == nullptr) {
        return String("saved crash dump present (not enough memory to read it)");
    }
    String t;
    if (esp_core_dump_get_summary(sum) == ESP_OK) {
        char buf[48];
        sum->exc_task[sizeof(sum->exc_task) - 1] = '\0';
        t = String("task ") + sum->exc_task;
        snprintf(buf, sizeof(buf), ", pc 0x%08lx", (unsigned long)sum->exc_pc);
        t += buf;
        uint32_t depth = sum->exc_bt_info.depth;
        if (depth > RECOVERY_CRASH_BT_MAX) {
            depth = RECOVERY_CRASH_BT_MAX;
        }
        if (depth > 0) {
            t += ", backtrace";
            for (uint32_t i = 0; i < depth; i++) {
                snprintf(buf, sizeof(buf), " 0x%08lx", (unsigned long)sum->exc_bt_info.bt[i]);
                t += buf;
            }
            if (sum->exc_bt_info.corrupted) {
                t += " (corrupted)";
            }
        }
        char sha[9];
        memcpy(sha, sum->app_elf_sha256, 8);
        sha[8] = '\0';
        t += String(", build ") + sha;
    } else {
        t = "saved crash dump present (summary not readable)";
    }
    free(sum);
    char *reason = (char *)malloc(RECOVERY_CRASH_REASON_MAX);
    if (reason != nullptr) {
        if (esp_core_dump_get_panic_reason(reason, RECOVERY_CRASH_REASON_MAX) == ESP_OK) {
            reason[RECOVERY_CRASH_REASON_MAX - 1] = '\0';
            for (char *p = reason; *p; p++) {
                if (*p == '\r' || *p == '\n' || (uint8_t)*p < 0x20 || (uint8_t)*p > 0x7E) {
                    *p = ' ';
                }
            }
            t += String(", reason: ") + reason;
        }
        free(reason);
    }
    return t;
}

void recoveryBegin() {
    esp_reset_reason_t rr = esp_reset_reason();
    bool markValid = s_rtcMagic == REC_RTC_MAGIC;
    uint32_t kind = s_rtcKind;
    s_rtcMagic = 0; /* the next restart counts as automatic unless it is marked again */
    s_rtcKind = 0;
    s_reset = classify(rr, markValid, kind);
    uint8_t stored = loadCount();
    RecBoot b = recOnBoot(stored, s_reset, RECOVERY_THRESHOLD);
    s_recoveryCount = b.count;
    s_safe = b.safe;
    if (b.count != stored && !storeCount(b.count)) {
        LOGE(TAG_RECOVERY, "could not save the restart count");
    }
    s_crash = readCrash();
    if (s_reset == RR_CRASH) {
        LOGE(TAG_RECOVERY, "restarted after a crash: %s", s_crash.length() ? s_crash.c_str() : "no crash dump saved");
    }
    if (s_safe) {
        LOGE(TAG_RECOVERY, "SAFE MODE: %u unstable restarts in a row; doors, Matter and MQTT are off. Cycle the power or use "
                  "recovery normal to leave",
             (unsigned)s_recoveryCount);
    } else if (s_recoveryCount > 0) {
        LOGW(TAG_RECOVERY, "boot: %s, unstable restarts %u of %u", resetName(s_reset), (unsigned)s_recoveryCount,
             (unsigned)RECOVERY_THRESHOLD);
    }
}

void recoveryLoop() {
    if (s_cleared) {
        return;
    }
    if (recShouldClear(s_recoveryCount, s_safe, millis(), RECOVERY_STABLE_MS)) {
        if (storeCount(0)) {
            LOGI(TAG_RECOVERY, "running stable for %lus, restart count cleared", (unsigned long)(RECOVERY_STABLE_MS / 1000UL));
            s_recoveryCount = 0;
            s_cleared = true;
        }
    } else if (s_recoveryCount == 0 || s_safe) {
        s_cleared = true; /* nothing to clear in this boot */
    }
}

bool recoverySafeMode() { return s_safe; }
uint8_t recoveryCount() { return s_recoveryCount; }

void recoveryMarkRestart(bool automatic) {
    s_rtcKind = automatic ? REC_RTC_AUTO : REC_RTC_USER;
    s_rtcMagic = REC_RTC_MAGIC;
}

void recoveryClearForNewFirmware() {
    if (!storeCount(0)) {
        LOGE(TAG_RECOVERY, "could not clear the restart count for the new firmware");
    }
}

bool recoveryRequestNormal() {
    if (!storeCount(0)) {
        return false;
    }
    LOGI(TAG_RECOVERY, "leaving safe mode at the next restart");
    return true;
}

bool recoveryRequestSafe() {
    if (!storeCount(RECOVERY_THRESHOLD)) {
        return false;
    }
    LOGW(TAG_RECOVERY, "safe mode at the next restart (requested)");
    return true;
}

String recoveryResetText() { return String(resetName(s_reset)); }

String recoveryCrashText() { return s_crash.length() ? s_crash : String("none"); }

bool recoveryEraseCrash() {
    if (esp_core_dump_image_erase() != ESP_OK) {
        return false;
    }
    s_crash = "";
    return true;
}

String recoveryStatusText() {
    String t = s_safe ? String("SAFE MODE") : String("normal");
    t += ", unstable restarts " + String(s_recoveryCount) + " of " + String(RECOVERY_THRESHOLD);
    t += "\r\nthis boot: " + recoveryResetText();
    t += "\r\nsaved crash: " + recoveryCrashText();
    return t;
}

String recoveryStatusJson() {
    String j = "{\"safe\":" + String(s_safe ? "true" : "false");
    j += ",\"count\":" + String(s_recoveryCount);
    j += ",\"threshold\":" + String(RECOVERY_THRESHOLD);
    j += ",\"boot\":" + jsonString(recoveryResetText().c_str());
    j += ",\"crash\":" + jsonString(s_crash.c_str());
    j += '}';
    return j;
}

/* ================================================================================================
 * health
 * ================================================================================================ */
/*
 * health - task watchdog, OTA image verification / rollback, deferred reboot.
 *
 * After an OTA update the new image boots in "pending verify" state. It is marked
 * valid only once it has run OTA_VERIFY_MIN_UPTIME_MS with the web server answering
 * its self test (so it can be updated again remotely) and Matter running when
 * configured. If that does not happen by OTA_VERIFY_DEADLINE_MS, or the image
 * resets before being marked valid, the bootloader returns to the previous image.
 */

static const char *TAG_HEALTH = "health";

/* Arduino core marks the running image valid at boot unless this returns true. */
extern "C" bool verifyRollbackLater() { return true; }

static bool s_pendingVerify;
static bool s_verified;
static volatile bool s_webOk;
static volatile bool s_rebootPending;
static volatile uint32_t s_rebootAtMs;
static volatile bool s_rebootAuto;
static char s_rebootReason[48];

void healthBegin() {
    esp_task_wdt_config_t cfg = {};
    cfg.timeout_ms = TWDT_TIMEOUT_MS;
    cfg.idle_core_mask = (1 << 0);
    cfg.trigger_panic = true;
    if (esp_task_wdt_reconfigure(&cfg) != ESP_OK) {
        LOGW(TAG_HEALTH, "task watchdog reconfigure failed");
    }
    if (esp_task_wdt_add(nullptr) != ESP_OK) {
        LOGW(TAG_HEALTH, "loop task not added to watchdog");
    }
    const esp_partition_t *running = esp_ota_get_running_partition();
    esp_ota_img_states_t state;
    if (running && esp_ota_get_state_partition(running, &state) == ESP_OK && state == ESP_OTA_IMG_PENDING_VERIFY) {
        s_pendingVerify = true;
        LOGW(TAG_HEALTH, "new firmware on trial, verifying");
    }
    LOGI(TAG_HEALTH, "boot: %s, running %s", healthResetReasonText().c_str(), running ? running->label : "?");
}

void healthLoop() {
    esp_task_wdt_reset();
    uint32_t now = millis();
    if (s_pendingVerify && !s_verified) {
        bool matterOk = !wifiConfigured() || matterBridgeStarted() || recoverySafeMode();
        if (now >= OTA_VERIFY_MIN_UPTIME_MS && s_webOk && matterOk) {
            if (esp_ota_mark_app_valid_cancel_rollback() == ESP_OK) {
                s_verified = true;
                s_pendingVerify = false;
                LOGI(TAG_HEALTH, "new firmware verified and kept");
            }
        } else if (now >= OTA_VERIFY_DEADLINE_MS) {
            LOGE(TAG_HEALTH, "new firmware failed checks (web %s, matter %s), rolling back", s_webOk ? "ok" : "fail",
                 matterOk ? "ok" : "fail");
            delay(500);
            recoveryMarkRestart(true);
            esp_ota_mark_app_invalid_rollback_and_reboot();
        }
    }
    if (s_rebootPending && (int32_t)(now - s_rebootAtMs) >= 0) {
        LOGW(TAG_HEALTH, "rebooting: %s", s_rebootReason);
        delay(300);
        recoveryMarkRestart(s_rebootAuto);
        esp_restart();
    }
}

void healthScheduleReboot(uint32_t delayMs, const char *reason, bool automatic) {
    strlcpy(s_rebootReason, reason ? reason : "requested", sizeof(s_rebootReason));
    s_rebootAuto = automatic;
    s_rebootAtMs = millis() + delayMs;
    s_rebootPending = true;
}

bool healthRebootPending() { return s_rebootPending; }
void healthSetWebOk(bool ok) { s_webOk = ok; }
bool healthOtaPendingVerify() { return s_pendingVerify && !s_verified; }

String healthResetReasonText() {
    switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "power on";
    case ESP_RST_EXT: return "external reset";
    case ESP_RST_SW: return "software restart";
    case ESP_RST_PANIC: return "crash (panic)";
    case ESP_RST_INT_WDT: return "interrupt watchdog";
    case ESP_RST_TASK_WDT: return "task watchdog";
    case ESP_RST_WDT: return "other watchdog";
    case ESP_RST_DEEPSLEEP: return "deep sleep wake";
    case ESP_RST_BROWNOUT: return "brownout (power dip)";
    case ESP_RST_SDIO: return "SDIO reset";
    default: return "unknown";
    }
}

String healthOtaStatusText() {
    const esp_partition_t *running = esp_ota_get_running_partition();
    const esp_partition_t *next = esp_ota_get_next_update_partition(nullptr);
    String s = String("running ") + (running ? running->label : "?") + ", next update slot " + (next ? next->label : "none");
    if (healthOtaPendingVerify()) {
        s += ", verifying new firmware";
    }
    return s;
}

String healthStatusJson() {
    const esp_partition_t *running = esp_ota_get_running_partition();
    String j = "{\"version\":" + jsonString(FW_VERSION_STRING);
    j += ",\"uptime_s\":" + String(millis() / 1000);
    j += ",\"uptime\":" + jsonString(formatUptime(millis() / 1000).c_str());
    j += ",\"reset_reason\":" + jsonString(healthResetReasonText().c_str());
    j += ",\"heap_free\":" + String(ESP.getFreeHeap());
    j += ",\"heap_min\":" + String(ESP.getMinFreeHeap());
    j += ",\"heap_max_block\":" + String(ESP.getMaxAllocHeap());
    j += ",\"ram8_free\":" + String(heap_caps_get_free_size(MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL));
    j += ",\"ram8_min\":" + String(heap_caps_get_minimum_free_size(MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL));
    j += ",\"ram8_max_block\":" + String(heap_caps_get_largest_free_block(MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL));
    j += ",\"partition\":" + jsonString(running ? running->label : "?");
    j += ",\"ota_verifying\":" + String(healthOtaPendingVerify() ? "true" : "false");
    j += ",\"log_flash_ok\":" + String(logFlashOk() ? "true" : "false");
    j += ",\"recovery\":" + recoveryStatusJson();
    j += '}';
    return j;
}

/* ================================================================================================
 * netwifi
 * ================================================================================================ */
/*
 * netwifi - Wi-Fi station, setup portal (SoftAP + captive DNS) and recovery.
 *
 * - No saved network: portal only, until credentials are saved (then reboot).
 * - Saved network: station with auto reconnect. If the network stays down for
 *   wifi.portal_after seconds the portal opens as well, while the station keeps
 *   retrying; the portal closes again a minute after the network returns.
 * Saved credentials are never cleared by the firmware itself.
 */

static const char *TAG_WIFI = "wifi";

static DNSServer s_dns;
static bool s_configured;
static bool s_firstBootPortal;
static bool s_portal;
static bool s_dnsRunning;
static volatile bool s_staUp;
static volatile uint32_t s_staDownSinceMs;
static uint32_t s_staUpSinceMs;
static String s_apSsid;
static const IPAddress kApIp(AP_IP_OCTETS);
static const IPAddress kApMask(AP_NETMASK_OCTETS);

static SemaphoreHandle_t s_scanMutex;      /* one scan at a time: web, CLI, roaming */
static uint32_t s_webScanStartMs;          /* async web scan, results expire if never collected */
static bool s_webScanPending;
static volatile bool s_locked;             /* current connect attempt is tied to one access point */
static uint8_t s_lockedBssid[6];
static volatile uint8_t s_lastReason;      /* last disconnect reason code */
static volatile uint32_t s_connectCount;   /* successful connections since boot */
static volatile bool s_psWarned;
static volatile uint32_t s_lastAttemptMs;  /* last connect or reconnect this firmware started */

static bool scanLock(uint32_t waitMs) {
    return s_scanMutex && xSemaphoreTake(s_scanMutex, pdMS_TO_TICKS(waitMs)) == pdTRUE;
}
static void scanUnlock() { xSemaphoreGive(s_scanMutex); }

/* Results of an async web scan that nobody collected would block every later scan. */
static void expireStaleWebScan() {
    if (s_webScanPending && millis() - s_webScanStartMs > WIFI_WEB_SCAN_EXPIRE_MS) {
        if (WiFi.scanComplete() != WIFI_SCAN_RUNNING) {
            WiFi.scanDelete();
            s_webScanPending = false;
        }
    }
}

/* Modem sleep makes the access point buffer frames for us; this controller must always listen. */
static void assertNoPowerSave() {
    esp_err_t err = esp_wifi_set_ps(WIFI_PS_NONE);
    if (err != ESP_OK && !s_psWarned) {
        s_psWarned = true;
        LOGE(TAG_WIFI, "could not turn Wi-Fi power save off (%s)", esp_err_to_name(err));
    }
}

static void onWiFiEvent(arduino_event_id_t event, arduino_event_info_t info) {
    switch (event) {
    case ARDUINO_EVENT_WIFI_STA_GOT_IP: {
        s_staUp = true;
        s_staUpSinceMs = millis();
        s_connectCount = s_connectCount + 1;
        assertNoPowerSave();
        wifi_ap_record_t ap;
        bool haveAp = esp_wifi_sta_get_ap_info(&ap) == ESP_OK;
        char bssid[18] = "?";
        if (haveAp) {
            macToText(ap.bssid, bssid, sizeof(bssid));
        }
        LOGI(TAG_WIFI, "connected, IP %s, AP %s ch %d, RSSI %d", IPAddress(info.got_ip.ip_info.ip.addr).toString().c_str(),
             bssid, haveAp ? (int)ap.primary : 0, haveAp ? (int)ap.rssi : 0);
        break;
    }
    case ARDUINO_EVENT_WIFI_STA_DISCONNECTED:
        s_lastReason = info.wifi_sta_disconnected.reason;
        if (s_staUp) {
            LOGW(TAG_WIFI, "disconnected (reason %u %s)", (unsigned)info.wifi_sta_disconnected.reason,
                 WiFi.disconnectReasonName((wifi_err_reason_t)info.wifi_sta_disconnected.reason));
            s_staDownSinceMs = millis();
        }
        s_staUp = false;
        break;
    case ARDUINO_EVENT_WIFI_AP_STACONNECTED:
        LOGI(TAG_WIFI, "portal: client joined");
        break;
    default:
        break;
    }
}

static void startPortal() {
    if (s_portal) {
        return;
    }
    String apPass = settingsGetString(S_WIFI_AP_PASS);
    WiFi.mode(s_configured ? WIFI_AP_STA : WIFI_AP);
    if (!WiFi.softAPConfig(kApIp, kApIp, kApMask)) {
        LOGE(TAG_WIFI, "portal: address setup failed");
    }
    bool ok = WiFi.softAP(s_apSsid.c_str(), apPass.length() ? apPass.c_str() : nullptr, AP_CHANNEL, 0, AP_MAX_CLIENTS);
    if (!ok) {
        LOGE(TAG_WIFI, "portal: could not start access point");
        return;
    }
    s_dns.setErrorReplyCode(DNSReplyCode::NoError);
    s_dnsRunning = s_dns.start(DNS_PORT, "*", kApIp);
    s_portal = true;
    LOGI(TAG_WIFI, "setup portal open: join \"%s\" and browse to http://%s", s_apSsid.c_str(), kApIp.toString().c_str());
}

static void stopPortal() {
    if (!s_portal) {
        return;
    }
    if (s_dnsRunning) {
        s_dns.stop();
        s_dnsRunning = false;
    }
    WiFi.softAPdisconnect(true);
    WiFi.mode(WIFI_STA);
    s_portal = false;
    LOGI(TAG_WIFI, "setup portal closed");
}

void wifiBegin() {
    if (!s_scanMutex) {
        s_scanMutex = xSemaphoreCreateMutex();
    }
    String host = settingsGetString(S_HOSTNAME);
    String ssid = settingsGetString(S_WIFI_SSID);
    String pass = settingsGetString(S_WIFI_PASS);
    String id = deviceIdHex();
    s_apSsid = String(AP_SSID_PREFIX) + id.substring(id.length() - 4);
    s_configured = ssid.length() > 0;

    WiFi.onEvent(onWiFiEvent);
    WiFi.persistent(false);
    WiFi.setHostname(host.c_str());
    if (!s_configured) {
        s_firstBootPortal = true;
        LOGW(TAG_WIFI, "no Wi-Fi saved");
        startPortal();
        return;
    }
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    WiFi.setAutoReconnect(true);
    /* Mesh / multi access point networks: look at every channel and join the strongest
     * access point, not the first one heard (the core default is a fast scan). */
    WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);
    WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);
#if CONFIG_LWIP_IPV6
    WiFi.enableIPv6(true);
#endif
    uint8_t pin[6];
    bool pinned = wifiPinnedBssid(pin);
    s_staDownSinceMs = millis();
    LOGI(TAG_WIFI, "connecting to \"%s\" as %s%s", ssid.c_str(), host.c_str(), pinned ? " (pinned access point)" : "");
    wifiConnect(pinned ? pin : nullptr, 0, nullptr);
}

bool wifiPinnedBssid(uint8_t out[6]) {
    char txt[SETTING_STR_MAX + 1];
    settingsGetStr(S_WIFI_BSSID, txt, sizeof(txt));
    return textToMac(txt, out);
}

/* Reconnect through the driver directly: stop the current link or attempt, apply the new
 * station configuration (retrying while the driver is still busy), connect. The core's
 * WiFi.begin() is only used for the first connection, which also sets up the interface. */
static bool driverConnect(const String &ssid, const String &pass, const uint8_t *bssid, int32_t channel) {
    wifi_config_t conf;
    memset(&conf, 0, sizeof(conf));
    memcpy(conf.sta.ssid, ssid.c_str(), ssid.length() < sizeof(conf.sta.ssid) ? ssid.length() : sizeof(conf.sta.ssid));
    memcpy(conf.sta.password, pass.c_str(),
           pass.length() < sizeof(conf.sta.password) ? pass.length() : sizeof(conf.sta.password));
    conf.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
    conf.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
    conf.sta.threshold.rssi = -127;
    conf.sta.threshold.authmode = pass.length() ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN; /* as the core sets it */
    conf.sta.pmf_cfg.capable = true;
    conf.sta.channel = (uint8_t)channel;
    if (bssid) {
        conf.sta.bssid_set = true;
        memcpy(conf.sta.bssid, bssid, 6);
    }
    esp_wifi_disconnect();
    uint32_t start = millis();
    while (s_staUp && millis() - start < WIFI_DISCONNECT_WAIT_MS) {
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    esp_err_t err = ESP_FAIL;
    for (int i = 0; i < WIFI_SET_CONFIG_TRIES; i++) {
        err = esp_wifi_set_config(WIFI_IF_STA, &conf);
        if (err != ESP_ERR_WIFI_STATE) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(WIFI_CANCEL_WAIT_MS)); /* driver still finishing the previous attempt */
        esp_wifi_disconnect();
    }
    memset(&conf, 0, sizeof(conf)); /* do not leave the password on the stack */
    if (err != ESP_OK) {
        LOGE(TAG_WIFI, "could not apply the Wi-Fi configuration (%s)", esp_err_to_name(err));
        return false;
    }
    err = esp_wifi_connect();
    if (err != ESP_OK) {
        LOGE(TAG_WIFI, "connect request failed (%s)", esp_err_to_name(err));
        return false;
    }
    return true;
}

bool wifiConnect(const uint8_t *bssid, int32_t channel, const char *why) {
    if (!s_configured) {
        return false;
    }
    String ssid = settingsGetString(S_WIFI_SSID);
    String pass = settingsGetString(S_WIFI_PASS);
    if (bssid) {
        memcpy(s_lockedBssid, bssid, 6);
    }
    s_locked = bssid != nullptr;
    s_lastAttemptMs = millis();
    if (!why) {
        /* first connection at start-up */
        wl_status_t st = WiFi.begin(ssid.c_str(), pass.length() ? pass.c_str() : nullptr, channel, bssid);
        if (st == WL_CONNECT_FAILED) {
            LOGE(TAG_WIFI, "connect request failed");
            return false;
        }
        return true;
    }
    char b[18] = "any";
    if (bssid) {
        macToText(bssid, b, sizeof(b));
    }
    LOGI(TAG_WIFI, "reconnecting to %s access point (%s)", b, why);
    return driverConnect(ssid, pass, bssid, channel);
}

uint32_t wifiLastAttemptAgoMs() { return millis() - s_lastAttemptMs; }

bool wifiLockedBssid(uint8_t out[6]) {
    if (!s_locked) {
        return false;
    }
    memcpy(out, s_lockedBssid, 6);
    return true;
}

uint32_t wifiDownForMs() { return s_staUp ? 0 : millis() - s_staDownSinceMs; }
uint32_t wifiUpForMs() { return s_staUp ? millis() - s_staUpSinceMs : 0; }
uint32_t wifiConnectCount() { return s_connectCount; }
uint8_t wifiLastDisconnectReason() { return s_lastReason; }

bool wifiCurrentAp(uint8_t bssid[6], int32_t &rssi, int32_t &channel) {
    wifi_ap_record_t ap;
    if (!s_staUp || esp_wifi_sta_get_ap_info(&ap) != ESP_OK) {
        return false;
    }
    memcpy(bssid, ap.bssid, 6);
    rssi = ap.rssi;
    channel = ap.primary;
    return true;
}

int wifiScanSsid(WifiApSeen *out, int maxOut, uint32_t msPerChannel) {
    if (!s_configured || !scanLock(0)) {
        return -1;
    }
    expireStaleWebScan();
    if (WiFi.scanComplete() != WIFI_SCAN_FAILED) {
        scanUnlock(); /* a web scan is running or its results are still waiting to be read */
        return -1;
    }
    String ssid = settingsGetString(S_WIFI_SSID);
    int16_t n = WiFi.scanNetworks(false, false, false, msPerChannel, 0, ssid.c_str());
    int count = 0;
    for (int16_t i = 0; i < n && count < maxOut; i++) {
        if (WiFi.SSID(i) != ssid) {
            continue;
        }
        uint8_t *b = WiFi.BSSID(i);
        if (!b) {
            continue;
        }
        memcpy(out[count].bssid, b, 6);
        out[count].rssi = WiFi.RSSI(i);
        out[count].channel = WiFi.channel(i);
        count++;
    }
    WiFi.scanDelete();
    scanUnlock();
    return n < 0 ? -1 : count;
}

const char *wifiPowerSaveText() {
    wifi_ps_type_t ps;
    if (esp_wifi_get_ps(&ps) != ESP_OK) {
        return "unknown";
    }
    return ps == WIFI_PS_NONE ? "off" : ps == WIFI_PS_MIN_MODEM ? "min modem" : "max modem";
}

bool wifiWaitForSta(uint32_t timeoutMs) {
    uint32_t start = millis();
    while (!s_staUp && millis() - start < timeoutMs) {
        delay(100);
    }
    return s_staUp;
}

void wifiLoop() {
    if (s_portal && s_dnsRunning) {
        s_dns.processNextRequest();
    }
    if (!s_configured) {
        return;
    }
    uint32_t now = millis();
    int32_t portalAfter = settingsGetInt(S_WIFI_PORTAL_AFTER);
    if (!s_staUp && !s_portal && portalAfter > 0 && now - s_staDownSinceMs >= (uint32_t)portalAfter * 1000UL) {
        LOGW(TAG_WIFI, "network down %lds, opening setup portal (still retrying)", (long)portalAfter);
        startPortal();
    }
    if (s_staUp && s_portal && !s_firstBootPortal && now - s_staUpSinceMs >= WIFI_PORTAL_CLOSE_GRACE_MS &&
        WiFi.softAPgetStationNum() == 0) {
        stopPortal();
    }
}

bool wifiConfigured() { return s_configured; }
bool wifiStaConnected() { return s_staUp; }
bool wifiPortalActive() { return s_portal; }
bool wifiFirstBootPortal() { return s_firstBootPortal; }
IPAddress wifiApIp() { return kApIp; }
String wifiApSsid() { return s_apSsid; }

bool wifiIsPortalAddress(const IPAddress &local) { return s_portal && local == kApIp; }
uint8_t wifiPortalClients() { return s_portal ? WiFi.softAPgetStationNum() : 0; }

String wifiStatusText() {
    String s;
    if (s_staUp) {
        s = "connected to \"" + WiFi.SSID() + "\", IP " + WiFi.localIP().toString() + ", RSSI " + String(WiFi.RSSI()) +
            " dBm, host " + settingsGetString(S_HOSTNAME);
        uint8_t b[6];
        int32_t rssi, ch;
        if (wifiCurrentAp(b, rssi, ch)) {
            char t[18];
            macToText(b, t, sizeof(t));
            s += "\r\n        access point " + String(t) + ", channel " + String(ch) + (s_locked ? ", locked" : "") +
                 ", power save " + wifiPowerSaveText();
        }
    } else if (s_configured) {
        s = "not connected (trying \"" + settingsGetString(S_WIFI_SSID) + "\")";
    } else {
        s = "no network saved";
    }
    if (s_portal) {
        s += "; setup portal \"" + s_apSsid + "\" at " + kApIp.toString();
    }
    return s;
}

String wifiStatusJson() {
    String j = "{\"configured\":" + String(s_configured ? "true" : "false");
    j += ",\"connected\":" + String(s_staUp ? "true" : "false");
    j += ",\"ssid\":" + jsonString(settingsGetString(S_WIFI_SSID).c_str());
    if (s_staUp) {
        j += ",\"ip\":" + jsonString(WiFi.localIP().toString().c_str());
        j += ",\"rssi\":" + String(WiFi.RSSI());
        j += ",\"bssid\":" + jsonString(WiFi.BSSIDstr().c_str());
        j += ",\"channel\":" + String(WiFi.channel());
        j += ",\"locked\":" + String(s_locked ? "true" : "false");
        j += ",\"power_save\":" + jsonString(wifiPowerSaveText());
        j += ",\"up_s\":" + String(wifiUpForMs() / 1000);
    }
    j += ",\"pinned\":" + jsonString(settingsGetString(S_WIFI_BSSID).c_str());
    j += ",\"connects\":" + String(s_connectCount);
    j += ",\"last_reason\":" + String(s_lastReason);
    j += ",\"hostname\":" + jsonString(settingsGetString(S_HOSTNAME).c_str());
    j += ",\"mdns\":" + mdnsAliasJson();
    j += ",\"mac\":" + jsonString(WiFi.macAddress().c_str());
    j += ",\"portal\":" + String(s_portal ? "true" : "false");
    j += ",\"portal_ssid\":" + jsonString(s_apSsid.c_str());
    j += '}';
    return j;
}

String wifiScanJson() {
    static const char kBusy[] = "{\"scanning\":true,\"networks\":[]}";
    if (!scanLock(0)) {
        return kBusy; /* roaming check or CLI scan running; the page polls again */
    }
    expireStaleWebScan();
    int16_t n = WiFi.scanComplete();
    if (n == WIFI_SCAN_RUNNING) {
        scanUnlock();
        return kBusy;
    }
    if (n < 0) {
        WiFi.scanNetworks(true, false, false, 300);
        s_webScanPending = true;
        s_webScanStartMs = millis();
        scanUnlock();
        return kBusy;
    }
    String j = "{\"scanning\":false,\"networks\":[";
    for (int16_t i = 0; i < n; i++) {
        if (i) {
            j += ',';
        }
        j += "{\"ssid\":" + jsonString(WiFi.SSID(i).c_str()) + ",\"rssi\":" + String(WiFi.RSSI(i)) +
             ",\"bssid\":" + jsonString(WiFi.BSSIDstr(i).c_str()) + ",\"channel\":" + String(WiFi.channel(i)) +
             ",\"open\":" + String(WiFi.encryptionType(i) == WIFI_AUTH_OPEN ? "true" : "false") + "}";
    }
    j += "]}";
    WiFi.scanDelete();
    s_webScanPending = false;
    scanUnlock();
    return j;
}

void wifiScanPrint(Print &out) {
    if (!scanLock(WIFI_SCAN_LOCK_WAIT_MS)) {
        out.println("scan busy, try again");
        return;
    }
    expireStaleWebScan();
    if (WiFi.scanComplete() == WIFI_SCAN_RUNNING) {
        scanUnlock();
        out.println("scan busy, try again");
        return;
    }
    int16_t n = WiFi.scanNetworks(false, false, false, 300);
    s_webScanPending = false;
    if (n <= 0) {
        out.println(n == 0 ? "no networks found" : "scan failed");
        WiFi.scanDelete();
        scanUnlock();
        return;
    }
    uint8_t cur[6] = {0};
    int32_t curRssi = 0, curCh = 0;
    bool haveCur = wifiCurrentAp(cur, curRssi, curCh);
    for (int16_t i = 0; i < n; i++) {
        uint8_t *b = WiFi.BSSID(i);
        char t[18] = "?";
        if (b) {
            macToText(b, t, sizeof(t));
        }
        bool isCur = haveCur && b && memcmp(b, cur, 6) == 0;
        out.printf("%4d dBm  ch %2d  %s  %-32s %s%s\r\n", (int)WiFi.RSSI(i), (int)WiFi.channel(i), t, WiFi.SSID(i).c_str(),
                   WiFi.encryptionType(i) == WIFI_AUTH_OPEN ? "open" : "secured", isCur ? "  <- connected" : "");
    }
    WiFi.scanDelete();
    scanUnlock();
}

/* ================================================================================================
 * netwatch
 * ================================================================================================ */
/*
 * netwatch - keeps the Wi-Fi link usable on mesh / multi access point networks.
 *
 * 1. Link check (wifi.watchdog): every NETWATCH_CHECK_MS the gateway (or wifi.check_ip) is
 *    pinged. After NETWATCH_FAILS_TO_RECONNECT failed checks in a row the station reconnects
 *    to the strongest access point; if checks still fail after NETWATCH_RECONNECTS_TO_REBOOT
 *    reconnects, the controller reboots. This catches a link that the driver still reports
 *    as connected while nothing gets through (seen on ASUS AiMesh).
 * 2. Post-connect roaming (wifi.roam), same rules as ESPHome 2026.1: every
 *    NETWATCH_ROAM_INTERVAL_MS, at most NETWATCH_ROAM_MAX_CHECKS times per connection, move
 *    to an access point of the same network that is at least NETWATCH_ROAM_MIN_GAIN_DB
 *    stronger. Skipped when the signal is already better than NETWATCH_ROAM_SKIP_RSSI.
 *    The counter resets after a disconnect that was not a roam.
 * 3. Pinned access point (wifi.bssid): when it cannot be joined for WIFI_PIN_FALLBACK_MS the
 *    station joins any access point, and goes back once the pinned one is seen again.
 * 4. A connection tied to one access point by a roam is released after WIFI_UNLOCK_AFTER_MS
 *    without a link, so the station can join any access point again.
 * 5. No Wi-Fi at all for NETWATCH_NO_WIFI_REBOOT_MS: reboot, unless someone is using the
 *    setup portal.
 * Reconnects and scans all run in this one task, so they never overlap. Nothing runs while an
 * OTA upload is in progress or a reboot is pending; roaming also waits while a door moves.
 */

static const char *TAG_NETWATCH = "net";

#define NW_BIT_CHECK 0x01u
#define NW_BIT_ROAM  0x02u

static TaskHandle_t s_netwatchTask;
static SemaphoreHandle_t s_manualDone;

/* state, owned by the task; counters read by status functions */
static uint32_t s_seenConnects;
static uint32_t s_nextCheckMs;
static uint32_t s_nextRoamMs;
static uint32_t s_nextPinCheckMs;
static uint8_t s_fails;
static uint8_t s_reconnects;
static uint8_t s_roamChecks;
static bool s_lastWasRoam;
static bool s_pinFallback;
static bool s_noTargetLogged;
static std::atomic<uint32_t> s_checksOk{0};
static std::atomic<uint32_t> s_checksFailed{0};
static std::atomic<uint32_t> s_reconnectTotal{0};
static std::atomic<uint32_t> s_roams{0};
static std::atomic<uint32_t> s_lastTarget{0};
static String s_manualResult;

/* ---------------------------------------------------------------- ping */

/* ICMP echo (RFC 792) from this task over a raw socket: no extra task, and the socket only
 * exists during a check. Returns replies received, or -1 when the check could not run. */
static uint16_t s_pingSeq;

static int pingOnce(uint32_t targetNetOrder) {
    int fd = lwip_socket(AF_INET, SOCK_RAW, IPPROTO_ICMP);
    if (fd < 0) {
        LOGE(TAG_NETWATCH, "network check: no free socket");
        return -1;
    }
    struct sockaddr_in to = {};
    to.sin_family = AF_INET;
    to.sin_addr.s_addr = targetNetOrder;
    uint8_t pkt[sizeof(struct icmp_echo_hdr) + NETWATCH_PING_DATA_SIZE];
    uint8_t rx[NETWATCH_PING_RX_BUF];
    int replies = 0;
    for (int i = 0; i < NETWATCH_PING_COUNT; i++) {
        uint32_t sentAt = millis();
        uint16_t seq = ++s_pingSeq;
        struct icmp_echo_hdr *h = (struct icmp_echo_hdr *)pkt;
        memset(pkt, 0, sizeof(pkt));
        h->type = ICMP_ECHO;
        h->code = 0;
        h->id = lwip_htons(NETWATCH_PING_ID);
        h->seqno = lwip_htons(seq);
        for (size_t k = sizeof(*h); k < sizeof(pkt); k++) {
            pkt[k] = (uint8_t)k;
        }
        h->chksum = inet_chksum(pkt, sizeof(pkt));
        if (lwip_sendto(fd, pkt, sizeof(pkt), 0, (struct sockaddr *)&to, sizeof(to)) != (int)sizeof(pkt)) {
            lwip_close(fd);
            return -1;
        }
        for (;;) {
            uint32_t waited = millis() - sentAt;
            if (waited >= NETWATCH_PING_TIMEOUT_MS) {
                break;
            }
            uint32_t left = NETWATCH_PING_TIMEOUT_MS - waited;
            struct timeval tv = {(long)(left / 1000), (long)((left % 1000) * 1000)};
            lwip_setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
            struct sockaddr_in from = {};
            socklen_t flen = sizeof(from);
            int n = lwip_recvfrom(fd, rx, sizeof(rx), 0, (struct sockaddr *)&from, &flen);
            if (n <= 0) {
                break; /* timed out */
            }
            /* A raw IPv4 socket delivers the IP header too. */
            int ihl = (rx[0] & 0x0F) * 4;
            if (n < ihl + (int)sizeof(struct icmp_echo_hdr) || from.sin_addr.s_addr != targetNetOrder) {
                continue;
            }
            const struct icmp_echo_hdr *r = (const struct icmp_echo_hdr *)(rx + ihl);
            if (r->type == ICMP_ER && r->id == lwip_htons(NETWATCH_PING_ID) && r->seqno == lwip_htons(seq)) {
                replies++;
                break;
            }
        }
        uint32_t spent = millis() - sentAt;
        if (i + 1 < NETWATCH_PING_COUNT && spent < NETWATCH_PING_INTERVAL_MS) {
            vTaskDelay(pdMS_TO_TICKS(NETWATCH_PING_INTERVAL_MS - spent));
        }
    }
    lwip_close(fd);
    return replies;
}

/* ---------------------------------------------------------------- helpers */

static uint32_t checkTarget() {
    char txt[SETTING_STR_MAX + 1];
    settingsGetStr(S_WIFI_CHECK_IP, txt, sizeof(txt));
    IPAddress ip;
    if (txt[0] && ip.fromString(txt)) {
        return (uint32_t)ip;
    }
    return (uint32_t)WiFi.gatewayIP();
}

static String apText() {
    uint8_t b[6];
    int32_t rssi = 0, ch = 0;
    if (!wifiCurrentAp(b, rssi, ch)) {
        return "no access point";
    }
    char t[18];
    macToText(b, t, sizeof(t));
    return String("AP ") + t + " ch " + String(ch) + " " + String(rssi) + " dBm";
}

static bool doorsBusy() {
    for (uint8_t d = 0; d < doorsCount(); d++) {
        DoorSnapshot s;
        if (doorsSnapshot(d, s) && s.started &&
            (s.warning || s.status.door == GDO_DOOR_STATE_OPENING || s.status.door == GDO_DOOR_STATE_CLOSING)) {
            return true;
        }
    }
    return false;
}

static void reconnectAfterFailures() {
    uint8_t pin[6];
    if (wifiPinnedBssid(pin) && !s_pinFallback) {
        wifiConnect(pin, 0, "network check failed");
    } else {
        wifiConnect(nullptr, 0, "network check failed");
    }
}

/* ---------------------------------------------------------------- link check */

/* Returns a one-line result. counts=false for manual checks that must not trigger recovery. */
static String linkCheck(bool counts) {
    uint32_t target = checkTarget();
    if (target == 0) {
        if (!s_noTargetLogged) {
            s_noTargetLogged = true;
            LOGW(TAG_NETWATCH, "network check: no gateway address, check skipped");
        }
        return "no gateway address to check";
    }
    s_noTargetLogged = false;
    s_lastTarget = target;
    String tgt = IPAddress(target).toString();
    int replies = pingOnce(target);
    if (replies < 0) {
        return "check could not run";
    }
    if (replies > 0) {
        s_checksOk++;
        if (counts && s_fails > 0) {
            LOGI(TAG_NETWATCH, "network check: %s answers again (%d/%d)", tgt.c_str(), replies, NETWATCH_PING_COUNT);
        }
        if (counts) {
            s_fails = 0;
            s_reconnects = 0;
        }
        return tgt + " answered " + String(replies) + "/" + String(NETWATCH_PING_COUNT) + ", " + apText();
    }
    s_checksFailed++;
    String res = tgt + " did not answer, " + apText();
    if (!counts) {
        return res;
    }
    s_fails++;
    LOGW(TAG_NETWATCH, "network check failed (%u in a row): %s", (unsigned)s_fails, res.c_str());
    if (s_fails < NETWATCH_FAILS_TO_RECONNECT) {
        return res;
    }
    s_fails = 0;
    if (s_reconnects >= NETWATCH_RECONNECTS_TO_REBOOT) {
        if (recoverySafeMode()) {
            /* Safe mode never restarts on its own: every restart can move door 1. */
            LOGE(TAG_NETWATCH, "network still unreachable after %u reconnects (safe mode: no reboot, reconnecting)",
                 (unsigned)s_reconnects);
            s_reconnects = 0;
            reconnectAfterFailures();
            return res;
        }
        LOGE(TAG_NETWATCH, "network still unreachable after %u reconnects, rebooting", (unsigned)s_reconnects);
        healthScheduleReboot(NETWATCH_REBOOT_DELAY_MS, "network unreachable", true);
        return res;
    }
    s_reconnects++;
    s_reconnectTotal++;
    reconnectAfterFailures();
    return res;
}

/* ---------------------------------------------------------------- roaming */

static void roamCheck(uint32_t now, bool forced) {
    uint8_t cur[6];
    int32_t curRssi = 0, curCh = 0;
    if (!wifiCurrentAp(cur, curRssi, curCh)) {
        return;
    }
    if (!forced && curRssi > NETWATCH_ROAM_SKIP_RSSI) {
        s_roamChecks++;
        s_nextRoamMs = now + NETWATCH_ROAM_INTERVAL_MS;
        return;
    }
    WifiApSeen seen[NETWATCH_SCAN_MAX_APS];
    int n = wifiScanSsid(seen, NETWATCH_SCAN_MAX_APS, NETWATCH_SCAN_MS_PER_CHAN);
    if (n < 0) {
        s_nextRoamMs = now + NETWATCH_RETRY_MS; /* scanner busy: try again soon, not counted */
        if (forced) {
            LOGI(TAG_NETWATCH, "roaming check: scanner busy, retrying shortly");
        }
        return;
    }
    s_roamChecks++;
    s_nextRoamMs = now + NETWATCH_ROAM_INTERVAL_MS;
    int best = -1;
    for (int i = 0; i < n; i++) {
        if (memcmp(seen[i].bssid, cur, 6) == 0) {
            continue;
        }
        if (best < 0 || seen[i].rssi > seen[best].rssi) {
            best = i;
        }
    }
    char curTxt[18];
    macToText(cur, curTxt, sizeof(curTxt));
    if (best < 0 || seen[best].rssi < curRssi + NETWATCH_ROAM_MIN_GAIN_DB) {
        if (forced) {
            LOGI(TAG_NETWATCH, "roaming check: staying on %s (%d dBm), no access point %d dB stronger", curTxt, (int)curRssi,
                 NETWATCH_ROAM_MIN_GAIN_DB);
        }
        return;
    }
    String why = String("roaming from ") + curTxt + " " + String(curRssi) + " dBm to " + String(seen[best].rssi) + " dBm";
    s_lastWasRoam = true;
    s_roams++;
    wifiConnect(seen[best].bssid, seen[best].channel, why.c_str());
}

/* While on any access point because the pinned one was missing: go back when it is seen. */
static void pinReturnCheck(uint32_t now, const uint8_t pin[6]) {
    s_nextPinCheckMs = now + NETWATCH_ROAM_INTERVAL_MS;
    WifiApSeen seen[NETWATCH_SCAN_MAX_APS];
    int n = wifiScanSsid(seen, NETWATCH_SCAN_MAX_APS, NETWATCH_SCAN_MS_PER_CHAN);
    if (n < 0) {
        s_nextPinCheckMs = now + NETWATCH_RETRY_MS;
        return;
    }
    for (int i = 0; i < n; i++) {
        if (memcmp(seen[i].bssid, pin, 6) == 0 && seen[i].rssi >= NETWATCH_PIN_MIN_RSSI) {
            s_pinFallback = false;
            s_lastWasRoam = true;
            wifiConnect(pin, seen[i].channel, "pinned access point is back");
            return;
        }
    }
}

/* ---------------------------------------------------------------- task */

static void handleDisconnected(uint32_t now) {
    (void)now;
    uint32_t down = wifiDownForMs();
    uint8_t locked[6], pin[6];
    bool isLocked = wifiLockedBssid(locked);
    bool pinned = wifiPinnedBssid(pin);
    if (isLocked) {
        bool lockedToPin = pinned && memcmp(locked, pin, 6) == 0;
        uint32_t limit = lockedToPin ? WIFI_PIN_FALLBACK_MS : WIFI_UNLOCK_AFTER_MS;
        if (down >= limit) {
            char t[18];
            macToText(locked, t, sizeof(t));
            if (lockedToPin) {
                s_pinFallback = true;
                s_nextPinCheckMs = millis() + NETWATCH_ROAM_INTERVAL_MS;
                LOGW(TAG_NETWATCH, "pinned access point %s not reachable, joining any access point", t);
            }
            String why = String("cannot rejoin ") + t;
            wifiConnect(nullptr, 0, why.c_str());
        }
    }
    /* The core does not retry after some disconnect reasons (for example our own reconnect).
     * Keep trying, but leave the radio alone while someone uses the setup portal. */
    if (!wifiStaConnected() && down >= WIFI_RECONNECT_KICK_MS && wifiLastAttemptAgoMs() >= WIFI_RECONNECT_KICK_MS &&
        wifiPortalClients() == 0) {
        if (pinned && !s_pinFallback) {
            wifiConnect(pin, 0, "still not connected");
        } else {
            wifiConnect(nullptr, 0, "still not connected");
        }
    }
    if (down >= NETWATCH_NO_WIFI_REBOOT_MS && wifiPortalClients() == 0 && !recoverySafeMode()) {
        LOGE(TAG_NETWATCH, "no Wi-Fi for %lu min, rebooting", (unsigned long)(down / 60000UL));
        healthScheduleReboot(NETWATCH_REBOOT_DELAY_MS, "no Wi-Fi", true);
    }
}

static void netwatchTask(void *arg) {
    (void)arg;
    for (;;) {
        uint32_t bits = 0;
        xTaskNotifyWait(0, UINT32_MAX, &bits, pdMS_TO_TICKS(NETWATCH_TICK_MS));
        if (!wifiConfigured() || healthRebootPending() || webOtaInProgress()) {
            if (bits & NW_BIT_CHECK) {
                s_manualResult = "not now (no Wi-Fi saved, OTA running or reboot pending)";
                xSemaphoreGive(s_manualDone);
            }
            continue;
        }
        uint32_t now = millis();
        uint32_t connects = wifiConnectCount();
        if (connects != s_seenConnects) {
            s_seenConnects = connects;
            s_nextCheckMs = now + NETWATCH_SETTLE_MS;
            s_nextRoamMs = now + NETWATCH_ROAM_INTERVAL_MS;
            if (!s_lastWasRoam) {
                s_roamChecks = 0;
            }
            s_lastWasRoam = false;
        }
        if (!wifiStaConnected()) {
            if (bits & NW_BIT_CHECK) {
                s_manualResult = "Wi-Fi not connected";
                xSemaphoreGive(s_manualDone);
            }
            handleDisconnected(now);
            continue;
        }
        if (bits & NW_BIT_CHECK) {
            s_manualResult = linkCheck(false);
            xSemaphoreGive(s_manualDone);
        }
        if (settingsGetBool(S_WIFI_WATCHDOG) && (int32_t)(now - s_nextCheckMs) >= 0) {
            s_nextCheckMs = now + NETWATCH_CHECK_MS;
            linkCheck(true);
            if (!wifiStaConnected() || healthRebootPending()) {
                continue;
            }
        }
        uint8_t pin[6];
        bool pinned = wifiPinnedBssid(pin);
        if (pinned) {
            if (s_pinFallback && (int32_t)(now - s_nextPinCheckMs) >= 0 && !doorsBusy()) {
                pinReturnCheck(now, pin);
            }
            continue; /* pinned: no roaming */
        }
        s_pinFallback = false;
        bool forced = (bits & NW_BIT_ROAM) != 0;
        bool due = settingsGetBool(S_WIFI_ROAM) && s_roamChecks < NETWATCH_ROAM_MAX_CHECKS &&
                   (int32_t)(now - s_nextRoamMs) >= 0;
        if (forced || due) {
            if (doorsBusy()) {
                s_nextRoamMs = now + NETWATCH_RETRY_MS;
                if (forced) {
                    LOGI(TAG_NETWATCH, "roaming check postponed, a door is moving");
                }
                continue;
            }
            roamCheck(now, forced);
        }
    }
}

bool netwatchBegin() {
    if (s_netwatchTask) {
        return true;
    }
    s_manualDone = xSemaphoreCreateBinary();
    if (!s_manualDone) {
        LOGE(TAG_NETWATCH, "out of memory");
        return false;
    }
    s_seenConnects = wifiConnectCount();
    uint32_t now = millis();
    s_nextCheckMs = now + NETWATCH_SETTLE_MS;
    s_nextRoamMs = now + NETWATCH_ROAM_INTERVAL_MS;
    if (xTaskCreatePinnedToCore(netwatchTask, "netwatch", NETWATCH_TASK_STACK, nullptr, NETWATCH_TASK_PRIORITY, &s_netwatchTask,
                                tskNO_AFFINITY) != pdPASS) {
        s_netwatchTask = nullptr;
        LOGE(TAG_NETWATCH, "could not start the network watch task");
        return false;
    }
    return true;
}

bool netwatchCheckNow(String &result) {
    if (!s_netwatchTask) {
        result = "network watch not running";
        return false;
    }
    xSemaphoreTake(s_manualDone, 0);
    xTaskNotify(s_netwatchTask, NW_BIT_CHECK, eSetBits);
    uint32_t waitMs = NETWATCH_PING_COUNT * (NETWATCH_PING_INTERVAL_MS + NETWATCH_PING_TIMEOUT_MS) + 5000UL;
    if (xSemaphoreTake(s_manualDone, pdMS_TO_TICKS(waitMs)) != pdTRUE) {
        result = "check is taking too long, see show logs";
        return false;
    }
    result = s_manualResult;
    return true;
}

bool netwatchRoamNow() {
    if (!s_netwatchTask) {
        return false;
    }
    xTaskNotify(s_netwatchTask, NW_BIT_ROAM, eSetBits);
    return true;
}

String netwatchStatusText() {
    uint32_t t = s_lastTarget.load();
    String s = "network check " + String(settingsGetBool(S_WIFI_WATCHDOG) ? "on" : "off");
    if (t) {
        s += " (" + IPAddress(t).toString() + ")";
    }
    s += ", ok " + String(s_checksOk.load()) + ", failed " + String(s_checksFailed.load()) + ", reconnects " +
         String(s_reconnectTotal.load()) + "; roaming " + String(settingsGetBool(S_WIFI_ROAM) ? "on" : "off") +
         ", roams " + String(s_roams.load());
    uint8_t pin[6];
    if (wifiPinnedBssid(pin)) {
        char p[18];
        macToText(pin, p, sizeof(p));
        s += "; pinned to " + String(p) + (s_pinFallback ? " (not reachable, using any)" : "");
    }
    return s;
}

String netwatchJson() {
    uint32_t t = s_lastTarget.load();
    String j = "{\"check\":" + String(settingsGetBool(S_WIFI_WATCHDOG) ? "true" : "false");
    j += ",\"target\":" + jsonString(t ? IPAddress(t).toString().c_str() : "");
    j += ",\"ok\":" + String(s_checksOk.load()) + ",\"failed\":" + String(s_checksFailed.load());
    j += ",\"reconnects\":" + String(s_reconnectTotal.load());
    j += ",\"roam\":" + String(settingsGetBool(S_WIFI_ROAM) ? "true" : "false");
    j += ",\"roams\":" + String(s_roams.load());
    j += ",\"pin_fallback\":" + String(s_pinFallback ? "true" : "false");
    j += '}';
    return j;
}

/* ================================================================================================
 * mdns_alias
 * ================================================================================================ */
/*
 * mdns_alias - publishes <hostname>.local next to Matter's own mDNS host name.
 *
 * The Arduino Matter build uses the ESP-IDF mdns component (CONFIG_USE_MINIMAL_MDNS off), and
 * Matter calls mdns_hostname_set() with a MAC-based name after every IP change, as the Matter
 * spec requires. Espressif's guidance (esp-matter issue 1214) is to leave that name alone and
 * add a second name with mdns_delegate_hostname_add(). That is what this module does:
 *   - waits until mDNS is running (Matter starts it),
 *   - adds <hostname> as a delegated host with the station's IPv4 and IPv6 addresses,
 *   - adds the web page as an _http._tcp service on that host,
 *   - every MDNS_ALIAS_CHECK_MS: follows address changes (set_address), hostname setting
 *     changes (remove old, add new) and re-adds everything if mDNS was restarted.
 * Nothing here calls mdns_init(), mdns_free() or mdns_hostname_set(); Matter keeps ownership.
 */

static const char *TAG_MDNS = "mdns";

static char s_mdnsHost[SETTING_STR_MAX + 1];          /* alias currently registered, "" if none */
static esp_ip_addr_t s_addr[MDNS_ALIAS_MAX_ADDRS];
static uint8_t s_addrCount;
static bool s_mdnsActive;
static uint32_t s_lastCheckMs;
static uint32_t s_failChecks;
static String s_mdnsState = "waiting for Wi-Fi";
static SemaphoreHandle_t s_mdnsMutex;                 /* guards the status fields read by web/CLI tasks */

static void setState(const String &st, bool active) {
    if (s_mdnsMutex) {
        xSemaphoreTake(s_mdnsMutex, portMAX_DELAY);
    }
    s_mdnsState = st;
    s_mdnsActive = active;
    if (s_mdnsMutex) {
        xSemaphoreGive(s_mdnsMutex);
    }
}

/* Collects the station's current addresses. Returns the count (0 if the station has none). */
static uint8_t readAddresses(esp_ip_addr_t *out) {
    esp_netif_t *netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    if (!netif) {
        return 0;
    }
    uint8_t n = 0;
    esp_netif_ip_info_t info;
    if (esp_netif_get_ip_info(netif, &info) == ESP_OK && info.ip.addr != 0) {
        memset(&out[n], 0, sizeof(out[n]));
        out[n].type = ESP_IPADDR_TYPE_V4;
        out[n].u_addr.ip4 = info.ip;
        n++;
    }
    esp_ip6_addr_t ip6[CONFIG_LWIP_IPV6_NUM_ADDRESSES];
    int c = esp_netif_get_all_ip6(netif, ip6);
    for (int i = 0; i < c && n < MDNS_ALIAS_MAX_ADDRS; i++) {
        memset(&out[n], 0, sizeof(out[n]));
        out[n].type = ESP_IPADDR_TYPE_V6;
        out[n].u_addr.ip6 = ip6[i];
        n++;
    }
    return n;
}

static bool sameAddresses(const esp_ip_addr_t *a, uint8_t na, const esp_ip_addr_t *b, uint8_t nb) {
    if (na != nb) {
        return false;
    }
    for (uint8_t i = 0; i < na; i++) {
        if (a[i].type != b[i].type) {
            return false;
        }
        if (a[i].type == ESP_IPADDR_TYPE_V4) {
            if (a[i].u_addr.ip4.addr != b[i].u_addr.ip4.addr) {
                return false;
            }
        } else if (memcmp(a[i].u_addr.ip6.addr, b[i].u_addr.ip6.addr, sizeof(a[i].u_addr.ip6.addr)) != 0 ||
                   a[i].u_addr.ip6.zone != b[i].u_addr.ip6.zone) {
            return false;
        }
    }
    return true;
}

/* mdns_ip_addr_t list over the address array (nodes live on the caller's stack). */
static mdns_ip_addr_t *buildList(mdns_ip_addr_t *nodes, const esp_ip_addr_t *addr, uint8_t n) {
    for (uint8_t i = 0; i < n; i++) {
        nodes[i].addr = addr[i];
        nodes[i].next = (i + 1 < n) ? &nodes[i + 1] : nullptr;
    }
    return n ? &nodes[0] : nullptr;
}

static void logFailure(const char *what, const char *host, esp_err_t err) {
    if (s_failChecks % MDNS_ALIAS_LOG_EVERY == 0) {
        LOGW(TAG_MDNS, "%s %s.local failed: %s", what, host, esp_err_to_name(err));
    }
}

static bool addService(const char *host) {
    String instance = settingsGetString(S_DEVICE_NAME);
    mdns_txt_item_t txt[2] = {{"path", "/"}, {"fw", FW_VERSION_STRING}};
    esp_err_t err = mdns_service_add_for_host(instance.c_str(), "_http", "_tcp", host, WEB_PORT, txt, 2);
    if (err != ESP_OK) {
        logFailure("http service for", host, err);
        return false;
    }
    return true;
}

static void removeAlias() {
    if (s_mdnsHost[0]) {
        /* Removing the delegated host also removes its services. */
        mdns_delegate_hostname_remove(s_mdnsHost);
        LOGI(TAG_MDNS, "%s.local removed", s_mdnsHost);
        s_mdnsHost[0] = '\0';
        s_addrCount = 0;
    }
}

static void check() {
    if (!wifiStaConnected()) {
        setState("waiting for Wi-Fi", false);
        return;
    }
    char matterHost[MDNS_NAME_BUF_LEN] = {};
    if (mdns_hostname_get(matterHost) != ESP_OK) {
        /* mDNS not running (Matter not started yet): any earlier registration is gone with it. */
        s_mdnsHost[0] = '\0';
        s_addrCount = 0;
        setState("waiting for mDNS (starts with Matter)", false);
        return;
    }
    String wanted = settingsGetString(S_HOSTNAME);
    wanted.toLowerCase();
    if (wanted.length() == 0) {
        removeAlias();
        setState("hostname setting is empty", false);
        return;
    }
    if (wanted.equalsIgnoreCase(matterHost)) {
        removeAlias();
        setState("hostname equals the Matter host name, nothing to add", true);
        return;
    }
    esp_ip_addr_t addr[MDNS_ALIAS_MAX_ADDRS];
    uint8_t n = readAddresses(addr);
    if (n == 0) {
        setState("waiting for an IP address", false);
        return;
    }
    mdns_ip_addr_t nodes[MDNS_ALIAS_MAX_ADDRS];
    mdns_ip_addr_t *list = buildList(nodes, addr, n);

    if (s_mdnsHost[0] && strcmp(s_mdnsHost, wanted.c_str()) != 0) {
        removeAlias(); /* hostname setting changed */
    }
    bool present = s_mdnsHost[0] && mdns_hostname_exists(s_mdnsHost);
    if (!present) {
        s_mdnsHost[0] = '\0';
        esp_err_t err = mdns_delegate_hostname_add(wanted.c_str(), list);
        if (err != ESP_OK) {
            s_failChecks++;
            logFailure("adding", wanted.c_str(), err);
            setState(String("add failed: ") + esp_err_to_name(err), false);
            return;
        }
        strlcpy(s_mdnsHost, wanted.c_str(), sizeof(s_mdnsHost));
        memcpy(s_addr, addr, sizeof(addr[0]) * n);
        s_addrCount = n;
        /* The add is executed by the mDNS task; wait (bounded) until the host exists before
         * adding its service, so the first service add does not fail on a race. */
        uint32_t t0 = millis();
        while (!mdns_hostname_exists(s_mdnsHost) && millis() - t0 < MDNS_ALIAS_ADD_WAIT_MS) {
            delay(20);
        }
        LOGI(TAG_MDNS, "%s.local added (%u addresses) next to %s.local", s_mdnsHost, (unsigned)n, matterHost);
    } else if (!sameAddresses(addr, n, s_addr, s_addrCount)) {
        esp_err_t err = mdns_delegate_hostname_set_address(s_mdnsHost, list);
        if (err != ESP_OK) {
            s_failChecks++;
            logFailure("updating addresses of", s_mdnsHost, err);
            setState(String("address update failed: ") + esp_err_to_name(err), false);
            return;
        }
        memcpy(s_addr, addr, sizeof(addr[0]) * n);
        s_addrCount = n;
        LOGI(TAG_MDNS, "%s.local addresses updated (%u)", s_mdnsHost, (unsigned)n);
    }
    if (!mdns_service_exists("_http", "_tcp", s_mdnsHost) && !addService(s_mdnsHost)) {
        s_failChecks++;
        setState("name active, web service not advertised", true);
        return;
    }
    s_failChecks = 0;
    setState("active", true);
}

void mdnsAliasLoop() {
    if (!s_mdnsMutex) {
        s_mdnsMutex = xSemaphoreCreateMutex();
    }
    uint32_t now = millis();
    if (s_lastCheckMs != 0 && now - s_lastCheckMs < MDNS_ALIAS_CHECK_MS) {
        return;
    }
    s_lastCheckMs = now ? now : 1;
    check();
}

bool mdnsAliasActive() {
    if (!s_mdnsMutex) {
        return false;
    }
    xSemaphoreTake(s_mdnsMutex, portMAX_DELAY);
    bool a = s_mdnsActive;
    xSemaphoreGive(s_mdnsMutex);
    return a;
}

String mdnsAliasName() {
    String h = settingsGetString(S_HOSTNAME);
    h.toLowerCase();
    return h + ".local";
}

String mdnsMatterHostName() {
    char h[MDNS_NAME_BUF_LEN] = {};
    if (mdns_hostname_get(h) != ESP_OK || !h[0]) {
        return String("");
    }
    return String(h) + ".local";
}

static String stateCopy() {
    if (!s_mdnsMutex) {
        return String("not started");
    }
    xSemaphoreTake(s_mdnsMutex, portMAX_DELAY);
    String s = s_mdnsState;
    xSemaphoreGive(s_mdnsMutex);
    return s;
}

String mdnsAliasStatusText() {
    String m = mdnsMatterHostName();
    return mdnsAliasName() + " (" + stateCopy() + "), Matter host " + (m.length() ? m : String("not running"));
}

String mdnsAliasJson() {
    String j = "{\"name\":" + jsonString(mdnsAliasName().c_str());
    j += ",\"active\":" + String(mdnsAliasActive() ? "true" : "false");
    j += ",\"matter_host\":" + jsonString(mdnsMatterHostName().c_str());
    j += ",\"state\":" + jsonString(stateCopy().c_str());
    j += '}';
    return j;
}

/* ================================================================================================
 * timesync
 * ================================================================================================ */
/*
 * timesync - SNTP with a settable primary / backup server and interval.
 *
 * Only the two configured servers are ever used: DHCP-supplied NTP servers are disabled and the
 * SNTP client is given exactly one server per attempt, so no built-in default or fallback server is
 * contacted and lwIP never switches servers on its own (its internal "current server" does not
 * return to the first one after a failure). ntpsel decides which server to ask and when; every
 * attempt is started and stopped here, from loop(), so lwIP neither retries nor polls by itself.
 */

static const char *TAG_TIMESYNC = "ntp";

/* lwIP keeps the server name pointer, so the buffers stay valid while the client runs; they are only
 * rewritten from loop() with the client stopped. Readers in other tasks copy them under s_mux. */
static char s_primary[SETTING_STR_MAX + 1];
static char s_backup[SETTING_STR_MAX + 1];
static char s_tz[SETTING_STR_MAX + 1];
static uint32_t s_intervalMin;

static portMUX_TYPE s_timesyncMux = portMUX_INITIALIZER_UNLOCKED;
static NtpSel s_sel;                       /* loop() only */
static volatile bool s_reply;              /* set by the SNTP callback (lwIP task) */
static volatile uint32_t s_lastSyncEpoch;
static volatile bool s_applyPending;       /* settings changed (any task) */
static volatile bool s_syncPending;        /* "ntp sync" (any task) */
static bool s_timesyncStarted;

/* Snapshot for status readers, guarded by s_mux. */
struct NtpView {
    bool synced;
    bool failing;
    int8_t active;
    int8_t trying;
    bool nextKnown;
    uint32_t nextInS;                      /* seconds from viewMs to the next round */
    uint32_t viewMs;
};
static NtpView s_view;

static void onTimeSync(struct timeval *tv) {
    s_lastSyncEpoch = (uint32_t)tv->tv_sec;
    s_reply = true;
}

static void applyTz() {
    settingsGetStr(S_TZ, s_tz, sizeof(s_tz));
    setenv("TZ", s_tz, 1);
    tzset();
}

static const char *serverName(int8_t idx) {
    return idx == NTP_IDX_BACKUP ? s_backup : s_primary;
}

static const char *roleName(int8_t idx) {
    return idx == NTP_IDX_PRIMARY ? "primary" : idx == NTP_IDX_BACKUP ? "backup" : "none";
}

static void clientStop() {
    if (esp_sntp_enabled()) {
        esp_sntp_stop();
    }
}

/* Starts one attempt against one server. The client is stopped by the caller when the attempt ends. */
static void clientStart(int8_t idx) {
    clientStop();
    esp_sntp_setoperatingmode(ESP_SNTP_OPMODE_POLL);
    esp_sntp_servermode_dhcp(false);
    esp_sntp_setservername(0, serverName(idx));
    for (u8_t i = 1; i < CONFIG_LWIP_SNTP_MAX_SERVERS; i++) {
        esp_sntp_setservername(i, nullptr);
    }
    sntp_set_sync_interval(s_intervalMin * 60000UL);
    sntp_set_time_sync_notification_cb(onTimeSync);
    s_reply = false;
    esp_sntp_init();
}

/* Re-reads the server settings. Called from loop() only, with the client stopped. */
static void loadSettings() {
    char p[SETTING_STR_MAX + 1];
    char b[SETTING_STR_MAX + 1];
    settingsGetStr(S_NTP_PRIMARY, p, sizeof(p));
    settingsGetStr(S_NTP_BACKUP, b, sizeof(b));
    uint32_t interval = (uint32_t)settingsGetInt(S_NTP_INTERVAL);
    portENTER_CRITICAL(&s_timesyncMux);
    memcpy(s_primary, p, sizeof(s_primary));
    memcpy(s_backup, b, sizeof(s_backup));
    s_intervalMin = interval;
    portEXIT_CRITICAL(&s_timesyncMux);
    s_sel.configure(s_backup[0] != '\0', interval * 60000UL, NTP_REPLY_WAIT_MS, NTP_RETRY_ALL_FAILED_MS,
                    NTP_PRIMARY_RECHECK_MS);
    s_sel.requestNow();
    LOGI(TAG_TIMESYNC, "using %s%s%s, every %lu min", s_primary, s_backup[0] ? " then " : "", s_backup,
         (unsigned long)interval);
}

static void logEvent(NtpSelEvent ev, int8_t idx) {
    switch (ev) {
    case NTP_EV_TO_BACKUP:
        LOGW(TAG_TIMESYNC, "primary %s did not answer, using backup %s", s_primary, s_backup);
        break;
    case NTP_EV_BACK_PRIMARY:
        LOGI(TAG_TIMESYNC, "primary %s answering again, using it", s_primary);
        break;
    case NTP_EV_ALL_FAILED:
        LOGW(TAG_TIMESYNC, "no NTP server answered (%s%s%s), retrying every %lu s", s_primary, s_backup[0] ? ", " : "",
             s_backup, (unsigned long)(NTP_RETRY_ALL_FAILED_MS / 1000UL));
        break;
    case NTP_EV_RECOVERED:
        LOGI(TAG_TIMESYNC, "time synced again from %s (%s)", serverName(idx), roleName(idx));
        break;
    case NTP_EV_NONE:
    default:
        break;
    }
}

void timeSyncBegin() {
    applyTz();
    s_timesyncStarted = true;
    loadSettings();
}

void timeSyncLoop() {
    if (!s_timesyncStarted) {
        return;
    }
    if (s_applyPending) {
        s_applyPending = false;
        s_syncPending = false;
        clientStop();
        loadSettings();
    } else if (s_syncPending) {
        s_syncPending = false;
        s_sel.requestNow();
    }
    uint32_t now = millis();
    bool reply = s_reply;
    int8_t asked = s_sel.trying();
    NtpSelOut out = s_sel.tick(now, wifiStaConnected(), reply);
    if (out.stop) {
        clientStop();
        s_reply = false;
    }
    if (out.event != NTP_EV_NONE) {
        logEvent(out.event, asked);
    }
    if (out.start != NTP_IDX_NONE) {
        clientStart(out.start);
    }
    NtpView v;
    v.synced = s_sel.synced();
    v.failing = s_sel.failing();
    v.active = s_sel.active();
    v.trying = s_sel.trying();
    v.nextKnown = s_sel.nextKnown();
    v.viewMs = now;
    v.nextInS = 0;
    if (v.nextKnown) {
        int32_t left = (int32_t)(s_sel.nextMs() - now);
        v.nextInS = left > 0 ? (uint32_t)left / 1000UL : 0;
    }
    portENTER_CRITICAL(&s_timesyncMux);
    s_view = v;
    portEXIT_CRITICAL(&s_timesyncMux);
}

void timeSyncApplySettings() {
    applyTz();
    if (s_timesyncStarted) {
        s_applyPending = true;
    }
}

bool timeSyncNow() {
    if (!s_timesyncStarted) {
        return false;
    }
    s_syncPending = true;
    return true;
}

bool timeSyncHasSynced() {
    portENTER_CRITICAL(&s_timesyncMux);
    bool synced = s_view.synced;
    portEXIT_CRITICAL(&s_timesyncMux);
    return synced;
}

uint32_t timeSyncLastEpoch() { return s_lastSyncEpoch; }

/* Copies the view and the server names for readers outside loop(). */
static void snapshot(NtpView &v, char *primary, char *backup) {
    portENTER_CRITICAL(&s_timesyncMux);
    v = s_view;
    memcpy(primary, s_primary, SETTING_STR_MAX + 1);
    memcpy(backup, s_backup, SETTING_STR_MAX + 1);
    portEXIT_CRITICAL(&s_timesyncMux);
}

static String nextText(const NtpView &v) {
    if (!v.nextKnown || !timeIsValid()) {
        return String();
    }
    uint32_t elapsedS = (uint32_t)(millis() - v.viewMs) / 1000UL;
    uint32_t inS = v.nextInS > elapsedS ? v.nextInS - elapsedS : 0;
    return formatTimestamp((uint32_t)time(nullptr) + inS, 0);
}

String timeSyncStatusText() {
    char p[SETTING_STR_MAX + 1];
    char b[SETTING_STR_MAX + 1];
    NtpView v;
    if (!s_timesyncStarted) {
        settingsGetStr(S_NTP_PRIMARY, p, sizeof(p));
        settingsGetStr(S_NTP_BACKUP, b, sizeof(b));
        String s = "not started (no Wi-Fi), servers ";
        s += p;
        if (b[0]) {
            s += " / ";
            s += b;
        }
        return s;
    }
    snapshot(v, p, b);
    String s;
    if (v.failing) {
        s = "no NTP server answering, retrying";
        if (v.synced) {
            s += " (last sync ";
            s += formatTimestamp(s_lastSyncEpoch, 0);
            s += ")";
        }
    } else if (v.synced) {
        s = "synced, last ";
        s += formatTimestamp(s_lastSyncEpoch, 0);
        s += " from ";
        s += v.active == NTP_IDX_BACKUP ? b : p;
        s += " (";
        s += roleName(v.active);
        s += ")";
    } else {
        s = "not synced yet";
    }
    if (v.trying != NTP_IDX_NONE) {
        s += ", asking ";
        s += v.trying == NTP_IDX_BACKUP ? b : p;
        s += " now";
    } else {
        String next = nextText(v);
        if (next.length()) {
            s += ", next ";
            s += next;
        }
    }
    s += ", servers ";
    s += p;
    if (b[0]) {
        s += " / ";
        s += b;
    }
    return s;
}

String timeSyncStatusJson() {
    char p[SETTING_STR_MAX + 1];
    char b[SETTING_STR_MAX + 1];
    NtpView v;
    if (!s_timesyncStarted) {
        return String("{\"started\":false}");
    }
    snapshot(v, p, b);
    bool haveActive = v.synced && !v.failing && v.active != NTP_IDX_NONE;
    String j = "{\"started\":true,\"synced\":";
    j += v.synced ? "true" : "false";
    j += ",\"server\":";
    jsonAppendEscaped(j, haveActive ? (v.active == NTP_IDX_BACKUP ? b : p) : "");
    j += ",\"role\":";
    jsonAppendEscaped(j, haveActive ? roleName(v.active) : "none");
    j += ",\"failing\":";
    j += v.failing ? "true" : "false";
    j += ",\"checking\":";
    jsonAppendEscaped(j, v.trying == NTP_IDX_NONE ? "" : (v.trying == NTP_IDX_BACKUP ? b : p));
    j += ",\"last\":";
    jsonAppendEscaped(j, v.synced ? formatTimestamp(s_lastSyncEpoch, 0).c_str() : "");
    j += ",\"next\":";
    jsonAppendEscaped(j, nextText(v).c_str());
    j += '}';
    return j;
}

/* ================================================================================================
 * matter_closure
 * ================================================================================================ */
/*
 * matter_closure - garage door as a Matter 1.5 Closure endpoint (see matter_closure).
 *
 * esp-matter runs a cluster's server init callback before its delegate init callback, so a delegate
 * passed in the cluster config would arrive after the Closure Control server was already looked for.
 * The delegate is therefore handed to the SDK directly, before Matter.begin(), with
 * MatterClosureControlSetDelegate.
 *
 * No initial door state is handed to the SDK before Matter.begin() (01.00.29): the cluster's
 * constructor applies an initial OverallCurrentState, and a non-null SecureState makes it send the
 * SecureStateChanged event while the cluster is not registered yet; that fails and the constructor's
 * VerifyOrDie aborts the chip (01.00.28 restarted in a loop whenever a door state was known at boot).
 * The state starts null and apply() sets it once the cluster is registered (matterBridgeBegin
 * publishes every door right after Matter.begin()).
 */

namespace CC = chip::app::Clusters::ClosureControl;
using chip::Protocols::InteractionModel::Status;

static const char *TAG_CLOSURE = "closure";

static_assert(chip::to_underlying(CC::MainStateEnum::kStopped) == CM_MAIN_STOPPED, "MainState");
static_assert(chip::to_underlying(CC::MainStateEnum::kMoving) == CM_MAIN_MOVING, "MainState");
static_assert(chip::to_underlying(CC::MainStateEnum::kWaitingForMotion) == CM_MAIN_WAITING, "MainState");
static_assert(chip::to_underlying(CC::MainStateEnum::kError) == CM_MAIN_ERROR, "MainState");
static_assert(chip::to_underlying(CC::CurrentPositionEnum::kFullyClosed) == CM_POS_CLOSED, "CurrentPosition");
static_assert(chip::to_underlying(CC::CurrentPositionEnum::kFullyOpened) == CM_POS_OPENED, "CurrentPosition");
static_assert(chip::to_underlying(CC::CurrentPositionEnum::kPartiallyOpened) == CM_POS_PARTIAL, "CurrentPosition");
static_assert(chip::to_underlying(CC::TargetPositionEnum::kMoveToFullyClosed) == CM_TGT_CLOSE, "TargetPosition");
static_assert(chip::to_underlying(CC::TargetPositionEnum::kMoveToFullyOpen) == CM_TGT_OPEN, "TargetPosition");
static_assert(chip::to_underlying(CC::TargetPositionEnum::kMoveToPedestrianPosition) == CM_TGT_PEDESTRIAN, "TargetPosition");
static_assert(chip::to_underlying(CC::TargetPositionEnum::kMoveToVentilationPosition) == CM_TGT_VENTILATION, "TargetPosition");
static_assert(chip::to_underlying(CC::TargetPositionEnum::kMoveToSignaturePosition) == CM_TGT_SIGNATURE, "TargetPosition");
static_assert(chip::to_underlying(CC::ClosureErrorEnum::kPhysicallyBlocked) == CM_ERR_PHYSICALLY_BLOCKED, "ClosureError");
static_assert(chip::to_underlying(CC::ClosureErrorEnum::kBlockedBySensor) == CM_ERR_BLOCKED_BY_SENSOR, "ClosureError");
static_assert(chip::to_underlying(CC::ClosureErrorEnum::kTemperatureLimited) == CM_ERR_TEMPERATURE_LIMITED, "ClosureError");
static_assert(chip::to_underlying(CC::ClosureErrorEnum::kMaintenanceRequired) == CM_ERR_MAINTENANCE_REQUIRED, "ClosureError");
static_assert(chip::to_underlying(CC::ClosureErrorEnum::kInternalInterference) == CM_ERR_INTERNAL_INTERFERENCE, "ClosureError");

class MatterGarageClosure::Delegate : public CC::ClosureControlClusterDelegate {
public:
    MoveFn move;
    StopFn stop;
    CountdownFn countdown;

    Status HandleStopCommand() override {
        bool busy = false;
        if (stop && stop(&busy)) {
            return Status::Success;
        }
        return busy ? Status::Busy : Status::Failure;
    }

    Status HandleMoveToCommand(const chip::Optional<CC::TargetPositionEnum> &position, const chip::Optional<bool> &latch,
                               const chip::Optional<chip::app::Clusters::Globals::ThreeLevelAutoEnum> &speed) override {
        (void)latch; /* MotionLatching and Speed features are off: only the position is used */
        (void)speed;
        if (!position.HasValue()) {
            return Status::InvalidCommand;
        }
        int8_t target = (int8_t)chip::to_underlying(position.Value());
        if (cmCommandFor(target) == CM_CMD_NONE) {
            return Status::ConstraintError;
        }
        bool busy = false;
        if (move && move(target, &busy)) {
            return Status::Success;
        }
        return busy ? Status::Busy : Status::Failure;
    }

    Status HandleCalibrateCommand() override { return Status::UnsupportedCommand; } /* Calibration feature off */
    bool IsReadyToMove() override { return false; } /* the opener reports motion; until then it is waiting */
    chip::ElapsedS GetCalibrationCountdownTime() override { return 0; }
    chip::ElapsedS GetMovingCountdownTime() override { return countdown ? countdown(false) : 0; }
    chip::ElapsedS GetWaitingForMotionCountdownTime() override { return countdown ? countdown(true) : 0; }
};

static chip::app::DataModel::Nullable<CC::GenericOverallCurrentState> currentStateFor(const CmOutput &o) {
    if (o.position == CM_POS_NULL) {
        return chip::app::DataModel::NullNullable;
    }
    CC::GenericOverallCurrentState s(chip::MakeOptional(chip::app::DataModel::MakeNullable(static_cast<CC::CurrentPositionEnum>(o.position))),
                                     chip::NullOptional, chip::NullOptional, chip::app::DataModel::MakeNullable(o.secure == 1));
    return chip::app::DataModel::MakeNullable(s);
}

static chip::app::DataModel::Nullable<CC::GenericOverallTargetState> targetStateFor(const CmOutput &o) {
    if (o.target == CM_TGT_NULL) {
        return chip::app::DataModel::NullNullable;
    }
    CC::GenericOverallTargetState s(chip::MakeOptional(chip::app::DataModel::MakeNullable(static_cast<CC::TargetPositionEnum>(o.target))),
                                    chip::NullOptional, chip::NullOptional);
    return chip::app::DataModel::MakeNullable(s);
}

/* Error mask currently in the cluster. Stack lock held. */
static uint8_t errorsIn(CC::ClosureControlCluster &cl) {
    CC::ClosureErrorEnum buf[CC::kCurrentErrorListMaxSize];
    chip::Span<CC::ClosureErrorEnum> span(buf);
    if (cl.GetCurrentErrorList(span) != CHIP_NO_ERROR) {
        return 0;
    }
    uint8_t mask = 0;
    for (size_t i = 0; i < span.size(); i++) {
        uint8_t e = chip::to_underlying(span[i]);
        if (e < CM_ERR_COUNT) {
            mask |= CM_ERR_BIT(e);
        }
    }
    return mask;
}

MatterGarageClosure::MatterGarageClosure() : m_started(false), m_delegate(nullptr), m_reportedErrors(0), m_reportedMain(CM_MAIN_STOPPED) {}

bool MatterGarageClosure::begin(MoveFn onMove, StopFn onStop, CountdownFn countdown) {
    if (m_started || getEndPointId() != 0) {
        LOGE(TAG_CLOSURE, "closure endpoint already created");
        return false;
    }
    if (!ensureMatterNode()) {
        LOGE(TAG_CLOSURE, "Matter node not available");
        return false;
    }
    if (m_delegate == nullptr) {
        m_delegate = new (std::nothrow) Delegate();
        if (m_delegate == nullptr) {
            LOGE(TAG_CLOSURE, "out of memory");
            return false;
        }
    }
    m_delegate->move = onMove;
    m_delegate->stop = onStop;
    m_delegate->countdown = countdown;

    esp_matter::endpoint::closure::config_t cfg;
    cfg.closure_control.feature_flags = esp_matter::cluster::closure_control::feature::positioning::get_id();
    cfg.closure_control.delegate = nullptr; /* set below, see the file comment */
    esp_matter::endpoint_t *ep = esp_matter::endpoint::closure::create(esp_matter::node::get(), &cfg, esp_matter::ENDPOINT_FLAG_NONE, (void *)this);
    if (ep == nullptr) {
        LOGE(TAG_CLOSURE, "closure endpoint not created");
        return false;
    }
    if (!registerCreatedEndpoint(ep)) {
        LOGE(TAG_CLOSURE, "closure endpoint not registered");
        return false;
    }
    static const MatterTag kGarageDoorTag = {MATTER_CLOSURE_TAG_NS, MATTER_CLOSURE_TAG_KIND, nullptr};
    if (!setTagList(&kGarageDoorTag, 1)) {
        LOGE(TAG_CLOSURE, "endpoint %u: garage door tag not set", (unsigned)getEndPointId());
        return false;
    }
    CC::MatterClosureControlSetDelegate(getEndPointId(), *m_delegate);
    m_started = true;
    return true;
}

bool MatterGarageClosure::apply(const CmOutput &o, uint8_t errors) {
    if (!m_started) {
        return false;
    }
    errors &= CM_ERR_MASK_ALL;
    esp_matter::lock::ScopedChipStackLock lock(portMAX_DELAY);
    CC::ClosureControlCluster *cl = CC::GetClusterInstance(getEndPointId());
    if (cl == nullptr) {
        return false; /* the SDK creates and registers the cluster in one step, under this lock */
    }
    bool ok = true;
    if (cl->SetOverallCurrentState(currentStateFor(o)) != CHIP_NO_ERROR) {
        ok = false;
    }
    if (cl->SetOverallTargetState(targetStateFor(o)) != CHIP_NO_ERROR) {
        ok = false;
    }
    uint8_t have = errorsIn(*cl);
    if (have & (uint8_t)~errors) {
        cl->ClearCurrentErrorList();
        have = 0;
    }
    for (uint8_t e = 0; e < CM_ERR_COUNT; e++) {
        if ((errors & CM_ERR_BIT(e)) && !(have & CM_ERR_BIT(e))) {
            /* Adding an error also sets MainState Error and sends the OperationalError event. */
            if (cl->AddErrorToCurrentErrorList(static_cast<CC::ClosureErrorEnum>(e)) != CHIP_NO_ERROR) {
                ok = false;
            }
        }
    }
    if (cl->SetMainState(static_cast<CC::MainStateEnum>(o.main)) != CHIP_NO_ERROR) {
        ok = false;
    }
    if (o.completed && cl->GenerateMovementCompletedEvent() != CHIP_NO_ERROR) {
        ok = false;
    }
    m_reportedErrors = errorsIn(*cl);
    m_reportedMain = (uint8_t)chip::to_underlying(cl->GetMainState());
    return ok;
}

bool MatterGarageClosure::attributeChangeCB(uint16_t endpoint_id, uint32_t cluster_id, uint32_t attribute_id, esp_matter_attr_val_t *val) {
    (void)endpoint_id;
    (void)cluster_id;
    (void)attribute_id;
    (void)val;
    return true; /* Closure Control is code driven; only Identify attributes arrive here */
}

String matterClosureErrorText(uint8_t errors) {
    static const char *const kNames[CM_ERR_COUNT] = {"physically blocked", "blocked by sensor", "temperature limited",
                                                     "maintenance required", "internal interference"};
    String t;
    for (uint8_t e = 0; e < CM_ERR_COUNT; e++) {
        if (errors & CM_ERR_BIT(e)) {
            t += t.length() ? ", " : "";
            t += kNames[e];
        }
    }
    return t.length() ? t : String("none");
}

const char *matterClosureMainText(uint8_t main) {
    switch (main) {
    case CM_MAIN_STOPPED: return "stopped";
    case CM_MAIN_MOVING: return "moving";
    case CM_MAIN_WAITING: return "waiting for motion";
    case CM_MAIN_ERROR: return "error";
    default: return "unknown";
    }
}

/* ================================================================================================
 * matter_bridge
 * ================================================================================================ */
/*
 * matter_bridge - exposes the doors to Google Home / Apple Home over Matter (Wi-Fi).
 *
 * Device types (matter.type):
 *   covering - Window Covering per door: open / close / stop / position %.
 *   switch   - On/Off plug-in (on = open) plus Contact Sensor (closed = contact) per door.
 *   closure  - Matter 1.5 Closure per door (Closure Control, Descriptor tag Closure.GarageDoor):
 *              open / close / stop, state and errors (matter_closure, closuremap).
 *
 * Commissioning is on-network only (the ESP32 Arduino Matter build has no CHIPoBLE):
 * the board joins Wi-Fi first, then the controller finds it with DNS-SD. Nothing about
 * the hub is stored or hard coded; controllers are found by Matter's own discovery.
 *
 * Local attribute updates run through Matter's attribute callback just like controller
 * writes do, so callbacks ignore updates made by this module on the door task.
 *
 * The pairing QR code is generated on the device (Matter SDK payload + the QR encoder that
 * ships with the core). Nothing is sent to or loaded from any outside web site.
 */

static const char *TAG_MATTER = "matter";

static MatterWindowCovering s_cover[DOOR_MAX_COUNT];
static MatterOnOffPlugin s_plug[DOOR_MAX_COUNT];
static MatterContactSensor s_contact[DOOR_MAX_COUNT];
/* matter.type closure: one Closure endpoint per door. s_cmap is written by the door task (state) and
 * the Matter task (accepted MoveTo), so it is guarded by s_cmapMux. */
static MatterGarageClosure s_closure[DOOR_MAX_COUNT];
static ClosureMap s_cmap[DOOR_MAX_COUNT];
static portMUX_TYPE s_cmapMux = portMUX_INITIALIZER_UNLOCKED;
static uint8_t s_closureErrLogged[DOOR_MAX_COUNT];      /* last error mask logged (door task only) */
static const char *const kTypeNames[] = {"covering", "switch", "closure"};
static uint8_t s_doors;
static int32_t s_type = MATTER_TYPE_COVERING;
static bool s_matterStarted;
static volatile TaskHandle_t s_localUpdater;
static volatile bool s_localUpdating;
static volatile bool s_fabricEmptyPending;
static SemaphoreHandle_t s_updateMutex;
/* Door faults reported through the Window Covering SafetyStatus attribute (doorfault). */
static bool s_safetyReady[DOOR_MAX_COUNT];                  /* attribute created on that endpoint */
static std::atomic<uint16_t> s_testFaults[DOOR_MAX_COUNT];  /* bits set by `matter fault` (RAM only) */
static std::atomic<int32_t> s_reportedFaults[DOOR_MAX_COUNT]; /* last value in the attribute, -1 = none */
/* Alert sensors (01.00.27): per door one contact sensor per alert, driven by the board's own timers
 * (doorfault). Contact closed = no alert, open = alert active, so a notification automation fires
 * once per event. Created after the door endpoints so the door endpoint numbers stay the same. */
enum AlertKind : uint8_t { AK_OPEN = 0, AK_PART, AK_COUNT };
static const uint8_t kAlertReason[AK_COUNT] = {DFR_OPEN_LONG, DFR_STOPPED_LONG};
static const char *const kAlertName[AK_COUNT] = {"left open", "part open"};
static const char *const kAlertWord[AK_COUNT] = {"open", "part"};
static MatterContactSensor s_alert[DOOR_MAX_COUNT][AK_COUNT];
static bool s_alertReady[DOOR_MAX_COUNT][AK_COUNT];
static std::atomic<uint8_t> s_testAlerts[DOOR_MAX_COUNT];     /* DoorFaultReason bits set by `matter alert` */
static std::atomic<uint8_t> s_reportedAlerts[DOOR_MAX_COUNT]; /* DoorFaultReason bits shown as open */
static uint32_t s_passcode;
static uint16_t s_discriminator;

/* Pairing QR code work area (see the QR section below). */
static_assert(MATTER_QR_MAX_VERSION >= 2 && MATTER_QR_MAX_VERSION <= 10, "QR version cap out of range");
static constexpr int kQrMaxSize = 17 + 4 * MATTER_QR_MAX_VERSION;
static uint8_t s_qrBits[(kQrMaxSize * kQrMaxSize + 7) / 8];
static int s_qrSize;
static SemaphoreHandle_t s_qrMutex;

static const char *typeName() {
    return (s_type >= 0 && s_type < (int32_t)(sizeof(kTypeNames) / sizeof(kTypeNames[0]))) ? kTypeNames[s_type] : "covering";
}

static bool isLocalUpdate() {
    return s_localUpdating && xTaskGetCurrentTaskHandle() == s_localUpdater;
}

static bool passcodeValid(uint32_t p) {
    static const uint32_t kInvalid[] = {0, 11111111, 22222222, 33333333, 44444444, 55555555, 66666666,
                                        77777777, 88888888, 99999999, 12345678, 87654321};
    if (p < 1 || p > 99999998) {
        return false;
    }
    for (uint32_t v : kInvalid) {
        if (p == v) {
            return false;
        }
    }
    return true;
}

static void loadOrCreateSetupCodes() {
    Preferences p;
    if (!p.begin("mtr", false)) {
        LOGE(TAG_MATTER, "could not open setup code storage, using random codes for this boot");
    }
    s_passcode = p.getUInt("pass", 0);
    s_discriminator = (uint16_t)p.getUShort("disc", 0xFFFF);
    if (!passcodeValid(s_passcode) || s_discriminator > 0x0FFF) {
        do {
            s_passcode = 1 + (esp_random() % 99999998u);
        } while (!passcodeValid(s_passcode));
        s_discriminator = (uint16_t)(esp_random() & 0x0FFF);
        if (p.putUInt("pass", s_passcode) != sizeof(uint32_t) || p.putUShort("disc", s_discriminator) != sizeof(uint16_t)) {
            LOGE(TAG_MATTER, "could not save setup codes");
        } else {
            LOGI(TAG_MATTER, "generated unique setup code for this device");
        }
    }
    p.end();
}

static bool queueDoor(uint8_t d, DoorCmd cmd, uint32_t arg, bool *lockRejectedOut = nullptr) {
    String err;
    bool lockRejected = false;
    if (lockRejectedOut) {
        *lockRejectedOut = false;
    }
    if (!doorsCommand(d, cmd, arg, SRC_MATTER, err, &lockRejected)) {
        if (!lockRejected) {
            LOGW(TAG_MATTER, "door %u %s rejected: %s", (unsigned)(d + 1), doorsCmdName(cmd), err.c_str());
        }
        if (lockRejectedOut) {
            *lockRejectedOut = lockRejected;
        }
        return false;
    }
    return true;
}

/* gdolib door state to TravelState (travellock) for closuremap. */
static uint8_t closureState(gdo_door_state_t s) {
    switch (s) {
    case GDO_DOOR_STATE_OPEN: return TS_OPEN;
    case GDO_DOOR_STATE_CLOSED: return TS_CLOSED;
    case GDO_DOOR_STATE_STOPPED: return TS_STOPPED;
    case GDO_DOOR_STATE_OPENING: return TS_OPENING;
    case GDO_DOOR_STATE_CLOSING: return TS_CLOSING;
    default: return TS_UNKNOWN;
    }
}

/* Closure errors to report for one door: none while matter.faults is off. */
static uint8_t closureErrors(uint8_t d, uint8_t reasons) {
    if (!settingsGetBool(S_MATTER_FAULTS)) {
        return 0;
    }
    return (uint8_t)(cmErrorsFromReasons(reasons) | cmErrorsFromBits(s_testFaults[d].load()));
}

static CmInput closureInput(uint8_t d, const DoorSnapshot &snap) {
    CmInput in;
    in.state = snap.started ? closureState(snap.status.door) : (uint8_t)TS_UNKNOWN;
    in.warning = snap.warning;
    in.travelLock = snap.travelLock;
    in.errors = snap.started ? closureErrors(d, snap.faultReasons) : 0;
    return in;
}

static void onMatterEvent(matterEvent_t ev, const chip::DeviceLayer::ChipDeviceEvent *) {
    switch (ev) {
    case MATTER_COMMISSIONING_COMPLETE: LOGI(TAG_MATTER, "commissioning complete"); break;
    case MATTER_COMMISSIONING_SESSION_STARTED: LOGI(TAG_MATTER, "commissioning session started"); break;
    case MATTER_COMMISSIONING_SESSION_STOPPED: LOGI(TAG_MATTER, "commissioning session stopped"); break;
    case MATTER_COMMISSIONING_WINDOW_OPEN: LOGI(TAG_MATTER, "pairing window open"); break;
    case MATTER_COMMISSIONING_WINDOW_CLOSED: LOGI(TAG_MATTER, "pairing window closed"); break;
    case MATTER_FABRIC_COMMITTED: LOGI(TAG_MATTER, "controller added"); break;
    case MATTER_FABRIC_REMOVED:
        LOGI(TAG_MATTER, "controller removed");
        s_fabricEmptyPending = true;
        break;
    case MATTER_FAIL_SAFE_TIMER_EXPIRED: LOGW(TAG_MATTER, "commissioning fail-safe expired"); break;
    case MATTER_DNSSD_INITIALIZED: LOGI(TAG_MATTER, "DNS-SD advertising ready"); break;
    case MATTER_INTERFACE_IP_ADDRESS_CHANGED: LOGI(TAG_MATTER, "IP address changed, re-advertising"); break;
    case MATTER_SERVER_READY: LOGI(TAG_MATTER, "server ready"); break;
    default: break;
    }
}

static void setupCovering(uint8_t d) {
    DoorSnapshot snap;
    doorsSnapshot(d, snap);
    uint8_t initial = 100;
    if (snap.status.door_position >= 0) {
        initial = (uint8_t)((snap.status.door_position + 50) / 100);
    }
    MatterWindowCovering &c = s_cover[d];
    if (!c.begin(initial, 0, MatterWindowCovering::ROLLERSHADE_EXTERIOR)) {
        LOGE(TAG_MATTER, "door %u: covering endpoint failed", (unsigned)(d + 1));
        return;
    }
    /* SafetyStatus is an optional Window Covering attribute the Arduino class does not create. It is
     * added here, before Matter.begin(), so it is in the endpoint's attribute list from the start. */
    s_reportedFaults[d] = -1;
    esp_matter::cluster_t *cl = esp_matter::cluster::get(c.getEndPointId(), chip::app::Clusters::WindowCovering::Id);
    if (cl == nullptr) {
        LOGE(TAG_MATTER, "door %u: covering cluster not found, faults not reported", (unsigned)(d + 1));
    } else if (esp_matter::attribute::get(cl, chip::app::Clusters::WindowCovering::Attributes::SafetyStatus::Id) != nullptr ||
               esp_matter::cluster::window_covering::attribute::create_safety_status(cl, 0) != nullptr) {
        s_safetyReady[d] = true;
        s_reportedFaults[d] = 0;
    } else {
        LOGE(TAG_MATTER, "door %u: safety status attribute not created, faults not reported", (unsigned)(d + 1));
    }
    c.onOpen([d]() { return isLocalUpdate() ? true : queueDoor(d, DC_OPEN, 0); });
    c.onClose([d]() { return isLocalUpdate() ? true : queueDoor(d, DC_CLOSE, 0); });
    c.onStop([d]() { return isLocalUpdate() ? true : queueDoor(d, DC_STOP, 0); });
    c.onGoToLiftPercentage([d](uint8_t) {
        if (isLocalUpdate()) {
            return true;
        }
        uint16_t target = s_cover[d].getTargetLiftPercent100ths();
        if (target == 0 || target == 10000 || target == s_cover[d].getCurrentLiftPercent100ths()) {
            return true; /* open / close / stop already handled by their own callbacks */
        }
        return queueDoor(d, DC_MOVE, target);
    });
}

static void setupSwitch(uint8_t d) {
    DoorSnapshot snap;
    doorsSnapshot(d, snap);
    bool open = snap.status.door == GDO_DOOR_STATE_OPEN || snap.status.door == GDO_DOOR_STATE_OPENING;
    if (!s_plug[d].begin(open)) {
        LOGE(TAG_MATTER, "door %u: switch endpoint failed", (unsigned)(d + 1));
        return;
    }
    s_plug[d].onChangeOnOff([d](bool on) { return isLocalUpdate() ? true : queueDoor(d, on ? DC_OPEN : DC_CLOSE, 0); });
    if (!s_contact[d].begin()) {
        LOGE(TAG_MATTER, "door %u: contact endpoint failed", (unsigned)(d + 1));
        return;
    }
    s_contact[d].setContact(snap.status.door == GDO_DOOR_STATE_CLOSED);
}

static void setupClosure(uint8_t d) {
    /* The request is recorded before the command is queued, so the door task never sees the command
     * run without it; a refused command puts the previous record back. */
    auto onMove = [d](int8_t target, bool *busy) {
        DoorCmd cmd = cmCommandFor(target) == CM_CMD_CLOSE ? DC_CLOSE : DC_OPEN;
        portENTER_CRITICAL(&s_cmapMux);
        ClosureMap saved = s_cmap[d];
        s_cmap[d].request(target);
        portEXIT_CRITICAL(&s_cmapMux);
        if (!queueDoor(d, cmd, 0, busy)) {
            portENTER_CRITICAL(&s_cmapMux);
            s_cmap[d] = saved;
            portEXIT_CRITICAL(&s_cmapMux);
            return false;
        }
        return true;
    };
    auto onStop = [d](bool *busy) { return queueDoor(d, DC_STOP, 0, busy); };
    /* Countdown the cluster asks for when its MainState changes: the learned travel time of the
     * requested direction, plus what is left of the close warning while waiting. */
    auto countdown = [d](bool waiting) -> uint32_t {
        DoorSnapshot s;
        if (!doorsSnapshot(d, s)) {
            return 0;
        }
        portENTER_CRITICAL(&s_cmapMux);
        int8_t req = s_cmap[d].requested();
        portEXIT_CRITICAL(&s_cmapMux);
        uint32_t ms;
        if (req == CM_TGT_CLOSE) {
            ms = s.status.close_ms;
        } else if (req == CM_TGT_OPEN || req == CM_TGT_SIGNATURE) {
            ms = s.status.open_ms;
        } else {
            ms = s.status.open_ms > s.status.close_ms ? s.status.open_ms : s.status.close_ms;
        }
        if (waiting && s.warning) {
            ms += s.warningLeftMs;
        }
        return (ms + 999UL) / 1000UL;
    };
    if (!s_closure[d].begin(onMove, onStop, countdown)) {
        LOGE(TAG_MATTER, "door %u: closure endpoint failed", (unsigned)(d + 1));
    }
}

static void setupAlerts(uint8_t d) {
    for (uint8_t k = 0; k < AK_COUNT; k++) {
        if (!s_alert[d][k].begin()) {
            LOGE(TAG_MATTER, "door %u: %s alert sensor failed", (unsigned)(d + 1), kAlertName[k]);
            continue;
        }
        /* The BooleanState cluster starts at false (open = alert); set no alert before Matter.begin()
         * applies the cached value, so a restart never shows an alert. */
        s_alert[d][k].setContact(true);
        s_alertReady[d][k] = true;
    }
}

bool matterBridgeBegin(uint8_t doorCount, int32_t matterType) {
    s_doors = doorCount;
    s_type = matterType;
    s_updateMutex = xSemaphoreCreateMutex();
    s_qrMutex = xSemaphoreCreateMutex();
    if (!s_updateMutex || !s_qrMutex) {
        LOGE(TAG_MATTER, "out of memory");
        return false;
    }
    if (!Matter.isNetworkSupported(MATTER_NETWORK_WIFI) || !Matter.selectNetwork(MATTER_NETWORK_WIFI, true)) {
        LOGE(TAG_MATTER, "Matter Wi-Fi network not available in this build");
        return false;
    }
    loadOrCreateSetupCodes();
    String vendor = settingsGetString(S_MATTER_VENDOR);
    String name = settingsGetString(S_DEVICE_NAME);
    Matter.setVendorName(vendor.c_str());
    Matter.setProductName(FW_PRODUCT_NAME);
    Matter.setDeviceName(name.c_str());
    Matter.setSerialNumber(deviceIdHex().c_str());
    Matter.setHardwareVersionString("ESP32-WROOM");
    Matter.setSoftwareVersion(FW_VERSION_NUMBER);
    Matter.setSoftwareVersionString(FW_VERSION_STRING);
    Matter.setSetupPasscode(s_passcode);
    Matter.setSetupDiscriminator(s_discriminator);
    Matter.onEvent(onMatterEvent);

    for (uint8_t d = 0; d < s_doors; d++) {
        if (s_type == MATTER_TYPE_SWITCH) {
            setupSwitch(d);
        } else if (s_type == MATTER_TYPE_CLOSURE) {
            setupClosure(d);
        } else {
            setupCovering(d);
        }
    }
    if (settingsGetBool(S_MATTER_ALERT_SENSORS)) {
        for (uint8_t d = 0; d < s_doors; d++) {
            setupAlerts(d);
        }
    }
    Matter.begin();
    s_matterStarted = Matter.isStackStarted();
    if (!s_matterStarted) {
        LOGE(TAG_MATTER, "Matter stack did not start");
        return false;
    }
    LOGI(TAG_MATTER, "started (%s, %u door%s), %s", typeName(), (unsigned)s_doors,
         s_doors == 1 ? "" : "s", Matter.isDeviceCommissioned() ? "paired" : "waiting to be paired");
    for (uint8_t d = 0; d < s_doors; d++) {
        matterBridgeDoorChanged(d);
    }
    return true;
}

bool matterBridgeStarted() { return s_matterStarted; }

/* Reads a stored lift attribute (not the Arduino class cache). Null or unreadable reads as 0xFFFF. */
static uint16_t storedLift(MatterWindowCovering &c, uint32_t attributeId) {
    esp_matter_attr_val_t val = esp_matter_invalid(NULL);
    if (!c.getAttributeVal(chip::app::Clusters::WindowCovering::Id, attributeId, &val)) {
        return 0xFFFF;
    }
    return val.val.u16;
}

/* Door at rest: the controller must show exactly where it is. The Arduino covering class skips a
 * current-position write when its cached value already matches, so a stored attribute changed by
 * anything else would stay stale. getCurrentLiftPercent100ths() re-reads the stored value and refreshes
 * that cache, so the second write below goes through. */
static void verifyAtRest(uint8_t d, uint16_t pos) {
    namespace WCA = chip::app::Clusters::WindowCovering::Attributes;
    MatterWindowCovering &c = s_cover[d];
    uint16_t cur = storedLift(c, WCA::CurrentPositionLiftPercent100ths::Id);
    uint16_t tgt = storedLift(c, WCA::TargetPositionLiftPercent100ths::Id);
    if (cur == pos && tgt == pos) {
        return;
    }
    (void)c.getCurrentLiftPercent100ths();
    bool ok = c.setCurrentLiftPercent100ths(pos) && c.setTargetLiftPercent100ths(pos);
    uint16_t cur2 = storedLift(c, WCA::CurrentPositionLiftPercent100ths::Id);
    uint16_t tgt2 = storedLift(c, WCA::TargetPositionLiftPercent100ths::Id);
    ok = ok && cur2 == pos && tgt2 == pos;
    char curTxt[8], tgtTxt[8];
    if (cur <= 10000) {
        snprintf(curTxt, sizeof(curTxt), "%u%%", (unsigned)(100 - (cur + 50) / 100));
    } else {
        snprintf(curTxt, sizeof(curTxt), "none");
    }
    if (tgt <= 10000) {
        snprintf(tgtTxt, sizeof(tgtTxt), "%u%%", (unsigned)(100 - (tgt + 50) / 100));
    } else {
        snprintf(tgtTxt, sizeof(tgtTxt), "none");
    }
    LOGW(TAG_MATTER, "door %u: smart home showed %s open (target %s), door is %u%% open%s", (unsigned)(d + 1), curTxt, tgtTxt,
         (unsigned)(100 - (pos + 50) / 100), ok ? ", corrected" : ", correction failed");
}

/* Writes the SafetyStatus bits for one door when they differ from the stored value. Off by setting
 * matter.faults: then 0 is written, so turning it off clears what the controller shows. Called with
 * s_updateMutex held. */
static void applyFaults(uint8_t d, uint16_t autoBits) {
    if (!s_safetyReady[d]) {
        return;
    }
    namespace WCA = chip::app::Clusters::WindowCovering::Attributes;
    uint16_t want = 0;
    if (settingsGetBool(S_MATTER_FAULTS)) {
        want = (uint16_t)((autoBits | s_testFaults[d].load()) & DF_BITS_ALL);
    }
    MatterWindowCovering &c = s_cover[d];
    esp_matter_attr_val_t val = esp_matter_invalid(NULL);
    if (c.getAttributeVal(chip::app::Clusters::WindowCovering::Id, WCA::SafetyStatus::Id, &val) && val.val.u16 == want) {
        s_reportedFaults[d] = want;
        return;
    }
    esp_matter_attr_val_t nv = esp_matter_bitmap16(want);
    bool ok = c.updateAttributeVal(chip::app::Clusters::WindowCovering::Id, WCA::SafetyStatus::Id, &nv);
    if (ok) {
        s_reportedFaults[d] = want;
    }
    LOGI(TAG_MATTER, "door %u: smart home fault report 0x%04X (%s)%s", (unsigned)(d + 1), (unsigned)want,
         matterBridgeFaultText(want).c_str(), ok ? "" : " - write failed");
}

/* Sets each alert sensor of one door: open while the board reports that alert (or a test alert is
 * set), closed otherwise. Logs every change. Called with s_updateMutex held. */
static void applyAlerts(uint8_t d, uint8_t reasons) {
    uint8_t want = (uint8_t)((reasons | s_testAlerts[d].load()) & (DFR_OPEN_LONG | DFR_STOPPED_LONG));
    uint8_t shown = 0;
    for (uint8_t k = 0; k < AK_COUNT; k++) {
        if (!s_alertReady[d][k]) {
            continue;
        }
        bool active = (want & kAlertReason[k]) != 0;
        bool wasActive = !s_alert[d][k].getContact();
        if (active != wasActive) {
            bool ok = s_alert[d][k].setContact(!active);
            LOGI(TAG_MATTER, "door %u: smart home alert %s %s%s", (unsigned)(d + 1), kAlertName[k], active ? "ON" : "off",
                 ok ? "" : " - write failed");
        }
        if (!s_alert[d][k].getContact()) {
            shown |= kAlertReason[k];
        }
    }
    s_reportedAlerts[d] = shown;
}

/* Writes one door's state to its Closure endpoint and logs error changes. Called with s_updateMutex
 * held, on the door task. */
static void applyClosure(uint8_t d, const DoorSnapshot &snap) {
    if (!s_closure[d].started()) {
        return;
    }
    CmInput in = closureInput(d, snap);
    portENTER_CRITICAL(&s_cmapMux);
    CmOutput o = s_cmap[d].update(in);
    portEXIT_CRITICAL(&s_cmapMux);
    bool ok = s_closure[d].apply(o, in.errors);
    uint8_t shown = s_closure[d].reportedErrors();
    if (shown != s_closureErrLogged[d] || !ok) {
        LOGI(TAG_MATTER, "door %u: smart home closure %s, errors %s%s", (unsigned)(d + 1), matterClosureMainText(s_closure[d].reportedMain()),
             matterClosureErrorText(shown).c_str(), ok ? "" : " - write failed");
        s_closureErrLogged[d] = shown;
    }
}

void matterBridgeDoorChanged(uint8_t d) {
    if (!s_matterStarted || d >= s_doors) {
        return;
    }
    DoorSnapshot snap;
    if (!doorsSnapshot(d, snap)) {
        return;
    }
    if (!snap.started) {
        /* Driver stopped (wiring check, restart): no door alerts; test alerts stay. */
        xSemaphoreTake(s_updateMutex, portMAX_DELAY);
        s_localUpdater = xTaskGetCurrentTaskHandle();
        s_localUpdating = true;
        applyAlerts(d, 0);
        s_localUpdating = false;
        s_localUpdater = nullptr;
        xSemaphoreGive(s_updateMutex);
        return;
    }
    const gdo_status_t &st = snap.status;
    xSemaphoreTake(s_updateMutex, portMAX_DELAY);
    s_localUpdater = xTaskGetCurrentTaskHandle();
    s_localUpdating = true;
    applyAlerts(d, snap.faultReasons);
    if (s_type == MATTER_TYPE_CLOSURE) {
        applyClosure(d, snap);
    } else if (s_type == MATTER_TYPE_SWITCH) {
        bool open = st.door == GDO_DOOR_STATE_OPEN || st.door == GDO_DOOR_STATE_OPENING ||
                    st.door == GDO_DOOR_STATE_STOPPED;
        if (st.door != GDO_DOOR_STATE_UNKNOWN) {
            s_plug[d].setOnOff(open);
            s_contact[d].setContact(st.door == GDO_DOOR_STATE_CLOSED);
        }
    } else {
        MatterWindowCovering &c = s_cover[d];
        int32_t pos = st.door_position;
        if (st.door == GDO_DOOR_STATE_CLOSED) {
            pos = 10000;
        } else if (st.door == GDO_DOOR_STATE_OPEN) {
            pos = 0;
        }
        if (pos >= 0 && pos <= 10000) {
            c.setCurrentLiftPercent100ths((uint16_t)pos);
        }
        switch (st.door) {
        case GDO_DOOR_STATE_OPENING:
            c.setOperationalState(MatterWindowCovering::LIFT, MatterWindowCovering::MOVING_UP_OR_OPEN);
            c.setTargetLiftPercent100ths(st.door_target >= 0 && st.door_target < 10000 ? (uint16_t)st.door_target : 0);
            break;
        case GDO_DOOR_STATE_CLOSING:
            c.setOperationalState(MatterWindowCovering::LIFT, MatterWindowCovering::MOVING_DOWN_OR_CLOSE);
            c.setTargetLiftPercent100ths(st.door_target > 0 && st.door_target <= 10000 ? (uint16_t)st.door_target : 10000);
            break;
        default:
            c.setOperationalState(MatterWindowCovering::LIFT, MatterWindowCovering::STALL);
            /* At rest with nothing pending: target = where the door is. While a command is pending
             * (travel lock, close warning) the target stays the requested destination. */
            if (pos >= 0 && pos <= 10000 && !snap.warning && !snap.travelLock) {
                c.setTargetLiftPercent100ths((uint16_t)pos);
                verifyAtRest(d, (uint16_t)pos);
            }
            break;
        }
        applyFaults(d, snap.faultBits);
    }
    s_localUpdating = false;
    s_localUpdater = nullptr;
    xSemaphoreGive(s_updateMutex);
}

bool matterBridgeOpenWindow(uint32_t seconds, String &msg) {
    if (!s_matterStarted) {
        msg = "Matter is not running";
        return false;
    }
    if (seconds < MATTER_WINDOW_MIN_S || seconds > MATTER_WINDOW_MAX_S) {
        msg = "seconds must be " + String(MATTER_WINDOW_MIN_S) + ".." + String(MATTER_WINDOW_MAX_S);
        return false;
    }
    esp_matter::lock::ScopedChipStackLock lock(portMAX_DELAY);
    chip::CommissioningWindowManager &mgr = chip::Server::GetInstance().GetCommissioningWindowManager();
    if (mgr.IsCommissioningWindowOpen()) {
        msg = "pairing window is already open";
        return true;
    }
    CHIP_ERROR err = mgr.OpenBasicCommissioningWindow(chip::System::Clock::Seconds32(seconds),
                                                      chip::CommissioningWindowAdvertisement::kDnssdOnly);
    if (err != CHIP_NO_ERROR) {
        msg = String("could not open pairing window: ") + chip::ErrorStr(err);
        return false;
    }
    msg = "pairing window open for " + String(seconds) + "s, code " + Matter.getManualPairingCode();
    return true;
}

void matterBridgeDecommission() {
    if (s_matterStarted) {
        LOGW(TAG_MATTER, "removing all controllers");
        Matter.decommission();
    }
}

/* ---------------------------------------------------------------- status reads (bounded waits)
 * Web and CLI status never wait on the Matter stack lock without limit: one lock with a
 * MATTER_STATUS_LOCK_MS limit per read; on timeout the last values read are reported. */

/* Matter stack lock with a time limit (polls the public TryLockChipStack). Never used on the
 * Matter task itself. */
class BoundedChipLock {
public:
    explicit BoundedChipLock(uint32_t ms) : ok_(false) {
        uint32_t t0 = millis();
        while (!(ok_ = chip::DeviceLayer::PlatformMgr().TryLockChipStack())) {
            if (millis() - t0 >= ms) {
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(5));
        }
    }
    ~BoundedChipLock() {
        if (ok_) {
            chip::DeviceLayer::PlatformMgr().UnlockChipStack();
        }
    }
    bool ok() const { return ok_; }
private:
    BoundedChipLock(const BoundedChipLock &) = delete;
    BoundedChipLock &operator=(const BoundedChipLock &) = delete;
    bool ok_;
};

struct MatterState {
    bool valid;
    uint8_t fabrics;
    bool online;
    bool window;
};
static MatterState s_lastState;
static portMUX_TYPE s_stateMux = portMUX_INITIALIZER_UNLOCKED;
static std::atomic<uint32_t> s_lockTimeouts{0};

/* Same test as the core's isOnline(): an active CASE (operational) session exists. */
static bool sessionActiveCase(void *ctx, chip::SessionHandle &session) {
    chip::Transport::SecureSession *secure = session->AsSecureSession();
    if (secure != nullptr && secure->IsCASESession() && secure->IsActiveSession()) {
        *static_cast<bool *>(ctx) = true;
    }
    return true;
}

static bool readState(MatterState &out) {
    if (!s_matterStarted) {
        out = MatterState{};
        return true;
    }
    diagMark("matter: status lock wait");
    BoundedChipLock lock(MATTER_STATUS_LOCK_MS);
    if (!lock.ok()) {
        uint32_t n = ++s_lockTimeouts;
        if (n <= 3 || n % 50 == 0) {
            LOGW(TAG_MATTER, "Matter stack busy for %lu ms, showing last known status (%lu times)",
                 (unsigned long)MATTER_STATUS_LOCK_MS, (unsigned long)n);
        }
        diagMark("matter: status lock timeout");
        portENTER_CRITICAL(&s_stateMux);
        out = s_lastState;
        portEXIT_CRITICAL(&s_stateMux);
        return false;
    }
    diagMark("matter: status read");
    MatterState st = {};
    st.valid = true;
    st.fabrics = chip::Server::GetInstance().GetFabricTable().FabricCount();
    st.window = chip::Server::GetInstance().GetCommissioningWindowManager().IsCommissioningWindowOpen();
    bool online = false;
    if (st.fabrics > 0 &&
        chip::Server::GetInstance().GetSecureSessionManager().ForEachSessionHandle(&online, sessionActiveCase) != CHIP_NO_ERROR) {
        online = false;
    }
    st.online = online;
    portENTER_CRITICAL(&s_stateMux);
    s_lastState = st;
    portEXIT_CRITICAL(&s_stateMux);
    out = st;
    diagMark("matter: status done");
    return true;
}

uint8_t matterBridgeFabricCount() {
    MatterState st;
    readState(st);
    return st.fabrics;
}

static bool windowOpen() {
    MatterState st;
    readState(st);
    return st.window;
}

uint32_t matterBridgeLockTimeouts() { return s_lockTimeouts.load(); }

String matterBridgePairingCode() { return s_matterStarted ? Matter.getManualPairingCode() : String(""); }
/* ---------------------------------------------------------------- pairing QR code */

/* The payload depends only on the stored passcode, discriminator, VID/PID and rendezvous flags,
 * so it is built once (bounded lock) and cached. */
static char s_qrPayload[chip::QRCodeBasicSetupPayloadGenerator::kMaxQRCodeBase38RepresentationLength + 1];
static portMUX_TYPE s_qrPayloadMux = portMUX_INITIALIZER_UNLOCKED;

String matterBridgeQrPayload() {
    if (!s_matterStarted) {
        return String("");
    }
    char copy[sizeof(s_qrPayload)];
    portENTER_CRITICAL(&s_qrPayloadMux);
    memcpy(copy, s_qrPayload, sizeof(copy));
    portEXIT_CRITICAL(&s_qrPayloadMux);
    if (copy[0]) {
        return String(copy);
    }
    /* Same rendezvous flags the core uses for its own pairing codes (Wi-Fi build). */
    chip::RendezvousInformationFlags flags(chip::RendezvousInformationFlag::kOnNetwork);
    if (Matter.isBLECommissioningEnabled()) {
        flags.Set(chip::RendezvousInformationFlag::kBLE);
    }
    char buf[sizeof(s_qrPayload)] = {};
    chip::MutableCharSpan qr(buf, sizeof(buf) - 1);
    CHIP_ERROR err;
    {
        diagMark("matter: qr lock wait");
        BoundedChipLock lock(MATTER_STATUS_LOCK_MS);
        if (!lock.ok()) {
            ++s_lockTimeouts;
            LOGW(TAG_MATTER, "Matter stack busy, QR payload not available yet");
            return String("");
        }
        err = GetQRCode(qr, flags);
    }
    if (err != CHIP_NO_ERROR) {
        LOGE(TAG_MATTER, "QR payload failed: %s", chip::ErrorStr(err));
        return String("");
    }
    buf[qr.size() < sizeof(buf) ? qr.size() : sizeof(buf) - 1] = '\0';
    portENTER_CRITICAL(&s_qrPayloadMux);
    memcpy(s_qrPayload, buf, sizeof(s_qrPayload));
    portEXIT_CRITICAL(&s_qrPayloadMux);
    return String(buf);
}

/* Called by esp_qrcode_generate() on the calling task; copies the modules into s_qrBits. */
static void qrCapture(esp_qrcode_handle_t q) {
    int n = esp_qrcode_get_size(q);
    s_qrSize = 0;
    if (n <= 0 || n > kQrMaxSize) {
        return;
    }
    memset(s_qrBits, 0, sizeof(s_qrBits));
    for (int y = 0; y < n; y++) {
        for (int x = 0; x < n; x++) {
            if (esp_qrcode_get_module(q, x, y)) {
                int i = y * n + x;
                s_qrBits[i >> 3] |= (uint8_t)(1u << (i & 7));
            }
        }
    }
    s_qrSize = n;
}

static bool qrDark(int x, int y) {
    if (x < 0 || y < 0 || x >= s_qrSize || y >= s_qrSize) {
        return false;
    }
    int i = y * s_qrSize + x;
    return (s_qrBits[i >> 3] >> (i & 7)) & 1u;
}

/* Encodes the payload into s_qrBits. Caller holds s_qrMutex. */
static bool qrEncodeLocked() {
    String payload = matterBridgeQrPayload();
    if (payload.length() == 0) {
        return false;
    }
    esp_qrcode_config_t cfg = {};
    cfg.display_func = qrCapture;
    cfg.max_qrcode_version = MATTER_QR_MAX_VERSION;
    cfg.qrcode_ecc_level = ESP_QRCODE_ECC_MED;
    cfg.user_data = nullptr;
    s_qrSize = 0;
    esp_err_t err = esp_qrcode_generate(&cfg, payload.c_str());
    if (err != ESP_OK || s_qrSize == 0) {
        LOGE(TAG_MATTER, "QR encode failed: %s", esp_err_to_name(err));
        return false;
    }
    return true;
}

static bool qrLock() {
    if (!s_qrMutex) {
        return false;
    }
    return xSemaphoreTake(s_qrMutex, pdMS_TO_TICKS(2000)) == pdTRUE;
}

bool matterBridgeQrSvg(String &svg) {
    if (!s_matterStarted || !qrLock()) {
        return false;
    }
    bool ok = qrEncodeLocked();
    if (ok) {
        const int b = MATTER_QR_BORDER;
        const int w = s_qrSize + 2 * b;
        svg = "";
        svg.reserve(1024 + (size_t)s_qrSize * 64);
        /* xmlns is the SVG namespace name required by browsers; it is never fetched. */
        svg += "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 ";
        svg += w;
        svg += ' ';
        svg += w;
        svg += "\" shape-rendering=\"crispEdges\"><rect width=\"";
        svg += w;
        svg += "\" height=\"";
        svg += w;
        svg += "\" fill=\"#fff\"/><path fill=\"#000\" d=\"";
        for (int y = 0; y < s_qrSize; y++) {
            int x = 0;
            while (x < s_qrSize) {
                if (!qrDark(x, y)) {
                    x++;
                    continue;
                }
                int run = 1;
                while (x + run < s_qrSize && qrDark(x + run, y)) {
                    run++;
                }
                svg += 'M';
                svg += x + b;
                svg += ' ';
                svg += y + b;
                svg += 'h';
                svg += run;
                svg += "v1h-";
                svg += run;
                svg += 'z';
                x += run;
            }
        }
        svg += "\"/></svg>";
    }
    xSemaphoreGive(s_qrMutex);
    return ok;
}

bool matterBridgeQrPrint(Print &out, bool invert) {
    if (!s_matterStarted || !qrLock()) {
        return false;
    }
    bool ok = qrEncodeLocked();
    if (ok) {
        /* Light modules are drawn in reverse video so the code scans on a dark terminal;
         * "invert" swaps that for terminals with a light background. */
        static const char kRev[] = "\x1b[7m";
        static const char kOff[] = "\x1b[0m";
        const int b = MATTER_QR_TERM_BORDER;
        for (int y = -b; y < s_qrSize + b; y++) {
            bool rev = false;
            for (int x = -b; x < s_qrSize + b; x++) {
                bool lit = qrDark(x, y) == invert;
                if (lit != rev) {
                    out.print(lit ? kRev : kOff);
                    rev = lit;
                }
                out.print("  ");
            }
            out.print(kOff);
            out.print("\r\n");
        }
    }
    xSemaphoreGive(s_qrMutex);
    return ok;
}

String matterBridgeStatusText() {
    if (!s_matterStarted) {
        return "not running";
    }
    MatterState st;
    bool fresh = readState(st);
    String s = st.fabrics > 0 ? "paired" : "not paired";
    s += ", controllers " + String(st.fabrics);
    s += st.online ? ", online" : ", no controller session";
    s += st.window ? ", pairing window OPEN" : "";
    s += ", type " + String(typeName());
    if (!fresh) {
        s += " (Matter busy, last known values)";
    }
    return s;
}

String matterBridgeStatusJson() {
    String j = "{\"running\":" + String(s_matterStarted ? "true" : "false");
    if (s_matterStarted) {
        MatterState st;
        bool fresh = readState(st);
        j += ",\"paired\":" + String(st.fabrics > 0 ? "true" : "false");
        j += ",\"controllers\":" + String(st.fabrics);
        j += ",\"online\":" + String(st.online ? "true" : "false");
        j += ",\"window_open\":" + String(st.window ? "true" : "false");
        j += ",\"fresh\":" + String(fresh ? "true" : "false");
        j += ",\"lock_timeouts\":" + String(s_lockTimeouts.load());
        j += ",\"code\":" + jsonString(Matter.getManualPairingCode().c_str());
        j += ",\"qr_payload\":" + jsonString(matterBridgeQrPayload().c_str());
        j += ",\"type\":" + jsonString(typeName());
        j += ",\"faults_on\":" + String(settingsGetBool(S_MATTER_FAULTS) ? "true" : "false");
        j += ",\"door_faults\":[";
        for (uint8_t d = 0; d < s_doors; d++) {
            int32_t rep = s_safetyReady[d] ? s_reportedFaults[d].load() : -1;
            j += d ? "," : "";
            j += "{\"reported\":" + String(rep) + ",\"test\":" + String(s_testFaults[d].load());
            if (s_type == MATTER_TYPE_CLOSURE) {
                bool up = s_closure[d].started();
                j += ",\"closure_errors\":" + String(up ? (int)s_closure[d].reportedErrors() : -1);
                j += ",\"closure_state\":" + jsonString(up ? matterClosureMainText(s_closure[d].reportedMain()) : "");
            }
            j += "}";
        }
        j += ']';
        j += ",\"door_alerts\":[";
        for (uint8_t d = 0; d < s_doors; d++) {
            bool ready = s_alertReady[d][AK_OPEN] || s_alertReady[d][AK_PART];
            j += d ? "," : "";
            j += "{\"sensors\":" + String(ready ? "true" : "false") + ",\"open\":" +
                 String((s_reportedAlerts[d].load() & DFR_OPEN_LONG) ? "true" : "false") + ",\"part\":" +
                 String((s_reportedAlerts[d].load() & DFR_STOPPED_LONG) ? "true" : "false") + ",\"test\":" +
                 String(s_testAlerts[d].load()) + "}";
        }
        j += ']';
    }
    j += '}';
    return j;
}

String matterBridgeFaultText(uint16_t bits) {
    static const struct {
        uint16_t bit;
        const char *text;
    } kText[] = {{DF_BIT_OBSTACLE, "obstacle detected"},
                 {DF_BIT_POSITION, "position failure"},
                 {DF_BIT_JAMMED, "motor jammed"},
                 {DF_BIT_COMM, "failed communication"}};
    String t;
    for (size_t i = 0; i < sizeof(kText) / sizeof(kText[0]); i++) {
        if (bits & kText[i].bit) {
            t += t.length() ? ", " : "";
            t += kText[i].text;
        }
    }
    return t.length() ? t : String("none");
}

bool matterBridgeSetTestFault(uint8_t door, uint16_t bits, bool add, String &msg) {
    if (!s_matterStarted || door >= s_doors) {
        msg = "error: Matter is not running or no such door";
        return false;
    }
    bool closure = s_type == MATTER_TYPE_CLOSURE && s_closure[door].started();
    if (!closure && (s_type != MATTER_TYPE_COVERING || !s_safetyReady[door])) {
        msg = "error: faults need matter.type covering or closure";
        return false;
    }
    uint16_t now = add ? (uint16_t)((s_testFaults[door].load() | bits) & DF_BITS_ALL) : (uint16_t)(bits & DF_BITS_ALL);
    s_testFaults[door] = now;
    doorsNotifyChanged(door);
    LOGI(TAG_MATTER, "door %u: test fault set to 0x%04X (%s)", (unsigned)(door + 1), (unsigned)now, matterBridgeFaultText(now).c_str());
    msg = "door " + String(door + 1) + " test faults: " + matterBridgeFaultText(now);
    if (closure) {
        msg += " (closure errors: " + matterClosureErrorText(cmErrorsFromBits(now)) + ")";
    }
    if (!settingsGetBool(S_MATTER_FAULTS)) {
        msg += " (not sent: matter.faults is off, turn it on with: set matter.faults on)";
    }
    return true;
}

bool matterBridgeSetTestAlert(uint8_t door, int kind, String &msg) {
    if (!s_matterStarted || door >= s_doors) {
        msg = "error: Matter is not running or no such door";
        return false;
    }
    if (!s_alertReady[door][AK_OPEN] && !s_alertReady[door][AK_PART]) {
        msg = "error: alert sensors are off (set matter.alert_sensors on, then restart)";
        return false;
    }
    uint8_t now = 0;
    if (kind >= 0 && kind < AK_COUNT) {
        now = (uint8_t)(s_testAlerts[door].load() | kAlertReason[kind]);
    }
    s_testAlerts[door] = now;
    doorsNotifyChanged(door);
    LOGI(TAG_MATTER, "door %u: test alert set to %s", (unsigned)(door + 1), matterBridgeAlertText(now).c_str());
    msg = "door " + String(door + 1) + " test alerts: " + matterBridgeAlertText(now);
    return true;
}

String matterBridgeAlertText(uint8_t reasons) {
    String t;
    for (uint8_t k = 0; k < AK_COUNT; k++) {
        if (reasons & kAlertReason[k]) {
            t += t.length() ? ", " : "";
            t += kAlertName[k];
        }
    }
    return t.length() ? t : String("none");
}

String matterBridgeAlertStatus(uint8_t door) {
    if (door >= s_doors || (!s_alertReady[door][AK_OPEN] && !s_alertReady[door][AK_PART])) {
        return "sensors off";
    }
    return "showing " + matterBridgeAlertText(s_reportedAlerts[door].load()) + ", test " +
           matterBridgeAlertText(s_testAlerts[door].load());
}

int matterBridgeParseAlert(const char *word) {
    for (uint8_t k = 0; k < AK_COUNT; k++) {
        if (!strcasecmp(word, kAlertWord[k])) {
            return k;
        }
    }
    return -1;
}

String matterBridgeFaultStatus(uint8_t door) {
    if (door < s_doors && s_type == MATTER_TYPE_CLOSURE && s_closure[door].started()) {
        String t = "closure " + String(matterClosureMainText(s_closure[door].reportedMain())) + ", errors " +
                   matterClosureErrorText(s_closure[door].reportedErrors());
        t += ", test " + matterBridgeFaultText(s_testFaults[door].load());
        t += settingsGetBool(S_MATTER_FAULTS) ? "" : " (matter.faults off)";
        return t;
    }
    if (door >= s_doors || !s_safetyReady[door]) {
        return "not available";
    }
    int32_t rep = s_reportedFaults[door].load();
    uint16_t test = s_testFaults[door].load();
    String t = "reported " + (rep < 0 ? String("unknown") : matterBridgeFaultText((uint16_t)rep));
    t += ", test " + matterBridgeFaultText(test);
    t += settingsGetBool(S_MATTER_FAULTS) ? "" : " (matter.faults off)";
    return t;
}

void matterBridgeLoop() {
    static uint32_t lastCheckMs;
    if (!s_matterStarted) {
        return;
    }
    uint32_t now = millis();
    if (!s_fabricEmptyPending && now - lastCheckMs < 60000UL) {
        return;
    }
    lastCheckMs = now;
    bool removed = s_fabricEmptyPending;
    s_fabricEmptyPending = false;
    /* An unpaired unit on the ceiling must always stay pairable: reopen the window when it times out. */
    if (matterBridgeFabricCount() == 0 && !windowOpen()) {
        String msg;
        matterBridgeOpenWindow(MATTER_WINDOW_DEFAULT_S, msg);
        LOGI(TAG_MATTER, "%s: %s", removed ? "no controllers left" : "not paired", msg.c_str());
    }
}

/* ================================================================================================
 * mqtt
 * ================================================================================================ */
/*
 * mqtt - MQTT 3.1.1 client (OASIS standard, plain TCP) with Home Assistant discovery.
 *
 * Client behaviour (MQTT 3.1.1):
 * - CONNECT with clean session, keep alive MQTT_KEEPALIVE_S, client ID "gdo-<device id>",
 *   optional user name / password, and a retained last will "<base>/status" = "offline".
 * - Everything this controller publishes is QoS 0; states and discovery are retained.
 * - SUBSCRIBE to the command topics at QoS 1. Incoming QoS 1 messages are acknowledged
 *   (PUBACK); QoS 2 is handled too (PUBREC / PUBREL / PUBCOMP) in case a broker sends it.
 * - PINGREQ when nothing was sent for the keep alive time; no PINGRESP in time = reconnect.
 * - Reconnects with back-off (MQTT_BACKOFF_MIN_MS doubling to MQTT_BACKOFF_MAX_MS).
 *
 * Topics (<base> = mqtt.topic, or the hostname when empty):
 *   <base>/status                    online / offline (last will)          retained
 *   <base>/doorN/available           online / offline (opener link)        retained
 *   <base>/doorN/state               open closing closed opening stopped None
 *   <base>/doorN/position            0..100, 100 = fully open (when travel times are known)
 *   <base>/doorN/light               ON / OFF
 *   <base>/doorN/lock                LOCKED / UNLOCKED (opener remote lockout)
 *   <base>/doorN/obstruction         ON / OFF
 *   <base>/doorN/motion              ON / OFF
 *   <base>/doorN/openings            opening counter from the opener
 *   <base>/rssi                      Wi-Fi signal in dBm
 *   commands: <base>/doorN/set (OPEN CLOSE STOP TOGGLE), <base>/doorN/set_position (0..100),
 *             <base>/doorN/light/set (ON OFF TOGGLE), <base>/doorN/lock/set (LOCK UNLOCK),
 *             <base>/restart (PRESS)
 * Commands go through the door task like every other source, so the pre-close light warning
 * applies. Retained command messages are ignored: a stale retained OPEN on the broker must
 * never open a door after a reconnect. mqtt.control off makes MQTT report-only.
 * Home Assistant: discovery under <mqtt.disc_prefix>/<component>/gdo_<id>/<object>/config,
 * republished when Home Assistant announces "online" on <mqtt.disc_prefix>/status.
 */

static const char *TAG_MQTT = "mqtt";

/* MQTT 3.1.1 control packet types (high nibble of the first byte) */
#define MQ_CONNECT     0x10
#define MQ_CONNACK     0x20
#define MQ_PUBLISH     0x30
#define MQ_PUBACK      0x40
#define MQ_PUBREC      0x50
#define MQ_PUBREL      0x60
#define MQ_PUBCOMP     0x70
#define MQ_SUBSCRIBE   0x80
#define MQ_SUBACK      0x90
#define MQ_PINGREQ     0xC0
#define MQ_PINGRESP    0xD0
#define MQ_DISCONNECT  0xE0

/* task notification bits */
#define MB_DOOR0     0x01u
#define MB_DOOR1     0x02u
#define MB_SETTINGS  0x10u   /* connection settings changed: reconnect */
#define MB_DISCOVERY 0x20u   /* discovery settings changed: publish / remove */
#define MB_REPUBLISH 0x40u

enum MqState : uint8_t { MQS_OFF = 0, MQS_WAIT_WIFI, MQS_CONNECTING, MQS_CONNECTED, MQS_BACKOFF };

struct DoorPub {               /* last published values, to send only changes */
    bool valid;
    bool available;
    uint8_t door;
    int8_t position;           /* -1 unknown */
    uint8_t light;
    uint8_t lock;
    uint8_t obstruction;
    uint8_t motion;
    uint16_t openings;
};

static TaskHandle_t s_mqttTask;
static bool s_startFailLogged;
static int s_sock = -1;
static std::atomic<uint8_t> s_mqttState{MQS_OFF};
static String s_base;          /* topic prefix in use for the current connection */
static String s_mqttHost;
static uint16_t s_port;
static portMUX_TYPE s_errMux = portMUX_INITIALIZER_UNLOCKED;
static char s_err[MQTT_ERROR_MAX];        /* last error, read by status calls from other tasks */
static uint32_t s_connectedSinceMs;
static uint32_t s_backoffMs = MQTT_BACKOFF_MIN_MS;
static uint32_t s_nextAttemptMs;
static uint32_t s_lastSendMs;
static uint32_t s_pingSentMs;   /* 0 = no PINGRESP outstanding */
static uint16_t s_packetId;
static uint16_t s_qos2Pending;  /* packet id of a QoS 2 message waiting for PUBREL, 0 = none */
static DoorPub s_pub[DOOR_MAX_COUNT];
static int32_t s_lastRssi;
static uint32_t s_lastRssiMs;
static uint32_t s_lastPollMs;
static bool s_discoveryWasOn;
static std::atomic<uint32_t> s_published{0};
static std::atomic<uint32_t> s_received{0};
static std::atomic<uint32_t> s_connects{0};

/* Buffers come from the heap on the first connection (static DRAM is full) and are kept. */
static uint8_t *s_rx;
static uint8_t *s_tx;
static size_t s_rxLen;
static size_t s_skip;           /* bytes of an oversized packet still to discard */

static void setError(const String &e) {
    portENTER_CRITICAL(&s_errMux);
    strlcpy(s_err, e.c_str(), sizeof(s_err));
    portEXIT_CRITICAL(&s_errMux);
}

static String getError() {
    char copy[MQTT_ERROR_MAX];
    portENTER_CRITICAL(&s_errMux);
    memcpy(copy, s_err, sizeof(copy));
    portEXIT_CRITICAL(&s_errMux);
    copy[sizeof(copy) - 1] = '\0';
    return String(copy);
}

/* ---------------------------------------------------------------- socket helpers */

static void closeSocket() {
    if (s_sock >= 0) {
        lwip_close(s_sock);
        s_sock = -1;
    }
    s_rxLen = 0;
    s_skip = 0;
    s_pingSentMs = 0;
    s_qos2Pending = 0;
}

static bool sendAll(const uint8_t *data, size_t len) {
    while (len > 0) {
        int n = lwip_send(s_sock, data, len, 0);
        if (n <= 0) {
            setError("send failed (errno " + String(errno) + ")");
            return false;
        }
        data += n;
        len -= (size_t)n;
    }
    s_lastSendMs = millis();
    return true;
}

/* Remaining Length encoding (MQTT 3.1.1 section 2.2.3). Returns bytes written (1..4). */
static size_t encodeRemLen(uint8_t *out, size_t value) {
    size_t i = 0;
    do {
        uint8_t b = value % 128;
        value /= 128;
        if (value > 0) {
            b |= 0x80;
        }
        out[i++] = b;
    } while (value > 0 && i < 4);
    return i;
}

static size_t putStr(uint8_t *out, const char *s, size_t len) {
    out[0] = (uint8_t)(len >> 8);
    out[1] = (uint8_t)(len & 0xFF);
    memcpy(out + 2, s, len);
    return len + 2;
}

static uint16_t nextPacketId() {
    if (++s_packetId == 0) {
        s_packetId = 1; /* packet identifier 0 is not allowed */
    }
    return s_packetId;
}

static bool sendSimple(uint8_t type, uint16_t id) {
    uint8_t p[4] = {type, 2, (uint8_t)(id >> 8), (uint8_t)(id & 0xFF)};
    return sendAll(p, sizeof(p));
}

static bool publishRaw(const String &topic, const char *payload, size_t plen, bool retain) {
    if (s_sock < 0) {
        return false;
    }
    size_t rem = 2 + topic.length() + plen;
    if (1 + 4 + rem > MQTT_TX_BUF || topic.length() > 0xFFFF) {
        LOGE(TAG_MQTT, "message for %s too large (%u bytes)", topic.c_str(), (unsigned)rem);
        return false;
    }
    size_t i = 0;
    s_tx[i++] = MQ_PUBLISH | (retain ? 0x01 : 0x00);
    i += encodeRemLen(s_tx + i, rem);
    i += putStr(s_tx + i, topic.c_str(), topic.length());
    memcpy(s_tx + i, payload, plen);
    i += plen;
    if (!sendAll(s_tx, i)) {
        return false;
    }
    s_published++;
    return true;
}

static bool publish(const String &topic, const String &payload, bool retain = true) {
    return publishRaw(topic, payload.c_str(), payload.length(), retain);
}

/* ---------------------------------------------------------------- topics */

static String deviceNode() { return "gdo_" + deviceIdHex(); }
static String doorTopic(uint8_t d, const char *leaf) { return s_base + "/door" + String(d + 1) + "/" + leaf; }
static String discPrefix() { return settingsGetString(S_MQTT_DISC_PREFIX); }

static String configTopic(const char *component, const String &object) {
    return discPrefix() + "/" + component + "/" + deviceNode() + "/" + object + "/config";
}

/* ---------------------------------------------------------------- discovery */

static void jsonKey(String &j, const char *key, const String &value) {
    j += ",\"";
    j += key;
    j += "\":";
    jsonAppendEscaped(j, value.c_str());
}

static String deviceBlock() {
    String j = "\"device\":{\"identifiers\":[";
    jsonAppendEscaped(j, deviceNode().c_str());
    j += "]";
    jsonKey(j, "name", settingsGetString(S_DEVICE_NAME));
    jsonKey(j, "manufacturer", settingsGetString(S_MATTER_VENDOR));
    jsonKey(j, "model", FW_PRODUCT_NAME);
    jsonKey(j, "sw_version", FW_VERSION_STRING);
    if (wifiStaConnected()) {
        jsonKey(j, "configuration_url", "http://" + WiFi.localIP().toString() + "/");
    }
    j += "}";
    return j;
}

/* Home Assistant entity ids allow lower case letters, digits and underscore. */
static String entitySlug(const String &text) {
    String out;
    out.reserve(text.length());
    for (size_t i = 0; i < text.length(); i++) {
        char c = (char)tolower((unsigned char)text[i]);
        out += (isalnum((unsigned char)c) ? c : '_');
    }
    return out;
}

/* Common part of every entity: name, unique id, suggested entity id, availability, device.
 * default_entity_id replaces the deprecated object_id (Home Assistant 2025.10). */
static String entityStart(const char *component, const String &name, const String &object, int door) {
    String j = "{";
    j += "\"name\":";
    jsonAppendEscaped(j, name.c_str());
    jsonKey(j, "unique_id", deviceNode() + "_" + object);
    jsonKey(j, "default_entity_id", String(component) + "." + entitySlug(settingsGetString(S_HOSTNAME)) + "_" + object);
    j += ",\"availability\":[{\"topic\":";
    jsonAppendEscaped(j, (s_base + "/status").c_str());
    j += "}";
    if (door >= 0) {
        j += ",{\"topic\":";
        jsonAppendEscaped(j, doorTopic((uint8_t)door, "available").c_str());
        j += "}";
    }
    j += "],\"availability_mode\":\"all\",";
    j += deviceBlock();
    return j;
}

static const char *const kDoorObjects[] = {"cover", "light", "lock", "obstruction", "motion", "openings"};
static const char *const kDoorComponents[] = {"cover", "light", "lock", "binary_sensor", "binary_sensor", "sensor"};
#define DOOR_ENTITY_COUNT 6

static bool publishDoorDiscovery(uint8_t d) {
    DoorSnapshot s;
    doorsSnapshot(d, s);
    String dn = String(s.name);
    String obj = "door" + String(d + 1) + "_";
    bool ok = true;
    bool control = settingsGetBool(S_MQTT_CONTROL);

    String j = entityStart("cover", dn, obj + "cover", d);
    j += ",\"device_class\":\"garage\"";
    jsonKey(j, "state_topic", doorTopic(d, "state"));
    j += ",\"state_open\":\"open\",\"state_opening\":\"opening\",\"state_closed\":\"closed\","
         "\"state_closing\":\"closing\",\"state_stopped\":\"stopped\"";
    jsonKey(j, "position_topic", doorTopic(d, "position"));
    j += ",\"position_open\":100,\"position_closed\":0";
    if (control) {
        jsonKey(j, "command_topic", doorTopic(d, "set"));
        j += ",\"payload_open\":\"OPEN\",\"payload_close\":\"CLOSE\",\"payload_stop\":\"STOP\"";
        jsonKey(j, "set_position_topic", doorTopic(d, "set_position"));
        j += ",\"qos\":1";
    }
    j += ",\"optimistic\":false}";
    ok &= publish(configTopic("cover", obj + "cover"), j);

    j = entityStart("light", dn + " light", obj + "light", d);
    jsonKey(j, "state_topic", doorTopic(d, "light"));
    if (control) {
        jsonKey(j, "command_topic", doorTopic(d, "light/set"));
        j += ",\"qos\":1";
    }
    j += ",\"payload_on\":\"ON\",\"payload_off\":\"OFF\",\"optimistic\":false}";
    ok &= publish(configTopic("light", obj + "light"), j);

    j = entityStart("lock", dn + " lock remotes", obj + "lock", d);
    jsonKey(j, "state_topic", doorTopic(d, "lock"));
    if (control) {
        jsonKey(j, "command_topic", doorTopic(d, "lock/set"));
        j += ",\"qos\":1";
    }
    j += ",\"payload_lock\":\"LOCK\",\"payload_unlock\":\"UNLOCK\",\"state_locked\":\"LOCKED\","
         "\"state_unlocked\":\"UNLOCKED\",\"optimistic\":false,\"icon\":\"mdi:remote-off\"}";
    ok &= publish(configTopic("lock", obj + "lock"), j);

    j = entityStart("binary_sensor", dn + " obstruction", obj + "obstruction", d);
    jsonKey(j, "state_topic", doorTopic(d, "obstruction"));
    j += ",\"device_class\":\"problem\",\"payload_on\":\"ON\",\"payload_off\":\"OFF\"}";
    ok &= publish(configTopic("binary_sensor", obj + "obstruction"), j);

    j = entityStart("binary_sensor", dn + " motion", obj + "motion", d);
    jsonKey(j, "state_topic", doorTopic(d, "motion"));
    j += ",\"device_class\":\"motion\",\"payload_on\":\"ON\",\"payload_off\":\"OFF\"}";
    ok &= publish(configTopic("binary_sensor", obj + "motion"), j);

    j = entityStart("sensor", dn + " openings", obj + "openings", d);
    jsonKey(j, "state_topic", doorTopic(d, "openings"));
    j += ",\"state_class\":\"total_increasing\",\"icon\":\"mdi:counter\",\"entity_category\":\"diagnostic\"}";
    ok &= publish(configTopic("sensor", obj + "openings"), j);
    return ok;
}

static bool removeDoorDiscovery(uint8_t d) {
    bool ok = true;
    String obj = "door" + String(d + 1) + "_";
    for (int i = 0; i < DOOR_ENTITY_COUNT; i++) {
        ok &= publishRaw(configTopic(kDoorComponents[i], obj + kDoorObjects[i]), "", 0, true);
    }
    return ok;
}

static bool publishDeviceDiscovery() {
    String j = entityStart("sensor", "Wi-Fi signal", "rssi", -1);
    jsonKey(j, "state_topic", s_base + "/rssi");
    j += ",\"device_class\":\"signal_strength\",\"unit_of_measurement\":\"dBm\",\"state_class\":\"measurement\","
         "\"entity_category\":\"diagnostic\"}";
    bool ok = publish(configTopic("sensor", "rssi"), j);
    if (settingsGetBool(S_MQTT_CONTROL)) {
        j = entityStart("button", "Restart", "restart", -1);
        jsonKey(j, "command_topic", s_base + "/restart");
        j += ",\"payload_press\":\"PRESS\",\"device_class\":\"restart\",\"entity_category\":\"config\",\"qos\":1}";
        ok &= publish(configTopic("button", "restart"), j);
    } else {
        ok &= publishRaw(configTopic("button", "restart"), "", 0, true);
    }
    return ok;
}

static bool removeDeviceDiscovery() {
    bool ok = publishRaw(configTopic("sensor", "rssi"), "", 0, true);
    ok &= publishRaw(configTopic("button", "restart"), "", 0, true);
    return ok;
}

static bool publishDiscovery() {
    bool on = settingsGetBool(S_MQTT_DISCOVERY);
    bool ok = true;
    for (uint8_t d = 0; d < DOOR_MAX_COUNT; d++) {
        if (on && d < doorsCount()) {
            ok &= publishDoorDiscovery(d);
        } else {
            ok &= removeDoorDiscovery(d);
        }
    }
    ok &= on ? publishDeviceDiscovery() : removeDeviceDiscovery();
    s_discoveryWasOn = on;
    return ok;
}

/* ---------------------------------------------------------------- states */

static const char *doorStateText(gdo_door_state_t st) {
    switch (st) {
    case GDO_DOOR_STATE_OPEN: return "open";
    case GDO_DOOR_STATE_CLOSED: return "closed";
    case GDO_DOOR_STATE_OPENING: return "opening";
    case GDO_DOOR_STATE_CLOSING: return "closing";
    case GDO_DOOR_STATE_STOPPED: return "stopped";
    default: return "None"; /* Home Assistant: unknown state */
    }
}

static int8_t mqttOpenPercent(const gdo_status_t &st) {
    if (st.door_position < 0 || st.door_position > 10000) {
        return -1;
    }
    return (int8_t)(100 - (st.door_position + 50) / 100);
}

/* Publishes what changed since the last time (everything when force). */
static bool publishDoorState(uint8_t d, bool force) {
    DoorSnapshot s;
    if (!doorsSnapshot(d, s) || !s.present) {
        return true;
    }
    DoorPub &p = s_pub[d];
    bool running = s.started;
    bool avail = running && s.status.synced;
    bool ok = true;
    if (force || !p.valid || p.available != avail) {
        ok &= publish(doorTopic(d, "available"), avail ? "online" : "offline");
        p.available = avail;
    }
    if (!running) {
        p.valid = ok;
        return ok;
    }
    const gdo_status_t &st = s.status;
    if (force || !p.valid || p.door != (uint8_t)st.door) {
        ok &= publish(doorTopic(d, "state"), doorStateText(st.door));
        p.door = (uint8_t)st.door;
    }
    int8_t pos = mqttOpenPercent(st);
    if (pos >= 0 && (force || !p.valid || p.position != pos)) {
        ok &= publish(doorTopic(d, "position"), String(pos));
    }
    p.position = pos;
    if (st.light < GDO_LIGHT_STATE_MAX && (force || !p.valid || p.light != (uint8_t)st.light)) {
        ok &= publish(doorTopic(d, "light"), st.light == GDO_LIGHT_STATE_ON ? "ON" : "OFF");
        p.light = (uint8_t)st.light;
    }
    if (st.lock < GDO_LOCK_STATE_MAX && (force || !p.valid || p.lock != (uint8_t)st.lock)) {
        ok &= publish(doorTopic(d, "lock"), st.lock == GDO_LOCK_STATE_LOCKED ? "LOCKED" : "UNLOCKED");
        p.lock = (uint8_t)st.lock;
    }
    if (st.obstruction < GDO_OBSTRUCTION_STATE_MAX && (force || !p.valid || p.obstruction != (uint8_t)st.obstruction)) {
        ok &= publish(doorTopic(d, "obstruction"), st.obstruction == GDO_OBSTRUCTION_STATE_OBSTRUCTED ? "ON" : "OFF");
        p.obstruction = (uint8_t)st.obstruction;
    }
    if (st.motion < GDO_MOTION_STATE_MAX && (force || !p.valid || p.motion != (uint8_t)st.motion)) {
        ok &= publish(doorTopic(d, "motion"), st.motion == GDO_MOTION_STATE_DETECTED ? "ON" : "OFF");
        p.motion = (uint8_t)st.motion;
    }
    if (force || !p.valid || p.openings != st.openings) {
        ok &= publish(doorTopic(d, "openings"), String(st.openings));
        p.openings = st.openings;
    }
    p.valid = ok;
    return ok;
}

static bool publishRssi(bool force) {
    int32_t rssi = WiFi.RSSI();
    uint32_t now = millis();
    if (!force && (now - s_lastRssiMs < MQTT_RSSI_PERIOD_MS || abs(rssi - s_lastRssi) < MQTT_RSSI_MIN_CHANGE)) {
        return true;
    }
    s_lastRssi = rssi;
    s_lastRssiMs = now;
    return publish(s_base + "/rssi", String(rssi));
}

static bool publishAll() {
    bool ok = publish(s_base + "/status", "online");
    ok &= publishDiscovery();
    for (uint8_t d = 0; d < doorsCount(); d++) {
        s_pub[d].valid = false;
        ok &= publishDoorState(d, true);
    }
    ok &= publishRssi(true);
    return ok;
}

/* ---------------------------------------------------------------- incoming */

static bool payloadIs(const uint8_t *p, size_t n, const char *word) {
    size_t w = strlen(word);
    return n == w && strncasecmp((const char *)p, word, w) == 0;
}

static void runCommand(uint8_t d, DoorCmd cmd, uint32_t arg, const String &topic) {
    String err;
    bool lockRejected = false;
    if (doorsCommand(d, cmd, arg, SRC_MQTT, err, &lockRejected)) {
        LOGI(TAG_MQTT, "door %u: %s from MQTT", (unsigned)(d + 1), doorsCmdName(cmd));
    } else if (!lockRejected) {
        LOGW(TAG_MQTT, "door %u: %s from MQTT refused: %s", (unsigned)(d + 1), doorsCmdName(cmd), err.c_str());
    }
    (void)topic;
}

/* Parses "<base>/doorN/<rest>"; returns door index or -1. */
static int doorFromTopic(const String &topic, String &rest) {
    String prefix = s_base + "/door";
    if (!topic.startsWith(prefix) || topic.length() < prefix.length() + 3) {
        return -1;
    }
    char c = topic[prefix.length()];
    if (c < '1' || c > '0' + DOOR_MAX_COUNT || topic[prefix.length() + 1] != '/') {
        return -1;
    }
    rest = topic.substring(prefix.length() + 2);
    return c - '1';
}

static void handleMessage(const String &topic, const uint8_t *payload, size_t plen, bool retained) {
    s_received++;
    if (topic == discPrefix() + "/status") {
        if (payloadIs(payload, plen, "online") && settingsGetBool(S_MQTT_DISCOVERY)) {
            LOGI(TAG_MQTT, "Home Assistant is online, sending discovery");
            xTaskNotify(s_mqttTask, MB_REPUBLISH, eSetBits);
        }
        return;
    }
    if (retained) {
        LOGW(TAG_MQTT, "ignored retained command on %s (clear the retained message on the broker)", topic.c_str());
        return;
    }
    if (!settingsGetBool(S_MQTT_CONTROL)) {
        LOGW(TAG_MQTT, "command on %s ignored, mqtt.control is off", topic.c_str());
        return;
    }
    if (topic == s_base + "/restart") {
        if (payloadIs(payload, plen, "PRESS")) {
            LOGW(TAG_MQTT, "restart requested over MQTT");
            healthScheduleReboot(MQTT_RESTART_DELAY_MS, "MQTT restart");
        }
        return;
    }
    String rest;
    int d = doorFromTopic(topic, rest);
    if (d < 0 || d >= doorsCount()) {
        LOGW(TAG_MQTT, "command for unknown topic %s", topic.c_str());
        return;
    }
    if (rest == "set") {
        if (payloadIs(payload, plen, "OPEN")) {
            runCommand(d, DC_OPEN, 0, topic);
        } else if (payloadIs(payload, plen, "CLOSE")) {
            runCommand(d, DC_CLOSE, 0, topic);
        } else if (payloadIs(payload, plen, "STOP")) {
            runCommand(d, DC_STOP, 0, topic);
        } else if (payloadIs(payload, plen, "TOGGLE")) {
            runCommand(d, DC_TOGGLE, 0, topic);
        } else {
            LOGW(TAG_MQTT, "%s: expected OPEN, CLOSE, STOP or TOGGLE", topic.c_str());
        }
    } else if (rest == "set_position") {
        char buf[8];
        size_t n = plen < sizeof(buf) - 1 ? plen : sizeof(buf) - 1;
        memcpy(buf, payload, n);
        buf[n] = '\0';
        char *end = nullptr;
        long v = strtol(buf, &end, 10);
        if (plen == 0 || plen >= sizeof(buf) || !end || *end != '\0' || v < 0 || v > 100) {
            LOGW(TAG_MQTT, "%s: expected 0..100", topic.c_str());
            return;
        }
        runCommand(d, DC_MOVE, (uint32_t)(100 - v) * 100UL, topic); /* door API: 0 open, 10000 closed */
    } else if (rest == "light/set") {
        if (payloadIs(payload, plen, "ON")) {
            runCommand(d, DC_LIGHT_ON, 0, topic);
        } else if (payloadIs(payload, plen, "OFF")) {
            runCommand(d, DC_LIGHT_OFF, 0, topic);
        } else if (payloadIs(payload, plen, "TOGGLE")) {
            runCommand(d, DC_LIGHT_TOGGLE, 0, topic);
        } else {
            LOGW(TAG_MQTT, "%s: expected ON, OFF or TOGGLE", topic.c_str());
        }
    } else if (rest == "lock/set") {
        if (payloadIs(payload, plen, "LOCK")) {
            runCommand(d, DC_LOCK, 0, topic);
        } else if (payloadIs(payload, plen, "UNLOCK")) {
            runCommand(d, DC_UNLOCK, 0, topic);
        } else {
            LOGW(TAG_MQTT, "%s: expected LOCK or UNLOCK", topic.c_str());
        }
    } else {
        LOGW(TAG_MQTT, "command for unknown topic %s", topic.c_str());
    }
}

/* Handles one complete packet (or the buffered start of an oversized one). Returns false to drop the link. */
static bool handlePacket(const uint8_t *pkt, size_t hdrLen, size_t remLen, size_t have, bool truncated) {
    uint8_t type = pkt[0] & 0xF0;
    const uint8_t *v = pkt + hdrLen;
    size_t vlen = have - hdrLen; /* bytes of the variable part we hold */
    switch (type) {
    case MQ_PINGRESP:
        s_pingSentMs = 0;
        return true;
    case MQ_SUBACK:
        for (size_t i = 2; i < vlen && i < remLen; i++) {
            if (v[i] == 0x80) {
                LOGW(TAG_MQTT, "broker refused a subscription (filter %u)", (unsigned)(i - 1));
            }
        }
        return true;
    case MQ_PUBACK:
    case MQ_PUBCOMP:
        return true; /* nothing of ours is QoS 1/2 */
    case MQ_PUBREL: {
        if (vlen < 2) {
            setError("malformed PUBREL");
            return false;
        }
        uint16_t id = (uint16_t)((v[0] << 8) | v[1]);
        if (id == s_qos2Pending) {
            s_qos2Pending = 0;
        }
        return sendSimple(MQ_PUBCOMP, id);
    }
    case MQ_PUBLISH: {
        uint8_t qos = (pkt[0] >> 1) & 0x03;
        bool retained = (pkt[0] & 0x01) != 0;
        if (qos == 3 || vlen < 2) {
            setError("malformed PUBLISH");
            return false;
        }
        size_t tlen = ((size_t)v[0] << 8) | v[1];
        size_t need = 2 + tlen + (qos ? 2 : 0);
        if (need > remLen) {
            setError("malformed PUBLISH");
            return false;
        }
        if (need > vlen) {
            /* topic and packet id do not fit the receive buffer: cannot even acknowledge */
            setError("incoming topic too long");
            return false;
        }
        String topic;
        topic.concat((const char *)v + 2, tlen);
        uint16_t id = qos ? (uint16_t)((v[2 + tlen] << 8) | v[3 + tlen]) : 0;
        bool duplicateQos2 = qos == 2 && id == s_qos2Pending;
        if (truncated) {
            LOGW(TAG_MQTT, "ignored a %u byte message on %s (too large)", (unsigned)remLen, topic.c_str());
        } else if (!duplicateQos2) {
            handleMessage(topic, v + need, remLen - need, retained);
        }
        if (qos == 1) {
            return sendSimple(MQ_PUBACK, id);
        }
        if (qos == 2) {
            s_qos2Pending = id;
            return sendSimple(MQ_PUBREC, id);
        }
        return true;
    }
    default:
        setError("unexpected packet type " + String(type >> 4));
        return false;
    }
}

/* Reads what is available and handles complete packets. Returns false to drop the link. */
static bool readAndParse() {
    if (s_skip == 0 && s_rxLen >= MQTT_RX_BUF) {
        setError("receive buffer overflow");
        return false;
    }
    uint8_t discard[128];
    int n;
    if (s_skip > 0) {
        n = lwip_recv(s_sock, discard, s_skip < sizeof(discard) ? s_skip : sizeof(discard), MSG_DONTWAIT);
    } else {
        n = lwip_recv(s_sock, s_rx + s_rxLen, MQTT_RX_BUF - s_rxLen, MSG_DONTWAIT);
    }
    if (n == 0) {
        setError("broker closed the connection");
        return false;
    }
    if (n < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
            return true;
        }
        setError("receive failed (errno " + String(errno) + ")");
        return false;
    }
    if (s_skip > 0) {
        s_skip -= (size_t)n;
        return true;
    }
    s_rxLen += (size_t)n;
    for (;;) {
        if (s_rxLen < 2) {
            return true;
        }
        size_t remLen = 0, mult = 1, i = 1;
        bool complete = false;
        while (i < s_rxLen && i <= 4) {
            uint8_t b = s_rx[i++];
            remLen += (size_t)(b & 0x7F) * mult;
            mult *= 128;
            if (!(b & 0x80)) {
                complete = true;
                break;
            }
        }
        if (!complete) {
            if (i > 4) {
                setError("malformed remaining length");
                return false;
            }
            return true; /* need more header bytes */
        }
        size_t hdrLen = i;
        size_t total = hdrLen + remLen;
        if (total <= MQTT_RX_BUF) {
            if (s_rxLen < total) {
                return true;
            }
            if (!handlePacket(s_rx, hdrLen, remLen, total, false)) {
                return false;
            }
            memmove(s_rx, s_rx + total, s_rxLen - total);
            s_rxLen -= total;
            continue;
        }
        /* Oversized: handle with the buffered start once the buffer is full, discard the rest. */
        if (s_rxLen < MQTT_RX_BUF) {
            return true;
        }
        if (!handlePacket(s_rx, hdrLen, remLen, s_rxLen, true)) {
            return false;
        }
        s_skip = total - s_rxLen;
        s_rxLen = 0;
        return true;
    }
}

/* ---------------------------------------------------------------- connect */

static String clientId() { return "gdo-" + deviceIdHex(); }

static bool openTcp(const String &host, uint16_t port) {
    struct addrinfo hints = {};
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    struct addrinfo *res = nullptr;
    char portTxt[8];
    snprintf(portTxt, sizeof(portTxt), "%u", (unsigned)port);
    int rc = lwip_getaddrinfo(host.c_str(), portTxt, &hints, &res);
    if (rc != 0 || !res) {
        setError("cannot resolve " + host);
        return false;
    }
    struct sockaddr_in addr;
    memcpy(&addr, res->ai_addr, sizeof(addr));
    lwip_freeaddrinfo(res);

    s_sock = lwip_socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (s_sock < 0) {
        setError("no free socket");
        return false;
    }
    int flags = lwip_fcntl(s_sock, F_GETFL, 0);
    lwip_fcntl(s_sock, F_SETFL, flags | O_NONBLOCK);
    rc = lwip_connect(s_sock, (struct sockaddr *)&addr, sizeof(addr));
    if (rc != 0 && errno != EINPROGRESS) {
        setError("connect failed (errno " + String(errno) + ")");
        closeSocket();
        return false;
    }
    if (rc != 0) {
        fd_set wfds;
        FD_ZERO(&wfds);
        FD_SET(s_sock, &wfds);
        struct timeval tv = {MQTT_CONNECT_TIMEOUT_MS / 1000, (MQTT_CONNECT_TIMEOUT_MS % 1000) * 1000};
        rc = lwip_select(s_sock + 1, nullptr, &wfds, nullptr, &tv);
        int soErr = 0;
        socklen_t len = sizeof(soErr);
        if (rc <= 0 || lwip_getsockopt(s_sock, SOL_SOCKET, SO_ERROR, &soErr, &len) != 0 || soErr != 0) {
            setError(rc == 0 ? "connect timed out" : "connect refused (errno " + String(soErr) + ")");
            closeSocket();
            return false;
        }
    }
    lwip_fcntl(s_sock, F_SETFL, flags & ~O_NONBLOCK);
    struct timeval stv = {MQTT_SEND_TIMEOUT_MS / 1000, (MQTT_SEND_TIMEOUT_MS % 1000) * 1000};
    lwip_setsockopt(s_sock, SOL_SOCKET, SO_SNDTIMEO, &stv, sizeof(stv));
    int one = 1;
    lwip_setsockopt(s_sock, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    return true;
}

static bool sendConnect() {
    String id = clientId();
    String will = s_base + "/status";
    String user = settingsGetString(S_MQTT_USER);
    String pass = settingsGetString(S_MQTT_PASS);
    static const char kOffline[] = "offline";
    size_t rem = 10 + 2 + id.length() + 2 + will.length() + 2 + (sizeof(kOffline) - 1);
    if (user.length()) {
        rem += 2 + user.length();
    }
    if (pass.length()) {
        rem += 2 + pass.length();
    }
    if (1 + 4 + rem > MQTT_TX_BUF) {
        setError("CONNECT too large");
        return false;
    }
    size_t i = 0;
    s_tx[i++] = MQ_CONNECT;
    i += encodeRemLen(s_tx + i, rem);
    i += putStr(s_tx + i, "MQTT", 4);
    s_tx[i++] = 4; /* protocol level 3.1.1 */
    uint8_t cf = 0x02 /* clean session */ | 0x04 /* will */ | 0x20 /* will retain */;
    if (user.length()) {
        cf |= 0x80;
    }
    if (pass.length()) {
        cf |= 0x40; /* 3.1.1 allows a password only together with a user name */
    }
    if (pass.length() && !user.length()) {
        setError("mqtt.pass needs mqtt.user (MQTT 3.1.1)");
        return false;
    }
    s_tx[i++] = cf;
    s_tx[i++] = (uint8_t)(MQTT_KEEPALIVE_S >> 8);
    s_tx[i++] = (uint8_t)(MQTT_KEEPALIVE_S & 0xFF);
    i += putStr(s_tx + i, id.c_str(), id.length());
    i += putStr(s_tx + i, will.c_str(), will.length());
    i += putStr(s_tx + i, kOffline, sizeof(kOffline) - 1);
    if (user.length()) {
        i += putStr(s_tx + i, user.c_str(), user.length());
    }
    if (pass.length()) {
        i += putStr(s_tx + i, pass.c_str(), pass.length());
    }
    bool ok = sendAll(s_tx, i);
    memset(s_tx, 0, i); /* do not leave the password in the buffer */
    return ok;
}

static bool waitConnack() {
    uint32_t start = millis();
    uint8_t buf[4];
    size_t have = 0;
    while (have < 4) {
        uint32_t elapsed = millis() - start;
        if (elapsed >= MQTT_CONNACK_TIMEOUT_MS) {
            setError("no answer from broker");
            return false;
        }
        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(s_sock, &rfds);
        uint32_t left = MQTT_CONNACK_TIMEOUT_MS - elapsed;
        struct timeval tv = {(long)(left / 1000), (long)((left % 1000) * 1000)};
        int rc = lwip_select(s_sock + 1, &rfds, nullptr, nullptr, &tv);
        if (rc <= 0) {
            continue;
        }
        int n = lwip_recv(s_sock, buf + have, 4 - have, 0);
        if (n <= 0) {
            setError("broker closed the connection");
            return false;
        }
        have += (size_t)n;
    }
    if (buf[0] != MQ_CONNACK || buf[1] != 2) {
        setError("unexpected answer to CONNECT");
        return false;
    }
    static const char *const kRc[] = {"accepted", "protocol version refused", "client ID refused",
                                      "broker unavailable", "bad user name or password", "not authorized"};
    if (buf[3] != 0) {
        setError(String("broker refused: ") + (buf[3] < 6 ? kRc[buf[3]] : "unknown reason"));
        return false;
    }
    return true;
}

static bool sendSubscribe() {
    const String filters[] = {s_base + "/+/set", s_base + "/+/set_position", s_base + "/+/light/set",
                              s_base + "/+/lock/set", s_base + "/restart", discPrefix() + "/status"};
    size_t rem = 2;
    for (const String &f : filters) {
        rem += 2 + f.length() + 1;
    }
    if (1 + 4 + rem > MQTT_TX_BUF) {
        setError("SUBSCRIBE too large");
        return false;
    }
    size_t i = 0;
    s_tx[i++] = MQ_SUBSCRIBE | 0x02; /* reserved flags 0010 */
    i += encodeRemLen(s_tx + i, rem);
    uint16_t id = nextPacketId();
    s_tx[i++] = (uint8_t)(id >> 8);
    s_tx[i++] = (uint8_t)(id & 0xFF);
    for (const String &f : filters) {
        i += putStr(s_tx + i, f.c_str(), f.length());
        s_tx[i++] = 1; /* QoS 1 */
    }
    return sendAll(s_tx, i);
}

static String baseTopic() {
    String t = settingsGetString(S_MQTT_TOPIC);
    return t.length() ? t : settingsGetString(S_HOSTNAME);
}

static bool connectBroker() {
    if (!s_rx) {
        s_rx = (uint8_t *)malloc(MQTT_RX_BUF);
    }
    if (!s_tx) {
        s_tx = (uint8_t *)malloc(MQTT_TX_BUF);
    }
    if (!s_rx || !s_tx) {
        setError("out of memory");
        return false;
    }
    s_mqttHost = settingsGetString(S_MQTT_HOST);
    s_port = (uint16_t)settingsGetInt(S_MQTT_PORT);
    s_base = baseTopic();
    if (!openTcp(s_mqttHost, s_port)) {
        return false;
    }
    if (!sendConnect() || !waitConnack() || !sendSubscribe()) {
        closeSocket();
        return false;
    }
    s_connectedSinceMs = millis();
    s_connects++;
    memset(s_pub, 0, sizeof(s_pub));
    if (!publishAll()) {
        closeSocket();
        return false;
    }
    return true;
}

/* Graceful stop: tell Home Assistant we are offline, then DISCONNECT (the will is not sent then). */
static void disconnectBroker() {
    if (s_sock < 0) {
        return;
    }
    publish(s_base + "/status", "offline");
    uint8_t p[2] = {MQ_DISCONNECT, 0};
    sendAll(p, 2);
    closeSocket();
}

/* ---------------------------------------------------------------- task */

static bool settingsReady(String &why) {
    if (!settingsGetBool(S_MQTT_ENABLE)) {
        why = "off";
        return false;
    }
    if (settingsGetString(S_MQTT_HOST).length() == 0) {
        why = "mqtt.host is empty";
        return false;
    }
    return true;
}

static void connectionLost() {
    LOGW(TAG_MQTT, "connection to %s lost: %s", s_mqttHost.c_str(), getError().c_str());
    closeSocket();
    s_mqttState = MQS_BACKOFF;
    s_backoffMs = MQTT_BACKOFF_MIN_MS;
    s_nextAttemptMs = millis() + s_backoffMs;
}

static void mqttTask(void *arg) {
    (void)arg;
    for (;;) {
        uint32_t bits = 0;
        uint32_t waitMs = s_mqttState == MQS_CONNECTED ? MQTT_POLL_MS : MQTT_IDLE_POLL_MS;
        if (s_mqttState == MQS_CONNECTED) {
            /* sleep in select so incoming data wakes us; notifications are checked right after */
            fd_set rfds;
            FD_ZERO(&rfds);
            FD_SET(s_sock, &rfds);
            struct timeval tv = {0, (long)(waitMs * 1000)};
            int rc = lwip_select(s_sock + 1, &rfds, nullptr, nullptr, &tv);
            xTaskNotifyWait(0, UINT32_MAX, &bits, 0);
            if (rc > 0 && !readAndParse()) {
                connectionLost();
                continue;
            }
        } else {
            xTaskNotifyWait(0, UINT32_MAX, &bits, pdMS_TO_TICKS(waitMs));
        }
        uint32_t now = millis();
        String why;
        bool wanted = settingsReady(why);

        if (bits & MB_SETTINGS) {
            if (s_mqttState == MQS_CONNECTED) {
                disconnectBroker();
                if (wanted) {
                    LOGI(TAG_MQTT, "settings changed, reconnecting");
                } else {
                    LOGI(TAG_MQTT, "stopped (%s)", why.c_str());
                }
            } else {
                closeSocket();
            }
            s_mqttState = MQS_OFF;
            s_backoffMs = MQTT_BACKOFF_MIN_MS;
            s_nextAttemptMs = now;
        }
        if (!wanted) {
            if (s_mqttState != MQS_OFF) {
                disconnectBroker();
                LOGI(TAG_MQTT, "stopped (%s)", why.c_str());
            }
            s_mqttState = MQS_OFF;
            setError("");
            continue;
        }
        if (!wifiStaConnected()) {
            if (s_mqttState == MQS_CONNECTED) {
                setError("Wi-Fi lost");
                closeSocket();
            }
            s_mqttState = MQS_WAIT_WIFI;
            continue;
        }
        if (s_mqttState != MQS_CONNECTED) {
            if (s_mqttState == MQS_BACKOFF && (int32_t)(now - s_nextAttemptMs) < 0) {
                continue;
            }
            s_mqttState = MQS_CONNECTING;
            if (connectBroker()) {
                s_mqttState = MQS_CONNECTED;
                s_backoffMs = MQTT_BACKOFF_MIN_MS;
                setError("");
                LOGI(TAG_MQTT, "connected to %s:%u, topic %s", s_mqttHost.c_str(), (unsigned)s_port, s_base.c_str());
            } else {
                LOGW(TAG_MQTT, "cannot connect to %s:%u: %s, retry in %lus", s_mqttHost.c_str(), (unsigned)s_port,
                     getError().c_str(), (unsigned long)(s_backoffMs / 1000));
                s_mqttState = MQS_BACKOFF;
                s_nextAttemptMs = millis() + s_backoffMs;
                s_backoffMs = s_backoffMs * 2 > MQTT_BACKOFF_MAX_MS ? MQTT_BACKOFF_MAX_MS : s_backoffMs * 2;
            }
            continue;
        }

        /* connected */
        bool ok = true;
        if (bits & (MB_REPUBLISH | MB_DISCOVERY)) {
            ok &= publishAll();
        }
        if ((bits & (MB_DOOR0 | MB_DOOR1)) || now - s_lastPollMs >= MQTT_STATE_POLL_MS) {
            s_lastPollMs = now;
            for (uint8_t d = 0; d < doorsCount() && ok; d++) {
                ok &= publishDoorState(d, false);
            }
        }
        ok = ok && publishRssi(false);
        if (ok && s_pingSentMs == 0 && now - s_lastSendMs >= (uint32_t)MQTT_KEEPALIVE_S * 1000UL) {
            uint8_t p[2] = {MQ_PINGREQ, 0};
            ok = sendAll(p, 2);
            s_pingSentMs = now;
        }
        if (ok && s_pingSentMs != 0 && now - s_pingSentMs >= MQTT_PINGRESP_TIMEOUT_MS) {
            setError("no PINGRESP from broker");
            ok = false;
        }
        if (!ok) {
            connectionLost();
        }
    }
}

/* ---------------------------------------------------------------- public */

bool mqttBegin() {
    if (s_mqttTask) {
        return true;
    }
    BaseType_t rc = xTaskCreatePinnedToCore(mqttTask, "mqtt", MQTT_TASK_STACK, nullptr, MQTT_TASK_PRIORITY, &s_mqttTask,
                                            tskNO_AFFINITY);
    if (rc != pdPASS) {
        s_mqttTask = nullptr;
        if (!s_startFailLogged) {
            s_startFailLogged = true;
            LOGE(TAG_MQTT, "could not start the MQTT task (error %d, free %u, largest block %u), retrying",
                 (int)rc, (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
        }
        return false;
    }
    if (s_startFailLogged) {
        LOGI(TAG_MQTT, "MQTT task started");
    }
    return true;
}

/* The task (and its stack) only exists once MQTT has been turned on. */
void mqttLoop() {
    static uint32_t lastTry;
    if (!s_mqttTask && settingsGetBool(S_MQTT_ENABLE) && millis() - lastTry >= MQTT_START_RETRY_MS) {
        lastTry = millis();
        mqttBegin();
    }
}

void mqttDoorChanged(uint8_t door) {
    if (s_mqttTask && door < DOOR_MAX_COUNT) {
        xTaskNotify(s_mqttTask, door == 0 ? MB_DOOR0 : MB_DOOR1, eSetBits);
    }
}

void mqttSettingChanged(SettingId id) {
    if (!s_mqttTask) {
        return;
    }
    switch (id) {
    case S_MQTT_ENABLE:
    case S_MQTT_HOST:
    case S_MQTT_PORT:
    case S_MQTT_USER:
    case S_MQTT_PASS:
    case S_MQTT_TOPIC:
        xTaskNotify(s_mqttTask, MB_SETTINGS, eSetBits);
        break;
    case S_MQTT_DISCOVERY:
    case S_MQTT_DISC_PREFIX:
    case S_MQTT_CONTROL:
    case S_DEVICE_NAME:
    case S_MATTER_VENDOR:
    case S_D1_NAME:
    case S_D2_NAME:
        xTaskNotify(s_mqttTask, MB_DISCOVERY, eSetBits);
        break;
    default:
        break;
    }
}

bool mqttRepublish() {
    if (!s_mqttTask || s_mqttState != MQS_CONNECTED) {
        return false;
    }
    xTaskNotify(s_mqttTask, MB_REPUBLISH, eSetBits);
    return true;
}

bool mqttConnected() { return s_mqttState == MQS_CONNECTED; }

static const char *stateText() {
    switch (s_mqttState.load()) {
    case MQS_OFF: return "off";
    case MQS_WAIT_WIFI: return "waiting for Wi-Fi";
    case MQS_CONNECTING: return "connecting";
    case MQS_CONNECTED: return "connected";
    case MQS_BACKOFF: return "retrying";
    default: return "?";
    }
}

String mqttStatusText() {
    String why;
    if (!settingsReady(why)) {
        return why;
    }
    if (!s_mqttTask) {
        return "starting";
    }
    String host = settingsGetString(S_MQTT_HOST) + ":" + String(settingsGetInt(S_MQTT_PORT));
    String s = String(stateText()) + " " + host + ", topic " + baseTopic();
    if (s_mqttState == MQS_CONNECTED) {
        s += ", up " + formatUptime((millis() - s_connectedSinceMs) / 1000) + ", sent " + String(s_published.load()) +
             ", received " + String(s_received.load());
    } else if (getError().length()) {
        s += ", last error: " + getError();
    }
    s += ", discovery " + String(settingsGetBool(S_MQTT_DISCOVERY) ? "on" : "off");
    s += ", control " + String(settingsGetBool(S_MQTT_CONTROL) ? "on" : "off");
    return s;
}

String mqttStatusJson() {
    String j = "{\"enabled\":" + String(settingsGetBool(S_MQTT_ENABLE) ? "true" : "false");
    j += ",\"state\":" + jsonString(stateText());
    j += ",\"host\":" + jsonString(settingsGetString(S_MQTT_HOST).c_str());
    j += ",\"port\":" + String(settingsGetInt(S_MQTT_PORT));
    j += ",\"topic\":" + jsonString(baseTopic().c_str());
    j += ",\"client_id\":" + jsonString(clientId().c_str());
    j += ",\"discovery\":" + String(settingsGetBool(S_MQTT_DISCOVERY) ? "true" : "false");
    j += ",\"control\":" + String(settingsGetBool(S_MQTT_CONTROL) ? "true" : "false");
    j += ",\"up_s\":" + String(s_mqttState == MQS_CONNECTED ? (millis() - s_connectedSinceMs) / 1000 : 0);
    j += ",\"connects\":" + String(s_connects.load());
    j += ",\"sent\":" + String(s_published.load()) + ",\"received\":" + String(s_received.load());
    j += ",\"error\":" + jsonString(getError().c_str());
    j += '}';
    return j;
}

/* ================================================================================================
 * web_page
 * ================================================================================================ */
/*
 * web_page - GENERATED by tools/mkwebpage.py from web/main.html and web/portal.html.
 * Do not edit by hand: edit the .html files and run the script again.
 *
 * Main page: gzip compressed, 16812 bytes (53021 bytes uncompressed).
 * Setup portal page: gzip compressed, 2445 bytes (5638 bytes uncompressed).
 */

static const size_t kMainPageRawLen = 53021;
static const size_t kMainPageGzLen = 16812;
static const uint8_t kMainPageGz[16812] = {
    0x1F, 0x8B, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0xFF, 0xDD, 0x7D, 0x6B, 0x7B, 0xDB, 0x46,
    0x92, 0xEE, 0x77, 0xFF, 0x0A, 0x98, 0x9E, 0x18, 0xE4, 0x08, 0x84, 0x48, 0xDD, 0x2C, 0x93, 0xA6,
    0x74, 0x12, 0xE7, 0xE6, 0x67, 0x9C, 0xD8, 0x6B, 0x2B, 0x93, 0xD9, 0xC7, 0xD1, 0xFA, 0x01, 0x49,
    0x90, 0x44, 0x04, 0x02, 0x14, 0x00, 0x8A, 0xD2, 0xC8, 0xFC, 0xEF, 0xE7, 0xAD, 0xAA, 0x6E, 0xA0,
    0x01, 0x82, 0xBA, 0x38, 0xB3, 0xE7, 0xC3, 0xD9, 0xD9, 0x58, 0x04, 0xBA, 0xD1, 0x97, 0xEA, 0xEA,
    0xEA, 0xBA, 0xF7, 0xAB, 0xA7, 0xDF, 0xBF, 0x7B, 0x7D, 0xF6, 0xDF, 0xEF, 0x7F, 0xB0, 0x66, 0xD9,
    0x3C, 0x3C, 0x79, 0xF2, 0x8A, 0xFE, 0x58, 0xA1, 0x17, 0x4D, 0x07, 0x0D, 0x3F, 0x6A, 0x9C, 0xBC,
    0x9A, 0xF9, 0xDE, 0xF8, 0xE4, 0xD5, 0xDC, 0xCF, 0x3C, 0x6B, 0x34, 0xF3, 0x92, 0xD4, 0xCF, 0x06,
    0x8D, 0x65, 0x36, 0x69, 0x1F, 0x37, 0xD4, 0xDB, 0xC8, 0x9B, 0xFB, 0x83, 0xC6, 0x55, 0xE0, 0xAF,
    0x16, 0x71, 0x92, 0x35, 0xAC, 0x51, 0x1C, 0x65, 0x7E, 0x84, 0x5A, 0xAB, 0x60, 0x9C, 0xCD, 0x06,
    0x63, 0xFF, 0x2A, 0x18, 0xF9, 0x6D, 0x7E, 0x70, 0x82, 0x28, 0xC8, 0x02, 0x2F, 0x6C, 0xA7, 0x23,
    0x2F, 0xF4, 0x07, 0xDD, 0x06, 0xFA, 0x33, 0xDA, 0x18, 0xC5, 0x61, 0x9C, 0xA0, 0x6C, 0xE6, 0xCF,
    0x7D, 0xA3, 0x9D, 0x30, 0x98, 0xCE, 0x32, 0xF4, 0x16, 0x06, 0xD1, 0x85, 0x95, 0xF8, 0xE1, 0xA0,
    0x11, 0xA0, 0xAC, 0x61, 0xCD, 0x12, 0x7F, 0x32, 0x68, 0x8C, 0xBD, 0xCC, 0xEB, 0x39, 0x28, 0xCE,
    0x82, 0x2C, 0xF4, 0x4F, 0x7E, 0xF2, 0x12, 0x6F, 0xEA, 0x5B, 0xDF, 0xC7, 0x71, 0x62, 0xBD, 0x46,
    0x0B, 0x49, 0x1C, 0x86, 0x7E, 0xF2, 0x6A, 0x57, 0x4A, 0x9F, 0xBC, 0x4A, 0xB3, 0x1B, 0xFA, 0xDB,
    0x4B, 0xE2, 0x38, 0xBB, 0x6D, 0xB7, 0x23, 0xEF, 0xAA, 0xF7, 0xAC, 0x3B, 0xDC, 0x3B, 0xD8, 0xDF,
    0xEF, 0xF3, 0xD3, 0x5E, 0xEF, 0x19, 0x1E, 0x3A, 0x07, 0x2F, 0xE4, 0x31, 0xBB, 0xEE, 0x3D, 0xF3,
    0xBC, 0xE1, 0xC1, 0x88, 0x8A, 0xBD, 0xD1, 0x08, 0xA5, 0xE3, 0xA3, 0xA1, 0xDF, 0x91, 0xA7, 0x19,
    0x1E, 0xF7, 0x0F, 0x8F, 0x87, 0x63, 0x3C, 0x0E, 0xA7, 0xBD, 0x67, 0xBE, 0x3F, 0xE9, 0x4E, 0x0E,
    0xF1, 0xB0, 0x88, 0x7A, 0xCF, 0x26, 0x93, 0x09, 0xBD, 0x1E, 0xF7, 0x9E, 0x8D, 0x8F, 0xC7, 0xBE,
    0xFF, 0x82, 0x1F, 0xD0, 0xFC, 0xE8, 0x68, 0xE4, 0x8F, 0x5F, 0xE2, 0x29, 0xC3, 0xE7, 0x93, 0xA3,
    0xC9, 0x8B, 0xC9, 0xCB, 0xFE, 0x13, 0x3C, 0xA1, 0xA7, 0xEE, 0x08, 0x7D, 0xEF, 0xA1, 0x68, 0xBE,
    0xEC, 0x3D, 0x3B, 0xF2, 0x5E, 0x1C, 0x1E, 0x1F, 0xE1, 0x21, 0xBE, 0x40, 0xC9, 0xFE, 0x71, 0xE7,
    0xC0, 0xE3, 0x87, 0x10, 0xFD, 0xEC, 0x4F, 0x0E, 0x7C, 0x7A, 0x5A, 0x79, 0x18, 0xDE, 0xC1, 0xE1,
    0xB8, 0xD3, 0xE1, 0x87, 0x90, 0x7B, 0xED, 0x8E, 0x87, 0xD4, 0x97, 0x87, 0x9E, 0x87, 0x93, 0xBD,
    0xD1, 0xDE, 0x9E, 0x3C, 0x51, 0xE1, 0xD8, 0x7F, 0xC9, 0x03, 0x09, 0xA2, 0x09, 0xF5, 0x76, 0xB4,
    0x3F, 0x54, 0x4F, 0xD4, 0xE8, 0xA1, 0x3F, 0x99, 0xD0, 0x97, 0x91, 0x8F, 0xDE, 0xD1, 0xF5, 0xFE,
    0xD1, 0x44, 0x9E, 0xA8, 0x70, 0x84, 0xC2, 0xFD, 0xF5, 0x93, 0xBF, 0xDF, 0x0E, 0xE3, 0xEB, 0x76,
    0x1A, 0xFC, 0x3B, 0x88, 0xA6, 0xBD, 0x61, 0x9C, 0x8C, 0xFD, 0xA4, 0x8D, 0x37, 0x6B, 0xC2, 0x9A,
    0x5B, 0x73, 0xFD, 0x7A, 0xBC, 0x6A, 0xEB, 0x27, 0xC3, 0x78, 0x7C, 0x73, 0x3B, 0xF7, 0x92, 0x69,
    0x10, 0xF5, 0x3A, 0xFD, 0xA1, 0x37, 0xBA, 0x98, 0x26, 0xF1, 0x32, 0x1A, 0xF7, 0xAE, 0xBC, 0xA4,
    0x49, 0x50, 0x6B, 0xF5, 0xF9, 0x33, 0xF5, 0x9C, 0x5D, 0xB7, 0xFA, 0x13, 0x2C, 0x5B, 0xAF, 0xBB,
    0xBF, 0xB8, 0xDE, 0xED, 0xBA, 0x07, 0x87, 0x56, 0xDB, 0x5B, 0x2C, 0x42, 0xBF, 0x9D, 0xDE, 0xA4,
    0x99, 0x3F, 0x77, 0x1A, 0x1F, 0xFD, 0x69, 0xEC, 0x5B, 0xBF, 0xBD, 0x69, 0x38, 0x1F, 0xE2, 0x61,
    0x9C, 0xC5, 0x4E, 0xE3, 0x67, 0x3F, 0xBC, 0xF2, 0xB3, 0x60, 0xE4, 0x59, 0xBF, 0xFA, 0x4B, 0xBF,
    0xE1, 0x7C, 0x9B, 0x00, 0xC5, 0x9C, 0xD4, 0x8B, 0xD2, 0x76, 0xEA, 0x27, 0x01, 0x26, 0xB1, 0xF2,
    0x87, 0x17, 0x41, 0xD6, 0xA6, 0x86, 0xDB, 0xE9, 0x1C, 0x2B, 0x3F, 0xA3, 0xE1, 0x7B, 0x11, 0xE1,
    0x62, 0xE0, 0xA5, 0xFE, 0x78, 0xFD, 0xE4, 0x59, 0x1A, 0x8C, 0xFD, 0xDB, 0x45, 0x9C, 0x02, 0x41,
    0xE3, 0xA8, 0x37, 0x09, 0xAE, 0xFD, 0x71, 0x3F, 0xF4, 0x27, 0x19, 0x46, 0x9D, 0xC5, 0x0B, 0x1A,
    0x7B, 0x9C, 0x65, 0xF1, 0x1C, 0x3F, 0x18, 0x95, 0x7B, 0x7B, 0xDD, 0xA3, 0xC5, 0xF5, 0xE6, 0x84,
    0x80, 0x33, 0xE5, 0x19, 0x31, 0x12, 0xB5, 0xFA, 0xE3, 0x20, 0x5D, 0x84, 0xDE, 0x4D, 0x6F, 0x12,
    0xFA, 0xD7, 0x7D, 0xFA, 0xA7, 0x3D, 0x0E, 0x12, 0x7F, 0xC4, 0x9D, 0xA1, 0xFA, 0x72, 0x1E, 0xF5,
    0xFF, 0x8D, 0x85, 0x18, 0xFB, 0xD7, 0xBD, 0xFD, 0xCE, 0xFA, 0x89, 0x3B, 0x4C, 0xBC, 0x68, 0x7C,
    0x5B, 0xFA, 0x0A, 0x63, 0x9D, 0x46, 0xED, 0x00, 0x50, 0x48, 0x7B, 0x23, 0xEC, 0x0C, 0x3F, 0xE9,
    0x4F, 0xBD, 0x45, 0xAF, 0xDB, 0xC1, 0x38, 0x66, 0x3E, 0x81, 0xBB, 0x77, 0xB8, 0x87, 0xDF, 0x0B,
    0x6F, 0x3C, 0xA6, 0xF9, 0x75, 0x2C, 0x19, 0xA2, 0x5E, 0x25, 0x1E, 0x7E, 0x77, 0x71, 0x6D, 0xA5,
    0x71, 0x18, 0x8C, 0xAD, 0x67, 0x7B, 0xA3, 0xFD, 0x17, 0x07, 0x43, 0xDD, 0x97, 0xE5, 0x86, 0xD3,
    0x5B, 0x35, 0xB5, 0xE3, 0xA2, 0x45, 0xFE, 0xAD, 0x9A, 0x48, 0xBC, 0x71, 0xB0, 0x4C, 0x7B, 0x07,
    0x75, 0xF3, 0xC6, 0x6E, 0xA8, 0x4C, 0xB2, 0x66, 0xB8, 0x7F, 0x2E, 0xD3, 0x2C, 0x98, 0xDC, 0xB4,
    0xD5, 0xD6, 0xD6, 0xAF, 0xA9, 0x7A, 0x2F, 0x8A, 0x23, 0x3F, 0x1F, 0xCB, 0x30, 0x9F, 0xF9, 0x30,
    0x8C, 0x47, 0x17, 0x0A, 0xA0, 0xBC, 0xA5, 0x64, 0x11, 0x83, 0x7F, 0xFB, 0x8C, 0x22, 0xF2, 0xB8,
    0x92, 0xB1, 0x1E, 0x61, 0x1B, 0xAC, 0x66, 0xE8, 0xB1, 0x9D, 0x2E, 0xBC, 0x91, 0x8F, 0x26, 0x57,
    0x89, 0xB7, 0xE8, 0xC7, 0x57, 0x7E, 0x32, 0x09, 0xE3, 0x55, 0x6F, 0x16, 0x8C, 0xC7, 0x7E, 0xD4,
    0xCF, 0xFC, 0xEB, 0xAC, 0x9D, 0xBF, 0xF4, 0xC3, 0x30, 0x58, 0xA4, 0x41, 0xDA, 0x9F, 0x7B, 0xD7,
    0x42, 0xA5, 0x7A, 0xDD, 0x43, 0x80, 0x74, 0xAD, 0x86, 0x82, 0xA6, 0xA2, 0x5B, 0xA3, 0x53, 0x00,
    0xB0, 0x66, 0x7D, 0x81, 0x40, 0xF8, 0x71, 0x1B, 0x06, 0x29, 0xEA, 0x11, 0x89, 0xE1, 0xF9, 0xF4,
    0x15, 0xE2, 0xD3, 0x12, 0x59, 0x9D, 0x62, 0x61, 0x64, 0xC6, 0x5D, 0xF9, 0xC8, 0xF2, 0x1E, 0xBD,
    0xCC, 0xFB, 0x47, 0x9B, 0xCB, 0x5C, 0x83, 0x73, 0x3C, 0xD1, 0xB1, 0x3F, 0x8A, 0x13, 0x8F, 0xF1,
    0x8C, 0x87, 0xA4, 0xD6, 0x92, 0x51, 0x7B, 0x3F, 0x47, 0x86, 0x0C, 0x73, 0xC5, 0x4C, 0x13, 0xF4,
    0x57, 0x02, 0xE9, 0x61, 0xA7, 0xA3, 0x47, 0xD9, 0x9B, 0x11, 0xCC, 0x6E, 0xEB, 0x30, 0x7E, 0xAF,
    0x65, 0xAC, 0xD0, 0x5A, 0xAA, 0xBB, 0x71, 0x74, 0x7F, 0x5D, 0x73, 0x34, 0x6D, 0x73, 0x06, 0x84,
    0x4E, 0xAA, 0xE3, 0xF4, 0x4A, 0xE3, 0x25, 0xCF, 0x53, 0x81, 0x80, 0x7F, 0xE7, 0x88, 0xD3, 0x4F,
    0x41, 0xE8, 0x2F, 0xFC, 0xDE, 0x68, 0x99, 0xD0, 0x14, 0x5E, 0x53, 0x4B, 0xFD, 0x49, 0x10, 0x86,
    0x66, 0xA9, 0x5E, 0x5D, 0xF7, 0x58, 0xBF, 0xC0, 0x89, 0xE2, 0x8F, 0x00, 0x5B, 0x1E, 0xA2, 0xF9,
    0xF2, 0xCF, 0x18, 0xAB, 0xC6, 0x6F, 0x81, 0x92, 0xE9, 0x84, 0xCE, 0x0A, 0x0D, 0xEE, 0x2E, 0xB6,
    0x58, 0x69, 0x63, 0x11, 0x75, 0xD8, 0xD8, 0x55, 0xFD, 0x0A, 0xC6, 0x50, 0xA3, 0x6D, 0x3D, 0x74,
    0xF7, 0x68, 0x2D, 0x8D, 0x5A, 0xE3, 0xE0, 0xAA, 0xBC, 0xF8, 0xD5, 0x1D, 0xC2, 0x88, 0xDC, 0x1E,
    0xFA, 0xD9, 0xCA, 0x07, 0xE6, 0x12, 0x1E, 0x1C, 0x13, 0x6A, 0xCA, 0xD7, 0xC3, 0x5B, 0x05, 0xC9,
    0xF1, 0xC4, 0x3F, 0xF0, 0x47, 0x35, 0x0B, 0x37, 0xF7, 0x82, 0x48, 0x51, 0x5F, 0x59, 0x71, 0xA1,
    0x5A, 0x73, 0x3C, 0xEA, 0xC1, 0x74, 0x3A, 0x57, 0x33, 0xD4, 0x9C, 0x8D, 0x93, 0x5B, 0x93, 0x88,
    0x6C, 0x2C, 0xDD, 0x22, 0x6A, 0x6D, 0x25, 0x25, 0x8A, 0x96, 0x8F, 0xEF, 0xA7, 0x00, 0x8C, 0xC9,
    0x65, 0x22, 0xB5, 0x47, 0x88, 0x9D, 0x13, 0x5E, 0x4C, 0x7F, 0x74, 0x71, 0xA3, 0x48, 0xAE, 0xA6,
    0x88, 0x7B, 0x1D, 0x19, 0xA1, 0x35, 0xEB, 0x9A, 0x5B, 0xF1, 0xB0, 0x66, 0xFF, 0xEB, 0xA3, 0x66,
    0xCD, 0xF5, 0xDD, 0x51, 0xB2, 0x9C, 0x6B, 0x30, 0xC9, 0x28, 0xE7, 0xCB, 0x96, 0xB9, 0x38, 0x18,
    0x0B, 0x96, 0x78, 0x34, 0x03, 0x0D, 0x28, 0x01, 0xCA, 0x5B, 0x66, 0x71, 0x79, 0x36, 0x34, 0x74,
    0x02, 0xDE, 0xE6, 0xAC, 0x54, 0x03, 0xF9, 0x4A, 0x06, 0x11, 0x2F, 0xF7, 0x5D, 0x30, 0x30, 0x30,
    0x79, 0xEF, 0xA0, 0x04, 0x8E, 0x97, 0x39, 0x66, 0xD5, 0x02, 0xB8, 0x4C, 0x8A, 0x73, 0x0A, 0x58,
    0x4F, 0x9B, 0x68, 0xAE, 0x35, 0x04, 0xD1, 0x58, 0xDB, 0x67, 0x93, 0xE1, 0x64, 0x34, 0x19, 0xAB,
    0x19, 0x58, 0x81, 0xDA, 0x69, 0x2F, 0x8A, 0xE1, 0xBD, 0xD8, 0xA0, 0xFF, 0x87, 0x9D, 0x6F, 0x36,
    0xD1, 0x23, 0xBE, 0x28, 0x16, 0x5F, 0xCD, 0x9F, 0x49, 0xF7, 0x5A, 0x35, 0xEC, 0xAE, 0x3C, 0x93,
    0x1C, 0x80, 0x85, 0x79, 0x39, 0x04, 0x8A, 0xEA, 0x52, 0xF0, 0x27, 0x9B, 0xD4, 0x02, 0x2F, 0x5B,
    0x79, 0x0D, 0xF0, 0x21, 0xA5, 0x06, 0x5E, 0x7A, 0xDE, 0xBE, 0xE7, 0x13, 0x8E, 0xFB, 0xD1, 0x32,
    0x07, 0xBD, 0x90, 0xB8, 0xA2, 0x9A, 0x41, 0xF2, 0x7A, 0x05, 0x01, 0x26, 0x88, 0x83, 0x54, 0xA4,
    0x00, 0xD4, 0x02, 0x3B, 0x9D, 0x97, 0xF0, 0x99, 0xDA, 0x72, 0xF9, 0x46, 0x67, 0xBC, 0x34, 0x0E,
    0x85, 0xBD, 0x63, 0x3A, 0x15, 0x52, 0x39, 0xB3, 0x4B, 0x1D, 0xEA, 0x97, 0xAE, 0xF1, 0x5E, 0x26,
    0xFF, 0xC4, 0x5D, 0xD4, 0x50, 0xC1, 0x62, 0x2B, 0x3D, 0x70, 0x89, 0x15, 0x62, 0xEA, 0x7D, 0x77,
    0xC4, 0x38, 0xBB, 0x98, 0x3D, 0xE8, 0xDC, 0x38, 0x2E, 0xEF, 0xF7, 0x83, 0x4E, 0xF9, 0xE8, 0x38,
    0xB8, 0x83, 0x43, 0x30, 0x86, 0x54, 0x9D, 0x42, 0x36, 0x6B, 0xF1, 0x10, 0xAC, 0xD9, 0x5E, 0xC1,
    0xDD, 0x55, 0x30, 0xD1, 0xDC, 0x9A, 0x2F, 0xB0, 0x35, 0x43, 0x3F, 0xC3, 0xA0, 0x18, 0x15, 0xA9,
    0x73, 0xB7, 0xF3, 0xC2, 0x9F, 0xCB, 0x19, 0xC5, 0xA7, 0xCF, 0x24, 0x4E, 0xE6, 0xBD, 0xE5, 0x62,
    0xE1, 0x27, 0x23, 0xB0, 0x64, 0xFA, 0x90, 0x38, 0xF0, 0x0E, 0x0F, 0x8E, 0x0E, 0xD7, 0xD4, 0x95,
    0x9B, 0xFC, 0x95, 0x1D, 0xBA, 0x18, 0x16, 0x24, 0xFC, 0x80, 0x68, 0xE8, 0x62, 0x72, 0x5B, 0xFB,
    0x75, 0x95, 0x04, 0x33, 0xB3, 0xE6, 0xE3, 0x7C, 0xC8, 0x3F, 0xA7, 0xD3, 0xDC, 0x04, 0x5C, 0xF9,
    0x04, 0xB8, 0x17, 0x6A, 0x98, 0x59, 0x9A, 0x77, 0x3D, 0x4D, 0x82, 0x71, 0x9F, 0xFE, 0x69, 0x63,
    0xB8, 0x78, 0x83, 0xBD, 0x2A, 0xEC, 0x60, 0xDA, 0xEB, 0x4E, 0x12, 0x0B, 0xFF, 0x09, 0xCD, 0xA4,
    0x35, 0xE7, 0x2F, 0x4F, 0x08, 0xA5, 0xCA, 0x08, 0xD1, 0xE1, 0x05, 0x16, 0x34, 0xED, 0x48, 0xAD,
    0xD5, 0x6D, 0x2D, 0xCE, 0x5C, 0x2C, 0x82, 0x87, 0xF4, 0x9C, 0xF8, 0x0B, 0xDF, 0xCB, 0x9A, 0x07,
    0x0E, 0xBA, 0x6F, 0xF5, 0xFF, 0x97, 0xF0, 0x17, 0x63, 0x39, 0xA1, 0xF3, 0x6F, 0xEB, 0xC1, 0xCA,
    0xAB, 0x5C, 0xD3, 0xC1, 0x5A, 0x7F, 0x0A, 0x2E, 0x3D, 0x01, 0xBF, 0x05, 0x02, 0x11, 0x82, 0x7A,
    0x18, 0x1F, 0x75, 0xA4, 0x79, 0xB0, 0xB4, 0xB7, 0xF7, 0x50, 0xC7, 0xAD, 0xE8, 0xB7, 0x81, 0xAC,
    0x47, 0x40, 0xD6, 0xCA, 0x61, 0xB3, 0x96, 0x4E, 0xAE, 0xCC, 0x4E, 0x8E, 0xB7, 0x9E, 0x49, 0x8C,
    0x26, 0x74, 0xF4, 0x7D, 0x35, 0x8B, 0xAA, 0xFA, 0x4B, 0x6F, 0xCB, 0xE7, 0x57, 0x75, 0x52, 0xEB,
    0x27, 0x99, 0x37, 0x0C, 0x7D, 0x37, 0xD3, 0x6C, 0x53, 0x87, 0x08, 0xB6, 0x80, 0x07, 0x55, 0x43,
    0x6F, 0x91, 0xFA, 0x3D, 0xFD, 0x63, 0xAD, 0xEA, 0x5A, 0xD9, 0xEC, 0x96, 0x7B, 0xE5, 0xCD, 0xD3,
    0x23, 0x30, 0x3E, 0x7A, 0x3F, 0x1F, 0xDE, 0xBF, 0x9F, 0x0B, 0xC8, 0xEB, 0x65, 0x3F, 0xAE, 0x6C,
    0xA6, 0x47, 0x52, 0xA1, 0x1A, 0x68, 0xE6, 0xF3, 0xB7, 0xB2, 0xF1, 0xED, 0x83, 0xBB, 0x79, 0xE6,
    0x1F, 0xFB, 0xA3, 0x49, 0xB7, 0x0F, 0xA0, 0x93, 0x2C, 0x19, 0x2A, 0x40, 0xCC, 0xB1, 0x20, 0xA1,
    0x01, 0xA5, 0xA4, 0x17, 0x7A, 0x1A, 0xE7, 0xA8, 0xFD, 0x72, 0x73, 0x1D, 0xA3, 0x6F, 0x92, 0x7C,
    0x51, 0xDF, 0x4D, 0xFD, 0x90, 0x2B, 0x9A, 0x87, 0xDF, 0x78, 0xB2, 0x8F, 0x43, 0x77, 0x4B, 0xD5,
    0x0A, 0x5A, 0x43, 0xDC, 0x9E, 0x79, 0x63, 0xA0, 0x41, 0x10, 0x41, 0xF9, 0x62, 0x11, 0xCF, 0xDE,
    0xC1, 0xFF, 0x4C, 0x3E, 0x59, 0x35, 0xE4, 0x8E, 0x42, 0x30, 0x4F, 0x79, 0x73, 0xB7, 0x95, 0x23,
    0xAE, 0xBE, 0x96, 0xB0, 0xF5, 0xD5, 0x11, 0x4E, 0x0E, 0xA0, 0x97, 0x18, 0xE9, 0x96, 0x17, 0x8F,
    0xC0, 0xA4, 0x85, 0x09, 0xF5, 0x17, 0x5F, 0x09, 0x75, 0x6C, 0x95, 0xA2, 0xB9, 0x07, 0x82, 0x7C,
    0x51, 0x05, 0xDD, 0x06, 0x27, 0xC4, 0x73, 0x38, 0xD8, 0xFB, 0xE6, 0x0E, 0x9C, 0xA1, 0x46, 0x76,
    0xD0, 0x87, 0xDE, 0x7B, 0x6D, 0x2A, 0x84, 0xA6, 0xE0, 0x66, 0x35, 0xF3, 0x13, 0x92, 0x4F, 0xC3,
    0xE1, 0x6D, 0x1D, 0x9B, 0x53, 0x1C, 0x0E, 0x98, 0xDA, 0x26, 0xCB, 0x54, 0xC3, 0xA7, 0xDD, 0xBB,
    0x9B, 0xF6, 0xEF, 0xDA, 0x4D, 0x75, 0x33, 0x70, 0x43, 0x70, 0x61, 0xB7, 0x35, 0x9C, 0x59, 0x58,
    0xD6, 0x48, 0x80, 0x55, 0x5B, 0xA3, 0x6E, 0x99, 0x21, 0x93, 0x22, 0xA8, 0x90, 0xCA, 0x75, 0x57,
    0x1E, 0xD7, 0xDD, 0xC6, 0x9E, 0x55, 0x6A, 0x0B, 0xC3, 0x16, 0x92, 0x42, 0x69, 0xB3, 0x3A, 0x69,
    0x99, 0xCA, 0xD5, 0xF1, 0x86, 0xAB, 0x57, 0x58, 0x3B, 0x25, 0x2A, 0x42, 0xEF, 0x54, 0xD1, 0xA4,
    0xF8, 0x44, 0xDB, 0xDC, 0x61, 0x16, 0x3D, 0x94, 0xD3, 0xDE, 0xA2, 0x6F, 0xA8, 0x30, 0xE0, 0xFB,
    0x15, 0x96, 0x68, 0xAF, 0x76, 0xF9, 0xB6, 0x1E, 0x78, 0x7B, 0xAD, 0x32, 0x43, 0x0D, 0xA9, 0xB6,
    0x4E, 0xA3, 0xD5, 0x9E, 0x78, 0xF3, 0x20, 0xA4, 0x21, 0x03, 0x93, 0x82, 0xEC, 0x2E, 0x3D, 0x06,
    0x64, 0xB7, 0x0A, 0x7B, 0x5A, 0xBF, 0xDE, 0x80, 0xC4, 0xA6, 0x50, 0xFE, 0x0C, 0xA4, 0xE5, 0x70,
    0x72, 0xBC, 0xE6, 0x52, 0xC0, 0x89, 0xD0, 0x1A, 0xF8, 0x4C, 0x68, 0x95, 0xDD, 0xF4, 0xA0, 0x50,
    0xD3, 0x4D, 0x47, 0x31, 0x11, 0x7B, 0xE0, 0x38, 0xA9, 0xBF, 0xA8, 0x36, 0xB6, 0x79, 0xBD, 0x5A,
    0xA7, 0xD8, 0xF1, 0x25, 0xF9, 0xDC, 0x94, 0xF9, 0xE5, 0xFB, 0x6D, 0x2A, 0x02, 0x52, 0x95, 0xB6,
    0xA4, 0x4E, 0x79, 0x5B, 0x12, 0xC2, 0x94, 0x9B, 0x7F, 0xE6, 0xBF, 0x18, 0x12, 0x5F, 0x2F, 0x95,
    0xB7, 0x35, 0xC8, 0xA8, 0xA7, 0xEA, 0x6C, 0x11, 0x1C, 0xEA, 0x46, 0xCD, 0xEF, 0x8D, 0x51, 0x3F,
    0x71, 0xB3, 0x61, 0x3D, 0x13, 0xC8, 0x4C, 0x1F, 0xEF, 0x7D, 0x3E, 0x9F, 0x6B, 0x38, 0x4A, 0x10,
    0xEB, 0x9C, 0x2C, 0x1A, 0xC2, 0x5C, 0xAD, 0xEC, 0x4C, 0x87, 0x97, 0xE6, 0x92, 0x2D, 0x62, 0x3E,
    0x9F, 0x04, 0xD1, 0x62, 0x99, 0x39, 0xA0, 0xF7, 0x90, 0x1C, 0x6E, 0xEB, 0xF1, 0xF0, 0xF8, 0x3E,
    0xA4, 0xDB, 0x44, 0xD1, 0xBF, 0x8E, 0x86, 0x26, 0x23, 0x29, 0x83, 0xEC, 0x4D, 0xE2, 0xD1, 0x32,
    0x55, 0x43, 0x95, 0x87, 0xDB, 0x78, 0x99, 0xD1, 0xBE, 0x63, 0xA5, 0x68, 0x3D, 0x6A, 0x18, 0xC7,
    0x56, 0x87, 0x8F, 0x2B, 0x62, 0xEE, 0x9E, 0x8D, 0x87, 0xFE, 0x8B, 0xC9, 0x70, 0xCD, 0xED, 0x7E,
    0xCA, 0x6E, 0x16, 0xFE, 0x00, 0xA4, 0x6D, 0xEA, 0x9F, 0x6B, 0x08, 0x30, 0x4B, 0x5F, 0x68, 0xC9,
    0x72, 0xB9, 0xCD, 0x68, 0x8D, 0x05, 0x3A, 0x74, 0x81, 0x45, 0xD8, 0x54, 0x18, 0x19, 0x0D, 0x43,
    0x09, 0x3D, 0xBA, 0xC0, 0x77, 0xE5, 0xB6, 0xB7, 0x7D, 0xF8, 0xC4, 0xF8, 0x12, 0x6A, 0xA3, 0x2D,
    0x23, 0x22, 0x7D, 0x43, 0x71, 0x10, 0x02, 0x7B, 0xE6, 0x71, 0x14, 0xDF, 0x9A, 0x50, 0x5D, 0x06,
    0x6D, 0x7A, 0xC7, 0xFB, 0xD4, 0x81, 0xF9, 0x01, 0x8B, 0xE6, 0xA5, 0x4E, 0xE3, 0x75, 0xBC, 0x4C,
    0x02, 0x1C, 0xB2, 0xBF, 0xFA, 0xAB, 0x86, 0x93, 0x57, 0x58, 0xBB, 0xF3, 0x65, 0xF5, 0x90, 0x02,
    0x5A, 0xCD, 0xB1, 0x29, 0x6F, 0x37, 0x34, 0x14, 0x5E, 0xF8, 0x70, 0x2D, 0xA1, 0x1E, 0xEF, 0x4B,
    0x3A, 0x7D, 0xF7, 0x6A, 0xD0, 0xA8, 0xA4, 0x76, 0x93, 0x19, 0xED, 0xD7, 0x12, 0xBD, 0x0A, 0xE3,
    0x4E, 0x43, 0xC1, 0x48, 0x2C, 0xA6, 0xC1, 0x55, 0x59, 0x8C, 0x07, 0x59, 0x15, 0xF3, 0x81, 0x86,
    0x38, 0xE0, 0x2B, 0x5B, 0x7C, 0xD2, 0x19, 0x1F, 0x78, 0xFB, 0x35, 0xBA, 0x3F, 0xA5, 0x15, 0xD0,
    0x5B, 0xF4, 0xD0, 0xDF, 0xF7, 0x88, 0xCB, 0x46, 0xB3, 0x95, 0x03, 0x08, 0x96, 0x0C, 0x58, 0x5A,
    0x3A, 0x55, 0xD2, 0x31, 0x19, 0x75, 0x86, 0xC3, 0xAD, 0x3A, 0x45, 0x73, 0xF7, 0x1F, 0xF9, 0x5D,
    0xAF, 0xBB, 0xCF, 0x4D, 0x57, 0x0E, 0x2B, 0x8C, 0x0E, 0x46, 0x99, 0x71, 0xA5, 0xE9, 0xE1, 0x64,
    0x7C, 0x38, 0xD9, 0xBB, 0x53, 0x5D, 0xA9, 0x9B, 0xEE, 0xEE, 0xED, 0x4F, 0x5E, 0xEC, 0x13, 0x49,
    0xF5, 0x72, 0x95, 0xDA, 0x71, 0xAD, 0xA9, 0x80, 0x4F, 0xB8, 0x32, 0xD0, 0x69, 0xB5, 0xAA, 0xC2,
    0x80, 0xD6, 0x3F, 0xD0, 0xD2, 0xD6, 0xF2, 0x1E, 0xB5, 0x2C, 0xAB, 0x5E, 0xBB, 0x44, 0x0F, 0x60,
    0x4D, 0x03, 0xB2, 0x82, 0x8A, 0x66, 0xBD, 0x50, 0x03, 0x7E, 0x53, 0xAF, 0xD4, 0x97, 0x89, 0xB8,
    0x4B, 0xD8, 0xDE, 0x02, 0x83, 0x0D, 0x7C, 0x1A, 0xCC, 0xC9, 0xDC, 0x07, 0x1B, 0x8A, 0xF9, 0x99,
    0x08, 0x8E, 0xC0, 0x3D, 0xD6, 0xA2, 0x7A, 0x49, 0x7B, 0x4A, 0xF3, 0x02, 0x7A, 0x36, 0x61, 0xA4,
    0xF2, 0xA7, 0xCE, 0xB3, 0xF1, 0x4B, 0xE8, 0x2A, 0x5F, 0x80, 0x1E, 0x80, 0xC8, 0x3A, 0xCA, 0x5E,
    0x46, 0xBF, 0x19, 0x4F, 0xA9, 0xAF, 0x71, 0x16, 0x3E, 0x44, 0x42, 0x05, 0x9D, 0x82, 0x6A, 0xA6,
    0xB9, 0x77, 0x04, 0xA0, 0xB0, 0x94, 0x6A, 0xE9, 0x37, 0xC7, 0xFA, 0xCD, 0x3D, 0xD2, 0xF9, 0x9A,
    0xBA, 0xDA, 0x26, 0x45, 0x0A, 0xD0, 0xEA, 0xBE, 0x02, 0x34, 0x82, 0xA9, 0xB1, 0x3D, 0x99, 0xE0,
    0x6F, 0xC8, 0x85, 0x50, 0x67, 0x26, 0xF1, 0xEA, 0xE1, 0x3B, 0xD6, 0x90, 0x10, 0x95, 0x72, 0x82,
    0x1B, 0xB0, 0x36, 0x29, 0xA5, 0xB6, 0x1C, 0xB8, 0x93, 0x64, 0x6E, 0xE1, 0x9F, 0x87, 0x00, 0x6B,
    0xBF, 0xC3, 0x1A, 0x0B, 0xA5, 0x4A, 0x38, 0xA0, 0xDF, 0xC7, 0x06, 0x99, 0xD8, 0xD0, 0x67, 0x6C,
    0xE5, 0xD2, 0xEB, 0x8E, 0x41, 0x35, 0x0E, 0x83, 0x47, 0xDF, 0x64, 0xD0, 0x55, 0x25, 0x45, 0xD6,
    0x0C, 0x0D, 0xB5, 0x2A, 0xB8, 0xB8, 0x4F, 0x4C, 0xBF, 0x9F, 0xC6, 0x1A, 0x54, 0x55, 0xDA, 0x1C,
    0xDD, 0x3E, 0x50, 0x37, 0x54, 0x39, 0xEB, 0xF3, 0xD1, 0x8E, 0x04, 0xFA, 0x4E, 0xFE, 0xA8, 0x4E,
    0x6B, 0x45, 0x2F, 0xAB, 0xEA, 0x41, 0x3A, 0x11, 0x54, 0xD5, 0xD9, 0x3D, 0xD3, 0xC9, 0x81, 0xE6,
    0xC2, 0x06, 0x98, 0xDD, 0x54, 0x09, 0xE6, 0xD0, 0xF7, 0x30, 0x88, 0xCB, 0x44, 0x5B, 0xE3, 0x3A,
    0x86, 0xE5, 0x47, 0x1E, 0xEE, 0x50, 0xBE, 0x94, 0x77, 0x77, 0xA5, 0x65, 0x56, 0x3E, 0xC1, 0xCC,
    0xF9, 0x08, 0x70, 0x1A, 0x0C, 0x02, 0xCF, 0xB8, 0xAA, 0xDB, 0xA8, 0x53, 0x02, 0xAC, 0x9F, 0xC4,
    0xA1, 0x9B, 0x66, 0x5A, 0x31, 0x78, 0xC0, 0x12, 0xAB, 0xA9, 0xF5, 0x57, 0xB6, 0x08, 0xD2, 0xA7,
    0x72, 0x4D, 0x2B, 0x0C, 0x74, 0x65, 0x16, 0x6F, 0xD7, 0xB3, 0x7D, 0x37, 0x9D, 0x55, 0xD5, 0x1C,
    0x39, 0x07, 0xC5, 0xDC, 0xC4, 0xFA, 0xC9, 0x22, 0xF1, 0x31, 0x9D, 0xA8, 0xD6, 0xBA, 0xFC, 0x6C,
    0xE2, 0x91, 0x66, 0xFB, 0x01, 0x4A, 0x85, 0xB2, 0xFA, 0xE9, 0xA0, 0x00, 0xF5, 0x01, 0xCF, 0x37,
    0x27, 0xC6, 0xCC, 0x09, 0x54, 0x46, 0x54, 0xB6, 0xEA, 0x1C, 0x96, 0xB8, 0x74, 0x8C, 0x8E, 0x91,
    0xAA, 0xBF, 0xC2, 0x10, 0xDA, 0xC3, 0xC4, 0xF7, 0x2E, 0x7A, 0xFC, 0x6F, 0x9B, 0x5E, 0x90, 0x42,
    0x32, 0x89, 0xA7, 0xFA, 0x7C, 0x38, 0xFA, 0x2B, 0xE7, 0x83, 0x49, 0x3C, 0xCC, 0x33, 0x82, 0x55,
    0xD3, 0xDC, 0xCD, 0x9D, 0x54, 0x5F, 0xB1, 0x7B, 0xDB, 0xA8, 0xFF, 0xB3, 0x2C, 0xC6, 0xCE, 0x4E,
    0xAB, 0xA6, 0xF1, 0xA4, 0xB0, 0xC2, 0x19, 0x6A, 0xBD, 0x87, 0x98, 0xB9, 0xF5, 0x4E, 0xD4, 0xC6,
    0x9D, 0x23, 0x22, 0x10, 0xDC, 0x49, 0x69, 0x23, 0x28, 0x2F, 0x0C, 0xC3, 0x56, 0x58, 0x62, 0x6B,
    0x0E, 0xEE, 0x93, 0xB1, 0x85, 0xEF, 0x31, 0xB8, 0xD0, 0x03, 0xF5, 0x99, 0x95, 0x4C, 0x87, 0x5E,
    0xB3, 0xE3, 0xD0, 0xFF, 0xDC, 0xBD, 0x96, 0xB1, 0x87, 0xF7, 0x8F, 0x3B, 0x15, 0xED, 0xE3, 0x7E,
    0x05, 0x61, 0x18, 0x24, 0x32, 0x58, 0x61, 0x49, 0x36, 0x59, 0x98, 0xC9, 0xE4, 0x68, 0x78, 0x48,
    0x9A, 0x82, 0xF8, 0xAA, 0x0A, 0x33, 0x56, 0xE0, 0x94, 0x21, 0xCD, 0x63, 0xE9, 0x1E, 0x3A, 0x7B,
    0x7B, 0xCE, 0xFE, 0x81, 0xE3, 0x1E, 0xB6, 0x4A, 0xAB, 0xF7, 0x08, 0x99, 0x56, 0x43, 0xF3, 0x45,
    0x61, 0xE5, 0xE0, 0xFD, 0x85, 0x61, 0x98, 0x66, 0x09, 0x5A, 0x12, 0x3A, 0x65, 0x61, 0xEB, 0xAF,
    0x4A, 0x0B, 0x9B, 0x46, 0x7E, 0x43, 0xE9, 0x53, 0x00, 0xE9, 0xE0, 0xA0, 0x53, 0x85, 0x2C, 0x9D,
    0x26, 0x16, 0xBD, 0x2E, 0x83, 0xF6, 0x90, 0xCE, 0xD8, 0x70, 0x6A, 0x91, 0xA5, 0x62, 0xA3, 0x71,
    0x4B, 0xA8, 0x42, 0x47, 0xAA, 0x2C, 0x8A, 0x4D, 0xAC, 0xC0, 0xB8, 0x3F, 0x3E, 0x78, 0x71, 0xF8,
    0x02, 0x43, 0xC5, 0x61, 0x06, 0x12, 0x99, 0xCF, 0x89, 0xC6, 0x65, 0xE8, 0x29, 0xD5, 0xEC, 0x37,
    0x34, 0xA0, 0xCF, 0xD2, 0x51, 0x12, 0xCC, 0xCB, 0x56, 0x9A, 0x27, 0xFF, 0x67, 0xEE, 0x8F, 0x03,
    0xAF, 0x59, 0xCC, 0xE5, 0x25, 0x51, 0xD3, 0xD6, 0xAD, 0xF8, 0x7E, 0x14, 0x6A, 0x16, 0xFE, 0x45,
    0x27, 0xE8, 0xBF, 0x9A, 0x6D, 0x9A, 0x3D, 0xD4, 0xC4, 0xF4, 0x46, 0x96, 0x32, 0xAF, 0x66, 0xB9,
    0x7B, 0xE9, 0x9A, 0x94, 0x68, 0x2E, 0x59, 0xA9, 0xAB, 0x6D, 0x70, 0x8F, 0x46, 0x69, 0x69, 0x38,
    0x4A, 0x65, 0xF4, 0x58, 0xEC, 0x38, 0x68, 0x15, 0x16, 0xD1, 0xC3, 0x3A, 0xEB, 0x2E, 0xAC, 0x9E,
    0x25, 0x6B, 0x98, 0x61, 0x81, 0x4B, 0x2D, 0x77, 0x46, 0x23, 0x2C, 0x13, 0x07, 0x32, 0x15, 0x38,
    0xCC, 0x73, 0x6D, 0x35, 0x41, 0x3C, 0x80, 0x4F, 0xEA, 0xDC, 0x4F, 0x66, 0x95, 0xED, 0xE1, 0x4E,
    0x43, 0x47, 0xA1, 0xD7, 0x8F, 0xB2, 0x99, 0xF4, 0xD3, 0xDC, 0x6F, 0x55, 0x14, 0xFB, 0x35, 0x75,
    0xA2, 0x9D, 0xA2, 0xD6, 0x56, 0x66, 0x4F, 0xB3, 0x4B, 0xDB, 0xE7, 0xB9, 0x61, 0x00, 0x14, 0xC9,
    0x4B, 0x2B, 0x69, 0xDD, 0x78, 0x91, 0x39, 0xE6, 0xC3, 0x5E, 0x19, 0x96, 0x6C, 0x41, 0x2F, 0x6B,
    0x91, 0x40, 0x29, 0x86, 0x16, 0xEB, 0x09, 0x4A, 0x35, 0x0B, 0xED, 0xB4, 0x63, 0x28, 0xDF, 0x4B,
    0x8A, 0x6A, 0xDA, 0xB9, 0xEB, 0x27, 0xAF, 0x76, 0xC5, 0x5B, 0xED, 0xD5, 0xAE, 0x38, 0xE1, 0x11,
    0x3A, 0xC1, 0x85, 0xCD, 0x23, 0x54, 0xB3, 0x82, 0xF1, 0xA0, 0x41, 0x3F, 0xE0, 0xF9, 0x06, 0x70,
    0x58, 0x23, 0x9C, 0xDA, 0xE9, 0xA0, 0xC1, 0x3E, 0x2B, 0xE5, 0x57, 0xE1, 0x14, 0xCF, 0x70, 0xA2,
    0xB0, 0xC4, 0x1F, 0xAF, 0xD1, 0x3D, 0x86, 0xEB, 0x1C, 0xD3, 0x7F, 0xF9, 0x4D, 0x9E, 0x7B, 0xDF,
    0xC5, 0xD7, 0x83, 0x06, 0x1F, 0xAC, 0x07, 0xF8, 0xFF, 0x86, 0x45, 0xAE, 0x13, 0x83, 0x06, 0x8D,
    0xB6, 0x61, 0x89, 0x5B, 0xC4, 0xA0, 0x41, 0x44, 0x42, 0x3F, 0xB5, 0x55, 0x5B, 0x7B, 0xF9, 0x0B,
    0xED, 0x35, 0x31, 0x68, 0x30, 0xEA, 0xA2, 0xCB, 0x85, 0x97, 0xCD, 0x2C, 0x0C, 0xF2, 0x97, 0x7D,
    0xCC, 0xC7, 0x3D, 0x04, 0x44, 0xAC, 0x83, 0xF0, 0xA5, 0x75, 0xE4, 0x1E, 0xFE, 0x73, 0xAF, 0xF3,
    0xF3, 0xFE, 0xBF, 0x1B, 0xBB, 0x46, 0x9D, 0x17, 0x70, 0x03, 0xB8, 0x6A, 0xBF, 0x98, 0x75, 0x3B,
    0x57, 0x2F, 0xF0, 0xD0, 0x3D, 0xC2, 0x2F, 0xAA, 0xB0, 0x8B, 0x81, 0xE3, 0x5F, 0x4C, 0x07, 0x13,
    0xA7, 0x7F, 0x5F, 0x0D, 0x65, 0xE6, 0xE4, 0x31, 0xD8, 0x30, 0xBD, 0xFD, 0x5E, 0xED, 0x0E, 0x31,
    0x4D, 0x38, 0xEB, 0x6C, 0x75, 0x01, 0xE4, 0x42, 0x69, 0x4B, 0xB7, 0xB8, 0x0C, 0xB9, 0x35, 0x6C,
    0x51, 0x0C, 0x78, 0x77, 0x19, 0x4A, 0x27, 0x1A, 0x72, 0xEC, 0x65, 0x21, 0xC0, 0x54, 0x4D, 0xFF,
    0x1C, 0xA7, 0x99, 0x6E, 0x48, 0x06, 0x32, 0x69, 0xCF, 0xF0, 0xAE, 0x71, 0xD2, 0xE6, 0xFE, 0xA5,
    0xF1, 0xA2, 0xFE, 0x9B, 0xF7, 0xD5, 0xDA, 0xC1, 0x62, 0x5B, 0xDD, 0x1F, 0x83, 0x64, 0xBE, 0x82,
    0x07, 0x4E, 0xF5, 0x0B, 0x9C, 0xF6, 0xE5, 0x4F, 0xD4, 0xBF, 0x8C, 0x06, 0x6A, 0xC0, 0x0C, 0x12,
    0x22, 0x31, 0x0D, 0x2B, 0x8E, 0x58, 0xBF, 0x0F, 0xC7, 0x48, 0xA8, 0x6A, 0x40, 0x0D, 0x70, 0x50,
    0x11, 0x15, 0xE2, 0x29, 0xBD, 0x85, 0x7B, 0x92, 0x9B, 0xF8, 0x73, 0x70, 0x10, 0x4D, 0x1B, 0x93,
    0xB6, 0x5B, 0x0D, 0x13, 0xB8, 0xDC, 0x0C, 0x11, 0x15, 0xF2, 0xCB, 0x24, 0x94, 0x83, 0xCA, 0x82,
    0x5E, 0x01, 0xB3, 0x51, 0x6F, 0xB8, 0xC4, 0xE6, 0x8E, 0xA4, 0x0E, 0x88, 0x4C, 0xC3, 0x62, 0xB1,
    0xA4, 0x21, 0xAF, 0x1F, 0xD0, 0x6F, 0x16, 0x4F, 0xA7, 0x61, 0xDE, 0xAF, 0xE5, 0xC1, 0x4B, 0xAF,
    0x1D, 0x7A, 0x43, 0xF2, 0xE7, 0xFC, 0x85, 0xDA, 0x2B, 0x21, 0xE9, 0x5E, 0xA7, 0x40, 0x52, 0xFA,
    0xFD, 0x60, 0x24, 0x15, 0x17, 0xCA, 0x4D, 0x3C, 0x35, 0x70, 0xED, 0xC0, 0x02, 0x76, 0x1D, 0xE1,
    0x4F, 0x77, 0x4F, 0xFD, 0x3D, 0xC6, 0x5F, 0x03, 0xDB, 0x64, 0x4A, 0x1A, 0xE1, 0x66, 0x5D, 0x9E,
    0xF3, 0x82, 0x3D, 0x48, 0x1B, 0x27, 0x84, 0x56, 0x29, 0x76, 0x64, 0xB7, 0x04, 0x39, 0x85, 0x31,
    0x4C, 0x69, 0x1B, 0xB2, 0xA0, 0xE6, 0xBB, 0x06, 0x37, 0x31, 0xA2, 0x43, 0x9B, 0x7C, 0x6A, 0x03,
    0x5D, 0xB6, 0xF2, 0x68, 0x01, 0x02, 0x85, 0x01, 0x40, 0xD6, 0x88, 0x78, 0xA5, 0x68, 0x9A, 0x23,
    0xAB, 0xFC, 0xA9, 0x36, 0x67, 0x11, 0x29, 0xD7, 0x6D, 0xCE, 0x62, 0xDA, 0x09, 0x45, 0x9B, 0x60,
    0x1B, 0xCD, 0x46, 0x3F, 0xE2, 0x80, 0xC8, 0x2C, 0xAA, 0xF4, 0x98, 0x46, 0x57, 0xC1, 0x24, 0xB8,
    0xA3, 0xD1, 0xDF, 0x83, 0xF6, 0x8F, 0xC1, 0x63, 0xDA, 0xCB, 0x02, 0x1A, 0x64, 0xBB, 0xB2, 0x09,
    0x05, 0xC7, 0x0C, 0xE4, 0x53, 0x24, 0x58, 0x11, 0x30, 0x7A, 0x03, 0x3F, 0xE1, 0x24, 0x4B, 0x0B,
    0x34, 0x55, 0xAE, 0x16, 0x5C, 0x06, 0xE7, 0x36, 0x5A, 0x8C, 0x46, 0x79, 0x0D, 0x70, 0x40, 0xE8,
    0x3D, 0x6B, 0x52, 0xC1, 0x7C, 0xE5, 0xAA, 0x25, 0x57, 0x32, 0xC6, 0x0B, 0xDD, 0x58, 0x7B, 0xB3,
    0x4A, 0x5A, 0xAA, 0x02, 0x64, 0x7A, 0x1E, 0x0D, 0xD3, 0x45, 0xBF, 0xB4, 0x1F, 0x6B, 0x3A, 0x34,
    0x41, 0xBF, 0xB5, 0x57, 0x59, 0xBE, 0xBB, 0x3A, 0xA5, 0x1A, 0xB5, 0x7D, 0x3E, 0xA9, 0xEB, 0x54,
    0x2D, 0xCD, 0xD6, 0xFE, 0x64, 0x65, 0xEF, 0xEA, 0x8F, 0x6A, 0x3C, 0x78, 0x8E, 0xBF, 0x2D, 0x68,
    0x69, 0xEF, 0xE8, 0x6F, 0xB9, 0xB8, 0xBB, 0xB7, 0xE5, 0xA2, 0xBE, 0xAF, 0xCD, 0xCD, 0xB5, 0x88,
    0xCA, 0x07, 0xDB, 0x62, 0x46, 0xEE, 0xE9, 0x7B, 0xF9, 0x8E, 0xDC, 0x2B, 0xE3, 0x60, 0x62, 0xCD,
    0x97, 0x16, 0x6B, 0x53, 0xB1, 0x12, 0x2C, 0xBA, 0x5B, 0x9E, 0x45, 0x0B, 0x68, 0x65, 0x31, 0x3B,
    0x97, 0xE3, 0x5C, 0xB0, 0x82, 0xAC, 0x8C, 0x92, 0xD4, 0x3C, 0x1F, 0xBA, 0x83, 0x46, 0x6E, 0x02,
    0xBC, 0x66, 0xD9, 0x8F, 0x3C, 0xCC, 0xE9, 0xB4, 0xD6, 0xCD, 0x67, 0x16, 0xD3, 0x3B, 0x7A, 0x2D,
    0xA7, 0x73, 0x96, 0xD0, 0xCF, 0x13, 0x39, 0x8B, 0xF0, 0x83, 0x1E, 0x3E, 0x66, 0xE0, 0x32, 0xF4,
    0x93, 0xFE, 0x92, 0x78, 0x87, 0xC6, 0xC9, 0x7B, 0xC5, 0xFD, 0xD5, 0x94, 0x36, 0x4E, 0xDE, 0x12,
    0xE5, 0xAB, 0x2D, 0xF9, 0x00, 0xEA, 0x9D, 0xF9, 0x16, 0x31, 0x76, 0xB5, 0xE5, 0x1F, 0xBD, 0x89,
    0x9F, 0xDD, 0x40, 0x57, 0x01, 0x41, 0xBE, 0x18, 0xC7, 0xBB, 0x85, 0x1F, 0x81, 0x98, 0x93, 0x07,
    0x7D, 0x7D, 0x7F, 0x10, 0x68, 0x2C, 0xFF, 0x0A, 0x5B, 0x4F, 0x8A, 0x77, 0x69, 0x32, 0xBB, 0x7A,
    0x62, 0x6C, 0x29, 0xA6, 0xD5, 0x1A, 0x03, 0x02, 0xB4, 0x15, 0xF9, 0x0D, 0xFD, 0x25, 0x80, 0xDC,
    0xB9, 0x60, 0xF2, 0x19, 0x00, 0xEC, 0x87, 0xC5, 0x1E, 0xDE, 0x55, 0x9B, 0x78, 0x63, 0x3B, 0x2B,
    0x52, 0x66, 0x12, 0x54, 0x30, 0xA8, 0x16, 0x3B, 0xB4, 0x34, 0x1E, 0x86, 0x0C, 0xBF, 0x78, 0xA4,
    0x8F, 0xB0, 0x16, 0x5E, 0x90, 0x30, 0x1D, 0xDD, 0xC0, 0x0A, 0x19, 0xD2, 0xAC, 0x1D, 0xF2, 0x4C,
    0x8C, 0xB5, 0x2F, 0xA8, 0xD0, 0xAC, 0x1D, 0x13, 0xAB, 0xA3, 0xBE, 0x60, 0x01, 0xA4, 0xA1, 0xB1,
    0xC2, 0xE4, 0xE4, 0x1A, 0xBA, 0xB7, 0x20, 0xB5, 0x60, 0x4D, 0xB3, 0x92, 0x65, 0x14, 0xA1, 0x53,
    0xD7, 0x7A, 0x93, 0xA1, 0x3A, 0xF6, 0x7E, 0x4A, 0xA7, 0xA2, 0x0F, 0xEE, 0xCE, 0xD7, 0x08, 0x17,
    0x4A, 0xED, 0x91, 0x50, 0x7A, 0x7F, 0x4C, 0xB8, 0xC8, 0x3B, 0xD6, 0xAD, 0x19, 0x44, 0x75, 0x8A,
    0xC3, 0x8D, 0x51, 0xE4, 0xAA, 0x2D, 0xF1, 0x3B, 0xD9, 0x6E, 0xB4, 0xE2, 0x22, 0x1E, 0x13, 0x51,
    0xF5, 0xF9, 0x54, 0xB7, 0x79, 0xA9, 0xE0, 0x41, 0x7F, 0xBD, 0x10, 0x87, 0xED, 0x7B, 0x01, 0x9C,
    0xF5, 0x5F, 0x1F, 0x2C, 0x52, 0x15, 0x35, 0x4A, 0x5B, 0x42, 0x94, 0x8F, 0x86, 0x91, 0x88, 0xD5,
    0x51, 0xE5, 0x51, 0x16, 0x9B, 0x4E, 0x37, 0x45, 0xED, 0x6C, 0x12, 0x00, 0x6E, 0x5D, 0xCD, 0x54,
    0x7A, 0xAA, 0xA1, 0x12, 0x79, 0x63, 0x7A, 0x04, 0x86, 0xAE, 0xE3, 0x98, 0x7A, 0xFE, 0x38, 0xC2,
    0xD2, 0x12, 0x7C, 0xD5, 0x78, 0x2D, 0xDA, 0xDE, 0xE0, 0x4B, 0xF8, 0xDD, 0xC2, 0x18, 0x00, 0x94,
    0x79, 0xFC, 0x0E, 0xC1, 0x04, 0xAE, 0xF5, 0x2D, 0xB3, 0xDA, 0x20, 0x07, 0x40, 0xBF, 0x18, 0x3E,
    0xDE, 0x78, 0x69, 0x45, 0xBE, 0x3F, 0x4E, 0x4B, 0x9F, 0xAD, 0x20, 0x6A, 0x41, 0x07, 0x1B, 0x63,
    0xEF, 0xB8, 0x75, 0xA4, 0xA9, 0x44, 0x0E, 0x16, 0x7A, 0x2E, 0x7A, 0x8B, 0x18, 0x5B, 0xA3, 0x8C,
    0xB8, 0x93, 0x82, 0x97, 0x2A, 0x73, 0x50, 0x9A, 0x85, 0xCF, 0x22, 0x6B, 0x6C, 0xF0, 0x53, 0xCB,
    0x88, 0x06, 0xF4, 0x6D, 0x18, 0x36, 0x5B, 0xB2, 0xFD, 0xAF, 0x30, 0x8B, 0x30, 0x34, 0x30, 0x2A,
    0xCD, 0x59, 0x96, 0x7B, 0x1B, 0x5E, 0x18, 0x0D, 0xD3, 0xC4, 0x7E, 0xE7, 0x39, 0x52, 0xCB, 0x44,
    0x22, 0xAA, 0x53, 0x87, 0xEC, 0x49, 0x7A, 0xF5, 0x56, 0xD1, 0xFE, 0x63, 0x69, 0xB3, 0x82, 0x34,
    0x81, 0x95, 0xCF, 0x4E, 0xC2, 0x77, 0xAC, 0x18, 0x00, 0x2E, 0x5B, 0x73, 0x63, 0xC5, 0x81, 0xE4,
    0xC4, 0x7C, 0xEE, 0xE7, 0xE7, 0x04, 0x1A, 0xFA, 0x29, 0x8E, 0xC1, 0x39, 0x5A, 0x3F, 0xF3, 0x41,
    0x3A, 0xDB, 0x3F, 0x79, 0x05, 0xC2, 0xAD, 0x8B, 0x25, 0x30, 0xE8, 0xE4, 0xFD, 0x0C, 0xFB, 0xD1,
    0x8A, 0x65, 0x8D, 0x53, 0xC8, 0x06, 0xB2, 0xAB, 0x2C, 0x2F, 0xAD, 0xEC, 0x3E, 0xAC, 0x24, 0xAA,
    0xD3, 0x27, 0x46, 0xAB, 0x34, 0x9E, 0x1E, 0x61, 0x85, 0x43, 0xB5, 0x23, 0xEB, 0x7B, 0x8E, 0x59,
    0x2A, 0xAA, 0x56, 0xB1, 0xCC, 0x21, 0x34, 0x1B, 0xCD, 0xE2, 0x38, 0xF5, 0x69, 0x42, 0xAC, 0x83,
    0x90, 0x9E, 0xFD, 0x6C, 0xB9, 0x10, 0x7C, 0xA3, 0xD8, 0x81, 0x5A, 0x4C, 0x54, 0xCD, 0xEE, 0xC6,
    0xE1, 0xC6, 0x44, 0xBF, 0xA5, 0x48, 0x97, 0x3B, 0xE7, 0x59, 0x8C, 0x76, 0x47, 0x8D, 0x15, 0xA3,
    0xB6, 0xBE, 0x85, 0x59, 0x33, 0x05, 0xBD, 0xBF, 0xD9, 0x3E, 0x64, 0x1A, 0x71, 0x31, 0x4E, 0x73,
    0x3C, 0x7D, 0x8B, 0xAC, 0xA2, 0x8B, 0x8C, 0x0B, 0x96, 0xA0, 0x57, 0x30, 0x26, 0x4D, 0x02, 0x90,
    0x26, 0x4F, 0xB7, 0x4A, 0xC4, 0xAD, 0x80, 0x47, 0xDD, 0xC0, 0x3F, 0xE6, 0xFB, 0x68, 0xDB, 0xC0,
    0x19, 0xBD, 0xEA, 0x76, 0x17, 0xBD, 0x05, 0x45, 0x5C, 0x40, 0x64, 0x2B, 0x46, 0x4F, 0x93, 0x2A,
    0x70, 0x46, 0x6D, 0x5D, 0x63, 0xB3, 0xE6, 0xAB, 0xBC, 0xF2, 0x6E, 0x5C, 0xEB, 0x3B, 0x04, 0xF4,
    0xD0, 0xEB, 0xD4, 0xBA, 0xF0, 0xFD, 0x85, 0x05, 0xFD, 0xEA, 0x05, 0x91, 0x61, 0x73, 0xB8, 0xB5,
    0x04, 0xEA, 0xF5, 0x0C, 0x36, 0x15, 0x8D, 0x9E, 0x69, 0xCE, 0xAC, 0x59, 0x12, 0xB2, 0x26, 0xAB,
    0x17, 0x0B, 0xC0, 0x22, 0xB8, 0x91, 0x03, 0x76, 0xF1, 0x44, 0x0D, 0x49, 0xA8, 0x85, 0x87, 0x70,
    0x34, 0x26, 0xAA, 0xBC, 0xDA, 0x7A, 0x66, 0xDE, 0x14, 0x22, 0x94, 0xFB, 0x95, 0xCC, 0xCC, 0x2F,
    0xFF, 0x75, 0x76, 0x66, 0xED, 0x0A, 0x56, 0x7E, 0x9B, 0xC2, 0xE9, 0x8F, 0x4C, 0x6C, 0x5B, 0x8F,
    0xB1, 0xCB, 0xCD, 0x63, 0xAC, 0x96, 0x2C, 0x5D, 0x96, 0xC9, 0xD2, 0xA3, 0x09, 0x92, 0x41, 0x35,
    0xA6, 0x71, 0xD3, 0xC6, 0x3A, 0x4C, 0x82, 0x29, 0x49, 0x8F, 0x3C, 0x5C, 0x60, 0x3D, 0x09, 0x2D,
    0x0F, 0x27, 0x43, 0x7A, 0x50, 0x30, 0x17, 0x1A, 0x2D, 0xE3, 0x69, 0x39, 0x44, 0x04, 0xCD, 0x8C,
    0xC8, 0xD1, 0x47, 0x78, 0xDC, 0x22, 0x3C, 0x22, 0x1D, 0x11, 0x1B, 0x76, 0x23, 0x30, 0xDD, 0x42,
    0x86, 0xD4, 0xC3, 0x36, 0xA6, 0x42, 0x06, 0x6B, 0x88, 0x14, 0x18, 0x2E, 0xC5, 0xE9, 0x34, 0x4E,
    0xEE, 0xFB, 0x32, 0x8C, 0xA7, 0x69, 0x65, 0x95, 0xB6, 0xAC, 0xDA, 0x47, 0x0E, 0x4E, 0x03, 0x57,
    0xA6, 0x38, 0x0E, 0xA3, 0x4A, 0xD2, 0xE0, 0x76, 0x99, 0xFF, 0xA4, 0x66, 0xC3, 0xAB, 0x90, 0xE7,
    0x4C, 0xB8, 0x47, 0x27, 0x79, 0xE2, 0xAD, 0xDE, 0xA2, 0x1F, 0x9A, 0xF3, 0x2B, 0xF0, 0x62, 0xD4,
    0xFB, 0x95, 0x17, 0x2E, 0x51, 0xB4, 0x0F, 0x82, 0x00, 0x3A, 0x1F, 0x82, 0x2F, 0x0B, 0x01, 0x5B,
    0x29, 0xAC, 0x56, 0x02, 0x27, 0xF9, 0x26, 0x9A, 0xC4, 0x8C, 0x80, 0xDE, 0x10, 0xC0, 0xDA, 0x56,
    0x11, 0xC1, 0x96, 0xBF, 0x7B, 0x09, 0xF1, 0x27, 0x29, 0x57, 0xF6, 0x93, 0x84, 0xD9, 0xE6, 0xFA,
    0xDA, 0x9D, 0xC6, 0xC9, 0x0F, 0x5C, 0x01, 0x43, 0x0D, 0x6F, 0x8A, 0x5A, 0xBB, 0x32, 0x13, 0x4C,
    0x89, 0x8D, 0x63, 0x32, 0xA3, 0xCB, 0x86, 0x05, 0x6E, 0x64, 0xE4, 0xCF, 0xE2, 0x10, 0xE2, 0xDC,
    0xA0, 0xF1, 0x63, 0x10, 0x32, 0xA1, 0x81, 0x9A, 0x96, 0xA6, 0xCA, 0x35, 0x4B, 0x33, 0xD5, 0xA7,
    0xB9, 0x0E, 0xEB, 0x61, 0x26, 0xA2, 0x0C, 0x25, 0xA8, 0x93, 0x52, 0x13, 0x4E, 0x61, 0xEC, 0x8D,
    0xB7, 0xC0, 0x49, 0x81, 0x89, 0xBE, 0xA8, 0x4E, 0xE7, 0xE4, 0xB0, 0x6E, 0xE8, 0xAC, 0x75, 0xC8,
    0x09, 0x14, 0xD1, 0x02, 0x88, 0x0A, 0xF5, 0xBC, 0xD5, 0x16, 0xA3, 0xED, 0x01, 0x73, 0x3D, 0x02,
    0x02, 0x41, 0x72, 0xED, 0x6F, 0x22, 0xA8, 0x1D, 0x8A, 0xC4, 0xF0, 0x2D, 0xFE, 0x05, 0x15, 0xA2,
    0xEE, 0xD0, 0xED, 0xC3, 0xF7, 0x98, 0x39, 0xD9, 0x0F, 0xFE, 0x04, 0x44, 0x66, 0xF6, 0xF0, 0x23,
    0xDE, 0xE4, 0x1D, 0x46, 0x21, 0x8C, 0xF0, 0xBA, 0xA5, 0x1F, 0x12, 0x78, 0x0E, 0xDE, 0x71, 0x94,
    0x3F, 0x50, 0xEE, 0xA9, 0x4A, 0x3C, 0x95, 0xC5, 0x14, 0x8E, 0xF0, 0x23, 0x90, 0x16, 0xEE, 0x45,
    0x37, 0xB9, 0xB4, 0x51, 0xAE, 0xF4, 0x82, 0x2B, 0x9D, 0xB1, 0xE4, 0xA8, 0x44, 0x94, 0x5F, 0x70,
    0xD6, 0xE0, 0x0C, 0xB8, 0x53, 0xFE, 0xC0, 0xFE, 0xDA, 0x26, 0x7E, 0x54, 0x49, 0x9A, 0xEE, 0xF0,
    0xCE, 0x80, 0xAA, 0x8A, 0xA6, 0xA6, 0xE0, 0x36, 0xB9, 0xB3, 0x11, 0x14, 0x99, 0x59, 0xA3, 0x56,
    0xBF, 0x61, 0x48, 0x96, 0x59, 0x9C, 0xE0, 0xAC, 0xC4, 0x11, 0x35, 0x41, 0xD1, 0x0C, 0x87, 0x69,
    0x66, 0xCD, 0xA1, 0x11, 0x84, 0xCE, 0x53, 0x50, 0xD2, 0x6A, 0x62, 0xD4, 0x2E, 0xFF, 0x6C, 0x81,
    0x6F, 0xC0, 0x0E, 0x41, 0xE1, 0x38, 0x89, 0xE1, 0xCA, 0x39, 0x76, 0x6B, 0x94, 0x92, 0xDB, 0xC9,
    0x91, 0x44, 0xC0, 0xFE, 0x45, 0xF9, 0x48, 0x51, 0x2A, 0x38, 0xBD, 0xC0, 0x4A, 0xE1, 0x89, 0x00,
    0x5A, 0x30, 0x62, 0x75, 0x67, 0x07, 0xBA, 0xBD, 0x9F, 0xA9, 0xDD, 0xD2, 0xDB, 0xAF, 0x80, 0x33,
    0x4E, 0xE3, 0xFB, 0xBA, 0x88, 0xFC, 0xAC, 0xAE, 0x8B, 0x3A, 0x05, 0xDB, 0x63, 0xE7, 0xCB, 0x67,
    0xBC, 0xE6, 0x06, 0xA3, 0xCD, 0xE1, 0x94, 0x58, 0x4F, 0x0B, 0x56, 0x82, 0x1C, 0x73, 0x72, 0x5D,
    0x7E, 0xA5, 0xA7, 0x49, 0x52, 0xEE, 0x69, 0x02, 0x2C, 0xC8, 0xE7, 0x59, 0x6D, 0x73, 0x32, 0x22,
    0x1C, 0x2B, 0xE8, 0x1A, 0x46, 0x90, 0x56, 0xC8, 0xDF, 0xDE, 0x81, 0xC8, 0x50, 0x55, 0xA2, 0xF6,
    0x5A, 0xF8, 0x4B, 0xAF, 0x18, 0x75, 0x95, 0x92, 0x3D, 0xEC, 0x98, 0x45, 0xAC, 0x7D, 0x54, 0x26,
    0x2F, 0xF4, 0x86, 0xCF, 0x58, 0xFC, 0xBD, 0x9F, 0xB5, 0xBF, 0x63, 0xBE, 0x1C, 0xB7, 0xBF, 0x65,
    0xD2, 0xC5, 0xF9, 0x00, 0x2E, 0x06, 0x34, 0x89, 0x68, 0xC9, 0x28, 0x86, 0xDD, 0xC5, 0xCF, 0x88,
    0xC8, 0xB0, 0x2D, 0x61, 0x81, 0xC8, 0x06, 0x26, 0x9C, 0xF8, 0xC6, 0x0B, 0x53, 0xBF, 0xF1, 0xB8,
    0x51, 0xBC, 0xC7, 0x2F, 0x32, 0xA6, 0xDF, 0x3B, 0x82, 0xD5, 0x02, 0x6F, 0xB5, 0xC2, 0x7A, 0xA1,
    0xBE, 0xAA, 0x0E, 0x29, 0xF2, 0x57, 0xED, 0xBC, 0xEC, 0xE4, 0x3E, 0xF6, 0xED, 0x21, 0x52, 0x9C,
    0xC9, 0xDC, 0xA4, 0xDE, 0x95, 0xFF, 0x3B, 0xF8, 0x6A, 0x86, 0xBB, 0x77, 0x25, 0xF2, 0x81, 0xE2,
    0x1E, 0xBF, 0x5E, 0xBC, 0xD2, 0x36, 0x03, 0x6B, 0xB9, 0x18, 0xB3, 0xA6, 0x69, 0xAB, 0x4C, 0xF5,
    0x10, 0xA9, 0x5A, 0x9B, 0xEF, 0x18, 0x1F, 0x7F, 0x5B, 0xD0, 0x29, 0x04, 0xF4, 0x9B, 0xE8, 0x3E,
    0xE0, 0xF9, 0x14, 0x91, 0xD2, 0xDD, 0x77, 0xAD, 0x33, 0x62, 0x89, 0xFD, 0x95, 0x05, 0x22, 0x9F,
    0x12, 0xD2, 0xCE, 0x41, 0x65, 0x45, 0xE5, 0xE1, 0x58, 0x04, 0x43, 0xE6, 0x99, 0x11, 0x75, 0x4F,
    0x3E, 0x33, 0x13, 0x30, 0x02, 0xA9, 0x70, 0xC8, 0x50, 0x90, 0x58, 0x4A, 0x65, 0xB2, 0x0A, 0x28,
    0x08, 0xDF, 0x62, 0xF9, 0x72, 0x89, 0x0A, 0x8E, 0xE6, 0xB4, 0x0D, 0x45, 0x49, 0x02, 0x69, 0x2A,
    0x89, 0x58, 0x66, 0xE4, 0x12, 0x09, 0xEE, 0xCD, 0x3B, 0xA5, 0xE5, 0x23, 0x12, 0x06, 0xCF, 0xB7,
    0xF0, 0x26, 0xD7, 0x9F, 0x98, 0x87, 0x32, 0x0D, 0x56, 0x36, 0xC1, 0x64, 0xD5, 0x50, 0x62, 0xCE,
    0xA0, 0x41, 0xF3, 0xA8, 0x80, 0x13, 0x3E, 0x12, 0x52, 0x8F, 0x7F, 0x01, 0x75, 0x44, 0xD7, 0xBD,
    0xA9, 0xB5, 0x2C, 0x8E, 0x87, 0x38, 0xF3, 0xE6, 0xE9, 0x74, 0xAB, 0x62, 0xE2, 0x2F, 0x63, 0x8E,
    0xEA, 0xA3, 0xBC, 0x73, 0xF1, 0x82, 0x10, 0xE8, 0x4D, 0x04, 0x58, 0x83, 0x6B, 0xD1, 0xAB, 0x5E,
    0x83, 0x3E, 0x8F, 0x11, 0x39, 0x3C, 0xF2, 0x31, 0x8F, 0x3C, 0x88, 0x7E, 0x77, 0x10, 0x6A, 0x75,
    0xDC, 0x8F, 0xC1, 0x90, 0x28, 0xA4, 0xCD, 0xC6, 0xE6, 0xF3, 0x86, 0xA0, 0x6D, 0x11, 0x57, 0xA6,
    0x45, 0x03, 0x8B, 0x10, 0xE8, 0x02, 0xE0, 0x77, 0xE5, 0x3B, 0x3E, 0xE0, 0x55, 0x83, 0x3F, 0x7A,
    0xA3, 0x8C, 0xA4, 0x4C, 0xEC, 0x06, 0xBF, 0x68, 0x96, 0xB9, 0x95, 0x94, 0x94, 0x92, 0xC9, 0x8D,
    0x6E, 0xC6, 0x6A, 0x0A, 0x1D, 0x0F, 0x00, 0x8F, 0xE5, 0xD8, 0x1F, 0xB7, 0x44, 0xCA, 0x2E, 0x4B,
    0x6F, 0x4A, 0x0C, 0x13, 0x24, 0x65, 0x7D, 0x2F, 0x0D, 0x48, 0x4B, 0xBB, 0xF5, 0x23, 0xF9, 0x5A,
    0xB9, 0xA8, 0xC4, 0x6C, 0x4D, 0x64, 0x1E, 0x1F, 0x68, 0x1A, 0xB4, 0x4A, 0x95, 0x79, 0x3D, 0x58,
    0x36, 0x32, 0x04, 0x22, 0x86, 0xAC, 0x70, 0x81, 0x77, 0x51, 0x8A, 0xBB, 0x64, 0x1F, 0x58, 0xC2,
    0xFD, 0x87, 0x09, 0x31, 0xAF, 0xE3, 0xF9, 0x9C, 0xE0, 0xA9, 0x3E, 0xBA, 0x47, 0xA3, 0x4E, 0xD2,
    0xF7, 0x48, 0xBE, 0x48, 0xB5, 0x9A, 0x85, 0xD2, 0x6D, 0xC0, 0x3D, 0x98, 0x1C, 0x43, 0xCB, 0x9C,
    0x0D, 0x9C, 0xA1, 0x8A, 0x13, 0x1C, 0xE4, 0x02, 0xDE, 0x65, 0x0A, 0xC3, 0x97, 0xCC, 0x61, 0xA1,
    0xBC, 0x02, 0xFC, 0x21, 0x02, 0x94, 0x4A, 0x34, 0x7C, 0x34, 0x1F, 0xE7, 0x60, 0x92, 0xEF, 0xEF,
    0x56, 0x4A, 0x96, 0x45, 0x12, 0x35, 0x37, 0xC7, 0x9A, 0x90, 0x1E, 0xE4, 0xDA, 0x23, 0xA2, 0xDF,
    0x23, 0x8A, 0x95, 0x2D, 0xD3, 0x07, 0x9F, 0x4D, 0x8F, 0xA1, 0xF7, 0x20, 0x75, 0xAF, 0xE7, 0x63,
    0x5E, 0xBA, 0x65, 0xF4, 0x35, 0x8B, 0xFF, 0xB7, 0xA6, 0x0D, 0xE0, 0xD8, 0x2D, 0x97, 0xC4, 0xA8,
    0xD7, 0x2A, 0x17, 0x8E, 0x6D, 0x83, 0x2F, 0x20, 0x9E, 0xBE, 0x82, 0x08, 0x0F, 0xE5, 0x7E, 0x0D,
    0x35, 0xB0, 0x88, 0xE0, 0x4B, 0x31, 0x61, 0x6C, 0xE1, 0x3F, 0x37, 0x28, 0x09, 0x63, 0x15, 0xFB,
    0x83, 0x35, 0xEA, 0x7A, 0x8E, 0x95, 0xD5, 0x27, 0xBE, 0x2A, 0x63, 0xD8, 0x38, 0x9C, 0xD6, 0xA2,
    0x9C, 0x32, 0x2A, 0x50, 0x5B, 0xDB, 0x0F, 0xAE, 0x85, 0xD4, 0x9A, 0x33, 0x9E, 0x98, 0x18, 0x01,
    0xEE, 0x0C, 0x10, 0x87, 0x37, 0x4F, 0xE8, 0x47, 0x53, 0xB6, 0xF2, 0x1E, 0x3C, 0x70, 0x29, 0xEB,
    0x94, 0xF9, 0x65, 0x6F, 0xA7, 0x5A, 0x62, 0xFE, 0x68, 0xA5, 0x09, 0x8F, 0x12, 0xA8, 0x7A, 0xF2,
    0x9A, 0x88, 0x6B, 0xF8, 0x28, 0x35, 0x2D, 0x7F, 0x7B, 0x03, 0x21, 0xF8, 0xE4, 0xDD, 0x3F, 0xEE,
    0xA4, 0xF0, 0x64, 0xF7, 0x5F, 0x40, 0xAC, 0x85, 0xB3, 0x8B, 0xF5, 0xE6, 0xF5, 0xE0, 0x96, 0x15,
    0x54, 0x3D, 0xFB, 0x3F, 0xE2, 0x7F, 0x61, 0x3B, 0x44, 0x52, 0xD1, 0x18, 0xF9, 0xF0, 0x59, 0xD7,
    0xA4, 0x93, 0xB0, 0x6E, 0xF8, 0x5F, 0x65, 0x58, 0x7F, 0x51, 0x98, 0xE9, 0x5F, 0x50, 0x83, 0xBA,
    0x5E, 0xF7, 0xE0, 0x81, 0x15, 0xA5, 0x41, 0xAA, 0xBE, 0xA5, 0x62, 0x3E, 0xC4, 0x2E, 0x0C, 0xF5,
    0x07, 0xB3, 0xFD, 0xAB, 0xFD, 0x59, 0x7B, 0xFF, 0xDF, 0xBF, 0x74, 0x8F, 0xC9, 0x6C, 0xAF, 0x9E,
    0x78, 0xA4, 0x4F, 0x44, 0xD1, 0x63, 0xCE, 0x9C, 0x2D, 0xFD, 0x1D, 0xAA, 0x7B, 0x34, 0xDB, 0x13,
    0x83, 0xFF, 0xC1, 0x2F, 0x80, 0x03, 0xFE, 0x1E, 0x2B, 0xBB, 0xFF, 0xDE, 0x2F, 0x7B, 0xE4, 0xC0,
    0x36, 0x63, 0x6F, 0x93, 0x51, 0x90, 0x8C, 0xE8, 0xCC, 0xA3, 0x09, 0x1C, 0x61, 0x41, 0x30, 0x32,
    0xFC, 0x49, 0x48, 0xCB, 0x52, 0x29, 0xED, 0x48, 0x69, 0x77, 0xAF, 0xBE, 0xF8, 0x58, 0x15, 0x1F,
    0xE7, 0xC5, 0xB6, 0x43, 0xDA, 0x24, 0x73, 0x70, 0x47, 0xD6, 0xFE, 0xEC, 0x65, 0x78, 0x60, 0x1D,
    0x5C, 0x75, 0x0F, 0x7E, 0x3E, 0x2A, 0x2F, 0xC7, 0x4B, 0xAB, 0xDB, 0x9D, 0xBD, 0xA0, 0x3F, 0x87,
    0xFC, 0xE7, 0xC5, 0x6C, 0x5F, 0xE6, 0x28, 0x32, 0xE0, 0xC6, 0x82, 0x14, 0xE0, 0x2B, 0x79, 0xF7,
    0xD0, 0xE8, 0x68, 0x38, 0xA5, 0xB6, 0x8F, 0xB1, 0xD4, 0x98, 0x3E, 0x81, 0xE1, 0xE8, 0xEA, 0x80,
    0x9B, 0x55, 0x14, 0xFF, 0xA1, 0xCD, 0x1E, 0xD5, 0x34, 0x3B, 0x7F, 0x61, 0xBD, 0xB4, 0xF6, 0xAD,
    0xFD, 0x36, 0xFE, 0xE3, 0xB6, 0x0F, 0x67, 0x87, 0xD4, 0xF6, 0xBA, 0xCF, 0x88, 0x79, 0xF6, 0xED,
    0x77, 0x1F, 0x07, 0x9F, 0x3E, 0xD9, 0x8C, 0x9C, 0xB6, 0x63, 0xB3, 0xCD, 0xD6, 0x3E, 0x77, 0x3E,
    0xD9, 0x84, 0x60, 0x78, 0x21, 0xB6, 0x72, 0x52, 0x7B, 0xF2, 0x5B, 0xA5, 0x61, 0x74, 0xEC, 0xD7,
    0xFC, 0x63, 0x29, 0x19, 0x6C, 0xB8, 0x88, 0xE0, 0x88, 0x02, 0xD2, 0x6A, 0xF0, 0xB3, 0x80, 0x84,
    0x9A, 0x90, 0x1F, 0xEA, 0x73, 0x9A, 0x90, 0x7C, 0xCF, 0xBF, 0xCE, 0xCF, 0x65, 0x20, 0x60, 0x22,
    0x07, 0x7A, 0x14, 0x69, 0x36, 0x88, 0x96, 0x61, 0xE8, 0x0C, 0x97, 0xE9, 0xCD, 0x80, 0x29, 0x03,
    0x85, 0x39, 0x0D, 0xBA, 0xCE, 0xF8, 0xC2, 0xBF, 0x01, 0xAD, 0x75, 0xA0, 0xB2, 0x9A, 0x0E, 0x3A,
    0x0E, 0xF4, 0xD3, 0xD9, 0xE0, 0xD3, 0xB9, 0x33, 0x83, 0xC7, 0x1E, 0x1E, 0x2F, 0x93, 0x7F, 0x48,
    0xB1, 0x3A, 0x9F, 0x7F, 0x43, 0x1E, 0xA9, 0x10, 0xEF, 0x49, 0x27, 0xFC, 0xC1, 0x1F, 0xC2, 0x67,
    0x48, 0x35, 0xF6, 0xF6, 0xDD, 0x4F, 0x1F, 0xE9, 0xBB, 0x8F, 0x3F, 0x9C, 0xD1, 0x9F, 0x9F, 0x3E,
    0xBC, 0xC7, 0x9F, 0xFE, 0x93, 0x09, 0x94, 0xEC, 0x7C, 0x46, 0xFF, 0xAD, 0x19, 0xB4, 0x6E, 0x85,
    0xC9, 0xB5, 0x72, 0xAF, 0x99, 0xA9, 0x9F, 0xFD, 0x10, 0xFA, 0xF4, 0xF3, 0xBB, 0x9B, 0x37, 0x63,
    0xD4, 0x58, 0x17, 0x1F, 0xF8, 0xE9, 0xA8, 0x99, 0xE6, 0x9F, 0x7C, 0xCC, 0x88, 0xCF, 0x69, 0xA6,
    0x03, 0x9E, 0xC5, 0xA9, 0x6D, 0xF7, 0xD2, 0x16, 0xBC, 0x7B, 0xF8, 0xDC, 0x6B, 0xEE, 0x7E, 0x7A,
    0xFE, 0xEA, 0xA4, 0x61, 0x9F, 0xEF, 0x4E, 0x1D, 0xFD, 0x79, 0x73, 0xA4, 0x3F, 0xBD, 0xB5, 0x9F,
    0xDB, 0x3D, 0xFB, 0x39, 0x4E, 0xC1, 0x3E, 0x40, 0xF4, 0x8A, 0x7E, 0x87, 0x19, 0xFD, 0x3C, 0xA1,
    0x9F, 0x53, 0xFE, 0xD9, 0xA0, 0x9F, 0x97, 0xCB, 0x98, 0x1E, 0x1A, 0x76, 0x03, 0x0F, 0xCF, 0xF6,
    0x5F, 0xF6, 0xED, 0xF5, 0xA7, 0xD1, 0xF9, 0xDA, 0x1C, 0x53, 0x94, 0x2D, 0xCE, 0x70, 0x42, 0x35,
    0xA3, 0xD6, 0x6D, 0x30, 0x69, 0x3E, 0x8D, 0xBE, 0x7C, 0x79, 0x1A, 0xB9, 0x0C, 0x17, 0xF0, 0x67,
    0x6A, 0xA4, 0xE1, 0xB0, 0x69, 0xFF, 0x1A, 0x2B, 0x09, 0xC1, 0x1F, 0xA3, 0x75, 0xF8, 0x93, 0xD8,
    0xAD, 0xFE, 0x13, 0xF2, 0xD0, 0xB3, 0xB0, 0x0A, 0xEE, 0xC4, 0x0B, 0x88, 0x45, 0x3B, 0x95, 0x9A,
    0xC4, 0x48, 0x50, 0x50, 0x32, 0x9C, 0x29, 0x57, 0x3E, 0x4D, 0x12, 0x5F, 0xC0, 0xDD, 0xD6, 0x6E,
    0xED, 0xD8, 0x24, 0x14, 0x24, 0x37, 0xF4, 0xAA, 0x87, 0x6E, 0x6E, 0x40, 0x56, 0xC7, 0xCF, 0x9F,
    0xE3, 0x17, 0x7F, 0x40, 0x9F, 0x47, 0x2E, 0xD8, 0x3D, 0x7F, 0x30, 0xB0, 0xC9, 0x8F, 0x72, 0xB9,
    0xB0, 0x4F, 0xED, 0xEF, 0xE4, 0x47, 0xCF, 0x7E, 0x0F, 0x07, 0x29, 0x2F, 0xB9, 0xB1, 0x9D, 0xCD,
    0x3A, 0x2B, 0x0F, 0xE5, 0xF1, 0x05, 0xF7, 0x60, 0xEF, 0x10, 0x9C, 0x75, 0x9B, 0xAD, 0x5E, 0x3E,
    0x7A, 0xEE, 0xCD, 0xBA, 0xF1, 0x33, 0x63, 0x02, 0x98, 0x73, 0xE4, 0x52, 0xEC, 0x43, 0x2B, 0xDB,
    0x19, 0xD8, 0x56, 0x45, 0x4B, 0xD4, 0x38, 0xA1, 0xA2, 0xBC, 0x45, 0xAE, 0xB7, 0x63, 0x2B, 0xDE,
    0xC8, 0xEE, 0xF3, 0xC7, 0x7C, 0x32, 0x61, 0x42, 0x5B, 0x1A, 0xF0, 0x52, 0x2A, 0xCC, 0x9B, 0xC8,
    0x6B, 0x63, 0xA0, 0x08, 0x04, 0xCD, 0x9B, 0x82, 0x8A, 0xD8, 0x97, 0xC1, 0x44, 0x58, 0x8D, 0x2D,
    0x6D, 0x51, 0x51, 0xDE, 0x12, 0xD7, 0x33, 0x06, 0xA3, 0xD6, 0x2A, 0x33, 0xD6, 0x16, 0x33, 0xCF,
    0x9C, 0x0B, 0x8D, 0x35, 0x76, 0xA9, 0xBD, 0x70, 0x68, 0x85, 0x6D, 0x7B, 0xE7, 0x62, 0x07, 0x2C,
    0x89, 0x34, 0x69, 0xB6, 0x66, 0x34, 0x82, 0x38, 0x96, 0xB4, 0x99, 0xE4, 0x58, 0x9B, 0xB8, 0x73,
    0x6F, 0xD1, 0xCC, 0x71, 0xF2, 0xBA, 0x68, 0x5D, 0x89, 0x03, 0xD2, 0xD8, 0xF5, 0xA7, 0xCE, 0x39,
    0xB7, 0xA7, 0xC4, 0x01, 0x7B, 0xE7, 0xFA, 0x53, 0xF7, 0x5C, 0xBF, 0x20, 0xA6, 0xDD, 0x5E, 0xB7,
    0x5C, 0xF2, 0x38, 0x6C, 0xDA, 0xB6, 0x89, 0x8F, 0xE4, 0x7A, 0xD4, 0x0C, 0xC6, 0xCE, 0x85, 0x93,
    0xB5, 0x6E, 0x79, 0xC7, 0x0F, 0xB0, 0xCF, 0x28, 0xF2, 0x0B, 0x91, 0x5E, 0x70, 0x82, 0xF8, 0xF9,
    0xEC, 0x97, 0xB7, 0x03, 0xBB, 0xF0, 0x6C, 0x52, 0x53, 0x28, 0x7C, 0x9B, 0xEE, 0x9C, 0x0C, 0x33,
    0x3F, 0x00, 0x0A, 0xC5, 0x92, 0x71, 0xEB, 0xFE, 0x20, 0xDF, 0xB9, 0x23, 0x78, 0xF7, 0x67, 0xBE,
    0xDA, 0xBC, 0x4D, 0x1B, 0xA7, 0x33, 0x30, 0xC4, 0x17, 0x0F, 0xB8, 0x5F, 0x29, 0xC1, 0xA1, 0xCD,
    0x5F, 0xDB, 0x3B, 0x4D, 0x7C, 0x7D, 0x6A, 0x5B, 0x84, 0xD1, 0x3D, 0x9B, 0xEB, 0x98, 0x3C, 0x5E,
    0xD6, 0x07, 0xEB, 0x27, 0x4C, 0x16, 0xB8, 0x3F, 0x98, 0xB5, 0x60, 0x09, 0x79, 0xCD, 0x8E, 0xAE,
    0x7E, 0xAB, 0x0F, 0x49, 0x82, 0xB4, 0xA6, 0xE0, 0x0C, 0x0B, 0x10, 0xB6, 0x6E, 0x7D, 0xED, 0xD4,
    0xD7, 0x5A, 0xD3, 0xC8, 0x4E, 0x11, 0x98, 0xD1, 0xE9, 0xED, 0x23, 0xC0, 0xC6, 0x04, 0x0C, 0x10,
    0xA9, 0xC9, 0x3E, 0x6C, 0x0E, 0xE4, 0x56, 0x27, 0xBE, 0x70, 0xC6, 0xA4, 0x19, 0x4B, 0x1C, 0x28,
    0x9C, 0xF2, 0xC5, 0x21, 0x99, 0xFE, 0x7D, 0x12, 0xCF, 0x83, 0xD4, 0x2F, 0xDA, 0x07, 0x99, 0x6B,
    0xDD, 0x62, 0x4C, 0xE3, 0x2A, 0x37, 0xCA, 0xAD, 0xD1, 0x68, 0xC7, 0xF3, 0x4A, 0x09, 0x7A, 0xE8,
    0x13, 0x74, 0x6E, 0x06, 0x54, 0x0A, 0x2E, 0xC6, 0x6E, 0x39, 0xC1, 0x82, 0x1F, 0xC0, 0xB4, 0xE1,
    0x21, 0xBB, 0xCE, 0x06, 0xE8, 0xF8, 0xE9, 0x60, 0x00, 0x67, 0x51, 0x7F, 0x02, 0xED, 0xE8, 0xB8,
    0x7F, 0x53, 0x6A, 0x22, 0xBE, 0xF8, 0xF2, 0xC5, 0x7E, 0xF7, 0x0F, 0xBB, 0x7F, 0x63, 0x42, 0x90,
    0x98, 0x23, 0x00, 0x50, 0x86, 0x7E, 0x6A, 0x8F, 0x09, 0x82, 0x0B, 0xD9, 0x88, 0x0B, 0x97, 0xB9,
    0x3A, 0x57, 0x31, 0x75, 0x03, 0x74, 0x41, 0x34, 0xD1, 0x26, 0xE6, 0x0E, 0x5B, 0x6D, 0xE1, 0x8A,
    0x66, 0x8D, 0x5E, 0xE3, 0x17, 0x00, 0x4F, 0x23, 0x8F, 0xB1, 0x46, 0x66, 0xFB, 0xF1, 0x15, 0x38,
    0x70, 0xDE, 0x98, 0xA8, 0x07, 0x8A, 0xB6, 0x70, 0x39, 0xE2, 0xB5, 0xD9, 0xA2, 0x06, 0x44, 0xED,
    0x06, 0x20, 0xF3, 0x66, 0xBB, 0xC9, 0x8B, 0x9E, 0x58, 0x39, 0x90, 0xC7, 0xE8, 0xAC, 0x79, 0xC5,
    0xE0, 0xDA, 0x6C, 0x9A, 0xE6, 0xA2, 0xF9, 0x7B, 0x22, 0xD9, 0x0C, 0xBA, 0x28, 0x46, 0xB5, 0xD2,
    0x5B, 0xF4, 0x14, 0x47, 0x38, 0x81, 0x60, 0x1E, 0x8D, 0xE4, 0x0D, 0x56, 0x00, 0x8D, 0xAE, 0x8B,
    0xAF, 0x8D, 0xB5, 0xE7, 0x1E, 0x69, 0x52, 0x7A, 0x86, 0xF0, 0x50, 0x5F, 0xFA, 0xAD, 0xF5, 0x66,
    0xE3, 0xD5, 0x8F, 0xF8, 0x90, 0x42, 0x45, 0x86, 0x5D, 0xD1, 0x63, 0x5E, 0xCD, 0x67, 0x8A, 0xEE,
    0xBB, 0x74, 0x18, 0x0E, 0xEC, 0x1F, 0xC8, 0xF8, 0x61, 0xB7, 0xF8, 0x4B, 0xDD, 0x55, 0x2B, 0x27,
    0x3B, 0x79, 0x2D, 0xE8, 0x16, 0x17, 0xBE, 0xAA, 0xA6, 0x3A, 0x28, 0x1D, 0x17, 0xDE, 0x22, 0x68,
    0x12, 0xCF, 0xE0, 0x90, 0x0E, 0xDF, 0x21, 0x06, 0x18, 0xE8, 0x28, 0x5B, 0x29, 0x1E, 0xDC, 0x8A,
    0x43, 0x60, 0xDA, 0xBB, 0xB5, 0xFF, 0xD5, 0xFE, 0xE0, 0x5F, 0x2E, 0x71, 0xC0, 0xFA, 0xE3, 0xF6,
    0xEF, 0xD0, 0x15, 0x61, 0x21, 0xA7, 0x63, 0x7B, 0xED, 0x8C, 0x3C, 0x50, 0x40, 0x5A, 0x54, 0x88,
    0x31, 0xD0, 0xBC, 0x83, 0xBF, 0x40, 0xEF, 0xD4, 0x96, 0x89, 0x4A, 0xAD, 0xDB, 0xD8, 0x45, 0x5E,
    0xD1, 0x59, 0x3C, 0x1E, 0xD8, 0xEF, 0xDF, 0x7D, 0x3C, 0xB3, 0xFB, 0x31, 0x7B, 0xA3, 0x0E, 0xE8,
    0x1F, 0xFC, 0x56, 0xDD, 0x7C, 0xB2, 0x15, 0xB2, 0xB5, 0xCF, 0x30, 0x0E, 0xFB, 0x7C, 0x40, 0xC3,
    0x01, 0xD6, 0x51, 0xC2, 0x49, 0x68, 0x95, 0x68, 0xBC, 0xBB, 0x70, 0xA8, 0x59, 0xAD, 0xDA, 0xA4,
    0x2C, 0x6F, 0x2F, 0x13, 0x08, 0x1A, 0xA4, 0x43, 0xC0, 0x38, 0xE4, 0xE4, 0xF2, 0x46, 0x03, 0x31,
    0x63, 0xBB, 0xDF, 0xC2, 0xFF, 0x3C, 0x2B, 0x9C, 0x8D, 0x4F, 0x69, 0x23, 0x55, 0xDE, 0x35, 0x5B,
    0x3D, 0xE6, 0x36, 0xB2, 0xB9, 0x5A, 0xE6, 0x49, 0xD3, 0x1B, 0xD1, 0x48, 0x53, 0x98, 0x98, 0xBC,
    0x70, 0xE0, 0x8D, 0xD4, 0xAF, 0x3E, 0x6A, 0xD4, 0xEF, 0x73, 0x54, 0xF1, 0xA8, 0x51, 0xDA, 0xE7,
    0xF3, 0xF4, 0xCB, 0x97, 0xE3, 0x0E, 0x6F, 0x71, 0xA5, 0x28, 0xB3, 0xE0, 0xF9, 0x35, 0x9A, 0x09,
    0x74, 0x63, 0xEC, 0x47, 0x78, 0x07, 0x18, 0x9B, 0xB8, 0x75, 0xCB, 0xC6, 0x20, 0xDD, 0x6A, 0x36,
    0x6F, 0xD1, 0x08, 0x12, 0x57, 0x64, 0xE0, 0xC1, 0xE0, 0xA0, 0xD3, 0x6D, 0x65, 0x33, 0x0A, 0x3A,
    0xA4, 0xB1, 0xB3, 0xF1, 0xAF, 0x49, 0x4C, 0x16, 0x94, 0x74, 0x09, 0x56, 0x02, 0x51, 0x3C, 0xE3,
    0x1E, 0x65, 0x5F, 0x25, 0xA5, 0xA0, 0xD8, 0xF1, 0xA7, 0x58, 0x67, 0x6A, 0xE3, 0x69, 0xE2, 0x22,
    0xA5, 0x44, 0x4E, 0xDE, 0x69, 0x13, 0x37, 0xAB, 0xDD, 0x63, 0x2F, 0x55, 0x1B, 0xCF, 0xBE, 0x7C,
    0x69, 0xDA, 0x3F, 0x9F, 0x9D, 0xBD, 0xC7, 0x86, 0xD6, 0xC3, 0x68, 0xB5, 0xD6, 0x2D, 0x7D, 0x10,
    0x25, 0x6B, 0xA7, 0xD8, 0x58, 0x84, 0x8C, 0x1B, 0xE3, 0xAF, 0xB6, 0xE8, 0xBB, 0x9C, 0x47, 0x76,
    0x60, 0x33, 0xE4, 0xF9, 0x1D, 0x8E, 0xF6, 0x5F, 0x63, 0xC5, 0x47, 0x40, 0xBB, 0x1F, 0xCF, 0x2B,
    0x5A, 0x2A, 0xA0, 0x55, 0xB1, 0x42, 0xE2, 0xC4, 0xE5, 0x03, 0xC3, 0x48, 0x1B, 0x84, 0x53, 0xC5,
    0x44, 0x5C, 0x42, 0x81, 0x66, 0x9C, 0x53, 0xCA, 0x77, 0xC3, 0x3F, 0x41, 0x0B, 0x08, 0xEB, 0x53,
    0xBC, 0x2D, 0x9F, 0x69, 0xF9, 0x89, 0x69, 0x09, 0xBE, 0xFC, 0xF6, 0xE1, 0x0D, 0xF4, 0x0F, 0x0B,
    0x6C, 0x09, 0x9C, 0x0B, 0x17, 0x38, 0x58, 0x06, 0x38, 0x63, 0x36, 0x4B, 0xE2, 0x4F, 0x17, 0xE7,
    0xAD, 0xFC, 0x50, 0x7B, 0x5E, 0x3E, 0xD5, 0xC2, 0xA0, 0x60, 0xDF, 0x78, 0x13, 0xD9, 0xBB, 0xF8,
    0x77, 0x17, 0xEF, 0xC1, 0xBE, 0x3B, 0x36, 0x01, 0x7D, 0x17, 0x64, 0x2F, 0x88, 0xEC, 0x9A, 0x95,
    0xAF, 0xAC, 0x4D, 0x79, 0x5E, 0x14, 0xD5, 0x41, 0xEB, 0x53, 0xE6, 0x2A, 0xB3, 0x96, 0x0B, 0x32,
    0x1A, 0xE0, 0x1C, 0xFB, 0x03, 0x4D, 0xE2, 0x30, 0x76, 0xF1, 0x7E, 0xDE, 0x34, 0xBF, 0xC4, 0x79,
    0x92, 0x33, 0xA3, 0xB7, 0xAF, 0x43, 0x18, 0x2B, 0xC6, 0xCC, 0x43, 0x39, 0xE4, 0xEB, 0xD1, 0x23,
    0x96, 0x8A, 0x7F, 0x91, 0x0D, 0xC5, 0x86, 0xBD, 0xC9, 0x76, 0xA8, 0x4E, 0xF1, 0x04, 0xCB, 0x19,
    0xD9, 0xC0, 0x7A, 0xCC, 0x4A, 0xAD, 0x3F, 0xA5, 0xE7, 0xD8, 0x79, 0xFC, 0xD3, 0x20, 0x16, 0x70,
    0x36, 0x48, 0x85, 0xAF, 0x4C, 0x15, 0x82, 0xD9, 0x6D, 0xA6, 0xCE, 0xE9, 0xAB, 0xA3, 0x8E, 0x46,
    0xB9, 0x14, 0xAC, 0x50, 0x4A, 0x75, 0x55, 0xC9, 0x3E, 0x8E, 0x3F, 0x5D, 0x06, 0x6D, 0xF3, 0x0C,
    0x81, 0xA7, 0xE0, 0xF7, 0x9B, 0xE9, 0x2E, 0x3E, 0x41, 0x55, 0x28, 0x8A, 0xA4, 0x72, 0x5D, 0x15,
    0xFE, 0x16, 0x95, 0x66, 0x5C, 0xC5, 0x04, 0xD3, 0x1C, 0x5B, 0x79, 0xEC, 0xD3, 0x22, 0x8C, 0x06,
    0x0A, 0x46, 0x23, 0x8C, 0xD8, 0xCE, 0xF1, 0x75, 0xE4, 0x2A, 0x3D, 0xC4, 0xA0, 0xDB, 0x3D, 0xC5,
    0x5E, 0x06, 0x09, 0xF1, 0x11, 0x0B, 0x75, 0x80, 0xE6, 0xC0, 0x27, 0xE9, 0x17, 0x07, 0xCE, 0x8B,
    0xF2, 0x8B, 0x17, 0xAD, 0x1E, 0x37, 0xD4, 0x2E, 0xAD, 0xF7, 0xC5, 0x90, 0x18, 0x6A, 0x73, 0x84,
    0x1C, 0x56, 0xD1, 0x8C, 0x76, 0xBB, 0x9D, 0x3D, 0x6A, 0xD2, 0xFA, 0xC7, 0x77, 0xE6, 0xF0, 0xA0,
    0xB3, 0x49, 0x9B, 0xF3, 0x42, 0x36, 0x98, 0xA7, 0xA7, 0x78, 0x44, 0x65, 0x4C, 0x07, 0x9E, 0xF7,
    0x3F, 0x52, 0x84, 0x51, 0xB3, 0x4B, 0xDF, 0xA5, 0x7C, 0x24, 0x22, 0xE4, 0x12, 0x9B, 0x29, 0x62,
    0x52, 0xB6, 0xFB, 0x77, 0xAB, 0x9D, 0xFF, 0x9F, 0xF2, 0x6F, 0x31, 0x5E, 0xFC, 0x7D, 0xB7, 0xE8,
    0x06, 0x02, 0xD0, 0x19, 0x30, 0x68, 0x5C, 0x88, 0x2D, 0x2E, 0x79, 0x91, 0x7D, 0x5E, 0xC0, 0x1A,
    0x35, 0xE8, 0x9C, 0x36, 0x8B, 0xC7, 0x01, 0x1E, 0x6D, 0x41, 0x0A, 0xBB, 0x67, 0xBE, 0xC6, 0x90,
    0x4E, 0xED, 0x1F, 0x41, 0x00, 0x6F, 0xD8, 0xB3, 0xCE, 0x2C, 0xDC, 0xB1, 0xBF, 0x91, 0x77, 0xAD,
    0x9E, 0xFD, 0x5B, 0x74, 0x01, 0xF6, 0x36, 0x32, 0xE7, 0x48, 0x0E, 0x04, 0x67, 0xB4, 0x33, 0x9B,
    0xE4, 0xBE, 0xA1, 0x58, 0x12, 0x6F, 0x08, 0x84, 0x2F, 0x18, 0x3B, 0x2A, 0x51, 0xEB, 0x70, 0xCA,
    0xBF, 0x4B, 0x1B, 0x53, 0xF1, 0x6C, 0xD1, 0x60, 0xEC, 0xD2, 0x34, 0x85, 0x7D, 0x7F, 0x3A, 0x76,
    0x95, 0xE3, 0x66, 0xAB, 0xE0, 0x44, 0x2D, 0x4A, 0x2B, 0xDD, 0x8E, 0x88, 0x3D, 0x8C, 0xC0, 0x1E,
    0x82, 0xE5, 0x88, 0x06, 0x20, 0xCA, 0x90, 0xB2, 0x72, 0x53, 0x00, 0x3C, 0x5A, 0x99, 0x7D, 0xDB,
    0xB1, 0x99, 0x41, 0x7D, 0x35, 0x54, 0x9C, 0xE3, 0x98, 0xA9, 0x10, 0xB3, 0x8F, 0x14, 0xB2, 0x91,
    0xF3, 0xAF, 0xCD, 0xD5, 0x68, 0x76, 0xD1, 0x6C, 0xB1, 0x88, 0xF3, 0x5A, 0x71, 0xF1, 0x10, 0xAF,
    0x95, 0x78, 0x83, 0xDD, 0x22, 0x92, 0xC6, 0xF7, 0x49, 0x40, 0xA2, 0x4F, 0x2A, 0xBB, 0x43, 0x0B,
    0x3E, 0x06, 0x2B, 0x5C, 0x76, 0x23, 0x6E, 0xD7, 0xBC, 0xFE, 0xCA, 0xB7, 0x18, 0x23, 0x0F, 0x80,
    0xC0, 0x9E, 0xCB, 0x5B, 0x77, 0x7D, 0xC2, 0x5C, 0xB8, 0x12, 0xE2, 0x16, 0x83, 0x62, 0x1D, 0xFB,
    0x7F, 0x01, 0x8E, 0xB9, 0x6D, 0x74, 0x23, 0xE1, 0x4D, 0xE3, 0x7E, 0x10, 0x63, 0xF8, 0x63, 0x3E,
    0x49, 0x20, 0xC8, 0x5F, 0xE8, 0x9F, 0x80, 0x1D, 0x7E, 0xAE, 0xC4, 0xF7, 0xE5, 0x94, 0xC4, 0x3B,
    0x5E, 0x01, 0xA1, 0x45, 0x78, 0xCA, 0xCB, 0x3E, 0x53, 0x88, 0xD9, 0x67, 0x50, 0x93, 0x54, 0xAF,
    0x87, 0x9D, 0x43, 0xC0, 0xDE, 0x79, 0x62, 0xD9, 0x1B, 0xC0, 0x2F, 0x09, 0x44, 0xC8, 0x92, 0x80,
    0xE9, 0x2D, 0x68, 0x1F, 0x10, 0xDB, 0x09, 0x57, 0x3A, 0x16, 0x27, 0x39, 0x8A, 0xA2, 0x64, 0xF0,
    0xD5, 0xB5, 0x90, 0xE1, 0x14, 0xE5, 0xDF, 0x28, 0xD9, 0x43, 0xC9, 0x1A, 0xBA, 0x0C, 0x05, 0x68,
    0xA4, 0xBD, 0x75, 0x09, 0x34, 0x20, 0x38, 0xCD, 0xF6, 0xBD, 0x95, 0xE0, 0x2D, 0x7E, 0xC7, 0x4C,
    0xA8, 0x22, 0x6D, 0xDD, 0x21, 0x82, 0x66, 0x96, 0xBC, 0x53, 0x70, 0x86, 0xBE, 0x53, 0x4F, 0xC0,
    0x41, 0x46, 0x59, 0xE3, 0x59, 0x21, 0x47, 0x4F, 0x1A, 0x37, 0x3E, 0x6B, 0x95, 0x25, 0x36, 0x5A,
    0x01, 0x96, 0x99, 0xB9, 0x81, 0x8F, 0xFC, 0x13, 0x1F, 0x93, 0x98, 0xAD, 0x84, 0x6A, 0x8B, 0xD4,
    0x15, 0x37, 0x56, 0x93, 0x56, 0x81, 0xAA, 0x7E, 0x26, 0x3D, 0xC0, 0x12, 0xEC, 0xEE, 0x8E, 0xDD,
    0xBA, 0x1B, 0xF5, 0x69, 0xCC, 0x74, 0x3C, 0x8C, 0x59, 0xA8, 0xFE, 0xCC, 0xBE, 0xEB, 0x9F, 0xD3,
    0xD6, 0x36, 0x01, 0xB1, 0xA7, 0xC5, 0x4B, 0x76, 0x1E, 0x00, 0xA4, 0x07, 0x8D, 0xE3, 0x8A, 0x87,
    0xF7, 0x09, 0x86, 0x23, 0xC4, 0x6F, 0xA4, 0x74, 0x4E, 0xEC, 0xA0, 0x51, 0xB4, 0x56, 0x50, 0x22,
    0xD9, 0xC9, 0x9A, 0x06, 0x3E, 0x7D, 0xDA, 0x4C, 0xB3, 0xE7, 0xCF, 0x41, 0x6C, 0x64, 0x37, 0x1B,
    0x3F, 0x73, 0xCA, 0x62, 0x92, 0xB1, 0x74, 0x06, 0x7D, 0xF4, 0x06, 0x2D, 0xAA, 0xA7, 0x44, 0x35,
    0x66, 0x9A, 0x8D, 0x2D, 0xB0, 0xE9, 0x1B, 0xF8, 0x1F, 0xA1, 0x36, 0xD5, 0xB0, 0x88, 0x32, 0xB0,
    0x8A, 0x1E, 0xEC, 0xB3, 0x4D, 0xF7, 0xF6, 0xBC, 0xC3, 0x59, 0x30, 0x9A, 0x59, 0x0B, 0x84, 0xB6,
    0x5A, 0x23, 0x2F, 0x81, 0x2D, 0x8C, 0x98, 0x2B, 0xA6, 0xF1, 0x12, 0x8D, 0x00, 0x53, 0x32, 0x87,
    0xE9, 0x15, 0x86, 0xA4, 0x84, 0x38, 0xCB, 0x25, 0x4E, 0x0D, 0xB6, 0xD4, 0xC0, 0x99, 0x96, 0x1C,
    0x86, 0x87, 0xE0, 0xF8, 0x60, 0x89, 0x16, 0x53, 0xB1, 0x8B, 0x7D, 0x91, 0x9B, 0xF6, 0xC6, 0x32,
    0xFE, 0x31, 0x82, 0x3D, 0x23, 0xAD, 0x60, 0x72, 0x2D, 0x9E, 0xB0, 0xD8, 0xA0, 0x95, 0x4B, 0xA6,
    0x32, 0x13, 0x92, 0x2B, 0x8E, 0x6C, 0x29, 0x9A, 0x96, 0xBD, 0xB3, 0xA2, 0x08, 0x3F, 0x9C, 0xB4,
    0x3B, 0x73, 0xF5, 0xA3, 0xAF, 0x99, 0x69, 0x7B, 0x9B, 0xB9, 0xE2, 0xBA, 0x2D, 0xA1, 0x87, 0x5B,
    0x7D, 0x32, 0xAF, 0x6B, 0x7C, 0x32, 0x6B, 0x2C, 0x5B, 0x8F, 0x31, 0x26, 0xD1, 0x54, 0x9B, 0x4C,
    0x41, 0x9D, 0x3F, 0x6C, 0x82, 0xDE, 0x1F, 0xB6, 0xF2, 0xD8, 0xFE, 0x3A, 0xCF, 0xEF, 0x52, 0x7B,
    0x23, 0x3A, 0xA4, 0xB9, 0x41, 0x3E, 0xAE, 0xBF, 0xC6, 0x56, 0x55, 0x6A, 0x8F, 0x70, 0x89, 0x9B,
    0x23, 0x06, 0x2F, 0x6F, 0x4D, 0xC8, 0x8E, 0x09, 0x2E, 0xC4, 0xC5, 0x16, 0x60, 0x7A, 0x90, 0x29,
    0x05, 0x90, 0x55, 0x57, 0x41, 0x3C, 0xCE, 0xD1, 0x14, 0xDF, 0xC5, 0x62, 0xE6, 0xD2, 0x9F, 0x7D,
    0xFD, 0x38, 0xEA, 0xE7, 0x0C, 0x8A, 0x05, 0xEA, 0xC5, 0xB3, 0xFE, 0x40, 0x57, 0x15, 0x44, 0xA3,
    0xC7, 0x0F, 0x91, 0xF8, 0x31, 0x73, 0x8C, 0x0A, 0x45, 0x09, 0x6C, 0xA6, 0x29, 0x2D, 0x0B, 0x1B,
    0xF5, 0xCE, 0x1D, 0xD2, 0x8C, 0x17, 0xD6, 0x99, 0xAB, 0x8C, 0xA0, 0x8C, 0x3C, 0xEC, 0xA8, 0x5A,
    0x07, 0x79, 0x6D, 0xF4, 0x58, 0xC0, 0xE6, 0xD5, 0x1A, 0xBD, 0x38, 0x29, 0x4D, 0xC5, 0xF1, 0x91,
    0xF3, 0xD2, 0x34, 0x68, 0x6F, 0x92, 0xD7, 0x28, 0x99, 0xE3, 0xC8, 0x3C, 0xD2, 0x21, 0x1B, 0x9B,
    0xBF, 0x20, 0x23, 0x81, 0x6A, 0x33, 0x89, 0xA6, 0x65, 0x67, 0xD0, 0xE9, 0xE0, 0x7B, 0x9C, 0xCE,
    0x6E, 0x44, 0xE1, 0x07, 0x50, 0x56, 0xFC, 0x61, 0x5F, 0xB7, 0xA1, 0x54, 0xF8, 0xA3, 0xAA, 0x63,
    0x82, 0xF2, 0x5D, 0x94, 0x0D, 0x3B, 0x7F, 0xD8, 0xDF, 0xFC, 0x61, 0x57, 0x5D, 0xF6, 0x72, 0x4B,
    0x32, 0x7F, 0x5D, 0x71, 0xAD, 0xE2, 0x54, 0x05, 0x46, 0xB6, 0x80, 0x44, 0xA3, 0xCF, 0x63, 0x17,
    0x9B, 0x94, 0x6B, 0x80, 0x9C, 0xAC, 0x37, 0xB9, 0x3D, 0xB3, 0xA3, 0xED, 0xDD, 0x2B, 0x75, 0x57,
    0xEC, 0xCA, 0x11, 0x59, 0x15, 0x3B, 0xDF, 0x30, 0xAD, 0x64, 0x1E, 0xD9, 0xB1, 0xC8, 0xF0, 0x48,
    0xCF, 0x93, 0x9C, 0x35, 0x76, 0x2D, 0xEA, 0x46, 0x42, 0x26, 0x2C, 0x9D, 0x2C, 0xC0, 0x5A, 0xA6,
    0x12, 0x52, 0xA0, 0xF8, 0x77, 0xCA, 0xDC, 0x7F, 0x45, 0x69, 0x43, 0x21, 0x17, 0xA7, 0x65, 0xA7,
    0xF3, 0x3A, 0x4F, 0xBB, 0xEB, 0x3A, 0x3F, 0xBB, 0x1A, 0x3A, 0x68, 0x1E, 0x76, 0xEA, 0x15, 0x1F,
    0x57, 0x70, 0xFB, 0x1A, 0xA8, 0xC3, 0x8E, 0xCF, 0xCA, 0xE2, 0x97, 0x3B, 0x61, 0xAF, 0xDF, 0x1A,
    0xCD, 0xAE, 0x75, 0x8D, 0x24, 0x24, 0xF0, 0x81, 0x88, 0x32, 0x1C, 0xC8, 0xC2, 0x9B, 0x9F, 0x74,
    0xB7, 0x10, 0xDA, 0xBF, 0xEA, 0xB8, 0xA9, 0x3E, 0x16, 0xB7, 0x5D, 0x72, 0x3E, 0x52, 0x5E, 0xBB,
    0x7A, 0xF6, 0x38, 0x0F, 0x7C, 0x61, 0x45, 0x69, 0xD6, 0x19, 0xDB, 0x2D, 0x8A, 0xC3, 0xCE, 0x6C,
    0x93, 0x89, 0xB4, 0xE1, 0xB9, 0x87, 0x5D, 0x91, 0xE0, 0xBA, 0x11, 0xF9, 0xD8, 0x70, 0x4C, 0x86,
    0xA6, 0xE6, 0x3D, 0x15, 0x28, 0x5A, 0x50, 0xE0, 0x2B, 0xDC, 0x9C, 0x59, 0x41, 0x3A, 0x68, 0xA8,
    0xE8, 0x3B, 0xFE, 0x1E, 0xEC, 0x07, 0x75, 0xFD, 0xFE, 0xC3, 0xBB, 0xB3, 0x77, 0x65, 0xE1, 0x64,
    0x51, 0x68, 0xC2, 0xCB, 0xAE, 0x80, 0xF6, 0xCE, 0x02, 0xF2, 0xB7, 0x0C, 0x79, 0xA1, 0x94, 0xE0,
    0xCA, 0x15, 0xD0, 0x64, 0x71, 0x78, 0x1A, 0x0F, 0x75, 0x0C, 0x2C, 0x91, 0xB1, 0x0F, 0x3E, 0x1D,
    0x69, 0x39, 0x72, 0xCB, 0xE3, 0xD7, 0x9C, 0x03, 0x04, 0x5D, 0x3E, 0x7B, 0xC9, 0xEF, 0x41, 0x0E,
    0xE1, 0x95, 0x8A, 0xC3, 0xCB, 0x8F, 0x81, 0x26, 0x50, 0xE8, 0xD4, 0x7E, 0xE4, 0x08, 0x3F, 0xAE,
    0x00, 0x29, 0x3A, 0x52, 0xF0, 0x57, 0x98, 0xB4, 0xA2, 0x45, 0xCD, 0xA5, 0x1B, 0xE7, 0x2D, 0x78,
    0x35, 0x42, 0x56, 0x06, 0x32, 0x59, 0x1D, 0xC9, 0x29, 0x00, 0xBC, 0xCD, 0x7B, 0xB5, 0x00, 0x3D,
    0xF6, 0x12, 0x60, 0x43, 0xE1, 0xD5, 0x1E, 0x19, 0x0E, 0x7D, 0x58, 0x05, 0xE1, 0xAC, 0xBC, 0x63,
    0xED, 0xB9, 0x1D, 0x79, 0xDD, 0x2D, 0xBD, 0xEE, 0xE6, 0xAF, 0x39, 0x92, 0xB1, 0x5A, 0x66, 0xED,
    0x28, 0xFF, 0x23, 0x29, 0x3D, 0x37, 0x6D, 0x7C, 0x39, 0x7A, 0x44, 0xCE, 0x95, 0x6C, 0xA1, 0x70,
    0x18, 0x0E, 0x64, 0xF9, 0xAB, 0x3B, 0x26, 0xC7, 0x00, 0x8B, 0x16, 0x7C, 0x30, 0xB8, 0x5A, 0x93,
    0xE2, 0x05, 0x2B, 0x8E, 0xCD, 0x42, 0xDA, 0x7B, 0x5B, 0x39, 0xB3, 0x32, 0xE7, 0xC3, 0xAB, 0x95,
    0xE3, 0x94, 0x32, 0xA9, 0xAA, 0xB7, 0x29, 0xBC, 0xEB, 0xC0, 0x83, 0x31, 0xE9, 0x20, 0x71, 0x27,
    0xDC, 0x69, 0x5E, 0x81, 0xA5, 0xE7, 0x59, 0x43, 0x02, 0x6A, 0x42, 0x7D, 0x81, 0xC2, 0xF2, 0x1C,
    0x58, 0x0F, 0xA4, 0x62, 0x8A, 0x00, 0x06, 0x87, 0x79, 0x26, 0x8A, 0xA7, 0x49, 0xC1, 0xC5, 0x79,
    0x99, 0xD2, 0xA1, 0xA5, 0x2D, 0x05, 0x6F, 0x0A, 0x72, 0x4C, 0x35, 0xFB, 0x95, 0x68, 0x17, 0x30,
    0xBE, 0x30, 0x05, 0xA7, 0x1F, 0xC5, 0x43, 0xAE, 0xFA, 0x32, 0xD0, 0x9C, 0xB7, 0x63, 0x8F, 0x51,
    0x0E, 0xE4, 0x90, 0xB0, 0xC8, 0x20, 0x23, 0x7A, 0x27, 0x12, 0x82, 0x4B, 0xA6, 0x5A, 0x9E, 0x9D,
    0xED, 0x88, 0xDA, 0xB8, 0xA2, 0xC5, 0xBA, 0x11, 0x35, 0x10, 0xFE, 0x28, 0xE3, 0x2C, 0xD2, 0xA7,
    0x50, 0x48, 0x9C, 0x92, 0x35, 0xA1, 0x04, 0x2D, 0x94, 0x62, 0xDA, 0xE9, 0x0C, 0x4D, 0x91, 0xD2,
    0xEE, 0x96, 0xD0, 0xB9, 0xC7, 0x46, 0x5F, 0x06, 0x8F, 0x5B, 0x00, 0x4D, 0x14, 0xE6, 0x80, 0xF3,
    0x5D, 0x4A, 0xB3, 0x3F, 0x53, 0x52, 0xBE, 0xAE, 0xAB, 0x55, 0xFE, 0x84, 0x4A, 0x93, 0xAD, 0x41,
    0x7F, 0xBA, 0x64, 0x50, 0x79, 0xFA, 0x27, 0x69, 0x41, 0x4D, 0x03, 0x0D, 0x0D, 0xD0, 0xE9, 0xB2,
    0x15, 0x06, 0x86, 0x00, 0x8F, 0x74, 0xB3, 0xA6, 0x3A, 0x53, 0x3E, 0xF6, 0xA1, 0xA8, 0x66, 0xC7,
    0x77, 0x47, 0xD4, 0xF6, 0x65, 0xE5, 0x9C, 0xA2, 0x50, 0x8C, 0x37, 0xAB, 0xC1, 0x56, 0x29, 0xA3,
    0x20, 0xC5, 0xE6, 0x8B, 0x4F, 0x51, 0x1B, 0xA8, 0x43, 0x50, 0x5B, 0x69, 0x79, 0xE2, 0x77, 0x11,
    0x00, 0xFA, 0xA5, 0xC7, 0x9E, 0x75, 0xF6, 0x2F, 0xEB, 0xA7, 0xF7, 0x6F, 0xDE, 0x81, 0x22, 0xBA,
    0xD9, 0x35, 0x88, 0x98, 0xF5, 0xA1, 0x78, 0x91, 0x5C, 0x83, 0xD3, 0xC7, 0xBF, 0x9F, 0x83, 0x88,
    0xF2, 0x0C, 0x42, 0x98, 0x63, 0xE9, 0xB6, 0x89, 0x2A, 0xC4, 0x71, 0xEB, 0xB7, 0x2D, 0x20, 0x45,
    0x73, 0x05, 0x03, 0xBF, 0x3F, 0xF1, 0x96, 0x61, 0x66, 0x9F, 0x13, 0x9E, 0xA9, 0x87, 0x16, 0x7F,
    0x80, 0x6B, 0x68, 0x12, 0x8E, 0x79, 0xE5, 0xAA, 0xC5, 0x58, 0x49, 0x7E, 0x3B, 0x05, 0x3E, 0x71,
    0x0C, 0x32, 0x4B, 0x0E, 0x3D, 0x65, 0xA3, 0x2C, 0xD7, 0x61, 0x71, 0xDC, 0x94, 0xA3, 0x0A, 0xCA,
    0xA5, 0x20, 0x14, 0xCD, 0x07, 0x4D, 0xF3, 0x70, 0x62, 0x00, 0x54, 0x1E, 0x45, 0x6C, 0x22, 0xD5,
    0xB3, 0xDE, 0x2F, 0x2D, 0xBD, 0xBB, 0xA4, 0x31, 0x7A, 0x35, 0x77, 0x6C, 0xA4, 0xEA, 0x64, 0xEF,
    0x66, 0x16, 0x43, 0x8C, 0x0D, 0xD7, 0xEC, 0xD2, 0xA6, 0x42, 0x06, 0x0A, 0xBA, 0x0C, 0x0D, 0x0E,
    0x7E, 0xB4, 0x25, 0x38, 0xE0, 0x17, 0xA8, 0xCC, 0x62, 0x8B, 0x19, 0xD0, 0xE6, 0xE8, 0xD0, 0x35,
    0xC8, 0x1D, 0xBC, 0x37, 0x38, 0xD5, 0x36, 0xC5, 0x4C, 0xB9, 0x96, 0x19, 0x7E, 0x28, 0xDB, 0x8C,
    0xE3, 0xCC, 0xA8, 0xCB, 0x9B, 0x78, 0x69, 0x4D, 0xB1, 0xB1, 0xF2, 0x10, 0x38, 0xDD, 0x4C, 0x25,
    0x64, 0x91, 0x36, 0x8D, 0x0C, 0x5A, 0x6D, 0x1A, 0x27, 0x9A, 0x57, 0xB1, 0xF4, 0x8A, 0xF7, 0x0D,
    0x76, 0xBF, 0xF8, 0x24, 0x28, 0x44, 0xE8, 0x5F, 0x0D, 0xAE, 0x94, 0x42, 0x97, 0x11, 0xE4, 0x4A,
    0xA3, 0x23, 0x4B, 0x56, 0x3C, 0x08, 0xF8, 0x86, 0xD3, 0xFA, 0x0E, 0x7D, 0x8B, 0x25, 0x3E, 0x5B,
    0xF0, 0xF3, 0x6B, 0xB6, 0x9B, 0x0C, 0xF0, 0x3F, 0xBF, 0xD5, 0xCA, 0x84, 0xE0, 0xEB, 0xF7, 0x58,
    0x71, 0x68, 0xDD, 0x2A, 0x2A, 0xAB, 0xA5, 0x47, 0x86, 0x7D, 0x2E, 0x34, 0x57, 0xE4, 0x5C, 0x92,
    0x73, 0xD2, 0xA2, 0x9A, 0x90, 0x42, 0xF8, 0x31, 0x83, 0xD1, 0x01, 0xB1, 0x13, 0x7B, 0x06, 0x9B,
    0x4E, 0x40, 0x1C, 0x11, 0x05, 0x12, 0xF9, 0xEC, 0xD1, 0xC0, 0x95, 0x1D, 0x8B, 0x05, 0x19, 0x72,
    0x79, 0x26, 0xC9, 0x44, 0x93, 0x48, 0x71, 0x67, 0x85, 0x05, 0x8B, 0x88, 0xE5, 0xFD, 0x92, 0x33,
    0x1D, 0x86, 0x10, 0xDA, 0x55, 0x98, 0x09, 0x49, 0xCE, 0xF9, 0x16, 0x13, 0x42, 0x0C, 0xC6, 0x70,
    0xFC, 0x55, 0x02, 0xB6, 0x63, 0x9B, 0x87, 0xF7, 0x7D, 0x14, 0x59, 0xA1, 0xD4, 0x13, 0x36, 0x52,
    0x88, 0x6F, 0x0D, 0x42, 0x28, 0x33, 0x0C, 0xC4, 0xAE, 0x31, 0x03, 0xD1, 0x46, 0x85, 0x92, 0x61,
    0x90, 0xB9, 0x9C, 0xC9, 0xEA, 0xDD, 0xA4, 0x69, 0x73, 0x28, 0x9A, 0xDD, 0x82, 0xCA, 0xB8, 0x2F,
    0x0B, 0xA6, 0x6D, 0x12, 0x6C, 0x66, 0xDF, 0x20, 0xA9, 0xC7, 0x7F, 0x85, 0xA2, 0x16, 0xDC, 0x84,
    0x2C, 0x76, 0xCE, 0x51, 0x58, 0x5D, 0x06, 0x1A, 0xFF, 0xDC, 0xD3, 0xC7, 0x69, 0x17, 0xF8, 0x0F,
    0xD0, 0xF9, 0xB2, 0xCE, 0x0A, 0xFA, 0x19, 0x1D, 0x87, 0xD8, 0xE1, 0x52, 0x95, 0x4E, 0x3A, 0x39,
    0x2C, 0xC9, 0x99, 0xC4, 0xB5, 0x84, 0xA6, 0x3A, 0x04, 0x0C, 0x72, 0x56, 0x7F, 0xF3, 0xBD, 0x53,
    0xF2, 0x3F, 0x76, 0xF2, 0x23, 0xDB, 0x29, 0xB1, 0xEE, 0x42, 0x1E, 0xA4, 0x03, 0x61, 0xEE, 0x52,
    0x8B, 0x43, 0xBD, 0xC9, 0x51, 0xDE, 0x5C, 0xFC, 0x7E, 0x81, 0x72, 0xB4, 0xB1, 0x18, 0xD3, 0x6E,
    0x2C, 0x4E, 0x4F, 0x4F, 0x25, 0x37, 0xB4, 0xC2, 0xE2, 0xFB, 0x5C, 0xF2, 0xA4, 0x97, 0x03, 0xDA,
    0xB5, 0x14, 0x91, 0x2B, 0x82, 0x6B, 0xBD, 0x09, 0x68, 0x18, 0x34, 0xA0, 0xC0, 0x8D, 0x60, 0xC2,
    0x71, 0xAD, 0x72, 0x1A, 0x33, 0x60, 0x8C, 0x20, 0x05, 0x45, 0x00, 0x1E, 0x83, 0x04, 0x29, 0x35,
    0xC1, 0xCA, 0xB4, 0x64, 0xFE, 0x9F, 0x41, 0x05, 0xEA, 0x8B, 0x5D, 0x2F, 0x4A, 0xAE, 0x57, 0x85,
    0x1C, 0xB9, 0x83, 0x8C, 0x6E, 0x94, 0x3F, 0x98, 0x7C, 0x40, 0x6C, 0x49, 0xB7, 0x23, 0xDA, 0x2E,
    0x22, 0x94, 0xFC, 0x05, 0xE1, 0x33, 0x99, 0xA4, 0xBF, 0x12, 0x7D, 0xB4, 0x7C, 0x74, 0xFB, 0xFF,
    0x54, 0x78, 0x31, 0x5D, 0xF4, 0xAD, 0x66, 0x52, 0xEF, 0x70, 0xDF, 0xDA, 0x2A, 0xC5, 0x3C, 0x8E,
    0xD7, 0xE6, 0xBE, 0x94, 0x34, 0xD3, 0x11, 0xD7, 0x73, 0x3F, 0x2B, 0xE1, 0xEA, 0xD7, 0xC5, 0x22,
    0x56, 0xDB, 0xEE, 0x8A, 0xB2, 0x84, 0xDC, 0xF5, 0x05, 0xC9, 0x05, 0xBF, 0x0D, 0xB1, 0xBA, 0xCC,
    0xD1, 0x97, 0xB6, 0xB0, 0x34, 0x14, 0x39, 0xC9, 0xE2, 0x3F, 0x71, 0xF4, 0x27, 0x8B, 0x53, 0x5B,
    0x0F, 0x85, 0x8E, 0x7F, 0x9C, 0xF3, 0x3C, 0xA2, 0x62, 0xD3, 0x83, 0x83, 0xD9, 0x84, 0x03, 0x85,
    0x83, 0x33, 0xB7, 0x40, 0xDF, 0xFF, 0x14, 0x5C, 0xF9, 0xD5, 0x25, 0xE1, 0xE0, 0xAD, 0x55, 0x41,
    0x0A, 0xF4, 0x7E, 0x42, 0x10, 0x18, 0xB8, 0xDF, 0xB4, 0x44, 0x18, 0x98, 0x1C, 0x33, 0xE7, 0x20,
    0x27, 0x04, 0x33, 0xE2, 0xC5, 0xBE, 0xFD, 0x2D, 0x65, 0x86, 0x79, 0x35, 0x53, 0x61, 0xF4, 0x8A,
    0x54, 0xC8, 0x21, 0x94, 0xFB, 0xC9, 0xC9, 0xC6, 0x57, 0x65, 0x12, 0xEF, 0xA2, 0xF8, 0x0A, 0x0C,
    0x03, 0xFD, 0xAB, 0x04, 0x09, 0xEC, 0x07, 0x46, 0x8C, 0x77, 0xDF, 0x4A, 0x38, 0x9F, 0x4C, 0xAA,
    0xB8, 0xFD, 0x1B, 0x04, 0xBD, 0xC9, 0x19, 0x41, 0x67, 0xBF, 0x37, 0x99, 0xF0, 0x69, 0x42, 0x1A,
    0x57, 0xF6, 0x3A, 0x4F, 0x4B, 0x9A, 0x07, 0xEA, 0x86, 0xBF, 0x63, 0x15, 0x86, 0x80, 0x64, 0x63,
    0xDC, 0xDF, 0x16, 0xE4, 0xA5, 0x5A, 0x5F, 0x93, 0x31, 0xA5, 0xF1, 0x00, 0x6E, 0x3B, 0x0C, 0x76,
    0x3A, 0x8B, 0x58, 0x21, 0xCD, 0x74, 0x34, 0x95, 0xE0, 0x1F, 0x45, 0x24, 0x93, 0xA2, 0x7B, 0x09,
    0xB3, 0xB7, 0x1D, 0x73, 0xF1, 0x4C, 0x7A, 0xA5, 0x57, 0xAC, 0x44, 0xC3, 0x80, 0x2F, 0x0F, 0xA7,
    0x60, 0xCC, 0xF2, 0x31, 0x72, 0x90, 0x9D, 0x02, 0xED, 0x13, 0x1F, 0xCB, 0xCB, 0xC7, 0xF9, 0xAC,
    0x52, 0xF6, 0x16, 0xFC, 0xFF, 0x8B, 0xBE, 0x4D, 0x86, 0xC0, 0xCB, 0xE6, 0x50, 0x29, 0x7B, 0xC8,
    0x5D, 0x95, 0xDC, 0x6B, 0x9E, 0xEF, 0xEF, 0xB5, 0x32, 0x77, 0xB1, 0x44, 0x68, 0xBE, 0x4D, 0xE6,
    0x1E, 0x8F, 0x1C, 0x9D, 0xE5, 0x88, 0x87, 0xD1, 0xA0, 0x25, 0x75, 0x8E, 0xF3, 0x2A, 0xB9, 0xAE,
    0x4A, 0x59, 0x73, 0x74, 0x8D, 0xBD, 0xC3, 0xA3, 0xBC, 0x0E, 0xB0, 0x0E, 0x00, 0xFE, 0xD3, 0x9B,
    0xCF, 0x8B, 0x16, 0x0E, 0xF2, 0x52, 0xFA, 0xD0, 0x1F, 0x33, 0xD7, 0xB2, 0x8C, 0x94, 0x2B, 0x4E,
    0x61, 0x69, 0xCF, 0x2D, 0xBC, 0x99, 0x52, 0x7E, 0x38, 0x16, 0x59, 0x78, 0xD8, 0xD1, 0xCB, 0xF4,
    0x99, 0x00, 0xB0, 0xF5, 0x54, 0xA2, 0xC1, 0x27, 0x7B, 0x31, 0xBB, 0x49, 0x25, 0x58, 0xCC, 0xE2,
    0xC4, 0x98, 0x62, 0xEF, 0x90, 0x5F, 0xD6, 0x50, 0xE7, 0x4C, 0xB2, 0xC9, 0x99, 0x62, 0x8E, 0x7B,
    0x56, 0xC0, 0xBF, 0x11, 0xB6, 0x05, 0xF3, 0x40, 0x6C, 0x5E, 0x73, 0x83, 0x06, 0x6B, 0x8F, 0x18,
    0xBC, 0xE6, 0xFB, 0x39, 0xE0, 0xB5, 0x63, 0xF1, 0x8F, 0x09, 0x8E, 0x61, 0x54, 0x80, 0xB6, 0x80,
    0x81, 0x87, 0x3D, 0xDD, 0xA4, 0xEE, 0x03, 0xAC, 0x77, 0xF0, 0x2A, 0x52, 0xE3, 0xEE, 0x07, 0x3B,
    0x3B, 0x2D, 0x9E, 0x71, 0xB3, 0xFB, 0xEA, 0x55, 0xD0, 0xD2, 0xD3, 0x8E, 0x3E, 0x05, 0xE7, 0x8F,
    0x9D, 0x64, 0x3A, 0x39, 0x2B, 0x44, 0xC4, 0xB9, 0x16, 0x11, 0xE7, 0x1C, 0x64, 0xE7, 0x4C, 0x06,
    0xF3, 0xE7, 0xCF, 0xE7, 0x4C, 0x02, 0x3F, 0xB3, 0x24, 0x96, 0x56, 0x1E, 0x0B, 0x11, 0x71, 0x62,
    0xF8, 0x57, 0xF0, 0xDA, 0xD3, 0xDB, 0x89, 0x4B, 0x5B, 0x15, 0x60, 0xF8, 0x2C, 0xD9, 0x02, 0x9E,
    0xB2, 0xE7, 0x12, 0x6F, 0x98, 0x6A, 0xD1, 0xAB, 0x8E, 0xD1, 0x40, 0x36, 0x20, 0xF1, 0x8D, 0x6D,
    0xAC, 0x04, 0x43, 0x7B, 0xA7, 0xA8, 0xCD, 0x26, 0xD9, 0x9D, 0xE6, 0xDC, 0x95, 0x01, 0x7C, 0x8E,
    0xA3, 0x53, 0xCC, 0x4C, 0xDA, 0x20, 0xB9, 0x8F, 0x17, 0xAD, 0xDA, 0x38, 0xE6, 0x8D, 0xC8, 0x1D,
    0xFE, 0xC0, 0x7A, 0x37, 0x99, 0xC0, 0x40, 0xC5, 0x2E, 0x78, 0x32, 0x0E, 0x6C, 0xCD, 0x98, 0x24,
    0xD0, 0x9A, 0x11, 0x98, 0xBD, 0x08, 0x66, 0x17, 0xD5, 0xD1, 0x26, 0x37, 0xB5, 0xE6, 0x46, 0x28,
    0x44, 0x51, 0x9C, 0x66, 0xC5, 0x3C, 0x7C, 0x86, 0x67, 0x1A, 0x8E, 0xFE, 0x8A, 0xCB, 0xC5, 0x6E,
    0x56, 0xE7, 0x28, 0x9B, 0x7A, 0x77, 0xAC, 0x82, 0x67, 0xAC, 0x82, 0xA4, 0xB3, 0xAB, 0x3C, 0x16,
    0xAB, 0xE0, 0x95, 0xBD, 0x5C, 0x9E, 0x7A, 0xAE, 0x20, 0x65, 0xEE, 0xFD, 0x42, 0x43, 0xEE, 0x9B,
    0x7B, 0xD3, 0x63, 0xAB, 0xBB, 0xC6, 0x20, 0x1A, 0xFA, 0x5B, 0x58, 0xB1, 0xC5, 0x8D, 0x42, 0xC6,
    0xDB, 0x92, 0x6A, 0xB8, 0xDC, 0x35, 0x33, 0xAB, 0xBD, 0x27, 0x85, 0x55, 0xA9, 0x1A, 0x35, 0x9B,
    0x0E, 0x36, 0xF0, 0x8E, 0xD1, 0xEE, 0x57, 0x71, 0xA2, 0xA4, 0x86, 0x18, 0x14, 0x69, 0x19, 0x54,
    0x76, 0x19, 0x34, 0xA9, 0x79, 0x5A, 0x53, 0x9A, 0x46, 0x6D, 0xED, 0x5C, 0xF9, 0xE4, 0x03, 0xAA,
    0xD5, 0xB0, 0x62, 0xF9, 0xE4, 0xF1, 0xAD, 0xFC, 0xD6, 0xCA, 0x37, 0xFC, 0x38, 0x58, 0xF1, 0xA1,
    0xCB, 0xD9, 0xBF, 0x20, 0x95, 0x2F, 0x95, 0x12, 0xD6, 0xF8, 0x74, 0x01, 0x70, 0xE6, 0x3E, 0xB8,
    0x90, 0xC8, 0x71, 0x0E, 0x2B, 0x1F, 0x5C, 0xB8, 0x04, 0x72, 0x61, 0xAE, 0xF0, 0xF9, 0xAC, 0x44,
    0xD5, 0xD6, 0x42, 0xE9, 0x68, 0x07, 0x9B, 0x65, 0xB5, 0x86, 0xD8, 0xBE, 0x69, 0xAA, 0x75, 0x4A,
    0xBE, 0x0E, 0x3C, 0x2A, 0x16, 0x71, 0xCB, 0x86, 0x0B, 0x31, 0xD0, 0x4A, 0x71, 0x58, 0x76, 0x52,
    0x31, 0xCD, 0xE2, 0x75, 0xFE, 0x0A, 0x65, 0xE3, 0x38, 0x7B, 0xAD, 0x29, 0x2E, 0x44, 0xD9, 0x67,
    0x95, 0xCF, 0x85, 0x47, 0xD2, 0x2F, 0x86, 0x9B, 0x7B, 0x30, 0xB4, 0x3C, 0x2C, 0x8B, 0xC9, 0x92,
    0x82, 0x2C, 0x51, 0x8A, 0x49, 0xED, 0xEC, 0x10, 0x44, 0xB5, 0xFE, 0x0E, 0x56, 0x5A, 0xE2, 0x1B,
    0x44, 0x36, 0x25, 0x53, 0x04, 0x65, 0x34, 0xE0, 0x4C, 0x3A, 0x7F, 0xD5, 0x14, 0x58, 0x8D, 0x7F,
    0x12, 0x9E, 0x4E, 0xFC, 0x6F, 0xEE, 0x70, 0x3C, 0xA8, 0x9B, 0x0F, 0x00, 0x00, 0xD3, 0x67, 0xF1,
    0x45, 0x7E, 0x0E, 0x11, 0x09, 0x97, 0xBC, 0x40, 0x46, 0x06, 0x3C, 0x6D, 0x12, 0xD1, 0x6E, 0x2A,
    0xF0, 0xB3, 0x1C, 0xBB, 0xB2, 0xEB, 0xBE, 0x7C, 0x41, 0x4C, 0x06, 0x24, 0xDE, 0x74, 0x60, 0x78,
    0x80, 0xE9, 0x45, 0xF8, 0x8C, 0xE2, 0x4E, 0x8B, 0x3C, 0xC6, 0x64, 0x90, 0x7C, 0x4F, 0x88, 0x3A,
    0xC3, 0x79, 0xE9, 0xC3, 0x98, 0x0E, 0x5A, 0xB8, 0x6A, 0x6C, 0x83, 0x39, 0x27, 0x3C, 0x9A, 0x30,
    0x13, 0x41, 0x9D, 0x88, 0xE3, 0x99, 0x5B, 0x9A, 0xB9, 0xD9, 0xA8, 0xB2, 0xC0, 0xDF, 0xDF, 0xAE,
    0x72, 0x9B, 0xB3, 0x68, 0x3F, 0x53, 0xFA, 0xA3, 0x47, 0xF4, 0x01, 0x9E, 0xEE, 0x33, 0xB4, 0x0B,
    0xC8, 0xB0, 0x43, 0xB0, 0xDD, 0xD2, 0x07, 0xC3, 0x37, 0xB7, 0xAF, 0xAF, 0x3C, 0x12, 0x30, 0xB1,
    0x83, 0x2D, 0x4D, 0x37, 0x49, 0x2A, 0x65, 0x93, 0xFA, 0x84, 0x73, 0xBC, 0xAC, 0x02, 0xD6, 0xE4,
    0xA6, 0x26, 0x63, 0x7C, 0xD7, 0x08, 0x3E, 0xE3, 0xE0, 0xE7, 0xC3, 0xFC, 0x41, 0xDD, 0x6B, 0xBB,
    0xBE, 0x24, 0x3D, 0x9B, 0xE8, 0xF4, 0x55, 0x1C, 0x54, 0xA1, 0x54, 0x1A, 0xE5, 0xCE, 0x9E, 0xEA,
    0xBD, 0x45, 0x6D, 0xE3, 0x37, 0xD8, 0x88, 0x08, 0xDA, 0xC5, 0xBA, 0x4E, 0x6A, 0xFC, 0x42, 0x35,
    0xE3, 0xCC, 0x1D, 0xD5, 0xF8, 0xA4, 0x58, 0x44, 0xD0, 0xA1, 0x0D, 0x4B, 0x73, 0xB6, 0xB4, 0xA2,
    0x0F, 0xA2, 0x85, 0x21, 0xFD, 0x0F, 0x27, 0x95, 0x8A, 0x89, 0x61, 0x6F, 0x7A, 0xD6, 0x2A, 0xC1,
    0x9A, 0xE6, 0x62, 0x3F, 0x29, 0xD6, 0x60, 0x25, 0xBD, 0xA0, 0x0C, 0x00, 0xBA, 0x43, 0x9A, 0x5E,
    0xCB, 0x74, 0x5B, 0xC8, 0x2B, 0x13, 0xF3, 0xBA, 0x52, 0x1A, 0x05, 0xE6, 0xAC, 0xC9, 0x92, 0x96,
    0x5A, 0xCA, 0xC8, 0xAC, 0xE7, 0xDE, 0x7B, 0xE4, 0x04, 0x11, 0xC2, 0x52, 0xEB, 0x73, 0x93, 0xCF,
    0xAF, 0x55, 0xA7, 0x36, 0x4A, 0xFC, 0x09, 0xEB, 0x8D, 0x96, 0xC4, 0x94, 0x96, 0xB5, 0xF7, 0xC5,
    0x1A, 0x30, 0xBD, 0xF3, 0xC2, 0x12, 0xBD, 0xF3, 0x84, 0x0A, 0x82, 0x2D, 0xDC, 0xA0, 0x91, 0x8A,
    0x10, 0xE6, 0x7E, 0x85, 0x85, 0xE3, 0x1F, 0x11, 0xB6, 0x82, 0xF1, 0x6D, 0x93, 0xC1, 0xF8, 0x84,
    0x94, 0xE9, 0x1D, 0x76, 0xFC, 0x63, 0x7B, 0x32, 0x5A, 0x13, 0x2A, 0xAE, 0xDD, 0xA9, 0xA4, 0x9F,
    0x2B, 0xEE, 0xDE, 0xEC, 0xA7, 0xE4, 0x6F, 0xA5, 0x9D, 0xB7, 0x63, 0xA2, 0xE7, 0x4C, 0xEB, 0x88,
    0xE8, 0xE0, 0x18, 0x0C, 0x2F, 0x06, 0xE2, 0x2A, 0x85, 0xE7, 0xB7, 0x8A, 0x3F, 0x0C, 0x3D, 0x7A,
    0x47, 0x12, 0x07, 0xB9, 0x15, 0xF3, 0xE1, 0x62, 0x2B, 0x9A, 0x4E, 0x5F, 0x56, 0xFA, 0x21, 0x66,
    0xE6, 0xAD, 0x68, 0xF6, 0x70, 0x4E, 0xF7, 0xF4, 0xEF, 0xA8, 0xF2, 0x49, 0xAD, 0x43, 0x3E, 0x88,
    0x4F, 0xE4, 0x50, 0x03, 0x5C, 0xAB, 0x2D, 0x0D, 0xA8, 0xDF, 0xD8, 0x2E, 0x6B, 0x0D, 0x5B, 0x1A,
    0x60, 0xA5, 0xDB, 0xF0, 0xE2, 0x14, 0x60, 0x63, 0x4D, 0xA2, 0x12, 0xE7, 0xA8, 0x6F, 0xF3, 0xB1,
    0x6F, 0x7E, 0xBA, 0xBD, 0x7B, 0x6A, 0x68, 0xC9, 0x0D, 0x51, 0xDF, 0x5C, 0x7B, 0xAD, 0x3E, 0x25,
    0x10, 0x54, 0xBB, 0xF5, 0x4E, 0x6D, 0xA2, 0x46, 0x22, 0x91, 0x01, 0x89, 0xC7, 0x3E, 0xF5, 0xCB,
    0x0F, 0x95, 0x8E, 0xD5, 0xD7, 0x77, 0xF4, 0x8C, 0xB6, 0xB8, 0x96, 0x9E, 0xB8, 0xFC, 0x36, 0x27,
    0x5E, 0x75, 0xF5, 0xE4, 0xB8, 0x22, 0x18, 0xF7, 0xDE, 0xE7, 0xD6, 0x1C, 0xF1, 0x8B, 0xD2, 0x7B,
    0x87, 0x84, 0xB3, 0xA6, 0x76, 0x96, 0xAA, 0x9E, 0xF2, 0xB9, 0x35, 0x0C, 0x65, 0xF4, 0xE3, 0xF3,
    0x84, 0xDC, 0x6B, 0x4F, 0xF9, 0x25, 0x05, 0x89, 0xE3, 0x81, 0x09, 0x40, 0x51, 0xD6, 0x53, 0x65,
    0x72, 0xDC, 0xB0, 0x98, 0xD5, 0xB3, 0x59, 0x23, 0x10, 0x73, 0xCD, 0x0D, 0x1E, 0x83, 0x5C, 0xD8,
    0xC8, 0x68, 0xC8, 0x48, 0xA0, 0x07, 0x27, 0xEE, 0x7A, 0xF4, 0xDA, 0x48, 0xE4, 0x9A, 0x17, 0x92,
    0x9B, 0x1E, 0x95, 0xFD, 0x22, 0x34, 0x52, 0xBD, 0x16, 0x8A, 0xA9, 0x0B, 0x48, 0x42, 0xC9, 0xDF,
    0x83, 0x05, 0xA2, 0xD7, 0xA5, 0xA4, 0xAF, 0xBA, 0xD8, 0xF4, 0xCB, 0xE3, 0x4A, 0x45, 0x8A, 0x04,
    0x39, 0x00, 0x11, 0x00, 0xA9, 0xD8, 0xD6, 0x4A, 0xB1, 0x30, 0xCD, 0x28, 0x9E, 0x14, 0xC5, 0x6F,
    0x8B, 0x35, 0xD6, 0xA3, 0xA5, 0x37, 0x28, 0x7B, 0x62, 0x7D, 0xB2, 0x95, 0x9F, 0x77, 0x9A, 0xF7,
    0xAD, 0x9E, 0xF9, 0xD3, 0xB3, 0xE2, 0x64, 0x50, 0x0C, 0x27, 0x7B, 0x2B, 0x2B, 0x1E, 0x6A, 0xBE,
    0x59, 0x89, 0xF5, 0x03, 0x79, 0x2D, 0x7E, 0xD2, 0xD5, 0x5E, 0x6B, 0x55, 0x0A, 0xC5, 0x2D, 0x6E,
    0x38, 0x82, 0xE4, 0xBE, 0x71, 0xA2, 0x71, 0xF9, 0x8C, 0xB0, 0xAF, 0x22, 0x8A, 0x8B, 0x27, 0x09,
    0x72, 0xA3, 0xA5, 0xD2, 0x7C, 0xB0, 0x25, 0x22, 0x28, 0x93, 0xCD, 0xD3, 0xE1, 0xDA, 0x4E, 0x8D,
    0x93, 0xE1, 0xF9, 0xB9, 0x29, 0x32, 0x43, 0xE0, 0x43, 0x30, 0x09, 0x07, 0xB4, 0xE2, 0xAC, 0x0B,
    0x95, 0x91, 0x97, 0x42, 0x46, 0xF1, 0xB4, 0x61, 0xE3, 0x35, 0x5D, 0xA7, 0x73, 0xAF, 0x08, 0xA2,
    0x75, 0x86, 0xE7, 0xF2, 0xF3, 0xE7, 0x4F, 0xF9, 0x29, 0xC5, 0x62, 0xD4, 0x7F, 0x49, 0xBB, 0x86,
    0xFD, 0x68, 0x61, 0x4E, 0xA1, 0x90, 0x55, 0xAA, 0x4E, 0x3E, 0xFA, 0xEC, 0x49, 0x58, 0xF1, 0x93,
    0x56, 0x9C, 0xCF, 0x58, 0x7C, 0xA3, 0xEF, 0xF2, 0xD2, 0x30, 0x5A, 0x45, 0x63, 0xCC, 0xF3, 0x92,
    0x89, 0x65, 0x7C, 0x8A, 0x57, 0xE4, 0xCC, 0xA9, 0x78, 0xE2, 0x53, 0x9B, 0x14, 0x21, 0xD7, 0x6C,
    0xF0, 0x53, 0x2E, 0x80, 0x2B, 0xB6, 0x0A, 0xF7, 0x84, 0x1D, 0xC5, 0x37, 0x4F, 0x07, 0x64, 0x9C,
    0x51, 0xB6, 0x5A, 0xFC, 0xD7, 0x97, 0x48, 0x5A, 0x8E, 0x49, 0x12, 0x23, 0x79, 0x89, 0x1F, 0x3E,
    0xCD, 0x7D, 0x22, 0x55, 0x58, 0x56, 0x5E, 0xA9, 0x1C, 0xD2, 0x35, 0x2E, 0x02, 0xBA, 0x48, 0x6C,
    0x1B, 0xB7, 0xB4, 0x70, 0xA1, 0xE6, 0x38, 0x1A, 0xDC, 0xAE, 0xFB, 0x32, 0xCD, 0x38, 0xF9, 0xC1,
    0x33, 0xF5, 0x1F, 0xD7, 0xB2, 0x2E, 0xE9, 0xE0, 0x5A, 0x4F, 0xE3, 0xF9, 0xF3, 0x6B, 0x7D, 0xFC,
    0x5C, 0x0B, 0xD3, 0x67, 0x1C, 0x3E, 0x23, 0xC4, 0x23, 0x0C, 0x9A, 0x23, 0x8E, 0x4A, 0xC0, 0xA9,
    0xD1, 0x5D, 0x8B, 0x14, 0x22, 0xCE, 0x3A, 0x83, 0x91, 0x2B, 0x9E, 0xED, 0x28, 0x13, 0xEA, 0xA4,
    0x32, 0x83, 0x57, 0x08, 0xA4, 0xD4, 0x06, 0x19, 0x62, 0x3D, 0xA1, 0xB1, 0xC0, 0xA4, 0x36, 0x12,
    0xD7, 0xF8, 0x7E, 0xF1, 0xF1, 0x5E, 0xE5, 0x6B, 0x33, 0xC2, 0x64, 0xD4, 0xDA, 0x58, 0xB8, 0x22,
    0xC8, 0xE4, 0xE2, 0xE9, 0x40, 0x7B, 0xDA, 0xAF, 0xB7, 0x46, 0xA2, 0x8C, 0x10, 0x5C, 0xC2, 0xB1,
    0xAD, 0x17, 0x08, 0x07, 0x78, 0x8B, 0x4B, 0x3F, 0x93, 0xD7, 0xC8, 0xAF, 0xD2, 0x2C, 0xE2, 0x4D,
    0x48, 0xBD, 0x40, 0xB1, 0x4F, 0x94, 0x59, 0x56, 0x35, 0x66, 0xA8, 0xBD, 0x95, 0xFF, 0x53, 0x94,
    0x13, 0x6C, 0x9B, 0x5E, 0xD9, 0x4E, 0xF5, 0x28, 0xDE, 0x16, 0xA1, 0x28, 0xEB, 0xBF, 0x56, 0xE6,
    0xF0, 0xB2, 0x2E, 0x17, 0xAD, 0x21, 0xB9, 0x87, 0x03, 0x61, 0x4A, 0xA9, 0xCC, 0x24, 0x87, 0x41,
    0x8F, 0x5F, 0xF7, 0xF0, 0x1F, 0xC7, 0x78, 0xA1, 0xB8, 0x14, 0xE2, 0x35, 0x74, 0x29, 0x9C, 0x80,
    0x24, 0xB0, 0xC2, 0x12, 0xC9, 0x36, 0x47, 0xB1, 0x42, 0x0E, 0xFF, 0xF7, 0x4C, 0xFA, 0x07, 0x8F,
    0xB5, 0x3F, 0x3D, 0x29, 0x22, 0x15, 0x90, 0x53, 0xEC, 0x07, 0xA2, 0x22, 0x74, 0x23, 0x02, 0xB1,
    0x62, 0xD0, 0xE2, 0xD1, 0x89, 0x68, 0x3B, 0x66, 0x3B, 0x2C, 0xDF, 0x27, 0x03, 0x84, 0x85, 0xC2,
    0x63, 0xCC, 0xCF, 0x84, 0x02, 0x92, 0x71, 0x36, 0x4B, 0x3E, 0x89, 0x3F, 0xFD, 0xB9, 0x8A, 0xBC,
    0xCA, 0x12, 0x2D, 0xA0, 0x12, 0x15, 0xD8, 0xC1, 0x15, 0xD2, 0xA8, 0xFF, 0x6D, 0x06, 0xCB, 0x2E,
    0x24, 0x2D, 0x78, 0xF4, 0x48, 0x6D, 0xA9, 0x0C, 0x52, 0x20, 0xA4, 0x8A, 0x7E, 0x01, 0x9F, 0x2B,
    0x71, 0x1F, 0xCA, 0x60, 0xB9, 0x35, 0xF0, 0x83, 0x6C, 0xAC, 0xA4, 0x70, 0xA1, 0x60, 0x79, 0xDD,
    0x29, 0x07, 0xCE, 0xD3, 0x2C, 0x8D, 0x35, 0x90, 0x76, 0x6C, 0x27, 0x5F, 0x29, 0xE3, 0xD7, 0xA1,
    0x84, 0xA3, 0x3C, 0x76, 0x59, 0x10, 0xD6, 0x52, 0x84, 0xE8, 0xF7, 0x41, 0x58, 0xD3, 0x7E, 0x39,
    0xF4, 0xBE, 0xAA, 0x10, 0xC5, 0xFF, 0xBF, 0xE3, 0x0B, 0x12, 0x59, 0x25, 0x21, 0x73, 0xAE, 0x5F,
    0x32, 0xA3, 0x5D, 0x96, 0x1F, 0xCC, 0x76, 0x9F, 0x3F, 0x2F, 0xF8, 0xCF, 0x57, 0x66, 0x41, 0xEB,
    0x3E, 0xFD, 0xAB, 0x84, 0x45, 0x56, 0x6A, 0x91, 0xE4, 0xEE, 0xE4, 0xC8, 0x51, 0x56, 0xBB, 0xE6,
    0x83, 0xD4, 0x9E, 0x1E, 0x2E, 0x25, 0xE1, 0x77, 0xA0, 0x49, 0xD2, 0x4A, 0xA4, 0x19, 0x7E, 0x22,
    0x6C, 0x31, 0x84, 0xF6, 0x10, 0xD8, 0x94, 0xD6, 0x28, 0x1C, 0x52, 0x51, 0x38, 0x10, 0xF5, 0xFF,
    0xE5, 0x32, 0xCB, 0x9A, 0xF8, 0x14, 0x7F, 0x60, 0x26, 0xD7, 0xBA, 0x11, 0xF1, 0x46, 0x93, 0x6A,
    0x20, 0x05, 0x6D, 0x10, 0x83, 0xB3, 0xB3, 0x4F, 0xF0, 0x01, 0x3A, 0x17, 0x22, 0x26, 0x57, 0x99,
    0x54, 0x5A, 0x5D, 0xB9, 0xF4, 0x52, 0xAB, 0x32, 0xE8, 0xFE, 0x92, 0x8D, 0x0A, 0xC1, 0x82, 0xC3,
    0x97, 0xA4, 0xFC, 0x8A, 0x82, 0x44, 0x4B, 0x15, 0x66, 0xAE, 0x4A, 0xD8, 0x45, 0xAA, 0x75, 0x05,
    0x12, 0x49, 0xFA, 0xF0, 0x74, 0x5E, 0x1C, 0x29, 0x14, 0xF9, 0xD5, 0x9B, 0xBB, 0xA4, 0x65, 0x07,
    0x41, 0x86, 0xE6, 0x2E, 0xE6, 0x05, 0x64, 0x82, 0x2F, 0xB1, 0x18, 0x04, 0x65, 0xF3, 0x0B, 0x95,
    0x48, 0x8C, 0xF9, 0xC5, 0xBA, 0x0F, 0xDF, 0xF3, 0x1B, 0x0A, 0xFB, 0xE7, 0x1F, 0x0E, 0x04, 0x49,
    0x70, 0x48, 0x69, 0xCA, 0xD2, 0x67, 0x8F, 0x23, 0xFA, 0xE5, 0x23, 0xD6, 0xA7, 0xE8, 0x91, 0x11,
    0xDC, 0x6D, 0x67, 0xE5, 0xE6, 0x19, 0xDA, 0x79, 0x04, 0xBC, 0x76, 0xE6, 0xCB, 0x95, 0x4B, 0x59,
    0xED, 0x98, 0xA0, 0xC2, 0x39, 0x06, 0xBF, 0xF1, 0x73, 0xFC, 0xDD, 0x1C, 0x55, 0x25, 0x43, 0x15,
    0x45, 0xD2, 0xDA, 0xE4, 0xD6, 0x6A, 0xCB, 0xDD, 0x17, 0x1B, 0x6B, 0x45, 0x2F, 0xD9, 0x07, 0xB2,
    0x60, 0x1E, 0x52, 0xB1, 0x55, 0xB5, 0xF4, 0x91, 0xC2, 0x40, 0x2A, 0x7F, 0x67, 0xCE, 0xFF, 0x5D,
    0x69, 0xE2, 0xC5, 0x74, 0x8D, 0x89, 0xF5, 0xF3, 0x76, 0xAA, 0x87, 0x4B, 0xD1, 0xCE, 0xDC, 0x35,
    0x12, 0x89, 0x8B, 0x3D, 0x43, 0xC7, 0x46, 0x92, 0x9A, 0xD6, 0x28, 0x44, 0xEC, 0x16, 0x03, 0x83,
    0xEC, 0x1E, 0x28, 0x91, 0xC8, 0xD7, 0xCF, 0xC4, 0xC4, 0x91, 0x0A, 0xD7, 0xC8, 0x96, 0xAE, 0x98,
    0x01, 0xC9, 0x91, 0xCC, 0xF0, 0xB0, 0xF5, 0x9C, 0x18, 0xBC, 0x55, 0x04, 0x32, 0xC1, 0x5A, 0x82,
    0x25, 0x87, 0x22, 0xF5, 0xF3, 0x0F, 0xF7, 0xEE, 0xFC, 0x52, 0x16, 0x04, 0x86, 0xF7, 0x19, 0x2F,
    0x0A, 0xF9, 0x67, 0x82, 0x87, 0x90, 0x60, 0xB7, 0xBC, 0x5E, 0x3E, 0x90, 0xE5, 0x62, 0x03, 0x4D,
    0x97, 0x7C, 0x95, 0x45, 0x5F, 0x15, 0x57, 0x3B, 0xB3, 0x59, 0xE9, 0xA0, 0xC8, 0x00, 0xA9, 0x86,
    0x11, 0x92, 0x47, 0xA6, 0xA0, 0xCF, 0x08, 0x18, 0x4D, 0x19, 0xB9, 0x95, 0x7E, 0x89, 0x12, 0x83,
    0x8C, 0x06, 0x54, 0x2A, 0xB9, 0x8B, 0xBF, 0x7C, 0xB9, 0xE5, 0x03, 0x2C, 0x41, 0xC4, 0x1F, 0xF8,
    0xF4, 0x96, 0x17, 0x6E, 0xD1, 0x7A, 0x10, 0x17, 0xCF, 0x1C, 0x76, 0x6F, 0x33, 0x11, 0x9E, 0xCA,
    0x9C, 0xA1, 0x1C, 0xA3, 0xD0, 0x14, 0x27, 0x27, 0x25, 0x11, 0x47, 0x0C, 0x63, 0x14, 0xD3, 0x48,
    0x99, 0x16, 0x0C, 0x03, 0x9A, 0x47, 0x59, 0x32, 0xE0, 0xE0, 0xC1, 0xBA, 0x0A, 0xE5, 0x89, 0xC7,
    0x2D, 0x3A, 0xD5, 0x8C, 0x69, 0xA4, 0x64, 0xE0, 0x44, 0xCE, 0x24, 0xE5, 0x63, 0x3F, 0xC1, 0xB5,
    0x24, 0x4F, 0xDB, 0xC6, 0x0E, 0x29, 0xA5, 0x24, 0x83, 0xEC, 0xC7, 0x07, 0x85, 0x61, 0x4C, 0x72,
    0xDF, 0x15, 0x6C, 0x76, 0xA3, 0x1B, 0x32, 0x07, 0xB1, 0xDA, 0x82, 0xF8, 0x0A, 0xF2, 0x6A, 0xD1,
    0x69, 0xB1, 0x23, 0x4A, 0x32, 0xCA, 0xD9, 0xF9, 0x1E, 0x91, 0xFC, 0x96, 0x5A, 0x25, 0x58, 0x18,
    0x79, 0xCF, 0xF2, 0x86, 0xEA, 0x55, 0x88, 0x33, 0x17, 0x89, 0xF1, 0x3E, 0x53, 0xC6, 0xD9, 0xC9,
    0x0D, 0xAB, 0x41, 0x6B, 0x40, 0x8C, 0x98, 0x53, 0xCA, 0x5B, 0xB9, 0x2A, 0xA6, 0x03, 0xF5, 0xC5,
    0xD0, 0x27, 0x18, 0xF1, 0x87, 0x01, 0xF9, 0xCA, 0x88, 0x1F, 0x17, 0x65, 0x87, 0x2B, 0x67, 0x17,
    0x14, 0x87, 0x45, 0xE6, 0x8D, 0x48, 0x47, 0x93, 0x72, 0x92, 0xC3, 0x8A, 0xE6, 0x69, 0x06, 0xF9,
    0x6D, 0xFA, 0x99, 0x75, 0xA6, 0x9F, 0xC1, 0x36, 0x6C, 0x5D, 0x66, 0xC4, 0x54, 0x93, 0xAE, 0x88,
    0xEF, 0xA8, 0x52, 0x17, 0x47, 0x78, 0x57, 0x90, 0x3E, 0xF8, 0x2A, 0x30, 0x53, 0x07, 0x44, 0xA7,
    0x89, 0x24, 0x9D, 0xE0, 0xA2, 0x52, 0x6F, 0xF3, 0x82, 0x8B, 0x7D, 0xAA, 0x69, 0xC0, 0xF3, 0xE7,
    0xA0, 0xE5, 0xE0, 0x05, 0x85, 0x6E, 0xD4, 0xF5, 0x4F, 0xFA, 0xC3, 0xB3, 0xC2, 0xF3, 0x43, 0x9B,
    0x79, 0x71, 0x8B, 0x24, 0x5F, 0x44, 0x61, 0xBA, 0x97, 0x61, 0x11, 0x8B, 0x6C, 0xF4, 0xA4, 0x30,
    0x72, 0x1F, 0x97, 0x23, 0xFC, 0x0F, 0x1E, 0x06, 0x2B, 0x7F, 0x89, 0x32, 0x49, 0xAE, 0x92, 0xBA,
    0xB5, 0x2B, 0xB2, 0xE6, 0x6C, 0x5F, 0x36, 0x4A, 0x98, 0x39, 0x2E, 0x72, 0x09, 0xB2, 0x03, 0x0E,
    0x7D, 0x67, 0x26, 0x60, 0x4F, 0x28, 0x19, 0x7C, 0x90, 0x3D, 0x52, 0x5D, 0xBD, 0x99, 0x62, 0x6F,
    0xCB, 0x48, 0x41, 0x15, 0x94, 0xD4, 0x5C, 0xD2, 0x6C, 0x85, 0x52, 0xC4, 0x37, 0x86, 0x6C, 0x88,
    0x2B, 0xE6, 0xF1, 0x46, 0x32, 0x8B, 0x12, 0x6E, 0x66, 0xAC, 0xD7, 0xD8, 0x5E, 0x37, 0xCF, 0x59,
    0xC1, 0x75, 0x2B, 0xB6, 0x83, 0xA2, 0x5E, 0x33, 0xA7, 0xFD, 0x62, 0xCE, 0x51, 0xF6, 0x48, 0x23,
    0xBA, 0x2E, 0x3F, 0x07, 0x94, 0x85, 0x27, 0x7F, 0xAD, 0x9A, 0x28, 0xA7, 0xB1, 0xC9, 0x5B, 0x66,
    0x05, 0x9B, 0x5C, 0xCA, 0x51, 0xA1, 0x81, 0x3A, 0x08, 0x7A, 0xCE, 0xD7, 0xC8, 0x8A, 0x48, 0x74,
    0x79, 0x81, 0x31, 0x5D, 0x26, 0x9F, 0x17, 0xDE, 0x0D, 0xE5, 0x06, 0xA0, 0x90, 0x68, 0xA2, 0x76,
    0x97, 0x90, 0x4A, 0x38, 0x51, 0x52, 0xEB, 0x56, 0xF2, 0x25, 0x5D, 0x5E, 0xD0, 0x7C, 0x2E, 0x89,
    0x3B, 0x48, 0x41, 0x1F, 0x85, 0x59, 0xBC, 0x44, 0xE0, 0xFF, 0xD5, 0xF4, 0xF4, 0xA2, 0x3E, 0x20,
    0xFE, 0xF2, 0x82, 0x92, 0x1B, 0x08, 0x7C, 0xB7, 0x69, 0x7F, 0x3E, 0x2A, 0x76, 0xF3, 0xB1, 0xC0,
    0x20, 0x31, 0xFF, 0x7D, 0xE9, 0x2A, 0x02, 0x6A, 0xC3, 0x3C, 0xD3, 0x38, 0xE8, 0x51, 0xEC, 0x63,
    0x14, 0xAF, 0x2E, 0xED, 0x28, 0x39, 0x4B, 0x01, 0x8E, 0x35, 0x12, 0xC5, 0x01, 0x29, 0x0A, 0x85,
    0xD2, 0x99, 0x29, 0xAA, 0x15, 0xC5, 0x75, 0x38, 0x39, 0x73, 0xC2, 0x6D, 0x0B, 0x87, 0x5A, 0x1A,
    0x24, 0x3F, 0xE7, 0x4D, 0x7F, 0x5F, 0xDC, 0x43, 0xA0, 0x9B, 0xA6, 0xDF, 0xAA, 0x4D, 0xBA, 0x69,
    0x42, 0x01, 0xFD, 0x2E, 0x65, 0x88, 0xB9, 0x38, 0xA6, 0x36, 0x84, 0x74, 0x18, 0x04, 0x5A, 0x95,
    0xDE, 0xB9, 0x16, 0xB8, 0x6A, 0x00, 0xE2, 0xC0, 0xC9, 0x1E, 0xB9, 0xE2, 0x43, 0x43, 0x03, 0xD0,
    0xA9, 0x67, 0xA5, 0x20, 0x67, 0xF2, 0x44, 0xB7, 0x25, 0x88, 0x64, 0xA5, 0x61, 0x9C, 0xE9, 0xF2,
    0x9C, 0x9C, 0x71, 0x0D, 0xB9, 0x36, 0x4A, 0x97, 0xC9, 0xC9, 0x5B, 0xA8, 0x5E, 0x72, 0x77, 0x0D,
    0x29, 0x36, 0xCF, 0x59, 0xA9, 0x14, 0x83, 0x2A, 0x5B, 0x45, 0x0B, 0xC2, 0x4E, 0x89, 0x1E, 0x89,
    0x14, 0x48, 0x69, 0xBC, 0x4C, 0x60, 0x84, 0x77, 0x74, 0x6E, 0x2A, 0x0C, 0x3B, 0x5B, 0x28, 0x55,
    0xD5, 0x8F, 0x89, 0x8F, 0x53, 0x16, 0xCA, 0x37, 0x4A, 0x04, 0x85, 0x30, 0xFB, 0x19, 0xB1, 0xD5,
    0x8B, 0xCF, 0x48, 0xB2, 0xEE, 0xB3, 0xC6, 0x10, 0x99, 0xCF, 0x7D, 0x4E, 0xD9, 0x54, 0x94, 0xD1,
    0x15, 0x28, 0xB9, 0x36, 0x8F, 0x44, 0x32, 0x94, 0x53, 0x7D, 0x71, 0x23, 0x30, 0x5B, 0x41, 0xF4,
    0xD3, 0xE7, 0x61, 0xAE, 0xC6, 0x83, 0xF8, 0xE0, 0xE5, 0x5D, 0x61, 0x1A, 0xDE, 0xFC, 0x98, 0xFB,
    0x11, 0x33, 0xFA, 0x29, 0x7F, 0x96, 0xBF, 0xAC, 0xE9, 0x9C, 0xCB, 0xA4, 0x73, 0x78, 0x8C, 0xAA,
    0x8E, 0xB9, 0xF9, 0x72, 0x8D, 0xBC, 0x53, 0x1A, 0x24, 0x05, 0x0D, 0x0B, 0x8C, 0xF2, 0x63, 0x86,
    0x3A, 0x37, 0xCF, 0x26, 0x41, 0xBF, 0x7F, 0x98, 0xA8, 0x27, 0xC9, 0x32, 0x94, 0x79, 0xD1, 0x5C,
    0x5E, 0x39, 0xF0, 0xA8, 0x85, 0xD2, 0x11, 0xCB, 0x4D, 0xFC, 0x53, 0x3F, 0x95, 0xB6, 0xC8, 0x3F,
    0xD5, 0x69, 0xAA, 0x9A, 0x17, 0xB5, 0x25, 0xA9, 0x0D, 0x15, 0x03, 0x24, 0xC1, 0xC0, 0x9A, 0xD7,
    0xC9, 0x83, 0x89, 0x65, 0x03, 0xD0, 0x29, 0x6F, 0x7C, 0xF8, 0x1B, 0x25, 0xBA, 0xA5, 0x28, 0x26,
    0xED, 0x50, 0xC4, 0xAD, 0x30, 0xEF, 0xA3, 0x80, 0x68, 0xB2, 0x43, 0x5A, 0xD3, 0x82, 0x67, 0xA4,
    0x06, 0x41, 0xD2, 0x7C, 0x24, 0xFF, 0x6C, 0x69, 0x78, 0x9C, 0x91, 0x6B, 0x95, 0x81, 0x56, 0xA8,
    0x44, 0x87, 0x8E, 0x64, 0x5E, 0x10, 0x25, 0x2A, 0x1D, 0x32, 0x23, 0xA4, 0x9D, 0x9D, 0x49, 0x2F,
    0xF4, 0xEB, 0x74, 0xFB, 0xC6, 0xD2, 0x55, 0x8C, 0x4D, 0xA5, 0xEC, 0xE4, 0xD8, 0x5B, 0x8A, 0x1D,
    0x8C, 0x48, 0xDC, 0xF2, 0x33, 0x66, 0x01, 0x79, 0xB7, 0xA9, 0x4C, 0xE7, 0x77, 0x92, 0x32, 0x93,
    0xAD, 0x65, 0x9A, 0x93, 0x33, 0xAF, 0x15, 0x82, 0x36, 0x32, 0x0A, 0xF2, 0x85, 0x53, 0xA9, 0xB9,
    0x65, 0x92, 0xC2, 0x15, 0x17, 0x73, 0x7C, 0xF3, 0x9E, 0x4E, 0x7B, 0x32, 0x21, 0xE9, 0x72, 0x25,
    0xBC, 0x09, 0x04, 0x38, 0xFD, 0x4C, 0x79, 0x00, 0x52, 0x8B, 0xB8, 0xF2, 0x56, 0xCE, 0x96, 0x0B,
    0x40, 0x5F, 0x0B, 0x83, 0x5D, 0x57, 0x5D, 0xF1, 0xDE, 0x0A, 0xF6, 0xB4, 0xEB, 0xE4, 0x86, 0x1A,
    0x30, 0x88, 0x01, 0xE9, 0x54, 0xB7, 0x03, 0x75, 0xE5, 0x0E, 0x8B, 0x11, 0x17, 0x80, 0xA5, 0x10,
    0x04, 0x71, 0xD4, 0xC9, 0x03, 0xF8, 0xB5, 0x85, 0x46, 0x61, 0x9E, 0xAD, 0x48, 0x3A, 0x81, 0x55,
    0x5F, 0x5D, 0xA3, 0xBB, 0x5B, 0xB9, 0x0B, 0x7E, 0x7D, 0x7A, 0x57, 0xBF, 0x52, 0xA5, 0xD4, 0x67,
    0x44, 0x2F, 0xA1, 0x19, 0x0E, 0x43, 0x72, 0xED, 0xCD, 0x7B, 0xFE, 0xB5, 0x94, 0x25, 0xA6, 0x48,
    0x15, 0xA0, 0x57, 0x9F, 0x27, 0xFC, 0x9E, 0x59, 0x61, 0x72, 0xC1, 0xAE, 0x03, 0x10, 0x33, 0xCA,
    0x9F, 0xA9, 0x34, 0xC7, 0x4F, 0x9D, 0x52, 0x5D, 0xED, 0x37, 0x95, 0xE9, 0x8D, 0xEB, 0x63, 0x20,
    0xA2, 0x09, 0x02, 0x58, 0xA6, 0xE0, 0xC0, 0x61, 0xF5, 0xB5, 0x99, 0x26, 0xC0, 0xCE, 0x0E, 0x0D,
    0x15, 0x85, 0x01, 0x61, 0x42, 0x24, 0xE2, 0xD2, 0x0B, 0xF1, 0x9D, 0xC2, 0x4B, 0xF9, 0x21, 0x2F,
    0x49, 0x18, 0xE1, 0x21, 0xA4, 0x9C, 0x42, 0x4F, 0x3F, 0xD8, 0xCA, 0x0B, 0x46, 0xC6, 0xFC, 0x21,
    0xC6, 0x95, 0xF0, 0xB4, 0x9B, 0x29, 0x3F, 0x9E, 0x37, 0xE7, 0xBE, 0x71, 0x4C, 0xA9, 0x16, 0xF0,
    0x86, 0x2D, 0xCC, 0x14, 0x93, 0x58, 0x7C, 0xF7, 0x49, 0xA3, 0x27, 0x7B, 0x2C, 0xC3, 0xCB, 0x60,
    0xE4, 0x97, 0xC9, 0x77, 0x3E, 0x79, 0x39, 0x0B, 0x7F, 0x56, 0xDA, 0x04, 0x5D, 0xA8, 0xB5, 0x0B,
    0x5C, 0x38, 0xFF, 0xFE, 0xD7, 0x8F, 0xEA, 0xB4, 0x59, 0xB9, 0xF3, 0x71, 0x94, 0x2A, 0x70, 0xD1,
    0x4F, 0x1D, 0xEF, 0x6E, 0x31, 0x32, 0xF0, 0x1B, 0x71, 0xF6, 0xE0, 0x3D, 0xA2, 0x4C, 0x73, 0xC5,
    0x06, 0x51, 0x55, 0xC4, 0xB9, 0x42, 0xB1, 0x3F, 0x0A, 0xD2, 0x4A, 0x71, 0xB0, 0xD1, 0xD9, 0xF3,
    0xE7, 0xEA, 0x23, 0x51, 0xB9, 0x7C, 0xA6, 0xA1, 0xDD, 0x89, 0x32, 0xD5, 0xCA, 0x25, 0x4A, 0xA0,
    0xFA, 0xFA, 0xF6, 0x75, 0xB1, 0xE3, 0xEE, 0x6C, 0x0B, 0xB9, 0xA0, 0x2A, 0xB6, 0x0A, 0x39, 0xE1,
    0x61, 0x74, 0x97, 0x3D, 0x29, 0xBF, 0x4C, 0xB6, 0x44, 0x10, 0x4F, 0xB1, 0x24, 0x7C, 0xA0, 0x57,
    0x54, 0x7A, 0x85, 0x88, 0xB7, 0x45, 0xAD, 0x97, 0x2B, 0x8B, 0x2E, 0xC5, 0x0B, 0xF2, 0xD2, 0xF4,
    0x77, 0x81, 0x81, 0xF4, 0xD2, 0x85, 0xC3, 0xDB, 0x90, 0xB0, 0x08, 0x5A, 0xB7, 0x4B, 0x81, 0xA6,
    0x10, 0xB2, 0xCB, 0x2A, 0x63, 0xFA, 0x34, 0x56, 0x2C, 0x13, 0xD0, 0x42, 0xF1, 0x30, 0xBD, 0x94,
    0x4C, 0xAB, 0x05, 0x95, 0xDA, 0x4A, 0xCD, 0xB8, 0x5E, 0x9E, 0xD8, 0xF1, 0xB4, 0x42, 0xDC, 0xD0,
    0x8C, 0x72, 0x2F, 0x52, 0x3D, 0xC3, 0x15, 0x01, 0x5D, 0x83, 0x73, 0xE6, 0xA1, 0xC1, 0xDB, 0xEA,
    0xA9, 0xD9, 0x8B, 0xAE, 0x55, 0x25, 0xB3, 0x18, 0x9F, 0xA6, 0xB4, 0xDF, 0xD1, 0xDD, 0xB0, 0xCA,
    0x50, 0x76, 0xC9, 0x28, 0x78, 0x2A, 0x7F, 0x76, 0xB0, 0x70, 0x3B, 0x97, 0x0C, 0x6A, 0x51, 0x1C,
    0x80, 0xF1, 0x10, 0xC2, 0x72, 0x16, 0x2F, 0x82, 0xD1, 0x5D, 0x4B, 0x78, 0x09, 0xBD, 0x3A, 0xAA,
    0x54, 0x16, 0xF1, 0x41, 0xF6, 0xAA, 0xCB, 0x2D, 0xF6, 0x2A, 0xDA, 0x93, 0xE5, 0x8B, 0xA0, 0x8A,
    0x1B, 0x91, 0x6C, 0xE7, 0xD2, 0xCD, 0x1F, 0x4E, 0xC9, 0x7E, 0x6D, 0xEE, 0x48, 0xB1, 0xDA, 0x53,
    0x1D, 0xC5, 0x8B, 0x9E, 0x32, 0x05, 0x5E, 0x30, 0x38, 0xA1, 0xAA, 0xA4, 0x09, 0xF2, 0xCD, 0x3E,
    0xE6, 0x0E, 0x96, 0x90, 0x10, 0x4E, 0x8B, 0x5A, 0x5A, 0x35, 0xB6, 0x92, 0x2D, 0x13, 0x0C, 0x73,
    0xB9, 0x80, 0xF5, 0xAB, 0xD8, 0x47, 0xA2, 0xC9, 0x4C, 0x35, 0x1C, 0xC9, 0x96, 0x45, 0xCE, 0x44,
    0xF8, 0x43, 0x24, 0xE3, 0x92, 0x88, 0x8E, 0x8F, 0x5D, 0x39, 0x16, 0x92, 0xC3, 0x3F, 0x6D, 0xC3,
    0xBE, 0x26, 0x2C, 0x07, 0x50, 0x8C, 0x7E, 0x9C, 0x4A, 0x1B, 0xFC, 0x5B, 0x7A, 0x38, 0x6F, 0x3D,
    0xB1, 0x7A, 0xD5, 0xB3, 0xD1, 0x3E, 0x5B, 0x8A, 0xEF, 0xB1, 0xD2, 0x52, 0x58, 0xA4, 0xE3, 0x54,
    0x48, 0xCA, 0xCA, 0x0A, 0x7E, 0xA6, 0xA5, 0xB4, 0x48, 0xED, 0xCC, 0x17, 0x40, 0x17, 0xF9, 0x63,
    0xD5, 0xCD, 0x9F, 0x34, 0x31, 0x89, 0xAA, 0x1E, 0x32, 0x22, 0x58, 0xE9, 0x12, 0x4A, 0x23, 0x95,
    0xC3, 0xBC, 0x02, 0xF0, 0x5F, 0xE2, 0x14, 0xAE, 0x9E, 0x19, 0xD5, 0x1E, 0x8F, 0x21, 0xB8, 0xB9,
    0x76, 0xD9, 0xFA, 0x47, 0x80, 0x81, 0x6D, 0xE9, 0x7A, 0xB0, 0x73, 0x4D, 0xD6, 0x20, 0xB1, 0xB4,
    0x19, 0x0E, 0x45, 0xD7, 0xBB, 0xC7, 0x47, 0x64, 0x30, 0x80, 0x02, 0xD7, 0x7C, 0xFB, 0x0D, 0xBF,
    0x95, 0x74, 0x53, 0x50, 0xF3, 0x96, 0x8A, 0xE8, 0x25, 0x7B, 0x1E, 0xC9, 0x5E, 0x6C, 0xC2, 0x3C,
    0xB6, 0x63, 0x43, 0xF5, 0xC3, 0x81, 0x97, 0xCD, 0xD9, 0x29, 0xCC, 0x47, 0x33, 0xF5, 0x04, 0x4F,
    0xF5, 0x79, 0x29, 0xD7, 0x66, 0x71, 0x85, 0xD6, 0x2D, 0xBB, 0x31, 0x13, 0x38, 0x8A, 0xB7, 0x75,
    0x4E, 0xCA, 0x65, 0x37, 0xE4, 0x47, 0x1A, 0x36, 0xF2, 0x8E, 0xCD, 0xBB, 0x04, 0x55, 0xCF, 0xFA,
    0x9E, 0x07, 0x56, 0x0B, 0xC2, 0x6F, 0xF9, 0x01, 0x9D, 0x7F, 0x4D, 0x28, 0x57, 0x31, 0x06, 0xE3,
    0xA2, 0xC4, 0x5B, 0x15, 0xD0, 0x57, 0x77, 0x59, 0xA2, 0x8A, 0xE4, 0x2A, 0x74, 0x20, 0x92, 0x3B,
    0x73, 0x2C, 0x5E, 0x32, 0x86, 0x0E, 0xC4, 0x31, 0x35, 0x20, 0x7C, 0x65, 0x16, 0xDF, 0x45, 0x80,
    0xCB, 0xE6, 0xC8, 0x47, 0x88, 0xEE, 0x91, 0xFC, 0x6F, 0x04, 0xEA, 0xAD, 0xC8, 0x39, 0x8A, 0x95,
    0x11, 0xC0, 0x11, 0x71, 0x42, 0x57, 0x8E, 0xE9, 0x46, 0xFF, 0x8F, 0x0A, 0x9E, 0x51, 0x90, 0x93,
    0xE9, 0xDC, 0xE5, 0x5F, 0x5E, 0x85, 0x9E, 0x4E, 0x4C, 0xFC, 0x95, 0x11, 0x71, 0xE5, 0xC3, 0x63,
    0x54, 0xDA, 0x38, 0xE5, 0xF3, 0x83, 0xB0, 0xFC, 0xA7, 0x0F, 0xEF, 0x7E, 0x7B, 0xCF, 0x39, 0x9D,
    0x7F, 0x22, 0x43, 0x16, 0x9D, 0x51, 0xBB, 0xFF, 0xD3, 0x94, 0xAB, 0xF3, 0xFE, 0xE0, 0xC3, 0xFA,
    0x8B, 0x3E, 0xDB, 0xBF, 0x30, 0xAC, 0xE5, 0xDF, 0x3F, 0xD8, 0xA5, 0x82, 0xFC, 0x3F, 0x5B, 0x7F,
    0xDB, 0x25, 0x5A, 0x20, 0xFA, 0x61, 0x7C, 0x4B, 0x1A, 0xDE, 0x3F, 0x5C, 0x79, 0x87, 0x9B, 0x43,
    0x84, 0x85, 0xE3, 0x02, 0x7F, 0xA8, 0xDE, 0x9F, 0xB1, 0xC4, 0x87, 0x6E, 0x20, 0xCE, 0xFD, 0xE1,
    0x7E, 0xC9, 0xFE, 0xFD, 0xB7, 0xD6, 0xAE, 0x92, 0x75, 0xA6, 0xCC, 0xB8, 0xEC, 0xFE, 0x0F, 0xE4,
    0x1C, 0x55, 0xB9, 0x70, 0x68, 0xA0, 0xF7, 0x02, 0x54, 0x55, 0xC4, 0xBE, 0x4D, 0xDA, 0x09, 0x62,
    0xF7, 0x7F, 0xF8, 0x97, 0x2A, 0x22, 0x3D, 0x28, 0xD7, 0xC7, 0xC6, 0x51, 0xAF, 0xF8, 0x80, 0xB5,
    0x94, 0xD3, 0x24, 0x0F, 0x08, 0x3F, 0xCD, 0x96, 0xBA, 0xF4, 0x92, 0x66, 0xD7, 0x35, 0xDF, 0xEE,
    0xE9, 0xB7, 0x7B, 0xF4, 0xD6, 0x8C, 0x09, 0x27, 0x51, 0x5C, 0x6B, 0x58, 0x09, 0x57, 0x37, 0x23,
    0x29, 0xBF, 0xC2, 0x48, 0x26, 0x39, 0xD1, 0x28, 0xD5, 0x34, 0xFD, 0xEA, 0xAB, 0x64, 0xD3, 0xB4,
    0x52, 0xE4, 0xB4, 0x35, 0x60, 0x01, 0x44, 0xD6, 0x6C, 0xD3, 0x38, 0x3E, 0x15, 0xBB, 0x53, 0x70,
    0x4D, 0x9F, 0x6C, 0xB1, 0x9F, 0x3B, 0x81, 0x60, 0x2B, 0xB5, 0x06, 0x3F, 0xF5, 0xE7, 0xCF, 0xA7,
    0x08, 0x4C, 0x67, 0x67, 0xE0, 0xE6, 0xB5, 0xF0, 0x66, 0xAD, 0x5B, 0x55, 0x36, 0xE8, 0xF6, 0x83,
    0x6B, 0xF1, 0x34, 0x0E, 0x28, 0x16, 0x81, 0xF4, 0x41, 0x78, 0x21, 0xB6, 0xEF, 0x16, 0x46, 0x26,
    0x65, 0x9F, 0xA6, 0xF0, 0x32, 0x70, 0x82, 0xEB, 0x73, 0xB6, 0x46, 0xB2, 0xBC, 0x44, 0x9C, 0xE3,
    0xC3, 0xC7, 0xD0, 0xA2, 0xEA, 0x79, 0x3F, 0x92, 0xCF, 0xD2, 0xCF, 0x8D, 0xEC, 0x46, 0x47, 0xF6,
    0x3B, 0xDA, 0xB3, 0x92, 0xB0, 0xFB, 0x5C, 0xB1, 0x11, 0xEA, 0x16, 0xC0, 0x12, 0x8B, 0x40, 0x5F,
    0x94, 0xEC, 0xE7, 0x53, 0x67, 0x1A, 0xD4, 0xC7, 0x7A, 0x6D, 0xB9, 0x43, 0x43, 0x0E, 0xF4, 0xA9,
    0x4E, 0x5E, 0x5C, 0x7B, 0xAB, 0x01, 0x5D, 0x32, 0x85, 0x8A, 0x0C, 0x3F, 0xEE, 0x0D, 0x87, 0x5C,
    0x39, 0x8D, 0xC3, 0xD7, 0xDF, 0x36, 0x30, 0x85, 0xD5, 0x66, 0x1A, 0x50, 0x86, 0x0A, 0xCD, 0x1E,
    0x99, 0xBA, 0x4E, 0x0A, 0xD5, 0x6E, 0x4A, 0x05, 0x56, 0x78, 0xD2, 0xF3, 0xA3, 0x2F, 0x25, 0x98,
    0x7A, 0xDB, 0xBB, 0xA0, 0xCC, 0xA9, 0x37, 0x3F, 0x21, 0x55, 0xE1, 0xA2, 0xE8, 0x86, 0x88, 0xE8,
    0x4D, 0xED, 0x0D, 0x06, 0xA5, 0x0C, 0xCE, 0x38, 0xED, 0x6B, 0xC8, 0xD5, 0x96, 0x85, 0xBA, 0x73,
    0x2D, 0xF2, 0x0C, 0x55, 0xB4, 0x14, 0x85, 0xC1, 0x35, 0x07, 0xAC, 0xEE, 0xDB, 0x0C, 0x7B, 0xC1,
    0x12, 0x50, 0x32, 0x76, 0xC2, 0xC1, 0xEB, 0x01, 0x36, 0x11, 0xB0, 0xCB, 0x41, 0xAA, 0x1A, 0x07,
    0xDA, 0xA3, 0x84, 0xDD, 0xAC, 0x59, 0x45, 0x7A, 0xCD, 0xFA, 0x37, 0xCA, 0x1B, 0x1E, 0xC3, 0xDF,
    0xAC, 0x85, 0x0A, 0x18, 0x89, 0x91, 0x23, 0x24, 0xB5, 0x77, 0x82, 0x72, 0x76, 0x90, 0xD1, 0x6C,
    0xDA, 0xE4, 0x97, 0x9B, 0xD7, 0x16, 0x02, 0xBA, 0x10, 0x65, 0xAE, 0x95, 0x0B, 0x23, 0xF2, 0x03,
    0x47, 0x94, 0x9B, 0x41, 0x5A, 0xF3, 0xC7, 0x3A, 0x25, 0xDE, 0xBB, 0x68, 0xDB, 0x15, 0x8D, 0x74,
    0xB7, 0x45, 0xB9, 0x01, 0xB0, 0x7F, 0x75, 0x2D, 0x4C, 0x26, 0x9B, 0x57, 0x87, 0xD1, 0x84, 0x74,
    0xEE, 0xDE, 0x7C, 0x56, 0x3E, 0x6E, 0x39, 0x7D, 0xF4, 0xAC, 0x90, 0x98, 0xDB, 0x55, 0x01, 0xAB,
    0xE5, 0xBD, 0x13, 0x57, 0xF3, 0x99, 0x60, 0xB0, 0xF1, 0x60, 0xA0, 0xC6, 0x5B, 0x33, 0x50, 0x59,
    0xB0, 0xB8, 0x75, 0x7F, 0x7E, 0x93, 0xDA, 0xD1, 0xC3, 0x5D, 0x2C, 0x21, 0x6E, 0xFD, 0x56, 0x26,
    0x60, 0xDC, 0x3F, 0xA6, 0xC6, 0xFF, 0x88, 0xEB, 0xBF, 0xCA, 0x97, 0xC7, 0x94, 0xA0, 0xDC, 0x04,
    0x3E, 0xB6, 0x00, 0x67, 0xCE, 0x87, 0xAC, 0x02, 0xFC, 0xB8, 0x8C, 0x99, 0x4B, 0x49, 0xD0, 0x11,
    0x64, 0xCA, 0x0E, 0xCB, 0xE2, 0x83, 0xC0, 0x4E, 0x25, 0x3E, 0x2A, 0x81, 0x0E, 0xD3, 0xB0, 0x04,
    0xC3, 0x36, 0x3B, 0x60, 0x2D, 0x19, 0xA7, 0x9A, 0x57, 0x69, 0xE9, 0x1F, 0x7F, 0xF1, 0xE3, 0x47,
    0x86, 0x48, 0xDE, 0x5D, 0xF9, 0xE2, 0x18, 0xBB, 0xC8, 0x6B, 0x5F, 0x24, 0xB4, 0x27, 0x9D, 0xB0,
    0x00, 0x76, 0x0B, 0x0C, 0xF3, 0x94, 0x34, 0x9C, 0xA3, 0x5D, 0xF9, 0xFC, 0x6C, 0x9B, 0x20, 0xC3,
    0x4D, 0xAD, 0x0E, 0x29, 0x62, 0xB0, 0xE6, 0x5C, 0x89, 0xF4, 0x7E, 0x00, 0x38, 0xBC, 0x12, 0x92,
    0x60, 0xA4, 0x93, 0x3F, 0xD6, 0xDD, 0xB8, 0x63, 0xD7, 0x67, 0x09, 0x9A, 0xA8, 0x74, 0x3E, 0x93,
    0x44, 0x46, 0xC5, 0xBB, 0x7F, 0xE3, 0x76, 0x38, 0x3D, 0x46, 0x78, 0x96, 0x2D, 0x6A, 0xA9, 0xEA,
    0xE4, 0xA2, 0xA8, 0x94, 0x27, 0xD3, 0x33, 0xF2, 0x27, 0xD5, 0x5D, 0x2A, 0x87, 0x0E, 0xA3, 0xC5,
    0x0E, 0xAF, 0x59, 0x6D, 0x93, 0xB3, 0xA2, 0x49, 0x4E, 0x8C, 0xD5, 0x22, 0x10, 0x24, 0x6C, 0xDE,
    0x3A, 0x25, 0x97, 0x0B, 0x6D, 0xAE, 0xCA, 0x03, 0xC8, 0x7A, 0x26, 0xC9, 0x2F, 0xD1, 0xA7, 0x82,
    0x3A, 0x05, 0xE9, 0xF7, 0x41, 0x92, 0xDD, 0x6C, 0x10, 0xA8, 0x2B, 0x0A, 0x89, 0xA1, 0x95, 0x51,
    0xCE, 0x57, 0xFD, 0xDC, 0x93, 0xAF, 0xBC, 0x25, 0x4E, 0xAF, 0x20, 0x20, 0xDB, 0x3D, 0xFC, 0xAB,
    0x56, 0xAC, 0x94, 0x2E, 0x7F, 0x4A, 0xED, 0x92, 0xEF, 0x46, 0xC2, 0x2D, 0x19, 0x19, 0xCB, 0xE9,
    0x4D, 0xB3, 0xE8, 0x1C, 0x13, 0x18, 0xD3, 0x4F, 0x49, 0x5A, 0x4F, 0x67, 0xE5, 0x26, 0x23, 0xC1,
    0xE7, 0x25, 0x76, 0x25, 0x1F, 0x6E, 0xDA, 0xED, 0x3F, 0x60, 0x67, 0xFF, 0x5B, 0x91, 0x8D, 0xB8,
    0x84, 0x3D, 0x1B, 0x55, 0xCB, 0xEC, 0x25, 0x21, 0x87, 0x8A, 0x21, 0xD4, 0x3F, 0x1D, 0xF3, 0xEB,
    0x64, 0xE3, 0xF5, 0xBA, 0xE2, 0x38, 0xC3, 0x67, 0x1A, 0xF5, 0x8A, 0x01, 0x7D, 0x9A, 0x06, 0x94,
    0x2E, 0x67, 0x73, 0x5C, 0x15, 0xC8, 0xF5, 0xCB, 0x70, 0x1B, 0x6C, 0x00, 0x0C, 0xD0, 0x52, 0xA0,
    0xEA, 0x0B, 0x80, 0x4A, 0x9D, 0xC2, 0x5B, 0x3D, 0x6B, 0x06, 0x3A, 0x9F, 0x4F, 0xDE, 0xE8, 0x46,
    0x72, 0xE6, 0xDA, 0xC4, 0x18, 0x82, 0x6B, 0x7F, 0x35, 0x1D, 0x06, 0x40, 0x4C, 0xCE, 0x69, 0xE4,
    0xC3, 0x28, 0xD8, 0xD5, 0x32, 0x6E, 0x1F, 0x61, 0x8F, 0x2C, 0xD5, 0xC8, 0x9F, 0xEB, 0x92, 0x6B,
    0x99, 0xCA, 0xD6, 0x1C, 0x5F, 0xF4, 0x24, 0x61, 0x08, 0xDC, 0xDC, 0xD4, 0x88, 0xA0, 0xFA, 0x20,
    0xEF, 0x02, 0x7D, 0x5C, 0x56, 0xB3, 0xB6, 0xE7, 0xE7, 0xFA, 0x34, 0xC8, 0x99, 0x45, 0x13, 0xE2,
    0xE2, 0x9D, 0xA8, 0x97, 0x94, 0x38, 0x2D, 0xE2, 0xE3, 0xEA, 0x56, 0x96, 0x47, 0x87, 0xE3, 0x94,
    0x46, 0x3E, 0x5E, 0x8E, 0x0C, 0x0F, 0xD7, 0x85, 0x53, 0xDC, 0x87, 0xB2, 0xA8, 0xCC, 0xB9, 0x28,
    0x10, 0xE0, 0x97, 0x57, 0xB0, 0x06, 0x42, 0x18, 0x81, 0x70, 0x7F, 0x7F, 0x8A, 0x78, 0xE3, 0xA8,
    0x7B, 0x0D, 0xC8, 0x9A, 0x14, 0x87, 0x74, 0x57, 0x42, 0x6B, 0xA3, 0x0B, 0x61, 0x42, 0x29, 0x64,
    0x97, 0xBE, 0xAE, 0x7A, 0x5C, 0xFE, 0xA9, 0xC7, 0xC0, 0x7E, 0x81, 0xC2, 0x6F, 0xA2, 0xAE, 0x66,
    0x37, 0xE9, 0xE7, 0x06, 0xE2, 0x55, 0x3C, 0x0A, 0x95, 0xB4, 0x25, 0xFE, 0x61, 0x52, 0x40, 0x3D,
    0xE5, 0x89, 0xA3, 0x4F, 0xF1, 0x44, 0x7E, 0xBC, 0xB4, 0x2C, 0x45, 0x01, 0x2B, 0x55, 0x94, 0xED,
    0x9B, 0x93, 0x7A, 0x60, 0xFB, 0x95, 0x65, 0x88, 0x5C, 0xE2, 0x2B, 0xA5, 0x0C, 0x2F, 0x8E, 0x80,
    0x2A, 0xFE, 0x4B, 0x9E, 0x13, 0xAA, 0x60, 0xD1, 0xF9, 0xCD, 0x18, 0x29, 0x94, 0xD2, 0x91, 0xD7,
    0x0F, 0x13, 0x58, 0xD5, 0x5A, 0xD8, 0xF6, 0xC3, 0x1C, 0x29, 0xB7, 0x8D, 0x79, 0x43, 0xF6, 0xA4,
    0x2B, 0x7E, 0x6A, 0x44, 0xCE, 0xB7, 0xFF, 0x1C, 0xDC, 0xFE, 0xD0, 0xFB, 0x54, 0x32, 0x56, 0x39,
    0x10, 0x21, 0x7E, 0xC7, 0xBB, 0xDF, 0xB5, 0x78, 0xC6, 0x7E, 0x62, 0xDD, 0x73, 0xE7, 0x0D, 0x5E,
    0xD2, 0xCD, 0xD8, 0xCA, 0x42, 0xE0, 0xEC, 0x9D, 0x3B, 0xDF, 0xF7, 0xC8, 0xA4, 0x39, 0x5C, 0x6A,
    0xC3, 0xB7, 0xB3, 0x7F, 0xBE, 0xAE, 0x88, 0x65, 0x72, 0x57, 0xB2, 0x0A, 0x19, 0x06, 0x8E, 0x71,
    0x6E, 0x15, 0xED, 0xDC, 0x6A, 0x78, 0x39, 0x62, 0x84, 0x64, 0x20, 0x38, 0xC5, 0x39, 0x4D, 0x35,
    0x60, 0xBF, 0x8E, 0x88, 0x2A, 0x7E, 0x8D, 0xDC, 0xD6, 0xBA, 0xE5, 0x7B, 0x82, 0xC2, 0x7E, 0x71,
    0x41, 0xF6, 0x57, 0x2A, 0x40, 0x8A, 0x06, 0x24, 0x0E, 0x15, 0x4A, 0x29, 0x9A, 0xC2, 0x55, 0xA8,
    0x27, 0xE0, 0x5C, 0xF2, 0x9C, 0x2E, 0xF5, 0x73, 0xD9, 0x15, 0x98, 0x85, 0xC5, 0x70, 0x40, 0xA3,
    0xA9, 0x73, 0x13, 0xA7, 0xD2, 0xAB, 0xC1, 0xDB, 0x7F, 0x7E, 0x82, 0x24, 0x07, 0xAF, 0xE8, 0x4F,
    0xA0, 0x92, 0x39, 0x18, 0x35, 0xB5, 0xB9, 0xFA, 0xB4, 0x77, 0xFE, 0x6A, 0x30, 0xBF, 0x7E, 0xFE,
    0x1C, 0xBA, 0xE4, 0x2F, 0x5F, 0xAE, 0xDD, 0x79, 0xB9, 0x8B, 0xFC, 0x48, 0xB8, 0xE4, 0x23, 0x61,
    0xAD, 0x64, 0x31, 0x82, 0x66, 0x29, 0x8B, 0x77, 0x9E, 0xC2, 0x7B, 0xE3, 0xB2, 0x98, 0xEA, 0x28,
    0xF0, 0x47, 0x46, 0x71, 0xDE, 0xDF, 0xB8, 0x47, 0x06, 0x0C, 0xCE, 0x15, 0x89, 0x98, 0x57, 0xA0,
    0x50, 0x35, 0x59, 0x84, 0x49, 0x05, 0x5B, 0x49, 0xBD, 0x51, 0x97, 0x75, 0x5A, 0x9F, 0xE7, 0xA5,
    0x2C, 0xCB, 0xBA, 0x3E, 0x98, 0xC5, 0xF6, 0x10, 0xC6, 0xA0, 0x8B, 0x1E, 0xFF, 0xDB, 0x96, 0xCB,
    0x63, 0xF5, 0x27, 0xF3, 0xC7, 0xE4, 0x23, 0xDE, 0x6F, 0x6C, 0xA6, 0xD8, 0xE5, 0xB5, 0x50, 0xB0,
    0xA0, 0x88, 0x50, 0x49, 0xF5, 0x33, 0x27, 0xDC, 0x60, 0x65, 0xA5, 0x2C, 0x93, 0xCE, 0x88, 0x4B,
    0x59, 0xA6, 0x60, 0xE4, 0xE4, 0xCF, 0x5D, 0xBB, 0xDC, 0xB7, 0x02, 0x34, 0xDB, 0x49, 0xAB, 0x71,
    0x3C, 0x05, 0x99, 0x61, 0xF3, 0xA9, 0xD1, 0x29, 0x5E, 0xC9, 0x0E, 0xA8, 0xD2, 0x15, 0x85, 0x66,
    0x4C, 0x47, 0xF8, 0xA6, 0x4E, 0x9D, 0xE6, 0x0A, 0x38, 0xC1, 0xF7, 0x7E, 0xCA, 0xB5, 0xD8, 0x34,
    0xA2, 0x22, 0x3D, 0xD1, 0xD8, 0x27, 0x56, 0x9B, 0xB3, 0xCB, 0xF0, 0x37, 0x77, 0x11, 0x99, 0x9B,
    0x16, 0xEB, 0xC2, 0xB8, 0x33, 0xA6, 0x07, 0x0F, 0x51, 0x80, 0x15, 0x3B, 0xF8, 0xAF, 0xE9, 0xBE,
    0xE4, 0x4A, 0xB1, 0x6D, 0x46, 0x13, 0xB9, 0x3E, 0x59, 0xB9, 0xAA, 0xD3, 0x39, 0x24, 0x17, 0x2C,
    0x83, 0x28, 0x0F, 0x2B, 0xA7, 0xDC, 0xB0, 0xEC, 0x41, 0x48, 0xF7, 0x2D, 0x33, 0x91, 0x32, 0xDD,
    0xA5, 0xF1, 0xCE, 0xFE, 0x0B, 0x3C, 0x40, 0xAA, 0xDA, 0x6C, 0xDD, 0x1A, 0x6E, 0xEA, 0xF4, 0x52,
    0x5C, 0xED, 0x8B, 0x7C, 0x5D, 0xC6, 0xD8, 0xC4, 0xDF, 0xB9, 0x66, 0x70, 0x12, 0x5A, 0x9E, 0x22,
    0x47, 0x0D, 0xE9, 0x8B, 0x98, 0x08, 0x22, 0x55, 0xC9, 0xE0, 0x4F, 0x57, 0x5D, 0x41, 0xBD, 0x79,
    0x26, 0xEA, 0x5B, 0xBF, 0x94, 0x9D, 0x99, 0x3E, 0xFD, 0x24, 0x0F, 0xE7, 0xFA, 0x0A, 0x06, 0xE5,
    0xB5, 0x6D, 0x94, 0x40, 0x3F, 0xA4, 0x63, 0xE8, 0x01, 0x25, 0x4D, 0x04, 0xA8, 0xAB, 0x8A, 0x90,
    0x5F, 0xBD, 0x12, 0x1B, 0x54, 0x16, 0x95, 0x0A, 0xDC, 0xD4, 0xC3, 0x92, 0x80, 0xAD, 0x42, 0x6A,
    0x94, 0x6A, 0x25, 0xD2, 0x11, 0x6D, 0xCF, 0xAE, 0xA9, 0x6E, 0xFB, 0x4A, 0xD9, 0xFA, 0xA2, 0x37,
    0x6F, 0xFE, 0x82, 0x62, 0xC8, 0x22, 0xD3, 0x2D, 0x95, 0xEC, 0xC2, 0xDA, 0xE9, 0x35, 0xF7, 0x76,
    0x85, 0xB8, 0x53, 0x2B, 0xB4, 0x6E, 0x51, 0x6B, 0x3C, 0x6C, 0x31, 0xEE, 0xA7, 0xF8, 0xC5, 0xAD,
    0xD2, 0x2A, 0xBA, 0x85, 0xD0, 0x11, 0xE3, 0x2E, 0x08, 0x7C, 0x91, 0xE3, 0x2D, 0xCD, 0x73, 0xBC,
    0x89, 0xE8, 0x4A, 0x0E, 0xA1, 0x95, 0x2B, 0xC6, 0x95, 0x39, 0xB4, 0x94, 0xE9, 0xCD, 0x4C, 0x3C,
    0x59, 0xBA, 0x45, 0x7D, 0x33, 0x23, 0x5A, 0x29, 0x0D, 0x24, 0x41, 0x20, 0xB5, 0x00, 0x5E, 0x18,
    0x8D, 0x1B, 0xF0, 0xAC, 0x9C, 0x50, 0xC4, 0xA8, 0x4A, 0x2A, 0xA7, 0x6D, 0x30, 0x81, 0x64, 0x20,
    0x90, 0x64, 0x38, 0xA9, 0x61, 0xEF, 0x34, 0x62, 0x7D, 0x39, 0x22, 0x8C, 0xE2, 0xEC, 0x02, 0x4A,
    0xD5, 0x36, 0x09, 0x94, 0x1D, 0xF4, 0x33, 0xD7, 0xE0, 0x44, 0x55, 0x95, 0xDB, 0xB4, 0x1F, 0x9C,
    0xAE, 0xAC, 0xD8, 0x84, 0xE2, 0xF4, 0x2D, 0x4C, 0x3A, 0x81, 0xAF, 0x97, 0x3A, 0xA4, 0x0A, 0xE8,
    0x01, 0x9A, 0x7C, 0x75, 0xB8, 0x06, 0xE7, 0xDD, 0xDC, 0xBA, 0xBE, 0x5C, 0x65, 0x1B, 0x9D, 0xCA,
    0x5A, 0xFD, 0x6D, 0x69, 0x5D, 0xBA, 0x7B, 0x94, 0xD7, 0xE5, 0xAB, 0xB3, 0xB6, 0x18, 0x2E, 0xB3,
    0x42, 0x92, 0xDF, 0xD2, 0x0B, 0x8E, 0x84, 0xD7, 0x4E, 0x36, 0xDB, 0x96, 0x8A, 0xF3, 0x1C, 0x99,
    0xDE, 0xC1, 0x75, 0x57, 0x2A, 0xC3, 0xEC, 0xA5, 0x16, 0x50, 0x32, 0x15, 0x26, 0x79, 0xAC, 0x03,
    0xBD, 0x9B, 0xC6, 0xA0, 0xEF, 0xE4, 0x21, 0x41, 0x1A, 0x90, 0xBC, 0x4F, 0x0A, 0xC7, 0xC7, 0xB2,
    0x22, 0x8B, 0x95, 0x5B, 0x44, 0x47, 0xE4, 0x7E, 0xBC, 0x8F, 0xCB, 0x29, 0xA7, 0x5D, 0xA9, 0xD5,
    0xE7, 0xFF, 0x9F, 0xE4, 0xDA, 0xC9, 0x7D, 0x4F, 0xB5, 0xB5, 0x4A, 0x40, 0x54, 0xB9, 0xA0, 0x48,
    0x65, 0xA2, 0x33, 0x57, 0xC7, 0x74, 0xDD, 0x26, 0xB7, 0xEC, 0x28, 0xF7, 0x1F, 0xE6, 0x64, 0x00,
    0x92, 0xCD, 0x6F, 0xBF, 0x43, 0x97, 0xC2, 0xC4, 0x30, 0x03, 0x1B, 0xF0, 0x7F, 0x2C, 0xD8, 0x49,
    0x9C, 0xB4, 0x37, 0xE5, 0x24, 0x45, 0x47, 0x4A, 0x21, 0x2F, 0xD5, 0xDB, 0x2F, 0xFB, 0x7F, 0x11,
    0xAC, 0x5F, 0x9D, 0xC1, 0xA8, 0x74, 0x0B, 0xB7, 0x80, 0xB6, 0x74, 0x13, 0xB7, 0xE6, 0x3E, 0x52,
    0x36, 0x0C, 0xE6, 0x82, 0x95, 0xDC, 0x29, 0x4E, 0x28, 0x2D, 0x54, 0x4E, 0x28, 0xCA, 0x3C, 0xD6,
    0x59, 0xBD, 0xB6, 0xDD, 0x30, 0x6E, 0x6C, 0x2A, 0x0E, 0xD0, 0x2F, 0x08, 0x9A, 0xB4, 0x63, 0x92,
    0x35, 0xFA, 0x82, 0x52, 0x7E, 0xE7, 0xA9, 0x35, 0x71, 0x6A, 0xC1, 0x65, 0x88, 0x16, 0xA8, 0x32,
    0xC4, 0x47, 0x98, 0x0B, 0xD5, 0x84, 0xDB, 0xFC, 0xE5, 0x63, 0xCC, 0x85, 0x77, 0x2E, 0xD0, 0x57,
    0xC3, 0x9F, 0xAF, 0xA8, 0xE7, 0xED, 0x38, 0xA1, 0xD3, 0x68, 0xB2, 0xB2, 0x39, 0x76, 0x91, 0xE5,
    0x5A, 0x95, 0x69, 0x48, 0xE3, 0xCF, 0x6B, 0x7D, 0xFC, 0xE4, 0x2E, 0xF9, 0xEE, 0x30, 0xA0, 0x1B,
    0xA9, 0x08, 0x91, 0x69, 0x98, 0x95, 0xA3, 0x28, 0xE7, 0xB8, 0xD0, 0x07, 0x33, 0x5C, 0x0E, 0x5F,
    0x29, 0x88, 0xC8, 0x6B, 0x20, 0x0C, 0xAC, 0xE8, 0x52, 0x02, 0x81, 0xD3, 0xCE, 0x73, 0xBA, 0xBE,
    0x21, 0x07, 0x42, 0x2C, 0xF3, 0x24, 0xF7, 0x56, 0x9D, 0x28, 0x6D, 0x87, 0x23, 0x3E, 0x94, 0x13,
    0xE4, 0x88, 0xF8, 0xB7, 0xCF, 0x09, 0x8D, 0xB7, 0x91, 0x48, 0xA8, 0x2E, 0xE3, 0x3C, 0x89, 0x5A,
    0x3E, 0xD4, 0x3C, 0x13, 0xDB, 0x72, 0xC1, 0x77, 0xA2, 0x69, 0x4D, 0x32, 0x6F, 0x37, 0xD5, 0xED,
    0x83, 0xB7, 0x5B, 0x95, 0x71, 0xAC, 0xDE, 0x65, 0x28, 0x69, 0xAA, 0x60, 0xD8, 0x75, 0x19, 0x2E,
    0x7C, 0x1D, 0xA4, 0xAA, 0x22, 0x17, 0xF4, 0xDA, 0x1D, 0xBB, 0x3F, 0x2F, 0xF3, 0x10, 0xBF, 0xF1,
    0xB8, 0x98, 0xDD, 0x14, 0xD9, 0x9F, 0x86, 0xFF, 0xAF, 0x5F, 0xDE, 0xFE, 0x9C, 0x65, 0x0B, 0x75,
    0xB7, 0x1E, 0x38, 0x83, 0x6B, 0xE6, 0x65, 0x9A, 0x72, 0x4D, 0x9E, 0x23, 0xC7, 0x21, 0x80, 0x68,
    0x53, 0x09, 0xF0, 0x49, 0x55, 0xFC, 0x99, 0x2F, 0xCC, 0x6B, 0x6E, 0xDE, 0xCA, 0xE7, 0xD0, 0xAD,
    0x7C, 0xF5, 0x75, 0x4B, 0x77, 0xEB, 0x39, 0xA5, 0x4B, 0xF5, 0x62, 0xA8, 0xFD, 0x33, 0x5C, 0xE0,
    0x07, 0x91, 0x69, 0xCE, 0x6B, 0x75, 0xED, 0x0A, 0x14, 0xE1, 0x1F, 0x4D, 0xAB, 0x49, 0xEE, 0x52,
    0x9B, 0xF7, 0x10, 0x0A, 0xDB, 0x47, 0xEE, 0xE1, 0x4B, 0x76, 0x0A, 0x15, 0x2C, 0xBB, 0x1C, 0x18,
    0xD7, 0x63, 0xA1, 0x12, 0x5A, 0xF1, 0xC7, 0x7F, 0x47, 0x36, 0xFD, 0x5D, 0x12, 0x6F, 0xB1, 0x0A,
    0xAD, 0xED, 0x50, 0xBB, 0xA4, 0x74, 0x10, 0x15, 0xB8, 0x5D, 0xBE, 0xE2, 0x1B, 0xAA, 0x72, 0xE8,
    0x91, 0x27, 0x8B, 0x5C, 0xC6, 0xF3, 0x7B, 0xC2, 0xE1, 0x05, 0x74, 0xCA, 0xB1, 0x27, 0xAD, 0xBD,
    0x5E, 0xF3, 0xD0, 0xE1, 0x47, 0x83, 0xAA, 0x66, 0x52, 0x83, 0x0D, 0xF6, 0x8E, 0xED, 0x14, 0xFA,
    0xA6, 0xBD, 0x3D, 0xCA, 0x61, 0x51, 0xEE, 0x94, 0x74, 0x61, 0x29, 0xBC, 0xDE, 0x53, 0x9F, 0xFC,
    0x95, 0xB7, 0xB3, 0x09, 0xC7, 0x0F, 0xA3, 0x9D, 0x9C, 0x1C, 0x6B, 0x03, 0x87, 0x24, 0xA8, 0xA0,
    0x82, 0x25, 0x9A, 0xCB, 0x2C, 0x8F, 0x80, 0x92, 0x24, 0xFE, 0x26, 0xD1, 0x3E, 0xE2, 0x45, 0xD8,
    0xB3, 0xD4, 0x4D, 0x7D, 0x7A, 0x1A, 0x2D, 0xB5, 0xF9, 0x35, 0x08, 0xF8, 0xB0, 0xBD, 0x13, 0x06,
    0x8F, 0x1B, 0x8F, 0x5A, 0x80, 0xBC, 0xFB, 0x51, 0xEE, 0x65, 0x08, 0x69, 0x30, 0xA7, 0x0C, 0x6B,
    0xC6, 0x3C, 0x2C, 0xFC, 0xA4, 0xDE, 0x83, 0x81, 0xAE, 0x7E, 0xDE, 0x26, 0xC6, 0x21, 0xDA, 0xE1,
    0xF5, 0x7C, 0x2C, 0x17, 0xBA, 0xD1, 0x0D, 0x6C, 0x14, 0xAB, 0x37, 0xCF, 0x39, 0xE7, 0x96, 0xC9,
    0x3A, 0x8F, 0xF4, 0x4E, 0xA5, 0x58, 0x23, 0x0A, 0xB5, 0x9F, 0x15, 0xB1, 0xDC, 0x48, 0xDD, 0xF5,
    0x74, 0x30, 0x6A, 0xF1, 0x1B, 0xD6, 0x37, 0x8E, 0x5A, 0xBA, 0x9A, 0xBE, 0xEC, 0x60, 0xBF, 0x23,
    0xC5, 0x48, 0xA6, 0x34, 0xA1, 0x3D, 0xC7, 0xF7, 0x48, 0x1B, 0x15, 0xC4, 0xDB, 0x8E, 0xC9, 0xD7,
    0x32, 0xE3, 0xFD, 0x10, 0x9B, 0x40, 0x41, 0x50, 0xCC, 0x09, 0x65, 0x46, 0xDB, 0xA1, 0xAB, 0xF8,
    0xFA, 0xE5, 0x61, 0x12, 0xC0, 0xE4, 0x6E, 0xC0, 0x4D, 0x7A, 0x5F, 0x69, 0x24, 0x43, 0xEA, 0x7D,
    0x75, 0xE7, 0x5C, 0xBB, 0x0B, 0xAE, 0x88, 0x5A, 0xE3, 0x60, 0x13, 0xBA, 0xE0, 0x0F, 0x97, 0x62,
    0xE2, 0x1E, 0x79, 0x10, 0x3E, 0xF8, 0xB9, 0x0D, 0xF4, 0xEF, 0x9F, 0xF9, 0xC2, 0xEF, 0xDA, 0x93,
    0xA0, 0x3A, 0x40, 0x5E, 0xFE, 0x92, 0x02, 0x59, 0x46, 0x7B, 0x57, 0xB3, 0x1B, 0x52, 0x37, 0xE5,
    0x00, 0xA8, 0x51, 0xFB, 0x9D, 0x9D, 0x91, 0x34, 0x4A, 0x37, 0x88, 0xD7, 0x86, 0xF5, 0x23, 0x86,
    0x95, 0x2E, 0x0B, 0x3E, 0x1F, 0xD0, 0x05, 0xC1, 0x24, 0x4C, 0xE6, 0x2B, 0x8C, 0x30, 0x24, 0x80,
    0x01, 0x94, 0x93, 0xA9, 0x8E, 0x3B, 0xC3, 0x9E, 0x1D, 0x94, 0xB2, 0xB6, 0xCD, 0xB0, 0xAB, 0x50,
    0x83, 0xEE, 0x04, 0xCF, 0xB6, 0x77, 0x40, 0xD7, 0xF1, 0xB6, 0xE9, 0xFE, 0x61, 0x18, 0xF5, 0x0D,
    0xF3, 0xC8, 0x35, 0xE7, 0xE8, 0x87, 0x59, 0x27, 0x8E, 0x74, 0x64, 0x4F, 0x74, 0x7F, 0xB5, 0x35,
    0x9B, 0x3B, 0x16, 0x1C, 0x8B, 0x5B, 0xD1, 0xC3, 0x60, 0x22, 0xD9, 0x79, 0x11, 0xAE, 0x4B, 0x77,
    0x95, 0x4A, 0x3B, 0x14, 0x2C, 0xAE, 0x6F, 0xF8, 0xB5, 0xC1, 0xEC, 0xE9, 0x88, 0x9D, 0x52, 0x44,
    0x37, 0xDF, 0x59, 0x2B, 0x8E, 0x7B, 0x74, 0x73, 0x7A, 0xAB, 0xA2, 0x6C, 0x55, 0xA5, 0xA2, 0x49,
    0x29, 0xF4, 0x24, 0xC6, 0x57, 0x7C, 0x4D, 0x7A, 0x2B, 0x47, 0x2F, 0x75, 0xB9, 0x2D, 0x07, 0xAF,
    0x73, 0x9F, 0x86, 0x64, 0xCE, 0xA0, 0xDA, 0x76, 0x8D, 0x73, 0x88, 0xCB, 0xCC, 0x3C, 0x0B, 0xFE,
    0xF7, 0x93, 0x41, 0xE3, 0x99, 0xC0, 0x83, 0x0C, 0x84, 0x64, 0xB0, 0xD3, 0xF0, 0x61, 0x9B, 0x1D,
    0x02, 0x7F, 0xAC, 0xAB, 0xC0, 0x5F, 0x7D, 0x17, 0xE3, 0xC6, 0x98, 0x8E, 0xD5, 0xA1, 0xA4, 0xEA,
    0x7B, 0x07, 0x24, 0x7F, 0xBF, 0x79, 0x2D, 0x2B, 0xCA, 0x16, 0xDF, 0xAB, 0xA9, 0x71, 0xF7, 0xB3,
    0x07, 0x6D, 0x16, 0xDA, 0x37, 0x25, 0xEC, 0x3E, 0x0D, 0x10, 0xC6, 0x34, 0x4E, 0x6D, 0x53, 0x0C,
    0x11, 0xF7, 0xC2, 0x6B, 0x97, 0x41, 0x52, 0x6B, 0xE3, 0x0F, 0xAD, 0xB6, 0xA5, 0x2E, 0x8F, 0x87,
    0xFF, 0x10, 0xBD, 0xB9, 0x49, 0x39, 0xAF, 0x23, 0x79, 0x06, 0x11, 0x1D, 0x25, 0x29, 0xF0, 0xBC,
    0x3C, 0xAF, 0x51, 0x31, 0xAF, 0x47, 0x04, 0x95, 0x09, 0x65, 0xF9, 0xC3, 0x96, 0x4D, 0x2B, 0x56,
    0xF2, 0x11, 0xDF, 0x56, 0xA7, 0x6C, 0xAF, 0xD5, 0xF1, 0x0B, 0xC8, 0x37, 0x93, 0x03, 0xA8, 0x3B,
    0x79, 0xCB, 0xE9, 0x01, 0x36, 0x2F, 0xE5, 0xBD, 0x55, 0x3D, 0xAA, 0x9B, 0x89, 0x8D, 0x0A, 0xDF,
    0x62, 0x5F, 0xAE, 0x7E, 0x5B, 0xD8, 0xFC, 0x15, 0xD1, 0x9D, 0x13, 0x9C, 0x3D, 0xF4, 0xB7, 0xDD,
    0xEE, 0x17, 0x57, 0x95, 0x0C, 0x84, 0xA8, 0xE1, 0xF5, 0xF9, 0xDA, 0xA7, 0xB4, 0x24, 0x34, 0x8A,
    0xEF, 0x25, 0x79, 0xFF, 0xB6, 0x46, 0x39, 0x36, 0x37, 0x6F, 0xF6, 0x55, 0x89, 0x22, 0x4A, 0x17,
    0x3B, 0x3B, 0xDB, 0xBA, 0xA0, 0xE3, 0x69, 0x83, 0x08, 0x1A, 0x75, 0xB1, 0x4D, 0x6A, 0x86, 0xB1,
    0x16, 0x58, 0x29, 0x3D, 0x51, 0x4D, 0x26, 0x05, 0x7D, 0x7F, 0x44, 0x71, 0x08, 0x11, 0x76, 0x17,
    0x17, 0xB2, 0x54, 0x94, 0x23, 0xC6, 0xDD, 0x42, 0xD4, 0x74, 0x91, 0x43, 0xF0, 0xF1, 0xCB, 0x20,
    0xB7, 0x1E, 0x3F, 0x7F, 0xBE, 0x79, 0xED, 0xB3, 0xBE, 0x52, 0xBA, 0x95, 0x5F, 0xC7, 0xCC, 0x48,
    0xD2, 0x6C, 0x95, 0x28, 0x15, 0xB8, 0x97, 0xCC, 0x6F, 0xEA, 0xAC, 0xAB, 0xCD, 0x12, 0xC9, 0xE2,
    0x4B, 0x46, 0x15, 0xE1, 0xEE, 0x22, 0x1B, 0x05, 0x11, 0x2D, 0x26, 0x15, 0xA7, 0x99, 0x64, 0xD9,
    0x4F, 0xE9, 0x5A, 0x04, 0x75, 0x0F, 0xF1, 0xE6, 0xD8, 0xA9, 0x09, 0x0D, 0x19, 0xEE, 0x06, 0xEC,
    0xB4, 0xF4, 0xA6, 0x6F, 0xD0, 0x60, 0x22, 0x9B, 0x11, 0xE6, 0x76, 0x28, 0xD7, 0xC5, 0x1B, 0xC2,
    0x29, 0x40, 0xA5, 0x59, 0x86, 0x63, 0x0E, 0x9E, 0x59, 0x80, 0x78, 0xD1, 0x48, 0x9F, 0x88, 0xF4,
    0x1D, 0x16, 0x1A, 0x15, 0x24, 0xF8, 0x54, 0x13, 0x12, 0x1D, 0x8C, 0xAA, 0xC9, 0x91, 0xEA, 0x4B,
    0xEA, 0x69, 0x42, 0xC4, 0x00, 0x0B, 0x39, 0x11, 0x53, 0x4B, 0xE2, 0x1D, 0x28, 0x8A, 0x95, 0x9A,
    0xFC, 0x66, 0x1F, 0x62, 0xBB, 0x41, 0xA7, 0xD6, 0x0E, 0x69, 0x48, 0xEE, 0x5E, 0xA5, 0xAB, 0x20,
    0x0D, 0x86, 0x01, 0xEE, 0xAC, 0xBD, 0xA9, 0xC7, 0x84, 0xA7, 0xD5, 0x29, 0x68, 0x03, 0x54, 0xFF,
    0x09, 0xE8, 0xCC, 0x28, 0x09, 0x16, 0x19, 0x5D, 0xBF, 0x05, 0xB2, 0x4B, 0x97, 0xBB, 0x65, 0xF3,
    0xF0, 0xE4, 0xFF, 0x02, 0x9A, 0x39, 0x01, 0x69, 0x1D, 0xCF, 0x00, 0x00,
};

static const size_t kPortalPageRawLen = 5638;
static const size_t kPortalPageGzLen = 2445;
static const uint8_t kPortalPageGz[2445] = {
    0x1F, 0x8B, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0xFF, 0xAD, 0x58, 0x69, 0x6F, 0xDB, 0x48,
    0x12, 0xFD, 0xAE, 0x5F, 0xD1, 0xC3, 0x64, 0x4D, 0x69, 0x23, 0x52, 0xA7, 0x65, 0x9B, 0x3A, 0x82,
    0x49, 0x26, 0xBB, 0x09, 0x30, 0x93, 0x09, 0x62, 0xCF, 0xCE, 0x2E, 0x82, 0x7C, 0x68, 0x92, 0x4D,
    0xB1, 0x63, 0xB2, 0x9B, 0xD3, 0x6C, 0x49, 0x76, 0x18, 0xFD, 0xF7, 0xAD, 0x6A, 0x1E, 0x12, 0x65,
    0xE7, 0x00, 0x76, 0x81, 0x20, 0x26, 0xFB, 0xA8, 0xE3, 0x55, 0xBD, 0xAA, 0xA2, 0x16, 0x3F, 0xFD,
    0xF2, 0xFB, 0xCB, 0x9B, 0xFF, 0xBC, 0x7B, 0x45, 0x62, 0x9D, 0x26, 0xAB, 0xCE, 0x02, 0xFF, 0x90,
    0x84, 0x8A, 0xF5, 0xD2, 0x62, 0xC2, 0x5A, 0x2D, 0x62, 0x46, 0xC3, 0xD5, 0x22, 0x65, 0x9A, 0x92,
    0x20, 0xA6, 0x2A, 0x67, 0x7A, 0x69, 0x6D, 0x74, 0xE4, 0x5C, 0x5A, 0xD5, 0xAA, 0xA0, 0x29, 0x5B,
    0x5A, 0x5B, 0xCE, 0x76, 0x99, 0x54, 0xDA, 0x22, 0x81, 0x14, 0x9A, 0x09, 0x38, 0xB5, 0xE3, 0xA1,
    0x8E, 0x97, 0x21, 0xDB, 0xF2, 0x80, 0x39, 0xE6, 0xA5, 0xCF, 0x05, 0xD7, 0x9C, 0x26, 0x4E, 0x1E,
    0xD0, 0x84, 0x2D, 0x47, 0x16, 0xE8, 0x3B, 0x92, 0x11, 0xC8, 0x44, 0x2A, 0xD8, 0x8B, 0x59, 0xCA,
    0x8E, 0xE4, 0x24, 0x7C, 0x1D, 0x6B, 0xD0, 0x96, 0x70, 0x71, 0x4B, 0x14, 0x4B, 0x96, 0x16, 0x87,
    0x3D, 0x8B, 0xC4, 0x8A, 0x45, 0x4B, 0x2B, 0xA4, 0x9A, 0x7A, 0x7D, 0xD8, 0xD6, 0x5C, 0x27, 0x6C,
    0xF5, 0x4F, 0xAA, 0xE8, 0x9A, 0x91, 0x5F, 0xA4, 0x54, 0xE4, 0x25, 0x48, 0x50, 0x32, 0x49, 0x98,
    0x22, 0x0E, 0xF9, 0x93, 0x3B, 0xFF, 0xE0, 0x04, 0xCC, 0xDF, 0x64, 0x8B, 0x41, 0x79, 0xB6, 0xB3,
    0xC8, 0xF5, 0x3D, 0xFE, 0xFD, 0x7B, 0xE1, 0xCB, 0x3B, 0x27, 0xE7, 0x9F, 0xB9, 0x58, 0x7B, 0xBE,
    0x54, 0x21, 0x53, 0x0E, 0xAC, 0xEC, 0x11, 0x8B, 0xE2, 0xD8, 0x2A, 0xCF, 0xD8, 0xB2, 0xEF, 0xF8,
    0x32, 0xBC, 0x2F, 0x52, 0xAA, 0xD6, 0x5C, 0x78, 0xC3, 0xB9, 0x4F, 0x83, 0xDB, 0xB5, 0x92, 0x1B,
    0x11, 0x7A, 0x4F, 0x18, 0x8B, 0x46, 0xD1, 0xF9, 0xDC, 0x5C, 0xF2, 0x9E, 0x8C, 0x82, 0xF1, 0x74,
    0x32, 0x9E, 0x47, 0x60, 0x88, 0x37, 0x9A, 0x66, 0x77, 0x83, 0x91, 0x7B, 0x4E, 0x1C, 0x9A, 0x65,
    0x09, 0x73, 0xF2, 0xFB, 0x5C, 0xB3, 0xB4, 0x6F, 0x5D, 0xB3, 0xB5, 0x64, 0xE4, 0x8F, 0x37, 0x56,
    0xFF, 0xBD, 0xF4, 0xA5, 0x96, 0x7D, 0xEB, 0x35, 0x4B, 0xB6, 0x4C, 0xF3, 0x80, 0x92, 0xB7, 0x6C,
    0xC3, 0xAC, 0xFE, 0xCF, 0x0A, 0x30, 0xEB, 0xE7, 0x54, 0xE4, 0x4E, 0xCE, 0x14, 0x8F, 0xF6, 0x1D,
    0x57, 0xCB, 0xAC, 0x38, 0x56, 0x3B, 0xF2, 0x41, 0xD1, 0xA4, 0x56, 0x1B, 0x45, 0xD1, 0x3C, 0x66,
    0x68, 0xAA, 0x77, 0x3E, 0xCE, 0xEE, 0xE6, 0x21, 0xCF, 0xB3, 0x84, 0xDE, 0x7B, 0x51, 0xC2, 0xEE,
    0xE6, 0x14, 0x7C, 0x10, 0x0E, 0x07, 0xDD, 0xB9, 0x17, 0x00, 0xC0, 0x4C, 0xCD, 0xD7, 0x34, 0xF3,
    0x46, 0x43, 0x38, 0x98, 0xD1, 0x30, 0x44, 0x0C, 0x86, 0x64, 0x74, 0x99, 0xDD, 0x81, 0x9E, 0x64,
    0x5D, 0x98, 0xC8, 0x79, 0x63, 0x78, 0xAF, 0x65, 0x9A, 0xE7, 0x0A, 0x26, 0x45, 0x43, 0xBE, 0xC9,
    0xBD, 0x29, 0xAE, 0x1C, 0xD9, 0x33, 0x0E, 0x67, 0x3E, 0x1B, 0x7E, 0x57, 0xF1, 0xA7, 0x4D, 0xAE,
    0x79, 0x74, 0xEF, 0x54, 0xB1, 0xAE, 0x96, 0x4B, 0xFF, 0x88, 0x5F, 0x20, 0x6E, 0x18, 0x16, 0xE6,
    0x8D, 0x26, 0xA0, 0xC0, 0xBC, 0xEE, 0x4A, 0x1B, 0x66, 0xC3, 0x83, 0x74, 0x3F, 0x91, 0xC1, 0xED,
    0xDE, 0xDC, 0xC9, 0x33, 0x2A, 0x8E, 0xAF, 0x8D, 0xE0, 0x5A, 0x05, 0x0A, 0xA5, 0xFE, 0x34, 0x98,
    0xEC, 0x3B, 0x29, 0xE5, 0x02, 0x62, 0x77, 0x57, 0xA6, 0x24, 0x00, 0x84, 0x8E, 0xD7, 0xB1, 0x24,
    0x74, 0xA3, 0x65, 0x03, 0x03, 0x6E, 0x81, 0x31, 0x99, 0x68, 0x61, 0x8D, 0xE8, 0x96, 0xDE, 0x7B,
    0x20, 0x9E, 0xE4, 0x32, 0xE1, 0x21, 0x79, 0x12, 0x5E, 0x86, 0x8C, 0x5D, 0x9C, 0xC0, 0x32, 0x29,
    0xEF, 0xC7, 0x45, 0xCA, 0x85, 0x53, 0xA1, 0x37, 0x1D, 0xFE, 0x40, 0x44, 0x8E, 0x02, 0x31, 0x3D,
    0x80, 0x0D, 0xE9, 0xA1, 0x65, 0xFA, 0x98, 0xD6, 0x63, 0xF3, 0x66, 0xD1, 0x45, 0x74, 0x65, 0xD4,
    0x92, 0x78, 0x7C, 0xC8, 0xD2, 0x13, 0x54, 0x8E, 0xC1, 0xBC, 0x00, 0x30, 0x13, 0xA6, 0x41, 0xB1,
    0x03, 0x00, 0x06, 0xA8, 0xD8, 0x1D, 0x5E, 0xB0, 0x74, 0xAE, 0xD9, 0x9D, 0x76, 0xB4, 0x82, 0xCC,
    0x8B, 0xA4, 0x4A, 0xBD, 0x4D, 0x96, 0x31, 0x15, 0xD0, 0x9C, 0xD5, 0x98, 0x4E, 0xE9, 0xF9, 0x74,
    0x76, 0x8E, 0xBA, 0xFC, 0xA2, 0x36, 0x79, 0x34, 0x03, 0xF3, 0xD0, 0xEA, 0x3D, 0xAC, 0x92, 0xAC,
    0x31, 0x80, 0x0C, 0xC9, 0xEC, 0x10, 0x8D, 0x19, 0xBD, 0x38, 0xBF, 0x9C, 0xCD, 0xDB, 0x11, 0xDE,
    0x77, 0x12, 0xEA, 0xB3, 0xA4, 0x68, 0x05, 0xF6, 0xF8, 0xCC, 0xF8, 0x91, 0x2C, 0xA8, 0xE4, 0xA3,
    0x46, 0x50, 0x71, 0x7E, 0x50, 0x31, 0x09, 0xA7, 0x17, 0xE7, 0x17, 0xFB, 0x0E, 0x17, 0xD9, 0x46,
    0xF7, 0x73, 0x96, 0xB0, 0x40, 0x57, 0xD9, 0x3C, 0x1A, 0x0E, 0xFF, 0x56, 0x67, 0xF3, 0x64, 0xD6,
    0x4E, 0xFC, 0x61, 0x83, 0xF7, 0x31, 0xD0, 0xC1, 0x2C, 0x60, 0xE1, 0xD5, 0xC3, 0xF0, 0xCE, 0x4F,
    0x33, 0xE3, 0x21, 0xF3, 0x9D, 0x88, 0xA6, 0x3C, 0xB9, 0xF7, 0xB8, 0x88, 0x81, 0xBD, 0xFA, 0xD8,
    0x1F, 0x44, 0xA9, 0xB4, 0xCF, 0x8B, 0x64, 0xB0, 0xC9, 0x2B, 0x2B, 0xCB, 0x97, 0x42, 0x6E, 0x34,
    0xD4, 0x3C, 0x86, 0x15, 0xA6, 0x54, 0x5B, 0xC9, 0xAE, 0xC8, 0x65, 0x6A, 0x56, 0x4C, 0x43, 0xB9,
    0x33, 0xE0, 0x0E, 0x09, 0xA0, 0x03, 0x19, 0xE1, 0xB3, 0x8B, 0xC8, 0x87, 0x90, 0x28, 0xB9, 0x2B,
    0x5A, 0x69, 0x86, 0x2C, 0x9F, 0x61, 0x58, 0x60, 0x87, 0x54, 0x70, 0xE0, 0x86, 0x37, 0x82, 0xD3,
    0xBE, 0x16, 0xC5, 0x57, 0x00, 0x99, 0x3E, 0x60, 0xFB, 0xE4, 0x9B, 0x10, 0xFD, 0x8F, 0x80, 0xB4,
    0x02, 0x7C, 0x0E, 0x01, 0x0E, 0x36, 0x2A, 0x07, 0x09, 0x99, 0xE4, 0x86, 0x1A, 0xBB, 0x18, 0x98,
    0x62, 0xF2, 0x94, 0x79, 0x42, 0xEE, 0x14, 0xCD, 0x4A, 0xF3, 0xDD, 0x76, 0x45, 0x6C, 0x40, 0x7A,
    0x04, 0xB9, 0x43, 0x99, 0xDC, 0xE3, 0x4D, 0x0F, 0x60, 0xA2, 0x7E, 0xC2, 0xC2, 0x42, 0x62, 0xF6,
    0xEB, 0x7B, 0xCF, 0xC5, 0x9C, 0x0E, 0xE2, 0xDB, 0xE2, 0x47, 0x2A, 0xE7, 0xAC, 0xA9, 0x1F, 0x0E,
    0x94, 0x20, 0xEF, 0xB2, 0x76, 0xE1, 0x90, 0xB2, 0xAD, 0x9C, 0xDF, 0xA3, 0x60, 0x62, 0x82, 0x5E,
    0x65, 0xA3, 0xA9, 0x39, 0x15, 0xF8, 0xF8, 0x8C, 0x7C, 0x8A, 0xDA, 0xAA, 0x4F, 0x0B, 0x25, 0x2E,
    0x3A, 0x4C, 0x84, 0x4D, 0x9C, 0x30, 0x6D, 0x5B, 0xA1, 0x42, 0x53, 0x7E, 0xB0, 0x50, 0xA4, 0xF9,
    0xBA, 0x38, 0x72, 0xE0, 0x10, 0x84, 0x43, 0xE9, 0xAD, 0xD5, 0x5C, 0xA1, 0x96, 0xF1, 0x23, 0xE1,
    0xAF, 0xD5, 0x26, 0x2C, 0xD2, 0x55, 0x65, 0x9D, 0x3C, 0x9A, 0x37, 0xB5, 0x5B, 0x42, 0x0A, 0x56,
    0xEA, 0x76, 0xE5, 0xED, 0x09, 0xE3, 0x5B, 0x56, 0x8E, 0x22, 0x1A, 0x4D, 0x4F, 0xE2, 0xE8, 0x5F,
    0xB1, 0x61, 0x70, 0xD9, 0xD2, 0x59, 0xA7, 0xD9, 0xE4, 0x72, 0x38, 0xA5, 0x35, 0xE2, 0xC3, 0x70,
    0x4A, 0xC7, 0xFE, 0xDE, 0x68, 0xF1, 0x69, 0xF8, 0x2D, 0x35, 0x21, 0x28, 0x3A, 0x4D, 0x17, 0x16,
    0x05, 0x43, 0xDF, 0x7F, 0x4C, 0x8D, 0x1F, 0x8D, 0x83, 0xF1, 0xB8, 0x09, 0x2C, 0x1B, 0xD1, 0x11,
    0xB4, 0x16, 0x57, 0x48, 0xCD, 0xBE, 0x05, 0xE5, 0xC3, 0x64, 0xE8, 0x2C, 0x06, 0xE5, 0x10, 0xB2,
    0x18, 0x94, 0x93, 0x16, 0x8E, 0x16, 0x30, 0x99, 0x84, 0x7C, 0x4B, 0x82, 0x84, 0xE6, 0xF9, 0xD2,
    0x02, 0x41, 0x30, 0xDE, 0x1C, 0x2D, 0x24, 0x6B, 0x78, 0xCF, 0xB7, 0x6B, 0x52, 0x4E, 0x58, 0xD6,
    0xE8, 0x12, 0x86, 0x21, 0x93, 0x3E, 0xE5, 0x33, 0xCE, 0x62, 0x2F, 0xE4, 0xDD, 0xD2, 0x32, 0x45,
    0x61, 0x0A, 0xFF, 0x2C, 0x12, 0xF1, 0x04, 0x06, 0x27, 0x04, 0xDD, 0x22, 0x39, 0x4C, 0x45, 0xB7,
    0x30, 0x6F, 0x21, 0x01, 0xEA, 0x37, 0xA7, 0x92, 0x35, 0x6E, 0x16, 0xB0, 0xF4, 0x7C, 0x02, 0xCE,
    0x2D, 0x2D, 0x03, 0x11, 0xA8, 0xCC, 0xA8, 0x8E, 0x49, 0xB8, 0xB4, 0x7E, 0x9B, 0x40, 0x95, 0x84,
    0x41, 0x66, 0x34, 0x26, 0xD3, 0xE4, 0x8A, 0xCC, 0xDC, 0xF3, 0x7F, 0x8D, 0x87, 0xAF, 0x27, 0x9F,
    0xAD, 0xC1, 0xD1, 0x99, 0x0B, 0x32, 0x1E, 0x6E, 0x9D, 0x8B, 0x78, 0x34, 0xDC, 0x5E, 0xC0, 0xCB,
    0x68, 0x06, 0x4F, 0x78, 0x60, 0x00, 0x86, 0xC3, 0xFF, 0xE0, 0x4E, 0xE9, 0x25, 0x78, 0xFC, 0x95,
    0xA1, 0x6D, 0x31, 0xF0, 0xC1, 0x4D, 0x68, 0xE8, 0xAB, 0xD6, 0xEC, 0x66, 0x56, 0x4A, 0x01, 0xB5,
    0x18, 0x6C, 0xE9, 0x2D, 0x84, 0x32, 0xD1, 0x46, 0x2C, 0x8B, 0x71, 0x92, 0x1D, 0xAF, 0x40, 0xB8,
    0x80, 0xB2, 0x47, 0xB4, 0x24, 0xF7, 0x72, 0xA3, 0xAA, 0xA1, 0x50, 0x30, 0xBD, 0x93, 0xEA, 0x16,
    0x22, 0x30, 0xAE, 0x05, 0x1F, 0xDF, 0xF5, 0xD1, 0xF5, 0xD5, 0xCB, 0x58, 0xCA, 0x9C, 0x95, 0xD7,
    0xAA, 0x0B, 0x84, 0x8A, 0x90, 0x98, 0x3A, 0x40, 0xB8, 0xCE, 0x49, 0x06, 0xC7, 0x61, 0x39, 0x74,
    0xC9, 0x4D, 0xCC, 0xCC, 0xF8, 0x5A, 0x0D, 0x9F, 0x8A, 0xE5, 0x9A, 0x2A, 0x38, 0x81, 0xE7, 0x11,
    0xD2, 0x1C, 0xCE, 0xBB, 0x8B, 0x41, 0x06, 0xA6, 0x9B, 0x86, 0x47, 0xA0, 0xBB, 0x42, 0x70, 0x18,
    0x4C, 0xB9, 0x6F, 0x6B, 0x5B, 0xCC, 0x46, 0xCB, 0x10, 0x28, 0xDB, 0x18, 0x77, 0x53, 0xB8, 0x09,
    0x0F, 0xAB, 0x0B, 0x0B, 0x99, 0x69, 0x2E, 0x05, 0xD9, 0xD2, 0x64, 0x03, 0x31, 0xB5, 0x56, 0xD7,
    0x01, 0x15, 0x02, 0xB8, 0xEA, 0xBA, 0xA0, 0xA2, 0xDC, 0x44, 0xD4, 0xCD, 0x35, 0x00, 0x7B, 0x03,
    0x23, 0x84, 0x20, 0xFA, 0x3E, 0x83, 0xC3, 0xE5, 0x8B, 0x55, 0x2B, 0x80, 0x52, 0x68, 0x19, 0xC1,
    0x2A, 0xB7, 0x88, 0x14, 0x41, 0xC2, 0x83, 0xDB, 0xA5, 0x05, 0xB3, 0xBA, 0xE8, 0xF6, 0xAC, 0xD5,
    0x7B, 0x86, 0x4F, 0x10, 0x14, 0x73, 0xA9, 0xC1, 0xFE, 0xC8, 0x81, 0x3C, 0xE7, 0x61, 0xE3, 0x81,
    0x99, 0xE9, 0x1B, 0x37, 0x4C, 0xB9, 0x33, 0xB2, 0xCD, 0x21, 0x33, 0x66, 0x05, 0x32, 0x85, 0x39,
    0x58, 0x83, 0x1D, 0x12, 0xF3, 0xD0, 0x2C, 0xD1, 0x8C, 0x6B, 0x28, 0xB3, 0x9F, 0x59, 0x93, 0xAB,
    0x19, 0x4B, 0x12, 0x98, 0xBD, 0xD1, 0x92, 0x88, 0x26, 0x39, 0xB3, 0xDA, 0x3A, 0x11, 0x74, 0x6B,
    0xF5, 0xAE, 0x82, 0xFE, 0x11, 0x7D, 0xE6, 0x40, 0xE5, 0x6F, 0x1D, 0xA1, 0x53, 0xFD, 0x82, 0xED,
    0x9C, 0x66, 0xAF, 0x4D, 0x3E, 0xA8, 0xD5, 0x56, 0x2D, 0xAE, 0x14, 0x62, 0x8C, 0x81, 0xDE, 0x5B,
    0x42, 0x95, 0x67, 0x06, 0xAA, 0x18, 0x3E, 0x98, 0x60, 0x2F, 0x84, 0xBE, 0x9D, 0x42, 0x46, 0xB8,
    0x6B, 0xA6, 0x5F, 0x25, 0x0C, 0x1F, 0x5F, 0xDC, 0xBF, 0x09, 0xBB, 0x36, 0x4A, 0xB7, 0x7B, 0xAE,
    0x91, 0xA0, 0x63, 0x9E, 0xBB, 0x46, 0x0A, 0x0B, 0x9F, 0xDB, 0x38, 0x62, 0xD9, 0x9E, 0x5D, 0xAB,
    0xB7, 0xAD, 0x2A, 0xE7, 0xAF, 0x63, 0xE8, 0xD2, 0x59, 0xE3, 0xD7, 0x51, 0xD6, 0xB7, 0xEC, 0x83,
    0xCA, 0x56, 0x1A, 0x92, 0x5A, 0x2D, 0x52, 0xB4, 0x32, 0x38, 0xB2, 0xBE, 0x1B, 0x78, 0x92, 0x55,
    0xFE, 0x6C, 0x8F, 0x43, 0x4F, 0xB7, 0x0C, 0x43, 0x7F, 0x0D, 0x7F, 0x4D, 0xF2, 0x06, 0x25, 0x7F,
    0x4E, 0x92, 0xE0, 0x11, 0xB3, 0xB0, 0x10, 0x5A, 0x2B, 0x43, 0xE8, 0x8A, 0x08, 0x90, 0xFD, 0x8A,
    0x11, 0x58, 0x27, 0x74, 0x4B, 0x79, 0x82, 0xFD, 0x96, 0xA0, 0x3D, 0x40, 0x15, 0x43, 0xEC, 0x9A,
    0x54, 0x2E, 0xF9, 0x39, 0x42, 0x46, 0xE9, 0x36, 0x87, 0x4A, 0xDA, 0x1C, 0x48, 0xDB, 0x27, 0x32,
    0x63, 0x02, 0x3E, 0x5A, 0x75, 0xE6, 0x0D, 0x06, 0x06, 0x32, 0x63, 0x7F, 0x0C, 0xCC, 0x07, 0x32,
    0x3A, 0xB1, 0xCC, 0x75, 0x99, 0x81, 0x06, 0x39, 0x17, 0x0A, 0x3E, 0x4D, 0x88, 0x2C, 0x99, 0xFA,
    0xE6, 0x1D, 0x81, 0x7E, 0x06, 0xB4, 0xCC, 0x49, 0xA4, 0x64, 0x4A, 0x28, 0x29, 0xBF, 0x52, 0x4B,
    0x83, 0xA8, 0x6E, 0x6C, 0xA9, 0xFD, 0x33, 0x05, 0x06, 0x3E, 0x17, 0x03, 0xC5, 0x33, 0xBD, 0xEA,
    0x44, 0x1B, 0x11, 0x18, 0xD2, 0x3D, 0xED, 0xF2, 0x5E, 0xA1, 0xC0, 0x7C, 0x25, 0xC8, 0xD7, 0x62,
    0xCF, 0x7B, 0xFB, 0xC3, 0x05, 0xE0, 0x50, 0x37, 0x6F, 0xAE, 0x5C, 0x6B, 0x05, 0x44, 0x85, 0x05,
    0x57, 0x31, 0xE8, 0x4B, 0x01, 0xEB, 0x0E, 0x3E, 0x9C, 0x2D, 0x56, 0x96, 0xFD, 0x71, 0xB0, 0xEE,
    0xD7, 0x77, 0xBA, 0x41, 0x7D, 0xBE, 0xB0, 0xCF, 0x20, 0x53, 0xCE, 0x68, 0x9A, 0xCD, 0xED, 0xBE,
    0xBD, 0xC0, 0xE7, 0x44, 0xE3, 0xE3, 0x0A, 0x1F, 0xD7, 0xE6, 0xD1, 0xC2, 0xC7, 0xBF, 0x36, 0x12,
    0x5F, 0x2C, 0xDB, 0x82, 0x97, 0x27, 0x93, 0xAB, 0xB9, 0xBD, 0xFF, 0x10, 0x7C, 0xDC, 0x1F, 0x1B,
    0x02, 0x79, 0xD3, 0xD5, 0x7D, 0x79, 0xDB, 0x2B, 0xB6, 0x54, 0x91, 0x74, 0xF9, 0xB4, 0x6B, 0xA7,
    0x76, 0x6F, 0x9E, 0xBA, 0x98, 0x8F, 0x2F, 0xAB, 0x4F, 0x6F, 0x0D, 0xEF, 0x26, 0xA0, 0x6F, 0xF1,
    0xFB, 0xDC, 0x86, 0x3B, 0xC4, 0x7E, 0xD6, 0x95, 0xB7, 0xCF, 0x6D, 0x79, 0x0B, 0x7A, 0xA0, 0xA3,
    0xDA, 0x28, 0x93, 0xE9, 0x20, 0xEE, 0xDA, 0x03, 0xE0, 0x2E, 0xF4, 0x32, 0xAA, 0x37, 0xB9, 0xDD,
    0x2F, 0x02, 0x0A, 0x19, 0xEE, 0xD9, 0x42, 0x3A, 0xB9, 0x96, 0x8A, 0xD9, 0x7B, 0x48, 0xFE, 0x98,
    0x89, 0x6E, 0xE3, 0x95, 0x6A, 0x50, 0x50, 0xEE, 0xA7, 0x1C, 0x16, 0x7A, 0x0F, 0x8E, 0x7C, 0xEA,
    0x15, 0x3C, 0xEA, 0x7E, 0x72, 0x77, 0x3C, 0xE2, 0x67, 0x67, 0xE5, 0x5F, 0xB7, 0x0E, 0x6C, 0x0F,
    0x2C, 0x8E, 0x05, 0x72, 0xEA, 0xC8, 0xE0, 0x93, 0x33, 0x20, 0x31, 0xA0, 0x68, 0x5C, 0x23, 0xB2,
    0x57, 0xEC, 0x7B, 0xF3, 0x03, 0x0A, 0x65, 0x6D, 0x2B, 0x40, 0x94, 0x42, 0x7A, 0xD6, 0x73, 0xE0,
    0x52, 0xAB, 0x0D, 0x9B, 0xB7, 0xFC, 0x82, 0x83, 0xE0, 0x15, 0xB6, 0x68, 0xA6, 0x72, 0xAF, 0xB0,
    0xFF, 0xED, 0xBC, 0x67, 0x7F, 0x6D, 0xA0, 0xB0, 0xB3, 0xD0, 0xF9, 0x93, 0xEB, 0x18, 0xE0, 0x58,
    0x87, 0xF6, 0xBE, 0xFF, 0xFF, 0xF4, 0x3B, 0xAF, 0x2A, 0x79, 0xAF, 0x00, 0x86, 0xDC, 0xF0, 0x94,
    0xC1, 0x07, 0x41, 0x17, 0x17, 0xFB, 0x23, 0x98, 0x8B, 0x7B, 0xF3, 0x52, 0xCE, 0xBE, 0xF3, 0xC0,
    0x7C, 0x53, 0x28, 0xE7, 0x18, 0xD8, 0x9C, 0x31, 0xB1, 0x2C, 0xF6, 0xE6, 0x19, 0x92, 0x3A, 0x07,
    0x84, 0xAA, 0xDC, 0xCE, 0x5D, 0x18, 0x09, 0x80, 0x68, 0x07, 0xB5, 0xC2, 0xA8, 0xFD, 0x49, 0xB8,
    0x58, 0xA2, 0xBF, 0x7C, 0xC1, 0xAB, 0x1F, 0xCA, 0x97, 0x8F, 0xBD, 0xCA, 0xE4, 0x52, 0xF0, 0xF1,
    0xCE, 0x72, 0x54, 0x99, 0x41, 0x10, 0x33, 0x04, 0x17, 0xAC, 0x01, 0x15, 0x60, 0x0E, 0x87, 0x5A,
    0xA1, 0x5E, 0xDF, 0xFC, 0xF6, 0xEB, 0xD2, 0x7E, 0xD0, 0xA4, 0xEC, 0x67, 0x68, 0x8D, 0x9B, 0x30,
    0xB1, 0xD6, 0xF1, 0x33, 0xBB, 0x26, 0x1C, 0xF0, 0x11, 0x67, 0x8D, 0xA6, 0x6F, 0x55, 0xC7, 0x52,
    0x9A, 0xB5, 0xCC, 0x2C, 0x35, 0x9E, 0x4A, 0xB5, 0x9F, 0x21, 0xBB, 0x4A, 0xBB, 0x7A, 0xCF, 0x6C,
    0x54, 0xD2, 0x5A, 0x20, 0x5D, 0x10, 0xE7, 0x2A, 0x78, 0x83, 0xE7, 0xF0, 0x45, 0x0A, 0xA9, 0x2C,
    0x5C, 0xAC, 0x22, 0xCF, 0xED, 0xB2, 0x9A, 0x40, 0x0C, 0x6D, 0x38, 0xD7, 0x3B, 0xA8, 0x87, 0xD0,
    0x60, 0xE1, 0xE9, 0xC2, 0xFA, 0xBE, 0xD7, 0x79, 0x98, 0x4C, 0x5F, 0x41, 0xFE, 0x34, 0x5C, 0x93,
    0x21, 0x84, 0xAB, 0x45, 0xBF, 0xB2, 0xB2, 0x1A, 0xEE, 0xE5, 0xC8, 0x3D, 0x34, 0x11, 0xE4, 0x18,
    0x4F, 0x5C, 0xA8, 0x0A, 0x69, 0xB7, 0x37, 0xC7, 0x60, 0x40, 0xAD, 0x40, 0xA6, 0xDA, 0xAF, 0xCC,
    0x94, 0x81, 0xD5, 0xB4, 0x1C, 0x43, 0x68, 0x33, 0x83, 0x60, 0x9E, 0xBB, 0x76, 0xDF, 0x28, 0x6E,
    0x52, 0x02, 0x25, 0x6E, 0x1F, 0x24, 0x74, 0x07, 0xD5, 0xF9, 0x4B, 0xA3, 0x6C, 0x09, 0xE0, 0x88,
    0x40, 0x86, 0xEC, 0x8F, 0xF7, 0x6F, 0x5E, 0x42, 0x23, 0x84, 0x66, 0x2B, 0xC0, 0x5A, 0x70, 0xFF,
    0x0C, 0x9B, 0xCE, 0xE3, 0xDB, 0x4F, 0x9B, 0x46, 0x66, 0x0C, 0x45, 0x26, 0x1D, 0x71, 0x04, 0xA9,
    0x07, 0x1C, 0x81, 0x1F, 0xF4, 0x62, 0x19, 0x7A, 0xF6, 0xBB, 0xDF, 0xAF, 0x6F, 0xEC, 0x3E, 0x8E,
    0xB3, 0x9E, 0xDF, 0xFF, 0x1E, 0x71, 0xFA, 0x76, 0x45, 0x61, 0xE7, 0x06, 0x1A, 0x14, 0xAC, 0xE1,
    0x6F, 0x64, 0xF0, 0x0B, 0x18, 0x82, 0x35, 0x80, 0x9F, 0x6A, 0x76, 0x3B, 0x07, 0x7F, 0x81, 0x70,
    0x36, 0x2A, 0x29, 0xED, 0x02, 0xAE, 0x7D, 0x93, 0x5A, 0x58, 0x15, 0xBA, 0xA7, 0x07, 0x74, 0x99,
    0xE1, 0x0A, 0xBE, 0x38, 0x7A, 0x3A, 0xC6, 0xCF, 0x60, 0xE8, 0xFC, 0xE4, 0x95, 0x52, 0x52, 0xC1,
    0x5E, 0x93, 0xC8, 0x7B, 0x13, 0xEC, 0x07, 0x57, 0xCB, 0x92, 0x89, 0x48, 0xF6, 0x1E, 0x16, 0x16,
    0x66, 0x92, 0xA1, 0x0D, 0x7A, 0x99, 0x0C, 0x78, 0x8D, 0xB9, 0x29, 0x34, 0x1B, 0x98, 0x71, 0xBF,
    0x7C, 0x01, 0x47, 0x37, 0x49, 0x68, 0x1A, 0x21, 0x26, 0x41, 0x13, 0x3A, 0x4C, 0x8F, 0x86, 0x3A,
    0xD0, 0x9D, 0x5E, 0x6D, 0x01, 0x8D, 0x5F, 0x39, 0xE0, 0x04, 0x2C, 0xEA, 0xDA, 0xE5, 0x84, 0x61,
    0xF7, 0x8F, 0x92, 0x0F, 0x5C, 0x31, 0xA3, 0x44, 0x19, 0x8B, 0x93, 0x24, 0x5A, 0x1E, 0xB6, 0x90,
    0x94, 0x65, 0xA1, 0x9B, 0xE3, 0xD7, 0x46, 0xD9, 0xC3, 0xA0, 0x85, 0xE3, 0x87, 0x06, 0xCC, 0xBC,
    0xF8, 0xB3, 0xEF, 0x7F, 0x01, 0xFD, 0x3C, 0x27, 0x8C, 0x06, 0x16, 0x00, 0x00,
};

/* ================================================================================================
 * web
 * ================================================================================================ */
/*
 * web - local web interface, JSON API, web console, OTA upload, setup portal,
 * and the web server's own watchdog.
 *
 * Connection handling: few sockets, short receive / send timeouts, least-recently-used purge
 * when full. Connections are kept alive between requests (HTTP/1.1 default): a page polling
 * every 2 s then reuses one connection instead of opening a new one each time. Closing after
 * every reply left a TIME_WAIT connection behind per request on the controller, and that
 * churn fragmented the scarce data RAM until the Wi-Fi driver could not receive.
 *
 * Watchdog: a separate task requests /api/ping over loopback. After repeated failures
 * the server is stopped and started again; if that does not recover it, the device
 * reboots. Probing pauses while an OTA upload is running.
 */

static const char *TAG_WEB = "web";

static httpd_handle_t s_server;
static SemaphoreHandle_t s_serverMutex;
static volatile bool s_otaBusy;
static std::atomic<uint32_t> s_probeOk{0};
static std::atomic<uint32_t> s_probeFail{0};
static std::atomic<uint32_t> s_restarts{0};
static std::atomic<TaskHandle_t> s_httpdTask{nullptr}; /* web server task, recorded by every handler */
static SemaphoreHandle_t s_stopDone;

/* Every handler starts with this: remembers the server task and writes a progress marker. */
static void webEnter(const char *marker) {
    s_httpdTask.store(xTaskGetCurrentTaskHandle());
    diagMark(marker);
}

/* ---------------------------------------------------------------- helpers */

static void finish(httpd_req_t *req) {
    /* Close the session once the response is out so sockets are freed immediately. */
    httpd_sess_trigger_close(req->handle, httpd_req_to_sockfd(req));
}

static esp_err_t sendText(httpd_req_t *req, const char *status, const char *type, const char *body, size_t len) {
    httpd_resp_set_status(req, status);
    httpd_resp_set_type(req, type);
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "X-Content-Type-Options", "nosniff");
    diagMark("web: sending response");
    esp_err_t err = httpd_resp_send(req, body, (ssize_t)len);
    diagMark("web: response done");
    return err;
}

/* Streams a response in chunks (HTTP/1.1 chunked encoding) so large bodies never need one
 * big allocation: data RAM is scarce next to Matter. */
class ChunkPrint : public Print {
public:
    explicit ChunkPrint(httpd_req_t *req) : m_req(req) {}
    size_t write(uint8_t c) override { return write(&c, 1); }
    size_t write(const uint8_t *data, size_t n) override {
        size_t done = 0;
        while (done < n && !m_failed) {
            size_t k = n - done < sizeof(m_buf) - m_len ? n - done : sizeof(m_buf) - m_len;
            memcpy(m_buf + m_len, data + done, k);
            m_len += k;
            done += k;
            if (m_len == sizeof(m_buf)) {
                sendBuffered();
            }
        }
        return m_failed ? 0 : n;
    }
    esp_err_t finish() {
        sendBuffered();
        if (!m_failed && httpd_resp_send_chunk(m_req, nullptr, 0) != ESP_OK) {
            m_failed = true;
        }
        return m_failed ? ESP_FAIL : ESP_OK;
    }

private:
    void sendBuffered() {
        if (m_len && !m_failed && httpd_resp_send_chunk(m_req, m_buf, (ssize_t)m_len) != ESP_OK) {
            m_failed = true;
        }
        m_len = 0;
    }
    httpd_req_t *m_req;
    char m_buf[WEB_CHUNK_SIZE];
    size_t m_len = 0;
    bool m_failed = false;
};

static void beginChunked(httpd_req_t *req, const char *type) {
    httpd_resp_set_status(req, "200 OK");
    httpd_resp_set_type(req, type);
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "X-Content-Type-Options", "nosniff");
    diagMark("web: sending response");
}

static esp_err_t endChunked(httpd_req_t *req, ChunkPrint &out) {
    esp_err_t err = out.finish();
    if (err != ESP_OK) {
        finish(req); /* reply cut short: do not reuse this connection */
    }
    diagMark("web: response done");
    return err;
}

static esp_err_t sendJson(httpd_req_t *req, const String &json) {
    return sendText(req, "200 OK", "application/json", json.c_str(), json.length());
}

static esp_err_t sendMsg(httpd_req_t *req, bool ok, const String &msg) {
    String j = String("{\"ok\":") + (ok ? "true" : "false") + ",\"msg\":";
    jsonAppendEscaped(j, msg.c_str());
    j += '}';
    return sendText(req, ok ? "200 OK" : "400 Bad Request", "application/json", j.c_str(), j.length());
}

static esp_err_t sendError(httpd_req_t *req, const char *status, const char *msg) {
    return sendText(req, status, "text/plain", msg, strlen(msg));
}

static bool requestLocalIp(httpd_req_t *req, IPAddress &out) {
    int fd = httpd_req_to_sockfd(req);
    struct sockaddr_storage addr;
    socklen_t len = sizeof(addr);
    if (getsockname(fd, (struct sockaddr *)&addr, &len) != 0) {
        return false;
    }
    if (addr.ss_family == AF_INET) {
        out = IPAddress(((struct sockaddr_in *)&addr)->sin_addr.s_addr);
        return true;
    }
#if CONFIG_LWIP_IPV6
    if (addr.ss_family == AF_INET6) {
        struct sockaddr_in6 *a6 = (struct sockaddr_in6 *)&addr;
        const uint8_t *b = (const uint8_t *)&a6->sin6_addr;
        bool mapped = true;
        for (int i = 0; i < 10; i++) {
            mapped = mapped && b[i] == 0;
        }
        mapped = mapped && b[10] == 0xFF && b[11] == 0xFF;
        if (mapped) {
            out = IPAddress(b[12], b[13], b[14], b[15]);
            return true;
        }
        out = IPAddress((uint32_t)0);
        return true;
    }
#endif
    return false;
}

/* True when the request reached us through the setup portal access point. */
static bool viaPortal(httpd_req_t *req) {
    if (!wifiPortalActive()) {
        return false;
    }
    IPAddress local;
    return requestLocalIp(req, local) && wifiIsPortalAddress(local);
}

static bool constTimeEquals(const char *a, size_t alen, const char *b, size_t blen) {
    uint8_t diff = (uint8_t)(alen != blen);
    size_t n = alen > blen ? alen : blen;
    for (size_t i = 0; i < n; i++) {
        uint8_t ca = i < alen ? (uint8_t)a[i] : 0;
        uint8_t cb = i < blen ? (uint8_t)b[i] : 0;
        diff |= ca ^ cb;
    }
    return diff == 0;
}

static bool authorized(httpd_req_t *req) {
    char pass[SETTING_STR_MAX + 1];
    settingsGetStr(S_WEB_PASS, pass, sizeof(pass));
    if (!pass[0]) {
        return true;
    }
    char hdr[160];
    if (httpd_req_get_hdr_value_str(req, "Authorization", hdr, sizeof(hdr)) != ESP_OK || strncmp(hdr, "Basic ", 6) != 0) {
        return false;
    }
    unsigned char decoded[128];
    size_t outLen = 0;
    if (mbedtls_base64_decode(decoded, sizeof(decoded) - 1, &outLen, (const unsigned char *)hdr + 6, strlen(hdr + 6)) != 0) {
        return false;
    }
    decoded[outLen] = '\0';
    char expected[sizeof(WEB_AUTH_USER) + SETTING_STR_MAX + 2];
    snprintf(expected, sizeof(expected), "%s:%s", WEB_AUTH_USER, pass);
    return constTimeEquals((const char *)decoded, outLen, expected, strlen(expected));
}

static esp_err_t demandAuth(httpd_req_t *req) {
    httpd_resp_set_hdr(req, "WWW-Authenticate", "Basic realm=\"Garage Door\", charset=\"UTF-8\"");
    return sendError(req, "401 Unauthorized", "login required");
}

/* POSTs must carry X-Requested-With so a foreign web page cannot submit forms here. */
static bool csrfOk(httpd_req_t *req) {
    char v[8];
    return httpd_req_get_hdr_value_str(req, "X-Requested-With", v, sizeof(v)) == ESP_OK && strcmp(v, "gd") == 0;
}

static bool readBody(httpd_req_t *req, String &body, String &err) {
    if (req->content_len > WEB_MAX_BODY) {
        err = "request too large";
        return false;
    }
    body = "";
    body.reserve(req->content_len + 1);
    char buf[256];
    size_t remaining = req->content_len;
    int timeouts = 0;
    while (remaining > 0) {
        int r = httpd_req_recv(req, buf, remaining < sizeof(buf) ? remaining : sizeof(buf));
        if (r == HTTPD_SOCK_ERR_TIMEOUT && ++timeouts < 3) {
            continue;
        }
        if (r <= 0) {
            err = "receive failed";
            return false;
        }
        body.concat(buf, r);
        remaining -= (size_t)r;
    }
    return true;
}

static int hexVal(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static String urlDecode(const char *s, size_t n) {
    String out;
    out.reserve(n);
    for (size_t i = 0; i < n; i++) {
        if (s[i] == '+') {
            out += ' ';
        } else if (s[i] == '%' && i + 2 < n && hexVal(s[i + 1]) >= 0 && hexVal(s[i + 2]) >= 0) {
            out += (char)(hexVal(s[i + 1]) * 16 + hexVal(s[i + 2]));
            i += 2;
        } else {
            out += s[i];
        }
    }
    return out;
}

static bool formValue(const String &body, const char *key, String &out) {
    size_t klen = strlen(key);
    const char *p = body.c_str();
    const char *end = p + body.length();
    while (p < end) {
        const char *amp = (const char *)memchr(p, '&', end - p);
        const char *pairEnd = amp ? amp : end;
        const char *eq = (const char *)memchr(p, '=', pairEnd - p);
        if (eq && (size_t)(eq - p) == klen && strncmp(p, key, klen) == 0) {
            out = urlDecode(eq + 1, pairEnd - eq - 1);
            return true;
        }
        p = pairEnd + 1;
    }
    return false;
}

/* Common gate: auth, portal restrictions, CSRF for POST. Returns ESP_OK to continue. */
enum Access : uint8_t { ACCESS_OPEN = 0, ACCESS_PORTAL_OK, ACCESS_LAN_ONLY };

/* Load shedding: when byte-addressable RAM is this short, building a reply could starve the
 * Wi-Fi driver of receive buffers (the link then stalls for minutes). Refuse early and cheaply;
 * the page simply polls again. /api/ping (self test) never sheds. */
static std::atomic<uint32_t> s_shed{0};

static bool memoryTooLow() {
    return heap_caps_get_largest_free_block(MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL) < WEB_SHED_MIN_BLOCK ||
           heap_caps_get_free_size(MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL) < WEB_SHED_MIN_FREE;
}

static esp_err_t sendBusy(httpd_req_t *req) {
    static uint32_t lastLogMs;
    static uint32_t shedAtLastLog;
    uint32_t n = ++s_shed;
    uint32_t now = millis();
    if (lastLogMs == 0 || now - lastLogMs >= WEB_SHED_LOG_MS) {
        LOGW(TAG_WEB, "low memory: refusing requests for now (%lu refused since the last note)",
             (unsigned long)(n - shedAtLastLog));
        lastLogMs = now;
        shedAtLastLog = n;
    }
    httpd_resp_set_hdr(req, "Retry-After", "2");
    return sendError(req, "503 Service Unavailable", "controller busy (low memory), try again in a moment");
}

static bool gate(httpd_req_t *req, Access access, esp_err_t &resp) {
    if (memoryTooLow()) {
        resp = sendBusy(req);
        return false;
    }
    if (access != ACCESS_OPEN && !authorized(req)) {
        resp = demandAuth(req);
        return false;
    }
    if (access == ACCESS_LAN_ONLY && viaPortal(req)) {
        resp = sendError(req, "403 Forbidden", "not available on the setup network");
        return false;
    }
    if (req->method == HTTP_POST && !csrfOk(req)) {
        resp = sendError(req, "403 Forbidden", "missing X-Requested-With header");
        return false;
    }
    return true;
}

/* RFC 9110 12.5.3: no Accept-Encoding header means any coding is acceptable. Otherwise
 * gzip (or *) must be listed without q=0. */
static bool clientAcceptsGzip(httpd_req_t *req) {
    size_t n = httpd_req_get_hdr_value_len(req, "Accept-Encoding");
    if (n == 0) {
        return true;
    }
    if (n > WEB_ACCEPT_ENCODING_MAX) {
        return false;
    }
    char *v = (char *)malloc(n + 1);
    if (!v) {
        return false;
    }
    if (httpd_req_get_hdr_value_str(req, "Accept-Encoding", v, n + 1) != ESP_OK) {
        free(v);
        return false;
    }
    for (char *p = v; *p; p++) {
        *p = (char)tolower((unsigned char)*p);
    }
    float gzipQ = -1.0f; /* -1 = not listed */
    float starQ = -1.0f;
    char *save = nullptr;
    for (char *tok = strtok_r(v, ",", &save); tok; tok = strtok_r(nullptr, ",", &save)) {
        char *semi = strchr(tok, ';');
        if (semi) {
            *semi = '\0';
        }
        String coding(tok);
        coding.trim();
        float q = 1.0f;
        if (semi) {
            const char *qp = strstr(semi + 1, "q=");
            if (qp) {
                q = (float)atof(qp + 2);
            }
        }
        if (coding == "gzip" || coding == "x-gzip") {
            gzipQ = q;
        } else if (coding == "*") {
            starQ = q;
        }
    }
    free(v);
    if (gzipQ >= 0.0f) {
        return gzipQ > 0.0f;
    }
    return starQ > 0.0f;
}

/* ---------------------------------------------------------------- handlers */

/* Pages are stored gzip compressed (see tools/mkwebpage.py). */
static esp_err_t sendGzPage(httpd_req_t *req, const uint8_t *data, size_t len) {
    if (!clientAcceptsGzip(req)) {
        return sendError(req, "406 Not Acceptable", "this page needs a browser that accepts gzip content encoding");
    }
    httpd_resp_set_status(req, "200 OK");
    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Content-Encoding", "gzip");
    httpd_resp_set_hdr(req, "Vary", "Accept-Encoding");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "X-Content-Type-Options", "nosniff");
    diagMark("web: sending response");
    esp_err_t err = httpd_resp_send(req, (const char *)data, (ssize_t)len);
    diagMark("web: response done");
    return err;
}

static esp_err_t sendPortalPage(httpd_req_t *req) { return sendGzPage(req, kPortalPageGz, kPortalPageGzLen); }

static esp_err_t hRoot(httpd_req_t *req) {
    webEnter("web: /");
    esp_err_t resp;
    if (wifiFirstBootPortal() || viaPortal(req)) {
        if (!gate(req, ACCESS_PORTAL_OK, resp)) {
            return resp;
        }
        return sendPortalPage(req);
    }
    if (!gate(req, ACCESS_LAN_ONLY, resp)) {
        return resp;
    }
    return sendGzPage(req, kMainPageGz, kMainPageGzLen);
}

static esp_err_t hPing(httpd_req_t *req) {
    webEnter("web: /api/ping");
    return sendText(req, "200 OK", "text/plain", "ok", 2);
}

static esp_err_t hStatus(httpd_req_t *req) {
    webEnter("web: /api/status");
    esp_err_t resp;
    if (!gate(req, ACCESS_PORTAL_OK, resp)) {
        return resp;
    }
    bool portal = viaPortal(req);
    String j = "{\"name\":";
    jsonAppendEscaped(j, settingsGetString(S_DEVICE_NAME).c_str());
    diagMark("web: status doors");
    j += ",\"doors\":[";
    if (!portal) {
        for (uint8_t d = 0; d < doorsCount(); d++) {
            if (d) {
                j += ',';
            }
            j += doorsStatusJson(d);
        }
    }
    diagMark("web: status wifi");
    j += "],\"wiring\":" + (portal ? String("{}") : doorsWiringJson());
    j += ",\"wifi\":" + wifiStatusJson();
    diagMark("web: status net");
    j += ",\"net\":" + netwatchJson();
    diagMark("web: status matter");
    j += ",\"matter\":" + (portal ? String("{\"running\":false}") : matterBridgeStatusJson());
    diagMark("web: status mqtt");
    j += ",\"mqtt\":" + (portal ? String("{\"enabled\":false}") : mqttStatusJson());
    diagMark("web: status time");
    j += ",\"time\":";
    jsonAppendEscaped(j, timeIsValid() ? formatTimestamp((uint32_t)time(nullptr), 0).c_str() : "not set");
    j += ",\"ntp\":" + timeSyncStatusJson();
    diagMark("web: status health");
    j += ",\"health\":" + healthStatusJson();
    j += '}';
    return sendJson(req, j);
}

static esp_err_t hDoor(httpd_req_t *req) {
    webEnter("web: /api/door");
    esp_err_t resp;
    if (!gate(req, ACCESS_LAN_ONLY, resp)) {
        return resp;
    }
    String body, err, doorStr, cmdStr, pctStr;
    if (!readBody(req, body, err)) {
        return sendMsg(req, false, err);
    }
    if (!formValue(body, "door", doorStr) || !formValue(body, "cmd", cmdStr)) {
        return sendMsg(req, false, "door and cmd are required");
    }
    int door = doorStr.toInt();
    int cmd = doorsParseCmd(cmdStr.c_str());
    if (door < 1 || door > doorsCount() || cmd < 0 || cmd == DC_CLEAR_REMOTES) {
        return sendMsg(req, false, "invalid door or command");
    }
    uint32_t arg = 0;
    if (cmd == DC_MOVE) {
        if (!formValue(body, "pct", pctStr)) {
            return sendMsg(req, false, "pct is required for move");
        }
        long pct = pctStr.toInt();
        if (pct < 0 || pct > 100) {
            return sendMsg(req, false, "pct must be 0..100");
        }
        arg = (uint32_t)((100 - pct) * 100);
    }
    if (!doorsCommand((uint8_t)(door - 1), (DoorCmd)cmd, arg, SRC_WEB, err)) {
        return sendMsg(req, false, err);
    }
    return sendMsg(req, true, String("door ") + door + ": " + doorsCmdName((DoorCmd)cmd) + " sent");
}

static esp_err_t hSettingsGet(httpd_req_t *req) {
    webEnter("web: GET /api/settings");
    esp_err_t resp;
    if (!gate(req, ACCESS_LAN_ONLY, resp)) {
        return resp;
    }
    static const char *const kTypes[] = {"bool", "int", "text", "secret", "enum"};
    beginChunked(req, "application/json");
    ChunkPrint out(req);
    out.print('[');
    for (uint8_t i = 0; i < S_COUNT; i++) {
        SettingId id = (SettingId)i;
        const SettingInfo &inf = settingsInfo(id);
        String j = i ? "," : "";
        j += "{\"name\":" + jsonString(inf.name) + ",\"type\":\"" + kTypes[inf.type] + "\",\"value\":";
        jsonAppendEscaped(j, settingsValueText(id, false).c_str());
        j += ",\"range\":" + jsonString(settingsRangeText(id).c_str());
        j += ",\"help\":" + jsonString(inf.help);
        j += ",\"reboot\":" + String((inf.flags & SF_REBOOT) ? "true" : "false");
        if (inf.type == ST_ENUM) {
            j += ",\"options\":[";
            for (uint8_t o = 0; o < inf.optionCount; o++) {
                if (o) {
                    j += ',';
                }
                j += jsonString(inf.options[o]);
            }
            j += ']';
        }
        j += '}';
        out.print(j);
    }
    out.print(']');
    return endChunked(req, out);
}

static esp_err_t hSettingsPost(httpd_req_t *req) {
    webEnter("web: POST /api/settings");
    esp_err_t resp;
    if (!gate(req, ACCESS_LAN_ONLY, resp)) {
        return resp;
    }
    String body, err, name, value;
    if (!readBody(req, body, err)) {
        return sendMsg(req, false, err);
    }
    if (!formValue(body, "name", name) || !formValue(body, "value", value)) {
        return sendMsg(req, false, "name and value are required");
    }
    bool reboot = false;
    if (!settingsSetByName(name.c_str(), value.c_str(), err, reboot)) {
        return sendMsg(req, false, err);
    }
    LOGI(TAG_WEB, "%s set from web", name.c_str());
    return sendMsg(req, true, reboot ? name + " saved - reboot to apply" : name + " saved");
}

static esp_err_t hCli(httpd_req_t *req) {
    webEnter("web: /api/cli");
    esp_err_t resp;
    if (!gate(req, ACCESS_LAN_ONLY, resp)) {
        return resp;
    }
    String body, err;
    if (!readBody(req, body, err)) {
        return sendError(req, "400 Bad Request", err.c_str());
    }
    body.trim();
    if (body.length() >= CLI_LINE_MAX) {
        return sendError(req, "400 Bad Request", "command too long");
    }
    beginChunked(req, "text/plain");
    ChunkPrint out(req);
    cliExecute(body.c_str(), out, CLI_WEB);
    return endChunked(req, out);
}

static esp_err_t hLog(httpd_req_t *req) {
    webEnter("web: /api/log");
    esp_err_t resp;
    if (!gate(req, ACCESS_LAN_ONLY, resp)) {
        return resp;
    }
    uint16_t lines = 0;
    char q[32], v[8];
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK && httpd_query_key_value(q, "lines", v, sizeof(v)) == ESP_OK &&
        !parseLogLines(v, lines)) {
        return sendError(req, "400 Bad Request", "lines must be 1-10");
    }
    beginChunked(req, "application/json");
    ChunkPrint out(req);
    logDumpJson(out, lines);
    return endChunked(req, out);
}

static esp_err_t hScan(httpd_req_t *req) {
    webEnter("web: /api/scan");
    esp_err_t resp;
    if (!gate(req, ACCESS_PORTAL_OK, resp)) {
        return resp;
    }
    return sendJson(req, wifiScanJson());
}

/* Pairing QR code, drawn on the device as SVG. */
static esp_err_t hQr(httpd_req_t *req) {
    webEnter("web: /api/qr.svg");
    esp_err_t resp;
    if (!gate(req, ACCESS_LAN_ONLY, resp)) {
        return resp;
    }
    String svg;
    if (!matterBridgeQrSvg(svg)) {
        return sendError(req, "503 Service Unavailable", "Matter is not running");
    }
    return sendText(req, "200 OK", "image/svg+xml", svg.c_str(), svg.length());
}

static esp_err_t hWifi(httpd_req_t *req) {
    webEnter("web: /api/wifi");
    esp_err_t resp;
    if (!gate(req, ACCESS_PORTAL_OK, resp)) {
        return resp;
    }
    String body, err, ssid, pass;
    if (!readBody(req, body, err)) {
        return sendError(req, "400 Bad Request", err.c_str());
    }
    formValue(body, "pass", pass);
    if (!formValue(body, "ssid", ssid) || ssid.length() == 0) {
        return sendError(req, "400 Bad Request", "network name is required");
    }
    if (!settingsValidateStr(S_WIFI_SSID, ssid.c_str(), err) || !settingsValidateStr(S_WIFI_PASS, pass.c_str(), err) ||
        !settingsSetStr(S_WIFI_PASS, pass.c_str(), err) || !settingsSetStr(S_WIFI_SSID, ssid.c_str(), err)) {
        return sendError(req, "400 Bad Request", err.c_str());
    }
    LOGI(TAG_WEB, "Wi-Fi changed from %s, rebooting", viaPortal(req) ? "setup portal" : "web");
    healthScheduleReboot(2500, "Wi-Fi changed");
    String msg = "Saved. Restarting to join \"" + ssid + "\".";
    return sendText(req, "200 OK", "text/plain", msg.c_str(), msg.length());
}

static esp_err_t hOta(httpd_req_t *req) {
    webEnter("web: /api/ota");
    esp_err_t resp;
    if (!gate(req, ACCESS_LAN_ONLY, resp)) {
        return resp;
    }
    const esp_partition_t *next = esp_ota_get_next_update_partition(nullptr);
    if (!next) {
        return sendError(req, "500 Internal Server Error", "no OTA slot available");
    }
    if (req->content_len == 0 || req->content_len > next->size) {
        return sendError(req, "400 Bad Request", "firmware size invalid for the update slot");
    }
    if (healthOtaPendingVerify()) {
        return sendError(req, "409 Conflict", "current firmware is still being verified, try again in a few minutes");
    }
    if (s_otaBusy) {
        return sendError(req, "409 Conflict", "an update is already running");
    }
    s_otaBusy = true;
    uint8_t *buf = (uint8_t *)malloc(OTA_BUF_SIZE);
    if (!buf) {
        s_otaBusy = false;
        return sendError(req, "500 Internal Server Error", "out of memory");
    }
    LOGI(TAG_WEB, "firmware upload started (%u bytes) to %s", (unsigned)req->content_len, next->label);
    esp_ota_handle_t h = 0;
    esp_err_t err = esp_ota_begin(next, OTA_WITH_SEQUENTIAL_WRITES, &h);
    const char *stage = err == ESP_OK ? "receive" : "begin";
    size_t remaining = req->content_len;
    bool first = true;
    int timeouts = 0;
    int lastRecv = 0;
    uint32_t startMs = millis();
    while (err == ESP_OK && remaining > 0) {
        int r = httpd_req_recv(req, (char *)buf, remaining < OTA_BUF_SIZE ? remaining : OTA_BUF_SIZE);
        lastRecv = r;
        if (r == HTTPD_SOCK_ERR_TIMEOUT && ++timeouts < OTA_RECV_TIMEOUTS) {
            continue;
        }
        if (r <= 0) {
            err = ESP_FAIL;
            break;
        }
        timeouts = 0;
        if (first) {
            first = false;
            if (buf[0] != 0xE9) {
                err = ESP_ERR_INVALID_ARG;
                stage = "image check";
                break;
            }
        }
        err = esp_ota_write(h, buf, (size_t)r);
        if (err != ESP_OK) {
            stage = "flash write";
            break;
        }
        remaining -= (size_t)r;
    }
    free(buf);
    size_t received = req->content_len - remaining;
    if (err == ESP_OK) {
        stage = "image verify";
        err = esp_ota_end(h);
    } else if (h) {
        esp_ota_abort(h);
    }
    if (err == ESP_OK) {
        stage = "set boot slot";
        err = esp_ota_set_boot_partition(next);
    }
    s_otaBusy = false;
    if (err != ESP_OK) {
        if (strcmp(stage, "receive") == 0) {
            /* httpd_req_recv: 0 = client closed, -1 = socket error, -3 = timeout (HTTPD_SOCK_ERR_*) */
            LOGE(TAG_WEB, "firmware update failed while receiving: %u of %u bytes after %lus, last read %d (%s)",
                 (unsigned)received, (unsigned)req->content_len, (unsigned long)((millis() - startMs) / 1000), lastRecv,
                 lastRecv == 0 ? "connection closed" : lastRecv == HTTPD_SOCK_ERR_TIMEOUT ? "timed out" : "socket error");
        } else {
            LOGE(TAG_WEB, "firmware update failed at %s: %s (%u of %u bytes)", stage, esp_err_to_name(err), (unsigned)received,
                 (unsigned)req->content_len);
        }
        String msg = String("update failed: ") + (err == ESP_ERR_INVALID_ARG ? "not an ESP32 firmware image" : esp_err_to_name(err));
        return sendError(req, "400 Bad Request", msg.c_str());
    }
    LOGI(TAG_WEB, "firmware written to %s, rebooting into it", next->label);
    recoveryClearForNewFirmware();
    healthScheduleReboot(1500, "firmware update");
    const char *ok = "Update installed. Restarting; the page will come back in about a minute.";
    return sendText(req, "200 OK", "text/plain", ok, strlen(ok));
}

/* Captive portal detection URLs and anything unknown. */
static esp_err_t hCatchAll(httpd_req_t *req) {
    webEnter("web: catch-all");
    if (wifiPortalActive() && (wifiFirstBootPortal() || viaPortal(req))) {
        char loc[40];
        snprintf(loc, sizeof(loc), "http://%s/", wifiApIp().toString().c_str());
        httpd_resp_set_status(req, "302 Found");
        httpd_resp_set_hdr(req, "Location", loc);
        httpd_resp_set_hdr(req, "Connection", "close");
        esp_err_t err = httpd_resp_send(req, nullptr, 0);
        finish(req);
        return err;
    }
    return sendError(req, "404 Not Found", "not found");
}

/* ---------------------------------------------------------------- server lifecycle */

static const httpd_uri_t kRoutes[] = {
    {"/", HTTP_GET, hRoot, nullptr},
    {"/api/ping", HTTP_GET, hPing, nullptr},
    {"/api/status", HTTP_GET, hStatus, nullptr},
    {"/api/door", HTTP_POST, hDoor, nullptr},
    {"/api/settings", HTTP_GET, hSettingsGet, nullptr},
    {"/api/settings", HTTP_POST, hSettingsPost, nullptr},
    {"/api/cli", HTTP_POST, hCli, nullptr},
    {"/api/log", HTTP_GET, hLog, nullptr},
    {"/api/scan", HTTP_GET, hScan, nullptr},
    {"/api/qr.svg", HTTP_GET, hQr, nullptr},
    {"/api/wifi", HTTP_POST, hWifi, nullptr},
    {"/api/ota", HTTP_POST, hOta, nullptr},
    {"/*", HTTP_GET, hCatchAll, nullptr},
};

static bool startServer() {
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.server_port = WEB_PORT;
    cfg.max_open_sockets = WEB_MAX_OPEN_SOCKETS;
    cfg.backlog_conn = WEB_BACKLOG;
    cfg.lru_purge_enable = true;
    cfg.recv_wait_timeout = WEB_RECV_TIMEOUT_S;
    cfg.send_wait_timeout = WEB_SEND_TIMEOUT_S;
    cfg.stack_size = WEB_STACK_SIZE;
    cfg.task_priority = WEB_TASK_PRIORITY;
    cfg.max_uri_handlers = WEB_MAX_URI_HANDLERS;
    cfg.uri_match_fn = httpd_uri_match_wildcard;
    cfg.keep_alive_enable = false;
    cfg.enable_so_linger = false;
    cfg.core_id = tskNO_AFFINITY;
    httpd_handle_t h = nullptr;
    esp_err_t err = httpd_start(&h, &cfg);
    if (err != ESP_OK) {
        LOGE(TAG_WEB, "server start failed: %s", esp_err_to_name(err));
        return false;
    }
    for (const httpd_uri_t &r : kRoutes) {
        if (httpd_register_uri_handler(h, &r) != ESP_OK) {
            LOGE(TAG_WEB, "route %s not registered", r.uri);
        }
    }
    s_server = h;
    return true;
}

static void stopTask(void *arg) {
    httpd_stop((httpd_handle_t)arg);
    xSemaphoreGive(s_stopDone);
    vTaskDelete(nullptr);
}

/* httpd_stop() waits for the server task to leave its current request. If a request is stuck,
 * it never returns, so it runs on a helper task and is given WEB_WDT_STOP_TIMEOUT_MS.
 * Returns false if the server could not be stopped (the caller reboots). */
static bool stopServer() {
    if (!s_server) {
        return true;
    }
    if (!s_stopDone) {
        s_stopDone = xSemaphoreCreateBinary();
        if (!s_stopDone) {
            return false;
        }
    }
    xSemaphoreTake(s_stopDone, 0);
    httpd_handle_t h = s_server;
    if (xTaskCreatePinnedToCore(stopTask, "webstop", WEB_STOP_STACK, h, 4, nullptr, tskNO_AFFINITY) != pdPASS) {
        return false;
    }
    if (xSemaphoreTake(s_stopDone, pdMS_TO_TICKS(WEB_WDT_STOP_TIMEOUT_MS)) != pdTRUE) {
        return false;
    }
    s_server = nullptr;
    return true;
}

/* Where the web server task was last seen, for the log. */
static void logServerPosition(const char *prefix) {
    uint32_t age = 0;
    TaskHandle_t t = s_httpdTask.load();
    const char *where = t ? diagLastFor(t, age) : nullptr;
    if (where) {
        LOGW(TAG_WEB, "%s: server task last at \"%s\" %lu ms ago", prefix, where, (unsigned long)age);
    } else {
        LOGW(TAG_WEB, "%s: server task position unknown", prefix);
    }
}

static bool probe() {
    IPAddress target(127, 0, 0, 1);
    int fd = lwip_socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (fd < 0) {
        return false;
    }
    struct timeval tv = {WEB_WDT_PROBE_TIMEOUT_MS / 1000, (WEB_WDT_PROBE_TIMEOUT_MS % 1000) * 1000};
    lwip_setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    lwip_setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    struct sockaddr_in addr = {};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(WEB_PORT);
    addr.sin_addr.s_addr = (uint32_t)target;
    bool ok = false;
    if (lwip_connect(fd, (struct sockaddr *)&addr, sizeof(addr)) == 0) {
        static const char kReq[] = "GET /api/ping HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n";
        if (lwip_send(fd, kReq, sizeof(kReq) - 1, 0) == (int)(sizeof(kReq) - 1)) {
            char resp[32] = {0};
            int n = lwip_recv(fd, resp, sizeof(resp) - 1, 0);
            ok = n >= 12 && strncmp(resp, "HTTP/1.1 200", 12) == 0;
        }
    }
    lwip_close(fd);
    return ok;
}

static void watchdogTask(void *arg) {
    (void)arg;
    uint32_t fails = 0;
    uint32_t restartsWithoutRecovery = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(WEB_WDT_PERIOD_MS));
        if (s_otaBusy || healthRebootPending()) {
            continue;
        }
        xSemaphoreTake(s_serverMutex, portMAX_DELAY);
        bool running = s_server != nullptr;
        xSemaphoreGive(s_serverMutex);
        if (running && probe()) {
            s_probeOk++;
            fails = 0;
            restartsWithoutRecovery = 0;
            healthSetWebOk(true);
            continue;
        }
        s_probeFail++;
        fails++;
        healthSetWebOk(false);
        LOGW(TAG_WEB, "self test failed (%lu in a row)", (unsigned long)fails);
        if (fails == 1) {
            logServerPosition("self test failed");
        }
        if (fails < WEB_WDT_FAILS_TO_RESTART && running) {
            continue;
        }
        fails = 0;
        if (restartsWithoutRecovery >= WEB_WDT_RESTARTS_TO_REBOOT) {
            LOGE(TAG_WEB, "web server does not recover, rebooting");
            healthScheduleReboot(500, "web server unresponsive", true);
            continue;
        }
        restartsWithoutRecovery++;
        s_restarts++;
        LOGW(TAG_WEB, "restarting web server");
        logServerPosition("restart");
        xSemaphoreTake(s_serverMutex, portMAX_DELAY);
        bool stopped = stopServer();
        if (!stopped) {
            xSemaphoreGive(s_serverMutex);
            LOGE(TAG_WEB, "web server did not stop within %lu ms (request stuck), rebooting",
                 (unsigned long)WEB_WDT_STOP_TIMEOUT_MS);
            healthScheduleReboot(500, "web server stuck", true);
            continue;
        }
        vTaskDelay(pdMS_TO_TICKS(500));
        bool started = startServer();
        xSemaphoreGive(s_serverMutex);
        LOGI(TAG_WEB, "web server %s", started ? "restarted" : "restart failed");
    }
}

bool webBegin() {
    s_serverMutex = xSemaphoreCreateMutex();
    if (!s_serverMutex) {
        return false;
    }
    bool ok = startServer();
    if (ok) {
        LOGI(TAG_WEB, "web server on port %d", WEB_PORT);
    }
    if (xTaskCreatePinnedToCore(watchdogTask, "webwdt", WEB_WDT_STACK, nullptr, 3, nullptr, tskNO_AFFINITY) != pdPASS) {
        LOGE(TAG_WEB, "web watchdog task not started");
        return false;
    }
    return ok;
}

bool webRunning() { return s_server != nullptr; }
bool webOtaInProgress() { return s_otaBusy; }

String webStatusText() {
    return String(s_server ? "running" : "stopped") + ", refused for low memory " + String(s_shed.load()) +
           ", self tests ok " + String(s_probeOk.load()) + ", failed " +
           String(s_probeFail.load()) + ", restarts " + String(s_restarts.load());
}

/* ================================================================================================
 * cli
 * ================================================================================================ */
/*
 * cli - command line used by the serial console and the web console.
 * Quoted arguments ("my network") are supported.
 */

static const char *TAG_CLI = "cli";

#define CLI_MAX_ARGS 8

struct CliArgs {
    char buf[CLI_LINE_MAX];
    char *argv[CLI_MAX_ARGS];
    int argc;
};

static void tokenize(const char *line, CliArgs &a) {
    strlcpy(a.buf, line, sizeof(a.buf));
    a.argc = 0;
    char *p = a.buf;
    while (*p && a.argc < CLI_MAX_ARGS) {
        while (*p == ' ' || *p == '\t') {
            p++;
        }
        if (!*p) {
            break;
        }
        if (*p == '"') {
            p++;
            a.argv[a.argc++] = p;
            while (*p && *p != '"') {
                p++;
            }
        } else {
            a.argv[a.argc++] = p;
            while (*p && *p != ' ' && *p != '\t') {
                p++;
            }
        }
        if (*p) {
            *p++ = '\0';
        }
    }
}

static void printHelp(Print &out) {
    out.println("Commands:");
    out.println("  help                         this list");
    out.println("  status                       doors, Wi-Fi, Matter, time, system");
    out.println("  door [n]                     door status (all doors without n)");
    out.println("  door <n> open|close|stop|toggle");
    out.println("  door <n> move <percent-open> 0 = closed, 100 = open");
    out.println("  door <n> light-on|light-off|light-toggle");
    out.println("  door <n> lock|unlock         remote lockout on the opener");
    out.println("  door <n> learn-on|learn-off  opener learn mode (pair remotes)");
    out.println("  door <n> resync              repeat the handshake with the opener (same client ID)");
    out.println("  door <n> repair confirm      re-pair: new client ID + rolling code 0, then restart");
    out.println("  door <n> reset-times confirm clear learned travel times, then restart (re-learn on next full runs)");
    out.println("  door <n> clear-remotes confirm [all|remote|keypad|wall|accessory]");
    out.println("  door <n> name <text>         rename the door (quote names with spaces), same as set door<n>.name");
    out.println("  door <n> protocol [auto|v2|v1|v1panel]  show or set the opener protocol (applies at once)");
    out.println("                               auto: detect (Security+ 1.0 first, then 2.0) and keep what was found");
    out.println("  doors wiring                 pins in use for each door and the last wiring check");
    out.println("  doors detect                 check which pins carry each opener line and correct them");
    out.println("                               (pauses the doors for up to about a minute; status requests only)");
    out.println("  doors swap confirm           door 1 becomes door 2 and back (wiring, client ID, opener settings;");
    out.println("                               names stay), then restart");
    out.println("  settings                     list every setting with value, range and help");
    out.println("  get <setting>                show one setting");
    out.println("  set <setting> <value>        change and save a setting (quote values with spaces)");
    out.println("  reset <setting>              restore a setting's default");
    out.println("  wifi                         Wi-Fi status");
    out.println("  wifi set \"<ssid>\" \"<password>\"  save Wi-Fi and reboot");
    out.println("  wifi scan                    list nearby networks (signal, channel, access point)");
    out.println("  wifi check                   ping the gateway (or wifi.check_ip) now");
    out.println("  wifi roam                    look for a clearly stronger access point now");
    out.println("  mqtt                         MQTT status");
    out.println("  mqtt republish               send Home Assistant discovery and all states again");
    out.println("  matter                       Matter status, pairing code and QR payload");
    out.println("  matter qr [invert]           draw the pairing QR code here (invert for light terminals)");
    out.println("  matter window [seconds]      open pairing window for another controller (180..900)");
    out.println("  matter unpair confirm        remove all controllers (Google Home, Apple Home)");
    out.println("  matter fault [n]             door faults: alerts found and what the smart home was sent");
    out.println("  matter fault <n> obstacle|position|jammed|comm|all|clear");
    out.println("                               test fault for the smart home (adds to the test faults; clear");
    out.println("                               removes them; real faults stay). Sent only while matter.faults is on;");
    out.println("                               closure type: obstacle = blocked by sensor, position/jammed =");
    out.println("                               physically blocked, comm = maintenance required");
    out.println("  matter alert [n]             alert sensors (left open / part open) and what they show");
    out.println("  matter alert <n> open|part|clear  test alert on the smart home sensor (doors do not move;");
    out.println("                               clear removes test alerts, real alerts stay)");
    out.println("  ntp                          time sync status");
    out.println("  ntp sync                     sync time now");
    out.println("  time                         local time");
    out.println("  show logs [1-10]             show the stored log, newest last (max 10 lines)");
    out.println("  clear logs                   erase the stored log");
    out.println("  ota                          firmware slots and update state");
    out.println("  sys                          memory, uptime, reset reason");
    out.println("  diag                         progress markers of every task (where a stuck task stopped)");
    out.println("  tasks                        every task with its unused stack, and free data RAM");
    out.println("  version                      firmware version");
    out.println("  reboot                       restart the controller");
    out.println("  recovery                     safe mode state, how this boot started, saved crash dump");
    out.println("  recovery normal              leave safe mode (restarts now)");
    out.println("  recovery safe                restart into safe mode (doors, Matter, MQTT off)");
    out.println("  recovery erase-dump          delete the saved crash dump");
    out.println("  factory-reset confirm        erase settings and Matter pairing, keep door codes, reboot");
    out.println("Settings (set <name> <value>):");
    for (uint8_t i = 0; i < S_COUNT; i++) {
        const SettingInfo &inf = settingsInfo((SettingId)i);
        out.printf("  %-18s %-30s %s%s\r\n", inf.name, settingsRangeText((SettingId)i).c_str(), inf.help,
                   (inf.flags & SF_REBOOT) ? " [reboot]" : "");
    }
}

static void printSettings(Print &out) {
    for (uint8_t i = 0; i < S_COUNT; i++) {
        SettingId id = (SettingId)i;
        const SettingInfo &inf = settingsInfo(id);
        out.printf("%-18s = %-24s (%s)%s\r\n", inf.name, settingsValueText(id, false).c_str(),
                   settingsRangeText(id).c_str(), (inf.flags & SF_REBOOT) ? " [reboot]" : "");
    }
}

static void printSys(Print &out) {
    out.printf("firmware %s, uptime %s, last reset: %s\r\n", FW_VERSION_STRING, formatUptime(millis() / 1000).c_str(),
               healthResetReasonText().c_str());
    out.printf("heap free %u, min %u, largest block %u\r\n", (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMinFreeHeap(),
               (unsigned)ESP.getMaxAllocHeap());
    /* Byte-addressable RAM: what buffers and task stacks can use (the totals above include
     * 32-bit-only instruction RAM). */
    out.printf("data RAM free %u, min %u, largest block %u\r\n",
               (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL),
               (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL),
               (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL));
    out.printf("log %s, %lu lines dropped\r\n", logFlashOk() ? "ok" : "NOT AVAILABLE", (unsigned long)logDroppedCount());
    out.printf("mode %s, unstable restarts %u of %u\r\n", recoverySafeMode() ? "SAFE MODE" : "normal",
               (unsigned)recoveryCount(), (unsigned)RECOVERY_THRESHOLD);
}

/* Every task with its unused stack (the smallest amount ever left free). */
static void printTasks(Print &out) {
    UBaseType_t n = uxTaskGetNumberOfTasks();
    TaskStatus_t *list = (TaskStatus_t *)malloc(sizeof(TaskStatus_t) * (n + CLI_TASKS_SLACK));
    if (!list) {
        out.println("out of memory");
        return;
    }
    n = uxTaskGetSystemState(list, n + CLI_TASKS_SLACK, nullptr);
    out.printf("%-16s %4s %4s %10s\r\n", "task", "prio", "core", "stack free");
    for (UBaseType_t i = 0; i < n; i++) {
        BaseType_t core = xTaskGetCoreID(list[i].xHandle);
        out.printf("%-16s %4u %4s %10u\r\n", list[i].pcTaskName, (unsigned)list[i].uxCurrentPriority,
                   core == tskNO_AFFINITY ? "any" : (core == 0 ? "0" : "1"), (unsigned)list[i].usStackHighWaterMark);
    }
    free(list);
    out.printf("data RAM free %u, largest block %u\r\n", (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL),
               (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL));
}

static void printTime(Print &out) {
    if (!timeIsValid()) {
        out.println("time not set yet");
        return;
    }
    out.println(formatTimestamp((uint32_t)time(nullptr), 0));
}

static void printStatus(Print &out) {
    out.printf("%s - %s %s\r\n", settingsGetString(S_DEVICE_NAME).c_str(), FW_PRODUCT_NAME, FW_VERSION_STRING);
    for (uint8_t d = 0; d < doorsCount(); d++) {
        out.printf("door %u: %s\r\n", (unsigned)(d + 1), doorsStatusLine(d).c_str());
    }
    if (doorsWiringCheckRunning()) {
        out.println("doors:  wiring check running");
    }
    out.printf("wifi:   %s\r\n", wifiStatusText().c_str());
    out.printf("net:    %s\r\n", netwatchStatusText().c_str());
    out.printf("mdns:   %s\r\n", mdnsAliasStatusText().c_str());
    out.printf("matter: %s\r\n", matterBridgeStatusText().c_str());
    out.printf("mqtt:   %s\r\n", mqttStatusText().c_str());
    out.printf("time:   %s\r\n", timeSyncStatusText().c_str());
    out.printf("ota:    %s\r\n", healthOtaStatusText().c_str());
    out.printf("web:    %s\r\n", webStatusText().c_str());
    printSys(out);
}

static void reportSet(Print &out, bool ok, const String &err, bool reboot) {
    if (!ok) {
        out.printf("error: %s\r\n", err.c_str());
    } else {
        out.println(reboot ? "saved - takes effect after reboot (type: reboot)" : "saved");
    }
}

static void cmdDoor(const CliArgs &a, Print &out, CliOrigin origin) {
    if (a.argc == 1) {
        for (uint8_t d = 0; d < doorsCount(); d++) {
            out.printf("door %u: %s\r\n", (unsigned)(d + 1), doorsStatusLine(d).c_str());
        }
        return;
    }
    DoorCmdSource src = origin == CLI_WEB ? SRC_WEB : SRC_CLI;
    if (!strcasecmp(a.argv[1], "wiring")) {
        out.println(doorsWiringText());
        return;
    }
    if (!strcasecmp(a.argv[1], "detect")) {
        String err;
        if (!doorsDetectWiring(src, err)) {
            out.printf("error: %s\r\n", err.c_str());
            return;
        }
        out.println("wiring check started: doors pause for up to about a minute; result: doors wiring (and the log)");
        return;
    }
    if (!strcasecmp(a.argv[1], "swap")) {
        if (a.argc < 3 || strcmp(a.argv[2], "confirm") != 0) {
            out.println("this makes door 1 the opener that is door 2 now and back: wiring, client ID, rolling code,\r\n"
                        "protocol, travel times and opener options move with the opener; door names stay.\r\n"
                        "The controller restarts. type: doors swap confirm");
            return;
        }
        String err;
        if (!doorsMaintenance(0, DM_SWAP, src, err)) {
            out.printf("error: %s\r\n", err.c_str());
            return;
        }
        out.printf("swapping doors 1 and 2; the controller restarts in %lu s\r\n", (unsigned long)(DOOR_MAINT_REBOOT_MS / 1000));
        return;
    }
    int n = atoi(a.argv[1]);
    if (n < 1 || n > doorsCount()) {
        out.printf("error: door must be 1..%u\r\n", (unsigned)doorsCount());
        return;
    }
    uint8_t d = (uint8_t)(n - 1);
    if (a.argc == 2) {
        out.printf("door %u: %s\r\n", (unsigned)n, doorsStatusLine(d).c_str());
        return;
    }
    if (!strcasecmp(a.argv[2], "protocol")) {
        char name[24];
        snprintf(name, sizeof(name), "door%u.protocol", (unsigned)n);
        if (a.argc < 4) {
            out.printf("door %u: %s\r\n", (unsigned)n, doorsStatusLine(d).c_str());
            out.println("choices: auto (detect, Security+ 1.0 first), v2 (Security+ 2.0), v1 (Security+ 1.0),");
            out.println("         v1panel (Security+ 1.0 with a smart wall panel on the line)");
            return;
        }
        String err;
        bool reboot = false;
        if (!settingsSetByName(name, a.argv[3], err, reboot)) {
            out.printf("error: %s\r\n", err.c_str());
            return;
        }
        out.printf("door %u protocol set to %s; the door driver restarts and syncs now\r\n", (unsigned)n, a.argv[3]);
        return;
    }
    if (!strcasecmp(a.argv[2], "name")) {
        if (a.argc < 4) {
            out.printf("error: door %u name <text>\r\n", (unsigned)n);
            return;
        }
        char name[64] = "";
        for (int i = 3; i < a.argc; i++) {
            if (i > 3) {
                strlcat(name, " ", sizeof(name));
            }
            strlcat(name, a.argv[i], sizeof(name));
        }
        String err;
        if (!settingsSetStr(doorSetting(d, DS_NAME), name, err)) {
            out.printf("error: %s\r\n", err.c_str());
            return;
        }
        out.printf("door %u renamed to \"%s\"\r\n", (unsigned)n, name);
        return;
    }
    if (!strcasecmp(a.argv[2], "repair") || !strcasecmp(a.argv[2], "reset-times")) {
        bool repair = !strcasecmp(a.argv[2], "repair");
        if (a.argc < 4 || strcmp(a.argv[3], "confirm") != 0) {
            if (repair) {
                out.printf("this gives door %u a new client ID and resets its rolling code, then restarts the controller;\r\n"
                           "the opener accepts the new ID on the next sync. type: door %u repair confirm\r\n",
                           (unsigned)n, (unsigned)n);
            } else {
                out.printf("this clears door %u's learned open/close times and restarts the controller;\r\n"
                           "afterwards open and close the door fully once to learn them. type: door %u reset-times confirm\r\n",
                           (unsigned)n, (unsigned)n);
            }
            return;
        }
        String err;
        if (!doorsMaintenance(d, repair ? DM_REPAIR : DM_RESET_TIMES, origin == CLI_WEB ? SRC_WEB : SRC_CLI, err)) {
            out.printf("error: %s\r\n", err.c_str());
            return;
        }
        out.printf("door %u: %s; the controller restarts in %lu s\r\n", (unsigned)n,
                   repair ? "re-pairing with a new client ID" : "clearing learned travel times",
                   (unsigned long)(DOOR_MAINT_REBOOT_MS / 1000));
        if (!repair && !settingsGetBool(doorSetting(d, DS_LEARN))) {
            out.printf("note: door%u.learn is off, so the times will not be learned again until it is on\r\n", (unsigned)n);
        }
        return;
    }
    int cmd = doorsParseCmd(a.argv[2]);
    if (cmd < 0) {
        out.printf("error: unknown door command '%s' (type help)\r\n", a.argv[2]);
        return;
    }
    uint32_t arg = 0;
    if (cmd == DC_MOVE) {
        if (a.argc < 4) {
            out.println("error: door <n> move <percent-open>");
            return;
        }
        char *end = nullptr;
        long pct = strtol(a.argv[3], &end, 10);
        if (!end || *end || pct < 0 || pct > 100) {
            out.println("error: percent must be 0..100");
            return;
        }
        arg = (uint32_t)((100 - pct) * 100);
    } else if (cmd == DC_CLEAR_REMOTES) {
        if (a.argc < 4 || strcmp(a.argv[3], "confirm") != 0) {
            out.println("this erases remotes paired to the opener; type: door <n> clear-remotes confirm [all|remote|keypad|wall|accessory]");
            return;
        }
        const char *which = a.argc >= 5 ? a.argv[4] : "all";
        if (!strcasecmp(which, "all")) {
            arg = GDO_PAIRED_DEVICE_TYPE_ALL;
        } else if (!strcasecmp(which, "remote")) {
            arg = GDO_PAIRED_DEVICE_TYPE_REMOTE;
        } else if (!strcasecmp(which, "keypad")) {
            arg = GDO_PAIRED_DEVICE_TYPE_KEYPAD;
        } else if (!strcasecmp(which, "wall")) {
            arg = GDO_PAIRED_DEVICE_TYPE_WALL_CONTROL;
        } else if (!strcasecmp(which, "accessory")) {
            arg = GDO_PAIRED_DEVICE_TYPE_ACCESSORY;
        } else {
            out.println("error: type must be all, remote, keypad, wall or accessory");
            return;
        }
    }
    String err;
    if (doorsCommand(d, (DoorCmd)cmd, arg, origin == CLI_WEB ? SRC_WEB : SRC_CLI, err)) {
        out.printf("door %u: %s sent\r\n", (unsigned)n, doorsCmdName((DoorCmd)cmd));
    } else {
        out.printf("error: %s\r\n", err.c_str());
    }
}

static void joinRest(const CliArgs &a, int from, String &out) {
    out = "";
    for (int i = from; i < a.argc; i++) {
        if (i > from) {
            out += ' ';
        }
        out += a.argv[i];
    }
}

void cliExecute(const char *line, Print &out, CliOrigin origin) {
    CliArgs a;
    tokenize(line, a);
    if (a.argc == 0) {
        return;
    }
    const char *c = a.argv[0];
    if (!strcasecmp(c, "help") || !strcmp(c, "?")) {
        printHelp(out);
    } else if (!strcasecmp(c, "status")) {
        printStatus(out);
    } else if (!strcasecmp(c, "version")) {
        out.printf("%s %s\r\n", FW_PRODUCT_NAME, FW_VERSION_STRING);
    } else if (!strcasecmp(c, "door") || !strcasecmp(c, "doors")) {
        cmdDoor(a, out, origin);
    } else if (!strcasecmp(c, "settings")) {
        printSettings(out);
    } else if (!strcasecmp(c, "get")) {
        if (a.argc < 2) {
            out.println("error: get <setting>");
            return;
        }
        int idx = settingsFind(a.argv[1]);
        if (idx < 0) {
            out.printf("error: unknown setting %s (type settings)\r\n", a.argv[1]);
            return;
        }
        const SettingInfo &inf = settingsInfo((SettingId)idx);
        out.printf("%s = %s  (%s) %s\r\n", inf.name, settingsValueText((SettingId)idx, false).c_str(),
                   settingsRangeText((SettingId)idx).c_str(), inf.help);
    } else if (!strcasecmp(c, "set")) {
        if (a.argc < 2) {
            out.println("error: set <setting> <value>");
            return;
        }
        String value;
        joinRest(a, 2, value);
        String err;
        bool reboot = false;
        bool ok = settingsSetByName(a.argv[1], value.c_str(), err, reboot);
        if (ok) {
            LOGI(TAG_CLI, "%s set from %s", a.argv[1], origin == CLI_WEB ? "web" : "serial");
        }
        reportSet(out, ok, err, reboot);
    } else if (!strcasecmp(c, "reset")) {
        if (a.argc < 2) {
            out.println("error: reset <setting>");
            return;
        }
        String err;
        bool reboot = false;
        reportSet(out, settingsResetByName(a.argv[1], err, reboot), err, reboot);
    } else if (!strcasecmp(c, "wifi")) {
        if (a.argc == 1 || !strcasecmp(a.argv[1], "status")) {
            out.println(wifiStatusText());
            out.printf("network: %s\r\n", netwatchStatusText().c_str());
            out.printf("mDNS: %s\r\n", mdnsAliasStatusText().c_str());
        } else if (!strcasecmp(a.argv[1], "scan")) {
            wifiScanPrint(out);
        } else if (!strcasecmp(a.argv[1], "check")) {
            String res;
            netwatchCheckNow(res);
            out.println(res);
        } else if (!strcasecmp(a.argv[1], "roam")) {
            out.println(netwatchRoamNow() ? "roaming check started, see show logs" : "network watch not running");
        } else if (!strcasecmp(a.argv[1], "set")) {
            if (a.argc < 3) {
                out.println("error: wifi set \"<ssid>\" \"<password>\"");
                return;
            }
            String err;
            const char *pass = a.argc >= 4 ? a.argv[3] : "";
            if (!a.argv[2][0]) {
                out.println("error: network name is empty");
                return;
            }
            if (!settingsValidateStr(S_WIFI_SSID, a.argv[2], err) || !settingsValidateStr(S_WIFI_PASS, pass, err) ||
                !settingsSetStr(S_WIFI_PASS, pass, err) || !settingsSetStr(S_WIFI_SSID, a.argv[2], err)) {
                out.printf("error: %s\r\n", err.c_str());
                return;
            }
            LOGI(TAG_CLI, "Wi-Fi changed from %s, rebooting", origin == CLI_WEB ? "web" : "serial");
            out.println("Wi-Fi saved, rebooting to connect");
            healthScheduleReboot(2000, "Wi-Fi changed");
        } else {
            out.println("error: wifi [status|scan|check|roam|set]");
        }
    } else if (!strcasecmp(c, "tasks")) {
        printTasks(out);
    } else if (!strcasecmp(c, "mqtt")) {
        if (a.argc == 1 || !strcasecmp(a.argv[1], "status")) {
            out.printf("mqtt: %s\r\n", mqttStatusText().c_str());
        } else if (!strcasecmp(a.argv[1], "republish")) {
            out.println(mqttRepublish() ? "republish queued" : "not connected to a broker");
        } else {
            out.println("error: mqtt [status|republish]");
        }
    } else if (!strcasecmp(c, "matter")) {
        if (a.argc == 1 || !strcasecmp(a.argv[1], "status") || !strcasecmp(a.argv[1], "code")) {
            out.printf("matter: %s\r\n", matterBridgeStatusText().c_str());
            if (matterBridgeStarted()) {
                out.printf("pairing code: %s\r\n", matterBridgePairingCode().c_str());
                out.printf("QR payload: %s\r\n", matterBridgeQrPayload().c_str());
                out.println("QR code: type matter qr, or open the Smart Home tab on the web page");
            }
        } else if (!strcasecmp(a.argv[1], "qr")) {
            if (origin == CLI_WEB) {
                out.println("the QR code is shown on the Smart Home tab of this page");
                return;
            }
            bool invert = a.argc >= 3 && !strcasecmp(a.argv[2], "invert");
            if (!matterBridgeQrPrint(out, invert)) {
                out.println("error: Matter is not running (needs Wi-Fi)");
                return;
            }
            out.printf("pairing code: %s\r\n", matterBridgePairingCode().c_str());
        } else if (!strcasecmp(a.argv[1], "window")) {
            uint32_t secs = a.argc >= 3 ? (uint32_t)strtoul(a.argv[2], nullptr, 10) : MATTER_WINDOW_DEFAULT_S;
            String msg;
            matterBridgeOpenWindow(secs, msg);
            out.println(msg);
        } else if (!strcasecmp(a.argv[1], "unpair")) {
            if (a.argc < 3 || strcmp(a.argv[2], "confirm") != 0) {
                out.println("this removes the doors from every controller; type: matter unpair confirm");
                return;
            }
            matterBridgeDecommission();
            out.println("all controllers removed; pairing window opens again");
        } else if (!strcasecmp(a.argv[1], "fault") || !strcasecmp(a.argv[1], "faults")) {
            uint8_t count = doorsCount();
            if (a.argc < 4) {
                uint8_t from = 0, to = count;
                if (a.argc == 3) {
                    long n = strtol(a.argv[2], nullptr, 10);
                    if (n < 1 || n > count) {
                        out.printf("error: door must be 1..%u\r\n", (unsigned)count);
                        return;
                    }
                    from = (uint8_t)(n - 1);
                    to = (uint8_t)n;
                }
                out.printf("matter.faults %s, alert.open_min %ld, alert.partial_min %ld\r\n",
                           settingsGetBool(S_MATTER_FAULTS) ? "on" : "off", (long)settingsGetInt(S_ALERT_OPEN_MIN),
                           (long)settingsGetInt(S_ALERT_PARTIAL_MIN));
                for (uint8_t d = from; d < to; d++) {
                    DoorSnapshot snap;
                    doorsSnapshot(d, snap);
                    out.printf("door %u: alerts %s; smart home %s\r\n", (unsigned)(d + 1),
                               doorsAlertText(snap.faultReasons).c_str(), matterBridgeFaultStatus(d).c_str());
                }
                return;
            }
            long n = strtol(a.argv[2], nullptr, 10);
            if (n < 1 || n > count) {
                out.printf("error: door must be 1..%u\r\n", (unsigned)count);
                return;
            }
            static const struct {
                const char *word;
                uint16_t bits;
            } kFault[] = {{"obstacle", DF_BIT_OBSTACLE}, {"position", DF_BIT_POSITION}, {"jammed", DF_BIT_JAMMED},
                          {"comm", DF_BIT_COMM},         {"all", DF_BITS_ALL},           {"clear", 0}};
            int k = -1;
            for (size_t i = 0; i < sizeof(kFault) / sizeof(kFault[0]); i++) {
                if (!strcasecmp(a.argv[3], kFault[i].word)) {
                    k = (int)i;
                }
            }
            if (k < 0) {
                out.println("error: matter fault <n> obstacle|position|jammed|comm|all|clear");
                return;
            }
            String msg;
            matterBridgeSetTestFault((uint8_t)(n - 1), kFault[k].bits, kFault[k].bits != 0, msg);
            out.println(msg);
        } else if (!strcasecmp(a.argv[1], "alert") || !strcasecmp(a.argv[1], "alerts")) {
            uint8_t count = doorsCount();
            if (a.argc < 4) {
                uint8_t from = 0, to = count;
                if (a.argc == 3) {
                    long n = strtol(a.argv[2], nullptr, 10);
                    if (n < 1 || n > count) {
                        out.printf("error: door must be 1..%u\r\n", (unsigned)count);
                        return;
                    }
                    from = (uint8_t)(n - 1);
                    to = (uint8_t)n;
                }
                out.printf("matter.alert_sensors %s, alert.open_min %ld, alert.partial_min %ld\r\n",
                           settingsGetBool(S_MATTER_ALERT_SENSORS) ? "on" : "off", (long)settingsGetInt(S_ALERT_OPEN_MIN),
                           (long)settingsGetInt(S_ALERT_PARTIAL_MIN));
                for (uint8_t d = from; d < to; d++) {
                    out.printf("door %u: %s\r\n", (unsigned)(d + 1), matterBridgeAlertStatus(d).c_str());
                }
                return;
            }
            long n = strtol(a.argv[2], nullptr, 10);
            if (n < 1 || n > count) {
                out.printf("error: door must be 1..%u\r\n", (unsigned)count);
                return;
            }
            int kind = matterBridgeParseAlert(a.argv[3]);
            if (kind < 0 && strcasecmp(a.argv[3], "clear") != 0) {
                out.println("error: matter alert <n> open|part|clear");
                return;
            }
            String msg;
            matterBridgeSetTestAlert((uint8_t)(n - 1), kind, msg);
            out.println(msg);
        } else {
            out.println("error: matter [status|qr|window|unpair|fault|alert]");
        }
    } else if (!strcasecmp(c, "ntp")) {
        if (a.argc >= 2 && !strcasecmp(a.argv[1], "sync")) {
            out.println(timeSyncNow() ? "time sync requested" : "time sync not running (no network yet)");
        } else {
            out.println(timeSyncStatusText());
        }
    } else if (!strcasecmp(c, "time")) {
        printTime(out);
    } else if ((!strcasecmp(c, "show") || !strcasecmp(c, "clear")) &&
               (a.argc < 2 || (strcasecmp(a.argv[1], "logs") != 0 && strcasecmp(a.argv[1], "log") != 0))) {
        out.printf("usage: %s logs%s\r\n", c, !strcasecmp(c, "show") ? " [1-10]" : "");
    } else if (!strcasecmp(c, "clear")) {
        out.println(logClear() ? "log erased" : "error: log erase failed");
        LOGI(TAG_CLI, "log cleared from %s", origin == CLI_WEB ? "web" : "serial");
    } else if (!strcasecmp(c, "show")) {
        uint16_t lines = 0;
        if (a.argc >= 3 && !parseLogLines(a.argv[2], lines)) {
            out.printf("error: lines must be 1-%u\r\n", (unsigned)LOG_LINES_MAX_SETTING);
        } else {
            logDump(out, lines);
        }
    } else if (!strcasecmp(c, "log")) {
        if (a.argc >= 2 && !strcasecmp(a.argv[1], "clear")) {
            out.println(logClear() ? "log erased" : "error: log erase failed");
            LOGI(TAG_CLI, "log cleared from %s", origin == CLI_WEB ? "web" : "serial");
        } else {
            uint16_t lines = 0;
            if (a.argc >= 2 && !parseLogLines(a.argv[1], lines)) {
                out.printf("error: lines must be 1-%u\r\n", (unsigned)LOG_LINES_MAX_SETTING);
            } else {
                logDump(out, lines);
            }
        }
    } else if (!strcasecmp(c, "ota")) {
        out.println(healthOtaStatusText());
    } else if (!strcasecmp(c, "sys")) {
        printSys(out);
    } else if (!strcasecmp(c, "diag")) {
        diagPrint(out);
        out.printf("Matter status lock timeouts: %lu\r\n", (unsigned long)matterBridgeLockTimeouts());
    } else if (!strcasecmp(c, "reboot") || !strcasecmp(c, "restart")) {
        out.println("rebooting");
        healthScheduleReboot(1500, origin == CLI_WEB ? "reboot from web" : "reboot from serial");
    } else if (!strcasecmp(c, "recovery")) {
        if (a.argc < 2) {
            out.println(recoveryStatusText());
        } else if (!strcasecmp(a.argv[1], "normal")) {
            if (!recoveryRequestNormal()) {
                out.println("error: could not save, still in the same mode");
                return;
            }
            out.println("restarting in normal mode");
            healthScheduleReboot(1500, origin == CLI_WEB ? "leave safe mode from web" : "leave safe mode from serial");
        } else if (!strcasecmp(a.argv[1], "safe")) {
            if (!recoveryRequestSafe()) {
                out.println("error: could not save, still in the same mode");
                return;
            }
            out.println("restarting in safe mode (doors, Matter and MQTT off)");
            healthScheduleReboot(1500, origin == CLI_WEB ? "safe mode from web" : "safe mode from serial");
        } else if (!strcasecmp(a.argv[1], "erase-dump")) {
            out.println(recoveryEraseCrash() ? "crash dump erased" : "error: crash dump not erased");
        } else {
            out.println("error: recovery [normal|safe|erase-dump]");
        }
    } else if (!strcasecmp(c, "factory-reset")) {
        if (a.argc < 2 || strcmp(a.argv[1], "confirm") != 0) {
            out.println("this erases all settings (Wi-Fi too) and Matter pairing; type: factory-reset confirm");
            return;
        }
        LOGW(TAG_CLI, "factory reset from %s", origin == CLI_WEB ? "web" : "serial");
        matterBridgeDecommission();
        out.println(settingsEraseAll() ? "settings erased, rebooting" : "error: settings erase failed, rebooting");
        healthScheduleReboot(2000, "factory reset");
    } else {
        out.printf("unknown command '%s' - type help\r\n", c);
    }
}

/*
 * Serial line editor for PuTTY, Tera Term, Arduino Serial Monitor and similar:
 * - Enter may arrive as CR, LF, CR LF or CR NUL; an empty line just shows a new prompt.
 * - Backspace may be BS (0x08) or DEL (0x7F).
 * - VT100 / xterm escape sequences (arrows, Home, End, Delete, F-keys) are parsed and
 *   never inserted as text. Up / Down walk the command history.
 * - Ctrl-C drops the current line, Ctrl-U clears it, Ctrl-L redraws it, Tab is ignored.
 */
#define CLI_HISTORY 8

enum EscState : uint8_t { ESC_NONE = 0, ESC_START, ESC_CSI, ESC_SS3 };

static char s_line[CLI_LINE_MAX];
static size_t s_len;
static char s_history[CLI_HISTORY][CLI_LINE_MAX];
static uint8_t s_histCount;
static uint8_t s_histHead;      /* next slot to write */
static int s_histPos = -1;      /* -1 = editing a new line */
static EscState s_esc;
static char s_csiParam[8];
static uint8_t s_csiLen;
static bool s_lastWasCr;

static void printPrompt() { Serial.print("> "); }

static void redrawLine() {
    Serial.print("\r\x1b[K");
    printPrompt();
    Serial.write((const uint8_t *)s_line, s_len);
}

static void historyAdd(const char *line) {
    uint8_t last = (uint8_t)((s_histHead + CLI_HISTORY - 1) % CLI_HISTORY);
    if (s_histCount && strcmp(s_history[last], line) == 0) {
        return;
    }
    strlcpy(s_history[s_histHead], line, CLI_LINE_MAX);
    s_histHead = (uint8_t)((s_histHead + 1) % CLI_HISTORY);
    if (s_histCount < CLI_HISTORY) {
        s_histCount++;
    }
}

static void historyRecall(int delta) {
    if (!s_histCount) {
        return;
    }
    int pos = s_histPos + delta;
    if (pos < -1) {
        pos = -1;
    }
    if (pos >= (int)s_histCount) {
        pos = s_histCount - 1;
    }
    if (pos == s_histPos) {
        return;
    }
    s_histPos = pos;
    if (pos == -1) {
        s_len = 0;
    } else {
        uint8_t idx = (uint8_t)((s_histHead + CLI_HISTORY - 1 - pos) % CLI_HISTORY);
        strlcpy(s_line, s_history[idx], sizeof(s_line));
        s_len = strlen(s_line);
    }
    redrawLine();
}

static void submitLine() {
    Serial.print("\r\n");
    if (s_len) {
        s_line[s_len] = '\0';
        historyAdd(s_line);
        cliExecute(s_line, Serial, CLI_SERIAL);
    }
    s_len = 0;
    s_histPos = -1;
    printPrompt();
}

static void handleCsiFinal(char final) {
    switch (final) {
    case 'A': historyRecall(+1); break; /* Up */
    case 'B': historyRecall(-1); break; /* Down */
    default: break;                     /* Left/Right/Home/End/Delete/F-keys: ignored, never inserted */
    }
}

void cliSerialLoop() {
    while (Serial.available()) {
        int ch = Serial.read();
        if (ch < 0) {
            break;
        }
        bool wasCr = s_lastWasCr;
        s_lastWasCr = false;

        if (s_esc != ESC_NONE) {
            if (s_esc == ESC_START) {
                if (ch == '[') {
                    s_esc = ESC_CSI;
                    s_csiLen = 0;
                } else if (ch == 'O') {
                    s_esc = ESC_SS3;
                } else {
                    s_esc = ESC_NONE; /* lone ESC + key: drop both */
                }
            } else if (s_esc == ESC_SS3) {
                s_esc = ESC_NONE;
                handleCsiFinal((char)ch); /* PuTTY application cursor keys: ESC O A */
            } else if (ch >= 0x40 && ch <= 0x7E) {
                s_esc = ESC_NONE;
                handleCsiFinal((char)ch);
            } else if (s_csiLen < sizeof(s_csiParam) - 1) {
                s_csiParam[s_csiLen++] = (char)ch; /* parameters such as "3" in ESC [ 3 ~ */
            } else {
                s_esc = ESC_NONE;
            }
            continue;
        }

        switch (ch) {
        case 0x1B:
            s_esc = ESC_START;
            break;
        case '\r':
            s_lastWasCr = true;
            submitLine();
            break;
        case '\n':
            if (!wasCr) {
                submitLine(); /* LF-only terminals */
            }
            break;
        case 0x00:
            break; /* CR NUL from some terminals */
        case 0x08:
        case 0x7F:
            if (s_len) {
                s_len--;
                Serial.print("\b \b");
            }
            break;
        case 0x03: /* Ctrl-C */
            Serial.print("^C\r\n");
            s_len = 0;
            s_histPos = -1;
            printPrompt();
            break;
        case 0x15: /* Ctrl-U */
            s_len = 0;
            redrawLine();
            break;
        case 0x0C: /* Ctrl-L */
            Serial.print("\x1b[2J\x1b[H");
            redrawLine();
            break;
        default:
            if (ch >= 0x20 && ch < 0x7F && s_len < sizeof(s_line) - 1) {
                s_line[s_len++] = (char)ch;
                Serial.write((uint8_t)ch);
            }
            break;
        }
    }
}

/* ================================================================================================
 * Start-up and main loop
 * ================================================================================================ */
static const char *TAG_MAIN = "main";

static void onSettingChanged(SettingId id) {
    switch (id) {
    case S_LOG_LEVEL:
        logSetLevel((uint8_t)settingsGetInt(S_LOG_LEVEL));
        break;
    case S_LOG_LINES:
        logSetLines((uint16_t)settingsGetInt(S_LOG_LINES));
        break;
    case S_NTP_PRIMARY:
    case S_NTP_BACKUP:
    case S_NTP_INTERVAL:
    case S_TZ:
        timeSyncApplySettings();
        break;
    case S_MQTT_ENABLE:
    case S_MQTT_HOST:
    case S_MQTT_PORT:
    case S_MQTT_USER:
    case S_MQTT_PASS:
    case S_MQTT_TOPIC:
    case S_MQTT_DISCOVERY:
    case S_MQTT_DISC_PREFIX:
    case S_MQTT_CONTROL:
    case S_MATTER_VENDOR:
        mqttSettingChanged(id);
        break;
    case S_MATTER_FAULTS:
    case S_ALERT_OPEN_MIN:
    case S_ALERT_PARTIAL_MIN:
        /* Door task re-evaluates the faults and republishes them (matter_bridge applyFaults). */
        for (uint8_t d = 0; d < doorsCount(); d++) {
            doorsNotifyChanged(d);
        }
        break;
    case S_DEVICE_NAME:
        mqttSettingChanged(id);
        if (matterBridgeStarted()) {
            String name = settingsGetString(S_DEVICE_NAME);
            if (!Matter.setDeviceName(name.c_str())) {
                LOGI(TAG_MAIN, "device name reaches Matter after reboot");
            }
        }
        break;
    case S_D1_NAME:
    case S_D2_NAME:
        mqttSettingChanged(id);
        doorsApplySetting(id);
        break;
    default:
        doorsApplySetting(id);
        break;
    }
}

/* Bluetooth is never used on this board (ESP32 Matter has no Bluetooth commissioning and
 * CHIPoBLE is off), but the core keeps its controller and host memory reserved in BTDM
 * builds. ESP-IDF: "If you never intend to use Bluetooth in a current boot-up cycle, calling
 * esp_bt_mem_release(ESP_BT_MODE_BTDM) could release the BSS and data consumed by both Classic
 * Bluetooth and BLE stack to heap" (about 70 KB of byte-addressable RAM). Must run before
 * anything could start the controller. */
static esp_err_t s_btReleaseErr = ESP_ERR_NOT_SUPPORTED;
static size_t s_btReleasedBytes;

static void releaseBluetoothMemory() {
#if CONFIG_BT_ENABLED
    if (esp_bt_controller_get_status() != ESP_BT_CONTROLLER_STATUS_IDLE) {
        s_btReleaseErr = ESP_ERR_INVALID_STATE;
        return;
    }
    size_t before = heap_caps_get_free_size(MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL);
    s_btReleaseErr = esp_bt_mem_release(ESP_BT_MODE_BTDM);
    size_t after = heap_caps_get_free_size(MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL);
    s_btReleasedBytes = after > before ? after - before : 0;
#endif
}

static void appSetup() {
    doorsReleaseTxPins();
    releaseBluetoothMemory();
    Serial.begin(CONSOLE_BAUD);
    Serial.setDebugOutput(false);
    delay(50);
    Serial.printf("\r\n%s %s\r\n", FW_PRODUCT_NAME, FW_VERSION_STRING);

    bool logOk = logBegin();
    bool settingsOk = settingsBegin();
    logSetLevel((uint8_t)settingsGetInt(S_LOG_LEVEL));
    logSetLines((uint16_t)settingsGetInt(S_LOG_LINES));
    LOGI(TAG_MAIN, "starting %s %s, device %s", FW_PRODUCT_NAME, FW_VERSION_STRING, deviceIdHex().c_str());
    if (!logOk) {
        LOGE(TAG_MAIN, "log storage missing or unusable - check the partition scheme");
    }
    if (!settingsOk) {
        LOGE(TAG_MAIN, "settings storage unavailable, using defaults");
    }
    settingsSetChangeHook(onSettingChanged);
    recoveryBegin();
    bool safe = recoverySafeMode();
    if (safe) {
        Serial.printf("SAFE MODE: %u unstable restarts in a row. Doors, Matter and MQTT are off.\r\n"
                      "Leave: cycle the power, Restart normally on the web page, or type: recovery normal\r\n",
                      (unsigned)recoveryCount());
    }
#if CONFIG_BT_ENABLED
    if (s_btReleaseErr == ESP_OK) {
        LOGI(TAG_MAIN, "unused Bluetooth memory released (%u bytes)", (unsigned)s_btReleasedBytes);
    } else {
        LOGW(TAG_MAIN, "Bluetooth memory not released (%s)", esp_err_to_name(s_btReleaseErr));
    }
#endif

    uint8_t doors = (uint8_t)settingsGetInt(S_DOORS);
    if (!safe) {
        doorsAddListener(matterBridgeDoorChanged);
        doorsAddListener(mqttDoorChanged);
        if (!doorsBegin(doors)) {
            LOGE(TAG_MAIN, "door start-up had errors (see above)");
        }
    }

    wifiBegin();
    if (!netwatchBegin()) {
        LOGE(TAG_MAIN, "network watch did not start");
    }
    if (!webBegin()) {
        LOGE(TAG_MAIN, "web server start-up had errors");
    }

    if (wifiConfigured()) {
        uint32_t start = millis();
        while (!wifiStaConnected() && millis() - start < WIFI_BOOT_WAIT_MS) {
            delay(100);
        }
        if (!wifiStaConnected()) {
            LOGW(TAG_MAIN, "Wi-Fi not up yet, starting anyway (it keeps retrying)");
        }
        timeSyncBegin();
        if (!safe && !matterBridgeBegin(doors, settingsGetInt(S_MATTER_TYPE))) {
            LOGE(TAG_MAIN, "Matter did not start");
        }
    } else {
        LOGW(TAG_MAIN, "no Wi-Fi saved: join \"%s\" to set it up, or use: wifi set \"<ssid>\" \"<password>\"",
             wifiApSsid().c_str());
    }

    if (!safe && settingsGetBool(S_MQTT_ENABLE) && !mqttBegin()) {
        LOGE(TAG_MAIN, "MQTT did not start yet, retrying");
    }
    healthBegin();
    if (matterBridgeStarted() && matterBridgeFabricCount() == 0) {
        LOGI(TAG_MAIN, "pairing code %s", matterBridgePairingCode().c_str());
    }
    if (!wifiConfigured()) {
        Serial.printf("No Wi-Fi saved. Join \"%s\" or type: wifi set \"<ssid>\" \"<password>\"\r\n", wifiApSsid().c_str());
    }
    Serial.println("Logs are stored, not printed live: type show logs");
    Serial.println("type help for commands");
    Serial.print("> ");
}

static void appLoop() {
    cliSerialLoop();
    wifiLoop();
    matterBridgeLoop();
    mdnsAliasLoop();
    timeSyncLoop();
    if (!recoverySafeMode()) {
        mqttLoop();
    }
    recoveryLoop();
    healthLoop();
    delay(10);
}

} /* namespace garage */

void setup() {
    garage::appSetup();
}

void loop() {
    garage::appLoop();
}
