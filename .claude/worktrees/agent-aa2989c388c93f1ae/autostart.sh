#!/bin/bash

set -u

###############################################################################
# WCS AUTOSTART SCRIPT
#
# Starts:
#   1. Joystick interface
#   2. UART bridge
#   3. Camera multicast interface
#   4. WCS Control Console GUI  -> bottom monitor
#   5. Main Display GUI         -> top monitor
#
# Features:
#   - Logging
#   - Single-instance lock
#   - GUI environment export
#   - Pre-flight file checks
#   - Screen blanking disable
#   - Monitor detection from xrandr
#   - Strict top/bottom GUI placement by PID
#   - Continuous monitor enforcement
#   - GUI supervision and restart
#   - Clean shutdown handling
###############################################################################

############################
# USER CONFIGURATION
############################
USER_NAME="wcs"
HOME_DIR="/home/${USER_NAME}"

LOG_DIR="${HOME_DIR}/logs"
LOG_FILE="${LOG_DIR}/autostart.log"
LOCK_FILE="/tmp/wcs_autostart.lock"

PYTHON_BIN="${HOME_DIR}/wcs_venv/bin/python3"

# Background applications
JOY_DIR="${HOME_DIR}/APEM_JOYSTIC_Interface"
JOY_CMD="${PYTHON_BIN} joystick_interface.py"
JOY_NAME="joystick_interface"

UART_DIR="${HOME_DIR}/UART_API"
UART_CMD="./uart_panel_bridge"
UART_NAME="uart_panel_bridge"

CAM_DIR="${HOME_DIR}/OWL_MD860"
CAM_CMD="./owl_md860_mcast"
CAM_NAME="owl_md860_mcast"

# GUI applications
BOTTOM_GUI_DIR="${HOME_DIR}/wcs_control_console_v4New"
BOTTOM_GUI_CMD="${PYTHON_BIN} main.py"
BOTTOM_GUI_NAME="wcs_control_console"

TOP_GUI_DIR="${HOME_DIR}/Main_display_Spacex"
TOP_GUI_CMD="${PYTHON_BIN} main.py"
TOP_GUI_NAME="main_display"

# Startup delays
DELAY_AFTER_JOY=1
DELAY_AFTER_UART=1
DELAY_AFTER_CAM=2
DELAY_BEFORE_GUI_RESTART=2

# Window handling
WINDOW_DETECT_TIMEOUT=30
WINDOW_DETECT_INTERVAL=1
PLACEMENT_RETRY_COUNT=8
PLACEMENT_RETRY_DELAY=1
ENFORCE_INTERVAL=2

# Optional behaviour
DISABLE_SCREEN_BLANKING=1
RESTART_GUIS=1
ENABLE_TOP_GUI=0

############################
# ENVIRONMENT
############################
export HOME="${HOME_DIR}"
export USER="${USER_NAME}"
export LOGNAME="${USER_NAME}"
export DISPLAY=":0"
export XAUTHORITY="${HOME_DIR}/.Xauthority"
export PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin:${HOME_DIR}/bin"

############################
# INTERNAL STATE
############################
JOY_PID=""
UART_PID=""
CAM_PID=""

BOTTOM_GUI_SUP_PID=""
TOP_GUI_SUP_PID=""

TOP_MON_X=""
TOP_MON_Y=""
TOP_MON_W=""
TOP_MON_H=""

BOTTOM_MON_X=""
BOTTOM_MON_Y=""
BOTTOM_MON_W=""
BOTTOM_MON_H=""

############################
# FUNCTIONS
############################
timestamp() {
    date '+%Y-%m-%d %H:%M:%S'
}

log() {
    mkdir -p "${LOG_DIR}"
    echo "[$(timestamp)] $*" | tee -a "${LOG_FILE}"
}

fail() {
    log "ERROR: $*"
    exit 1
}

check_file_exists() {
    local path="$1"
    [ -e "${path}" ] || fail "Required path not found: ${path}"
}

check_executable() {
    local path="$1"
    [ -x "${path}" ] || fail "Required executable not found or not executable: ${path}"
}

check_command() {
    local cmd="$1"
    command -v "${cmd}" >/dev/null 2>&1 || fail "Required command not found: ${cmd}"
}

acquire_lock() {
    if [ -f "${LOCK_FILE}" ]; then
        local old_pid
        old_pid="$(cat "${LOCK_FILE}" 2>/dev/null || true)"
        if [ -n "${old_pid}" ] && kill -0 "${old_pid}" 2>/dev/null; then
            fail "Autostart already running with PID ${old_pid}"
        else
            log "Removing stale lock file"
            rm -f "${LOCK_FILE}"
        fi
    fi

    echo "$$" > "${LOCK_FILE}" || fail "Unable to create lock file"
    log "Lock acquired: ${LOCK_FILE}"
}

release_lock() {
    if [ -f "${LOCK_FILE}" ]; then
        rm -f "${LOCK_FILE}"
        log "Lock released"
    fi
}

disable_screen_blanking() {
    if [ "${DISABLE_SCREEN_BLANKING}" -eq 1 ]; then
        if command -v xset >/dev/null 2>&1; then
            xset s off >> "${LOG_FILE}" 2>&1 || log "Warning: xset s off failed"
            xset -dpms >> "${LOG_FILE}" 2>&1 || log "Warning: xset -dpms failed"
            xset s noblank >> "${LOG_FILE}" 2>&1 || log "Warning: xset s noblank failed"
            log "Screen blanking and DPMS disabled"
        else
            log "Warning: xset not found, skipping display power settings"
        fi
    fi
}

start_background_process() {
    local name="$1"
    local workdir="$2"
    local cmd="$3"

    log "Starting ${name}"
    cd "${workdir}" || fail "Cannot cd to ${workdir}"

    bash -c "${cmd}" >> "${LOG_FILE}" 2>&1 &
    local pid=$!

    sleep 1
    if kill -0 "${pid}" 2>/dev/null; then
        log "${name} started with PID ${pid}"
        echo "${pid}"
    else
        fail "${name} failed to stay running"
    fi
}

stop_pid_if_running() {
    local pid="$1"
    local name="$2"

    if [ -n "${pid}" ] && kill -0 "${pid}" 2>/dev/null; then
        log "Stopping ${name} PID ${pid}"
        kill "${pid}" 2>/dev/null || true

        for _ in 1 2 3 4 5; do
            if kill -0 "${pid}" 2>/dev/null; then
                sleep 1
            else
                log "${name} stopped"
                return
            fi
        done

        log "${name} did not stop gracefully, sending SIGKILL"
        kill -9 "${pid}" 2>/dev/null || true
    fi
}

wait_for_x() {
    local timeout=20
    local elapsed=0

    while [ "${elapsed}" -lt "${timeout}" ]; do
        if xset q >/dev/null 2>&1; then
            log "X display is available"
            return 0
        fi
        sleep 1
        elapsed=$((elapsed + 1))
    done

    fail "X display did not become ready"
}

detect_monitors() {
    log "Detecting monitors via xrandr"

    local monitor_lines
    monitor_lines="$(xrandr --listmonitors 2>/dev/null | tail -n +2)"

    [ -n "${monitor_lines}" ] || fail "No monitors found from xrandr --listmonitors"

    local count
    count="$(echo "${monitor_lines}" | wc -l | tr -d ' ')"

    if [ "${count}" -lt 2 ]; then
        fail "Expected at least 2 monitors, found ${count}"
    fi

    if [ "${count}" -gt 2 ]; then
        log "Warning: More than 2 monitors detected. Using top-most and bottom-most only."
    fi

    local parsed
    parsed="$(echo "${monitor_lines}" | sed -E 's/.* ([0-9]+)\/[0-9]+x([0-9]+)\/[0-9]+\+([0-9]+)\+([0-9]+).*/\1 \2 \3 \4/')"

    local top_line
    local bottom_line

    top_line="$(echo "${parsed}" | sort -k4,4n | head -n 1)"
    bottom_line="$(echo "${parsed}" | sort -k4,4n | tail -n 1)"

    read -r TOP_MON_W TOP_MON_H TOP_MON_X TOP_MON_Y <<< "${top_line}"
    read -r BOTTOM_MON_W BOTTOM_MON_H BOTTOM_MON_X BOTTOM_MON_Y <<< "${bottom_line}"

    [ -n "${TOP_MON_W}" ] || fail "Failed to parse top monitor geometry"
    [ -n "${BOTTOM_MON_W}" ] || fail "Failed to parse bottom monitor geometry"

    if [ "${TOP_MON_Y}" -eq "${BOTTOM_MON_Y}" ]; then
        fail "Monitors do not appear vertically stacked. Refusing to continue."
    fi

    log "Top monitor    : x=${TOP_MON_X} y=${TOP_MON_Y} w=${TOP_MON_W} h=${TOP_MON_H}"
    log "Bottom monitor : x=${BOTTOM_MON_X} y=${BOTTOM_MON_Y} w=${BOTTOM_MON_W} h=${BOTTOM_MON_H}"
}

wait_for_window_by_pid() {
    local pid="$1"
    local app_name="$2"
    local timeout="${3:-$WINDOW_DETECT_TIMEOUT}"

    local elapsed=0
    while [ "${elapsed}" -lt "${timeout}" ]; do
        local win_id
        win_id="$(wmctrl -lp 2>/dev/null | awk -v target_pid="${pid}" '$3 == target_pid {print $1; exit}')"

        if [ -n "${win_id}" ]; then
            log "Window for ${app_name} found: ${win_id} (PID ${pid})"
            echo "${win_id}"
            return 0
        fi

        sleep "${WINDOW_DETECT_INTERVAL}"
        elapsed=$((elapsed + WINDOW_DETECT_INTERVAL))
    done

    log "Warning: window not found for ${app_name} PID ${pid} within ${timeout}s"
    return 1
}

place_window_on_monitor() {
    local pid="$1"
    local app_name="$2"
    local mon_x="$3"
    local mon_y="$4"
    local mon_w="$5"
    local mon_h="$6"

    local attempt
    for attempt in $(seq 1 "${PLACEMENT_RETRY_COUNT}"); do
        local win_id
        win_id="$(wait_for_window_by_pid "${pid}" "${app_name}" 5 || true)"

        if [ -n "${win_id}" ]; then
            log "Placing ${app_name} on monitor geometry ${mon_x},${mon_y} ${mon_w}x${mon_h}"

            wmctrl -ir "${win_id}" -b remove,maximized_vert,maximized_horz,fullscreen >> "${LOG_FILE}" 2>&1 || true
            sleep 0.5

            wmctrl -ir "${win_id}" -t 0 >> "${LOG_FILE}" 2>&1 || true
            sleep 0.3

            wmctrl -ir "${win_id}" -e "0,${mon_x},${mon_y},${mon_w},${mon_h}" >> "${LOG_FILE}" 2>&1 || true
            sleep 0.5

            xdotool windowmove "${win_id}" "${mon_x}" "${mon_y}" >> "${LOG_FILE}" 2>&1 || true
            xdotool windowsize "${win_id}" "${mon_w}" "${mon_h}" >> "${LOG_FILE}" 2>&1 || true
            sleep 0.5

            xdotool windowraise "${win_id}" >> "${LOG_FILE}" 2>&1 || true
            sleep 0.3

            wmctrl -ir "${win_id}" -b remove,maximized_vert,maximized_horz,fullscreen >> "${LOG_FILE}" 2>&1 || true
            wmctrl -ir "${win_id}" -e "0,${mon_x},${mon_y},${mon_w},${mon_h}" >> "${LOG_FILE}" 2>&1 || true
            xdotool windowmove "${win_id}" "${mon_x}" "${mon_y}" >> "${LOG_FILE}" 2>&1 || true
            xdotool windowsize "${win_id}" "${mon_w}" "${mon_h}" >> "${LOG_FILE}" 2>&1 || true
            sleep 0.5

            log "${app_name} placed on required monitor"
            return 0
        fi

        log "Placement retry ${attempt}/${PLACEMENT_RETRY_COUNT} for ${app_name}"
        sleep "${PLACEMENT_RETRY_DELAY}"
    done

    log "Warning: Could not place ${app_name} on target monitor"
    return 1
}

enforce_window_monitor() {
    local pid="$1"
    local app_name="$2"
    local mon_x="$3"
    local mon_y="$4"
    local mon_w="$5"
    local mon_h="$6"

    while kill -0 "${pid}" 2>/dev/null; do
        local win_id
        win_id="$(wmctrl -lp 2>/dev/null | awk -v target_pid="${pid}" '$3 == target_pid {print $1; exit}')"

        if [ -n "${win_id}" ]; then
            local geom
            geom="$(xwininfo -id "${win_id}" 2>/dev/null | awk '
                /Absolute upper-left X:/ {x=$4}
                /Absolute upper-left Y:/ {y=$4}
                /Width:/ {w=$2}
                /Height:/ {h=$2}
                END {print x, y, w, h}
            ')"

            read -r cur_x cur_y cur_w cur_h <<< "${geom}"

            if [ "${cur_x:-99999}" != "${mon_x}" ] || [ "${cur_y:-99999}" != "${mon_y}" ]; then
                log "Re-aligning ${app_name} to required monitor"
                wmctrl -ir "${win_id}" -b remove,maximized_vert,maximized_horz,fullscreen >> "${LOG_FILE}" 2>&1 || true
                wmctrl -ir "${win_id}" -e "0,${mon_x},${mon_y},${mon_w},${mon_h}" >> "${LOG_FILE}" 2>&1 || true
                xdotool windowmove "${win_id}" "${mon_x}" "${mon_y}" >> "${LOG_FILE}" 2>&1 || true
                xdotool windowsize "${win_id}" "${mon_w}" "${mon_h}" >> "${LOG_FILE}" 2>&1 || true
            fi
        fi

        sleep "${ENFORCE_INTERVAL}"
    done
}

gui_supervisor() {
    local app_name="$1"
    local workdir="$2"
    local cmd="$3"
    local target_mon_x="$4"
    local target_mon_y="$5"
    local target_mon_w="$6"
    local target_mon_h="$7"

    cd "${workdir}" || fail "Cannot cd to ${workdir}"

    while true; do
        log "Launching ${app_name}"
        bash -c "${cmd}" >> "${LOG_FILE}" 2>&1 &
        local child_pid=$!

        sleep 1
        if ! kill -0 "${child_pid}" 2>/dev/null; then
            log "Warning: ${app_name} exited immediately after launch"
        else
            log "${app_name} running with PID ${child_pid}"
            place_window_on_monitor "${child_pid}" "${app_name}" "${target_mon_x}" "${target_mon_y}" "${target_mon_w}" "${target_mon_h}" || true
            enforce_window_monitor "${child_pid}" "${app_name}" "${target_mon_x}" "${target_mon_y}" "${target_mon_w}" "${target_mon_h}" >> "${LOG_FILE}" 2>&1 &
        fi

        wait "${child_pid}"
        local exit_code=$?
        log "${app_name} exited with code ${exit_code}"

        if [ "${RESTART_GUIS}" -ne 1 ]; then
            log "GUI restart disabled. Supervisor for ${app_name} exiting."
            break
        fi

        log "Restarting ${app_name} in ${DELAY_BEFORE_GUI_RESTART} seconds"
        sleep "${DELAY_BEFORE_GUI_RESTART}"
    done
}

cleanup() {
    log "Cleanup initiated"

    stop_pid_if_running "${TOP_GUI_SUP_PID}" "top_gui_supervisor"
    stop_pid_if_running "${BOTTOM_GUI_SUP_PID}" "bottom_gui_supervisor"
    stop_pid_if_running "${CAM_PID}" "${CAM_NAME}"
    stop_pid_if_running "${UART_PID}" "${UART_NAME}"
    stop_pid_if_running "${JOY_PID}" "${JOY_NAME}"

    release_lock
    log "Cleanup complete"
}

############################
# TRAPS
############################
trap cleanup EXIT
trap 'log "Received SIGINT"; exit 1' INT
trap 'log "Received SIGTERM"; exit 1' TERM

############################
# PRECHECKS
############################
mkdir -p "${LOG_DIR}" || fail "Cannot create log directory"
touch "${LOG_FILE}" || fail "Cannot write log file"

log "============================================================"
log "WCS autostart begin"
log "User: ${USER_NAME}"
log "Home: ${HOME_DIR}"
log "Display: ${DISPLAY}"
log "Xauthority: ${XAUTHORITY}"

acquire_lock

check_command xrandr
check_command wmctrl
check_command xdotool
check_command xset
check_command xwininfo

check_executable "${PYTHON_BIN}"

check_file_exists "${JOY_DIR}/joystick_interface.py"

check_file_exists "${UART_DIR}"
check_executable "${UART_DIR}/uart_panel_bridge"

check_file_exists "${CAM_DIR}"
check_executable "${CAM_DIR}/owl_md860_mcast"

check_file_exists "${BOTTOM_GUI_DIR}/main.py"
if [ "${ENABLE_TOP_GUI}" -eq 1 ]; then
    check_file_exists "${TOP_GUI_DIR}/main.py"
fi

check_file_exists "${XAUTHORITY}"

wait_for_x
disable_screen_blanking
detect_monitors

############################
# START BACKGROUND SERVICES
############################
JOY_PID="$(start_background_process "${JOY_NAME}" "${JOY_DIR}" "${JOY_CMD}")"
sleep "${DELAY_AFTER_JOY}"

UART_PID="$(start_background_process "${UART_NAME}" "${UART_DIR}" "${UART_CMD}")"
sleep "${DELAY_AFTER_UART}"

CAM_PID="$(start_background_process "${CAM_NAME}" "${CAM_DIR}" "${CAM_CMD}")"
sleep "${DELAY_AFTER_CAM}"

############################
# START GUI SUPERVISORS
############################
log "Starting bottom GUI supervisor for ${BOTTOM_GUI_NAME}"
gui_supervisor \
    "${BOTTOM_GUI_NAME}" \
    "${BOTTOM_GUI_DIR}" \
    "${BOTTOM_GUI_CMD}" \
    "${BOTTOM_MON_X}" \
    "${BOTTOM_MON_Y}" \
    "${BOTTOM_MON_W}" \
    "${BOTTOM_MON_H}" >> "${LOG_FILE}" 2>&1 &
BOTTOM_GUI_SUP_PID=$!

sleep 1
if kill -0 "${BOTTOM_GUI_SUP_PID}" 2>/dev/null; then
    log "Bottom GUI supervisor started with PID ${BOTTOM_GUI_SUP_PID}"
else
    fail "Bottom GUI supervisor failed to start"
fi

if [ "${ENABLE_TOP_GUI}" -eq 1 ]; then
    log "Starting top GUI supervisor for ${TOP_GUI_NAME}"
    gui_supervisor \
        "${TOP_GUI_NAME}" \
        "${TOP_GUI_DIR}" \
        "${TOP_GUI_CMD}" \
        "${TOP_MON_X}" \
        "${TOP_MON_Y}" \
        "${TOP_MON_W}" \
        "${TOP_MON_H}" >> "${LOG_FILE}" 2>&1 &
    TOP_GUI_SUP_PID=$!

    sleep 1
    if kill -0 "${TOP_GUI_SUP_PID}" 2>/dev/null; then
        log "Top GUI supervisor started with PID ${TOP_GUI_SUP_PID}"
    else
        fail "Top GUI supervisor failed to start"
    fi
else
    log "Top GUI autostart disabled; skipping ${TOP_GUI_NAME}"
fi

log "All startup tasks launched successfully"
log "wcs_control_console is pinned to bottom monitor"
if [ "${ENABLE_TOP_GUI}" -eq 1 ]; then
    log "Main_display_Spacex is pinned to top monitor"
fi

############################
# KEEP SCRIPT ALIVE
############################
if [ "${ENABLE_TOP_GUI}" -eq 1 ]; then
    wait "${BOTTOM_GUI_SUP_PID}" "${TOP_GUI_SUP_PID}"
else
    wait "${BOTTOM_GUI_SUP_PID}"
fi
