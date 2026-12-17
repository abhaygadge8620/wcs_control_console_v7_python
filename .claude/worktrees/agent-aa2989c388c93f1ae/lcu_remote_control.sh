#!/bin/bash

set -u

LCU_USER="lcu"
LCU_IP="169.254.214.171"
SSH_OPTS="-o ConnectTimeout=5"

ACTION="${1:-}"

remote_exec() {
    ssh ${SSH_OPTS} "${LCU_USER}@${LCU_IP}" "$1"
}

sync_lcu_time_to_local() {
    # Push this machine's current time to the LCU.
    # Epoch time is used so the remote clock is set to the same instant,
    # independent of timezone display settings.
    LOCAL_EPOCH="$(date +%s)"
    LOCAL_TIME="$(date '+%Y-%m-%d %H:%M:%S %Z')"

    echo "Local WCS time : ${LOCAL_TIME}"
    echo "Syncing LCU time to local WCS time..."

    # Stop automatic NTP correction, set the system clock, then write it to RTC.
    # If hwclock is unavailable, the system clock is still updated successfully.
    remote_exec "sudo -n /usr/bin/timedatectl set-ntp false 2>/dev/null || true; sudo -n /bin/date -s '@${LOCAL_EPOCH}'; sudo -n /sbin/hwclock -w 2>/dev/null || sudo -n /usr/sbin/hwclock -w 2>/dev/null || true; /bin/date '+Remote LCU time: %Y-%m-%d %H:%M:%S %Z'"
}

case "$ACTION" in

    sync-time)
        sync_lcu_time_to_local
        ;;

    restart-lcu)
        echo "Commanding LCU to reboot..."
        remote_exec "sudo -n /sbin/reboot"
        ;;

    shutdown-lcu)
        echo "Commanding LCU to shut down..."
        remote_exec "sudo -n /sbin/shutdown -h now"
        ;;

    restart-drive)
        echo "Restarting LCU drive control service..."
        remote_exec "sudo -n /bin/systemctl restart lcu-drive.service"
        ;;

    stop-drive)
        echo "Stopping LCU drive control service..."
        remote_exec "sudo -n /bin/systemctl stop lcu-drive.service"
        ;;

    start-drive)
        echo "Starting LCU drive control service..."
        remote_exec "sudo -n /bin/systemctl start lcu-drive.service"
        ;;

    status-drive)
        remote_exec "systemctl status lcu-drive.service --no-pager"
        ;;

    *)
        echo "Usage:"
        echo "  $0 sync-time"
        echo "  $0 restart-lcu"
        echo "  $0 shutdown-lcu"
        echo "  $0 restart-drive"
        echo "  $0 stop-drive"
        echo "  $0 start-drive"
        echo "  $0 status-drive"
        exit 1
        ;;

esac
