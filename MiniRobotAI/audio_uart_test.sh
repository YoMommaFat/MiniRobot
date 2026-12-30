#!/bin/bash
# Audio + UART stress test without the robot stack: capture, repeated playback and serial TX, with stall detection
# Usage: bash audio_uart_test.sh [rate_hz] [tone_s] [serial_mode]   (default: 48000 5 hold)   Stop: Ctrl+C
# serial_mode: hold = port opened once (like the bridge), reopen = opened and closed for every message,
#              sudotee = a new sudo + tee process for every message (like the first manual test)

RATE=${1:-48000}   # playback sample rate
ON=${2:-5}         # tone length per round, s
MODE=${3:-hold}    # serial TX mode
OFF=3              # pause between tones, s
PORT=/dev/ttyAMA0
MSG='{"cmd":"x"}'  # valid JSON, unknown command: the firmware flashes LED2 and drops it
LOG=~/audio_uart_test.log
PCM_P=/proc/asound/card0/pcm0p/sub0
PCM_C=/proc/asound/card0/pcm0c/sub0

case "$MODE" in hold|reopen|sudotee) ;; *) echo "serial_mode must be hold, reopen or sudotee"; exit 1 ;; esac
sudo -v || exit 1  # the UART counters and dmesg need root
[ -w "$PORT" ] || { echo "$PORT is not writable for $USER"; exit 1; }

pids=()
cleanup() { kill "${pids[@]}" 2>/dev/null; echo; echo "Stopped. Log: $LOG"; exit 0; }
trap cleanup INT TERM

sudo stty -F "$PORT" 115200 raw -echo  # same settings as the bridge

arecord -q -D default -f S16_LE -r 16000 -c 1 /dev/null &  # capture, like the ASR
pids+=($!)
( while true; do timeout "$ON" speaker-test -D default -r "$RATE" -c 1 -t sine -f 440 >/dev/null 2>&1; sleep "$OFF"; done ) &  # playback rounds, like the TTS
pids+=($!)
case "$MODE" in  # serial TX, 20 messages per second
  hold)    ( exec 3>"$PORT"; while true; do echo "$MSG" >&3; sleep 0.05; done ) & ;;
  reopen)  ( while true; do echo "$MSG" > "$PORT"; sleep 0.05; done ) & ;;
  sudotee) ( while true; do echo "$MSG" | sudo -n tee "$PORT" >/dev/null; sleep 0.05; done ) & ;;
esac
pids+=($!)

hwptr() { grep -s hw_ptr "$1/status" | awk '{print $3}'; }

# Snapshot of the audio and UART state at the first stall
dump() {
  {
    echo "--- diagnostics $(date '+%F %T') ---"
    for d in "$PCM_P" "$PCM_C"; do echo "[$d]"; cat "$d/status" "$d/hw_params" 2>/dev/null; done
    sudo -n cat /proc/tty/driver/ttyAMA
    pgrep -a -f "speaker-test|arecord|aplay"
    sudo -n dmesg | tail -20
    echo "--- end ---"
  } >> "$LOG" 2>&1
}

start=$(date +%s)
echo "Test started $(date '+%F %T'): rate $RATE Hz, tone $ON s, pause $OFF s, serial $MODE" | tee -a "$LOG"
prev_tx=""; prev_p=""; prev_c=""; dumped=0

while true; do
  sleep 2
  tx=$(sudo -n grep -o "tx:[0-9]*" /proc/tty/driver/ttyAMA | head -1 | cut -d: -f2)
  p=$(hwptr "$PCM_P"); c=$(hwptr "$PCM_C")
  flags=""
  [ -n "$prev_tx" ] && [ "$tx" = "$prev_tx" ] && flags+=" UART-TX-STALL"
  [ -n "$p" ] && [ "$p" = "$prev_p" ] && flags+=" PLAYBACK-STALL"
  [ -n "$c" ] && [ "$c" = "$prev_c" ] && flags+=" CAPTURE-STALL"
  line="$(date +%T) +$(( $(date +%s) - start ))s  tx:$tx  play:${p:--}  capt:${c:--}$flags"
  echo "$line"
  if [ -n "$flags" ]; then
    echo "$line" >> "$LOG"
    [ "$dumped" = 0 ] && { dump; dumped=1; echo "Diagnostics saved to $LOG"; }
  fi
  prev_tx=$tx; prev_p=$p; prev_c=$c
done
