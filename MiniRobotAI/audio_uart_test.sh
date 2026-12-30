#!/bin/bash
# Audio + UART stress test without the robot stack: capture, repeated playback and serial TX, with stall detection
# Usage: bash audio_uart_test.sh [rate_hz] [tone_s]   (default: 48000 5)   Stop: Ctrl+C

RATE=${1:-48000}   # playback sample rate
ON=${2:-5}         # tone length per round, s
OFF=3              # pause between tones, s
PORT=/dev/ttyAMA0
LOG=~/audio_uart_test.log
PCM_P=/proc/asound/card0/pcm0p/sub0/status
PCM_C=/proc/asound/card0/pcm0c/sub0/status

sudo -v || exit 1  # the UART counters need root
[ -w "$PORT" ] || { echo "$PORT is not writable for $USER"; exit 1; }

pids=()
cleanup() { kill "${pids[@]}" 2>/dev/null; echo; echo "Stopped. Log: $LOG"; exit 0; }
trap cleanup INT TERM

sudo stty -F "$PORT" 115200 raw -echo  # same settings as the bridge

arecord -q -D default -f S16_LE -r 16000 -c 1 /dev/null &  # capture, like the ASR
pids+=($!)
( while true; do timeout "$ON" speaker-test -D default -r "$RATE" -c 1 -t sine -f 440 >/dev/null 2>&1; sleep "$OFF"; done ) &  # playback rounds, like the TTS
pids+=($!)
( exec 3>"$PORT"; while true; do echo '{"cmd":"x"}' >&3; sleep 0.05; done ) &  # serial TX, like the bridge
pids+=($!)

hwptr() { grep -s hw_ptr "$1" | awk '{print $3}'; }
start=$(date +%s)
echo "Test started $(date '+%F %T'): rate $RATE Hz, tone $ON s, pause $OFF s" | tee -a "$LOG"
prev_tx=""; prev_p=""; prev_c=""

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
  [ -n "$flags" ] && echo "$line" >> "$LOG"
  prev_tx=$tx; prev_p=$p; prev_c=$c
done
