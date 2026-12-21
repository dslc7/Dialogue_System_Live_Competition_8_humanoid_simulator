#!/bin/bash
# 機体側サービス一括起動 (venue_up.sh が scp して実行; 単体でも可)。
# ★ pgrep 判定と起動コマンドを ssh の 1 コマンド串に同居させると、
#   pgrep が自分の bash の cmdline (平文の……py) に自己一致して起動を
#   飛ばす罠がある。ファイルにすれば cmdline は "bash 本script" だけ。
cd ~/g1_onboard || exit 1
# 導航: 「居るが定位OKが無い/ログが無い」= 壊れた古い個体 → 殺して張り直す
if pgrep -f "[g]1_official_nav" >/dev/null && ! grep -q "定位OK" /tmp/onav.log 2>/dev/null; then
  pkill -9 -f "[g]1_official_nav"; sleep 1
fi
if ! pgrep -f "[g]1_official_nav" >/dev/null; then
  rm -f /tmp/onav.log
  { setsid nohup python3 g1_official_nav.py --gt-url tcp://127.0.0.1:5561 >/tmp/onav.log 2>&1 < /dev/null & }
fi
if ! pgrep -f "[g]1_gesture_server" >/dev/null; then
  { setsid nohup bash run_gesture.sh --iface eth0 >/tmp/gest_run.log 2>&1 < /dev/null & }
fi
if ! pgrep -f "[g]1_speaker" >/dev/null; then
  { setsid nohup bash run_speaker.sh >/tmp/spk_run.log 2>&1 < /dev/null & }
fi
if ! pgrep -f "[g]1_cam_stream" >/dev/null; then
  { setsid nohup python3 g1_cam_stream.py >/tmp/cam.log 2>&1 < /dev/null & }
fi
if ! pgrep -f "[g]1_joint_monitor" >/dev/null; then
  { setsid nohup python3 g1_joint_monitor.py eth0 >/tmp/jmon.log 2>&1 < /dev/null & }
fi
exit 0
