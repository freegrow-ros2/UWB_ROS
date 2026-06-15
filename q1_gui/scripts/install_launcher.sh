#!/usr/bin/env bash
# Q1 Mission Control 데스크톱 아이콘(런처)을 설치한다.
# GUI 안의 "데스크톱 아이콘 설치" 버튼과 동일한 일을 터미널에서 한 번 수행.
#
# 사용:
#   source /opt/ros/humble/setup.bash
#   source <ws>/install/setup.bash
#   ros2 run q1_gui ... 가 가능한 상태에서:
#   bash $(ros2 pkg prefix q1_gui)/share/q1_gui/scripts/install_launcher.sh
set -euo pipefail

ROS_SETUP="$(ls -1 /opt/ros/*/setup.bash 2>/dev/null | sort -r | head -n1 || true)"
if [ -z "${ROS_SETUP}" ]; then
  echo "ERROR: /opt/ros/*/setup.bash 를 찾을 수 없습니다." >&2
  exit 1
fi

# 워크스페이스 setup.bash — q1_gui 설치 prefix 기준 추정
PREFIX="$(ros2 pkg prefix q1_gui 2>/dev/null || true)"
WS_SETUP=""
for c in "${PREFIX}/setup.bash" "$(dirname "${PREFIX}")/setup.bash"; do
  [ -f "$c" ] && WS_SETUP="$c" && break
done
if [ -z "${WS_SETUP}" ]; then
  echo "ERROR: 워크스페이스 setup.bash 를 찾을 수 없습니다 (PREFIX=${PREFIX})." >&2
  exit 1
fi

SHARE="$(ros2 pkg prefix q1_gui)/share/q1_gui"
ICON_SRC="${SHARE}/icons/q1_mission_control.svg"

BIN_DIR="${HOME}/.local/bin"
APP_DIR="${HOME}/.local/share/applications"
ICON_DIR="${HOME}/.local/share/icons"
mkdir -p "${BIN_DIR}" "${APP_DIR}" "${ICON_DIR}"

LAUNCHER="${BIN_DIR}/q1_mission_control"
cat > "${LAUNCHER}" <<EOF
#!/usr/bin/env bash
# Q1 Mission Control 런처 (자동 생성).
source "${ROS_SETUP}"
source "${WS_SETUP}"
exec ros2 launch q1_gui mission_control.launch.py "\$@"
EOF
chmod 755 "${LAUNCHER}"

ICON_DST="utilities-terminal"
if [ -f "${ICON_SRC}" ]; then
  cp -f "${ICON_SRC}" "${ICON_DIR}/q1_mission_control.svg"
  ICON_DST="${ICON_DIR}/q1_mission_control.svg"
fi

cat > "${APP_DIR}/q1_mission_control.desktop" <<EOF
[Desktop Entry]
Type=Application
Version=1.0
Name=Q1 Mission Control
Name[ko]=Q1 미션 컨트롤
Comment=UWB 드론/군집 통합 운용 (실기/Gazebo/Isaac)
Exec=${LAUNCHER}
Icon=${ICON_DST}
Terminal=false
Categories=Science;Utility;
EOF
chmod 755 "${APP_DIR}/q1_mission_control.desktop"

update-desktop-database "${APP_DIR}" >/dev/null 2>&1 || true

echo "설치 완료:"
echo "  런처   : ${LAUNCHER}"
echo "  앱 항목: ${APP_DIR}/q1_mission_control.desktop"
echo "앱 메뉴에서 'Q1 Mission Control' 을 검색해 실행하세요."
