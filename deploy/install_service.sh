#!/usr/bin/env bash
#
# deploy/install_service.sh
# systemd 서비스 등록 — 실행 위치와 사용자를 자동으로 채운다.
#
# 사용 (프로젝트 루트에서):
#     cd ~/failsafe
#     sudo bash deploy/install_service.sh
#
# 손으로 유닛 파일을 고치지 않는 이유: WorkingDirectory 와 User 를 잘못 넣는
# 것이 이 배포에서 가장 흔한 실수다. 상대경로 때문에 WorkingDirectory 가
# 틀리면 로그 파일 열기부터 실패한다.

set -euo pipefail

SERVICE_NAME="failsafe"
UNIT_PATH="/etc/systemd/system/${SERVICE_NAME}.service"

# ── 프로젝트 루트 판정 (이 스크립트의 상위 디렉터리) ──────────────
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKDIR="$(dirname "$SCRIPT_DIR")"
TEMPLATE="$SCRIPT_DIR/failsafe.service.template"

echo "프로젝트 경로 : $WORKDIR"

# ── 필수 파일 확인 ────────────────────────────────────────────────
for f in "$WORKDIR/main.py" "$TEMPLATE"; do
  [ -f "$f" ] || { echo "오류: $f 없음" >&2; exit 1; }
done

if [ ! -f "$WORKDIR/config.json" ]; then
  echo "오류: config.json 이 없습니다." >&2
  echo "      cp config.template.json config.json 후 url·token 을 채우십시오." >&2
  echo "      (이 파일이 없어도 프로그램은 죽지 않지만 InfluxDB 전송이 안 됩니다)" >&2
  exit 1
fi

# ── 실행 사용자 결정 ─────────────────────────────────────────────
# sudo 로 실행되므로 $USER 는 root 다. 실제 소유자를 쓴다.
RUN_USER="${SUDO_USER:-$(stat -c '%U' "$WORKDIR/main.py")}"
if [ "$RUN_USER" = "root" ]; then
  echo "경고: 실행 사용자가 root 로 잡혔습니다. 일반 사용자로 돌리는 것을 권합니다." >&2
fi
echo "실행 사용자   : $RUN_USER"

# ── dialout 그룹 확인 (시리얼 권한) ──────────────────────────────
if id -nG "$RUN_USER" | tr ' ' '\n' | grep -qx dialout; then
  echo "dialout 그룹  : 포함됨"
else
  echo "dialout 그룹  : 미포함 — 추가합니다"
  usermod -aG dialout "$RUN_USER"
  echo "                (서비스는 Group=dialout 로 돌므로 즉시 반영됩니다."
  echo "                 대화형 실행 시에는 재로그인이 필요합니다)"
fi

# ── Python 경로 ──────────────────────────────────────────────────
PY="$(command -v python3 || true)"
[ -n "$PY" ] || { echo "오류: python3 없음" >&2; exit 1; }
echo "python3       : $PY"

# ── 유닛 생성 ────────────────────────────────────────────────────
TMP="$(mktemp)"
sed -e "s|__WORKDIR__|$WORKDIR|g" \
    -e "s|__USER__|$RUN_USER|g" \
    -e "s|/usr/bin/python3|$PY|g" \
    "$TEMPLATE" > "$TMP"

install -m 644 "$TMP" "$UNIT_PATH"
rm -f "$TMP"
echo "유닛 설치     : $UNIT_PATH"

# ── 등록 ─────────────────────────────────────────────────────────
systemctl daemon-reload
systemctl enable "$SERVICE_NAME"
echo
echo "등록 완료. 이제 아래로 제어합니다."
echo
echo "  시작    : sudo systemctl start  $SERVICE_NAME"
echo "  중지    : sudo systemctl stop   $SERVICE_NAME"
echo "  상태    : systemctl status      $SERVICE_NAME"
echo "  로그    : journalctl -u $SERVICE_NAME -f"
echo "  자동시작 해제 : sudo systemctl disable $SERVICE_NAME"
echo
echo "먼저 환경 점검을 권합니다:"
echo "  cd $WORKDIR && python3 deploy/preflight_check.py"
