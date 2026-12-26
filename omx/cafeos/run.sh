#!/usr/bin/env bash
# ./omx cafeos <command>. Runs on this PC (host ROS 2 Jazzy), not in the robot container: the arm keeps Zenoh and its own
# domain in there, CafeOS is talked to with the ROS 2 default (Fast DDS) out here. See README.md.
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="${CAFE_WS:-$HOME/cafe_ws}"                  # where the shared packages are built
URL="https://github.com/cafeOS-robotics/cafe_interfaces.git"
TESTED="ea05274"                                # the state of the shared repository this node was tested with
TEAM_DOMAIN=67                                  # agreed with CafeOS (2026-12-26): Fast DDS, this number. Only here
ALONE_DOMAIN=57                                 # without CAFE_NET: never the team's, real robots listen there
die() { printf '%s\n' "$*" >&2; exit 1; }

usage() {
    cat <<EOF
사용법: ./omx cafeos <명령>
  setup            공용 저장소 cafe_interfaces 를 $WS 에 받아 빌드한다 (처음 한 번)
  start [옵션]     CafeOS 연결 노드를 켠다. 기본은 가짜 팔(아무것도 안 움직임)
                   --real (실제 팔. 확인 문구를 입력해야 켜진다)  --set <세트>
  status           상태와 남은 얼음
  ice <더미> [단]  얼음을 새로 채웠다고 알린다. 예: ice 3 2 = 2단 더미 3개
  reset            오류를 푼다. 컵과 팔을 사람이 확인한 뒤에만
  ready            팔을 대기 자세로 비킨다 (실제 팔이면 팔이 움직인다)
  env <명령...>    같은 ROS 설정으로 다른 명령을 실행한다. 예: env ros2 topic echo /cafe/omx/status
  test             시험 (팔 없이)
환경 변수: CAFE_NET=1 (다른 PC 의 CafeOS 와 잇는다. 없으면 이 PC 안에서만)
           CAFE_DOMAIN_ID (꼭 다른 도메인 번호를 써야 할 때만. 없으면 팀과 $TEAM_DOMAIN, 혼자 $ALONE_DOMAIN)
           CAFE_WS (빌드 폴더)
셸의 ROS_DOMAIN_ID 는 쓰지 않는다. test 는 CAFE_NET 과 CAFE_DOMAIN_ID 도 무시하고 늘 혼자 돈다.
EOF
}

# The shell's ROS_DOMAIN_ID is ignored on purpose: ~/.bashrc sets another project's number.
choose_domain() {
    if [ "${CAFE_NET:-0}" = 1 ]; then DOMAIN="${CAFE_DOMAIN_ID:-$TEAM_DOMAIN}" REACH=SUBNET
    else DOMAIN="${CAFE_DOMAIN_ID:-$ALONE_DOMAIN}" REACH=LOCALHOST; fi
    [[ "$DOMAIN" =~ ^(0|[1-9][0-9]{0,2})$ ]] && [ "$DOMAIN" -le 101 ] || die "CAFE_DOMAIN_ID 는 0~101 의 숫자여야 합니다: $DOMAIN"
    [ "$REACH" = SUBNET ] || [ "$DOMAIN" != "$TEAM_DOMAIN" ] ||
        die "$TEAM_DOMAIN 은 팀이 쓰는 번호라 혼자 시험할 때는 쓰지 않습니다. 팀과 이으려면 CAFE_NET=1 을 붙이세요."
}

show_domain() {
    echo "ROS_DOMAIN_ID $ROS_DOMAIN_ID, $RMW_IMPLEMENTATION, $([ "$REACH" = SUBNET ] && echo '네트워크 전체(CAFE_NET=1)' || echo '이 PC 안에서만')"
}

ros_env() {
    choose_domain
    [ -f /opt/ros/jazzy/setup.bash ] || die "이 PC 에 ROS 2 Jazzy 가 없습니다(/opt/ros/jazzy)."
    [ -f "$WS/install/setup.bash" ] || die "공용 패키지가 없습니다: $WS. ./omx cafeos setup 을 먼저 하세요."
    set +u
    # shellcheck disable=SC1091
    source /opt/ros/jazzy/setup.bash
    # shellcheck disable=SC1091
    source "$WS/install/setup.bash"
    set -u
    export RMW_IMPLEMENTATION="${CAFE_RMW:-rmw_fastrtps_cpp}" ROS_DOMAIN_ID="$DOMAIN" ROS_AUTOMATIC_DISCOVERY_RANGE="$REACH"
    unset ROS_LOCALHOST_ONLY
}

cmd="${1:-}"; [ "$#" = 0 ] || shift
case "$cmd" in
    setup)
        [ -f /opt/ros/jazzy/setup.bash ] || die "이 PC 에 ROS 2 Jazzy 가 없습니다(/opt/ros/jazzy)."
        mkdir -p "$WS/src"
        [ -d "$WS/src/cafe_interfaces" ] || git clone "$URL" "$WS/src/cafe_interfaces" || die "받지 못했습니다."
        now="$(git -C "$WS/src/cafe_interfaces" rev-parse --short=7 HEAD 2>/dev/null)"
        [ "$now" = "$TESTED" ] || echo "주의: 이 노드는 $TESTED 로 시험했습니다. 지금 받은 것은 $now 입니다. ./omx cafeos test 로 확인하세요."
        set +u; source /opt/ros/jazzy/setup.bash; set -u
        cd "$WS" && exec colcon build --packages-select cafe_interfaces cafe_common ;;
    start)
        ros_env
        show_domain
        exec python3 "$HERE/cafeos_node.py" "$@" ;;
    status|ice|reset|ready) exec python3 "$HERE/cafeos_ask.py" "$cmd" "$@" ;;
    env)  [ "$#" -gt 0 ] || die "사용법: ./omx cafeos env <명령...>"; ros_env; show_domain >&2; exec "$@" ;;
    test) unset CAFE_NET CAFE_DOMAIN_ID; ros_env; show_domain; exec python3 -m pytest -q "$HERE/test" "$@" ;;
    ""|help|-h|--help) usage ;;
    *) printf '모르는 명령: %s\n' "$cmd" >&2; usage; exit 1 ;;
esac
