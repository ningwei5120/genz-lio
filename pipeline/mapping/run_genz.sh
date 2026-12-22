#!/usr/bin/env bash
# 建图导出：rosbag(MID360) → GenZ-LIO（ESIKF 纯里程计）→ 全帧稠密云 + 位姿。
# 重构自 ~/aicode/bench/run_genz_export.sh（规格第 6 节）：bag/out/config/rate/
# domain/duration 全部参数化；保留 taskset/nice/read-ahead/硬超时/trap 清理。
set -u

usage() {
    cat <<'EOF'
用法: run_genz.sh --bag <bag目录> --out <GENZ_EXPORT_DIR> [选项]

把 MID360 rosbag 以指定速率回放给 GenZ-LIO，逐帧导出：
  <out>/frames/*.pcd、pose.jsonl、stamps.txt、frames_stamps.txt

选项:
  --bag PATH            rosbag 目录（必需）
  --out PATH            导出目录（必需，即 GENZ_EXPORT_DIR）
  --config FILE         扫描器/算法配置（默认 <项目>/configs/mid360_pcl.yaml）
  --rate R              回放速率（默认 1.0；规格以 1× 为验收基准）
  --domain N            ROS_DOMAIN_ID（默认 22，避开 mapmake=89 / LIO-SAM=21）
  --cores LIST          taskset CPU 列表（默认 0-5）
  --nice N              nice 值（默认 10）
  --duration S          限时回放秒数（默认 0=整包；30s 冒烟用 30）
  --start-offset S      回放起点偏移（默认 0）
  --timeout S           整体硬超时秒数（默认 1750）
  --lidar-topic TOPIC   点云话题（默认 /livox/lidar_pc2）
  --play-lidar-topic TOPIC
                        回放过滤用的点云话题（缺省=--lidar-topic）；仅当 --lidar-topic
                        指向本脚本外的二次处理话题（如屏蔽节点输出）时需要
  --imu-topic TOPIC     IMU 话题（默认 /livox/imu）
  --read-ahead N        回放 read-ahead 队列（默认 100）
  --genz PATH           genicp 仓库根（默认 <项目>/external/genicp）
  --rviz                同时启动 RViz（默认不启动；会话编排器按需传入）
  --use-sim-time        用 /clock 模拟时间（回放模式；默认：有回放即开，--no-play 关闭）
  --no-play             只启动 GenZ 节点、不回放（在线传感器会话用；数据由驱动发布，
                        收到终止信号后退出）
  -h, --help            显示本帮助
EOF
}

die() { echo "[run_genz] ERROR: $*" >&2; exit 2; }

PROJECT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
BAG="" OUT="" CONFIG="$PROJECT_DIR/configs/mid360_pcl.yaml"
RATE=1.0 DOMAIN=22 CORES=${CORES:-0-5} NICE=${NICE:-10}
DURATION=0 START_OFFSET=0 TIMEOUT_S=1750
LIDAR_TOPIC=/livox/lidar_pc2 IMU_TOPIC=/livox/imu READ_AHEAD=100
GENZ="$PROJECT_DIR/external/genicp"
RVIZ=false NO_PLAY=0 PLAY_PID="" PLAY_LIDAR_TOPIC="" USE_SIM_TIME_ARG=""

while [ $# -gt 0 ]; do
    case "$1" in
        --rviz) RVIZ=true; shift ;;
        --use-sim-time) USE_SIM_TIME_ARG=1; shift ;;
        --no-play) NO_PLAY=1; shift ;;
        --bag) BAG=$2; shift 2 ;;
        --out) OUT=$2; shift 2 ;;
        --config) CONFIG=$2; shift 2 ;;
        --rate) RATE=$2; shift 2 ;;
        --domain) DOMAIN=$2; shift 2 ;;
        --cores) CORES=$2; shift 2 ;;
        --nice) NICE=$2; shift 2 ;;
        --duration) DURATION=$2; shift 2 ;;
        --start-offset) START_OFFSET=$2; shift 2 ;;
        --timeout) TIMEOUT_S=$2; shift 2 ;;
        --lidar-topic) LIDAR_TOPIC=$2; shift 2 ;;
        --play-lidar-topic) PLAY_LIDAR_TOPIC=$2; shift 2 ;;
        --imu-topic) IMU_TOPIC=$2; shift 2 ;;
        --read-ahead) READ_AHEAD=$2; shift 2 ;;
        --genz) GENZ=$2; shift 2 ;;
        -h|--help) usage; exit 0 ;;
        *) die "未知参数: $1（--help 查看用法）" ;;
    esac
done

[ -n "$OUT" ] || { usage; exit 2; }
if [ "$NO_PLAY" -eq 0 ]; then
    [ -n "$BAG" ] || { usage; exit 2; }
    [ -d "$BAG" ] || die "bag 目录不存在: $BAG"
fi
[ -f "$CONFIG" ] || die "config 不存在: $CONFIG"
[ -f "$GENZ/install/setup.bash" ] || die "genicp 未编译（缺 $GENZ/install/setup.bash），先 colcon build"

LOGS="$OUT/.run_logs"
mkdir -p "$OUT" "$LOGS"
OUT=$(cd "$OUT" && pwd)
CONFIG=$(cd "$(dirname "$CONFIG")" && pwd)/$(basename "$CONFIG")
GENZ=$(cd "$GENZ" && pwd)

echo "[run_genz] bag=$BAG"
echo "[run_genz] out=$OUT config=$CONFIG rate=$RATE domain=$DOMAIN cores=$CORES duration=$DURATION"

set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "$GENZ/install/setup.bash"
set -u
export ROS_DOMAIN_ID=$DOMAIN
export GENZ_EXPORT_DIR=$OUT

# 回放模式用 /clock 模拟时间（bag play --clock 发布）；--no-play（在线）用墙钟。
USE_SIM_TIME=false
if [ -n "$USE_SIM_TIME_ARG" ]; then
    USE_SIM_TIME=true
elif [ "$NO_PLAY" -eq 0 ]; then
    USE_SIM_TIME=true
fi
taskset -c "$CORES" nice -n "$NICE" ros2 launch genz_lio odometry.launch.py \
    config:="$CONFIG" rviz:="$RVIZ" \
    lidar_topic:="$LIDAR_TOPIC" imu_topic:="$IMU_TOPIC" \
    use_sim_time:="$USE_SIM_TIME" \
    > "$LOGS/genz.log" 2>&1 &
NODE_PID=$!

cleanup() {
    trap - EXIT INT TERM
    # 回放：timeout(1) 自成进程组（PGID=PLAY_PID），必须按进程组终止才能到达 ros2 bag play
    if [ -n "$PLAY_PID" ]; then
        kill -TERM -- -"$PLAY_PID" 2>/dev/null || kill -TERM "$PLAY_PID" 2>/dev/null
    fi
    kill -TERM "$NODE_PID" 2>/dev/null
    # 等待优雅退出（最多 8 s）；超时后仅按「本脚本为会话首进程」时清理本会话，
    # 不触碰其他会话/项目的进程（旧版全局 pkill 会误杀本机其它 bag play/genz_lio）。
    for _ in $(seq 1 16); do
        alive=0
        kill -0 "$NODE_PID" 2>/dev/null && alive=1
        [ -n "$PLAY_PID" ] && kill -0 "$PLAY_PID" 2>/dev/null && alive=1
        [ "$alive" -eq 0 ] && break
        sleep 0.5
    done
    if [ "$(ps -o sid= -p $$ 2>/dev/null | tr -d ' ')" = "$$" ]; then
        for pid in $(pgrep -s "$$" 2>/dev/null); do
            [ "$pid" = "$$" ] || kill -KILL "$pid" 2>/dev/null
        done
    fi
    wait 2>/dev/null
}
trap cleanup EXIT
# 收到终止信号：清理后立即退出（不等前台命令）；回放/节点均以 wait 等待，trap 可即时执行
trap 'cleanup; exit 143' INT TERM

sleep 6 &
wait $! 2>/dev/null
if [ "$NO_PLAY" -eq 1 ]; then
    echo "[run_genz] no-play: GenZ 节点已启动，等待外部数据（终止信号退出）"
    wait "$NODE_PID"
    echo "[run_genz] 节点退出（wait=$?），frames=$(ls "$OUT/frames" 2>/dev/null | wc -l)"
    exit 0
fi
PLAY_BUDGET=$TIMEOUT_S
if [ "$DURATION" -gt 0 ] 2>/dev/null; then
    # 严格截断在 duration；+2 s 补偿 bag play 启动时延（实测 ~1.5-1.6 s，外置盘打开 DB）。
    # 30 s 冒烟口径：导出帧数 ≈ 300（±2%）。
    PLAY_BUDGET=$((DURATION + 2))
fi
taskset -c "$CORES" nice -n "$NICE" timeout "$PLAY_BUDGET" ros2 bag play "$BAG" \
    --rate "$RATE" --disable-keyboard-controls \
    --read-ahead-queue-size "$READ_AHEAD" \
    --start-offset "$START_OFFSET" \
    --clock \
    --topics "${PLAY_LIDAR_TOPIC:-$LIDAR_TOPIC}" "$IMU_TOPIC" > "$LOGS/bagplay.log" 2>&1 &
PLAY_PID=$!
wait "$PLAY_PID"
PLAY_RC=$?
PLAY_PID=""
echo "[run_genz] bag play 退出码: $PLAY_RC（124/137 = 限时正常截断）"
sleep 3 &
wait $! 2>/dev/null

FRAMES=$(ls "$OUT/frames" 2>/dev/null | wc -l)
echo "[run_genz] 导出完成: frames=$FRAMES -> $OUT"
[ "$FRAMES" -gt 0 ] || die "导出为空，检查 $LOGS/genz.log"
