#!/usr/bin/env bash
# Jetson CSI 相机有限帧数 JPEG 拍照（成熟 GStreamer 元素，最小入口）。
# 不启动常驻服务、不安装依赖、不做 H264 传输或电机控制。
#
# 用法: capture_jetson.sh OUTPUT_PATH [FRAMES]
#   OUTPUT_PATH  最终 JPEG 路径。管线用 multifilesink 每帧覆盖同一路径，
#                成功后留下的文件即最后一帧，不会出现多帧 JPEG 串联成损坏文件。
#   FRAMES       采集帧数，默认 60（30fps 下约 2 s 画面）。FRAMES=1 即只拍一帧。
#
# 可选环境变量覆盖默认值:
#   JETSON_SENSOR_ID(0) JETSON_SENSOR_MODE(4) JETSON_WIDTH(1280)
#   JETSON_HEIGHT(720)  JETSON_FPS(30)        JETSON_QUALITY(90)
#
# 退出码: 0 成功；2 参数/环境错误；gst-launch 失败或 timeout 超时沿用其退出码；
#         3 产物校验失败（缺文件、空文件或非 JPEG）。
# 说明: nvarguscamerasrc 不显式指定 sensor-mode 时会自动选模式（实测误选 720p@120
#       的模式 5），因此默认固定 sensor-mode=4（IMX219 1280x720@60）并在 caps 中限 30/1。
set -u

die() {
    printf 'capture_jetson: %s\n' "$1" >&2
    [ $# -ge 2 ] && exit "$2"
    exit 2
}

[ $# -ge 1 ] && [ $# -le 2 ] || die "用法: $0 OUTPUT_PATH [FRAMES]（默认 60）"
OUT=$1
[ -n "$OUT" ] || die "OUTPUT_PATH 不能为空"
FRAMES=${2:-60}
case $FRAMES in
    '' | *[!0-9]*) die "FRAMES 必须是正整数，得到: $FRAMES" ;;
esac
[ "$FRAMES" -ge 1 ] || die "FRAMES 必须 >= 1"

command -v gst-launch-1.0 >/dev/null 2>&1 \
    || die "未找到 gst-launch-1.0（Jetson L4T 自带 GStreamer）"

SENSOR_ID=${JETSON_SENSOR_ID:-0}
SENSOR_MODE=${JETSON_SENSOR_MODE:-4}
WIDTH=${JETSON_WIDTH:-1280}
HEIGHT=${JETSON_HEIGHT:-720}
FPS=${JETSON_FPS:-30}
QUALITY=${JETSON_QUALITY:-90}

# argus 冷启动可达数秒：采集段按半速估算，再加 20 s 启动余量。
# timeout 先发 SIGINT 让 gst-launch 走 EOS 清理，10 s 后仍不退出再 SIGKILL。
GRACE_S=20
TIMEOUT_S=$((FRAMES * 2 / FPS + GRACE_S))

GST_LOG=$(mktemp) || die "无法创建 gst 日志临时文件"
TMP_OUT=$(mktemp "${OUT}.capture.XXXXXX.jpg") || die "输出目录不可写: $(dirname -- "$OUT")"
cleanup() {
    rm -f -- "$TMP_OUT" "$GST_LOG"
}
trap cleanup EXIT

echo "capture_jetson: sensor-id=$SENSOR_ID sensor-mode=$SENSOR_MODE" \
    "${WIDTH}x${HEIGHT}@${FPS} frames=$FRAMES timeout=${TIMEOUT_S}s -> $TMP_OUT"

set +e
timeout --signal=INT --kill-after=10 "$TIMEOUT_S" \
    gst-launch-1.0 -e \
    nvarguscamerasrc sensor-id="$SENSOR_ID" sensor-mode="$SENSOR_MODE" num-buffers="$FRAMES" \
    ! "video/x-raw(memory:NVMM),width=$WIDTH,height=$HEIGHT,framerate=$FPS/1" \
    ! nvvidconv \
    ! "video/x-raw,format=I420,width=$WIDTH,height=$HEIGHT,framerate=$FPS/1" \
    ! jpegenc quality="$QUALITY" \
    ! multifilesink location="$TMP_OUT" \
    > /dev/null 2>"$GST_LOG"
GST_RC=$?

if [ "$GST_RC" -ne 0 ]; then
    cat "$GST_LOG" >&2
    die "gst-launch 失败，退出码 $GST_RC（124=超时）" "$GST_RC"
fi

[ -s "$TMP_OUT" ] || die "gst-launch 退出码 0 但未生成数据" 3
SOI=$(od -An -tx1 -N2 -- "$TMP_OUT" | tr -d ' \n')
[ "$SOI" = "ffd8" ] || die "产物不是 JPEG（头两字节 $SOI）" 3
SIZE=$(stat -c%s -- "$TMP_OUT")
EOI=$(tail -c 2 -- "$TMP_OUT" | od -An -tx1 | tr -d ' \n')
[ "$EOI" = "ffd9" ] || die "最后一帧不完整（末尾两字节 $EOI，$SIZE 字节）" 3

mv -f -- "$TMP_OUT" "$OUT" || die "无法写入 $OUT" 1

echo "capture_jetson: 完成，最后一帧 $SIZE 字节 -> $OUT"
exit 0
