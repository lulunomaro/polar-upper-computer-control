#!/usr/bin/env bash
# =============================================================================
#  在【开发机】上运行：把镜像打包成一个 tar.gz，方便拷贝到 NUC
#
#  产物：dist/sentry-rmcs-<tag>-<arch>.tar.gz
#  用法：./scripts/export-image.sh [镜像名:tag]
#
#  注意：压缩用容器里的 gzip 做，不用宿主机的 tar/gzip。
#        Windows 上 c:\Windows\system32\tar.exe 生成的 gzip 变体
#        docker load 不认（会报 "unrecognized image format"），
#        所以统一用 alpine 容器来压，跨平台一致。
# =============================================================================
set -euo pipefail

IMAGE="${1:-polarbear/sentry-rmcs:3.3.0b1}"
cd "$(dirname "$0")/.."

mkdir -p dist

# 从 tag 里取版本号，用于文件名
VERSION="${IMAGE##*:}"
ARCH="$(docker image inspect "$IMAGE" --format '{{.Architecture}}' 2>/dev/null || echo unknown)"
OUT="dist/sentry-rmcs-${VERSION}-${ARCH}.tar"

echo "==> exporting ${IMAGE} (${ARCH})"
docker save -o "$OUT" "$IMAGE"

echo "==> compressing (in alpine container, standard gzip)"
# 把 dist 目录挂进容器，在里面 gzip -9
DIST_ABS="$(cd dist && pwd)"
docker run --rm -v "${DIST_ABS}:/d" alpine \
    sh -c "gzip -9 -f /d/$(basename "$OUT")"

echo
echo "完成：$(ls -lh "${OUT}.gz" | awk '{print $5, $9}')"
echo
echo "拷贝到 NUC（docker/ 目录也要一起拷，compose 和 .env 在里面）："
echo "  scp ${OUT}.gz <user>@<nuc-ip>:~/"
echo "  scp -r docker <user>@<nuc-ip>:~/sentry-rmcs-docker"
echo
echo "在 NUC 上执行："
echo "  cd ~/sentry-rmcs-docker && ./scripts/load-and-run.sh ~/$(basename "${OUT}.gz")"