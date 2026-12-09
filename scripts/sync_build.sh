#!/usr/bin/env bash
# 将 Windows 工程源码同步到 WSL 独立工作空间 ~/powerline_uav_ws 并执行 colcon 编译。
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WIN_SRC_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)/src"
WS_DIR="${HOME}/powerline_uav_ws"
WSL_SRC_DIR="${WS_DIR}/src"

CLEAN_BUILD=0
PACKAGES=()

for arg in "$@"; do
    if [[ "${arg}" == "--clean" ]]; then
        CLEAN_BUILD=1
    else
        PACKAGES+=("${arg}")
    fi
done

if [[ ! -d "${WIN_SRC_DIR}" ]]; then
    echo "[错误] 未找到源码目录: ${WIN_SRC_DIR}" >&2
    exit 1
fi

mkdir -p "${WSL_SRC_DIR}"

echo "[1/3] 正在同步源码到 ${WSL_SRC_DIR} ..."
python3 - "${WIN_SRC_DIR}" "${WSL_SRC_DIR}" <<'PY'
import os
import shutil
import sys

src_root = os.path.abspath(sys.argv[1])
dst_root = os.path.abspath(sys.argv[2])

SKIP_DIRS = {"__pycache__", ".pytest_cache", ".git"}
TEXT_EXTS = {
    ".py", ".sh", ".xml", ".txt", ".msg", ".srv", ".action",
    ".yaml", ".yml", ".cfg", ".urdf", ".xacro", ".rviz", ".sdf", ".md",
}

def is_text_file(filename: str) -> bool:
    """判断文件是否需要执行 CRLF -> LF 换行符规范化。"""
    _, ext = os.path.splitext(filename)
    if ext.lower() in TEXT_EXTS:
        return True
    if ext == "" or filename in {"CMakeLists.txt", "Dockerfile"}:
        return True
    return False

copied = 0
removed = 0

for dirpath, dirnames, filenames in os.walk(dst_root, topdown=False):
    rel_dir = os.path.relpath(dirpath, dst_root)
    src_dir = src_root if rel_dir == "." else os.path.join(src_root, rel_dir)

    for fname in filenames:
        dst_file = os.path.join(dirpath, fname)
        src_file = os.path.join(src_dir, fname)
        if not os.path.exists(src_file):
            os.remove(dst_file)
            removed += 1

    for dname in dirnames:
        dst_sub = os.path.join(dirpath, dname)
        src_sub = os.path.join(src_dir, dname)
        if dname in SKIP_DIRS or not os.path.exists(src_sub):
            shutil.rmtree(dst_sub, ignore_errors=True)
            removed += 1

for dirpath, dirnames, filenames in os.walk(src_root):
    dirnames[:] = [d for d in dirnames if d not in SKIP_DIRS]
    rel_dir = os.path.relpath(dirpath, src_root)
    dst_dir = dst_root if rel_dir == "." else os.path.join(dst_root, rel_dir)
    os.makedirs(dst_dir, exist_ok=True)

    for fname in filenames:
        if fname.endswith(".pyc"):
            continue
        src_file = os.path.join(dirpath, fname)
        dst_file = os.path.join(dst_dir, fname)

        with open(src_file, "rb") as f:
            data = f.read()

        if is_text_file(fname):
            data = data.replace(b"\r\n", b"\n")

        if os.path.exists(dst_file):
            with open(dst_file, "rb") as f:
                if f.read() == data:
                    continue

        with open(dst_file, "wb") as f:
            f.write(data)
        shutil.copymode(src_file, dst_file)
        copied += 1

print(f"同步完成：更新 {copied} 个文件，清理 {removed} 个旧条目。")
PY

if [[ ${CLEAN_BUILD} -eq 1 ]]; then
    echo "[2/3] 正在执行清理重编 (--clean)..."
    rm -rf "${WS_DIR}/build" "${WS_DIR}/install" "${WS_DIR}/log"
else
    echo "[2/3] 跳过清理，使用增量编译..."
fi

echo "[3/3] 正在加载 ROS 2 Jazzy 并执行 colcon build..."
set +u
source /opt/ros/jazzy/setup.bash
set -u

cd "${WS_DIR}"
if [[ ${#PACKAGES[@]} -gt 0 ]]; then
    colcon build --symlink-install --packages-select "${PACKAGES[@]}"
else
    colcon build --symlink-install
fi

echo ""
echo "编译成功！请在 WSL 终端运行以下命令加载工作空间环境："
echo "  source /opt/ros/jazzy/setup.bash && source ~/powerline_uav_ws/install/setup.bash"
