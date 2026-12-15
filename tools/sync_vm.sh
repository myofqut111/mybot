#!/usr/bin/env bash
# 把仓库代码同步到虚拟机（虚拟机里装的是 fishbot_*，仓库是 mybot_*）
#
#   bash tools/sync_vm.sh                  # 默认 192.168.202.128
#   bash tools/sync_vm.sh 192.168.1.103    # 局域网网段
#   bash tools/sync_vm.sh 192.168.202.128 /path/to/key
#
# 做的事：本地打包（mybot_* 改名回 fishbot_*）→ 传上去 → 备份旧 src → 解包
#        → colcon build → 打印装好的版本号
# 不碰：~/.ros 下的路线/基线/进度（文件名本来就叫 fishbot_*），也没重启任何进程。

set -u
# 打包那步自带管道，不开 pipefail 时 python 失败会被 tail 吞掉，
# 于是脚本会拿着上一次的旧 tar 去部署——这个坑踩过一次，别删这两行。
set -o pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
HOST="${1:-192.168.202.128}"
KEY="${2:-}"
if [ -z "$KEY" ]; then
  for cand in "$ROOT/../_ssh_keys/vm_ed25519" "$ROOT/_ssh_keys/vm_ed25519"               "$HOME/.ssh/id_ed25519_vm"; do
    if [ -f "$cand" ]; then KEY="$cand"; break; fi
  done
fi
[ -n "$KEY" ] || { echo "找不到虚拟机私钥，用第二个参数指定"; exit 1; }
USER_NAME="${VM_USER:-my}"
WS="${VM_WS:-/home/$USER_NAME/fishbot_full_ws}"
PKG_LIST="fishbot_console fishbot_patrol_v2 fishbot_safety fishbot_vision \
fishbot_patrol_interfaces fishbot_patrol_route_manager fishbot_patrol_task_manager \
fishbot_navigation fishbot_bringup fishbot_description fishbot_patrol_executor fishbot_explore fishbot_slip \
fishbot_mapping fishbot_patrol"

STAGE="$ROOT/dist_vm"
TAR="$STAGE/fishbot_src.tar.gz"
SANDBOX_TAR="$STAGE/sandbox_tools.tar.gz"
SANDBOX_FILES="simcore.py sim_gui.py fault_bridge.py bench.py break_demo.py sandbox.rviz README.md"

echo "== 1/5 本地打包（mybot_* → fishbot_*）=="
# 找一个真的能跑 python 的解释器：git-bash 里的 python3/python 可能是
# Windows 应用商店的占位程序（一跑就 exit 49），不能只看 command -v。
pick_python() {
  for cand in "${PYTHON:-}" python3 python py \
              "$HOME/.dsh/dsh-runtimes/dsh-primary-runtime/dependencies/python/python.exe" \
              "/c/Users/$USERNAME/.dsh/dsh-runtimes/dsh-primary-runtime/dependencies/python/python.exe" \
              "$LOCALAPPDATA/Programs/Python/Python312/python.exe" \
              "$LOCALAPPDATA/Programs/Python/Python311/python.exe"; do
    [ -n "$cand" ] || continue
    [ -x "$cand" ] || command -v "$cand" >/dev/null 2>&1 || continue
    if "$cand" -c 'import sys' >/dev/null 2>&1; then echo "$cand"; return 0; fi
  done
  return 1
}
PYTHON="$(pick_python)" || {
  echo "找不到可用的 python：环境变量指定一个，例如"
  echo "  PYTHON=/c/Users/你的用户名/.dsh/dsh-runtimes/dsh-primary-runtime/dependencies/python/python.exe bash tools/sync_vm.sh"
  exit 1; }
echo "  用 $PYTHON"
rm -f "$TAR" "$SANDBOX_TAR"          # 先删旧包，打包失败时不会误传上一次的
(cd "$ROOT" && "$PYTHON" tools/sync_vm.py --out "$STAGE" | tail -3) || {
  echo "打包失败（需要能跑 tools/sync_vm.py 的 python）"; exit 1; }
[ -f "$TAR" ] || { echo "没生成 $TAR"; exit 1; }
if [ -d "$ROOT/tools/sandbox" ]; then
  (cd "$ROOT/tools/sandbox" && tar czf "$SANDBOX_TAR" $SANDBOX_FILES) || {
    echo "沙盒脚本打包失败"; exit 1; }
fi

echo "== 2/5 传到 $HOST =="
scp -i "$KEY" -o IdentitiesOnly=yes -o StrictHostKeyChecking=no \
    "$TAR" "$USER_NAME@$HOST:/tmp/fishbot_src.tar.gz" || {
  echo "传输失败：先确认 $HOST 能 ssh 上去"; exit 1; }
if [ -f "$SANDBOX_TAR" ]; then
  scp -i "$KEY" -o IdentitiesOnly=yes -o StrictHostKeyChecking=no \
      "$SANDBOX_TAR" "$USER_NAME@$HOST:/tmp/sandbox_tools.tar.gz" || {
    echo "沙盒脚本传输失败"; exit 1; }
fi

echo "== 3/5 备份旧 src 并解包 =="
ssh -i "$KEY" -o IdentitiesOnly=yes -o StrictHostKeyChecking=no \
    "$USER_NAME@$HOST" "set -e
      cd $WS
      TS=\$(date +%Y%m%d_%H%M%S)
      tar czf /tmp/src_backup_\$TS.tar.gz src 2>/dev/null || true
      echo \"  备份：/tmp/src_backup_\$TS.tar.gz\"
      rm -rf /tmp/fishbot_new && mkdir -p /tmp/fishbot_new
      tar xzf /tmp/fishbot_src.tar.gz -C /tmp/fishbot_new
      mkdir -p src
      for d in /tmp/fishbot_new/*/; do
        name=\$(basename \$d)
        rm -rf \"src/\$name\"
        cp -a \"\$d\" \"src/\$name\"
      done
      echo \"  解包完成：\$(ls src | wc -l) 个包\"
      if [ -f /tmp/sandbox_tools.tar.gz ]; then
        mkdir -p \"$WS/tools/sandbox\"
        tar xzf /tmp/sandbox_tools.tar.gz -C \"$WS/tools/sandbox\"
        echo \"  沙盒脚本已同步到 $WS/tools/sandbox\"
      fi
    " || { echo "解包失败"; exit 1; }

echo "== 4/5 colcon build =="
ssh -i "$KEY" -o IdentitiesOnly=yes -o StrictHostKeyChecking=no \
    "$USER_NAME@$HOST" "set +u
      cd $WS
      source /opt/ros/humble/setup.bash
      # 先清掉 build/install：这个工作区混用过 --symlink-install，
      # 残留的符号链接会让 CMake 报 "failed to create symbolic link ... Is a directory"，
      # ament_python 包则可能只剩 egg-link 导致 ModuleNotFoundError。
      for pkg in $PKG_LIST; do
        rm -rf build/\$pkg install/\$pkg
      done
      colcon build --packages-select $PKG_LIST 2>&1 | tail -6
      # 升版本后 site-packages 里可能还留着旧的 egg-info，importlib.metadata
      # 会报上一版的号（先删再拷，和 deploy_console.sh 一个道理）
      for pkg in $PKG_LIST; do
        SP=install/\$pkg/lib/python3.10/site-packages
        EI=\$(ls -d build/\$pkg/*.egg-info 2>/dev/null | head -1)
        if [ -n \"\$EI\" ] && [ -d \"\$SP\" ]; then
          rm -rf \"\$SP\"/*.egg-info
          cp -r \"\$EI\" \"\$SP\"/\$(basename \$EI)
          echo \"  egg-info refreshed: \$(basename \$EI)\"
        fi
      done
    " || { echo "编译失败：看上面 tail 的最后几行"; exit 1; }

echo "== 5/5 核对版本 =="
ssh -i "$KEY" -o IdentitiesOnly=yes -o StrictHostKeyChecking=no \
    "$USER_NAME@$HOST" "set +u
      cd $WS
      source /opt/ros/humble/setup.bash
      source install/setup.bash
      for p in fishbot-console fishbot-patrol-v2 fishbot-safety fishbot-vision fishbot-explore fishbot-slip; do
        v=\$(timeout 20 python3 -c \"import importlib.metadata as m;print(m.version('\$p'))\" 2>/dev/null || echo '?')
        mv=\$(timeout 20 python3 -c \"import \${p//-/_} as x;print(getattr(x,'__version__','-'))\" 2>/dev/null || echo '-')
        printf '  %-24s 元数据 %-8s 模块 %s\n' \"\$p\" \"\$v\" \"\$mv\"
      done
      echo "  --- 本次编译过的包（build 目录最新 6 个） ---"
      ls -dt build/*/ 2>/dev/null | head -6 | sed 's#build/##; s#/\$##; s#^#  #'
    "

echo
echo "同步完成。启动控制台（在虚拟机里执行）："
echo "  source $WS/install/setup.bash"
echo "  ros2 launch fishbot_console console.launch.py"
