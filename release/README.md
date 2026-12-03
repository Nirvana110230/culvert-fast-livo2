# Orange Pi 5 Ultra 发行操作

发行沿用已部署的第五轮现场服务、配置、设备私有前缀及冻结地图。具体路径和指纹见 [MANIFEST.json](MANIFEST.json)。回放直接以 rosbag2 SQLite 顺序读取原袋，可指定记录时间前缀，使用本机域 216。采集用本机域 215。原 `scripts/field/replay.sh` 仍用于 R3.4 联合复现。

## 安装和回退

从本仓库 `v1.0.0` 取 `release/` 的登记文件，将其解到同一块 NVMe 上的空目录。以下命令以已具有第五轮固定依赖的设备为前提。保留 `culvert-map` 的执行权限。

```bash
ROOT=/data/robot/releases/fast-livo2-culvert
REV=$(git rev-parse 'v1.0.0^{commit}')
mkdir -p "$ROOT"
STAGE=$(mktemp -d "$ROOT/stage-XXXXXXXX")
git archive v1.0.0 release | tar -xm -C "$STAGE" --strip-components=1
printf '%s\n' "$REV" > "$STAGE/deployment-revision"
"$STAGE/culvert-map" verify
test ! -e "$ROOT/v1.0.0" && test ! -L "$ROOT/v1.0.0"
test ! -e "$HOME/culvert-map" && test ! -L "$HOME/culvert-map"
mv -T "$STAGE" "$ROOT/v1.0.0"
ln -s "$ROOT/v1.0.0/culvert-map" "$HOME/culvert-map"
~/culvert-map status
```

回退前先用 `~/culvert-map stop` 结束正在进行的建图。在首次 V1.0 安装上，用下列命令撤下操作入口并回到第五轮现场入口。

```bash
test "$(readlink "$HOME/culvert-map")" = /data/robot/releases/fast-livo2-culvert/v1.0.0/culvert-map &&
  mv -nT "$HOME/culvert-map" "$HOME/culvert-map.v1.0.disabled"
cd ~/culvert_navigation_ws/p1_r34_field_20261201/scripts/field
./status.sh
```

## 产物

实时地图和原始 Bag 保存在启动时返回的 RUN。停止完成后，`optimize` 默认使用最近一次现场 RUN，也可显式传入 RUN。成功时在新的 `global_optimization_*` 中生成 B 图、C 图、轨迹和摘要。C 图为 `structure/map_after.pcd`，彩色为 `structure/map_rgb_after.pcd`。用于复访的固定第三轮地图由现有导航部署维护。
