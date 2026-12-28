**分析完成，结论如下：**

结合新增的两项要求（大型车铰链挂车模型、城市大型车尽量靠右行驶规则），已核对 [costmap.js](/apdcephfs_cq12/share_360969/junranlu/human-drive-2d/src/map/costmap.js#L960-L1016)、[laneChange.js](/apdcephfs_cq12/share_360969/junranlu/human-drive-2d/src/ai/laneChange.js#L250-L565)、[junctionGuides.js](/apdcephfs_cq12/share_360969/junranlu/human-drive-2d/src/map/junctionGuides.js#L350-L600) 及 [perception.js](/apdcephfs_cq12/share_360969/junranlu/human-drive-2d/src/ai/perception.js#L150-L195) 的实现细节，整理出修订后的完整工程方案。

### 一、速度常用单位制显示（默认 km/h）

内部物理仿真、路网限速与 MPPI/DSF 权重继续保持 SI 国际单位（`m/s`、`m/s²`、`m`），仅在 UI 展示与交互输入层做双向换算，保证既有算法参数和自动化测试零破坏。

- **单位工具模块**：新建 `src/core/units.js`，定义 `SPEED_UNITS`（`kmh` 默认 ×3.6、`mph` ×2.236936、`ms` ×1.0），提供 `mpsToDisplay`、`displayToMps`、`formatSpeed`、`getSliderDisplaySpec` 与 `localStorage` 持久化读写。
- **遥测栏与限速对照**：在 [index.html](/apdcephfs_cq12/share_360969/junranlu/human-drive-2d/index.html#L36) 将车速单位改为动态节点 `<span id="telSpeedUnit">km/h</span>`，支持点击车速芯片或顶部切换按钮在 `km/h`、`mph`、`m/s` 间循环切换；在 [main.js](/apdcephfs_cq12/share_360969/junranlu/human-drive-2d/src/main.js#L660-L686) 的 `updateTelemetry()` 中同步转换 `telSpeed`，并在 `telRoadClass` 后附加当前路段限速（如 `L0 主干道 · 34 km/h`）。
- **期望车速滑块双向换算**：在 [presets.js](/apdcephfs_cq12/share_360969/junranlu/human-drive-2d/src/core/presets.js#L95-L104) 为 `targetSpeed` 添加 `valueKind: 'speed'`，保留内部 `5.0 ~ 13.0 m/s` 范围；[main.js](/apdcephfs_cq12/share_360969/junranlu/human-drive-2d/src/main.js#L230-L273) 在构建、拖动和切换单位时自动在显示值与 `m/s` 间换算。

### 二、多车辆等级与铰链挂车模型

在 [presets.js](/apdcephfs_cq12/share_360969/junranlu/human-drive-2d/src/core/presets.js#L1-L15) 中保留 `VEHICLE_PARAMS` 兼容旧接口，新增 5 级车型配置 `VEHICLE_TYPES`，覆盖单体小型车、单体大车与两种铰链连接的大型车：

| 车型键 | 名称 | `typeId` | 主车尺寸 (长×宽) | 轴距 `L1` | 挂车/后节配置 | 总长 | 加/减速 (`m/s²`) | 最高速 (`m/s`) | 靠右权重 | 车队占比 |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| `car` | 小轿车 | 0 | `4.4 × 1.9 m` | `2.7 m` | 无（2 圆） | `4.4 m` | `3.4 / -7.5` | `18.0` | `0.0` | 56% |
| `van` | 轻型货车 | 1 | `5.6 × 2.05 m` | `3.4 m` | 无（3 圆） | `5.6 m` | `2.5 / -6.2` | `14.5` | `0.25` | 16% |
| `bus` | 城市客车 | 2 | `8.8 × 2.35 m` | `4.6 m` | 无（4 圆） | `8.8 m` | `1.8 / -5.2` | `12.5` | `0.85` | 11% |
| `articulated_bus` | 铰接公交 | 3 | `6.0 × 2.35 m` | `3.7 m` | 后节 `4.8 × 2.35 m`，`L2=3.6m` | `11.1 m` | `1.6 / -5.0` | `11.8` | `0.95` | 7% |
| `semi_truck` | 半挂牵引车 | 4 | `4.6 × 2.35 m` | `3.0 m` | 挂车 `7.0 × 2.40 m`，`L2=5.0m` | `11.0 m` | `1.4 / -4.6` | `11.5` | `1.00` | 10% |

尺寸参数已对照地图路宽（主干道/快速路单车道 `3.5 ~ 3.8 m`、立交匝道 `6.2 m`、环形匝道半径 `20 m`、路口转弯导引圆角 `4.5 ~ 9.5 m`）校准：半挂牵引车头最小转弯半径约 `4.1 m`，铰接公交前节最小转弯半径约 `5.0 m`，挂车可顺畅通过全图主干道、环岛与立交匝道。

**1. 通用二节体铰链运动学（`src/sim/vehicle.js`）**
- 为 `Vehicle` 新增 `vehicleType`、`vehicleTypeId`、`vehicleParams`、`circleCount`、`hasTrailer`、`trailerTheta` 及派生的只读几何访问方法 `getHitchPoint()` / `getTrailerPose()`。
- 铰链点相对牵引车几何中心位于纵向偏移 `hitchOffset`（半挂车第五轮靠近牵引车后轴，铰接公交位于前节车尾）：
  `hx = x + hitchOffset * cos(theta)`，`hy = y + hitchOffset * sin(theta)`。
- 挂车中心位于铰链点后方 `trailerCenterOffset`：`tx = hx - trailerCenterOffset * cos(trailerTheta)`，`ty = hy - trailerCenterOffset * sin(trailerTheta)`。
- 在 [vehicle.js](/apdcephfs_cq12/share_360969/junranlu/human-drive-2d/src/sim/vehicle.js#L4-L42) 的 `stepKinematics()` 中，当存在挂车参数时，使用中点法同步积分挂车航向角：
  `dTrailerTheta = ((vMid * sin(gamma) - hitchRearOffset * omega * cos(gamma)) / L2) * dt`，其中 `gamma = wrapAngle(thetaMid - trailerTheta)`，`hitchRearOffset` 为铰链相对牵引车后轴的纵向偏置（半挂车第五轮约为 `0`，铰接公交为负值以体现后悬摆动）。
- 加入折刀保护（Jackknife Guard）：将相对铰接角 `gamma` 限幅在 `[-maxArticulation, +maxArticulation]`（半挂车 `±65°`，铰接公交 `±48°`），避免倒车脱困时发生物理穿模与折刀死锁。

**2. 牵引车 + 挂车双体碰撞、多圆包络与感知遮挡**
- **精确 OBB 检测（`src/core/math.js`）**：新增 `getVehicleObbParts(veh, outBuf)`，单体车返回 1 个 OBB，铰接车返回牵引车与挂车 2 个 OBB；新增 `vehicleObbIntersect(a, b)` 与 `vehicleObbCircleIntersect(v, cx, cy, r)`，供 [world.js](/apdcephfs_cq12/share_360969/junranlu/human-drive-2d/src/sim/world.js#L399-L460) 和 [parallelWorld.js](/apdcephfs_cq12/share_360969/junranlu/human-drive-2d/src/parallel/parallelWorld.js#L1519-L1575) 统一调用。
- **动态空间查询半径**：修复原写死的 `queryRadius(..., 5.5)`、`distSq > 26` 和行人查询半径 `4.0`，改为按车队最大有效包络半径（含挂车中心到车头最远端，约 `8.5 m`）动态扩展查询范围与中心距剔除阈值，杜绝大型车/挂车碰撞漏检。
- **零分配多圆包络**：在 [math.js](/apdcephfs_cq12/share_360969/junranlu/human-drive-2d/src/core/math.js#L148-L174) 中升级碰撞圆计算函数，支持牵引车 2~4 圆 + 挂车 2~3 圆（最多 6 圆，全内联/复用定长 TypedArray 零 GC）。
- **视野遮挡与感知透传（`src/ai/perception.js`）**：感知输出新增 `vehicleTypeId`、`circleCount`、`hasTrailer`、`trailerTheta` 及挂车规格引用；在射线与 OBB 遮挡场景中，大车车身及挂车均自然形成更宽的视野阴影区，同时让旁车感知到挂车的实际姿态与尾摆轨迹。

**3. AI 全栈对大型车与挂车的深度适配**
- **DSF 安全场（[dsf.js](/apdcephfs_cq12/share_360969/junranlu/human-drive-2d/src/ai/dsf.js#L135-L410)）**：`evaluateDsfAtStep` 传入自车几何与挂车姿态；障碍物预测时对挂车同步做一阶角速度/位置外推，以牵引车和挂车双椭圆 + 多圆联合计算碰撞代价；同向跟车净距公式将硬编码 `- 4.4` 改为按自车前悬与前车后悬（含挂车尾部）动态计算的真实保险杠净距；粗剔除平方距离由 `324 (18m)` 放宽至 `676 (26m)`。
- **MPPI 规划器（[mppi.js](/apdcephfs_cq12/share_360969/junranlu/human-drive-2d/src/ai/mppi.js)）**：将 33 处硬编码 `VEHICLE_PARAMS` 替换为自车的 `ego.vehicleParams`；rollout 内部状态 `this._state` 增加 `trailerTheta` 参与每步前向推演；针对转弯内轮差问题，在 `evaluateSequence` 中对长车与挂车增加**车头圆、挂车中点、挂车后轴**三点 `sampleWallDist` 校验，并对接近折刀极限（`|gamma| > 0.72 * maxArticulation`）的采样轨迹施加平滑折刀代价。
- **60Hz AEB 护盾与停线缓冲（[agentController.js](/apdcephfs_cq12/share_360969/junranlu/human-drive-2d/src/ai/agentController.js#L760-L1140)）**：AEB 扫掠检查同时投影自车牵引车与挂车多圆，以及对方挂车多圆；制动上限改用车型 `maxBrake`；红灯停线与行人礼让停止缓冲按 `Math.max(RULE_GEOMETRY.stopLineBuffer, ego.length * 0.5 + 0.35)` 计算，确保长车车头稳停在停止线后；倒车安全防护检查挂车尾部后方来车。
- **Hybrid A* 脱困（[hybridAStar.js](/apdcephfs_cq12/share_360969/junranlu/human-drive-2d/src/ai/hybridAStar.js#L24-L165)）**：扩展搜索节点携带 `trailerTheta`，每子步同步积分挂车并校验牵引车+挂车静态碰撞、路缘距离与防折刀角度，保证铰接卡车受阻时也能安全脱困。

### 三、城市交通规则：大型车尽量靠右侧行驶

已确认 [costmap.js](/apdcephfs_cq12/share_360969/junranlu/human-drive-2d/src/map/costmap.js#L965-L1016) 的车道索引约定：在单向路与双向路中，`laneIndex = 0` 均为最内侧（最左）车道，`laneIndex = laneCount - 1` 均为最外侧（最右）车道。大型车靠右规则采用分层优先级，确保与障碍绕行、路口左转/掉头无冲突：

```plantuml
@startuml
start
:采样当前多车道信息 (laneIndex, laneCount);
if (本车道存在静止障碍阻挡?) then (是)
  :优先级1: 强制绕障变道\n(大型车优先向右变道，无右道再借左道);
  stop
elseif (接近路口且有强制导向/左转/掉头/下匝道?) then (是)
  :优先级2: 服从路口导向车道\n(左转/掉头允许驶入内侧道;\n直行优先选最右合法直行道);
  stop
elseif (是大型车 且 开启靠右规则 且 laneIndex < laneCount - 1?) then (是)
  :优先级3: 自动靠右归位\n(检查 laneIndex + 1 安全间隙且非拥堵停滞);
  if (右侧车道安全可并入?) then (是)
    :触发 PREPARE -> COMMITTED 向右变道;
    stop
  endif
elseif (前方存在持续慢车?) then (是)
  :优先级4: 谨慎超车\n(3车道及以上禁止大车非必要进入最左 lane 0;\n提高大车超车耐心阈值，超完后由优先级3自动回右道);
  stop
endif
:保持当前车道行驶\n(MPPI 施加温和靠右偏好软代价);
stop
@enduml
```

具体代码改动点如下：

- **规则配置与全局开关**：在 `SimulationWorld` 与 `ParallelSimulationWorld` 中增加 `heavyKeepRightEnabled`（默认 `true`），并在 [index.html](/apdcephfs_cq12/share_360969/junranlu/human-drive-2d/index.html#L140-L154) 与 [main.js](/apdcephfs_cq12/share_360969/junranlu/human-drive-2d/src/main.js#L315-L335) 新增「大车靠右行驶」规则开关，支持运行时实时对比效果。
- **变道状态机改造（[laneChange.js](/apdcephfs_cq12/share_360969/junranlu/human-drive-2d/src/ai/laneChange.js#L360-L565)）**：
  - `checkTargetLane` 的侧向重叠窗口与前后安全净距改按双方总车长（含挂车）动态放大，例如铰接车并道要求后方额外留出挂车长度 + 更大的 TTC 安全裕度。
  - 新增「自动回右道」分支：大型车在 `laneCount >= 2` 且 `curIdx < laneCount - 1`、无前方左转/掉头需求、非红灯排队、冷却期结束时，主动检查 `curIdx + 1` 是否安全畅通（目标右道无更慢车阻挡），满足则平滑向右并线。
  - 调整 `pickBestAdjacent`：大型车候选顺序改为先右后左（`curIdx + 1` 优先于 `curIdx - 1`）；在 `laneCount >= 3` 的主干道与快速路上，非强制绕障/左转时过滤掉最内侧快车道 `laneIndex === 0`；同时将大型车主动超车触发阈值乘以 `1.8×`，避免重卡频繁变道扰动快车道。
- **路口导向与直行选道（[junctionGuides.js](/apdcephfs_cq12/share_360969/junranlu/human-drive-2d/src/map/junctionGuides.js#L525-L600)、[agentController.js](/apdcephfs_cq12/share_360969/junranlu/human-drive-2d/src/ai/agentController.js#L611-L650)）**：直行通过多车道交叉口时，若 `allowedLaneIndices` 包含多条直行道，大型车优先选择索引最大的最右侧合法直行道；左转或掉头时仍正常提前并入左侧导向道，通过路口驶入新路段后再自动归位右侧。
- **MPPI 温和靠右软代价（[mppi.js](/apdcephfs_cq12/share_360969/junranlu/human-drive-2d/src/ai/mppi.js#L755-L795)）**：对大型车在巡航且无左转/绕障指令时，施加轻量级靠右偏好项 `effRuleW * keepRightWeight * ((laneCount - 1 - laneIndex) / (laneCount - 1)) * 2.4`，并保证不影响 `COMMITTED` 变道跟踪，也不把大车挤向右侧路缘。
- **出生选道与路级适配（[traffic.js](/apdcephfs_cq12/share_360969/junranlu/human-drive-2d/src/sim/traffic.js#L448-L520)、[parallelWorld.js](/apdcephfs_cq12/share_360969/junranlu/human-drive-2d/src/parallel/parallelWorld.js#L615-L695)）**：抽出统一的确定性抽样函数 `pickVehicleType(rng, roadClass, laneInfo, scenario)`：窄支路（`LOCAL`）和紧凑单障碍测试场景限制不生成半挂车与铰接公交，多车道入口刷新时将大型车优先分配到右侧车道，同时按车型总长放大 `canSpawnAt` 与 `hasVehicleAheadInLane` 净空，防止出生重叠。

### 四、并行 Worker 协议与差异化渲染

**1. 并行 Worker 协议扩展**
- 在 [protocol.js](/apdcephfs_cq12/share_360969/junranlu/human-drive-2d/src/parallel/protocol.js#L1-L135) 中将 `VEH_STRIDE` 由 `18` 扩至 `21`，新增 3 个槽位：`vehicleTypeId`、`circleCount`、`trailerTheta`（挂车坐标 `(tx, ty)` 由 `(x, y, theta, trailerTheta, typeSpec)` 即时推算，不额外占用共享内存带宽）；`STALL_STRIDE` 由 `10` 扩至 `13` 以支持放置大型障碍车。
- 在 [simWorker.js](/apdcephfs_cq12/share_360969/junranlu/human-drive-2d/src/parallel/simWorker.js#L255-L360) 与 [parallelWorld.js](/apdcephfs_cq12/share_360969/junranlu/human-drive-2d/src/parallel/parallelWorld.js#L572-L685) 中同步 `vehicleType`、`trailerTheta` 和 `heavyKeepRightEnabled` 开关，确保 Worker 数量热切换时车辆类型与挂车角度无缝迁移。

**2. 差异化渲染与 UI 交互**
- 在 [renderer.js](/apdcephfs_cq12/share_360969/junranlu/human-drive-2d/src/ui/renderer.js#L2269-L2369) 中重构 `drawVehicle()`，拆分为单体车绘制与铰接车绘制（`drawArticulatedVehicle`）：
  - `car`：保留现有乘用车造型；
  - `van`：短车头前挡 + 方正封闭货厢与顶肋；
  - `bus`：长圆角车厢 + 全景前挡 + 两侧连窗带 + 车顶双空调机组；
  - `articulated_bus`：前后双车厢 + 铰链处随 `gamma` 动态形变的深色折叠风琴篷 + 双侧车窗与顶置空调；
  - `semi_truck`：高顶独立牵引车头 + 黑色第五轮鞍座与铰链连接臂 + 双后轴/三轴集装箱挂车（含波纹顶筋、尾部红白反光条、挂车尾端刹车灯与联动转向灯）。
  - 在 `fastMode`（车数 > 60）下简化车顶筋条与阴影细节以维持流畅帧率。
- 在 [index.html](/apdcephfs_cq12/share_360969/junranlu/human-drive-2d/index.html) 和 [main.js](/apdcephfs_cq12/share_360969/junranlu/human-drive-2d/src/main.js) 中新增「主车车型」选择栏（支持实时切换主车为小轿车 / 轻型货车 / 城市客车 / 铰接公交 / 半挂牵引车，默认仍为小轿车保持基准可比性）、车型图例、大车靠右规则开关，并在遥测栏显示当前观察车辆的车型标签（如 `主车 · 半挂牵引车`）。

### 五、分阶段实施顺序与验证标准

1. **阶段一（速度单位制）**：完成 `src/core/units.js` 及 UI 遥测、限速、期望车速滑块改造。
2. **阶段二（车型规格、铰链运动学与渲染）**：落地 `VEHICLE_TYPES`、二节体挂车积分与防折刀、OBB 与多圆几何函数、`drawArticulatedVehicle` 渲染及主车车型切换。
3. **阶段三（AI 全栈与大型车靠右规则）**：升级 DSF、MPPI、60Hz AEB、Hybrid A*、感知、变道状态机靠右归位与路口导向协同，并修复动态空间查询半径。
4. **阶段四（混行车队与多 Worker 协议）**：扩展 `VEH_STRIDE` / `STALL_STRIDE`，贯通单线程与多 Worker 混行生成、规则开关同步与热扩缩容。
5. **阶段五（自动化测试与回归验证）**：
   - 新增单元测试覆盖：速度单位换算、铰链挂车直线/转弯/倒车防折刀运动学、牵引车+挂车双 OBB 及多圆碰撞检测、多车道大型车自动靠右与左转例外、并行协议同步。
   - 运行 `npm test`、`npm run test:decoupling` 与 `npm run verify`（[headless-verify.mjs](/apdcephfs_cq12/share_360969/junranlu/human-drive-2d/tools/headless-verify.mjs)），并在 `metropolis_ring` 与 `urban_grid` 中做专项混行统计，验证大型车靠右车道占比显著高于小型车、无碰撞增加、无转弯压缘/路口死锁、性能保持在原有耗时预算内。

这版方案是否符合预期？确认后我可以立即从阶段一开始逐步编码实现并跑通全部测试。