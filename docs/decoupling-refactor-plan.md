# HumanDrive 2D 解耦重构计划（逐车一致且独立）

本文档为可独立读取、分阶段或并行执行的重构规范，目标是在保留现有非轨道拟人驾驶能力、零外部依赖与多线程逐比特确定性的前提下，彻底消除路口、变道与跨车状态间的高度耦合。

配套可执行 TDD 验收测试见：[tests/decoupling.spec.mjs](../tests/decoupling.spec.mjs)（运行 `npm run test:decoupling`）。

---

## 1. 背景与当前耦合审计清单

从运行框架看，主车与全部背景车已共享 `AgentController` 类且多线程 Worker 做到了帧级快照隔离；但算法内部仍存在以下三类高度耦合：

### 1.1 跨车 / 全局耦合（违背“逐车一致且独立”）
1. **无灯路口依赖全局时钟 + 坐标哈希协议**：
   - `src/ai/trafficRules.js` (`L530-L531`, `L638-L678`, `L690-L692`) 使用 `simTime` + `jPhaseOff = (Math.round(guideJ.x) * 7 + Math.round(guideJ.y) * 13) % 10` 生成 5 秒周期的 `priorityAxis` / `flipBit`（含 `openCourtesyPhase` / `openPriorityAxis`），本质是隐式同步信号灯。
2. **直接比较仿真器内部字符串 ID 与路口支路索引**：
   - `src/ai/trafficRules.js` (`L566`, `L724`, `L754`) 使用 `o.id < ego.id` / `o.id > ego.id` 破僵。JS 字典序下 `'agent-*' < 'ego'` 恒成立，导致主车永远输给背景车（且 `'agent-10' < 'agent-2'`）。
   - `src/ai/trafficRules.js` (`L674-L678`) 使用 `approachLegIdx < turnGuide.inLegIdx` 依赖场景数组顺序。
3. **有灯路口对向左转硬编码固定地理朝向偏置**：
   - `src/ai/trafficRules.js` (`L556-L561`) 中 `inLeg.dirX < 0 || inLeg.dirY < 0` 强行指定特定地理方向等待。
4. **World 层集中式 3 轮 BFS `redLightWaitSet` 反向注入**：
   - `src/sim/world.js` (`L411-L494`)、`src/parallel/parallelWorld.js` (`L1471-L1522`)、`src/parallel/simWorker.js` (`L353-L430`) 由世界管理器计算全局 `redLightWaitSet` 并注入 `AgentController.planStep`（多线程经 `buffers.redWait`），规划后还反过来覆写 `agent.waitingAtRedLight`。
5. **语义标签泄露与上帝视角查询**：
   - `src/ai/perception.js` (`L172`) 将仿真器内部标签 `isStalled` 透传给决策层，借道绕行（`trafficRules.js` `L238-L294`）依赖 `o.isStalled === true` 而非自身观测静止计时。
   - `src/ai/agentController.js` (`L137-L147`, `L271-L281`, `L473-L525`) 在 60Hz `applySafetyShield` 与 `checkStallAndRecovery` 中直接查询 12m / 22.5m 全量真值 `spatialGrid`，绕过视野角、遮挡、延迟和噪声。

### 1.2 路口结构耦合
1. **引导线耦合信号灯、4 岔拓扑与共享单例**：
   - `src/map/junctionGuides.js` (`L119-L137`) 仅在 `signalized && turnType === 'left' && junction.legs.length === 4 && 正交 && 全单车道` 时生成 `insideLeft` 近心左转弧线。
   - `src/ai/agentController.js` (`L375-L378`) 将可变单例 `JunctionGuideResolver` 挂载在共享 `costmap._junctionResolver` 上。
2. **信号灯绿灯判断硬编码世界正交轴**：
   - `src/sim/trafficLights.js` (`L138-L154`) `isPointAtGreenIntersection` 使用 `Math.abs(fx) > 0.65` / `Math.abs(fy) > 0.65`，无法泛化斜交路口。
3. **6 层重复决策且口径互相打架**：
   - `costmap.js` / `flowfield.js` 的 `junctionCcwZones` 与 `insideLeft` 反向，迫使 `src/ai/mppi.js` (`L535-L537`, `L809-L815`) 写死 `legs.length === 4 && clearSignal` 并把进度奖励从 `3.5` 提到 `18.0`。
   - `src/ai/trafficRules.js` `5C` 用时钟轴向轮转仲裁，而 `src/ai/dsf.js` (`L93-L145`) 重复计算右手优先 / 左转 / 环岛 `priorityMul`。
   - 60Hz `applySafetyShield` (`src/ai/agentController.js` `L599-L645`) 直接使用 15Hz 过期的 `lastRuleCtx.yieldStopDist` 与缓存 `activeStopLines`，中间帧未扣除位移且红变绿存在 1~4 帧延迟。
4. **模块级共享可变临时对象**：
   - `src/ai/trafficRules.js` (`L9-L12`, `L67-L95`) 使用模块级 `_obsJClass`、`_egoLane`、`_obsLane`、`_obsGuideQ`、`_egoGuideQ`、`_predictedGuidePt`，破坏规则评估纯函数隔离性。

### 1.3 变道与借道结构耦合
1. **正面逻辑冲突：`yieldSpeedNotLane` 与 `allowSameDirLaneChange` 互殴**：
   - `src/ai/trafficRules.js` (`L827-L850`) 计算 `yieldSpeedNotLane` 时包含 `slowLeadInLane` 与 `hasYieldStop`，但未排除 `allowSameDirLaneChange`。
   - 导致 `src/ai/mppi.js` (`L629-L651`) 一面给予 `preferredTurnLaneOff` `1.8` 的弱引力，一面施加 `38.0 * laneDrift² + 95.0 * (1 - absProj)` 的锁道重罚，直接按死合法变道与转弯选道。
2. **低速航向锁压制变道起步**：
   - `src/ai/mppi.js` (`L695-L716`) `1e` 在 `s.v < 3.5` 时施加 `260.0 * (1 - absProj)` 航向惩罚，只豁免 `allowOncomingBorrow`，未豁免同向变道。
3. **无状态承诺与跨线抖动**：
   - `src/ai/trafficRules.js` (`L144-L150`, `L794-L795`) 每帧按坐标就近翻转 `lockedLaneOff` / `adjOff`，且 `src/map/junctionGuides.js` (`L404-L415`) 在进框前动态替换 `guide.laneSlot`，跨越虚线瞬间多处状态阶跃。
4. **双车道硬编码**：
   - `costmap.js`、`junctionGuides.js`、`trafficRules.js`、`mppi.js` 全线只支持 `innerOff (0.25 * hw)` / `outerOff (0.75 * hw)`，`mppi.js` (`L394-L395`) 遇故障车时把 `seed 6` 写死为 `inner`。
5. **DSF 并行折扣阶跃与静态窗口检查**：
   - `src/ai/dsf.js` (`L77-L86`) 在 `cosRel > 0.80 && Math.abs(rightDot) > 2.25` 处将横向安全场 `latMul` 从 `1.0` 突变到 `0.48 / 0.66`。
   - `src/ai/trafficRules.js` (`L796-L810`) 只检查邻车道静态窗口 `along ∈ [-14.0, 7.5]`，无连续 TTC 与目标车道前向收益评估。
6. **停止线缓冲魔数分散且不一致**：
   - `scenarios.js` (`1.8`)、`trafficLights.js` (`2.0 / 2.1`)、`trafficRules.js` (`mouthDist + 2.2`)、`agentController.js` (`2.2`)、`mppi.js` (`2.35`) 五处各自定义。

---

## 2. 已确认设计决策与目标架构

- **重构范围**：全量三阶段解耦（去全局耦合 → 变道独立状态机 → 路口单一真相源）。
- **路口引导 (`junctionGuides`)**：保留为单车只读局部地图查询，剥离信号灯、`4` 岔硬编码与共享可变单例，统一与流场/规则/DSF 的职责。
- **无灯路口破僵**：先到优先 + 统一右手优先 + 单车私有确定性随机退让/耐心试探（彻底去除全局时钟、ID 排序、支路索引与朝向偏置，主车与背景车 100% 对等）。
- **感知独立性边界**：决策层去除 `isStalled` 语义直读，改由单车私有 `stationaryMemory` 观测静止时长；60Hz AEB 与 Hybrid A* 改用**感知外推 + `< 6.0m` 360° 近距盲区雷达**。

### 目标 5 层单向逐车管线

```mermaid
flowchart TD
    W["World / Worker 帧快照<br/>(位置速度 + 信号灯公开颜色)"] --> P["Layer 1: HumanPerception<br/>220°视野 + 延迟/噪声 + 私有stationaryMemory + <6m盲区雷达"]
    P --> M["Layer 2: 只读局部地图查询<br/>CostMap N车道查询 + 纯几何 JunctionGuide + 无轴硬编码信号查询"]
    M --> LC["Layer 3A: LaneChangeManager (新模块)<br/>KEEP/PREPARE/COMMITTED/BORROW_* 状态机 + 连续TTC/收益评估"]
    M --> IA["Layer 3B: IntersectionArbiter (trafficRules.js)<br/>通行权单一真相源 + 先到/右手优先 + 私有随机试探破僵"]
    LC -->|"LaneDirective<br/>(targetLaneOff / holdLaneWeight / signal)"| DSF["Layer 4: DSF + MPPI<br/>平滑并行折扣 + 单目标锁道 + 统一弧长/流场推进"]
    IA -->|"stopDirective (含世界坐标stopPoint)<br/>+ obstaclePriorities"| DSF
    DSF --> SH["Layer 5: 60Hz 执行与护盾<br/>感知外推 + <6m盲区雷达 + 实时stopPoint投影 + 实时灯色"]
```

---

## 3. Track 0：冻结共享接口契约（并行开发前提）

在启动并行轨道（Track A / B / C）前，先冻结以下接口与常量契约：

### 3.1 `RULE_GEOMETRY`（`src/core/presets.js`）
统一停止线缓冲、盲区雷达与静止识别阈值：
```js
export const RULE_GEOMETRY = Object.freeze({
  stopLineBuffer: 2.2,        // 停止线前安全停靠缓冲 (m)
  blindSpotRadius: 6.0,       // 360° 近距盲区雷达半径 (m)
  stationaryBlockSec: 1.2,    // 判定静止阻塞物的持续观测阈值 (s)
  stationarySpeedThresh: 0.25,// 静止速度阈值 (m/s)
  stationaryMoveThresh: 0.35, // 静止锚点漂移阈值 (m)
});
```

### 3.2 `PerceivedObstacle` 与 `HumanPerception.update()` 输出（`src/ai/perception.js`）
- 决策字段不再依赖 `isStalled`（`Vehicle.isStalled` 仅保留给 UI 渲染双闪灯与障碍车拖拽工具）。
- 每个感知障碍物携带：
  - `observedStationarySec: number` — 本车私有 `stationaryMemory` 累计的持续静止时长（速度 `< stationarySpeedThresh` 且位移 `< stationaryMoveThresh`）。
  - `isStalled` 不作为规划决策真值透传（保留字段可选为 `undefined`/`false` 以避免误用；或仅在 `HumanPerception` 内部严格剥离）。
- `perception.update()` 除 `vehicles` / `phantoms` / `allObstacles` / `visibleIds` 外，还提供近距 `< blindSpotRadius` 的 `closeRadar` 列表（或在 `applySafetyShield` / `checkStallAndRecovery` 中通过统一辅助方法查询 `< blindSpotRadius` 并按 ID 去重）。
- `stationaryMemory: Map<id, { anchorX, anchorY, dur }>` 为单车私有状态，需支持导出/导入用于 Worker 池扩缩容。

### 3.3 通用 N 车道 `LaneInfo`（`src/map/costmap.js`）
- 新增导出工具函数：
  ```js
  export function getLaneCenterOffset(laneIndex, desiredSign, halfWidth, laneCount) {
    const idx = clamp(laneIndex, 0, Math.max(1, laneCount) - 1);
    return desiredSign * ((idx + 0.5) / Math.max(1, laneCount)) * halfWidth;
  }
  ```
- `sampleLaneInfo(x, y, heading, out, cosHeading, sinHeading)` 新增字段：
  - `laneCount: number`（同向车道数，`>= 1`）
  - `laneWidth: number`（`halfWidth / laneCount`）
  - `laneIndex: number`（`0` 为最内侧靠近中心线，`laneCount - 1` 为最外侧靠路沿）
- 为兼容旧测试与渲染，`innerOff`（`0` 车道中心）与 `outerOff`（`laneCount - 1` 车道中心）保留输出。

### 3.4 `LaneDirective`（新模块 `src/ai/laneChange.js`）
- 导出类 `LaneChangeManager`，状态枚举：
  - `KEEP`：保持当前车道，按需“让速不让道”
  - `PREPARE`：已确认需要变道且预打转向灯，等待安全间隙
  - `COMMITTED`：锁定 `targetLaneIdx`，承诺完成变道直至 `|laneErr| < 0.35m`（或紧急中止并进入 `1.0s` 冷却）
  - `BORROW_WAIT`：单向 1 车道遇静止阻塞物，本车道等待对向清空
  - `BORROW_COMMITTED`：已获准借用对向车道绕行
  - `BORROW_RETURN`：已越过阻塞物，平滑回右道
- `update(ego, costmap, perceived, opts)` 返回 `LaneDirective`：
  ```js
  {
    state,                 // 'KEEP' | 'PREPARE' | 'COMMITTED' | 'BORROW_WAIT' | 'BORROW_COMMITTED' | 'BORROW_RETURN'
    currentLaneIdx,        // number
    targetLaneIdx,         // number
    targetLaneOff,         // number (signed offset)
    holdLaneWeight,        // 0..1；COMMITTED / BORROW_* 时必为 0
    allowLaneDeviation,    // boolean；COMMITTED / BORROW_* 时为 true，用于放宽 1e 航向锁
    allowOncomingBorrow,   // boolean
    useUndirectedFlow,     // boolean
    blockageAhead,         // boolean
    borrowWaitStopDist,    // number (Infinity when inactive)
    desiredTurnSignal,     // -1 | 0 | 1
  }
  ```
- 提供 `getState()` / `setState(snapshot)` / `reset()` 支持 Worker 迁移与 `setGoal`/`relocate` 重置。

### 3.5 `StopDirective` 与 `ObstaclePriority`（`src/ai/trafficRules.js`）
`evaluateTrafficRules(...)` 除兼容旧字段外，作为通行权单一真相源输出：
- `stopDirective`:
  ```js
  {
    active: boolean,
    stopDist: number,             // 规划时刻距离停止点的沿程距离 (m)
    stopPoint: { x, y } | null,   // 世界坐标停止参考点（供 60Hz 护盾实时计算）
    stopDir: { x, y } | null,     // 单位前进方向向量（指向停止点）
    clearTime: number,            // 预计清空时间 (s)
    barrierGain: number,          // MPPI 势垒权重
    reason: string | null,        // 'borrow_wait' | 'oncoming_intruder' | 'roundabout' | 'left_turn' | 'crossing' | 'box_blocked'
  }
  ```
- `obstaclePriorities`: `Map<string, { priorityMul: number, extraFront: number, relation: string }>`（或等价普通对象/数组映射，供 `dsf.js` 直接读取并跳过内部重复规则判定）。

### 3.6 `AgentSnapshot` Worker 序列化契约（`src/parallel/simWorker.js`）
`exportAgents` / `importAgents` 必须完整保存与恢复新增单车私有状态，保证任意时刻扩缩容 Worker 池轨迹逐比特一致：
- `ruleRngState`（`this.ruleRng.getState()`）
- `arbiterState`（`{ standoffSec, creepThreshold, creepTimer, backoffTimer }`）
- `laneChangerState`（`this.laneChanger.getState()`）
- `stationaryMemory`（`Array.from(perception.stationaryMemory.entries())`）
- `lastPlanTime`
- `lastStopDirective`

---

## 4. 分阶段实施规范

### Phase 1：消除跨车 / 全局耦合与感知边界净化
**涉及文件**：`src/core/presets.js`、`src/ai/perception.js`、`src/sim/world.js`、`src/parallel/parallelWorld.js`、`src/parallel/protocol.js`、`src/ai/trafficRules.js`、`src/ai/agentController.js`、`src/parallel/simWorker.js`

1. **统一 `RULE_GEOMETRY`**：在 `src/core/presets.js` 添加并由 `trafficLights.js`、`trafficRules.js`、`mppi.js`、`agentController.js`、`perception.js` 共同引用。
2. **移除 World 层集中式 `redLightWaitSet` 传播**：
   - 删除 `src/sim/world.js` 与 `src/parallel/parallelWorld.js` 中 3 轮全局 BFS 红灯队列计算，移除 `buffers.redWait` 输入广播，停止在规划后覆写 `agent.waitingAtRedLight`。
   - `AgentController.planStep` 仅基于本车可见前车链（最多向前递推 3 车）+ 当前公开红灯停止线本地判定 `waitingAtRedLight`。世界层仅单向读取 `FLAG_WAITING_RED` 累加 `stats.redLightStops`。
3. **去除 `isStalled` 语义透传，构建 `stationaryMemory`**：
   - `HumanPerception.update` 维护 `stationaryMemory`，为每个感知目标输出 `observedStationarySec`，不再依赖仿真器 `isStalled` 作为规划/借道标记。
4. **收口 60Hz AEB 与 Hybrid A* 感知边界**：
   - `applySafetyShield` 改为消费 `lastPerception.vehicles` 按 `simTime - lastPlanTime` 速度外推 + `< blindSpotRadius (6.0m)` 360° 盲区雷达（按 ID 去重），不再扫描 12m 全量真值。
   - `checkStallAndRecovery`（及 Hybrid A* 静态障碍收集）改用感知到的低速目标 + `< 6.0m` 盲区雷达，不再扫描 22.5m 全量真值。
   - 60Hz 红灯护盾直接用当前 `simTime` 查询实时灯色，消除红变绿延迟刹停。
5. **消除全局时钟、ID 字典序与朝向偏置**：
   - 删除 `trafficRules.js` 中 `jPhaseOff`、`courtesyPhase`、`priorityAxis`、`flipBit`、`openCourtesyPhase`、`openPriorityAxis`、`o.id < ego.id`、`o.id > ego.id`、`approachLegIdx <`、`inLeg.dirX < 0` 等全部隐式协调与偏置逻辑。
   - `AgentController` 持有私有 `ruleRng = createRng(this.seed + 313)` 与 `arbiterState`。无灯路口先到优先 → 平手统一右手优先 → 双方均停滞时按私有随机阈值 `creepThreshold ∈ [0.28s, 1.15s]` 试探起步（遇对方先动或已入框即取消并进入随机退让 `backoffTimer`）。
6. **消除 `trafficRules.js` 模块级共享可变对象**：改为接收调用方传入的私有 scratch 对象（如 `agentController._ruleScratch`）。

**常见陷阱**：
- 初态放置的借道测试车辆可能从静止车旁启动，判定借道完成需基于物理相对位置而非 `isStalled`。
- 红灯队列 3 车本地递推时，需按“沿当前方向对齐且距离在排队区间内”递推，避免跨车道误判。

---

### Phase 2：独立变道状态机与通用 N 车道抽象
**涉及文件**：`src/map/costmap.js`、`src/ai/laneChange.js`（新建）、`src/ai/mppi.js`、`src/ai/dsf.js`、`src/ai/trafficRules.js`、`src/ai/agentController.js`

1. **`CostMap` 泛化为 N 车道**：
   - 导出 `getLaneCenterOffset`，`sampleLaneInfo` 输出 `laneCount`、`laneWidth`、`laneIndex`（兼容保留 `innerOff`、`outerOff`）。
   - `sampleSoftCost` 与 `getDirectedStepFactor` 按 `laneCount` 遍历所有同向车道中心计算最小偏离代价。
2. **新建 `src/ai/laneChange.js`（`LaneChangeManager`）**：
   - 实现 `KEEP / PREPARE / COMMITTED / BORROW_WAIT / BORROW_COMMITTED / BORROW_RETURN` 状态机与迟滞承诺。
   - 邻车道安全校验使用连续 TTC 间隙（例如前向/后向追尾 TTC `>= 2.2s` 与最小净距），而非静态 `along ∈ [-14, 7.5]`。
   - 自主慢车超车变道需检查目标车道前向 28m 确实更快且无静止阻塞。
   - `PREPARE` 即输出 `desiredTurnSignal`（提前打灯）；`COMMITTED` / `BORROW_*` 输出 `holdLaneWeight = 0`、`allowLaneDeviation = true`。
   - 变道进入 `COMMITTED` 后锁定 `targetLaneIdx`，直到 `|laneErr| < 0.35m` 回到 `KEEP`（或出现紧急碰撞风险中止并冷却 1.0s），杜绝虚线附近来回翻面。
3. **解除规则互殴并清理 `mppi.js` / `dsf.js` 变道补丁**：
   - `trafficRules.js` 移除变道/借道判定逻辑，不再由 `yieldSpeedNotLane` 压制 `LaneChangeManager` 授权的变道。
   - `mppi.js` 种子与代价评估消费 `laneDirective.targetLaneOff` / `holdLaneWeight` / `allowLaneDeviation`（去除 `inner`/`outer` 硬编码、`seed 6 -> inner` 及 `changingLane && along > 6.0` 硬补丁）。
   - `mppi.js` `1e` 低速航向锁在 `laneDirective.allowLaneDeviation === true` 时平滑放宽（`× 0.12`）。
   - `dsf.js` 将 `isParallelAdj` 横向折扣过渡改为基于 `cosRel` 与 `|rightDot|` 的 C¹ smoothstep 连续函数；按 `o.v` 连续插值障碍物包络，移除 `o.isStalled` 决策分支。

**常见陷阱**：
- `mppi.js` 与 `dsf.js` 仍需保留无 `laneDirective` / 无 `ruleCtx` 时的默认兼容路径，以便既有底层单元测试可直接调用。

---

### Phase 3：路口单一真相源与多层职责收敛
**涉及文件**：`src/map/junctionGuides.js`、`src/sim/trafficLights.js`、`src/ai/trafficRules.js`、`src/ai/dsf.js`、`src/ai/mppi.js`、`src/ai/agentController.js`、`src/parallel/simWorker.js`

1. **净化 `src/map/junctionGuides.js`**：
   - 移除 `costmap._junctionResolver` 单例挂载，改用模块级只读 `WeakMap<junctions, guideCache>` + 调用方私有 `_qOut`。
   - 剥离 `trafficLights`、`simTime`、`signalized`、`legs.length === 4` 特判；转弯弧线仅由道路几何决定（双向单车道近正交左转自然采用非交叉近心平滑弧线，多车道左转保持绕中心大弯）。
   - `pickStraightSlot` 泛化为 `pickLaneIndex`，输出 `preferredLaneIdx`（左转 `0` / 右转 `laneCount - 1` / 直行 `null`）。当 `laneChanger` 处于 `COMMITTED` 时锁定其 `targetLaneIdx`，消除跨虚线引导线阶跃。
2. **泛化 `src/sim/trafficLights.js`**：
   - `isPointAtGreenIntersection` 改为按 `light.approaches` 方向点积匹配，去除 `Math.abs(fx) > 0.65` / `Math.abs(fy) > 0.65` 假设，兼容斜交路口。
3. **合并 `trafficRules.js` 与 `dsf.js` 通行权口径**：
   - `trafficRules.js` 统一输出 `stopDirective`（含世界坐标 `stopPoint` / `stopDir`）与 `obstaclePriorities`。
   - `dsf.js` 优先直接消费 `ruleCtx.obstaclePriorities`（保留无 `ruleCtx` 时的默认运动学包络），删除重复的右手优先/左转/环岛分支。
4. **消除 `flowField` 与 `turnGuide` 互顶 + 修复 60Hz 停止距离过期**：
   - `mppi.js` 删除 `legs.length === 4 && clearSignal` 的 `18.0` 权重点；在路口框内存在有效 `turnGuide` 时平滑切换为沿弧长推进 + 出框衔接流场。
   - `applySafetyShield` 使用当前 `(ego.x, ego.y)` 到 `stopDirective.stopPoint` 的实时投影距离计算刹车减速度，消除 15Hz 采样间隔内的距离漂移。
5. **补全 Worker 序列化**：
   - 在 `src/parallel/simWorker.js` 的 `exportAgents` / `importAgents` / `relocate` / `setGoal` 中同步 `ruleRngState`、`arbiterState`、`laneChangerState`、`stationaryMemory`、`lastPlanTime`、`lastStopDirective`。

---

## 5. 并行执行指南与文件归属矩阵

完成 **Track 0（共享契约与 `RULE_GEOMETRY` 冻结）** 后，以下三条轨道互不重叠，可安全并行开发；全部合入后再由 **Integration Track D** 串联与联调：

| 轨道 | 并行关系 | 独占修改文件 | 核心交付 |
| --- | --- | --- | --- |
| **Track 0** | 前置（串行） | `src/core/presets.js` | 冻结 `RULE_GEOMETRY` 与接口契约 |
| **Track A** | 并行 1/3 | `src/ai/perception.js`, `src/sim/world.js`, `src/parallel/parallelWorld.js`, `src/parallel/protocol.js` | `stationaryMemory`、去 `isStalled` 透传、去 `redLightWaitSet` 集中传播与 `buffers.redWait` |
| **Track B** | 并行 2/3 | `src/map/costmap.js`, `src/ai/laneChange.js`（新建） | 通用 N 车道几何 + `LaneChangeManager` 状态机与 TTC/收益评估 |
| **Track C** | 并行 3/3 | `src/map/junctionGuides.js`, `src/sim/trafficLights.js` | 纯几何 `junctionGuides`（去信号灯/去单例/支持 `laneIndex`）+ 斜交兼容绿灯查询 |
| **Track D** | 收敛集成 | `src/ai/trafficRules.js`, `src/ai/dsf.js`, `src/ai/mppi.js`, `src/ai/agentController.js`, `src/parallel/simWorker.js` | 通行权单一真相源、去全局时钟/ID 偏置、接通 `LaneDirective`/`StopDirective`、60Hz 盲区雷达与实时 `stopPoint`、Worker 状态序列化 |

---

## 6. 进度清单与验证命令

### 进度 Checklist
- [x] **Track 0**：`src/core/presets.js` 新增 `RULE_GEOMETRY`
- [x] **Phase 1 / Track A**：去 `redLightWaitSet`、去 `isStalled` 透传、`stationaryMemory`、`<6m` 盲区雷达、去全局时钟/ID/朝向偏置、去模块级可变 scratch
- [x] **Phase 2 / Track B**：`CostMap` N 车道抽象、`src/ai/laneChange.js`、解除 `yieldSpeedNotLane` 与 `1e` 冲突、DSF 平滑并行过渡
- [x] **Phase 3 / Track C & D**：`junctionGuides` 纯几何、`trafficLights` 斜交支持、`stopDirective`+`obstaclePriorities` 单一真相源、消除 `mppi` 18.0 特判、实时 `stopPoint` 护盾、Worker 全状态序列化
- [x] **最终合入**：将 `tests/decoupling.spec.mjs` 全部转绿（并可按需并入常规 `npm test`）

### 验证命令
```bash
# 运行全部解耦重构专项 TDD 验收测试
npm run test:decoupling

# 按阶段筛选执行
node --test --test-reporter=spec --test-name-pattern="Phase 1" tests/decoupling.spec.mjs
node --test --test-reporter=spec --test-name-pattern="Phase 2" tests/decoupling.spec.mjs
node --test --test-reporter=spec --test-name-pattern="Phase 3" tests/decoupling.spec.mjs

# 回归既有全量单元测试与多场景闭环基准
npm test
npm run verify
```
