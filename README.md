# HumanDrive 2D

零依赖、纯原生 ES Module 实现的 **2D 非轨道拟人自驾多车路网 Demo**，主车与全部背景车辆 **100% 共享同一套 `AgentController` 算法栈**。

不依赖任何路口预铺贝塞尔轨道或状态机脚本，每一辆车均通过以下 5 层管线自主穿过任意异形路口、借道绕行违停车、在建筑盲区前收油探头，并在死锁时调用 Hybrid A* 倒车脱困：

1. **有向 2D Dijkstra 流场导航（含缓存共享）**（`src/map/flowfield.js`、`src/map/costmap.js`）：按车道法定行驶方向加权建图（顺行 `1×`、逆行 `4.5×`），天然引导靠右行驶、左转绕中心大弯与同向多车道选道；多车共享目的地缓存流场。
2. **混合信号灯与非轨道停止线**（`src/sim/trafficLights.js`）：主干道十字配绿波周期红绿灯（含黄灯两难区豁免与全红清空），未过线车辆平滑排队、已进路口正常驶离；中心八角广场、斜交口与对角五岔维持无灯博弈。
3. **人类认知感知层（AABB 建筑裁剪）**（`src/ai/perception.js`）：56 射线 `220°` 视野与建筑遮挡检测、反应延迟环缓冲（含 `< 9.5m` 近距外周反射）、OU 时序感知噪声 + 拐角盲区「幽灵障碍物」。
4. **行车安全场 DSF（含城市路口礼仪）**（`src/ai/dsf.js`）：零堆分配内联双圆势垒 + 随速度拉伸的非对称椭圆风险场，支持**右手优先 / 路口先入优先 / 左转让对向直行 / 双向四车道并行舒适度**。
5. **Informed Colored-Noise MPPI + 60Hz AEB 护盾**（`src/ai/mppi.js`、`src/ai/agentController.js`）：15Hz 错峰调度、前推 `3.04s`，80 条阿克曼轨迹；支持**「全城守法度」实时滑块**调节车流秩序，且遇故障车堵死时自动破例借道。
6. **Hybrid A* 倒车脱困兜底**（`src/ai/hybridAStar.js`）：低速卡滞时搜索正/倒车阿克曼脱困路径（红灯排队时自动冻结卡滞计时）。

## 5 个内置场景
- **城市互联路网 (`urban_grid`，默认)**：`180×120m` 混合控灯城市路网，含 5 处主干道绿波红绿灯、两条**双向四车道主干道（`H1`、`V2`）**、无灯中心八角广场与东北对角捷径；默认 16 辆同算法车（滑块最高 28 辆）。
- **歪斜五岔广场 (`five_way`)**：五条斜角道路汇入不规则开放广场，内部零轨道。
- **违停借道博弈 (`stalled_overtake`)**：双向两车道被故障车堵死，观察对向来车后借道绕行并归位。
- **建筑遮挡盲区路口 (`blind_intersection`)**：拐角大楼紧贴车道，验证盲区幽灵风险触发的提前收油减速。
- **施工自由绕行广场 (`plaza_chaos`)**：斜置施工围挡与横穿车流，适合手动增删/拖动障碍车测试重规划。

## 目录结构
- `index.html` / `style.css` / `src/main.js`：交互页面与控制器（支持「观察车辆」切换任意背景车查看内部感知与规划）
- `src/ai/agentController.js`：主车与全部背景车共用的统一控制器
- `src/core/`：几何数学、OBB SAT 碰撞、车辆与司机性格预设
- `src/map/`：5 场景定义、方向感知软代价场 `CostMap`、带缓存 Dijkstra `FlowField`
- `src/sim/`：阿克曼运动学、同算法车队调度 `TrafficManager`、`SimulationWorld`
- `src/ai/`：感知、DSF、MPPI、Hybrid A*
- `src/ui/renderer.js`：高分屏 Canvas 渲染与全车规划轨迹可视化
- `tests/core.test.mjs`：核心模块与统一架构单元测试
- `tools/headless-verify.mjs`：5 场景 + 24 车扩展性闭环验证脚本

## 运行测试与验证
无需安装任何依赖（Node.js ≥ 20）：

```bash
npm test
npm run verify
npm run bench
```

大规模混行回归与默认性能基准使用环城都会（`metropolis_ring`）。混行回归使用 110 辆车和 80 名行人，覆盖地面、高架及不同信号配置；`npm run bench` 默认对比 110 辆车时的单线程和多 Worker 性能。
