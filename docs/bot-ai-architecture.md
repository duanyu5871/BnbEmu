# BnBEmu 服务端 Bot AI 架构与算法设计

> 本文档优先描述当前主线采用的新一代服务端 PvP Bot AI 架构（`tactical`，双频分层 + 1ms 连续时间 SIPP + 近场运动学 MPC + 零信任安全护盾）。旧版基于 100ms×82 桶 `BotSpaceTimeGrid` 的架构已冻结迁移至 `src/main/kotlin/bnbemu/server/bot/legacy/`（注册为 `basic` 与 `tactical_legacy` 作为回归与 A/B 对照基线），其原始设计说明完整归档于文末「[附录 A：旧版架构设计归档](#附录-a旧版架构设计归档serverbotlegacy)」。

---

## 1. 新版总体架构与模块边界

新一代战术大脑（`id = "tactical"`）延续「**决策与协议解耦、在线与无头同源、线程隔离、全路径零堆分配**」原则，并在此基础上完成**三阶段结构性重构**：将低频宏观战术规划（默认 15Hz）与高频像素闭环控制/安全护盾（30Hz）彻底分离，下沉复用与权威仿真内核完全一致的像素运动学函数 `SimKinematics`。

```text
┌─────────────────────────────────────────────────────────────────────────┐
│ 运行宿主层（在线 / 离线双端复用同一份 Brain 实现）                         │
│   在线 PvP:  BattleSession ──► BotBattleRunner (BotDriver.kt)           │
│   无头评测:  HeadlessMatchRunner / BattleGymEnv (utils/headless/)       │
└───────────────────────────────┬─────────────────────────────────────────┘
                                │ obs = sim.observationView(slotId)
                                │ intent = brain.decideBattle(obs)
┌───────────────────────────────▼─────────────────────────────────────────┐
│ 契约与注册表层 (server/bot/BotContracts.kt)                              │
│   BattleObservationView (零分配只读视图)                                 │
│   BotBattleIntent(move, placeBomb, useActiveItem, activeItemDir)        │
│   BotBrainRegistry: "dummy" | "basic" | "tactical_legacy" | "tactical"  │
└───────────────┬─────────────────────────────────────────┬───────────────┘
                │ 默认主线 ("tactical")                    │ 冻结基线
┌───────────────▼───────────────────────────────────┐ ┌───▼───────────────┐
│ 新版双频分层大脑 (server/bot/TacticalBotBrain.kt)  │ │ legacy/ (只读归档) │
│                                                   │ │  basic            │
│  [15Hz 事件驱动战术规划层 (replanIntervalMs=60ms)] │ │  tactical_legacy  │
│   ├── model/BotHazardModel   1ms 连续安全时间窗    │ │  (详见附录 A)      │
│   ├── nav/BotSippNavigator   运动学桥接 + SIPP     │ └───────────────────┘
│   ├── planner/TacticalBoxPushPlanner    推箱规划   │
│   ├── planner/TacticalActiveItemPlanner 主动道具   │
│   ├── planner/TacticalBombKickPlanner   战术踢泡   │
│   └── planner/TacticalTankPlanner       坦克与反制 │
│                  │ 产出结构化 MacroPlan            │
│                  ▼ (RAIL/TOUCH_RECT/PUSH/KICK/TANK)│
│  [30Hz 每帧必跑执行与安全层]                        │
│   ├── control/RailMotionController   格心轨道追踪  │
│   ├── 30Hz TANK_FIRE 转向对准与零位移发射微状态机   │
│   ├── control/NearFieldMpcController 近场微树 MPC  │
│   ├── 巡航防抖阻尼（仅非紧迫安全态生效）             │
│   └── control/KinematicSafetyShield  零信任护盾    │
└───────────────────────────────▲───────────────────┘
                                │ 零装箱读取数组 + 同源像素/轨迹纯函数
┌───────────────────────────────┴─────────────────────────────────────────┐
│ 权威仿真与共用物理内核 (server/sim/)                                      │
│   BattleSimulation ──► SimBoard (地形/多耐久箱/火焰/道具/陷阱/铁丝网/钉子) │
│   SimKinematics (step + forEachSweepKickCandidate，与 Bot 像素级同源)     │
│   SimBombTrajectory (traceSlideEnd/resolveSlide/钉子截断/滑行耗时纯函数)  │
└─────────────────────────────────────────────────────────────────────────┘
```

### 1.1 目录与核心文件清单

| 模块 | 职责概要 |
|---|---|
| `SimKinematics` | `BattleSimulation` 与新版 Bot 共用的权威像素运动学纯函数、踢泡前缘扫掠判定 `forEachSweepKickCandidate` 与游标 `SimKinematicCursor` |
| `SimBombTrajectory` | `BattleSimulation` 与新版 Bot 共用的水泡滑行/发射落点、铁丝网穿透回退、固定钉子截断及帧级耗时纯函数与游标 `SimSlideResult` |
| `BotContracts` | `BotBrain`、`BattleObservationView`、`BotBattleIntent`、`BotMoveDirection` 与 `BotBrainRegistry` |
| `BotDriver` | 在线房间与对局调度桥接 `BotBattleRunner` |
| `DummyBotBrain` | `dummy`：协议冒烟与基础靶子极简大脑 |
| `TacticalBotBrain` | `tactical`：双频分层编排器、势场构建、坦克/踢泡/放泡调度与参数类 `TacticalParams` |
| `model/BotHazardModel` | 1ms 连续时间危险模型、双物理占格窗、待发射/待踢泡轨迹推演、`bombChainableFromMs` 未激活免连锁门控与 `32×15` 受火判定 |
| `nav/BotSippNavigator` | 近场同源运动学桥接（含防误踢剪枝与泡前提前刹停） + 远场连续时间安全时间窗寻路（SIPP）统一查询引擎 |
| `planner/TacticalActiveItemPlanner` | 自救针、护盾、飞镖狙爆与弹簧鞋（绝境跳逃 / 战略跨网）规划器 |
| `planner/TacticalBoxPushPlanner` | 可移动箱子破局/救援/避险推箱规划器，输出结构化推箱站位与方向 |
| `planner/TacticalBombKickPlanner` | 全图按能力驱动的踢泡规划器：绝境无解保命破例踢泡（阶段一）、双泡踢钉半身连锁瞬爆、单泡射钉/跨铁丝网放踢及现役泡战术踢击与踢后半身免伤避险（阶段三默认开启） |
| `planner/TacticalTankPlanner` | 跨网炮线势场、双模态坦克进攻（远程炮击/连射/半身射钉早爆 + 0 格贴障落泡）、敌坦威胁场与主动半身卡位截停反制 |
| `control/MacroPlan` | 15Hz 规划层与 30Hz 执行层之间的复用宏动作契约（`IDLE / RAIL_WAYPOINTS / TOUCH_RECT / PUSH_BOX / SELF_BLAST / KICK_BOMB / TANK_FIRE`） |
| `control/RailMotionController` | 30Hz 格心轨道追踪器、贴泡前提前刹停/换轴防误踢、推箱/踢泡/坦克亚格半身对正与碰触框收敛 |
| `control/NearFieldMpcController` | Phase 3 事件驱动近场滚动时域运动学树搜索控制器（含非意图踢泡前 1 帧截断） |
| `control/KinematicSafetyShield` | 每帧最终不可绕过的零信任前向运动学安全护盾（含非意图踢泡重罚拦截、坦克开炮朝向完整性硬锁与绝境护盾兜底） |
| `legacy/` | 冻结的历史实现（`basic`、`tactical_legacy` 及其依赖的 `BotSpaceTimeGrid` 等 6 个文件），禁止改动逻辑 |

### 1.2 新旧架构核心差异

| 维度 | 旧版架构（`legacy/`） | 新版架构（`tactical`） |
|---|---|---|
| **时间与受火精度** | 100ms × 82 桶离散前缀和，存在分桶量化误差与跨桶误叠加 | 1ms 连续半开安全时间窗 + 临界时刻定理 `32×15` 多格面积精确叠加 |
| **同波次连锁模拟** | 单趟按引爆时刻贪心展开 | 两阶段同波次引爆，对齐 `SimBoard` `WAVE_BLOCKED`，避免重复扣箱血 |
| **运动学建模** | 曼哈顿像素近似估算，忽略亚像素余数与拐角辅助滑移 | 直接复用 `SimKinematics`，逐帧像素等价（含余数进位与 `tryAlignOrNudge`） |
| **寻路引擎** | 分散的多套静态/桶化 BFS | 统一收口至 `BotSippNavigator`（近场运动学桥接 + 远场非对称边 SIPP） |
| **规划与执行耦合** | 规划层直接输出裸方向并跨节流帧复用，易过冲进入假安全带 | 15Hz 产出 `MacroPlan`，30Hz 独立执行轨道追踪、近场 MPC 与安全护盾 |
| **近场微操** | 基于静态像素目标 helper，难处理火线边缘探身救援 | 深度 3 事件驱动 `NearFieldMpcController`，支持隔火线 `32px` 安全探手救人/补刀 |
| **最终安全保障** | 依赖规划期检查，抖动或节流帧可能擦火进泡 | `KinematicSafetyShield` 33ms/45ms 抖动前瞻 + 10 帧滚动择优 + 原地 `NONE` / 自动开盾兜底 |

### 1.3 核心工程约束
1. **线程安全**：`HeadlessMatchRunner.runBatch` 按局并发执行，每个 `TacticalBotBrain` 独占私有的 `hazard`、`simHazard`、`navigator`、`pushPlanner`、`activePlanner`、`macroPlan` 与控制器缓冲，零全局可变状态。
2. **虚拟时钟确定性**：全部节流、防卡死、防抖与冷却计时均基于 `obs.nowMs` / `obs.elapsedMs`，无墙钟依赖。
3. **零堆分配与免清零**：热路径 `decideBattle` 全部采用定长原语数组、预缓存 `BotBattleIntent` 实例与输出字段槽；`BotSippNavigator` 通过递增 `searchEpoch` 免去每次搜索的 `Arrays.fill` 开销。
4. **物理像素同源**：`BattleSimulation` 与 `BotHazardModel.stepKinematics` 共用 `SimKinematics.step`（`inline` 零闭包装箱），由单元测试验证在墙体、拐角与水泡间跨多档速度（`1..12`）与变步长（`17 / 30 / 33 / 45ms`）下 1,000 步逐像素一致。

---

## 2. 观测视图与意图契约（`BotContracts.kt`）

`BotContracts.kt` 统一承载在线与离线两端契约：

- **注册表 `BotBrainRegistry`**：默认 ID 为 `"dummy"`，同时注册冻结基线 `"basic"`、`"tactical_legacy"` 与新版主线 `"tactical"`（大小写不敏感）。
- **输出意图 `BotBattleIntent`**：扩展为主动道具闭环所需的四字段不可变数据类（大脑内部预缓存复用实例，避免逐帧分配）：
  - `move: BotMoveDirection`（`NONE / LEFT / UP / RIGHT / DOWN`）
  - `placeBomb: Boolean`
  - `useActiveItem: Boolean`
  - `activeItemDir: BotMoveDirection`（飞镖/弹簧鞋等方向型道具的目标方向；`NONE` 时回退至 `move` 或当前朝向）
- **核心只读观测视图 `BattleObservationView`**：
  - **时序配置**：`bombFuseMs`、`flameWindowMs`、`boxPushHoldMs`、`bombKickDelayMs`（`90ms`）、`defaultLandingFuseMs`、`launchedBombActivationDelayMs` 透传 `SimConfig`，消除硬编码。
  - **火焰与危险**：`dangerAt(r, c)`、`flameRemainingMsAt(r, c)`（`> 0 ⇔ isCellOnFlame`）与 `selfIsPoseOnFlame`。
  - **地形、方向掩码与交互物**：`tileKindAt`、`tileHpAt`、`isPinTileAt`、`moveMaskAt/projectileMaskAt/flameMaskAt`（`TileDirMask`，精确区分可穿铁丝网与 `IceHouse00` 等实心变体）、`obstacleTypeAt`、`isPassableForSlot`、可移动箱子与碎裂动画剩余时长。
  - **槽位属性、坦克态与待踢锁存**：`slotBombCapacity/Max`、`slotBombPower/Max`、`slotSpeedLevel/Base/Max`、`slotIsRiding`、`slotIsTank/selfIsTank`、`slotCanPassBox`、`slotCannotEatItem`、`slotCanKick/Punch/HasShield/NeedleCount`、`slotPendingKickBombId/Row/Col/Dir/RemainingMs` 及装备中的主动道具类型/数量。
  - **实时计时与动作可用态**：`selfMoveRemainderSubPx`、`slotInvulnRemainingMs`、`slotTrappedRemainingMs`、`selfIsSpringJumping`、`selfRideAnimLockRemainingMs`、`selfCanPlaceBombNow`（对齐坦克远程炮口无泡可发射语义），以及 `selfCanUseNeedleNow`、`selfCanUseShieldNow`、`selfCanUseDartNow`。
  - **水泡扩展态**：`bombIsMovingAt`、`bombLandingFuseMsAt`、`bombIsRemoteAt`、`bombIsPendingLaunchAt/RemainingMsAt/DirAt`（坦克 `90ms` 炮口驻留待发射态）以及 `bombActivateRemainingMsAt`（发射泡飞行与落地未激活免连锁剩余毫秒）。

---

## 3. 核心模块与算法设计

### 3.1 同源像素运动学内核：`SimKinematics`

与客户端更新逻辑（`CLIENT_TICK_MS = 30L`，最大单子步 `MAX_SUBSTEP_PX = 16`，`MIN_POS_X = 0`，`MIN_POS_Y = 39`）保持逐像素一致：
- **亚像素余数累积**：`stepPx = (moveRemainderSubPx + effectiveSpeedLevel * clampedDt) / 30`，余数写回 `SimKinematicCursor.moveRemainderSubPx`；输出 `NONE` 时余数清零。
- **碰撞与 `alreadyInCell` 语义**：基于 `40×40` 包围盒，在角色尚未完全脱离当前所踩水泡或可毁块前允许继续移出。
- **贴墙与拐角辅助**：受阻时缩短步长，单侧通畅时触发垂直轴拐角辅助滑移（`tryAlignOrNudge`），顶住可推动箱子时支持垂直轴自动滑齐（`tryAlignTowardMovableBox`）。

### 3.2 1ms 连续时间危险模型：`BotHazardModel`

关键常量：`MAX_HORIZON_MS = 8_000`、`MAX_BOMBS = 64`、`MAX_SAFE_INTERVALS_PER_CELL = 8`、`INF_TIME = 0x3FFFFFFF`、`REMOTE_ASSUMED_MS = 500L`；地形编码覆盖 `TERRAIN_EMPTY`、`TERRAIN_WALL`、`TERRAIN_BOX`、`TERRAIN_BARBED_WIRE`。

1. **两阶段同波次连锁引爆**：支持注入反事实假想泡；将同一毫秒引爆的水泡归入同一 `waveBatch`，通过 `boxLastHitWaveMs` 防止同波次多道水柱重复扣减同一多耐久箱血量，同时向更晚引爆的泡传导连锁提前引爆，并记录箱子摧毁时刻 `boxDestroyMs`。
2. **紧凑安全时间窗（SafeIntervals）**：每格合并当前活跃火焰与 `cellBombMask` 对应的危险区间，生成不相交半开安全区间 `[safeStartMs, safeEndMs)`（大多数安全格仅 1 段 `[0, INF_TIME)`），单格安全查询与最早不安全时刻均为近似 O(1) 且无 100ms 量化误差。
3. **临界时刻定理（`32×15` 精确受火查询）**：角色受火框为 `[posX + 4, posX + 36) × [posY - 15, posY)`（总面积 `480 px²`，命中阈值 `FLAME_HIT_MIN_AREA = 320 px²`）。格心对齐时直接走单格 O(1) 快路径；亚格偏移时展开重叠的 `1..4` 格，仅在 `t = t0Ms` 与覆盖格水泡集合 `cellBombMask` 的阶跃起爆点 `bombExplodeMs[b] ∈ (t0Ms, t1Ms]` 上累计燃烧面积，彻底消除相邻不重叠火焰被分桶误叠加及短暂同时重叠被漏判的问题。
4. **动态通行运动学桥接**：`stepKinematics` 直接调用 `SimKinematics.step`，查询通行性时自动计入目标时刻已消失的水泡与已被炸毁的箱子。

### 3.3 连续时间安全时间窗导航器：`BotSippNavigator`

统一取代旧版分散的 6 套静态/桶化 BFS：
1. **近场同源运动学桥接（Entry Bridges）**：从任意亚格位姿 `(startPosX, startPosY, remSubPx)` 出发，以 `30ms` 步长调用 `stepKinematics` 推演「先归心再出格」「先出格再归心」「归心待机」等微机动，逐帧校验 1ms 精确 `32×15` 受火阈值，并准确区分非对齐跨轨需求 `needCrossRailAlign`。
2. **等待哨兵与起始禁行隔离**：用 `WAIT_DIR_SENTINEL = -2` 显式标记必须在起点等待的路径（仅在 `firstDir == -1` 时写入，避免被第 2 跳覆盖，输出时映射回 `-1`）；同时将返回 `startCell` 的子像素重对齐跳也纳入 `startBlockedMask` 判定，防止绕过防卡死/防抖掩码。
3. **远场连续时间 SIPP**：在 `(cell, safeIntervalIdx)` 状态空间上用零分配二叉最小堆按最早到达毫秒扩展，边转移采用非对称 `32×15` 轨道脱离/踏入偏移（`UP 30/34px`、`DOWN 7/11px`、`L/R 15/26px`）及双格同时燃烧跨界保护。
4. **四大统一查询接口**：
   - `searchTacticalOrEscape`：主战术评分寻路 / 危险逃生寻路，输出首步方向、前两站格心航点、安全出路数与可达格数；
   - `countReachableSafeArea`：评估敌方在给定战术视界内的安全逃生空间（供压缩收益与二连泡封杀评分）；
   - `searchUrgentTrappedTarget`：结合 `trappedRemainingMs`，支持同格与**隔格边缘 `32px` 探身碰触**的紧急救队友/补刀；
   - `computeSafeStandReachability`：输出安全可达站位表，供移动-再放泡、推箱与战略弹簧鞋复用。

### 3.4 双频分层编排：`TacticalBotBrain` 与 `MacroPlan`

每帧入口先处理非活跃/特殊态：死亡直接返回 `IDLE_INTENT`；**受困时**不再盲目跳过，而是立即查询 `activePlanner.shouldUseNeedle(obs)` 决定是否扎自救针；弹簧跳跃或骑乘动画锁定期返回 `IDLE_INTENT`。随后每帧构建 `hazard`，计算当前位姿最早不安全时刻 `curFirstHitboxUnsafeMs` 与危险标志 `selfDangerNow`。

**1) 15Hz 战术规划层（`params.replanIntervalMs = 60L`）**

除周期到期外，满足任一高敏条件会立即唤醒重规划：跨逻辑格、场上水泡数变化、在途飞镖或自身 `selfPendingKickBombId` 待踢锁存变化、受困槽位掩码变化、当前处于 `TOUCH_RECT` 或 `KICK_BOMB` 模式、`obs.selfIsPoseOnFlame`、`curFirstHitboxUnsafeMs <= 950`、按 45ms 抖动步长迈出 `plannedMove` 会进入 950ms 危险带，或已踩上 `RAIL_WAYPOINTS` 的终站航点。

规划结果写入复用的 `MacroPlan`，覆盖七种模式：`IDLE`、`RAIL_WAYPOINTS`（携带 `firstWaypointCell` / `secondWaypointCell`）、`TOUCH_RECT`（携带接近格与目标像素矩形）、`PUSH_BOX`（携带推箱站位格与推动方向）、`SELF_BLAST`（龟速载具安全自炸下马）、`KICK_BOMB`（携带踢泡站位格、目标水泡 ID 与踢击方向）与 `TANK_FIRE`（携带坦克发射位、亚格半身框与瞄准方向）；`pendingPlaceBomb`、`pendingUseActiveItem` 与 `pendingActiveItemDirIdx` 均为单帧消费字段，派发后立即清零以防节流帧重复触发。

`runTacticalPlanner` 按优先级执行：
1. **势场构建**：敌方空地距离 BFS、穿箱加权 Dijkstra（被屏障隔断且持有弹簧鞋或骑坦克时二次开启铁丝网通行）、属性边际道具价值 SPFA、安全距离场 `safeDist`、多箱发育场 `boxYield`、敌方逃生走廊与咽喉封口场、非危险期综合静态格分，以及坦克威胁/炮线势场（`tankPlanner.applyTankTacticalFields`）与踢钉连锁/跨网踢泡多跳炮位势场（`kickPlanner.applyKickTacticalFields`）。
2. **SIPP 基准寻路与踢后半身避险维护**：调用 `searchTacticalOrEscape` 产出基准移动或逃生方案；若刚触发踢向近钉的瞬爆水泡，由 `2.5` `kickPlanner.pollActivePostKickDodge` 优先维持 `< 320 px²` 亚格半身免伤 `TOUCH_RECT`，防止格心 SIPP 误判绝境。
3. **绝境主动道具 / 推箱 / 破例踢泡逃生兜底**：常规路径无解时依次尝试绝境弹簧鞋跳逃、紧急推箱开路、绝境破例踢泡（`planEmergencyEscapeKick`）与保命护盾。
4. **紧急受困交互、龟速下马与高优踢泡连招**：优先冲刺安全营救受困队友或补刀受困敌人（写入 `TOUCH_RECT`，支持隔格 `32px` 探身碰触）；`4.5` 处理龟速载具自炸下马；`4.8` 执行高优主动踢泡与进行中的双泡踢钉半身连锁连招（`HIGH_PRIORITY_KICK_SCORE = 1_350`，先于普通原地放泡截获高杀伤踢钉机会）。
5. **脚下放泡 / 坦克双模态开炮反事实前瞻**：坦克走 `tankPlanner.planTankFireOrMove` 双模态统一规划；步行角色在 `simHazard` 上模拟落泡，校验全部队友与自身真实亚格位姿 100% 可脱身后综合封死、压角、连锁与多箱发育收益决策落泡；`5.2` 评估敌坦连射主动半身卡位反制；`5.4` 评估常规主动战术踢泡（`MIN_ACTIVE_KICK_SCORE = 320`，不受邻泡 `selfOnHazard` 误锁死）。
6. **扩展战术动作（非紧迫安全且未落泡/未踢泡时）**：
   - `5.5` 移动-再放泡（`planMoveToBombSite`）：被封锁或发育期无更好即时落泡点时主动前往高价值放泡位；
   - `5.6` 主动推箱（`pushPlanner.planPushBox`）：未骑穿箱载具且存在可推箱时用于破局、清障或创造救援/补刀通道；
   - `5.7` 主动道具进攻与战略跨网：无误伤前提下触发飞镖狙爆，或在满足隔断条件时规划战略弹簧鞋跨网。

可进化调优参数保留在 `TacticalParams`（含 `replanIntervalMs`、`itemDecayPerStep`、`enemyChaseBase/StepDecay`、`interceptBonus`、`chokepointBonus`、`linePressureBonus`、`boxFarmWeightPct`、放泡各项权重、`obstaclePenalty`、`dirInertiaBonus`、`enableSlowVehicleSelfBlast` 与默认开启的 `enableActiveBombKick = true`）。

### 3.5 主动道具与推箱规划器

- **`TacticalActiveItemPlanner`**：护盾直接依据真实像素 `firstHitboxUnsafeMs(selfPosX, selfPosY)` 而非粗糙单格危险值触发；飞镖狙爆同时校验自身与全部队友的 `32×15` 脚底框不因提前引爆受击；弹簧鞋绝境跳逃按精确毫秒滞空/落地窗口验安全，战略跨网复用 `BotSippNavigator` 安全站位表且以 `!separatedByBarrier` 约束 `entersEnemyOpen` 与 `validWireBreak` 判定。
- **`TacticalBoxPushPlanner`**：复用 `BotSippNavigator` 安全站位表筛选并排序候选推箱点（支持躲避压毁高价值道具与防反复来回推同一箱子），输出结构化 `(standCell, pushDirIdx, firstDir, firstWaypointCell)`。

### 3.6 30Hz 闭环运动控制与巡航防抖

每帧高频执行层严格按顺序运行：**`RailMotionController` → `NearFieldMpcController` → 巡航防抖阻尼 → `KinematicSafetyShield`**。

- **`RailMotionController`**：
  - **格心轨道不变量**：常规换轴前先沿原轴收敛到当前格心轨道（横移锁 `posY = 40r + 39`，纵移锁 `posX = 40c`），从源头避免在逻辑格边界附近过早转向而滑入 `posY ∈ [40r+50, 40r+58]` 垂直假安全带；
  - **跨节流帧航点衔接**：在 60ms 节流窗内踩上 `firstWaypointCell` 格心时当帧切向 `secondWaypointCell`；
  - **推箱对正与碰触框追踪**：`PUSH_BOX` 到达 `standCell` 后以 `30L` 步长校验向精确 `cx`/`cy` 单调收敛且 `[max(0, invulnEndMs), 100]` 安全；`TOUCH_RECT` 负责将像素坐标精确收敛至目标碰触矩形。
- **`NearFieldMpcController`**（[NearFieldMpcController.kt](../src/main/kotlin/bnbemu/server/bot/control/NearFieldMpcController.kt)）：
  - 定长扁平树节点池 `MAX_NODES = 96`、深度 `MAX_DEPTH = 3`、宏步上限 `MACRO_TICKS = 3`（每宏步 `1..3` 帧即 `30..90ms`），常规赶路零开销跳过，`PUSH_BOX` 模式禁用；
  - 仅在两类高微操敏感区激活：① 与受困队友/敌人曼哈顿距离 `<= 72px`（`NEAR_TOUCH_ENGAGE_PX`），用于自然涌现隔火线安全探身 `32px` 救队友与最快补刀；② 尚未落入安全轨道带且周围 `3×3` 格存在活跃火焰或 `<= 600ms` 即将引爆的水柱（`IMMINENT_ENGAGE_MS = 600`，避免短视界 MPC 在 `2,000ms+` 远期水泡上干扰 SIPP 的多跳撤离）；
  - 非危险期（`!selfDangerNow`）禁止 MPC 把 `chosenDir` 覆盖回仍处于生效期的 `blockedDir` 或同水泡数下的 `oscBlockedDir`。
- **巡航防抖阻尼**：仅在 `!macroPlan.isUrgentOrDanger && !selfDangerNow` 且无放泡/主动道具动作时生效，检测小半径短窗口内连续反向翻转并将 `(selfCell, chosenDir)` 临时封锁（绑定 `oscBlockedBombCount`）；不再要求 `onCurrentRail` 以消除非对齐轨道上的巡航抖动。

### 3.7 30Hz 零信任安全护盾：`KinematicSafetyShield`

核心参数：`NOMINAL_TICK_MS = 33L`、`JITTER_TICK_MS = 45L`、`IMMINENT_VETO_MS = 210`、`PULLBACK_TRIGGER_MS = 900`、`ROLLOUT_TICKS = 10`（`330ms`）。作为不可绕过的最终闸门，依次执行：

1. **自杀落泡硬拦截**：严禁在固定钉子格（无敌 `< 650ms`）或当前活跃火焰格（无敌未覆盖残余火焰）落泡。
2. **提出方向前瞻放行（`isDirectionSafeOnRollout`）**：先验证 45ms 抖动上界单步在 `[max(0, invulnEndMs), 210]` 内不踩火，再以 33ms 步长连续推演 `3` 帧（当 `curFirstUnsafeMs < 900` 时扩展至 `8` 帧并附加 `+90ms` 安全裕量，要求 `afterUnsafe > curFirstUnsafeMs`）。由于直接调用 `stepKinematics`，朝墙推摇杆导致的拐角辅助滑入火区会被同步拦截。
3. **五动作 10 帧滚动择优（`evaluateActionRolloutScore`）**：原方向未通过校验或待机时脚底存在未来受火隐患，对 `{-1(NONE), 0, 1, 2, 3}` 执行 10 帧推演择优：
   - 仅当 45ms 单步命中时刻 `jHitMs < curFirstUnsafeMs` 或推演命中时刻 `hitMs < curFirstUnsafeMs`（即**比原地更早**撞火）时给予严厉淘汰惩罚（`-10_000_000L` / `hitMs * 100L - 500_000L`）；
   - 若当前位姿已在 `330ms` 内必爆且候选方向在 `[0, curFirstUnsafeMs)` 未提前踩火（`hitMs >= curFirstUnsafeMs`），跳出循环并按实际命中时刻参与比较，防止单方向直线推演无法表达多格 L 形转弯时把有效逃生方向误杀并钉死原地 `NONE`；
   - `remUnsafe == INF_TIME` 的提前截断要求同时满足 `hitboxFlameAreaAtMs == 0 && tick >= 3`，避免仍在 `< 320 px²` 擦边带时靠第 1 帧早停反超；
   - 近端撤离期（`curFirstUnsafeMs <= 900`）若 `act == preferredDirIdx` 不缩短存活时长且第一步火焰擦边面积未加重（`firstStepArea == 0 || firstStepArea <= curArea`），偏好加分设为 `300L`（高于最大格内中心偏移惩罚 `40 * 5 = 200L`），并对移动动作的未脱险分支对称扣除 `firstStepArea * 10L`；
   - 当 `curFirstUnsafeMs > 900` 时原地 `NONE` 享有 `+50L` 稳定加分，避免安全等待期无意义扭动；当所有回拉方向均会提前踩火时回落至 `NONE (-1)` 原地急停。
4. **MPC 拦截回退与绝境开盾**：在 `TacticalBotBrain` 中，当 `curFirstHitboxUnsafeMs <= 900` 且 MPC 覆盖了有效 `railDirBeforeMpc` 却被护盾拦截为 `NONE` 时，会以 `railDirBeforeMpc` 再过滤一次，避免撤离窗口白白停帧。若最终最优动作在 `0..110ms` 内仍必然受火且持有可用护盾，立即置位 `outForceShield = true` 自动开盾保命。

### 3.8 全图常驻防误踢四层护栏与绝境破例（阶段一）

当角色具备踢泡能力且未骑乘（`obs.selfCanKick && !obs.selfIsRiding`，覆盖 `KICK` 鞋子与 `RED_DEVIL`）且未处于显式 `MacroPlan.Mode.KICK_BOMB` 时，全图常驻启用四层同源防误踢闭环：

1. **同源前缘扫掠检测**：`SimKinematics.forEachSweepKickCandidate` 抽取权威仿真 `tryKickBombsOnMoveSweep` 的 `40×40` 前缘与 `15px` 内缩 `10×10` 中心盒折返前缘判定，`BotHazardModel.didStepTriggerUnintendedKick` / `wouldStepTriggerUnintendedKick` 结合 `SimBombTrajectory` 仅在实际存在静止已激活且至少可滑出 `1` 格的水泡时判定触发。
2. **四层协同防过冲压线误踢**：
   - **`BotSippNavigator`**：防误踢开启时仅允许 `0px` 精确格心跳过入口桥接，逐帧剪除擦踢对角/邻格水泡的切角桥接，并在贴近目标格心最后一步因过冲撞泡时允许提前安全就位；
   - **`RailMotionController`**：同时以 `33ms` 与 `45ms` 步长预检过冲压线风险——贴近可踢水泡前若存在正交 `secondWaypointCell` 立即提前换轴（衔接 `CA.exe` 原版拐角滑齐完成零误踢过弯），否则在泡前平滑输出 `NONE` 刹停；
   - **`NearFieldMpcController`**：`KICK_BOMB / TANK_FIRE` 模式豁免接管，常规宏步展开遇到误踢前 1 帧精确截断；
   - **`KinematicSafetyShield`**：`isDirectionSafeOnRollout` 拒绝直通放行一切单帧误踢动作，转入五动作滚动择优并扣除 `UNINTENDED_KICK_PENALTY = 1_800_000L`（确保任何安全移动与原地 `NONE` 均绝对优于误踢，而真绝境下误踢仍优于直接踩火）。
3. **绝境无解破例踢泡求生（`TacticalBombKickPlanner`）**：当 `!baseFound && selfOnHazard` 且弹簧鞋与推箱逃生均无解时，扫描 `0..3` 步可达站位紧邻的可踢水泡（覆盖 `1×2 / 1×3` 死胡同外泡封门），在 `simHazard` 上推演踢出轨迹校验不坑队友且可打通永久安全路后，显式下发 `MacroPlan.Mode.KICK_BOMB` 破例踢泡脱困。

### 3.9 坦克双模态战术、半身射钉与敌坦连射卡位反制（阶段二）

1. **极高优先级抢坦、弹簧鞋共存与禁自炸下马**：
   - `shouldDismountSlowVehicle` 对 `obs.selfIsTank` 硬豁免返回 `false`，严禁任何基础移速高于坦克的角色触发 `SELF_BLAST` 自炸脱坦；
   - 铁丝网/隔断/钉子/敌坦环境下赋予未骑乘坦克 **`5,200`** 最高梯队估值（常规图 `4,200`），在隔断图豁免 `heldKind == SPRING` 归零与 `avoidOverwriteItem` 屏蔽（骑坦克不覆盖口袋弹簧鞋），并开启坦克跨铁丝网 `walkCost` 与炮线追瞄势场。
2. **对齐真人的 30Hz `TANK_FIRE` 操控、连射驻留锁朝向与护盾同源开炮校验**：
   - 到达发射位且朝向已对准（`selfFacingDir == aimDir`）时输出 **`move = NONE, placeBomb = true`** 零位移精准开火，下一帧立即切入撤离/机动；未对准时要求 `33ms/45ms` 迈步不跨出 `standCell`，在 `simHazard` 验证同帧转射可安全撤离时直接 `(move = aimDir, placeBomb = true)`，否则校验单帧转向落点可发射后再先转向（若贴边入格处转向会跨出 `standCell` 或半身带，自动先向格内深化一步留足余量）；
   - **90ms 炮口驻留期阵位与朝向保持**：坦克发泡后存在 `bombKickDelayMs = 90ms` 待离膛窗口（期间 `selfCanPlaceBombNow == false`），`BotHazardModel` 通过 `extraPlaceAtMs1` 支持驻留期预规划下一发接力炮弹，且 30Hz 状态机在尚有余弹且安全时锁定 `move = NONE` 保持炮口朝向，消除“同帧转射偏轨 `+5px` ↔ 驻留期巡航归轨反拉 `-5px` 翻反朝向”的 4-tick 连射抽搐；
   - **规划与 `KinematicSafetyShield` 同源开炮帧校验（`isTankFireFrameSafe`）**：`TacticalTankPlanner` 与安全护盾共享「1 帧静止/转射 + 后续 `900ms` 窗口直走或单次正交 L 形撤离（每步含 `+60ms` 抖动裕量）」零信任判据，消除近距射钉（`<= 900ms`）在开炮帧被护盾按“原地死站 10 帧”误拉回并撤炮的 30Hz 死循环；若护盾因真实突发近火否决了开炮，大脑立即切回真实 `hazard` 重滤移动，绝不为未发射的反事实假想泡产生回拉；
   - `KinematicSafetyShield` 同时保留**坦克开炮帧朝向完整性硬锁**：一旦最终移动方向导致实际发射朝向偏离预期 `aimDir`，强制置 `outPlaceBomb = false`，杜绝把炮弹反向射入自家逃生通道。
3. **双模态统一评估、对称门槛与亚格半身射钉（`TacticalTankPlanner`）**：
   - 在当前格及 `1..6` 步安全可达站位上统一评估**模态一（远程炮击：跨网连射接力铺排、固定钉子 `< 450ms` 瞬爆狙杀 `+2,800`、撞钉提前引爆铺排泡 `+2,200`）**与**模态二（前方紧邻受阻 0 格退化原地落泡炸箱/封口）**；`!isSelfCell` 的最低门槛取 `max(240, cellSafetyThreshold)` 并叠加目标保持滞回与边缘入格归心兜底，消除跨格边界翻盘横跳；
   - **半身利用**：当近距射击固定钉子导致发射格本身落入瞬爆水柱时，若正交侧邻格安全，自动按精确格界与 `< 320 px²` 面积边界构建留足 `45ms` 转向裕量的半身免伤框，并用 `SimKinematics` 实测对角墙拐角滑移下的可转向性（结合对准后发射轴滞回），实现零抽搐近钉无伤瞬狙。
4. **敌方坦克威胁感知与主动半身卡位截停反制**：
   - 被动场：对敌坦可触发的固定钉子瞬爆十字施加 `-1,400` 警戒惩罚，并对连射走廊死胡同末端降分；
   - 主动卡位（`planEnemyTankBodyBlock`）：当敌坦沿跨网/长通道连射铺排时，步行 Bot 在通过「全程零钉子瞬爆、到站余量 `>= 1,400ms`、正交侧退路完备、`stoppedCell` 注入 `1,800ms` 保守假想泡后 100% 可侧撤」四大硬护栏后，利用 `TOUCH_RECT` 半身探入最前排（优先紧贴铁丝网后第 1 格将敌泡直接挡回敌方半场），一旦截停生效、受火余量 `<= 1,250ms` 或驻留满 `900ms` 立即侧撤。

### 3.10 全图主动战术踢泡与双泡踢钉半身连锁（阶段三）

按 `obs.selfCanKick && !obs.selfIsRiding && !obs.selfIsTank` 全图能力驱动（零地图白名单，`TacticalParams.enableActiveBombKick = true` 默认开启），在保持纯炸箱发育期零无意义误踢的前提下，完整支持主动踢泡进攻与坦克营经典的**踢钉子双泡半身连锁瞬爆**（[TacticalBombKickPlanner.kt](../src/main/kotlin/bnbemu/server/bot/planner/TacticalBombKickPlanner.kt)）：

1. **多跳踢泡炮位势场与 2v2 分道让权（`applyKickTacticalFields`）**：
   - 自动扫描全图固定钉子格（`isPinTile`）四向射线上的单泡直狙位与双泡正交连锁前置位 `C_front`（要求后退格 `C_rear` 通畅且 `C_front` 存在安全正交半身邻格 `C_side`），以及屏障隔断图上的跨铁丝网踢泡压制位；
   - 以 `KICK_FIELD_STEP_DECAY = 110` 沿可达空地向外做多跳 BFS 衰减扩散，引导远端出生点自然寻路就位；2v2 下若队友更靠近或同距槽号更小，自动将该炮位梯度与 `KICK` 地面鞋道具认领分让权，杜绝双人挤入同一窄巷。
2. **双泡踢钉半身连锁三阶段微操状态机（`Stage A → Stage B → Stage C`）**：
   - **亚格几何原理**：角色逻辑格在退过 `C_front` 格心 `20..21px` 时即切入 `C_rear = C_front - kickDir`，而 `B_front` 的第二段 `15px` 内缩 `10×10` 中心碰撞盒在 **`25px`** 处完全释放；此时角色外框仍与 `C_front` 重叠，且 `B_front` 撞钉瞬间连锁引爆 `C_rear` 上的 `B_rear` 时，`C_front` 的正交侧邻格 `C_side`（即使 `d = 1` 贴脸钉）全程零火焰。
   - **Stage A（前格落首泡 + 端到端运动学预演）**：通过 `BotHazardModel` 双反事实水泡（`extraDwellCell1 = C_front` 建模 `[placeAt1, kickReleaseMs)` 驻留阻挡，`extraPlaceAtMs2 = kickTouchMs` 建模后格次泡同波次连锁 `bombExplodeMs[rear] == bombExplodeMs[front]`）校验次泡具备真实边际杀伤/破障收益，并用同源 `SimKinematics` 逐帧跑通「后撤出 `15px` 内缩盒 → 触碰踢泡帧 → `90ms` 待踢期侧滑 → 前泡离膛后前移半身入框」全程零受火（`findVerifiedComboStageARollout`）后，在 `C_front` 落下 `B_front`（从 `C_rear` 进入时仅需半身跨入 `C_front` 近后缘条带即可落泡）。
   - **Stage B（半身退入后格同帧落次泡并踢前泡，`tryContinueInProgressCombo`）**：经 `TOUCH_RECT` 退至 `C_rear` 内 `>= 25px` 待踢带（若侧邻通畅则按动态带宽 `leanSpan + 1 > maxStepPx` 预先向 `C_side` 侧偏 `12..19px` 抢出免伤先手，且不因 `selfCell == frontCell` 期间 `selfCanPlaceBombNow == false` 中断）；到位当帧利用 `BattleSimulation`「先落泡、后移动扫掠」顺序同步输出 `(placeBomb = true, move = kickDir)`，在 `C_rear` 落下 `B_rear` 并同拍触发 `B_front` 的 `90ms` `pendingKick`，同时武装踢后躲避框。
   - **Stage C（锁存触发踢后 `< 320 px²` 半身免伤追踪，`pollActivePostKickDodge`）**：待 `obs.selfPendingKickBombId` 实际锁存或 `B_front` 离格后，切换为 `approachCell = selfCell`、`touchTargetX = -1` 的亚格 `TOUCH_RECT`（豁免 `NearFieldMpcController` 覆写），按单步最大距离缩减轴选择（`safeStepGainTowardBounds`）向前微进并半身探入 `C_side` 免伤框（同时支持标准前格半身带与适配低速贴脸向上踢钉的 `>= 24px` 深侧偏浅前移免伤带，满足 $W_{\text{safe}} \times H_{\text{safe}} \ge 180 > 160\text{ px}^2 \Rightarrow \text{受火面积} \le 300 < 320\text{ px}^2$），直至连锁火焰消散。
3. **现役水泡主动战术踢击、护盾协同与发育零误踢护栏**：
   - 覆盖现役水泡踢钉瞬狙（含踢后半身避险）、跨铁丝网破障/轰炸、封死/压角/空间压缩、加速引爆连锁突袭与受压出路局促（`baseEscapeDirs <= 1`）时的主动排险反踢；
   - 严格门控 `combatValue <= 0 && !crossWireBreakout` 直接否决，且禁止在 2v2 单行道瓶颈走廊乱踢队友近距控线水泡，确保纯炸箱吃道具发育期维持 **`0` 误踢/废踢**；
   - `BotHazardModel.didStepTriggerAllowedKick` 与 `KinematicSafetyShield` 联动放行顶泡触碰帧（`!cursor.moved`），`RailMotionController.trackKickBomb` 仅在会擦踢非目标泡时才归轨以保留半身预偏置，且 `BotHazardModel` 对已锁存 `pendingKick` 采用 `origBlockEnd = max(0, dwellRem - 33)` 精确对齐 `BattleSimulation.step`「先增时钟清待踢泡、再执行移动」的帧序。

---

## 4. 新版测试覆盖与实测 A/B 基准

核心测试位于 `TacticalBotRefactorAbTest.kt`、`BotKickSafetyAndFoundationTest.kt`（阶段一同源轨迹/踢泡扫掠等价性、未激活发射泡时序、全图零误踢与 `1×2` 死胡同破例踢泡求生）、`BotTankTacticsTest.kt`（阶段二隔网持弹簧抢坦与禁自炸、转向开炮与护盾朝向锁、双模态跨网连射/半身射钉/防自杀/贴障炸箱、敌坦连射主动半身卡位反制与坦克图组 A/B 对照）与 `BotActiveBombKickTest.kt`（阶段三全四向及封墙拐角双泡踢钉半身连锁、远端势场导航连招、单格宽无侧邻自杀否决、现役泡踢钉/跨网放踢/受困队友保护否决、默认开启下纯发育零废踢及坦克营步行踢泡 A/B 对照），配合 `BotAiComparisonTest`、`BattleSimulationTest`、`NormalPvpBotTest`、`BotActiveItemTest`、`BotPushMovableBoxTest`、`BotWorldInteractionTest`、`TeammateDeconflictionTest`、`BotRideActionTest` 与 `HeadlessAndGymTest` 组成完整回归矩阵。


### 4.1 关键机制回归测试（`TacticalBotRefactorAbTest`）
- 注册表同时暴露 `tactical` 与冻结基线 `tactical_legacy`。
- `Patrit14` `(261, 57)` 垂直假安全带横擦进泡：`tactical_legacy` 复现进泡，新版主动拉回安全轨道（`posY <= 49`）。
- 假安全带回拉受阻：仅 `LEFT` 安全时强制回拉 `LEFT (0)`；全部方向受阻且当前安全时输出 `NONE (-1)` 原地急停。
- 拐角辅助滑入活跃火焰否决。
- `SimKinematics` 与 `BattleSimulation` 1,000 步逐像素等价校验（速度 `1..12`，步长 `17 / 30 / 33 / 45ms`）。
- `BotHazardModel` 临界时刻定理 1ms 区分不重叠与重叠双格 L 形火焰。
- Phase 3 MPC 站在安全邻格边缘隔火线探身 `32px` 营救火中队友。
- `KinematicSafetyShield` 同泡近端引爆（`880ms` / `316ms`）保留 L 形逃生 `LEFT (0)`，且存在更早活跃火焰时拦截输出 `-1`。
- `Patrit14` `slot=2` 开局双泡 L 形逃生跨步长稳定性：覆盖固定步长 `25..36ms`（12 组）、抖动 `29..32ms`（20 组）与 `24..36ms`（20 组），共 52 组在前 `6,500ms` 内零被困。

### 4.2 新版 `tactical` vs 冻结旧版 `tactical_legacy`

测试地图：`Patrit14`、`Village10`、`Bula00`、`Cemetery04`、`Camp04`（正反换边，`matchTimeoutMs = 90,000ms`，`gameOverDelayMs = 0ms`，`maxTicks = 2,400`）。

| 样本与模式 | 总局数 | 新版胜 : 旧版胜 : 平局 | 击杀比（新:旧） | 受困比（新:旧） | 吞吐 |
|---|---:|---|---:|---:|---:|
| 内置单测 1v1（4 种子） | 40 | `16 : 7 : 17` | `16 : 6` | `7 : 17` | 49,516 ticks/s |
| 内置单测 2v2（4 种子） | 40 | `18 : 0 : 22` | `49 : 8` | `18 : 60` | 20,177 ticks/s |
| 坦克图组 1v1（`Camp01/02/04/08`，3 种子换边） | 24 | `17 : 2 : 5` | — | — | 无头并发批跑 |
| 坦克图组 2v2（`Camp01/02/04/08`，2 种子换边） | 16 | `7 : 0 : 9` | — | — | 无头并发批跑 |
| 主动踢泡步行 1v1（`Camp01/02/04/08` 开局持踢鞋，开启 vs 关闭主动踢泡） | 24 | `13 : 2 : 9` | — | — | 无头并发批跑 |

> 单测 1v1 的 8 场负局中有 4 场集中在 `Bula00`（`0:4:4`），为开局进入 `(4,1)` 死胡同放泡后被对手从 `(4,3)` 封口的确定性战术分支，属后续宏观开局评估优化项。

## 5. 新版演进中的关键踩坑总结

1. **`WAIT_DIR_SENTINEL` 被后续跳覆写与掩码绕过**：`BotSippNavigator` 必须用 `firstDir == -1`（而非 `firstDir < 0`）写入 `-2`，否则第 2 跳会覆盖“原地等待”语义；子像素归位回 `startCell` 的边也必须检查 `startBlockedMask`，否则防抖/防卡死禁行会被绕过。
2. **入口桥接跨轨对齐条件**：`seedEntryStates` 需按主轴正交关系计算 `needCrossRailAlign = (!mainIsVertical && !onSelfRowRail) || (mainIsVertical && !onSelfColRail)`，否则会在特定地形触发 `Camp02` 活锁。
3. **短视界 MPC 与远场 SIPP 拉扯**：`NearFieldMpcController` 推演窗口上限约 270ms；若对 `2,000ms+` 的自家水泡无差别介入，会在 `Camp04` 1v1 反复反向拉扯引发自困。收窄至活跃火焰或 `<= 600ms` 即爆水柱后消除。
4. **单方向安全护盾误杀多格 L 形撤离**：在 `curFirstUnsafeMs <= 900` 且需要“先同火线横移一格再拐弯脱险”时，旧版护盾有两个叠加缺陷：① 10 帧终态因拐角微调产生 `distToCenter` 扣分，且未对 `NONE` 对称计分，导致 `preferredDirIdx` 输给原地等待；② `curFirstUnsafeMs <= 330ms` 时，任何单方向直线推演命中脚下同一颗泡都被直接罚 `-500,000`，把还有转弯空间的 Bot 钉死在原地。改为仅重罚 `hitMs < curFirstUnsafeMs` 并提高同存活时长 `prefBonus` 至 `300L` 后根治。
5. **MPC 拦截回退的生效窗口**：将“MPC 方向被护盾拦截为 `NONE` 后回退 `railDirBeforeMpc`”严格限定在 `curFirstHitboxUnsafeMs <= 900`；放宽到 `2,500ms+` 远端待机期会破坏安全等待稳定性并诱发高频反向抽搐。
6. **勿在 `isDirectionSafeOnRollout` 硬拒 `!cursor.moved`**：顶住可移动箱子触发推动的当帧 `SimKinematics` 会返回 `moved = false`，因此 `!cursor.moved` 仅在滚动重选评分阶段淘汰，不能在直通放行阶段一刀切否决。
7. **坦克近距开炮与护盾/驻留期/半身边界协同防抖**：① 近距射钉使反事实 `simHazard` 落入 `<= 900ms` 回拉窗时，护盾若把 `move = NONE, placeBomb = true` 当作“原地停留 10 帧”否决并回拉撤炮，下一帧在真实 `hazard` 上又转回对准，会触发 30Hz 逐帧鬼畜，必须由规划与护盾共用「1 帧开炮 + 后续撤离」判据并在撤炮时切回真实 `hazard`；② 连射 `90ms` 炮口驻留期内必须保持炮口朝向并带 `extraPlaceAtMs1 = muzzleDwellRemMs` 预规划，否则巡航归心会把刚对准的炮口翻反；③ 半身框转向预检必须调用真实 `SimKinematics`（计入斜邻墙 `tryAlignOrNudge` 滑移）并禁止贴边转向跨出 `standCell`。
8. **双泡踢钉半身连锁的亚格带宽、门控与帧序陷阱**：① 站在水泡邻格准备踢泡或 Stage B 后撤期内 `selfOnHazard` 恒为 `true`，且尚未跨出前泡逻辑格时 `selfCanPlaceBombNow` 因脚下已有前泡而为 `false`，主动踢泡与 Stage B 绝不能用这两个条件一刀切门控；② 后格侧向预偏置带宽度必须满足 `leanSpan + 1 > maxStepPxForSpeed(speedLevel)`，否则特定移速的 `33ms` 离散步长会单步跨过目标区间导致 `gain = 0` 中断预演；③ `BattleSimulation.step` 先增 `nowMs` 并执行 `flushPendingBombKickIfDue`、再执行 `applyMovement`，因此 `BotHazardModel` 对已锁存 `pendingKick` 的原格碰撞结束时刻须取 `max(0, dwellRem - 33)`，且非受困碰触型半身避险 `TOUCH_RECT`（`touchTargetX < 0`）须豁免短视界 MPC 接管，否则会在离膛当帧原地误等 1 帧或在封墙拐角处过冲 `1px` 错失 `150~180ms` 近钉瞬爆逃生窗。

---

## 6. 后续演进方向

原文档规划的 **P1 主动道具闭环（受困自救针/护盾/飞镖/弹簧鞋）、移动-再放泡（Move-Then-Bomb）与可移动箱子主动推箱** 已在当前版本落地。下一阶段高价值方向集中在：

1. **死胡同封口风险感知**：补强放泡反事实前瞻对对手反封唯一出口的评估，优先解决 `Bula00` 1v1 开局 `(4,1)` 被对手从 `(4,3)` 封死的问题。
2. **基于 `TacticalParams` 的自动化进化调优**：依托无头批跑高吞吐（2v2 镜像 ~9.7 万 ticks/s）与 `SimMetricsSink`，采用 CMA-ES / `(μ+λ)-ES` 多图联调权重，在维持低自损下限的同时压低高水平规则 AI 互搏的超时平局率。
3. **动态敌方意图预测（Lead-Targeting）**：由静态假设对手停在当前格升级为预测其最快逃生路径与高价值道具争夺点，提前在咽喉节点落泡截杀。
4. **2v2 团队协同**：引入轻量同队共享黑板或确定性分工哈希，减少双人挤占同一发育通道，支持双人夹击封口与协同掩护救援。
5. **草丛藏泡伏击**：主动利用 `PASSABLE_HIDE` 地形隐藏水泡与进攻走位。
6. **混合架构（规则安全护盾 + 轻量学习策略）**：复用 BattleGymEnv，以 `BotHazardModel` + `KinematicSafetyShield` 作为硬安全 Action Mask，上层接入轻量策略网络或搜索树提升中后期博弈上限。

---

## 附录 A：旧版架构设计归档（`server/bot/legacy/`）

> 本附录完整保留 2026-12-07 重构前的初版架构说明，供排查差异与理解演进背景使用。对应源码已冻结迁移至 `src/main/kotlin/bnbemu/server/bot/legacy/`（其中旧版 `BasicBotBrain` 仍注册为 `"basic"`，旧版 `TacticalBotBrain` 现注册为 `"tactical_legacy"`）。

### A.1 旧版总体架构与模块边界

旧版同样遵循「决策与协议解耦、在线与无头同源、全路径零堆分配」原则：

```text
┌─────────────────────────────────────────────────────────────────────────┐
│ 运行宿主层（在线 / 离线双端复用同一份 Brain 实现）                         │
│   在线 PvP:  BattleSession ──► BotBattleRunner (BotDriver.kt)           │
│   无头评测:  HeadlessMatchRunner / BattleGymEnv (utils/headless/)       │
└───────────────────────────────┬─────────────────────────────────────────┘
                                │ obs = sim.observationView(slotId)
                                │ intent = brain.decideBattle(obs)
┌───────────────────────────────▼─────────────────────────────────────────┐
│ 契约与注册表层 (server/bot/BotContracts.kt)                              │
│   BattleObservationView (零分配只读视图)                                 │
│   BotBattleIntent(move, placeBomb)                                      │
│   BotBrainRegistry: "dummy" | "basic" | "tactical" (现冻结为 legacy)     │
└───────────────────────────────┬─────────────────────────────────────────┘
                                │ 每实例独享复用工作区（无全局可变状态）
┌───────────────────────────────▼─────────────────────────────────────────┐
│ 算法实现层 (原 server/bot/，现已冻结迁至 server/bot/legacy/)              │
│   BotSpaceTimeGrid   —— 共享零分配 82 桶时空危险图 + 双假想泡反事实模拟   │
│   ├── DummyBotBrain     ("dummy")          协议冒烟极简脚本              │
│   ├── BasicBotBrain     ("basic")          基准靶子                     │
│   └── TacticalBotBrain  ("tactical_legacy")进阶可参数化战术大脑          │
└───────────────────────────────▲─────────────────────────────────────────┘
                                │ 零装箱读取原语数组
┌───────────────────────────────┴─────────────────────────────────────────┐
│ 权威仿真内核 (server/sim/)                                               │
│   BattleSimulation ──► SimBoard (地形/耐久/火焰/道具/陷阱)               │
│                     ──► SimSlotState / SimBomb / 像素碰撞与拐角滑动      │
└─────────────────────────────────────────────────────────────────────────┘
```

旧版核心假设是「物理执行完全下沉」：认为 `BattleSimulation.applyMovement` + `tryAlignOrNudgeInPlace` 已统一处理 40×40 碰撞与拐角辅助，因此大脑只需按节流间隔输出离散方向与放泡意图。后续线上实战暴露出在 `32×15` 非对称受火框与 tick 抖动下，缺少同源运动学前瞻与 30Hz 轨道/护盾闭环会导致垂直假安全带横擦入火与拐角滑死，从而催生了主文所述的新版三阶段重构。

### A.2 旧版共享底座：`BotSpaceTimeGrid`（时空危险图）

1. **连锁引爆与多耐久模拟**：
   - 将场上所有活跃泡 + 可选的 1~2 颗假想泡（`extraCell1` / `extraCell2`）装入紧凑槽位池（上限 64 颗）；
   - 按预计引爆时刻从小到大贪心展开：水柱遇墙停、遇箱扣减模拟耐久 `simBoxHp`（归零记录 `boxDestroyMs`）后截断、命中更晚引爆的泡则将其引爆时刻提前（连锁传导）；
   - 后续更晚引爆的水柱可以穿透已被先前水泡炸毁的箱子格。
2. **82 桶 100ms 前缀和（O(1) 区间安全查询）**：
   - 每格记录 64-bit `cellBombMask` 与当前活跃火焰 `cellFlameRemMs`；
   - **安全格 fast-path**：`mask == 0L && fRem == 0` 直接整段清零跳过，大幅提速；
   - 其余格按 100ms 切片生成单调前缀和 `dangerPrefix[cell * 82 + b]`，查询任意区间 `[b0, b1]` 是否安全只需比对 `prefix[b1 + 1] != prefix[b0]`；
   - 配合 `isPassableAt(cell, timeMs, ...)`，时空 BFS 能识别“走到该格时，原来的箱子/水泡刚好已经炸掉可以穿过”。
3. **开发期关键物理修正**：
   - **原地等待免对齐虫洞**：时空 BFS 中如果只在 `mark == START_MARK` 时计入首步对齐时间，会导致“先原地等 1 桶变成 `WAIT_MARK` 再移动”比“立刻移动”耗时更短，令角色走出半格即原地卡死；改为按 `isOriginStart = (cell == startCell && firstDir < 0)` 判定，确保未迈出起始格前等待任意桶数都按首步规则计费。
   - **像素偏移反增耗时**：原生 `basic` 将 `|posX - centerX| + |posY - centerY|` 作为正向惩罚叠加到所有方向的移动耗时上，导致朝目标格走过 14px 后反而被算成“离目标更远”；改为 `firstStepTimeMs(posX, posY, targetRow, targetCol, speedPx)`，按到目标邻格格心的真实剩余曼哈顿像素距离计算耗时。

### A.3 基准靶子：`BasicBotBrain`（`"basic"`）

忠实复现原生 `basic` 的核心决策流程并移除客户端私服硬编码：
1. **势场计算**：多源 BFS 求到地面良性道具距离（`distToItem`）、到敌人空地距离（`distToEnemy`）、穿箱加权 Dijkstra（`walkCost`：空地 1 / 未炸箱 4 / 将炸箱 1）、安全距离场（`safeDist`：以“逃生方向 ≥3 且 300ms 安全”格为种子 BFS）。
2. **时空评分 BFS**：逃生模式强化安全自由度与逃生速度；正常模式融合追敌、补刀、吃道具、直线瞄准、过近避险、炸箱倾向与方向惯性。
3. **救队友专项 BFS**：安全状态下优先 3 秒内安全营救受困队友。
4. **脚下放泡反事实前瞻**：模拟脚下放 1 颗泡，同时校验“不坑死队友 + 自身有逃生路”，按 `200 * 新炸箱 + 12 * 压缩敌人可达格(+40 封死) + 40 * 直接覆盖敌人` 决定是否放泡，附带 `WalkCost` 无效炸箱剪枝。
5. **防卡死**：持续移动超时且像素位移 `< 2px` 时，将 `(cell, dir)` 拉入 1200ms 临时禁行表。

### A.4 旧版战术大脑：`legacy.TacticalBotBrain`（`"tactical_legacy"`）

在 `basic` 之上引入并被新版沿用/升级的六项核心战术思想：
1. **属性感知的道具边际估值 + 环形 SPFA 价值扩散**：按容量/速度/威力当前值与上限动态算分（如第 1→2 颗泡 `2500`、满编 `0`，快被烧毁的道具价值折减），通过带 `bfsInQueue` 位图的环形 SPFA 扩散势场。
2. **多箱发育势场（`buildBoxYieldField`）**：对 1/2/3/4 箱呈非线性梯度赋分（`460 / 960 / 1420 / 1820`），按 `farmNeed ∈ [0..1]` 动态缩放。
3. **敌方逃生走廊预测与咽喉封口（`buildEnemyInterceptField`）+ 控中逼角**：对未受困敌人做 5 格安全走廊 BFS，对出路 `<= 2` 的咽喉格叠加封口分，并加入中心控制与 L 型夹击加分。
4. **1.8s 战术封锁视界 + 双泡连环封杀前瞻**：相对 `basic` 的 ~3.4s 视界改用 1.8s 衡量即时压缩效果；手握 `>= 2` 颗空余泡且单泡压窄敌人至 `<= 8` 格时，利用 `extraCell1 + extraCell2` 前瞻二连泡封死与提前连锁瞬爆收益。
5. **受困交互**：结合 `slotTrappedRemainingMs`，在 `arrivalMs + 250ms < trappedRemainingMs` 且路径安全时优先救队友，其次补刀受困敌人。
6. **P0 观测利用**：避开地面陷阱、利用下马无敌窗口跳过火焰拦截、骑乘穿箱载具时解锁穿箱路径。