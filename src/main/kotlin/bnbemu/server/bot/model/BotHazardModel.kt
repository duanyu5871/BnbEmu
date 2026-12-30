package bnbemu.server.bot.model

import bnbemu.data.TileDirMask
import bnbemu.data.TileKind
import bnbemu.domain.MAX_SESSION_SLOTS
import bnbemu.server.bot.BattleObservationView
import bnbemu.server.bot.BotMoveDirection
import bnbemu.server.sim.SimBombTrajectory
import bnbemu.server.sim.SimConfig
import bnbemu.server.sim.SimKinematicCursor
import bnbemu.server.sim.SimKinematics
import bnbemu.server.sim.SimSlideResult
import kotlin.math.abs
import kotlin.math.max
import kotlin.math.min

/**
 * 零堆分配、线程隔离的 1ms 连续时间危险与安全时间窗模型（新版战术 Bot 核心时空底座）。
 *
 * 相比旧版 100ms×82 桶 `BotSpaceTimeGrid` 的核心升级：
 * 1. **两阶段同波次引爆一致性**：同一毫秒连锁爆发的多颗水泡不会在同波次内重复削减同一多耐久箱血量，严格对齐 [bnbemu.server.sim.SimBoard] `WAVE_BLOCKED`；
 * 2. **紧凑连续安全时间窗表（SafeIntervals）**：每格直接构建精确到 1ms 的不相交半开安全区间 `[safeStartMs, safeEndMs)`（通常每格仅 1~2 段），
 *    单格任意时间段 `[t0Ms, t1Ms]` 安全判定与最早起火时刻查询均为 O(1) 且零分桶量化误差；
 * 3. **临界时刻定理（Critical-Timestamp `32×15` 受火查询）**：对亚格位姿覆盖的 `1..4` 格按 64-bit `cellBombMask` 并集只检测阶跃起爆点
 *    （`t = t0Ms` 与 `bombExplodeMs[b] in (t0Ms, t1Ms]`），彻底消除跨桶误叠加与 100ms 步长漏判；
 * 4. **同源运动学桥接**：内置 `stepKinematics` 直接复用 [SimKinematics]，自动考虑未来时刻已爆水泡消失与已毁箱子通行。
 */
internal class BotHazardModel {

    var rows: Int = 0
        private set
    var cols: Int = 0
        private set
    var cellCount: Int = 0
        private set

    /** 本轮模拟中活跃水泡总数（含反事实注入泡）。 */
    var bombCount: Int = 0
        private set

    /** 全场最晚火焰结束时刻（相对当前帧 ms）。 */
    var latestEventMs: Int = 0
        private set

    /** 当前棋盘存活可移动箱子总数。 */
    var movableBoxCount: Int = 0
        private set

    var terrain = ByteArray(0)
        private set
    var moveMask = ByteArray(0)
        private set
    var projectileMask = ByteArray(0)
        private set
    var flameMask = ByteArray(0)
        private set
    /** 每格非弹簧滞空存活角色槽位掩码（bit `s` = 槽位 `s` 当前占据该逻辑格）。 */
    var actorSlotsMask = IntArray(0)
        private set
    private var activeActorCount: Int = 0
    private val activeActorSlots = IntArray(MAX_SESSION_SLOTS)
    private val activeActorPosX = IntArray(MAX_SESSION_SLOTS)
    private val activeActorPosY = IntArray(MAX_SESSION_SLOTS)
    var isMovableBox = BooleanArray(0)
        private set
    var hasObstacle = BooleanArray(0)
        private set
    var isPinTile = BooleanArray(0)
    var pinPillarMask = ByteArray(0)
        private set
    var cellFlameRemMs = IntArray(0)
        private set
    var boxDestroyMs = IntArray(0)
        private set
    /**
     * 箱子/正在碎裂箱子解除碰撞阻挡、角色可正式踏入的最早时刻（相对当前帧 ms，[INF_TIME] 表示不会解锁）：
     * - 正在播放 `Broken` 动画的格：等于 `obs.boxBreakRemainingMsAt(r, c)`；
     * - 未来在 `waveTime` 被炸毁的格：等于 `waveTime + boxBreakDurationMs`（时长为 0 时回退 `waveTime + 1`）；
     * - 火焰传播仍看 [boxDestroyMs]（爆炸当帧立即清除挡火标志，对齐 CA.exe `sub_5608CF`）。
     */
    var boxWalkableMs = IntArray(0)
        private set
    private var boxBreakDurationMs = IntArray(0)
    var simBoxHp = IntArray(0)
        private set
    private var boxLastHitWaveMs = IntArray(0)

    /** 指向该格最早起爆的活跃水泡下标（`-1` 表示无在此格引爆的水泡，保持 O(1) 兼容读取）。 */
    var bombAtCell = IntArray(0)
        private set
    /** 64-bit 同格水泡位图（bit `b` = 水泡 `b` 在此格引爆，支持多泡同格不丢失）。 */
    var bombsAtCellMask = LongArray(0)
        private set
    /** 每格最多两段物理水泡碰撞占格时间窗 `[bombBlockStart1, bombBlockEnd1)` 与 `[bombBlockStart2, bombBlockEnd2)`。 */
    var bombBlockStart1 = IntArray(0)
        private set
    var bombBlockEnd1 = IntArray(0)
        private set
    var bombBlockStart2 = IntArray(0)
        private set
    var bombBlockEnd2 = IntArray(0)
        private set
    private var preSlideBombUntilMs = IntArray(0)

    var cellBombMask = LongArray(0)
        private set

    // 每格连续安全时间窗 [safeStartFlat[off+k], safeEndFlat[off+k])，半开区间，单位 ms
    var safeIntervalCount = ByteArray(0)
        private set
    var safeStartFlat = IntArray(0)
        private set
    var safeEndFlat = IntArray(0)
        private set

    val bombId = IntArray(MAX_BOMBS)
    val bombCell = IntArray(MAX_BOMBS)
    val bombPower = IntArray(MAX_BOMBS)
    val bombOwner = IntArray(MAX_BOMBS)
    val bombExplodeMs = IntArray(MAX_BOMBS)
    val bombFlameEndMs = IntArray(MAX_BOMBS)
    /** 水泡可参与波次连锁引爆的最早时刻（ms；坦克炮口驻留期、飞行期及落地未激活窗口内免疫提前连锁）。 */
    val bombChainableFromMs = IntArray(MAX_BOMBS)
    private val bombOriginCell = IntArray(MAX_BOMBS)
    private val bombOriginDwellStartMs = IntArray(MAX_BOMBS)
    private val bombOriginDwellEndMs = IntArray(MAX_BOMBS)
    private val bombLandBlockStartMs = IntArray(MAX_BOMBS)
    private val bombIsPendingLaunch = BooleanArray(MAX_BOMBS)
    private val bombIsMovingNow = BooleanArray(MAX_BOMBS)
    private val bombProcessed = BooleanArray(MAX_BOMBS)
    private val waveBatch = IntArray(MAX_BOMBS)

    private val slideScratch = SimSlideResult()
    private val kickCheckCursor = SimKinematicCursor()
    private val kickSlideScratch = SimSlideResult()

    // 单格构建安全时间窗的零分配工作缓冲
    private val tmpDangerStart = IntArray(MAX_BOMBS + 2)
    private val tmpDangerEnd = IntArray(MAX_BOMBS + 2)

    fun ensureSize(rows: Int, cols: Int) {
        val count = rows * cols
        this.rows = rows
        this.cols = cols
        this.cellCount = count
        if (terrain.size < count) {
            terrain = ByteArray(count)
            moveMask = ByteArray(count)
            projectileMask = ByteArray(count)
            flameMask = ByteArray(count)
            actorSlotsMask = IntArray(count)
            isMovableBox = BooleanArray(count)
            hasObstacle = BooleanArray(count)
            isPinTile = BooleanArray(count)
            pinPillarMask = ByteArray(count)
            cellFlameRemMs = IntArray(count)
            boxDestroyMs = IntArray(count)
            boxWalkableMs = IntArray(count)
            boxBreakDurationMs = IntArray(count)
            simBoxHp = IntArray(count)
            boxLastHitWaveMs = IntArray(count)
            bombAtCell = IntArray(count)
            bombsAtCellMask = LongArray(count)
            bombBlockStart1 = IntArray(count)
            bombBlockEnd1 = IntArray(count)
            bombBlockStart2 = IntArray(count)
            bombBlockEnd2 = IntArray(count)
            preSlideBombUntilMs = IntArray(count)
            cellBombMask = LongArray(count)
            safeIntervalCount = ByteArray(count)
            safeStartFlat = IntArray(count * MAX_SAFE_INTERVALS_PER_CELL)
            safeEndFlat = IntArray(count * MAX_SAFE_INTERVALS_PER_CELL)
        }
    }

    fun cellIndex(row: Int, col: Int): Int = row * cols + col
    fun rowOf(cell: Int): Int = cell / cols
    fun colOf(cell: Int): Int = cell % cols
    fun intervalBase(cell: Int): Int = cell * MAX_SAFE_INTERVALS_PER_CELL

    fun build(
        obs: BattleObservationView,
        extraCell1: Int = -1,
        extraPower1: Int = 1,
        extraFuseMs1: Int = 0,
        extraOwner1: Int = -1,
        extraChainableFromMs1: Int = 0,
        extraDwellCell1: Int = -1,
        extraDwellUntilMs1: Int = 0,
        extraPlaceAtMs1: Int = 0,
        extraCell2: Int = -1,
        extraPower2: Int = 1,
        extraFuseMs2: Int = 0,
        extraOwner2: Int = -1,
        extraPlaceAtMs2: Int = 0,
        pushFromCell: Int = -1,
        pushToCell: Int = -1,
        detonateBombId: Int = -1,
        detonateAtMs: Int = 0,
        kickBombId: Int = -1,
        kickDirIdx: Int = -1,
        kickerSlotId: Int = -1,
        kickDelayOverrideMs: Int = -1,
    ): Boolean {
        val rCount = obs.boardRows
        val cCount = obs.boardCols
        if (rCount <= 0 || cCount <= 0) return false
        ensureSize(rCount, cCount)

        var maxEvent = 0
        var mBoxCount = 0
        var idx = 0
        for (r in 0 until rCount) {
            for (c in 0 until cCount) {
                val kind = obs.tileKindAt(r, c)
                terrain[idx] = when {
                    kind == TileKind.WALL -> TERRAIN_WALL
                    kind == TileKind.BARBED_WIRE -> TERRAIN_BARBED_WIRE
                    kind == TileKind.BREAKING_BOX -> TERRAIN_BREAKING_BOX
                    kind.destructible -> TERRAIN_BOX
                    else -> TERRAIN_EMPTY
                }
                moveMask[idx] = (obs.moveMaskAt(r, c) and TileDirMask.ALL).toByte()
                projectileMask[idx] = (obs.projectileMaskAt(r, c) and TileDirMask.ALL).toByte()
                flameMask[idx] = (obs.flameMaskAt(r, c) and TileDirMask.ALL).toByte()
                actorSlotsMask[idx] = 0
                val movable = kind == TileKind.MOVABLE_BOX
                isMovableBox[idx] = movable
                if (movable) mBoxCount++
                simBoxHp[idx] = if (kind.destructible) obs.tileHpAt(r, c).coerceAtLeast(1) else 0
                boxBreakDurationMs[idx] = if (kind.destructible) obs.boxBreakDurationMsAt(r, c).coerceAtLeast(0) else 0
                boxLastHitWaveMs[idx] = -1
                hasObstacle[idx] = obs.hasObstacleAt(r, c)
                isPinTile[idx] = obs.isPinTileAt(r, c)
                pinPillarMask[idx] = (obs.pinPillarMaskAt(r, c) and TileDirMask.ALL).toByte()
                val fRem = obs.flameRemainingMsAt(r, c).coerceIn(0, MAX_HORIZON_MS)
                cellFlameRemMs[idx] = fRem
                if (fRem > maxEvent) maxEvent = fRem
                if (kind == TileKind.BREAKING_BOX) {
                    val breakRem = obs.boxBreakRemainingMsAt(r, c).coerceIn(1, MAX_HORIZON_MS)
                    boxDestroyMs[idx] = 0
                    boxWalkableMs[idx] = breakRem
                } else {
                    boxDestroyMs[idx] = INF_TIME
                    boxWalkableMs[idx] = INF_TIME
                }
                bombAtCell[idx] = -1
                bombsAtCellMask[idx] = 0L
                bombBlockStart1[idx] = INF_TIME
                bombBlockEnd1[idx] = 0
                bombBlockStart2[idx] = INF_TIME
                bombBlockEnd2[idx] = 0
                preSlideBombUntilMs[idx] = 0
                cellBombMask[idx] = 0L
                idx++
            }
        }
        movableBoxCount = mBoxCount

        // 记录非弹簧滞空存活角色占格位图与 40×40 像素包围盒基准坐标（对齐 CA.exe sub_55E32C / BattleSimulation）
        var aCount = 0
        for (s in 0 until MAX_SESSION_SLOTS) {
            if (!obs.slotHasSeat(s) || !obs.slotIsAlive(s) || obs.slotIsSpringJumping(s)) continue
            val ar = obs.slotGridRow(s)
            val ac = obs.slotGridCol(s)
            if (ar in 0 until rCount && ac in 0 until cCount) {
                actorSlotsMask[ar * cCount + ac] = actorSlotsMask[ar * cCount + ac] or (1 shl s)
            }
            val rawX = obs.slotPosX(s)
            val rawY = obs.slotPosY(s)
            val px: Int
            val py: Int
            if (rawX == 0 && rawY == 0 && (ar != 0 || ac != 0)) {
                px = ac * SimConfig.CELL_PX
                py = ar * SimConfig.CELL_PX + (SimConfig.CELL_PX - 1)
            } else {
                px = rawX
                py = rawY
            }
            activeActorSlots[aCount] = s
            activeActorPosX[aCount] = px
            activeActorPosY[aCount] = py
            aCount++
        }
        activeActorCount = aCount

        // 0) 可选反事实推箱位移
        if (pushFromCell >= 0 || pushToCell >= 0) {
            if (pushFromCell !in 0 until cellCount || pushToCell !in 0 until cellCount || pushFromCell == pushToCell) {
                return false
            }
            if (!isMovableBox[pushFromCell] || terrain[pushToCell] != TERRAIN_EMPTY) {
                return false
            }
            val movedHp = simBoxHp[pushFromCell].coerceAtLeast(1)
            val movedBreakDur = boxBreakDurationMs[pushFromCell]
            terrain[pushFromCell] = TERRAIN_EMPTY
            isMovableBox[pushFromCell] = false
            simBoxHp[pushFromCell] = 0
            boxBreakDurationMs[pushFromCell] = 0
            terrain[pushToCell] = TERRAIN_BOX
            isMovableBox[pushToCell] = true
            simBoxHp[pushToCell] = movedHp
            boxBreakDurationMs[pushToCell] = movedBreakDur
            moveMask[pushToCell] = TileDirMask.ALL.toByte()
            projectileMask[pushToCell] = TileDirMask.ALL.toByte()
            flameMask[pushToCell] = TileDirMask.ALL.toByte()
        }

        // 0.5) 预扫描真实水泡在原格驻留截止时刻，供待发射/待踢水泡按真实起飞时刻判定滑行路径阻挡
        val realBombs = obs.bombCount
        for (i in 0 until realBombs) {
            val br = obs.bombRowAt(i)
            val bc = obs.bombColAt(i)
            if (br !in 0 until rCount || bc !in 0 until cCount) continue
            val cIdx = br * cCount + bc
            val bId = obs.bombIdAt(i)
            val stayUntil = when {
                obs.bombIsPendingLaunchAt(i) ->
                    obs.bombPendingLaunchRemainingMsAt(i).coerceIn(1L, MAX_HORIZON_MS.toLong()).toInt()
                kickBombId >= 0 && bId == kickBombId && kickDirIdx in 0..3 -> {
                    val d = if (kickDelayOverrideMs >= 0) kickDelayOverrideMs else obs.bombKickDelayMs.toInt()
                    d.coerceIn(1, MAX_HORIZON_MS)
                }
                else -> {
                    var pkSlot = -1
                    for (s in 0 until MAX_SESSION_SLOTS) {
                        if (obs.slotPendingKickBombId(s) == bId) {
                            pkSlot = s
                            break
                        }
                    }
                    if (pkSlot >= 0) {
                        obs.slotPendingKickRemainingMs(pkSlot).coerceIn(1L, MAX_HORIZON_MS.toLong()).toInt()
                    } else {
                        val raw = obs.bombRemainingMsAt(i)
                        val total = if (obs.bombIsMovingAt(i)) {
                            raw + if (isPinTile[cIdx]) 0L else obs.bombLandingFuseMsAt(i)
                        } else if (obs.bombIsRemoteAt(i)) {
                            min(raw, REMOTE_ASSUMED_MS)
                        } else {
                            raw
                        }
                        total.coerceIn(1L, MAX_HORIZON_MS.toLong()).toInt()
                    }
                }
            }
            if (stayUntil > preSlideBombUntilMs[cIdx]) {
                preSlideBombUntilMs[cIdx] = stayUntil
            }
        }

        // 1) 装载真实水泡（覆盖静止泡、已锁存 pendingKick 泡、炮口驻留 pendingLaunch 泡、飞行/落地未激活泡）
        var n = 0
        var counterfactualKickApplied = kickBombId < 0
        for (i in 0 until realBombs) {
            if (n >= MAX_BOMBS) break
            val br = obs.bombRowAt(i)
            val bc = obs.bombColAt(i)
            if (br !in 0 until rCount || bc !in 0 until cCount) continue
            val originCell = br * cCount + bc
            val bId = obs.bombIdAt(i)
            val power = obs.bombPowerAt(i).coerceIn(1, 15)
            val owner = obs.bombOwnerAt(i)
            val rawRem = obs.bombRemainingMsAt(i)
            val isMoving = obs.bombIsMovingAt(i)
            val isRemote = obs.bombIsRemoteAt(i)
            val isPendingLaunch = obs.bombIsPendingLaunchAt(i)
            val unactivatedRem = obs.bombActivateRemainingMsAt(i).coerceIn(0L, MAX_HORIZON_MS.toLong()).toInt()

            var finalCell = originCell
            var origBlockCell = -1
            var origBlockEnd = 0
            var landBlockStart = 0
            var effectiveRem: Int
            var chainableFrom: Int

            if (isPendingLaunch) {
                // 态 C：坦克待发射泡（90ms 炮口驻留期内免疫一切连锁，到期按盘面射出）
                val launchRem = obs.bombPendingLaunchRemainingMsAt(i).coerceIn(0L, MAX_HORIZON_MS.toLong()).toInt()
                val launchDir = obs.bombPendingLaunchDirAt(i)
                resolvePreSlide(slideScratch, br, bc, launchDir, launchRem, excludeSlotId = owner)
                if (slideScratch.farRow == br && slideScratch.farCol == bc) {
                    // 前方紧邻被阻挡：若紧邻钉柱带钉面则当帧贴柱瞬爆，否则退化为炮口格原地静止水泡
                    finalCell = originCell
                    effectiveRem = if (isPinTile[originCell] || slideScratch.hitPin) {
                        launchRem
                    } else {
                        (launchRem + obs.bombFuseMs.toInt()).coerceIn(0, MAX_HORIZON_MS)
                    }
                    chainableFrom = launchRem
                } else if (slideScratch.hitPin) {
                    finalCell = slideScratch.simRow * cCount + slideScratch.simCol
                    origBlockCell = originCell
                    origBlockEnd = launchRem
                    landBlockStart = launchRem
                    effectiveRem = (launchRem + slideScratch.travelMs.toInt()).coerceIn(0, MAX_HORIZON_MS)
                    chainableFrom = effectiveRem
                } else {
                    finalCell = slideScratch.simRow * cCount + slideScratch.simCol
                    origBlockCell = originCell
                    origBlockEnd = launchRem
                    landBlockStart = launchRem
                    val travel = slideScratch.travelMs.toInt()
                    val actDelay = max(travel, obs.launchedBombActivationDelayMs.toInt())
                    effectiveRem = (launchRem + actDelay + obs.defaultLandingFuseMs.toInt()).coerceIn(0, MAX_HORIZON_MS)
                    chainableFrom = (launchRem + actDelay).coerceIn(0, MAX_HORIZON_MS)
                }
            } else {
                // 检查是否命中反事实踢泡或已锁存的槽位 pendingKick
                var kickDir = BotMoveDirection.NONE
                var kicker = -1
                var dwellRem = 0
                val isCounterfactualTarget = kickBombId >= 0 && bId == kickBombId
                if (isCounterfactualTarget) {
                    if (kickDirIdx !in 0..3 || isMoving || unactivatedRem > 0) return false
                    kickDir = DIR_ENUMS[kickDirIdx]
                    kicker = kickerSlotId
                    val existingSlot = if (kicker in 0 until MAX_SESSION_SLOTS &&
                        obs.slotPendingKickBombId(kicker) == bId &&
                        obs.slotPendingKickDir(kicker) == kickDir
                    ) {
                        kicker
                    } else {
                        -1
                    }
                    dwellRem = when {
                        kickDelayOverrideMs >= 0 -> kickDelayOverrideMs
                        existingSlot >= 0 -> obs.slotPendingKickRemainingMs(existingSlot).toInt()
                        else -> obs.bombKickDelayMs.toInt()
                    }.coerceIn(0, MAX_HORIZON_MS)
                } else if (!isMoving && unactivatedRem == 0) {
                    for (s in 0 until MAX_SESSION_SLOTS) {
                        if (obs.slotPendingKickBombId(s) == bId) {
                            kickDir = obs.slotPendingKickDir(s)
                            kicker = s
                            dwellRem = obs.slotPendingKickRemainingMs(s).coerceIn(0L, MAX_HORIZON_MS.toLong()).toInt()
                            break
                        }
                    }
                }

                if (kickDir != BotMoveDirection.NONE) {
                    // 态 B：已锁存（或反事实注入）pendingKick 的水泡
                    val explodesBeforeKick = cellFlameRemMs[originCell] > 0 ||
                        isPinTile[originCell] ||
                        rawRem <= dwellRem.toLong()
                    if (explodesBeforeKick) {
                        if (isCounterfactualTarget) return false
                        finalCell = originCell
                        effectiveRem = if (cellFlameRemMs[originCell] > 0 || isPinTile[originCell]) {
                            0
                        } else {
                            rawRem.coerceIn(0L, MAX_HORIZON_MS.toLong()).toInt()
                        }
                        chainableFrom = 0
                    } else {
                        resolvePreSlide(slideScratch, br, bc, kickDir, dwellRem, excludeSlotId = kicker)
                        if (slideScratch.farRow == br && slideScratch.farCol == bc) {
                            if (slideScratch.hitPin) {
                                // 贴柱 0 格踢泡撞上钉柱带钉面：原地延时 300ms 引爆
                                if (isCounterfactualTarget) counterfactualKickApplied = true
                                finalCell = originCell
                                val pointBlankExplode = dwellRem + SimConfig.PIN_PILLAR_POINT_BLANK_KICK_MS.toInt()
                                val origRem = (if (isRemote) min(rawRem, REMOTE_ASSUMED_MS) else rawRem)
                                    .coerceIn(0L, MAX_HORIZON_MS.toLong()).toInt()
                                effectiveRem = min(origRem, pointBlankExplode).coerceIn(0, MAX_HORIZON_MS)
                                chainableFrom = 0
                            } else {
                                if (isCounterfactualTarget) return false
                                finalCell = originCell
                                effectiveRem = (if (isRemote) min(rawRem, REMOTE_ASSUMED_MS) else rawRem)
                                    .coerceIn(0L, MAX_HORIZON_MS.toLong()).toInt()
                                chainableFrom = 0
                            }
                        } else {
                            if (isCounterfactualTarget) counterfactualKickApplied = true
                            finalCell = slideScratch.simRow * cCount + slideScratch.simCol
                            origBlockCell = originCell
                            origBlockEnd = if (isCounterfactualTarget) dwellRem else (dwellRem - 33).coerceAtLeast(0)
                            landBlockStart = origBlockEnd
                            val travel = if (slideScratch.hitPin) {
                                slideScratch.travelMs.toInt()
                            } else {
                                maxOf(obs.bombKickMoveDurationMs.toInt(), slideScratch.travelMs.toInt())
                            }
                            val landFuse = when {
                                slideScratch.hitPin -> 0
                                isRemote -> REMOTE_ASSUMED_MS.toInt()
                                else -> obs.bombLandingFuseMsAt(i).toInt()
                            }
                            // 反事实踢泡按 30ms 仿真步长锁存（不可用 33ms 乐观推迟引爆时刻，否则会误跨邻格残火重叠窗）
                            val latchStepOffset = if (isCounterfactualTarget) 30 else 0
                            effectiveRem = (dwellRem + latchStepOffset + travel + landFuse).coerceIn(0, MAX_HORIZON_MS)
                            chainableFrom = (dwellRem + latchStepOffset + travel).coerceIn(0, MAX_HORIZON_MS)
                        }
                    }
                } else if (isMoving || unactivatedRem > 0) {
                    // 态 D：飞行/滑行中或刚落地尚未激活（< activateAtMs）的水泡——未激活前免连锁，残火不得将其归零
                    val baseRem = if (isMoving) {
                        rawRem + if (isPinTile[originCell]) 0L else obs.bombLandingFuseMsAt(i)
                    } else if (isRemote) {
                        min(rawRem, REMOTE_ASSUMED_MS)
                    } else {
                        rawRem
                    }
                    effectiveRem = baseRem.coerceIn(0L, MAX_HORIZON_MS.toLong()).toInt()
                    val moveRem = if (isMoving) rawRem.coerceIn(0L, MAX_HORIZON_MS.toLong()).toInt() else 0
                    chainableFrom = max(unactivatedRem, moveRem)
                } else {
                    // 态 A：常规静止已激活水泡
                    effectiveRem = when {
                        cellFlameRemMs[originCell] > 0 || isPinTile[originCell] -> 0L
                        isRemote -> min(rawRem, REMOTE_ASSUMED_MS)
                        else -> rawRem
                    }.coerceIn(0L, MAX_HORIZON_MS.toLong()).toInt()
                    chainableFrom = 0
                }
            }

            // 飞镖延时引爆匹配（在 BattleSimulation 中飞镖到期会强制补发 state=1 并立即引爆）
            val finalR = finalCell / cCount
            val finalC = finalCell % cCount
            val pendingDarts = obs.pendingDartCount
            for (d in 0 until pendingDarts) {
                val targetId = obs.pendingDartBombIdAt(d)
                val matched = (targetId != 0xFFFF && targetId == bId) ||
                    (obs.pendingDartRowAt(d) == finalR && obs.pendingDartColAt(d) == finalC)
                if (matched) {
                    val dartRem = obs.pendingDartRemainingMsAt(d).coerceIn(0L, MAX_HORIZON_MS.toLong()).toInt()
                    if (dartRem < effectiveRem) effectiveRem = dartRem
                }
            }
            if (detonateBombId >= 0 && bId == detonateBombId) {
                val forced = detonateAtMs.coerceIn(0, MAX_HORIZON_MS)
                if (forced < effectiveRem) effectiveRem = forced
            }

            registerLoadedBomb(
                bIdx = n,
                bId = bId,
                cell = finalCell,
                power = power,
                owner = owner,
                explodeMs = effectiveRem,
                chainableFromMs = chainableFrom,
                origBlockCell = origBlockCell,
                origBlockEndMs = origBlockEnd,
                landBlockStartMs = landBlockStart,
                isPendingLaunch = isPendingLaunch,
                isMoving = isMoving,
            )
            n++
        }
        if (!counterfactualKickApplied) return false

        // 2) 装载反事实水泡 #1（支持常规原地泡、坦克远程发射泡 extraDwellCell1 与未激活窗口 extraChainableFromMs1）
        if (extraCell1 >= 0) {
            if (n >= MAX_BOMBS || extraCell1 >= cellCount) return false
            if (terrain[extraCell1] != TERRAIN_EMPTY) return false
            val placeAt1 = extraPlaceAtMs1.coerceIn(0, MAX_HORIZON_MS)
            val hasRemoteDwell1 = extraDwellCell1 >= 0 && extraDwellUntilMs1 > placeAt1
            if (hasRemoteDwell1) {
                if (extraDwellCell1 !in 0 until cellCount || preSlideBombUntilMs[extraDwellCell1] > placeAt1) return false
            } else {
                if (preSlideBombUntilMs[extraCell1] > placeAt1) return false
            }
            val chainFrom1 = extraChainableFromMs1.coerceIn(0, MAX_HORIZON_MS)
            val immediateDetonate1 = !hasRemoteDwell1 &&
                (isPinTile[extraCell1] || (chainFrom1 == 0 && cellFlameRemMs[extraCell1] > 0))
            val exp1 = if (immediateDetonate1) 0 else extraFuseMs1.coerceIn(0, MAX_HORIZON_MS)
            val dwellEnd1 = if (hasRemoteDwell1) extraDwellUntilMs1.coerceIn(0, MAX_HORIZON_MS) else 0
            registerLoadedBomb(
                bIdx = n,
                bId = -1,
                cell = extraCell1,
                power = extraPower1.coerceIn(1, 15),
                owner = extraOwner1,
                explodeMs = exp1,
                chainableFromMs = if (immediateDetonate1) 0 else chainFrom1,
                origBlockCell = if (hasRemoteDwell1) extraDwellCell1 else -1,
                origBlockStartMs = if (hasRemoteDwell1) placeAt1 else 0,
                origBlockEndMs = dwellEnd1,
                landBlockStartMs = if (hasRemoteDwell1) dwellEnd1 else placeAt1,
                isPendingLaunch = hasRemoteDwell1,
                isMoving = false,
            )
            n++
        }
        if (extraCell2 >= 0) {
            if (n >= MAX_BOMBS || extraCell2 >= cellCount) return false
            val placeAt2 = extraPlaceAtMs2.coerceIn(0, MAX_HORIZON_MS)
            if (bombsAtCellMask[extraCell2] != 0L || preSlideBombUntilMs[extraCell2] > placeAt2 || terrain[extraCell2] != TERRAIN_EMPTY) {
                return false
            }
            val immediateDetonate2 = isPinTile[extraCell2] || (placeAt2 == 0 && cellFlameRemMs[extraCell2] > 0)
            val exp2 = if (immediateDetonate2) {
                placeAt2
            } else {
                extraFuseMs2.coerceIn(0, MAX_HORIZON_MS)
            }
            registerLoadedBomb(
                bIdx = n,
                bId = -1,
                cell = extraCell2,
                power = extraPower2.coerceIn(1, 15),
                owner = extraOwner2,
                explodeMs = exp2,
                chainableFromMs = if (immediateDetonate2) 0 else placeAt2,
                origBlockCell = -1,
                origBlockEndMs = 0,
                landBlockStartMs = placeAt2,
                isPendingLaunch = false,
                isMoving = false,
            )
            n++
        }

        bombCount = n
        val flameMs = obs.flameWindowMs.toInt().coerceIn(100, 3_000)

        // 3) 按引爆波次（同一 waveTime 的水泡连同满足 waveTime >= bombChainableFromMs 的被连锁水泡归入同一 BFS 波次）展开
        while (true) {
            var waveTime = INF_TIME
            for (i in 0 until n) {
                if (!bombProcessed[i] && bombExplodeMs[i] < waveTime) {
                    waveTime = bombExplodeMs[i]
                }
            }
            if (waveTime == INF_TIME) break

            var head = 0
            var tail = 0
            for (i in 0 until n) {
                if (!bombProcessed[i] && bombExplodeMs[i] == waveTime) {
                    bombProcessed[i] = true
                    waveBatch[tail++] = i
                }
            }

            while (head < tail) {
                val bIdx = waveBatch[head++]
                val center = bombCell[bIdx]
                val power = bombPower[bIdx]
                val bit = 1L shl bIdx
                cellBombMask[center] = cellBombMask[center] or bit

                // 同格叠放的其他已激活水泡（waveTime >= bombChainableFromMs）同波次一并连锁引爆
                var centerBombs = bombsAtCellMask[center]
                while (centerBombs != 0L) {
                    val other = centerBombs.countTrailingZeroBits()
                    centerBombs = centerBombs and (centerBombs - 1L)
                    if (!bombProcessed[other] && waveTime >= bombChainableFromMs[other]) {
                        bombExplodeMs[other] = waveTime
                        bombProcessed[other] = true
                        waveBatch[tail++] = other
                    }
                }

                val cr = center / cCount
                val cc = center % cCount
                for (d in 0 until 4) {
                    val dr = DIR_DR[d]
                    val dc = DIR_DC[d]
                    var prevIdx = center
                    for (dist in 1..power) {
                        val prevFMask = flameMask[prevIdx].toInt() and TileDirMask.ALL
                        if (!TileDirMask.allowsExit(prevFMask, d)) break
                        val nr = cr + dr * dist
                        val nc = cc + dc * dist
                        if (nr !in 0 until rCount || nc !in 0 until cCount) break
                        val ncIdx = nr * cCount + nc
                        val t = terrain[ncIdx]
                        if (t == TERRAIN_WALL) break

                        // 若该格是本波次之前尚未炸穿的箱子：阻断本波次水柱，且同波次仅扣减 1 点耐久
                        if (t == TERRAIN_BOX && (simBoxHp[ncIdx] > 0 || boxDestroyMs[ncIdx] == waveTime)) {
                            cellBombMask[ncIdx] = cellBombMask[ncIdx] or bit
                            if (boxLastHitWaveMs[ncIdx] != waveTime && simBoxHp[ncIdx] > 0) {
                                boxLastHitWaveMs[ncIdx] = waveTime
                                simBoxHp[ncIdx]--
                                if (simBoxHp[ncIdx] == 0 && waveTime < boxDestroyMs[ncIdx]) {
                                    boxDestroyMs[ncIdx] = waveTime
                                    val dur = boxBreakDurationMs[ncIdx]
                                    boxWalkableMs[ncIdx] = if (dur > 0) {
                                        (waveTime + dur).coerceAtMost(MAX_HORIZON_MS)
                                    } else {
                                        (waveTime + 1).coerceAtMost(MAX_HORIZON_MS)
                                    }
                                }
                            }
                            break
                        }

                        val dstFMask = flameMask[ncIdx].toInt() and TileDirMask.ALL
                        if (!TileDirMask.allowsEnter(dstFMask, d)) break

                        cellBombMask[ncIdx] = cellBombMask[ncIdx] or bit
                        var cellBombs = bombsAtCellMask[ncIdx]
                        while (cellBombs != 0L) {
                            val other = cellBombs.countTrailingZeroBits()
                            cellBombs = cellBombs and (cellBombs - 1L)
                            if (!bombProcessed[other] && waveTime >= bombChainableFromMs[other]) {
                                bombExplodeMs[other] = waveTime
                                bombProcessed[other] = true
                                waveBatch[tail++] = other
                            }
                        }
                        prevIdx = ncIdx
                    }
                }
            }
        }

        // 3.5) 按连锁结算后的最终 bombExplodeMs 回填 bombAtCell 与每格双物理碰撞占格时间窗
        for (i in 0 until n) {
            val expMs = bombExplodeMs[i]
            val endMs = (expMs + flameMs).coerceAtMost(MAX_HORIZON_MS)
            bombFlameEndMs[i] = endMs
            if (endMs > maxEvent) maxEvent = endMs

            val c = bombCell[i]
            val curRep = bombAtCell[c]
            if (curRep < 0 || expMs < bombExplodeMs[curRep]) {
                bombAtCell[c] = i
            }
            val origC = bombOriginCell[i]
            if (origC >= 0) {
                addBombBlockWindow(origC, bombOriginDwellStartMs[i], min(bombOriginDwellEndMs[i], expMs))
            }
            addBombBlockWindow(c, bombLandBlockStartMs[i], expMs)
        }
        latestEventMs = maxEvent

        // 4) 为每格构建不相交连续安全时间窗 [safeStartMs, safeEndMs)
        buildSafeIntervals()
        return true
    }

    private fun registerLoadedBomb(
        bIdx: Int,
        bId: Int,
        cell: Int,
        power: Int,
        owner: Int,
        explodeMs: Int,
        chainableFromMs: Int,
        origBlockCell: Int,
        origBlockStartMs: Int = 0,
        origBlockEndMs: Int,
        landBlockStartMs: Int,
        isPendingLaunch: Boolean,
        isMoving: Boolean,
    ) {
        bombId[bIdx] = bId
        bombCell[bIdx] = cell
        bombPower[bIdx] = power
        bombOwner[bIdx] = owner
        bombExplodeMs[bIdx] = explodeMs
        bombChainableFromMs[bIdx] = chainableFromMs
        bombOriginCell[bIdx] = origBlockCell
        bombOriginDwellStartMs[bIdx] = origBlockStartMs
        bombOriginDwellEndMs[bIdx] = origBlockEndMs
        bombLandBlockStartMs[bIdx] = landBlockStartMs
        bombIsPendingLaunch[bIdx] = isPendingLaunch
        bombIsMovingNow[bIdx] = isMoving
        bombProcessed[bIdx] = false
        bombsAtCellMask[cell] = bombsAtCellMask[cell] or (1L shl bIdx)
        val prev = bombAtCell[cell]
        if (prev < 0 || explodeMs < bombExplodeMs[prev]) {
            bombAtCell[cell] = bIdx
        }
    }

    private fun addBombBlockWindow(cell: Int, startMs: Int, endMs: Int) {
        val s = startMs.coerceAtLeast(0)
        val e = endMs.coerceAtMost(MAX_HORIZON_MS)
        if (e <= s) return
        val s1 = bombBlockStart1[cell]
        val e1 = bombBlockEnd1[cell]
        if (e1 <= s1) {
            bombBlockStart1[cell] = s
            bombBlockEnd1[cell] = e
            return
        }
        if (s <= e1 && e >= s1) {
            if (s < s1) bombBlockStart1[cell] = s
            if (e > e1) bombBlockEnd1[cell] = e
            return
        }
        val s2 = bombBlockStart2[cell]
        val e2 = bombBlockEnd2[cell]
        if (e2 <= s2) {
            if (s < s1) {
                bombBlockStart2[cell] = s1
                bombBlockEnd2[cell] = e1
                bombBlockStart1[cell] = s
                bombBlockEnd1[cell] = e
            } else {
                bombBlockStart2[cell] = s
                bombBlockEnd2[cell] = e
            }
            return
        }
        if (s < s2) bombBlockStart2[cell] = s
        if (e > e2) bombBlockEnd2[cell] = e
    }

    private fun resolvePreSlide(
        out: SimSlideResult,
        fromRow: Int,
        fromCol: Int,
        dir: BotMoveDirection,
        slideStartMs: Int,
        excludeSlotId: Int,
    ) {
        SimBombTrajectory.resolveSlide(
            out = out,
            fromRow = fromRow,
            fromCol = fromCol,
            dir = dir,
            width = cols,
            height = rows,
            canProjectileStep = { r0, c0, r1, c1, dirIdx -> canProjectileStep(r0, c0, r1, c1, dirIdx) },
            isWalkable = { r, c -> isWalkableAt(r, c, slideStartMs) },
            isBarbedWire = { r, c -> terrain[r * cols + c] == TERRAIN_BARBED_WIRE },
            isPinTile = { r, c -> isPinTile[r * cols + c] },
            hasActiveBomb = { r, c -> preSlideBombUntilMs[r * cols + c] > slideStartMs },
            hasObstacle = { r, c -> hasObstacle[r * cols + c] },
            hasBlockingActor = { r0, c0, r1, c1 -> hasBlockingActorForSlide(r0, c0, r1, c1, excludeSlotId) },
            isPinPillarHit = { r, c, dirIdx -> isPinPillarHit(r, c, dirIdx) },
        )
    }

    fun isPinPillarHit(pillarRow: Int, pillarCol: Int, moveDirIndex: Int): Boolean {
        if (pillarRow !in 0 until rows || pillarCol !in 0 until cols || moveDirIndex !in 0..3) return false
        val mask = pinPillarMask[pillarRow * cols + pillarCol].toInt() and TileDirMask.ALL
        return mask != TileDirMask.NONE && TileDirMask.hitsPinPillarFace(mask, moveDirIndex)
    }

    private fun buildSafeIntervals() {
        for (cell in 0 until cellCount) {
            val base = cell * MAX_SAFE_INTERVALS_PER_CELL
            val mask = cellBombMask[cell]
            val fRem = cellFlameRemMs[cell]
            if (mask == 0L && fRem <= 0) {
                safeStartFlat[base] = 0
                safeEndFlat[base] = INF_TIME
                safeIntervalCount[cell] = 1
                continue
            }

            // 收集所有半开危险窗 [dStart, dEnd)（对应闭区间燃烧 [start, end] -> [start, end + 1)）
            var dCount = 0
            if (fRem > 0) {
                tmpDangerStart[0] = 0
                tmpDangerEnd[0] = fRem + 1
                dCount = 1
            }
            var remMask = mask
            while (remMask != 0L) {
                val bIdx = remMask.countTrailingZeroBits()
                remMask = remMask and (remMask - 1L)
                val ds = bombExplodeMs[bIdx]
                val de = bombFlameEndMs[bIdx] + 1
                // 插入排序（dCount 极小，绝大多数 <= 3）
                var pos = dCount
                while (pos > 0 && ds < tmpDangerStart[pos - 1]) {
                    tmpDangerStart[pos] = tmpDangerStart[pos - 1]
                    tmpDangerEnd[pos] = tmpDangerEnd[pos - 1]
                    pos--
                }
                tmpDangerStart[pos] = ds
                tmpDangerEnd[pos] = de
                dCount++
            }

            // 合并重叠/紧邻危险窗，同时在 [0, INF_TIME) 上写出补集安全窗
            var sCount = 0
            var curDs = tmpDangerStart[0]
            var curDe = tmpDangerEnd[0]
            if (curDs > 0) {
                safeStartFlat[base] = 0
                safeEndFlat[base] = curDs
                sCount = 1
            }
            for (i in 1 until dCount) {
                val ns = tmpDangerStart[i]
                val ne = tmpDangerEnd[i]
                if (ns <= curDe) {
                    if (ne > curDe) curDe = ne
                } else {
                    if (sCount < MAX_SAFE_INTERVALS_PER_CELL - 1) {
                        safeStartFlat[base + sCount] = curDe
                        safeEndFlat[base + sCount] = ns
                        sCount++
                    }
                    curDs = ns
                    curDe = ne
                }
            }
            if (curDe < INF_TIME) {
                safeStartFlat[base + sCount] = curDe
                safeEndFlat[base + sCount] = INF_TIME
                sCount++
            }
            safeIntervalCount[cell] = sCount.toByte()
        }
    }

    // ========================================================================
    // 单格 1ms 精确安全/危险查询（全 O(1)）
    // ========================================================================

    /** 单格在闭区间 `[t0Ms, t1Ms]` 内是否全程无火。 */
    fun isCellSafeMsRange(cell: Int, t0Ms: Int, t1Ms: Int): Boolean {
        if (cell !in 0 until cellCount) return false
        if (t1Ms < t0Ms) return true
        val tStart = t0Ms.coerceAtLeast(0)
        val tEnd = t1Ms.coerceAtLeast(tStart)
        val base = cell * MAX_SAFE_INTERVALS_PER_CELL
        val cnt = safeIntervalCount[cell].toInt()
        for (k in 0 until cnt) {
            if (tStart >= safeStartFlat[base + k] && tEnd < safeEndFlat[base + k]) {
                return true
            }
        }
        return false
    }

    fun isCellUnsafeMsRange(cell: Int, t0Ms: Int, t1Ms: Int): Boolean =
        !isCellSafeMsRange(cell, t0Ms, t1Ms)

    fun isCellUnsafeAtMs(cell: Int, tMs: Int): Boolean =
        !isCellSafeMsRange(cell, tMs, tMs)

    fun isCellUnsafeEver(cell: Int): Boolean {
        if (cell !in 0 until cellCount) return true
        if (latestEventMs <= 0) return false
        return !(safeIntervalCount[cell].toInt() == 1 && safeStartFlat[cell * MAX_SAFE_INTERVALS_PER_CELL] == 0)
    }

    /**
     * 返回单格在闭区间 `[t0Ms, t1Ms]` 内最早起火的整数毫秒时刻；全程安全返回 [INF_TIME]。
     */
    fun firstCellUnsafeMs(cell: Int, t0Ms: Int, t1Ms: Int = MAX_HORIZON_MS): Int {
        if (cell !in 0 until cellCount) return t0Ms.coerceAtLeast(0)
        if (t1Ms < t0Ms) return INF_TIME
        val tStart = t0Ms.coerceAtLeast(0)
        val base = cell * MAX_SAFE_INTERVALS_PER_CELL
        val cnt = safeIntervalCount[cell].toInt()
        for (k in 0 until cnt) {
            val s = safeStartFlat[base + k]
            val e = safeEndFlat[base + k]
            if (tStart < s) {
                // tStart 落在该安全窗之前的危险窗内
                return tStart
            }
            if (tStart < e) {
                // tStart 落在该安全窗内，最早起火时刻即为安全窗右端点 e
                return if (e <= t1Ms) e else INF_TIME
            }
        }
        return tStart
    }

    /** 查找包含 `tMs` 的安全窗下标 `0 until count`；若 `tMs` 正处于火焰中返回 `-1`。 */
    fun findSafeIntervalContaining(cell: Int, tMs: Int): Int {
        if (cell !in 0 until cellCount || tMs < 0) return -1
        val base = cell * MAX_SAFE_INTERVALS_PER_CELL
        val cnt = safeIntervalCount[cell].toInt()
        for (k in 0 until cnt) {
            if (tMs >= safeStartFlat[base + k] && tMs < safeEndFlat[base + k]) {
                return k
            }
        }
        return -1
    }

    // ========================================================================
    // 亚格像素 `32×15` 临界时刻 1ms 精确受火查询
    // ========================================================================

    /** 计算位姿 `(posX, posY)` 在精确时刻 `tMs` 的 `32×15` 脚底受火重叠面积（px²，半开交集）。 */
    fun hitboxFlameAreaAtMs(posX: Int, posY: Int, tMs: Int): Int {
        if (rows <= 0 || cols <= 0) return SimConfig.FLAME_HITBOX_AREA
        val t = tMs.coerceAtLeast(0)
        val cellPx = SimConfig.CELL_PX
        if (posX % cellPx == 0 && (posY - (cellPx - 1)) % cellPx == 0) {
            val c = SimConfig.pixelToGridCol(posX, cols)
            val r = SimConfig.pixelToGridRow(posY, rows)
            return if (isCellUnsafeAtMs(r * cols + c, t)) SimConfig.FLAME_HITBOX_AREA else 0
        }
        return SimConfig.flameOverlapArea(posX, posY, rows, cols) { r, c ->
            isCellUnsafeAtMs(r * cols + c, t)
        }
    }

    fun isHitboxUnsafeAtMs(
        posX: Int,
        posY: Int,
        tMs: Int,
        minArea: Int = SimConfig.FLAME_HIT_MIN_AREA,
    ): Boolean = hitboxFlameAreaAtMs(posX, posY, tMs) >= minArea

    /**
     * **临界时刻定理**：返回位姿 `(posX, posY)` 在闭区间 `[t0Ms, t1Ms]` 内首次出现 `32×15` 受火面积 `>= minArea` 的精确毫秒；
     * 若整个 `[t0Ms, t1Ms]` 内任意时刻受火面积均 `< minArea`，返回 [INF_TIME]。
     */
    fun firstHitboxUnsafeMs(
        posX: Int,
        posY: Int,
        t0Ms: Int,
        t1Ms: Int = MAX_HORIZON_MS,
        minArea: Int = SimConfig.FLAME_HIT_MIN_AREA,
    ): Int {
        if (rows <= 0 || cols <= 0) return t0Ms.coerceAtLeast(0)
        if (t1Ms < t0Ms) return INF_TIME
        val tStart = t0Ms.coerceAtLeast(0)
        val tEnd = t1Ms.coerceAtLeast(tStart)
        val cellPx = SimConfig.CELL_PX

        // 格心对齐 O(1) 快路径
        if (posX % cellPx == 0 && (posY - (cellPx - 1)) % cellPx == 0) {
            val c = SimConfig.pixelToGridCol(posX, cols)
            val r = SimConfig.pixelToGridRow(posY, rows)
            return if (minArea <= SimConfig.FLAME_HITBOX_AREA) {
                firstCellUnsafeMs(r * cols + c, tStart, tEnd)
            } else {
                INF_TIME
            }
        }

        val left = posX + SimConfig.FLAME_HITBOX_OFFSET_X
        val top = posY + SimConfig.FLAME_HITBOX_OFFSET_Y
        val right = left + SimConfig.FLAME_HITBOX_WIDTH
        val bottom = top + SimConfig.FLAME_HITBOX_HEIGHT
        val minCol = Math.floorDiv(left, cellPx).coerceAtLeast(0)
        val maxCol = Math.floorDiv(right - 1, cellPx).coerceAtMost(cols - 1)
        val minRow = Math.floorDiv(top, cellPx).coerceAtLeast(0)
        val maxRow = Math.floorDiv(bottom - 1, cellPx).coerceAtMost(rows - 1)
        if (minCol > maxCol || minRow > maxRow) return INF_TIME

        // 展开最多 4 格重叠区域（纯栈上局部变量，零分配）
        var activeCells = 0
        var cIdx0 = -1
        var cArea0 = 0
        var cIdx1 = -1
        var cArea1 = 0
        var cIdx2 = -1
        var cArea2 = 0
        var cIdx3 = -1
        var cArea3 = 0
        var maxPossibleArea = 0
        var unionMask = 0L

        for (c in minCol..maxCol) {
            val cellLeft = c * cellPx
            val overlapW = minOf(right, cellLeft + cellPx) - maxOf(left, cellLeft)
            if (overlapW <= 0) continue
            for (r in minRow..maxRow) {
                val cellTop = r * cellPx
                val overlapH = minOf(bottom, cellTop + cellPx) - maxOf(top, cellTop)
                if (overlapH <= 0) continue
                val cellIdx = r * cols + c
                if (isCellSafeMsRange(cellIdx, tStart, tEnd)) continue
                val area = overlapW * overlapH
                maxPossibleArea += area
                unionMask = unionMask or cellBombMask[cellIdx]
                when (activeCells) {
                    0 -> { cIdx0 = cellIdx; cArea0 = area }
                    1 -> { cIdx1 = cellIdx; cArea1 = area }
                    2 -> { cIdx2 = cellIdx; cArea2 = area }
                    else -> { cIdx3 = cellIdx; cArea3 = area }
                }
                activeCells++
            }
        }

        // 所有非安全重叠格即便同时着火也不足阈值（例如假安全带外单侧仅探入 <=21px 宽或 <=9px 高）
        if (maxPossibleArea < minArea) return INF_TIME

        // 仅单格危险且该格重叠面积 >= minArea（最常见的垂直假安全带场景）
        if (activeCells == 1) {
            return firstCellUnsafeMs(cIdx0, tStart, tEnd)
        }

        fun areaAt(t: Int): Int {
            var sum = 0
            if (isCellUnsafeAtMs(cIdx0, t)) sum += cArea0
            if (activeCells > 1 && isCellUnsafeAtMs(cIdx1, t)) sum += cArea1
            if (activeCells > 2 && isCellUnsafeAtMs(cIdx2, t)) sum += cArea2
            if (activeCells > 3 && isCellUnsafeAtMs(cIdx3, t)) sum += cArea3
            return sum
        }

        // 临界点 1：区间起点 tStart
        if (areaAt(tStart) >= minArea) return tStart

        // 临界点 2：区间 (tStart, tEnd] 内所有关联水泡的精确起爆毫秒
        var bestT = tEnd + 1
        var remMask = unionMask
        while (remMask != 0L) {
            val bIdx = remMask.countTrailingZeroBits()
            remMask = remMask and (remMask - 1L)
            val expT = bombExplodeMs[bIdx]
            if (expT in (tStart + 1) until bestT) {
                if (areaAt(expT) >= minArea) {
                    bestT = expT
                }
            }
        }
        return if (bestT <= tEnd) bestT else INF_TIME
    }

    fun isHitboxUnsafeMsRange(
        posX: Int,
        posY: Int,
        t0Ms: Int,
        t1Ms: Int,
        minArea: Int = SimConfig.FLAME_HIT_MIN_AREA,
    ): Boolean = firstHitboxUnsafeMs(posX, posY, t0Ms, t1Ms, minArea) != INF_TIME

    fun isHitboxUnsafeEver(
        posX: Int,
        posY: Int,
        fromMs: Int = 0,
        minArea: Int = SimConfig.FLAME_HIT_MIN_AREA,
    ): Boolean {
        if (latestEventMs < fromMs || latestEventMs <= 0) return false
        return firstHitboxUnsafeMs(posX, posY, fromMs, latestEventMs, minArea) != INF_TIME
    }

    // ========================================================================
    // 动态地形通行与同源运动学步进
    // ========================================================================

    fun isWalkableAt(row: Int, col: Int, timeMs: Int): Boolean {
        if (row !in 0 until rows || col !in 0 until cols) return false
        val idx = row * cols + col
        return when (terrain[idx]) {
            TERRAIN_EMPTY -> true
            TERRAIN_BOX, TERRAIN_BREAKING_BOX -> timeMs >= boxWalkableMs[idx]
            else -> false
        }
    }

    fun isDestructibleAt(row: Int, col: Int, timeMs: Int): Boolean {
        if (row !in 0 until rows || col !in 0 until cols) return false
        val idx = row * cols + col
        val t = terrain[idx]
        return (t == TERRAIN_BOX || t == TERRAIN_BREAKING_BOX) && timeMs < boxWalkableMs[idx]
    }

    fun hasActiveBombAt(row: Int, col: Int, timeMs: Int): Boolean {
        if (row !in 0 until rows || col !in 0 until cols) return false
        return hasActiveBombAtCell(row * cols + col, timeMs)
    }

    fun hasActiveBombAtCell(cell: Int, timeMs: Int): Boolean {
        if (cell !in 0 until cellCount) return false
        val s1 = bombBlockStart1[cell]
        val e1 = bombBlockEnd1[cell]
        if (timeMs in s1 until e1) return true
        val s2 = bombBlockStart2[cell]
        val e2 = bombBlockEnd2[cell]
        return timeMs in s2 until e2
    }

    /**
     * 计算从邻格出发踏入 `cell`（耗时 `stepMs`）时，避开 `cell` 全部水泡物理阻挡窗口的最早出发时刻（`>= arriveMs`）。
     */
    fun earliestBombUnblockedDepMs(cell: Int, arriveMs: Int, stepMs: Int): Int {
        if (cell !in 0 until cellCount) return arriveMs
        var dep = arriveMs
        val s1 = bombBlockStart1[cell]
        val e1 = bombBlockEnd1[cell]
        if (e1 > s1 && dep < e1 && dep + stepMs > s1) {
            dep = if (bombAtCell[cell] >= 0 && e1 == bombExplodeMs[bombAtCell[cell]]) e1 + 1 else e1
        }
        val s2 = bombBlockStart2[cell]
        val e2 = bombBlockEnd2[cell]
        if (e2 > s2 && dep < e2 && dep + stepMs > s2) {
            dep = if (bombAtCell[cell] >= 0 && e2 == bombExplodeMs[bombAtCell[cell]]) e2 + 1 else e2
        }
        return dep
    }

    fun hasAliveActorAt(row: Int, col: Int, excludeSlotId: Int = -1, excludeSlotId2: Int = -1): Boolean {
        if (row !in 0 until rows || col !in 0 until cols) return false
        var mask = actorSlotsMask[row * cols + col]
        if (mask == 0) return false
        if (excludeSlotId in 0 until 32) {
            mask = mask and (1 shl excludeSlotId).inv()
        }
        if (excludeSlotId2 in 0 until 32) {
            mask = mask and (1 shl excludeSlotId2).inv()
        }
        return mask != 0
    }

    /**
     * 对齐 CA.exe `sub_55E32C`：检查是否有任意未排除的非滞空存活角色，其 `40×40` 像素包围盒
     * 与目标格 `(toRow, toCol)` 重叠且未与上一格 `(fromRow, fromCol)` 重叠。
     */
    fun hasBlockingActorForSlide(
        fromRow: Int,
        fromCol: Int,
        toRow: Int,
        toCol: Int,
        excludeSlotId: Int = -1,
        excludeSlotId2: Int = -1,
    ): Boolean {
        for (i in 0 until activeActorCount) {
            val s = activeActorSlots[i]
            if (s == excludeSlotId || s == excludeSlotId2) continue
            if (SimBombTrajectory.isActorBoxBlockingStep(
                    posX = activeActorPosX[i],
                    posY = activeActorPosY[i],
                    fromRow = fromRow,
                    fromCol = fromCol,
                    toRow = toRow,
                    toCol = toCol,
                )
            ) {
                return true
            }
        }
        return false
    }

    fun canProjectileStep(fromRow: Int, fromCol: Int, toRow: Int, toCol: Int, dirIndex: Int): Boolean {
        if (fromRow !in 0 until rows || fromCol !in 0 until cols) return false
        if (toRow !in 0 until rows || toCol !in 0 until cols) return false
        val fromMask = projectileMask[fromRow * cols + fromCol].toInt() and TileDirMask.ALL
        if (!TileDirMask.allowsExit(fromMask, dirIndex)) return false
        val toMask = projectileMask[toRow * cols + toCol].toInt() and TileDirMask.ALL
        return TileDirMask.allowsEnter(toMask, dirIndex)
    }

    fun canFlameStep(fromRow: Int, fromCol: Int, toRow: Int, toCol: Int, dirIndex: Int): Boolean {
        if (fromRow !in 0 until rows || fromCol !in 0 until cols) return false
        if (toRow !in 0 until rows || toCol !in 0 until cols) return false
        val fromMask = flameMask[fromRow * cols + fromCol].toInt() and TileDirMask.ALL
        if (!TileDirMask.allowsExit(fromMask, dirIndex)) return false
        val toIdx = toRow * cols + toCol
        val t = terrain[toIdx]
        if (t == TERRAIN_WALL || (t == TERRAIN_BOX && simBoxHp[toIdx] > 0)) return false
        val toMask = flameMask[toIdx].toInt() and TileDirMask.ALL
        return TileDirMask.allowsEnter(toMask, dirIndex)
    }

    /**
     * 使用当前危险模型状态（地形方向掩码、时间 `timeMs` 水泡/碎箱占位与存活角色占位）推演水泡沿 `dir` 的滑行/发射轨迹。
     */
    fun resolveSlideAt(
        out: SimSlideResult,
        fromRow: Int,
        fromCol: Int,
        dir: BotMoveDirection,
        timeMs: Int = 0,
        excludeSlotId: Int = -1,
        excludeSlotId2: Int = -1,
        extraActorBlockedCell: Int = -1,
    ) {
        SimBombTrajectory.resolveSlide(
            out = out,
            fromRow = fromRow,
            fromCol = fromCol,
            dir = dir,
            width = cols,
            height = rows,
            canProjectileStep = { r0, c0, r1, c1, dirIdx -> canProjectileStep(r0, c0, r1, c1, dirIdx) },
            isWalkable = { r, c -> isWalkableAt(r, c, timeMs) },
            isBarbedWire = { r, c -> terrain[r * cols + c] == TERRAIN_BARBED_WIRE },
            isPinTile = { r, c -> isPinTile[r * cols + c] },
            hasActiveBomb = { r, c -> hasActiveBombAt(r, c, timeMs) },
            hasObstacle = { r, c -> hasObstacle[r * cols + c] },
            hasBlockingActor = { r0, c0, r1, c1 ->
                (extraActorBlockedCell >= 0 && r1 * cols + c1 == extraActorBlockedCell) ||
                    hasBlockingActorForSlide(r0, c0, r1, c1, excludeSlotId, excludeSlotId2)
            },
            isPinPillarHit = { r, c, dirIdx -> isPinPillarHit(r, c, dirIdx) },
        )
    }

    fun isPassableAt(cell: Int, timeMs: Int, canPassBox: Boolean, avoidObstacles: Boolean): Boolean {
        if (cell !in 0 until cellCount) return false
        val t = terrain[cell]
        if (blocksMove(t)) return false
        if ((t == TERRAIN_BOX || t == TERRAIN_BREAKING_BOX) && !canPassBox && timeMs < boxWalkableMs[cell]) return false
        if (hasActiveBombAtCell(cell, timeMs)) return false
        if (avoidObstacles && hasObstacle[cell]) return false
        return true
    }

    /** 使用与 [bnbemu.server.sim.BattleSimulation] 完全同源的 [SimKinematics] 在未来时刻 `timeMs` 推进一帧。 */
    fun stepKinematics(
        cursor: SimKinematicCursor,
        dir: BotMoveDirection,
        speedLevel: Int,
        dtMs: Long,
        timeMs: Int,
        canPassBox: Boolean,
    ) {
        SimKinematics.step(
            cursor = cursor,
            dir = dir,
            effectiveSpeedLevel = speedLevel,
            dtMs = dtMs,
            width = cols,
            height = rows,
            canPassBox = canPassBox,
            isWalkable = { r, c -> isWalkableAt(r, c, timeMs) },
            isDestructible = { r, c -> isDestructibleAt(r, c, timeMs) },
            hasActiveBomb = { r, c -> hasActiveBombAt(r, c, timeMs) },
            tileMoveMask = { r, c ->
                if (r in 0 until rows && c in 0 until cols) {
                    moveMask[r * cols + c].toInt() and TileDirMask.ALL
                } else {
                    TileDirMask.NONE
                }
            },
        )
    }

    /**
     * 检查一次已执行完的 [stepKinematics] 步进（`preX, preY -> postX, postY, attemptedStepPx`）是否会触发**非意图踢泡**。
     * 与 [bnbemu.server.sim.BattleSimulation] `tryKickBombsOnMoveSweep` -> `requestKickBombAtCell` 严格共享字节码：
     * - 仅当目标格在 `timeMs` 存在静止已激活水泡（非待发射、非滑行中、已过激活延迟）且沿 `dir` 可至少滑出 `1` 格时计为触发；
     * - 若触碰的恰好是显式放行的 `(allowedKickBombId, allowedKickDirIdx)`，返回 `false`。
     */
    fun didStepTriggerUnintendedKick(
        preX: Int,
        preY: Int,
        postX: Int,
        postY: Int,
        attemptedStepPx: Int,
        dir: BotMoveDirection,
        timeMs: Int,
        selfSlotId: Int,
        allowedKickBombId: Int = -1,
        allowedKickDirIdx: Int = -1,
    ): Boolean {
        if (dir == BotMoveDirection.NONE || attemptedStepPx <= 0) return false
        val axisMoved = if (dir.dx != 0) abs(postX - preX) else abs(postY - preY)
        if (axisMoved >= attemptedStepPx) return false

        var unintended = false
        SimKinematics.forEachSweepKickCandidate(
            preX = preX,
            preY = preY,
            postX = postX,
            postY = postY,
            dir = dir,
            attemptedStepPx = attemptedStepPx,
            width = cols,
            height = rows,
        ) { bombRow, bombCol ->
            val matchedBombIdx = findKickableBombAt(bombRow, bombCol, dir, timeMs, selfSlotId)
            if (matchedBombIdx >= 0) {
                val bId = bombId[matchedBombIdx]
                val isAllowed = allowedKickBombId >= 0 && bId == allowedKickBombId && dir.dirIndex == allowedKickDirIdx
                if (!isAllowed) {
                    unintended = true
                }
                true
            } else {
                false
            }
        }
        return unintended
    }

    /**
     * 检查一次已执行完的 [stepKinematics] 步进是否恰好命中了显式放行的主动踢泡目标 `(allowedKickBombId, allowedKickDirIdx)`。
     * 用于安全护盾在近端滚动择优时放行因触碰目标水泡前缘而 `cursor.moved == false` 的合法踢泡帧。
     */
    fun didStepTriggerAllowedKick(
        preX: Int,
        preY: Int,
        postX: Int,
        postY: Int,
        attemptedStepPx: Int,
        dir: BotMoveDirection,
        timeMs: Int,
        selfSlotId: Int,
        allowedKickBombId: Int,
        allowedKickDirIdx: Int,
    ): Boolean {
        if (allowedKickBombId < 0 || dir == BotMoveDirection.NONE || dir.dirIndex != allowedKickDirIdx || attemptedStepPx <= 0) {
            return false
        }
        val axisMoved = if (dir.dx != 0) abs(postX - preX) else abs(postY - preY)
        if (axisMoved >= attemptedStepPx) return false

        var triggeredAllowed = false
        SimKinematics.forEachSweepKickCandidate(
            preX = preX,
            preY = preY,
            postX = postX,
            postY = postY,
            dir = dir,
            attemptedStepPx = attemptedStepPx,
            width = cols,
            height = rows,
        ) { bombRow, bombCol ->
            val matchedBombIdx = findKickableBombAt(bombRow, bombCol, dir, timeMs, selfSlotId)
            if (matchedBombIdx >= 0) {
                if (bombId[matchedBombIdx] == allowedKickBombId) {
                    triggeredAllowed = true
                }
                true
            } else {
                false
            }
        }
        return triggeredAllowed
    }

    /**
     * 从 `(posX, posY, remSubPx)` 模拟推进单步 `dtMs` 并判定是否会触发非意图踢泡。
     */
    fun wouldStepTriggerUnintendedKick(
        posX: Int,
        posY: Int,
        remSubPx: Long,
        dir: BotMoveDirection,
        speedLevel: Int,
        dtMs: Long,
        timeMs: Int,
        canPassBox: Boolean,
        selfSlotId: Int,
        allowedKickBombId: Int = -1,
        allowedKickDirIdx: Int = -1,
    ): Boolean {
        if (dir == BotMoveDirection.NONE) return false
        kickCheckCursor.set(posX, posY, remSubPx)
        stepKinematics(kickCheckCursor, dir, speedLevel, dtMs, timeMs, canPassBox)
        return didStepTriggerUnintendedKick(
            preX = posX,
            preY = posY,
            postX = kickCheckCursor.posX,
            postY = kickCheckCursor.posY,
            attemptedStepPx = kickCheckCursor.attemptedStepPx,
            dir = dir,
            timeMs = timeMs,
            selfSlotId = selfSlotId,
            allowedKickBombId = allowedKickBombId,
            allowedKickDirIdx = allowedKickDirIdx,
        )
    }

    /**
     * 查找 `(bombRow, bombCol)` 在 `timeMs` 时刻可被 `selfSlotId` 沿 `dir` 踢动至少 1 格的静止已激活水泡下标（无则 `-1`）。
     */
    fun findKickableBombAt(
        bombRow: Int,
        bombCol: Int,
        dir: BotMoveDirection,
        timeMs: Int,
        selfSlotId: Int,
    ): Int {
        if (dir == BotMoveDirection.NONE || bombRow !in 0 until rows || bombCol !in 0 until cols) return -1
        val bCell = bombRow * cols + bombCol
        if (!hasActiveBombAtCell(bCell, timeMs)) return -1

        var candidateIdx = -1
        var mask = bombsAtCellMask[bCell]
        while (mask != 0L) {
            val idx = mask.countTrailingZeroBits()
            mask = mask and (mask - 1L)
            if (timeMs >= bombLandBlockStartMs[idx] &&
                timeMs < bombExplodeMs[idx] &&
                timeMs >= bombChainableFromMs[idx] &&
                !(timeMs == 0 && bombIsMovingNow[idx]) &&
                !(bombIsPendingLaunch[idx] && timeMs < bombChainableFromMs[idx])
            ) {
                candidateIdx = idx
                break
            }
        }
        if (candidateIdx < 0) {
            // 亦检查正处于 pendingKick 原格驻留期内（[0, bombOriginDwellEndMs)）的静止水泡
            for (i in 0 until bombCount) {
                if (!bombIsPendingLaunch[i] &&
                    bombOriginCell[i] == bCell &&
                    timeMs < min(bombOriginDwellEndMs[i], bombExplodeMs[i])
                ) {
                    candidateIdx = i
                    break
                }
            }
        }
        if (candidateIdx < 0) return -1

        resolveSlideAt(kickSlideScratch, bombRow, bombCol, dir, timeMs, excludeSlotId = selfSlotId)
        return if (kickSlideScratch.farRow != bombRow || kickSlideScratch.farCol != bombCol || kickSlideScratch.hitPin) candidateIdx else -1
    }

    /** 计算某格在 `timeMs` 时刻四向可安全跨入的邻格数（0..4）。 */
    fun countEscapeDirsAtMs(
        cell: Int,
        timeMs: Int,
        stepMs: Int,
        canPassBox: Boolean,
        avoidObstacles: Boolean,
        blockedMask: Int = 0,
    ): Int {
        if (cell !in 0 until cellCount) return 0
        val r = cell / cols
        val c = cell % cols
        var count = 0
        for (d in 0 until 4) {
            if ((blockedMask and (1 shl d)) != 0) continue
            val nr = r + DIR_DR[d]
            val nc = c + DIR_DC[d]
            if (nr !in 0 until rows || nc !in 0 until cols) continue
            val nCell = nr * cols + nc
            if (!isPassableAt(nCell, timeMs, canPassBox, avoidObstacles)) continue
            val enterMs = timeMs + railEnterHurtboxMs(d, stepMs)
            val arriveMs = timeMs + stepMs
            if (isCellSafeMsRange(nCell, enterMs, arriveMs)) {
                count++
            }
        }
        return count
    }

    fun isCellHitByBomb(cell: Int, bombIdx: Int): Boolean {
        if (cell !in 0 until cellCount || bombIdx !in 0 until MAX_BOMBS) return false
        return (cellBombMask[cell] and (1L shl bombIdx)) != 0L
    }

    /** O(power) 局域逃生快检（用于多箱发育场预筛）。 */
    fun hasLocalEscapeForBomb(
        cell: Int,
        power: Int,
        maxEscapeSteps: Int,
        canPassBox: Boolean,
        avoidObstacles: Boolean = false,
    ): Boolean {
        if (cell !in 0 until cellCount) return false
        val tc = terrain[cell]
        if ((tc != TERRAIN_EMPTY && tc != TERRAIN_BREAKING_BOX) || bombAtCell[cell] >= 0) return false
        val checkMs = if (tc == TERRAIN_BREAKING_BOX) boxWalkableMs[cell] else 0
        if (checkMs >= INF_TIME) return false
        val maxSteps = maxEscapeSteps.coerceAtLeast(1)
        val effPower = power.coerceIn(1, 15)
        val scanLimit = min(effPower + 1, maxSteps)
        val r = cell / cols
        val c = cell % cols
        for (d in 0 until 4) {
            val dr = DIR_DR[d]
            val dc = DIR_DC[d]
            for (step in 1..scanLimit) {
                val nr = r + dr * step
                val nc = c + dc * step
                if (nr !in 0 until rows || nc !in 0 until cols) break
                val nCell = nr * cols + nc
                if (!isPassableAt(nCell, checkMs, canPassBox, avoidObstacles)) break
                if (isCellUnsafeMsRange(nCell, checkMs, checkMs + 220)) break
                if (step > effPower) return true
                if (step + 1 <= maxSteps) {
                    val pr1 = nr + dc
                    val pc1 = nc + dr
                    if (pr1 in 0 until rows && pc1 in 0 until cols) {
                        val pCell1 = pr1 * cols + pc1
                        if (isPassableAt(pCell1, checkMs, canPassBox, avoidObstacles) &&
                            isCellSafeMsRange(pCell1, checkMs, checkMs + 220)
                        ) {
                            return true
                        }
                    }
                    val pr2 = nr - dc
                    val pc2 = nc - dr
                    if (pr2 in 0 until rows && pc2 in 0 until cols) {
                        val pCell2 = pr2 * cols + pc2
                        if (isPassableAt(pCell2, checkMs, canPassBox, avoidObstacles) &&
                            isCellSafeMsRange(pCell2, checkMs, checkMs + 220)
                        ) {
                            return true
                        }
                    }
                }
            }
        }
        return false
    }

    fun countNewBoxesHitAt(cell: Int, power: Int): Int {
        if (cell !in 0 until cellCount) return 0
        val tc = terrain[cell]
        if (tc != TERRAIN_EMPTY && tc != TERRAIN_BREAKING_BOX) return 0
        val r = cell / cols
        val c = cell % cols
        var hits = 0
        for (d in 0 until 4) {
            val dr = DIR_DR[d]
            val dc = DIR_DC[d]
            for (step in 1..power) {
                val nr = r + dr * step
                val nc = c + dc * step
                if (nr !in 0 until rows || nc !in 0 until cols) break
                val nCell = nr * cols + nc
                val t = terrain[nCell]
                if (t == TERRAIN_WALL) break
                if (t == TERRAIN_BOX) {
                    if (boxDestroyMs[nCell] == INF_TIME) hits++
                    break
                }
            }
        }
        return hits
    }

    companion object {
        const val MAX_HORIZON_MS = 8_000
        const val MAX_BOMBS = 64
        const val MAX_SAFE_INTERVALS_PER_CELL = 8
        const val INF_TIME = 0x3FFFFFFF
        const val REMOTE_ASSUMED_MS = 500L

        const val TERRAIN_EMPTY: Byte = 0
        const val TERRAIN_WALL: Byte = 1
        const val TERRAIN_BOX: Byte = 2
        const val TERRAIN_BARBED_WIRE: Byte = 3
        const val TERRAIN_BREAKING_BOX: Byte = 4

        /**
         * 格心轨道边 `u -> v`（40px）上的精确非对称 `32×15` 受火脱离/踏入像素常数：
         * - `LEFT(0) / RIGHT(2)`：移动 `15px` 后源格重叠降至 `21×15 = 315 < 320`；移动 `26px` 后目标格重叠达 `22×15 = 330 >= 320`。
         * - `UP(1)`：移动 `30px`（`posY` 从 `40r+39` 到 `40r+9`）后源格重叠降至 `32×9 = 288 < 320`；
         *   移动 `34px`（`posY = 40r+5`）后目标格 `(r-1)` 重叠达 `32×10 = 320`。
         * - `DOWN(3)`：移动 `7px`（`posY` 从 `40r+39` 到 `40r+46`）后源格重叠降至 `32×9 = 288 < 320`；
         *   移动 `11px`（`posY = 40r+50`）后目标格 `(r+1)` 重叠达 `32×10 = 320`。
         */
        val RAIL_EXIT_HURTBOX_PX = intArrayOf(15, 30, 15, 7)
        val RAIL_ENTER_HURTBOX_PX = intArrayOf(26, 34, 26, 11)

        /** 方向顺序：0=LEFT, 1=UP, 2=RIGHT, 3=DOWN。 */
        val DIR_DR = intArrayOf(0, -1, 0, 1)
        val DIR_DC = intArrayOf(-1, 0, 1, 0)
        val DIR_ENUMS = arrayOf(
            BotMoveDirection.LEFT,
            BotMoveDirection.UP,
            BotMoveDirection.RIGHT,
            BotMoveDirection.DOWN,
        )

        /**
         * 紧急避险引信阈值（ms）：与安全护盾回拉阈值、巡航 SIPP 跨水柱余量、近场 MPC 评分共用同一基准，
         * 避免非危险期允许踏入长引信水柱、跨线瞬间又被危险态/护盾拉回安全斜角格。
         */
        internal const val URGENT_HAZARD_MS = 900

        /** 亚格 L 形桥接邻格相对格心展开放松的滞回余量（ms），避免 30/33ms 帧取整在临界引信处撤回刚迈出的第一步。 */
        internal const val CRUISE_BRIDGE_HYSTERESIS_MS = 60

        /** 常规巡航期进入待爆水柱格心时必须剩余的最小安全引信（ms），覆盖紧急阈值与至少一整格跨出耗时。 */
        internal fun cruiseBombRayMarginMs(stepMs: Int): Int =
            URGENT_HAZARD_MS + stepMs.coerceIn(120, 400)

        fun blocksMove(t: Byte): Boolean = t == TERRAIN_WALL || t == TERRAIN_BARBED_WIRE

        fun oppositeDirIndex(dirIdx: Int): Int = (dirIdx + 2) and 3

        fun dirToIndex(dir: BotMoveDirection): Int = when (dir) {
            BotMoveDirection.LEFT -> 0
            BotMoveDirection.UP -> 1
            BotMoveDirection.RIGHT -> 2
            BotMoveDirection.DOWN -> 3
            BotMoveDirection.NONE -> -1
        }

        fun cellCenterX(col: Int): Int = col * SimConfig.CELL_PX
        fun cellCenterY(row: Int): Int = row * SimConfig.CELL_PX + (SimConfig.CELL_PX - 1)

        fun isCellCenterAligned(posX: Int, posY: Int): Boolean =
            posX % SimConfig.CELL_PX == 0 && (posY - (SimConfig.CELL_PX - 1)) % SimConfig.CELL_PX == 0

        /** 走完一整格（40px）的精确毫秒（对齐客户端每 30ms 移动 `speedLevel` px）。 */
        fun stepTimeMs(speedLevel: Int): Int {
            val spd = speedLevel.coerceIn(1, 12)
            return ((SimConfig.CELL_PX * 30 + spd - 1) / spd).coerceIn(90, 1200)
        }

        fun pxToDurationMs(distPx: Int, speedLevel: Int, roundUp: Boolean = true): Int {
            if (distPx <= 0) return 0
            val spd = speedLevel.coerceIn(1, 12)
            return if (roundUp) {
                (distPx * 30 + spd - 1) / spd
            } else {
                (distPx * 30) / spd
            }
        }

        fun railExitHurtboxMs(dirIdx: Int, stepMs: Int): Int =
            ((RAIL_EXIT_HURTBOX_PX[dirIdx] * stepMs + SimConfig.CELL_PX - 1) / SimConfig.CELL_PX).coerceIn(1, stepMs)

        fun railEnterHurtboxMs(dirIdx: Int, stepMs: Int): Int =
            ((RAIL_ENTER_HURTBOX_PX[dirIdx] * stepMs) / SimConfig.CELL_PX).coerceIn(0, stepMs)

        fun manhattanTimeMs(posX: Int, posY: Int, targetRow: Int, targetCol: Int, speedLevel: Int): Int {
            val distPx = abs(cellCenterX(targetCol) - posX) + abs(cellCenterY(targetRow) - posY)
            return pxToDurationMs(distPx, speedLevel, roundUp = true).coerceAtLeast(30)
        }
    }
}
