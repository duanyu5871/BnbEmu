package bnbemu.server.bot.planner

import bnbemu.data.ActiveItemKind
import bnbemu.data.BattleItemCategory
import bnbemu.domain.MAX_SESSION_SLOTS
import bnbemu.server.bot.BattleObservationView
import bnbemu.server.bot.BotMoveDirection
import bnbemu.server.bot.control.KinematicSafetyShield
import bnbemu.server.bot.control.MacroPlan
import bnbemu.server.bot.model.BotHazardModel
import bnbemu.server.bot.nav.BotSippNavigator
import bnbemu.server.sim.SimBombTrajectory
import bnbemu.server.sim.SimConfig
import bnbemu.server.sim.SimKinematicCursor
import bnbemu.server.sim.SimSlideResult
import kotlin.math.abs
import kotlin.math.max
import kotlin.math.min

/**
 * 零堆分配坦克骑行战术与敌方坦克反制规划器（阶段二核心模块）：
 * 1. **地图坦克战略上下文与跨网炮线势场**：识别铁丝网/隔断/固定钉子/敌坦环境，向 `cellStaticScore` 注入跨网瞄准梯度；
 * 2. **双模态统一评估（远程炮击 + 贴障 0 格原地落泡）与移位开炮**：
 *    - 模态一：跨铁丝网连射压制、长通道接力排泡、固定钉子 `< 450ms` 瞬爆狙杀与提前引爆敌方铺排泡；
 *    - 模态二：前方紧邻墙/箱/水泡/铁丝网对侧受阻时退化为脚下放泡清箱与封口；
 *    - **亚格半身免伤射击（Half-Body Pin Snipe）**：当射击固定钉子等近端瞬爆目标导致炮口格自身处于水柱覆盖区时，
 *      若正交侧邻格安全，自动规划先半身探向安全侧边沿（保持逻辑格仍在发射格内而 `32×15` 受火重叠 `< 320 px²`）再转向开炮；
 * 3. **敌方坦克威胁感知与主动半身卡位截停反制（Body-Block Counterplay）**：
 *    - 被动场：对敌坦可触发的固定钉子瞬爆十字施加 `-1,400` 警戒惩罚，对连射走廊死胡同末端降分；
 *    - 主动反制：当敌坦沿跨网/长通道连射铺排时，在满足「全程无钉子、到站余量 >= 1400ms、假想截停泡 100% 可侧撤」四大硬护栏下，
 *      利用 `MacroPlan.Mode.TOUCH_RECT` 半身探入最前排（优先紧贴铁丝网后第 1 格，将敌泡直接挡回敌方半场），见效或超时立即侧撤。
 */
internal class TacticalTankPlanner {

    private var bufCells = 0
    private var enemyPinPenalty = IntArray(0)
    private var enemyReachBefore = IntArray(MAX_SESSION_SLOTS)
    private var safeDistScratch = IntArray(0)
    private var bfsQueue = IntArray(0)
    private var walkCostScratch = IntArray(0)
    private var walkVisitedScratch = BooleanArray(0)

    private val topStandCells = IntArray(TOP_TANK_STAND_CANDIDATES)
    private val topAimDirs = IntArray(TOP_TANK_STAND_CANDIDATES)
    private val topPriorities = IntArray(TOP_TANK_STAND_CANDIDATES)

    private val slideScratch = SimSlideResult()
    private val blockSlideScratch = SimSlideResult()
    private val stepCursor33 = SimKinematicCursor()
    private val stepCursor45 = SimKinematicCursor()
    private val orthCursorScratch = SimKinematicCursor()

    // 主动半身卡位截停状态（见效即沿预锁退路侧撤 + 900ms 驻留上限防死蹲）
    private var activeBlockCell: Int = -1
    private var activeStoppedCell: Int = -1
    private var activeRetreatCell: Int = -1
    private var activeRetreatDir: Int = -1
    private var blockHoldStartedAtMs: Long = -1L
    private var blockCooldownUntilMs: Long = 0L

    // 半身安全框临时输出槽
    private var halfBodyFound: Boolean = false
    private var halfBodyRetreatDir: Int = -1
    private var halfBodyRetreatCell: Int = -1
    private var halfBodyStandDist: Int = -1
    private var halfBodyArriveMs: Int = 0
    private var halfBodyMinX: Int = 0
    private var halfBodyMaxX: Int = 0
    private var halfBodyMinY: Int = 0
    private var halfBodyMaxY: Int = 0
    private var halfBodyRepX: Int = 0
    private var halfBodyRepY: Int = 0

    fun reset() {
        activeBlockCell = -1
        activeStoppedCell = -1
        blockHoldStartedAtMs = -1L
        blockCooldownUntilMs = 0L
    }

    private fun ensureBuffers(cellCount: Int) {
        if (bufCells >= cellCount) return
        bufCells = cellCount
        enemyPinPenalty = IntArray(cellCount)
        safeDistScratch = IntArray(cellCount)
        bfsQueue = IntArray(cellCount)
        walkCostScratch = IntArray(cellCount)
        walkVisitedScratch = BooleanArray(cellCount)
    }

    /**
     * 判断当前地图/局势是否属于高优先级抢吃坦克环境（隔断铁丝网、固定钉子图、敌方已骑乘坦克或场上含铁丝网）。
     */
    fun detectHighPriorityTankContext(
        obs: BattleObservationView,
        hazard: BotHazardModel,
        separatedByBarrier: Boolean,
    ): Boolean {
        if (separatedByBarrier) return true
        for (s in 0 until MAX_SESSION_SLOTS) {
            if (s != obs.selfSlotId && obs.slotHasSeat(s) && obs.slotIsAlive(s) &&
                obs.slotTeamId(s) != obs.selfTeamId && obs.slotIsTank(s)
            ) {
                return true
            }
        }
        val count = hazard.cellCount
        for (c in 0 until count) {
            if (hazard.terrain[c] == BotHazardModel.TERRAIN_BARBED_WIRE || hazard.isPinTile[c]) {
                return true
            }
        }
        return false
    }

    /**
     * 向 `cellStaticScore` 注入：
     * 1) 敌方坦克射钉瞬爆十字警戒场与连射走廊末端惩罚；
     * 2) 我方骑乘坦克时的跨铁丝网/长直通道炮线对齐追瞄势场。
     */
    fun applyTankTacticalFields(
        obs: BattleObservationView,
        hazard: BotHazardModel,
        cols: Int,
        stepMs: Int,
        canPassBox: Boolean,
        enemyCells: IntArray,
        enemyTrapped: BooleanArray,
        enemyCount: Int,
        allyCells: IntArray,
        allySlotIds: IntArray,
        allyTrapped: BooleanArray,
        allyCount: Int,
        untrappedAllyCount: Int,
        cellStaticScore: IntArray,
    ) {
        val rows = hazard.rows
        val cellCount = hazard.cellCount
        if (cellCount <= 0) return
        ensureBuffers(cellCount)
        enemyPinPenalty.fill(0, 0, cellCount)

        val selfTeam = obs.selfTeamId
        // 1) 敌方坦克被动威胁场
        for (s in 0 until MAX_SESSION_SLOTS) {
            if (!obs.slotHasSeat(s) || !obs.slotIsAlive(s) || obs.slotIsTrapped(s)) continue
            if (obs.slotTeamId(s) == selfTeam || !obs.slotIsTank(s)) continue
            val er = obs.slotGridRow(s)
            val ec = obs.slotGridCol(s)
            if (er !in 0 until rows || ec !in 0 until cols) continue
            val ePower = obs.slotBombPower(s).coerceIn(1, 15)
            val hasSpare = obs.slotActiveBombs(s) < obs.slotBombCapacity(s)

            // 1a) 当前格及 1 步可达格的四向射钉瞬爆十字警戒
            for (offset in 0..4) {
                val sr = if (offset == 0) er else er + BotHazardModel.DIR_DR[offset - 1]
                val sc = if (offset == 0) ec else ec + BotHazardModel.DIR_DC[offset - 1]
                if (sr !in 0 until rows || sc !in 0 until cols) continue
                val sCell = sr * cols + sc
                if (offset > 0 && !hazard.isPassableAt(sCell, 0, obs.slotCanPassBox(s), avoidObstacles = false)) continue
                val basePen = if (offset == 0) PIN_SNIPE_DANGER_PENALTY else (PIN_SNIPE_DANGER_PENALTY * 3) / 5
                for (d in 0 until 4) {
                    hazard.resolveSlideAt(slideScratch, sr, sc, BotHazardModel.DIR_ENUMS[d], 0, excludeSlotId = s)
                    if (!slideScratch.hitPin) continue
                    val pinR = slideScratch.simRow
                    val pinC = slideScratch.simCol
                    markPinCrossPenalty(hazard, pinR, pinC, ePower, basePen)
                }
            }

            // 1b) 敌坦面朝或正在连射的跨网/长通道纵深死胡同降分
            if (hasSpare) {
                val facingIdx = BotHazardModel.dirToIndex(obs.slotFacingDir(s))
                for (d in 0 until 4) {
                    hazard.resolveSlideAt(slideScratch, er, ec, BotHazardModel.DIR_ENUMS[d], 0, excludeSlotId = s)
                    val dist = abs(slideScratch.simRow - er) + abs(slideScratch.simCol - ec)
                    if (dist < 4) continue
                    val isActiveFireLine = (d == facingIdx) || slideScratch.crossedBarbedWire ||
                        hasEnemyBombAlongRay(obs, s, er, ec, d, rows, cols)
                    if (!isActiveFireLine) continue
                    val dr = BotHazardModel.DIR_DR[d]
                    val dc = BotHazardModel.DIR_DC[d]
                    for (step in 2..dist) {
                        val cr = er + dr * step
                        val cc = ec + dc * step
                        if (cr !in 0 until rows || cc !in 0 until cols) break
                        val cIdx = cr * cols + cc
                        if (hazard.terrain[cIdx] != BotHazardModel.TERRAIN_EMPTY) continue
                        val exits = hazard.countEscapeDirsAtMs(cIdx, 0, stepMs, canPassBox, avoidObstacles = false)
                        if (exits <= 1) {
                            cellStaticScore[cIdx] -= CORRIDOR_BARREL_END_PENALTY
                        } else if (exits == 2 && step >= dist - 1) {
                            cellStaticScore[cIdx] -= CORRIDOR_BARREL_END_PENALTY / 2
                        }
                    }
                }
            }
        }

        for (c in 0 until cellCount) {
            if (enemyPinPenalty[c] > 0) {
                cellStaticScore[c] -= enemyPinPenalty[c]
            }
        }

        // 2) 我方坦克跨铁丝网 / 长直通道炮线站位势场（2v2 同队分道：队友已占据或更近的炮位自动降权，避免双坦叠格）
        if (obs.selfIsTank && enemyCount > 0) {
            val selfSlot = obs.selfSlotId
            val selfRow = obs.selfGridRow
            val selfCol = obs.selfGridCol
            val power = obs.selfBombPower.coerceIn(1, 15)
            for (cell in 0 until cellCount) {
                if (hazard.terrain[cell] != BotHazardModel.TERRAIN_EMPTY || hazard.isCellUnsafeEver(cell)) continue
                val r = cell / cols
                val c = cell % cols
                var bestBonus = 0
                for (d in 0 until 4) {
                    hazard.resolveSlideAt(slideScratch, r, c, BotHazardModel.DIR_ENUMS[d], 0, excludeSlotId = selfSlot)
                    if (slideScratch.farRow == r && slideScratch.farCol == c) continue
                    val lr = slideScratch.simRow
                    val lc = slideScratch.simCol
                    for (e in 0 until enemyCount) {
                        if (enemyTrapped[e]) continue
                        val ec = enemyCells[e]
                        val er = ec / cols
                        val ecol = ec % cols
                        if (isCellInSimulatedBlastCross(hazard, lr, lc, power, er, ecol)) {
                            val b = when {
                                slideScratch.hitPin -> 760
                                slideScratch.crossedBarbedWire -> 680
                                else -> 500
                            }
                            if (b > bestBonus) bestBonus = b
                        } else {
                            val manh = abs(lr - er) + abs(lc - ecol)
                            if (manh <= power + 2) {
                                val base = if (slideScratch.crossedBarbedWire) 460 else 280
                                val b = (base - manh * 45).coerceAtLeast(60)
                                if (b > bestBonus) bestBonus = b
                            }
                        }
                    }
                }
                if (bestBonus > 0 && untrappedAllyCount > 0) {
                    val selfManh = abs(r - selfRow) + abs(c - selfCol)
                    for (a in 0 until allyCount) {
                        if (allyTrapped[a]) continue
                        val ac = allyCells[a]
                        val dAlly = abs(r - ac / cols) + abs(c - ac % cols)
                        if (dAlly == 0) {
                            bestBonus = 0
                            break
                        }
                        if (dAlly <= 3 && (dAlly < selfManh || (dAlly == selfManh && allySlotIds[a] < selfSlot))) {
                            bestBonus /= 3
                            break
                        }
                    }
                }
                if (bestBonus > 0) {
                    cellStaticScore[cell] += bestBonus
                }
            }
        }
    }

    private fun markPinCrossPenalty(
        hazard: BotHazardModel,
        pinR: Int,
        pinC: Int,
        power: Int,
        penalty: Int,
    ) {
        val cols = hazard.cols
        val center = pinR * cols + pinC
        if (penalty > enemyPinPenalty[center]) enemyPinPenalty[center] = penalty
        for (d in 0 until 4) {
            val dr = BotHazardModel.DIR_DR[d]
            val dc = BotHazardModel.DIR_DC[d]
            var prevR = pinR
            var prevC = pinC
            for (dist in 1..power) {
                val nr = pinR + dr * dist
                val nc = pinC + dc * dist
                if (!hazard.canFlameStep(prevR, prevC, nr, nc, d)) break
                val idx = nr * cols + nc
                if (penalty > enemyPinPenalty[idx]) enemyPinPenalty[idx] = penalty
                prevR = nr
                prevC = nc
            }
        }
    }

    private fun hasEnemyBombAlongRay(
        obs: BattleObservationView,
        enemySlot: Int,
        er: Int,
        ec: Int,
        dirIdx: Int,
        rows: Int,
        cols: Int,
    ): Boolean {
        val dr = BotHazardModel.DIR_DR[dirIdx]
        val dc = BotHazardModel.DIR_DC[dirIdx]
        for (i in 0 until obs.bombCount) {
            if (obs.bombOwnerAt(i) != enemySlot) continue
            val br = obs.bombRowAt(i)
            val bc = obs.bombColAt(i)
            if (br !in 0 until rows || bc !in 0 until cols) continue
            val rDiff = br - er
            val cDiff = bc - ec
            if (dr != 0 && cDiff == 0 && rDiff * dr >= 0) return true
            if (dc != 0 && rDiff == 0 && cDiff * dc >= 0) return true
        }
        return false
    }

    private fun isCellInSimulatedBlastCross(
        hazard: BotHazardModel,
        centerR: Int,
        centerC: Int,
        power: Int,
        targetR: Int,
        targetC: Int,
    ): Boolean {
        if (centerR == targetR && centerC == targetC) return true
        if (centerR != targetR && centerC != targetC) return false
        val dr = (targetR - centerR).coerceIn(-1, 1)
        val dc = (targetC - centerC).coerceIn(-1, 1)
        val dist = abs(targetR - centerR) + abs(targetC - centerC)
        if (dist > power) return false
        val dirIdx = when {
            dc < 0 -> 0
            dr < 0 -> 1
            dc > 0 -> 2
            else -> 3
        }
        var prevR = centerR
        var prevC = centerC
        for (s in 1..dist) {
            val nr = centerR + dr * s
            val nc = centerC + dc * s
            if (!hazard.canFlameStep(prevR, prevC, nr, nc, dirIdx)) return false
            prevR = nr
            prevC = nc
        }
        return true
    }

    /**
     * 为当前格 `(standCell)` 与发射方向 `aimDirIdx` 构建精确反事实 [simHazard]（同时供 15Hz 规划与 30Hz 开炮前复核调用）。
     *
     * @return 是否成功构建；成功时 `slideScratch` 保留本次轨迹结算结果。
     */
    fun buildShotSimHazard(
        obs: BattleObservationView,
        hazard: BotHazardModel,
        simHazard: BotHazardModel,
        standCell: Int,
        aimDirIdx: Int,
        arriveMs: Int = 0,
    ): Boolean {
        if (aimDirIdx !in 0..3 || standCell !in 0 until hazard.cellCount) return false
        val cols = hazard.cols
        val sr = standCell / cols
        val sc = standCell % cols
        val selfSlotId = obs.selfSlotId
        val power = obs.selfBombPower.coerceIn(1, 15)
        val aimDir = BotHazardModel.DIR_ENUMS[aimDirIdx]

        hazard.resolveSlideAt(slideScratch, sr, sc, aimDir, arriveMs, excludeSlotId = selfSlotId)
        val isRemote = !hazard.isPinTile[standCell] && (slideScratch.farRow != sr || slideScratch.farCol != sc)
        if (!isRemote) {
            // 模态二：0 格退化原地落泡（贴柱朝钉柱带钉面开火会当帧原地瞬爆，不得按 2.8s 普通泡评估）
            if (!obs.tileKindAt(sr, sc).walkable ||
                hazard.isPinTile[standCell] ||
                slideScratch.hitPin ||
                hazard.hasActiveBombAtCell(standCell, arriveMs)
            ) {
                return false
            }
            val fuseMs = (obs.bombFuseMs.toInt() - 150).coerceAtLeast(350)
            val totalFuse = (arriveMs + fuseMs).coerceAtMost(BotHazardModel.MAX_HORIZON_MS - obs.flameWindowMs.toInt())
            return simHazard.build(
                obs = obs,
                extraCell1 = standCell,
                extraPower1 = power,
                extraFuseMs1 = totalFuse,
                extraOwner1 = selfSlotId,
                extraPlaceAtMs1 = arriveMs,
            )
        }

        // 模态一：远程炮击（含 90ms 炮口驻留 + 飞行/未激活免连锁窗口 + 固定钉子瞬爆截断）
        if (hazard.hasActiveBombAtCell(standCell, arriveMs)) return false
        val simCell = slideScratch.simRow * cols + slideScratch.simCol
        val launchDelay = obs.bombKickDelayMs.toInt().coerceAtLeast(30)
        val travelMs = slideScratch.travelMs.toInt()
        val explodeMs: Int
        val chainableFrom: Int
        if (slideScratch.hitPin) {
            explodeMs = (arriveMs + launchDelay + travelMs).coerceAtMost(BotHazardModel.MAX_HORIZON_MS)
            chainableFrom = explodeMs
        } else {
            val actDelay = max(travelMs, obs.launchedBombActivationDelayMs.toInt())
            val fuseMs = (actDelay + obs.defaultLandingFuseMs.toInt() - 120).coerceAtLeast(350)
            explodeMs = (arriveMs + launchDelay + max(fuseMs, travelMs))
                .coerceAtMost(BotHazardModel.MAX_HORIZON_MS - obs.flameWindowMs.toInt())
            chainableFrom = (arriveMs + launchDelay + actDelay).coerceAtMost(explodeMs)
        }
        return simHazard.build(
            obs = obs,
            extraCell1 = simCell,
            extraPower1 = power,
            extraFuseMs1 = explodeMs,
            extraOwner1 = selfSlotId,
            extraChainableFromMs1 = chainableFrom,
            extraDwellCell1 = standCell,
            extraDwellUntilMs1 = arriveMs + launchDelay,
            extraPlaceAtMs1 = arriveMs,
        )
    }

    /**
     * 30Hz 实时复核在当前格以 `(proposedMoveDirIdx, placeBomb = true)` 开炮后的自身与队友安全度，
     * 成功时将发射后撤离航点写回 `outEscape*`。
     */
    var outVerifyEscapeDir: Int = -1
        private set
    var outVerifyEscapeWp1: Int = -1
        private set
    var outVerifyEscapeWp2: Int = -1
        private set
    var outVerifyEscapeGoal: Int = -1
        private set

    fun verifyImmediateFireExecution(
        obs: BattleObservationView,
        hazard: BotHazardModel,
        simHazard: BotHazardModel,
        navigator: BotSippNavigator,
        selfCell: Int,
        selfPosX: Int,
        selfPosY: Int,
        selfRemSubPx: Long,
        speedLevel: Int,
        stepMs: Int,
        canPassBox: Boolean,
        invulnEndMs: Int,
        aimDirIdx: Int,
        moveOnFireFrame: Boolean,
        allyCells: IntArray,
        allyPosX: IntArray,
        allyPosY: IntArray,
        allyTrapped: BooleanArray,
        allyCount: Int,
    ): Boolean {
        if (!buildShotSimHazard(obs, hazard, simHazard, selfCell, aimDirIdx, arriveMs = 0)) return false
        val newBombIdx = simHazard.bombCount - 1
        val fullHorizonMs = simHazard.latestEventMs.coerceAtLeast(500)
        if (!areAlliesSafeFromShot(hazard, simHazard, navigator, newBombIdx, fullHorizonMs, allyCells, allyPosX, allyPosY, allyTrapped, allyCount)) {
            return false
        }

        val fireProposedDir = if (moveOnFireFrame) aimDirIdx else -1
        if (!KinematicSafetyShield.isTankFireFrameSafe(
                hazard = simHazard,
                startPosX = selfPosX,
                startPosY = selfPosY,
                startRemSubPx = selfRemSubPx,
                proposedDirIdx = fireProposedDir,
                speedLevel = speedLevel,
                canPassBox = canPassBox,
                invulnEndMs = invulnEndMs,
                cursor33 = stepCursor33,
                cursor45 = stepCursor45,
                orthCursor = orthCursorScratch,
                fireAtMs = 0,
            )
        ) {
            return false
        }

        val cols = hazard.cols
        var postX = selfPosX
        var postY = selfPosY
        var postRem = 0L
        var postCell = selfCell
        var postMs = 45

        if (moveOnFireFrame) {
            val aimDir = BotHazardModel.DIR_ENUMS[aimDirIdx]
            stepCursor45.set(selfPosX, selfPosY, selfRemSubPx)
            simHazard.stepKinematics(stepCursor45, aimDir, speedLevel, 45L, 0, canPassBox)
            if (invulnEndMs <= KinematicSafetyShield.IMMINENT_VETO_MS &&
                simHazard.isHitboxUnsafeMsRange(
                    stepCursor45.posX, stepCursor45.posY, max(0, invulnEndMs), KinematicSafetyShield.IMMINENT_VETO_MS,
                )
            ) {
                return false
            }

            stepCursor33.set(selfPosX, selfPosY, selfRemSubPx)
            simHazard.stepKinematics(stepCursor33, aimDir, speedLevel, 33L, 0, canPassBox)
            if (invulnEndMs <= 135 &&
                simHazard.isHitboxUnsafeMsRange(stepCursor33.posX, stepCursor33.posY, max(0, invulnEndMs), 135)
            ) {
                return false
            }
            postX = stepCursor33.posX
            postY = stepCursor33.posY
            postRem = stepCursor33.moveRemainderSubPx
            val nr = SimConfig.pixelToGridRow(postY, hazard.rows)
            val nc = SimConfig.pixelToGridCol(postX, cols)
            postCell = nr * cols + nc
            postMs = 33
        }

        computeLocalSafeDist(simHazard, cols, simHazard.cellCount, canPassBox, stepMs)
        val escaped = navigator.searchTacticalOrEscape(
            hazard = simHazard,
            startCell = postCell,
            startMs = postMs,
            startPosX = postX,
            startPosY = postY,
            startRemSubPx = postRem,
            speedLevel = speedLevel,
            minEvalMs = postMs,
            maxSearchMs = BotHazardModel.MAX_HORIZON_MS,
            requireEscapeAtEnd = false,
            scoringMode = true,
            inDangerMode = true,
            invulnEndMs = invulnEndMs,
            canPassBox = canPassBox,
            avoidObstacles = false,
            cellStaticScore = null,
            safeDist = safeDistScratch,
            distToEnemy = null,
            localThreatDist = 6,
            prevDirIdx = aimDirIdx,
            dirInertiaBonus = 0,
            startBlockedMask = 0,
        )
        if (!escaped) return false
        outVerifyEscapeDir = navigator.outBestDir
        outVerifyEscapeWp1 = navigator.outFirstWaypointCell
        outVerifyEscapeWp2 = navigator.outSecondWaypointCell
        outVerifyEscapeGoal = navigator.outGoalCell
        return true
    }

    /**
     * 双模态坦克进攻规划（统一接管 `obs.selfIsTank` 时的当前格开炮与 1..6 步移位开炮，写入 `macroPlan`）。
     */
    fun planTankFireOrMove(
        obs: BattleObservationView,
        hazard: BotHazardModel,
        simHazard: BotHazardModel,
        navigator: BotSippNavigator,
        macroPlan: MacroPlan,
        selfCell: Int,
        selfPosX: Int,
        selfPosY: Int,
        selfRemSubPx: Long,
        speedLevel: Int,
        stepMs: Int,
        canPassBox: Boolean,
        invulnEndMs: Int,
        farmNeed: Float,
        blockMask: Int,
        separatedByBarrier: Boolean,
        walkCostBefore: Int,
        distToEnemy: IntArray,
        rawItemValue: IntArray,
        directItemValue: IntArray,
        baseGoalCell: Int,
        baseGoalArriveMs: Int,
        enemyCells: IntArray,
        enemyTrapped: BooleanArray,
        enemySpeedLevel: IntArray,
        enemyCount: Int,
        allyCells: IntArray,
        allySlotIds: IntArray,
        allyPosX: IntArray,
        allyPosY: IntArray,
        allyTrapped: BooleanArray,
        allyCount: Int,
        untrappedAllyCount: Int,
        allyCrowdPenalty: IntArray,
        dangerCrowdPenalty: IntArray?,
        navDirSalt: Int,
        bombKillTrapScore: Int,
        bombCornerScore: Int,
        bombCompressPerCell: Int,
        bombDirectHitScore: Int,
        bombChainSurpriseScore: Int,
        bombBoxBaseScore: Int,
        muzzleDwellRemMs: Int = 0,
        prevStandCell: Int = -1,
        prevAimDirIdx: Int = -1,
    ): Boolean {
        val canPlanDuringDwell = muzzleDwellRemMs > 0 && obs.selfActiveBombs < obs.selfBombCapacity
        if (!obs.selfIsTank || (!obs.selfCanPlaceBombNow && !canPlanDuringDwell)) return false
        val rows = hazard.rows
        val cols = hazard.cols
        val cellCount = hazard.cellCount
        if (selfCell !in 0 until cellCount) return false
        ensureBuffers(cellCount)

        val selfSlotId = obs.selfSlotId
        val selfRow = selfCell / cols
        val selfCol = selfCell % cols
        val power = obs.selfBombPower.coerceIn(1, 15)
        val facingIdx = BotHazardModel.dirToIndex(obs.slotFacingDir(selfSlotId))
        val spareBombsAfter = obs.selfBombCapacity - obs.selfActiveBombs - 1

        val tacticalHorizonMs = 1_800
        for (e in 0 until enemyCount) {
            enemyReachBefore[e] = if (!enemyTrapped[e]) {
                navigator.countReachableSafeArea(hazard, enemyCells[e], enemySpeedLevel[e], tacticalHorizonMs)
            } else {
                0
            }
        }

        // 1) 收集安全可达站位（standCell == selfCell 四向全评 + 1..6 步内 top-K 优质炮位）
        val standCnt = navigator.computeSafeStandReachability(
            hazard = hazard,
            startCell = selfCell,
            startPosX = selfPosX,
            startPosY = selfPosY,
            startRemSubPx = selfRemSubPx,
            speedLevel = speedLevel,
            maxDist = MAX_TANK_STAND_DIST,
            canPassBox = canPassBox,
            avoidObstacles = true,
            invulnEndMs = invulnEndMs,
            startBlockedMask = blockMask,
            dirOrderSalt = navDirSalt,
        )

        var candCount = 0
        // 优先放入当前格 4 个方向（确保原地双模态全覆盖）
        for (d in 0 until 4) {
            if (candCount < TOP_TANK_STAND_CANDIDATES) {
                topStandCells[candCount] = selfCell
                topAimDirs[candCount] = d
                topPriorities[candCount] = Int.MAX_VALUE - d
                candCount++
            }
        }

        val fixedSelfCands = candCount
        for (qIdx in 0 until standCnt) {
            val cell = navigator.standQueue[qIdx]
            val dist = navigator.standDist[cell]
            if (dist <= 0 || hazard.isPinTile[cell] || hazard.isCellUnsafeEver(cell) || hazard.bombAtCell[cell] >= 0) continue
            val r = cell / cols
            val c = cell % cols
            var occupiedByAlly = false
            var claimedByAlly = false
            if (untrappedAllyCount > 0) {
                val selfManh = abs(r - selfRow) + abs(c - selfCol)
                for (a in 0 until allyCount) {
                    if (allyTrapped[a]) continue
                    val ac = allyCells[a]
                    if (ac == cell) {
                        occupiedByAlly = true
                        break
                    }
                    val dAlly = abs(r - ac / cols) + abs(c - ac % cols)
                    if (dAlly <= 3 && (dAlly < selfManh || (dAlly == selfManh && allySlotIds[a] < selfSlotId))) {
                        claimedByAlly = true
                    }
                }
            }
            if (occupiedByAlly) continue

            var evaluatedZeroSlideAtCell = false
            for (d in 0 until 4) {
                hazard.resolveSlideAt(slideScratch, r, c, BotHazardModel.DIR_ENUMS[d], navigator.standArriveMs[cell], excludeSlotId = selfSlotId)
                val isRemote = slideScratch.farRow != r || slideScratch.farCol != c
                if (!isRemote) {
                    if (evaluatedZeroSlideAtCell) continue
                    evaluatedZeroSlideAtCell = true
                }
                var prio = estimateCandidatePriority(
                    hazard = hazard,
                    standCell = cell,
                    dist = dist,
                    power = power,
                    isRemote = isRemote,
                    slide = slideScratch,
                    enemyCells = enemyCells,
                    enemyTrapped = enemyTrapped,
                    enemyCount = enemyCount,
                    cols = cols,
                )
                if (prio <= 0) continue
                if (untrappedAllyCount > 0) {
                    prio -= allyCrowdPenalty[cell]
                    if (claimedByAlly) prio -= 380
                    if (prio <= 0) continue
                }

                if (candCount < TOP_TANK_STAND_CANDIDATES) {
                    var pos = candCount
                    while (pos > fixedSelfCands && prio > topPriorities[pos - 1]) {
                        topPriorities[pos] = topPriorities[pos - 1]
                        topStandCells[pos] = topStandCells[pos - 1]
                        topAimDirs[pos] = topAimDirs[pos - 1]
                        pos--
                    }
                    topPriorities[pos] = prio
                    topStandCells[pos] = cell
                    topAimDirs[pos] = d
                    candCount++
                } else if (prio > topPriorities[TOP_TANK_STAND_CANDIDATES - 1]) {
                    var pos = TOP_TANK_STAND_CANDIDATES - 1
                    while (pos > fixedSelfCands && prio > topPriorities[pos - 1]) {
                        topPriorities[pos] = topPriorities[pos - 1]
                        topStandCells[pos] = topStandCells[pos - 1]
                        topAimDirs[pos] = topAimDirs[pos - 1]
                        pos--
                    }
                    topPriorities[pos] = prio
                    topStandCells[pos] = cell
                    topAimDirs[pos] = d
                }
            }
        }

        var bestScore = Int.MIN_VALUE
        var bestStandCell = -1
        var bestAimDir = -1
        var bestFirstDir = -1
        var bestFirstWp = -1
        var bestEscDir = -1
        var bestEscWp1 = -1
        var bestEscWp2 = -1
        var bestEscGoal = -1
        var bestUseSubRect = false
        var bestMinX = 0
        var bestMaxX = 0
        var bestMinY = 0
        var bestMaxY = 0

        for (cIdx in 0 until candCount) {
            val standCell = topStandCells[cIdx]
            val aimDir = topAimDirs[cIdx]
            val isSelfCell = standCell == selfCell
            val dist = if (isSelfCell) 0 else navigator.standDist[standCell]
            val arriveMs = if (isSelfCell) muzzleDwellRemMs else navigator.standArriveMs[standCell]
            if (arriveMs >= BotHazardModel.MAX_HORIZON_MS - 1_200) continue

            if (!buildShotSimHazard(obs, hazard, simHazard, standCell, aimDir, arriveMs)) continue
            val isRemote = slideScratch.farRow != (standCell / cols) || slideScratch.farCol != (standCell % cols)
            val hitPin = isRemote && slideScratch.hitPin
            val crossedWire = isRemote && slideScratch.crossedBarbedWire
            var newBombIdx = simHazard.bombCount - 1
            var newBombExplodeMs = simHazard.bombExplodeMs[newBombIdx]
            val fullHorizonMs = simHazard.latestEventMs.coerceAtLeast(newBombExplodeMs + obs.flameWindowMs.toInt())

            // 1) 队友安全校验
            if (!areAlliesSafeFromShot(hazard, simHazard, navigator, newBombIdx, fullHorizonMs, allyCells, allyPosX, allyPosY, allyTrapped, allyCount)) {
                continue
            }

            // 2) 自身安全与亚格半身免伤射击（Half-Body Pin Snipe）校验
            val standExposedToNewFlame = simHazard.isCellUnsafeEver(standCell)
            var useSubRect = false
            var subMinX = 0
            var subMaxX = 0
            var subMinY = 0
            var subMaxY = 0

            computeLocalSafeDist(simHazard, cols, cellCount, canPassBox, stepMs)
            val sr = standCell / cols
            val sc = standCell % cols
            var selfSafe = false
            var escDir = -1
            var escWp1 = -1
            var escWp2 = -1
            var escGoal = standCell
            var escapeFreedom = 2

            // 若为射钉瞬爆或近距受火且站位格本身被波及，优先尝试正交安全邻格的半身免伤偏移框
            if (standExposedToNewFlame && (hitPin || (newBombExplodeMs - arriveMs) <= 950)) {
                if (findHalfBodyFiringRect(
                        hazard = hazard,
                        simHazard = simHazard,
                        standRow = sr,
                        standCol = sc,
                        aimDirIdx = aimDir,
                        arriveMs = arriveMs,
                        speedLevel = speedLevel,
                        facingDirIdx = if (isSelfCell) facingIdx else -1,
                        canPassBox = canPassBox,
                        selfPosX = if (isSelfCell) selfPosX else BotHazardModel.cellCenterX(sc),
                        selfPosY = if (isSelfCell) selfPosY else BotHazardModel.cellCenterY(sr),
                    )
                ) {
                    val shiftMs = BotHazardModel.pxToDurationMs(
                        abs((if (isSelfCell) selfPosX else BotHazardModel.cellCenterX(sc)) - halfBodyRepX) +
                            abs((if (isSelfCell) selfPosY else BotHazardModel.cellCenterY(sr)) - halfBodyRepY),
                        speedLevel,
                    )
                    val fireAtMs = arriveMs + shiftMs
                    // 须在进入半身位并完成开炮前站位格尚未爆炸，且开炮帧通过护盾同源校验
                    if (fireAtMs + 60 < newBombExplodeMs &&
                        KinematicSafetyShield.isTankFireFrameSafe(
                            hazard = simHazard,
                            startPosX = halfBodyRepX,
                            startPosY = halfBodyRepY,
                            startRemSubPx = 0L,
                            proposedDirIdx = -1,
                            speedLevel = speedLevel,
                            canPassBox = canPassBox,
                            invulnEndMs = invulnEndMs,
                            cursor33 = stepCursor33,
                            cursor45 = stepCursor45,
                            orthCursor = orthCursorScratch,
                            fireAtMs = fireAtMs,
                        ) &&
                        navigator.searchTacticalOrEscape(
                            hazard = simHazard,
                            startCell = standCell,
                            startMs = fireAtMs + 45,
                            startPosX = halfBodyRepX,
                            startPosY = halfBodyRepY,
                            startRemSubPx = 0L,
                            speedLevel = speedLevel,
                            minEvalMs = fireAtMs + 45,
                            maxSearchMs = BotHazardModel.MAX_HORIZON_MS,
                            requireEscapeAtEnd = false,
                            scoringMode = true,
                            inDangerMode = true,
                            invulnEndMs = invulnEndMs,
                            canPassBox = canPassBox,
                            avoidObstacles = false,
                            cellStaticScore = null,
                            safeDist = safeDistScratch,
                            distToEnemy = distToEnemy,
                            localThreatDist = 6,
                            prevDirIdx = aimDir,
                            dirInertiaBonus = 0,
                            startBlockedMask = 0,
                            dangerCrowdPenalty = dangerCrowdPenalty,
                            dirOrderSalt = navDirSalt,
                        )
                    ) {
                        selfSafe = true
                        useSubRect = true
                        subMinX = halfBodyMinX
                        subMaxX = halfBodyMaxX
                        subMinY = halfBodyMinY
                        subMaxY = halfBodyMaxY
                        escDir = navigator.outBestDir
                        escWp1 = navigator.outFirstWaypointCell
                        escWp2 = navigator.outSecondWaypointCell
                        escGoal = navigator.outGoalCell
                        escapeFreedom = navigator.outBestEscapeDirs.coerceAtLeast(1)
                    }
                }
            }

            if (!selfSafe) {
                val cx = BotHazardModel.cellCenterX(sc)
                val cy = BotHazardModel.cellCenterY(sr)
                if (isSelfCell) {
                    val turnExtraMs = if (aimDir != facingIdx) 33 else 0
                    val fireFrameDir = if (aimDir != facingIdx) {
                        // 若同帧转射通过护盾校验且迈步不跨出 standCell 则按同帧转射评估，否则按先归内/转向再零位移发射评估
                        val canSameFrame = KinematicSafetyShield.isTankFireFrameSafe(
                            hazard = simHazard,
                            startPosX = selfPosX,
                            startPosY = selfPosY,
                            startRemSubPx = selfRemSubPx,
                            proposedDirIdx = aimDir,
                            speedLevel = speedLevel,
                            canPassBox = canPassBox,
                            invulnEndMs = invulnEndMs,
                            cursor33 = stepCursor33,
                            cursor45 = stepCursor45,
                            orthCursor = orthCursorScratch,
                            fireAtMs = arriveMs,
                        ) &&
                            SimConfig.pixelToGridRow(stepCursor33.posY, rows) == sr &&
                            SimConfig.pixelToGridCol(stepCursor33.posX, cols) == sc &&
                            SimConfig.pixelToGridRow(stepCursor45.posY, rows) == sr &&
                            SimConfig.pixelToGridCol(stepCursor45.posX, cols) == sc
                        if (canSameFrame) aimDir else -1
                    } else {
                        -1
                    }
                    val fireAtMs = if (fireFrameDir >= 0) arriveMs else arriveMs + turnExtraMs
                    val shieldOk = fireFrameDir >= 0 || KinematicSafetyShield.isTankFireFrameSafe(
                        hazard = simHazard,
                        startPosX = selfPosX,
                        startPosY = selfPosY,
                        startRemSubPx = 0L,
                        proposedDirIdx = -1,
                        speedLevel = speedLevel,
                        canPassBox = canPassBox,
                        invulnEndMs = invulnEndMs,
                        cursor33 = stepCursor33,
                        cursor45 = stepCursor45,
                        orthCursor = orthCursorScratch,
                        fireAtMs = fireAtMs,
                    )
                    if (shieldOk) {
                        val escStartMs = if (fireFrameDir >= 0) arriveMs + 33 else fireAtMs + 45
                        var escStartX = selfPosX
                        var escStartY = selfPosY
                        var escStartCell = standCell
                        var escRem = 0L
                        if (fireFrameDir >= 0) {
                            stepCursor33.set(selfPosX, selfPosY, selfRemSubPx)
                            simHazard.stepKinematics(stepCursor33, BotHazardModel.DIR_ENUMS[aimDir], speedLevel, 33L, arriveMs, canPassBox)
                            escStartX = stepCursor33.posX
                            escStartY = stepCursor33.posY
                            escRem = stepCursor33.moveRemainderSubPx
                            escStartCell = SimConfig.pixelToGridRow(escStartY, rows) * cols + SimConfig.pixelToGridCol(escStartX, cols)
                        }
                        if (navigator.searchTacticalOrEscape(
                                hazard = simHazard,
                                startCell = escStartCell,
                                startMs = escStartMs,
                                startPosX = escStartX,
                                startPosY = escStartY,
                                startRemSubPx = escRem,
                                speedLevel = speedLevel,
                                minEvalMs = escStartMs,
                                maxSearchMs = BotHazardModel.MAX_HORIZON_MS,
                                requireEscapeAtEnd = standExposedToNewFlame,
                                scoringMode = true,
                                inDangerMode = true,
                                invulnEndMs = invulnEndMs,
                                canPassBox = canPassBox,
                                avoidObstacles = false,
                                cellStaticScore = null,
                                safeDist = safeDistScratch,
                                distToEnemy = distToEnemy,
                                localThreatDist = 6,
                                prevDirIdx = aimDir,
                                dirInertiaBonus = 0,
                                startBlockedMask = blockMask,
                                dangerCrowdPenalty = dangerCrowdPenalty,
                                dirOrderSalt = navDirSalt,
                            )
                        ) {
                            selfSafe = true
                            escDir = navigator.outBestDir
                            escWp1 = navigator.outFirstWaypointCell
                            escWp2 = navigator.outSecondWaypointCell
                            escGoal = navigator.outGoalCell
                            escapeFreedom = navigator.outBestEscapeDirs
                        }
                    }

                    // 跨格边界连续性兜底：刚迈入 standCell 边缘（尚未归心）时若边缘位不便直接转向/撤离，
                    // 允许先平滑收敛至本格格心 [cx±3, cy±3] 再开炮，消除 !isSelfCell(按格心评) -> isSelfCell(按边缘评) 的跳变翻盘
                    if (!selfSafe && (abs(selfPosX - cx) > 3 || abs(selfPosY - cy) > 3)) {
                        val centerShiftMs = BotHazardModel.manhattanTimeMs(selfPosX, selfPosY, sr, sc, speedLevel)
                        val centerFireMs = arriveMs + centerShiftMs
                        if (centerFireMs < BotHazardModel.MAX_HORIZON_MS - 1_200 &&
                            !hazard.isCellUnsafeMsRange(standCell, 0, centerFireMs + 90) &&
                            buildShotSimHazard(obs, hazard, simHazard, standCell, aimDir, centerFireMs)
                        ) {
                            newBombIdx = simHazard.bombCount - 1
                            newBombExplodeMs = simHazard.bombExplodeMs[newBombIdx]
                            val centerHorizon = simHazard.latestEventMs.coerceAtLeast(newBombExplodeMs + obs.flameWindowMs.toInt())
                            computeLocalSafeDist(simHazard, cols, cellCount, canPassBox, stepMs)
                            val stepShiftPx = ((speedLevel.coerceIn(1, 12) * 33 + 15) / 30).coerceIn(4, 10)
                            val preTurnX = (cx - BotHazardModel.DIR_DC[aimDir] * stepShiftPx)
                                .coerceIn(sc * SimConfig.CELL_PX - 16, sc * SimConfig.CELL_PX + 15)
                                .coerceIn(SimConfig.MIN_POS_X, (cols - 1) * SimConfig.CELL_PX)
                            val preTurnY = (cy - BotHazardModel.DIR_DR[aimDir] * stepShiftPx)
                                .coerceIn(sr * SimConfig.CELL_PX + 23, sr * SimConfig.CELL_PX + 54)
                                .coerceIn(SimConfig.MIN_POS_Y, rows * SimConfig.CELL_PX - 1)
                            if (areAlliesSafeFromShot(hazard, simHazard, navigator, newBombIdx, centerHorizon, allyCells, allyPosX, allyPosY, allyTrapped, allyCount) &&
                                KinematicSafetyShield.isTankFireFrameSafe(
                                    hazard = simHazard,
                                    startPosX = cx,
                                    startPosY = cy,
                                    startRemSubPx = 0L,
                                    proposedDirIdx = -1,
                                    speedLevel = speedLevel,
                                    canPassBox = canPassBox,
                                    invulnEndMs = invulnEndMs,
                                    cursor33 = stepCursor33,
                                    cursor45 = stepCursor45,
                                    orthCursor = orthCursorScratch,
                                    fireAtMs = centerFireMs,
                                ) &&
                                navigator.searchTacticalOrEscape(
                                    hazard = simHazard,
                                    startCell = standCell,
                                    startMs = centerFireMs + 45,
                                    startPosX = cx,
                                    startPosY = cy,
                                    startRemSubPx = 0L,
                                    speedLevel = speedLevel,
                                    minEvalMs = centerFireMs + 45,
                                    maxSearchMs = BotHazardModel.MAX_HORIZON_MS,
                                    requireEscapeAtEnd = standExposedToNewFlame,
                                    scoringMode = true,
                                    inDangerMode = true,
                                    invulnEndMs = invulnEndMs,
                                    canPassBox = canPassBox,
                                    avoidObstacles = false,
                                    cellStaticScore = null,
                                    safeDist = safeDistScratch,
                                    distToEnemy = distToEnemy,
                                    localThreatDist = 6,
                                    prevDirIdx = aimDir,
                                    dirInertiaBonus = 0,
                                    startBlockedMask = 0,
                                    dangerCrowdPenalty = dangerCrowdPenalty,
                                    dirOrderSalt = navDirSalt,
                                )
                            ) {
                                selfSafe = true
                                useSubRect = true
                                subMinX = (min(cx, preTurnX) - 2).coerceAtLeast(SimConfig.MIN_POS_X)
                                subMaxX = (max(cx, preTurnX) + 2).coerceAtMost((cols - 1) * SimConfig.CELL_PX)
                                subMinY = (min(cy, preTurnY) - 2).coerceAtLeast(SimConfig.MIN_POS_Y)
                                subMaxY = (max(cy, preTurnY) + 2).coerceAtMost(rows * SimConfig.CELL_PX - 1)
                                escDir = navigator.outBestDir
                                escWp1 = navigator.outFirstWaypointCell
                                escWp2 = navigator.outSecondWaypointCell
                                escGoal = navigator.outGoalCell
                                escapeFreedom = navigator.outBestEscapeDirs
                            }
                        }
                    }
                } else {
                    val shieldOk = KinematicSafetyShield.isTankFireFrameSafe(
                        hazard = simHazard,
                        startPosX = cx,
                        startPosY = cy,
                        startRemSubPx = 0L,
                        proposedDirIdx = -1,
                        speedLevel = speedLevel,
                        canPassBox = canPassBox,
                        invulnEndMs = invulnEndMs,
                        cursor33 = stepCursor33,
                        cursor45 = stepCursor45,
                        orthCursor = orthCursorScratch,
                        fireAtMs = arriveMs,
                    )
                    if (shieldOk &&
                        navigator.searchTacticalOrEscape(
                            hazard = simHazard,
                            startCell = standCell,
                            startMs = arriveMs + 45,
                            startPosX = cx,
                            startPosY = cy,
                            startRemSubPx = 0L,
                            speedLevel = speedLevel,
                            minEvalMs = arriveMs + 45,
                            maxSearchMs = BotHazardModel.MAX_HORIZON_MS,
                            requireEscapeAtEnd = standExposedToNewFlame,
                            scoringMode = true,
                            inDangerMode = true,
                            invulnEndMs = invulnEndMs,
                            canPassBox = canPassBox,
                            avoidObstacles = false,
                            cellStaticScore = null,
                            safeDist = safeDistScratch,
                            distToEnemy = distToEnemy,
                            localThreatDist = 6,
                            prevDirIdx = aimDir,
                            dirInertiaBonus = 0,
                            startBlockedMask = 0,
                            dangerCrowdPenalty = dangerCrowdPenalty,
                            dirOrderSalt = navDirSalt,
                        )
                    ) {
                        selfSafe = true
                        escDir = navigator.outBestDir
                        escWp1 = navigator.outFirstWaypointCell
                        escWp2 = navigator.outSecondWaypointCell
                        escGoal = navigator.outGoalCell
                        escapeFreedom = navigator.outBestEscapeDirs
                    }
                }
            }
            if (!selfSafe) continue

            // 3) 统一战术收益评分（远程炮击 + 射钉早爆 + 连射铺排 + 0 格贴障炸箱/封口）
            var pinInstantKills = 0
            var pinDirectSnipes = 0
            var pinChainHits = 0
            var killTraps = 0
            var cornerTraps = 0
            var compressCells = 0
            var directHits = 0
            var chainSurprises = 0
            var minEnemyManhToBlast = 100
            val blastCenter = simHazard.bombCell[newBombIdx]
            val blastR = blastCenter / cols
            val blastC = blastCenter % cols
            val relExplodeMs = (newBombExplodeMs - arriveMs).coerceAtLeast(30)

            for (e in 0 until enemyCount) {
                if (enemyTrapped[e]) continue
                val eCell = enemyCells[e]
                val er = eCell / cols
                val ec = eCell % cols
                val m = abs(er - blastR) + abs(ec - blastC)
                if (m < minEnemyManhToBlast) minEnemyManhToBlast = m

                val evalHorizon = if (hitPin) min(newBombExplodeMs + 250, tacticalHorizonMs) else tacticalHorizonMs
                val after = navigator.countReachableSafeArea(simHazard, eCell, enemySpeedLevel[e], evalHorizon)
                val before = enemyReachBefore[e]
                val delta = (before - after).coerceAtLeast(0)
                compressCells += delta

                val direct = simHazard.isCellHitByBomb(eCell, newBombIdx)
                val accelChain = hasAcceleratedChainHit(hazard, simHazard, eCell, minAdvanceMs = if (hitPin) 280 else 1)

                if (hitPin && relExplodeMs <= 540) {
                    if (direct && after == 0) {
                        pinInstantKills++
                    } else if (direct) {
                        pinDirectSnipes++
                    }
                    if (accelChain) {
                        pinChainHits++
                    }
                } else {
                    if (before > 0 && after == 0) {
                        killTraps++
                    } else if (delta > 0 && after <= 3) {
                        cornerTraps++
                    }
                    if (direct) directHits++
                    if (accelChain) chainSurprises++
                }
            }

            var newBoxesDestroyed = 0
            var chippedBoxes = 0
            for (c in 0 until cellCount) {
                if (simHazard.terrain[c] == BotHazardModel.TERRAIN_BOX) {
                    if (simHazard.boxDestroyMs[c] < hazard.boxDestroyMs[c]) {
                        newBoxesDestroyed++
                    } else if (simHazard.simBoxHp[c] < hazard.simBoxHp[c]) {
                        chippedBoxes++
                    }
                }
            }

            var walkSaved = 0
            if (newBoxesDestroyed > 0 && walkCostBefore < INF_WALK_COST && enemyCount > 0) {
                val afterCost = computeWalkCostWithWire(simHazard, cols, cellCount, enemyCells, enemyCount, selfCell, allowWire = true)
                walkSaved = (walkCostBefore - afterCost).coerceAtLeast(0)
            }

            // 满容量跨网/通道连射接力铺排加分
            var volleyBonus = 0
            if (isRemote && !hitPin && spareBombsAfter >= 1) {
                val extendsOwnRelay = hasOwnAdjacentBombAtLanding(obs, hazard, selfSlotId, blastR, blastC, aimDir)
                if (crossedWire && (directHits > 0 || compressCells > 0 || minEnemyManhToBlast <= power + 1)) {
                    volleyBonus += 260 + min(spareBombsAfter, 4) * 90
                    if (extendsOwnRelay) volleyBonus += 320
                } else if (extendsOwnRelay && (directHits > 0 || compressCells >= 2)) {
                    volleyBonus += 240
                }
            }

            val combatValue = pinInstantKills * 2_800 +
                pinDirectSnipes * 2_100 +
                pinChainHits * 2_200 +
                killTraps * bombKillTrapScore +
                cornerTraps * bombCornerScore +
                compressCells * bombCompressPerCell +
                directHits * (if (isRemote) bombDirectHitScore + 80 else bombDirectHitScore) +
                chainSurprises * bombChainSurpriseScore +
                volleyBonus

            val boxHalfUnits = newBoxesDestroyed * 2 + chippedBoxes
            val boxValue = ((boxHalfUnits * bombBoxBaseScore * (0.65f + 0.75f * farmNeed)) / 2f).toInt() +
                walkSaved * 90

            if (combatValue <= 0 && boxValue <= 0) continue

            // 地面高价值道具保护（高战斗击杀/射钉早爆除外）
            if (combatValue < 800) {
                if (burnsCriticalOrNearItem(obs, hazard, simHazard, cols, selfRow, selfCol, power, newBombIdx, separatedByBarrier, rawItemValue, distToEnemy)) {
                    continue
                }
                val deferNearItem = baseGoalCell >= 0 && baseGoalCell != selfCell &&
                    directItemValue[baseGoalCell] >= 2_000 &&
                    baseGoalArriveMs <= stepMs * 2 &&
                    combatValue == 0
                if (deferNearItem) continue
            }

            // 朝向与零位移偏好（0 格贴障放泡优先复用当前朝向或静态墙/网阻挡面）
            var alignBonus = 0
            if (isSelfCell) {
                if (aimDir == facingIdx) {
                    alignBonus += 45
                } else if (!isRemote) {
                    val adjR = sr + BotHazardModel.DIR_DR[aimDir]
                    val adjC = sc + BotHazardModel.DIR_DC[aimDir]
                    val staticStop = adjR !in 0 until rows || adjC !in 0 until cols ||
                        hazard.terrain[adjR * cols + adjC] != BotHazardModel.TERRAIN_EMPTY
                    if (staticStop) alignBonus += 25
                }
            }

            var crowdAdjust = 0
            if (!isSelfCell && untrappedAllyCount > 0) {
                crowdAdjust -= allyCrowdPenalty[standCell]
                val selfManh = abs(sr - selfRow) + abs(sc - selfCol)
                for (a in 0 until allyCount) {
                    if (allyTrapped[a]) continue
                    val ac = allyCells[a]
                    val dAlly = abs(sr - ac / cols) + abs(sc - ac % cols)
                    if (dAlly <= 3 && (dAlly < selfManh || (dAlly == selfManh && allySlotIds[a] < selfSlotId))) {
                        crowdAdjust -= 380
                        break
                    }
                }
            }

            val persistenceBonus = if (standCell == prevStandCell && aimDir == prevAimDirIdx) 35 else 0
            val totalScore = combatValue + boxValue + alignBonus + crowdAdjust + persistenceBonus - dist * 130
            val highRiskCloseEnemy = standExposedToNewFlame && escapeFreedom <= 1 && distToEnemy[standCell] <= 6
            val cellSafetyThreshold = when {
                !standExposedToNewFlame -> 110
                highRiskCloseEnemy -> 360
                else -> 120
            }
            val minThreshold = if (isSelfCell) {
                cellSafetyThreshold
            } else {
                max(240, if (highRiskCloseEnemy) 380 else cellSafetyThreshold)
            }
            if (totalScore < minThreshold) continue

            val firstDir: Int
            val firstWp: Int
            if (isSelfCell) {
                firstDir = -1
                firstWp = selfCell
            } else {
                firstDir = navigator.standFirstDir[standCell]
                firstWp = navigator.standFirstWaypoint[standCell]
                if (firstDir !in 0..3) continue
            }

            if (totalScore > bestScore) {
                bestScore = totalScore
                bestStandCell = standCell
                bestAimDir = aimDir
                bestFirstDir = firstDir
                bestFirstWp = firstWp
                bestEscDir = escDir
                bestEscWp1 = escWp1
                bestEscWp2 = escWp2
                bestEscGoal = escGoal
                bestUseSubRect = useSubRect
                bestMinX = subMinX
                bestMaxX = subMaxX
                bestMinY = subMinY
                bestMaxY = subMaxY
            }
        }

        if (bestStandCell < 0 || bestAimDir !in 0..3) return false
        macroPlan.setTankFire(
            firstDir = bestFirstDir,
            firstWp = bestFirstWp,
            secondWp = -1,
            standCell = bestStandCell,
            aimDirIdx = bestAimDir,
            escapeDirIdx = bestEscDir,
            escapeWp1 = bestEscWp1,
            escapeWp2 = bestEscWp2,
            escapeGoal = bestEscGoal,
            useSubCellRect = bestUseSubRect,
            minX = bestMinX,
            maxX = bestMaxX,
            minY = bestMinY,
            maxY = bestMaxY,
            urgent = bestStandCell == selfCell,
        )
        return true
    }

    /**
     * 敌方坦克连射主动半身卡位截停反制（复用 `MacroPlan.Mode.TOUCH_RECT`）。
     */
    fun planEnemyTankBodyBlock(
        obs: BattleObservationView,
        hazard: BotHazardModel,
        simHazard: BotHazardModel,
        navigator: BotSippNavigator,
        macroPlan: MacroPlan,
        selfCell: Int,
        selfPosX: Int,
        selfPosY: Int,
        selfRemSubPx: Long,
        speedLevel: Int,
        stepMs: Int,
        canPassBox: Boolean,
        invulnEndMs: Int,
        blockMask: Int,
        forbidKick: Boolean,
        allyCells: IntArray,
        allySlotIds: IntArray,
        allyPosX: IntArray,
        allyPosY: IntArray,
        allyTrapped: BooleanArray,
        allyCount: Int,
        untrappedAllyCount: Int,
    ): Boolean {
        if (obs.selfIsTank || obs.selfIsTrapped || obs.selfIsSpringJumping) {
            clearActiveBodyBlock()
            return false
        }
        val nowMs = obs.nowMs
        if (nowMs < blockCooldownUntilMs) return false

        // 检查正在执行的卡位是否已成功截停新泡、逼近危险阈值或满 900ms 超时
        if (activeBlockCell >= 0) {
            if (activeStoppedCell in 0 until hazard.cellCount && hazard.hasActiveBombAtCell(activeStoppedCell, 0)) {
                val retCell = activeRetreatCell
                val retDir = activeRetreatDir
                clearActiveBodyBlock()
                blockCooldownUntilMs = nowMs + BLOCK_SUCCESS_COOLDOWN_MS
                // 截停成功后若当前格已被截停泡水柱覆盖，立即沿预锁正交侧向退路一步撤出弹道线（避免巡航先向炮管中心归轨）
                if (hazard.isCellUnsafeEver(selfCell) &&
                    retDir in 0..3 &&
                    retCell in 0 until hazard.cellCount &&
                    hazard.isPassableAt(retCell, 0, canPassBox, avoidObstacles = true) &&
                    !hazard.isCellUnsafeEver(retCell)
                ) {
                    macroPlan.setRailWaypoints(
                        firstDir = if (selfCell == retCell) -1 else retDir,
                        firstWp = retCell,
                        secondWp = -1,
                        goal = retCell,
                        urgent = true,
                    )
                    return true
                }
                return false
            }
            val curFirstHit = hazard.firstHitboxUnsafeMs(selfPosX, selfPosY, invulnEndMs, BotHazardModel.MAX_HORIZON_MS)
            if (curFirstHit <= BLOCK_ABORT_UNSAFE_MS) {
                clearActiveBodyBlock()
                blockCooldownUntilMs = nowMs + 350L
                return false
            }
            if (selfCell == activeRetreatCell || selfCell == activeBlockCell) {
                if (blockHoldStartedAtMs < 0L) {
                    blockHoldStartedAtMs = nowMs
                } else if (nowMs - blockHoldStartedAtMs >= MAX_BLOCK_HOLD_MS) {
                    clearActiveBodyBlock()
                    blockCooldownUntilMs = nowMs + BLOCK_TIMEOUT_COOLDOWN_MS
                    return false
                }
            }
        }

        val rows = hazard.rows
        val cols = hazard.cols
        val cellCount = hazard.cellCount
        if (selfCell !in 0 until cellCount) return false
        ensureBuffers(cellCount)

        val selfSlotId = obs.selfSlotId
        val selfTeam = obs.selfTeamId
        val selfRow = selfCell / cols
        val selfCol = selfCell % cols

        val standCnt = navigator.computeSafeStandReachability(
            hazard = hazard,
            startCell = selfCell,
            startPosX = selfPosX,
            startPosY = selfPosY,
            startRemSubPx = selfRemSubPx,
            speedLevel = speedLevel,
            maxDist = MAX_BODY_BLOCK_DIST,
            canPassBox = canPassBox,
            avoidObstacles = true,
            invulnEndMs = invulnEndMs,
            startBlockedMask = blockMask,
            forbidKick = forbidKick,
            selfSlotId = selfSlotId,
        )
        if (standCnt == 0) return false

        var bestScore = Int.MIN_VALUE
        var bestBlockCell = -1
        var bestStoppedCell = -1
        var bestRetreatCell = -1
        var bestRetreatDir = -1
        var bestFirstDir = -1
        var bestFirstWp = -1
        var bestMinX = 0
        var bestMaxX = 0
        var bestMinY = 0
        var bestMaxY = 0

        for (eSlot in 0 until MAX_SESSION_SLOTS) {
            if (!obs.slotHasSeat(eSlot) || !obs.slotIsAlive(eSlot) || obs.slotIsTrapped(eSlot)) continue
            if (obs.slotTeamId(eSlot) == selfTeam || !obs.slotIsTank(eSlot)) continue

            val er = obs.slotGridRow(eSlot)
            val ec = obs.slotGridCol(eSlot)
            if (er !in 0 until rows || ec !in 0 until cols) continue
            val ePower = obs.slotBombPower(eSlot).coerceIn(1, 15)
            val eFacingIdx = BotHazardModel.dirToIndex(obs.slotFacingDir(eSlot))
            val eHasSpare = obs.slotActiveBombs(eSlot) < obs.slotBombCapacity(eSlot)
            if (!eHasSpare) continue

            for (fireDirIdx in 0 until 4) {
                val fireDir = BotHazardModel.DIR_ENUMS[fireDirIdx]
                // 先看无我方自身卡位时，敌坦此射线的自然落点深度（同时排除敌坦自身与我方自身，防止我方刚跨入卡位格即自取消 TOUCH_RECT）
                hazard.resolveSlideAt(slideScratch, er, ec, fireDir, 0, excludeSlotId = eSlot, excludeSlotId2 = selfSlotId)
                val unblockedDist = abs(slideScratch.simRow - er) + abs(slideScratch.simCol - ec)
                if (unblockedDist < 2 || slideScratch.hitPin) continue

                val hasRayBomb = hasEnemyBombAlongRay(obs, eSlot, er, ec, fireDirIdx, rows, cols)
                val aimsAcrossWire = fireDirIdx == eFacingIdx && slideScratch.crossedBarbedWire
                if (!hasRayBomb && !aimsAcrossWire) continue

                // 确认无阻挡落点确实威胁我方或队友邻域（<= 6 格），避免远端无关通道瞎卡位
                val landDistToSelf = abs(slideScratch.simRow - selfRow) + abs(slideScratch.simCol - selfCol)
                var threatensOurSide = landDistToSelf <= 6
                if (!threatensOurSide) {
                    for (a in 0 until allyCount) {
                        val ar = allyCells[a] / cols
                        val ac = allyCells[a] % cols
                        if (abs(slideScratch.simRow - ar) + abs(slideScratch.simCol - ac) <= 5) {
                            threatensOurSide = true
                            break
                        }
                    }
                }
                if (!threatensOurSide) continue

                // 沿弹道从最前排向后扫描候选卡位格 blockCell
                val dr = BotHazardModel.DIR_DR[fireDirIdx]
                val dc = BotHazardModel.DIR_DC[fireDirIdx]
                var seenWire = false
                for (step in 1..unblockedDist) {
                    val br = er + dr * step
                    val bc = ec + dc * step
                    if (br !in 0 until rows || bc !in 0 until cols) break
                    val bCell = br * cols + bc
                    if (hazard.terrain[bCell] == BotHazardModel.TERRAIN_BARBED_WIRE) {
                        seenWire = true
                        continue
                    }
                    // 无铁丝网隔断时至少保持 >= 2 格距离，避免贴脸被普通落泡封死
                    if (!seenWire && step < 2) continue
                    // 弹道格本身必须为空且无障碍/现役泡（40x40 移动碰撞允许从邻格边缘探入）
                    if (hazard.terrain[bCell] != BotHazardModel.TERRAIN_EMPTY ||
                        hazard.hasObstacle[bCell] ||
                        hazard.hasActiveBombAtCell(bCell, 0)
                    ) {
                        continue
                    }
                    if (untrappedAllyCount > 0) {
                        val selfManh = abs(br - selfRow) + abs(bc - selfCol)
                        var allyCloserToBlock = false
                        for (a in 0 until allyCount) {
                            if (allyTrapped[a]) continue
                            val ac = allyCells[a]
                            val dAlly = abs(br - ac / cols) + abs(bc - ac % cols)
                            if (dAlly == 0 || (dAlly <= 3 && (dAlly < selfManh || (dAlly == selfManh && allySlotIds[a] < selfSlotId)))) {
                                allyCloserToBlock = true
                                break
                            }
                        }
                        if (allyCloserToBlock) continue
                    }

                    // 护栏 1：全程零固定钉子瞬爆
                    if (hazard.isPinTile[bCell]) continue
                    hazard.resolveSlideAt(
                        out = blockSlideScratch,
                        fromRow = er,
                        fromCol = ec,
                        dir = fireDir,
                        timeMs = 0,
                        excludeSlotId = eSlot,
                        excludeSlotId2 = selfSlotId,
                        extraActorBlockedCell = bCell,
                    )
                    if (blockSlideScratch.hitPin) continue
                    val stoppedR = blockSlideScratch.simRow
                    val stoppedC = blockSlideScratch.simCol
                    val stoppedCell = stoppedR * cols + stoppedC
                    // 必须真正把敌坦落点截短了至少 1 格
                    val newSlideDist = abs(stoppedR - er) + abs(stoppedC - ec)
                    val cellsBlocked = unblockedDist - newSlideDist
                    if (cellsBlocked <= 0) continue
                    val pinCheck = SimBombTrajectory.findFirstPinTileOnRay(
                        fromRow = er,
                        fromCol = ec,
                        toRow = stoppedR,
                        toCol = stoppedC,
                        width = cols,
                        height = rows,
                        isPinTile = { r, c -> hazard.isPinTile[r * cols + c] },
                    )
                    if (pinCheck >= 0) continue

                    // 护栏 2 & 3：优选安全正交邻格 nCell 及其边缘探头 TOUCH_RECT 截停带
                    // 角色中心留在 nCell，仅向弹道格 bCell 探出几像素，利用 40x40 阻挡盒无伤挡泡
                    if (!computeBodyBlockTouchRect(hazard, navigator, selfCell, br, bc, fireDirIdx, invulnEndMs, canPassBox)) {
                        continue
                    }
                    val standCell = halfBodyRetreatCell
                    val dist = halfBodyStandDist
                    val arriveMs = halfBodyArriveMs

                    // 护栏 4：在 stoppedCell 注入保守引信 1800ms 的假想截停泡，校验队友与自身 100% 可侧撤至永久安全窗
                    val stoppedHasBombAlready = hazard.hasActiveBombAtCell(stoppedCell, 0)
                    val evalHazard: BotHazardModel
                    if (!stoppedHasBombAlready && hazard.terrain[stoppedCell] == BotHazardModel.TERRAIN_EMPTY) {
                        val simOk = simHazard.build(
                            obs = obs,
                            extraCell1 = stoppedCell,
                            extraPower1 = ePower,
                            extraFuseMs1 = (arriveMs + 1_800).coerceAtMost(BotHazardModel.MAX_HORIZON_MS - 600),
                            extraOwner1 = eSlot,
                            extraChainableFromMs1 = arriveMs + 300,
                        )
                        if (!simOk) continue
                        val newIdx = simHazard.bombCount - 1
                        if (!areAlliesSafeFromShot(
                                hazard, simHazard, navigator, newIdx, simHazard.latestEventMs,
                                allyCells, allyPosX, allyPosY, allyTrapped, allyCount,
                            )
                        ) {
                            continue
                        }
                        evalHazard = simHazard
                    } else {
                        evalHazard = hazard
                    }

                    computeLocalSafeDist(evalHazard, cols, cellCount, canPassBox, stepMs)
                    val canRetreat = navigator.searchTacticalOrEscape(
                        hazard = evalHazard,
                        startCell = standCell,
                        startMs = arriveMs,
                        startPosX = halfBodyRepX,
                        startPosY = halfBodyRepY,
                        startRemSubPx = 0L,
                        speedLevel = speedLevel,
                        minEvalMs = arriveMs,
                        maxSearchMs = BotHazardModel.MAX_HORIZON_MS,
                        requireEscapeAtEnd = true,
                        scoringMode = true,
                        inDangerMode = true,
                        invulnEndMs = invulnEndMs,
                        canPassBox = canPassBox,
                        avoidObstacles = false,
                        cellStaticScore = null,
                        safeDist = safeDistScratch,
                        distToEnemy = null,
                        localThreatDist = 6,
                        prevDirIdx = -1,
                        dirInertiaBonus = 0,
                        startBlockedMask = 0,
                        forbidKick = forbidKick,
                        selfSlotId = selfSlotId,
                    )
                    if (!canRetreat) continue

                    val bouncesBackAcrossWire = seenWire &&
                        hazard.terrain[(br - dr) * cols + (bc - dc)] == BotHazardModel.TERRAIN_BARBED_WIRE
                    val score = 3_000 +
                        (if (bouncesBackAcrossWire) 1_600 else 0) +
                        (if (hasRayBomb) 700 else 0) +
                        cellsBlocked * 240 -
                        step * 180 -
                        dist * 210
                    if (score > bestScore) {
                        bestScore = score
                        bestBlockCell = bCell
                        bestStoppedCell = stoppedCell
                        bestRetreatCell = standCell
                        bestRetreatDir = halfBodyRetreatDir
                        bestFirstDir = if (standCell == selfCell) -1 else navigator.standFirstDir[standCell]
                        bestFirstWp = if (standCell == selfCell) standCell else navigator.standFirstWaypoint[standCell]
                        bestMinX = halfBodyMinX
                        bestMaxX = halfBodyMaxX
                        bestMinY = halfBodyMinY
                        bestMaxY = halfBodyMaxY
                    }
                }
            }
        }

        if (bestBlockCell < 0) {
            clearActiveBodyBlock()
            return false
        }

        val inBlockPos = selfCell == bestRetreatCell || selfCell == bestBlockCell
        if (activeBlockCell != bestBlockCell) {
            activeBlockCell = bestBlockCell
            activeStoppedCell = bestStoppedCell
            activeRetreatCell = bestRetreatCell
            activeRetreatDir = bestRetreatDir
            blockHoldStartedAtMs = if (inBlockPos) nowMs else -1L
        } else {
            activeStoppedCell = bestStoppedCell
            activeRetreatCell = bestRetreatCell
            activeRetreatDir = bestRetreatDir
        }
        macroPlan.setTouchRect(
            firstDir = bestFirstDir,
            firstWp = bestFirstWp,
            approachCell = bestRetreatCell,
            minX = bestMinX,
            maxX = bestMaxX,
            minY = bestMinY,
            maxY = bestMaxY,
        )
        return true
    }

    fun hasActiveBodyBlock(): Boolean = activeBlockCell >= 0

    /**
     * 若上一拍正处于主动半身卡位态，而本拍因成功截停敌泡（或新火焰逼近卡位格）需撤离，
     * 立即退出卡位态并沿预锁正交安全退路一步撤出弹道线（防止常规巡航先向炮管中心归轨）。
     * 注意：若敌坦刚开火尚处于 90ms `pendingLaunch` 炮口驻留期（尚未实际射出）且安全余量 > 1250ms，
     * 继续保持卡位直至炮弹真正出膛落地被截停，避免在 90ms 内过早闪开导致炮弹穿透卡位格！
     */
    fun pollActiveBodyBlockExit(
        obs: BattleObservationView,
        hazard: BotHazardModel,
        macroPlan: MacroPlan,
        selfCell: Int,
        selfPosX: Int,
        selfPosY: Int,
        canPassBox: Boolean,
        invulnEndMs: Int,
    ): Boolean {
        if (activeBlockCell < 0) return false
        if (obs.selfIsTank || obs.selfIsTrapped || obs.selfIsSpringJumping) {
            clearActiveBodyBlock()
            return false
        }
        val nowMs = obs.nowMs
        val cols = hazard.cols
        var hasPendingLaunchTowardsBlock = false
        var hasNonPendingBombAtStopped = false
        val stoppedR = if (activeStoppedCell >= 0) activeStoppedCell / cols else -1
        val stoppedC = if (activeStoppedCell >= 0) activeStoppedCell % cols else -1
        val blockR = activeBlockCell / cols
        val blockC = activeBlockCell % cols
        for (i in 0 until obs.bombCount) {
            val br = obs.bombRowAt(i)
            val bc = obs.bombColAt(i)
            if (obs.bombIsPendingLaunchAt(i)) {
                val lDir = obs.bombPendingLaunchDirAt(i)
                val onRay = when (lDir) {
                    BotMoveDirection.LEFT -> br == blockR && bc > blockC
                    BotMoveDirection.RIGHT -> br == blockR && bc < blockC
                    BotMoveDirection.UP -> bc == blockC && br > blockR
                    BotMoveDirection.DOWN -> bc == blockC && br < blockR
                    else -> false
                }
                if (onRay) hasPendingLaunchTowardsBlock = true
            } else if (br == stoppedR && bc == stoppedC) {
                hasNonPendingBombAtStopped = true
            }
        }
        val stoppedTriggered = hasNonPendingBombAtStopped ||
            (!hasPendingLaunchTowardsBlock &&
                activeStoppedCell in 0 until hazard.cellCount &&
                hazard.hasActiveBombAtCell(activeStoppedCell, 0))
        val curFirstHit = hazard.firstHitboxUnsafeMs(selfPosX, selfPosY, invulnEndMs, BotHazardModel.MAX_HORIZON_MS)
        val cellFirstUnsafe = hazard.firstCellUnsafeMs(selfCell, invulnEndMs, BotHazardModel.MAX_HORIZON_MS)
        val holdingForPendingLaunch = hasPendingLaunchTowardsBlock &&
            cellFirstUnsafe > BLOCK_ABORT_UNSAFE_MS &&
            curFirstHit > BLOCK_ABORT_UNSAFE_MS
        val cellNowUnsafe = !holdingForPendingLaunch && hazard.isCellUnsafeEver(selfCell)
        val inBlockPos = selfCell == activeRetreatCell || selfCell == activeBlockCell
        val timedOut = inBlockPos && blockHoldStartedAtMs >= 0L && nowMs - blockHoldStartedAtMs >= MAX_BLOCK_HOLD_MS
        if (!stoppedTriggered && !cellNowUnsafe && curFirstHit > BLOCK_ABORT_UNSAFE_MS && !timedOut) {
            if (inBlockPos && blockHoldStartedAtMs < 0L) {
                blockHoldStartedAtMs = nowMs
            }
            return false
        }

        val retCell = activeRetreatCell
        val retDir = activeRetreatDir
        clearActiveBodyBlock()
        blockCooldownUntilMs = nowMs + if (timedOut) BLOCK_TIMEOUT_COOLDOWN_MS else BLOCK_SUCCESS_COOLDOWN_MS

        if (retDir in 0..3 &&
            retCell in 0 until hazard.cellCount &&
            hazard.isPassableAt(retCell, 0, canPassBox, avoidObstacles = true) &&
            !hazard.isCellUnsafeEver(retCell)
        ) {
            macroPlan.setRailWaypoints(
                firstDir = if (selfCell == retCell) -1 else retDir,
                firstWp = retCell,
                secondWp = -1,
                goal = retCell,
                urgent = true,
            )
            return true
        }
        return false
    }

    private fun clearActiveBodyBlock() {
        activeBlockCell = -1
        activeStoppedCell = -1
        activeRetreatCell = -1
        activeRetreatDir = -1
        blockHoldStartedAtMs = -1L
    }

    /**
     * 计算坦克站在 `(standRow, standCol)` 沿 `aimDirIdx` 射击时，偏向安全正交邻格的亚格半身免伤矩形：
     * - 保证矩形内所有点 `pixelToGridRow == standRow && pixelToGridCol == standCol`（炮口仍在 `standCell`）；
     * - 沿发射轴留足 `15..16px` 转向裕量，防止转向帧微移跨出矩形触发来回抽搐；
     * - 在 `simHazard` 下代表点在爆炸全程无 `>= 320 px²` 命中（或向上仅需 2 帧即可完全撤出）。
     */
    private fun findHalfBodyFiringRect(
        hazard: BotHazardModel,
        simHazard: BotHazardModel,
        standRow: Int,
        standCol: Int,
        aimDirIdx: Int,
        arriveMs: Int,
        speedLevel: Int,
        facingDirIdx: Int,
        canPassBox: Boolean,
        selfPosX: Int,
        selfPosY: Int,
    ): Boolean {
        halfBodyFound = false
        val rows = hazard.rows
        val cols = hazard.cols
        val maxBoardX = (cols - 1) * SimConfig.CELL_PX
        val maxBoardY = rows * SimConfig.CELL_PX - 1
        val minStepPx = ((speedLevel.coerceIn(1, 12) * 33) / 30).coerceAtLeast(1)
        val turnMarginPx = ((speedLevel.coerceIn(1, 12) * 45 + 29) / 30) + 1

        val p1 = (aimDirIdx + 1) and 3
        val p2 = (aimDirIdx + 3) and 3
        var bestDistPx = Int.MAX_VALUE

        for (attempt in 0..1) {
            val pDir = if (attempt == 0) p1 else p2
            val nr = standRow + BotHazardModel.DIR_DR[pDir]
            val nc = standCol + BotHazardModel.DIR_DC[pDir]
            if (nr !in 0 until rows || nc !in 0 until cols) continue
            val nCell = nr * cols + nc
            if (!simHazard.isPassableAt(nCell, arriveMs, canPassBox, avoidObstacles = true)) continue
            if (simHazard.isCellUnsafeEver(nCell)) continue

            var minX: Int
            var maxX: Int
            var minY: Int
            var maxY: Int
            if (BotHazardModel.DIR_DR[aimDirIdx] != 0) {
                // 纵向射击（UP=1 / DOWN=3），向左右正交安全格半身偏移（重叠 <= 21px -> <= 315 px² < 320 免伤）
                if (pDir == 0) {
                    minX = (standCol * 40 - 20).coerceAtLeast(SimConfig.MIN_POS_X)
                    maxX = (standCol * 40 - 15).coerceAtMost(maxBoardX)
                } else {
                    minX = (standCol * 40 + 15).coerceAtLeast(SimConfig.MIN_POS_X)
                    maxX = (standCol * 40 + 19).coerceAtMost(maxBoardX)
                }
                if (aimDirIdx == 1) {
                    minY = (standRow * 40 + 19 + turnMarginPx).coerceAtLeast(SimConfig.MIN_POS_Y)
                    maxY = (standRow * 40 + 49).coerceAtMost(maxBoardY)
                } else {
                    minY = (standRow * 40 + 25).coerceAtLeast(SimConfig.MIN_POS_Y)
                    maxY = (standRow * 40 + 58 - turnMarginPx).coerceAtMost(maxBoardY)
                }
            } else {
                // 横向射击（LEFT=0 / RIGHT=2），向正交下/上安全格半身偏移，并沿发射轴预留 45ms 单帧转向裕量防跨出 standCell
                if (aimDirIdx == 0) {
                    minX = (standCol * 40 - 20 + turnMarginPx).coerceAtLeast(SimConfig.MIN_POS_X)
                    maxX = (standCol * 40 + 14).coerceAtMost(maxBoardX)
                } else {
                    minX = (standCol * 40 - 14).coerceAtLeast(SimConfig.MIN_POS_X)
                    maxX = (standCol * 40 + 19 - turnMarginPx).coerceAtMost(maxBoardX)
                }
                if (pDir == 3) {
                    minY = (standRow * 40 + 46).coerceAtLeast(SimConfig.MIN_POS_Y)
                    maxY = (standRow * 40 + 58).coerceAtMost(maxBoardY)
                } else {
                    minY = (standRow * 40 + 19).coerceAtLeast(SimConfig.MIN_POS_Y)
                    maxY = (standRow * 40 + 26).coerceAtMost(maxBoardY)
                }
            }
            if (minX > maxX || minY > maxY) continue
            if (maxX - minX + 1 < minStepPx || maxY - minY + 1 < minStepPx) continue

            // 若紧邻 1 格处即为钉子（其正交十字火臂覆盖斜邻格），收缩近端边缘确保转向后亦不踏入斜向火臂
            if (pDir != 1) {
                val shiftCheck = if (facingDirIdx == aimDirIdx) 0 else turnMarginPx - 1
                if (aimDirIdx == 0 && simHazard.isHitboxUnsafeEver((minX - shiftCheck).coerceAtLeast(SimConfig.MIN_POS_X), (minY + maxY) / 2, arriveMs)) {
                    minX = (standCol * 40 - 4 + shiftCheck).coerceAtLeast(minX)
                } else if (aimDirIdx == 2 && simHazard.isHitboxUnsafeEver((maxX + shiftCheck).coerceAtMost(maxBoardX), (minY + maxY) / 2, arriveMs)) {
                    maxX = (standCol * 40 + 4 - shiftCheck).coerceAtMost(maxX)
                } else if (aimDirIdx == 1 && simHazard.isHitboxUnsafeEver((minX + maxX) / 2, (minY - shiftCheck).coerceAtLeast(SimConfig.MIN_POS_Y), arriveMs)) {
                    minY = (standRow * 40 + 39 + shiftCheck).coerceAtLeast(minY)
                } else if (aimDirIdx == 3 && simHazard.isHitboxUnsafeEver((minX + maxX) / 2, (maxY + shiftCheck).coerceAtMost(maxBoardY), arriveMs)) {
                    maxY = (standRow * 40 + 40 - shiftCheck).coerceAtMost(maxY)
                }
                if (minX > maxX || minY > maxY) continue
                if (maxX - minX + 1 < minStepPx || maxY - minY + 1 < minStepPx) continue
            }

            var repX = selfPosX.coerceIn(minX, maxX)
            var repY = selfPosY.coerceIn(minY, maxY)
            if (SimConfig.pixelToGridRow(repY, rows) != standRow ||
                SimConfig.pixelToGridCol(repX, cols) != standCol
            ) {
                continue
            }

            fun isRectTurnAndFireExecutable(testX: Int, testY: Int, curMinX: Int, curMaxX: Int, curMinY: Int, curMaxY: Int): Boolean {
                if (pDir != 1 && simHazard.isHitboxUnsafeEver(testX, testY, arriveMs)) return false
                val alreadyInRectAndAligned = selfPosX in curMinX..curMaxX &&
                    selfPosY in curMinY..curMaxY &&
                    facingDirIdx == aimDirIdx
                val shiftMs = BotHazardModel.pxToDurationMs(abs(selfPosX - testX) + abs(selfPosY - testY), speedLevel)
                val fireMs = arriveMs + shiftMs
                if (alreadyInRectAndAligned) {
                    return KinematicSafetyShield.isTankFireFrameSafe(
                        hazard = simHazard,
                        startPosX = testX,
                        startPosY = testY,
                        startRemSubPx = 0L,
                        proposedDirIdx = -1,
                        speedLevel = speedLevel,
                        canPassBox = canPassBox,
                        invulnEndMs = 0,
                        cursor33 = stepCursor33,
                        cursor45 = stepCursor45,
                        orthCursor = orthCursorScratch,
                        fireAtMs = fireMs,
                    )
                }
                val aimEnum = BotHazardModel.DIR_ENUMS[aimDirIdx]
                stepCursor33.set(testX, testY, 0L)
                simHazard.stepKinematics(stepCursor33, aimEnum, speedLevel, 33L, fireMs, canPassBox)
                stepCursor45.set(testX, testY, 0L)
                simHazard.stepKinematics(stepCursor45, aimEnum, speedLevel, 45L, fireMs, canPassBox)
                val inStand =
                    SimConfig.pixelToGridRow(stepCursor33.posY, rows) == standRow &&
                        SimConfig.pixelToGridCol(stepCursor33.posX, cols) == standCol &&
                        SimConfig.pixelToGridRow(stepCursor45.posY, rows) == standRow &&
                        SimConfig.pixelToGridCol(stepCursor45.posX, cols) == standCol
                if (!inStand) return false

                // 优先：进入半身框后可直接在同帧 (move = aimDir, placeBomb = true) 转向并发射（覆盖对角墙微滑移仍安全的场景）
                val p33X = stepCursor33.posX
                val p33Y = stepCursor33.posY
                val p45X = stepCursor45.posX
                val p45Y = stepCursor45.posY
                if (KinematicSafetyShield.isTankFireFrameSafe(
                        hazard = simHazard,
                        startPosX = testX,
                        startPosY = testY,
                        startRemSubPx = 0L,
                        proposedDirIdx = aimDirIdx,
                        speedLevel = speedLevel,
                        canPassBox = canPassBox,
                        invulnEndMs = 0,
                        cursor33 = stepCursor33,
                        cursor45 = stepCursor45,
                        orthCursor = orthCursorScratch,
                        fireAtMs = fireMs,
                    )
                ) {
                    return true
                }
                // 次选：先单步转向留在正交半身带内，下一帧零位移发射
                val staysOrth = if (aimDirIdx == 0 || aimDirIdx == 2) {
                    p33Y in curMinY..curMaxY && p45Y in curMinY..curMaxY
                } else {
                    p33X in curMinX..curMaxX && p45X in curMinX..curMaxX
                }
                if (!staysOrth) return false
                if (pDir != 1 && (simHazard.isHitboxUnsafeEver(p33X, p33Y, fireMs) || simHazard.isHitboxUnsafeEver(p45X, p45Y, fireMs))) {
                    return false
                }
                return KinematicSafetyShield.isTankFireFrameSafe(
                    hazard = simHazard,
                    startPosX = p33X,
                    startPosY = p33Y,
                    startRemSubPx = 0L,
                    proposedDirIdx = -1,
                    speedLevel = speedLevel,
                    canPassBox = canPassBox,
                    invulnEndMs = 0,
                    cursor33 = stepCursor33,
                    cursor45 = stepCursor45,
                    orthCursor = orthCursorScratch,
                    fireAtMs = fireMs + 33,
                )
            }

            if (!isRectTurnAndFireExecutable(repX, repY, minX, maxX, minY, maxY)) {
                // 若因斜邻格墙体触发 tryAlignOrNudge 导致浅缘处转向被推回火线（如 pDir=3 浅缘 y=+46 被上推 6px），尝试收缩至深缘子带
                if (pDir == 3) {
                    val deepMinY = (standRow * 40 + 53).coerceAtLeast(minY)
                    if (maxY - deepMinY + 1 >= minStepPx) {
                        val deepRepY = selfPosY.coerceIn(deepMinY, maxY)
                        if (SimConfig.pixelToGridRow(deepRepY, rows) == standRow &&
                            isRectTurnAndFireExecutable(repX, deepRepY, minX, maxX, deepMinY, maxY)
                        ) {
                            minY = deepMinY
                            repY = deepRepY
                        } else {
                            continue
                        }
                    } else {
                        continue
                    }
                } else {
                    continue
                }
            }

            val distPx = abs(selfPosX - repX) + abs(selfPosY - repY)
            if (distPx < bestDistPx) {
                bestDistPx = distPx
                halfBodyFound = true
                halfBodyMinX = minX
                halfBodyMaxX = maxX
                halfBodyMinY = minY
                halfBodyMaxY = maxY
                halfBodyRepX = repX
                halfBodyRepY = repY
            }
        }
        return halfBodyFound
    }

    /**
     * 计算主动卡位格 `(br, bc)` 的边缘探头 `TOUCH_RECT` 截停带：
     * - 角色中心留在正交安全邻格 `nCell = (nr, nc)`，仅向弹道格 `(br, bc)` 探出几像素，
     *   利用 `CA.exe sub_55E32C` 的 40×40 阻挡盒完成无伤截停（下方探头严格 0 px² 火焰重叠，
     *   其余方向最深处也 < 320 px² 免伤且保留 >= 10px 带宽适配高速单拍步长）。
     * - 沿弹道轴严禁蹭入上一格 `src`（满足 `!overlapsSrc && overlapsDst`）。
     */
    private fun computeBodyBlockTouchRect(
        hazard: BotHazardModel,
        navigator: BotSippNavigator,
        selfCell: Int,
        br: Int,
        bc: Int,
        enemyFireDirIdx: Int,
        invulnEndMs: Int,
        canPassBox: Boolean,
    ): Boolean {
        halfBodyFound = false
        val rows = hazard.rows
        val cols = hazard.cols
        val maxBoardX = (cols - 1) * SimConfig.CELL_PX
        val maxBoardY = rows * SimConfig.CELL_PX - 1
        val srcR = br - BotHazardModel.DIR_DR[enemyFireDirIdx]
        val srcC = bc - BotHazardModel.DIR_DC[enemyFireDirIdx]

        val p1 = (enemyFireDirIdx + 1) and 3
        val p2 = (enemyFireDirIdx + 3) and 3
        // 横向弹道优先选下方邻格（pDir == 3 全带 0 px² 火焰重叠）
        val firstP = if (p2 == 3) p2 else p1
        val secondP = if (firstP == p1) p2 else p1

        var bestChoiceScore = Int.MIN_VALUE
        for (attempt in 0..1) {
            val pDir = if (attempt == 0) firstP else secondP
            val nr = br + BotHazardModel.DIR_DR[pDir]
            val nc = bc + BotHazardModel.DIR_DC[pDir]
            if (nr !in 0 until rows || nc !in 0 until cols) continue
            val nCell = nr * cols + nc
            val nDist = if (nCell == selfCell) 0 else navigator.standDist[nCell]
            if (nDist !in 0..MAX_BODY_BLOCK_DIST) continue
            val arriveMs = if (nCell == selfCell) 0 else navigator.standArriveMs[nCell]
            if (!hazard.isPassableAt(nCell, arriveMs, canPassBox, avoidObstacles = true)) continue
            if (hazard.firstCellUnsafeMs(nCell, max(arriveMs, invulnEndMs), BotHazardModel.MAX_HORIZON_MS) < arriveMs + 1_800) {
                continue
            }

            val minX: Int
            val maxX: Int
            val minY: Int
            val maxY: Int
            val deepX: Int
            val deepY: Int
            if (BotHazardModel.DIR_DR[enemyFireDirIdx] != 0) {
                // 纵向弹道：留在左/右安全邻格 nc，仅向 bc 列探出 1..10px（带长 10px 适配高速步长，最大重叠 90 px² << 320）
                if (pDir == 0) {
                    minX = (bc * 40 - 39).coerceAtLeast(SimConfig.MIN_POS_X)
                    maxX = (bc * 40 - 30).coerceAtMost(maxBoardX)
                    deepX = maxX
                } else {
                    minX = (bc * 40 + 30).coerceAtLeast(SimConfig.MIN_POS_X)
                    maxX = (bc * 40 + 39).coerceAtMost(maxBoardX)
                    deepX = minX
                }
                if (enemyFireDirIdx == 3) {
                    // 敌坦向下射（src = br - 1）：要求 posY - 39 >= br * 40 => posY >= br * 40 + 39
                    minY = (br * 40 + 39).coerceAtLeast(SimConfig.MIN_POS_Y)
                    maxY = (br * 40 + 44).coerceAtMost(maxBoardY)
                } else {
                    // 敌坦向上射（src = br + 1）：要求 posY + 1 <= (br + 1) * 40 => posY <= br * 40 + 39
                    minY = (br * 40 + 34).coerceAtLeast(SimConfig.MIN_POS_Y)
                    maxY = (br * 40 + 39).coerceAtMost(maxBoardY)
                }
                deepY = (minY + maxY) / 2
            } else {
                // 横向弹道：留在下/上安全邻格 nr，仅向 br 行探出几像素
                if (enemyFireDirIdx == 2) {
                    // 敌坦向右射（src = bc - 1）：要求 posX >= bc * 40
                    minX = (bc * 40).coerceAtLeast(SimConfig.MIN_POS_X)
                    maxX = (bc * 40 + 6).coerceAtMost(maxBoardX)
                } else {
                    // 敌坦向左射（src = bc + 1）：要求 posX + 40 <= (bc + 1) * 40 => posX <= bc * 40
                    minX = (bc * 40 - 6).coerceAtLeast(SimConfig.MIN_POS_X)
                    maxX = (bc * 40).coerceAtMost(maxBoardX)
                }
                deepX = (minX + maxX) / 2
                if (pDir == 3) {
                    // 下方安全邻格 nr = br + 1：探入 1..12px，全带严格 0 px² 火焰重叠（posY >= br*40 + 55 即 0 重叠）
                    minY = (br * 40 + 67).coerceAtLeast(SimConfig.MIN_POS_Y)
                    maxY = (br * 40 + 78).coerceAtMost(maxBoardY)
                    deepY = minY
                } else {
                    // 上方安全邻格 nr = br - 1：探入 1..10px，最大重叠 32*9 = 288 px² < 320 免伤
                    minY = (br * 40).coerceAtLeast(SimConfig.MIN_POS_Y)
                    maxY = (br * 40 + 9).coerceAtMost(maxBoardY)
                    deepY = maxY
                }
            }
            if (minX > maxX || minY > maxY) continue
            val repX = (minX + maxX) / 2
            val repY = (minY + maxY) / 2
            // 角色逻辑中心必须保持在安全邻格 (nr, nc) 内，不探入弹道格
            if (SimConfig.pixelToGridRow(repY, rows) != nr || SimConfig.pixelToGridCol(repX, cols) != nc) continue
            if (!SimBombTrajectory.isActorBoxBlockingStep(repX, repY, srcR, srcC, br, bc)) continue
            val safeStart = max(arriveMs, invulnEndMs)
            val safeEnd = arriveMs + BLOCK_MIN_SAFE_MARGIN_MS
            if (hazard.isHitboxUnsafeMsRange(repX, repY, safeStart, safeEnd)) continue
            if (hazard.isHitboxUnsafeMsRange(deepX, deepY, safeStart, safeEnd)) continue

            // 优先选距离更近的邻格；同距离时横向弹道优先下方 0 火焰面积邻格（pDir == 3）
            val choiceScore = (if (pDir == 3) 120 else 0) - nDist * 200
            if (choiceScore > bestChoiceScore) {
                bestChoiceScore = choiceScore
                halfBodyFound = true
                halfBodyRetreatDir = pDir
                halfBodyRetreatCell = nCell
                halfBodyStandDist = nDist
                halfBodyArriveMs = arriveMs
                halfBodyMinX = minX
                halfBodyMaxX = maxX
                halfBodyMinY = minY
                halfBodyMaxY = maxY
                halfBodyRepX = repX
                halfBodyRepY = repY
            }
        }
        return halfBodyFound
    }

    private fun estimateCandidatePriority(
        hazard: BotHazardModel,
        standCell: Int,
        dist: Int,
        power: Int,
        isRemote: Boolean,
        slide: SimSlideResult,
        enemyCells: IntArray,
        enemyTrapped: BooleanArray,
        enemyCount: Int,
        cols: Int,
    ): Int {
        val blastR = if (isRemote) slide.simRow else standCell / cols
        val blastC = if (isRemote) slide.simCol else standCell % cols
        val blastCell = blastR * cols + blastC
        var prio = 0
        for (e in 0 until enemyCount) {
            if (enemyTrapped[e]) continue
            val ec = enemyCells[e]
            val er = ec / cols
            val ecol = ec % cols
            if (isCellInSimulatedBlastCross(hazard, blastR, blastC, power, er, ecol)) {
                prio += when {
                    isRemote && slide.hitPin -> 3_200
                    isRemote && slide.crossedBarbedWire -> 1_800
                    isRemote -> 1_300
                    else -> 1_100
                }
            } else {
                val m = abs(er - blastR) + abs(ec - blastC)
                if (m <= power + 1) {
                    prio += (if (slide.crossedBarbedWire) 650 else 360) - m * 50
                }
            }
        }
        val boxHits = hazard.countNewBoxesHitAt(blastCell, power)
        if (boxHits > 0) {
            prio += boxHits * 300
        }
        if (prio <= 0) return 0
        return prio - dist * 160
    }

    private fun hasOwnAdjacentBombAtLanding(
        obs: BattleObservationView,
        hazard: BotHazardModel,
        selfSlotId: Int,
        landR: Int,
        landC: Int,
        aimDirIdx: Int,
    ): Boolean {
        val fwdR = landR + BotHazardModel.DIR_DR[aimDirIdx]
        val fwdC = landC + BotHazardModel.DIR_DC[aimDirIdx]
        if (fwdR in 0 until hazard.rows && fwdC in 0 until hazard.cols) {
            val fwdCell = fwdR * hazard.cols + fwdC
            for (i in 0 until hazard.bombCount) {
                if (hazard.bombOwner[i] == selfSlotId && hazard.bombCell[i] == fwdCell) {
                    return true
                }
            }
        }
        for (i in 0 until obs.bombCount) {
            if (obs.bombOwnerAt(i) == selfSlotId && obs.bombRowAt(i) == fwdR && obs.bombColAt(i) == fwdC) {
                return true
            }
        }
        return false
    }

    private fun areAlliesSafeFromShot(
        base: BotHazardModel,
        sim: BotHazardModel,
        navigator: BotSippNavigator,
        newBombIdx: Int,
        fullHorizonMs: Int,
        allyCells: IntArray,
        allyPosX: IntArray,
        allyPosY: IntArray,
        allyTrapped: BooleanArray,
        allyCount: Int,
    ): Boolean {
        for (a in 0 until allyCount) {
            val aCell = allyCells[a]
            val ax = allyPosX[a]
            val ay = allyPosY[a]
            val hitByNew = sim.isCellHitByBomb(aCell, newBombIdx) ||
                hasAcceleratedChainHit(base, sim, aCell, minAdvanceMs = 1) ||
                ((ax > 0 || ay > 0) && !base.isHitboxUnsafeEver(ax, ay) && sim.isHitboxUnsafeEver(ax, ay))
            if (!hitByNew) continue
            if (allyTrapped[a]) return false
            val allyOk = navigator.searchTacticalOrEscape(
                hazard = sim,
                startCell = aCell,
                startMs = 0,
                startPosX = ax,
                startPosY = ay,
                startRemSubPx = 0L,
                speedLevel = 5,
                minEvalMs = fullHorizonMs,
                maxSearchMs = BotHazardModel.MAX_HORIZON_MS,
                requireEscapeAtEnd = true,
                scoringMode = false,
                inDangerMode = true,
                invulnEndMs = 0,
                canPassBox = false,
                avoidObstacles = false,
                cellStaticScore = null,
                safeDist = null,
                distToEnemy = null,
                localThreatDist = 0,
                prevDirIdx = -1,
                dirInertiaBonus = 0,
                startBlockedMask = 0,
            )
            if (!allyOk) return false
        }
        return true
    }

    private fun hasAcceleratedChainHit(
        base: BotHazardModel,
        sim: BotHazardModel,
        cell: Int,
        minAdvanceMs: Int,
    ): Boolean {
        val mask = sim.cellBombMask[cell]
        if (mask == 0L) return false
        var rem = mask
        while (rem != 0L) {
            val idx = rem.countTrailingZeroBits()
            rem = rem and (rem - 1L)
            if (idx < base.bombCount && sim.bombExplodeMs[idx] + minAdvanceMs <= base.bombExplodeMs[idx]) {
                return true
            }
        }
        return false
    }

    private fun burnsCriticalOrNearItem(
        obs: BattleObservationView,
        base: BotHazardModel,
        sim: BotHazardModel,
        cols: Int,
        selfRow: Int,
        selfCol: Int,
        power: Int,
        newBombIdx: Int,
        separatedByBarrier: Boolean,
        rawItemValue: IntArray,
        distToEnemy: IntArray,
    ): Boolean {
        val maxCheckDist = power + 4
        val checkSpring = separatedByBarrier && !(obs.selfActiveItemKind == ActiveItemKind.SPRING && obs.selfActiveItemCount > 0)
        for (i in 0 until obs.groundItemCount) {
            val r = obs.groundItemRowAt(i)
            val c = obs.groundItemColAt(i)
            if (!obs.inBounds(r, c)) continue
            val cell = r * cols + c
            val hit = sim.isCellHitByBomb(cell, newBombIdx) || hasAcceleratedChainHit(base, sim, cell, 1)
            if (!hit) continue
            if (checkSpring && obs.groundItemCategoryAt(i) == BattleItemCategory.SPRING) return true
            if (rawItemValue[cell] >= 2_000) {
                val selfManh = abs(r - selfRow) + abs(c - selfCol)
                if (selfManh <= maxCheckDist && distToEnemy[cell] >= selfManh) {
                    return true
                }
            }
        }
        return false
    }

    private fun computeLocalSafeDist(
        g: BotHazardModel,
        cols: Int,
        cellCount: Int,
        canPassBox: Boolean,
        stepMs: Int,
    ) {
        safeDistScratch.fill(1_000, 0, cellCount)
        var head = 0
        var tail = 0
        for (c in 0 until cellCount) {
            if (g.terrain[c] == BotHazardModel.TERRAIN_EMPTY &&
                g.isCellSafeMsRange(c, 0, 220) &&
                g.countEscapeDirsAtMs(c, 0, stepMs, canPassBox, avoidObstacles = true) >= 3
            ) {
                safeDistScratch[c] = 0
                bfsQueue[tail++] = c
            }
        }
        val rows = g.rows
        while (head < tail) {
            val cur = bfsQueue[head++]
            val nd = safeDistScratch[cur] + 1
            val r = cur / cols
            val c = cur % cols
            for (d in 0 until 4) {
                val nr = r + BotHazardModel.DIR_DR[d]
                val nc = c + BotHazardModel.DIR_DC[d]
                if (nr !in 0 until rows || nc !in 0 until cols) continue
                val nCell = nr * cols + nc
                if (safeDistScratch[nCell] != 1_000) continue
                if (BotHazardModel.blocksMove(g.terrain[nCell])) continue
                if ((g.terrain[nCell] == BotHazardModel.TERRAIN_BOX || g.terrain[nCell] == BotHazardModel.TERRAIN_BREAKING_BOX) && !canPassBox) continue
                if (g.hasActiveBombAtCell(nCell, 0)) continue
                safeDistScratch[nCell] = nd
                bfsQueue[tail++] = nCell
            }
        }
    }

    private fun computeWalkCostWithWire(
        g: BotHazardModel,
        cols: Int,
        cellCount: Int,
        enemyCells: IntArray,
        enemyCount: Int,
        targetCell: Int,
        allowWire: Boolean,
    ): Int {
        walkCostScratch.fill(INF_WALK_COST, 0, cellCount)
        walkVisitedScratch.fill(false, 0, cellCount)
        for (i in 0 until enemyCount) {
            walkCostScratch[enemyCells[i]] = 0
        }
        val rows = g.rows
        for (iter in 0 until cellCount) {
            var u = -1
            var best = INF_WALK_COST
            for (c in 0 until cellCount) {
                if (!walkVisitedScratch[c] && walkCostScratch[c] < best) {
                    best = walkCostScratch[c]
                    u = c
                }
            }
            if (u < 0) break
            if (u == targetCell) return best
            walkVisitedScratch[u] = true
            val stepCost = when {
                g.terrain[u] == BotHazardModel.TERRAIN_BARBED_WIRE -> 6
                g.terrain[u] == BotHazardModel.TERRAIN_BOX && g.boxDestroyMs[u] == BotHazardModel.INF_TIME -> 4
                else -> 1
            }
            val r = u / cols
            val c = u % cols
            val cand = best + stepCost
            for (d in 0 until 4) {
                val nr = r + BotHazardModel.DIR_DR[d]
                val nc = c + BotHazardModel.DIR_DC[d]
                if (nr !in 0 until rows || nc !in 0 until cols) continue
                val v = nr * cols + nc
                val tv = g.terrain[v]
                val blocked = if (allowWire) tv == BotHazardModel.TERRAIN_WALL else BotHazardModel.blocksMove(tv)
                if (!blocked && cand < walkCostScratch[v]) {
                    walkCostScratch[v] = cand
                }
            }
        }
        return walkCostScratch[targetCell]
    }

    companion object {
        private const val MAX_TANK_STAND_DIST = 6
        private const val TOP_TANK_STAND_CANDIDATES = 10
        private const val PIN_SNIPE_DANGER_PENALTY = 1_400
        private const val CORRIDOR_BARREL_END_PENALTY = 550
        private const val MAX_BODY_BLOCK_DIST = 5
        private const val BLOCK_MIN_SAFE_MARGIN_MS = 1_400
        private const val BLOCK_ABORT_UNSAFE_MS = 1_250
        private const val MAX_BLOCK_HOLD_MS = 900L
        private const val BLOCK_SUCCESS_COOLDOWN_MS = 450L
        private const val BLOCK_TIMEOUT_COOLDOWN_MS = 600L
        private const val INF_WALK_COST = 1_000
    }
}
