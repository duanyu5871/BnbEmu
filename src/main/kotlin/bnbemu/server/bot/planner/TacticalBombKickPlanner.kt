package bnbemu.server.bot.planner

import bnbemu.data.ActiveItemKind
import bnbemu.data.BattleItemCategory
import bnbemu.data.TileDirMask
import bnbemu.domain.MAX_SESSION_SLOTS
import bnbemu.server.bot.BattleObservationView
import bnbemu.server.bot.BotMoveDirection
import bnbemu.server.bot.control.MacroPlan
import bnbemu.server.bot.model.BotHazardModel
import bnbemu.server.bot.nav.BotSippNavigator
import bnbemu.server.sim.SimConfig
import bnbemu.server.sim.SimKinematicCursor
import bnbemu.server.sim.SimSlideResult
import kotlin.math.abs
import kotlin.math.max
import kotlin.math.min

/**
 * 零堆分配踢泡战术规划器（按 `obs.selfCanKick && !obs.selfIsRiding` 全图能力驱动，无地图白名单）：
 *
 * 1. **阶段一（常驻兜底）**：绝境保命破例踢泡（[planEmergencyEscapeKick]）——当常规 SIPP 寻路、绝境弹簧鞋与紧急推箱均无解时，
 *    扫描 `0..3` 步安全可达站位紧邻的可踢静止水泡，经 [BotHazardModel] 反事实踢泡轨迹推演验证不误伤队友且能打通永久安全逃生路后，
 *    显式产出 `MacroPlan.Mode.KICK_BOMB` 破例踢走封门/威胁水泡求生；
 * 2. **阶段三（主动战术踢泡与踢钉半身连锁连招）**：受 `TacticalParams.enableActiveBombKick` 门控（默认 `true`）：
 *    - **跨障/射钉踢泡站位势场（[applyKickTacticalFields]）**：向 `cellStaticScore` 注入双泡踢钉连锁与隔铁丝网踢泡炮位引导梯度；
 *    - **双泡踢钉半身连锁瞬爆（Two-Bomb Pin-Chain Half-Body Combo）**：
 *      前格 `C_front` 落首泡 -> 远离钉子方向半身退 `>=25px` 入后格 `C_rear` 落次泡并同拍踢出前泡撞击固定钉子 ->
 *      踢后向前微进并向正交安全邻格 `C_side` 半身探入（`< 320 px²` 免伤带），瞬间连锁引爆后泡横扫另一方向/铁丝网对侧敌人且自身零受伤；
 *    - **单泡主动放踢远射（One-Bomb Place-and-Kick）**：放置单泡后半身退步踢入固定钉子瞬狙或跨铁丝网远程投送；
 *    - **现役水泡主动战术踢击**：对场上现役水泡评估踢钉瞬爆、跨铁丝网轰炸、封死/压缩敌方空间、加速连锁突袭与受压反踢排险。
 */
internal class TacticalBombKickPlanner {

    private var bufCells = 0
    private var approachDist = IntArray(0)
    private var approachArriveMs = IntArray(0)
    private var approachFirstDir = IntArray(0)
    private var approachFirstWp = IntArray(0)
    private var bfsQueue = IntArray(0)
    private var safeDistScratch = IntArray(0)
    private var walkCostScratch = IntArray(0)
    private var walkVisitedScratch = BooleanArray(0)

    private val enemyReachBefore = IntArray(MAX_SESSION_SLOTS)
    private val enemyReachPinOnly = IntArray(MAX_SESSION_SLOTS)

    private val slideScratch = SimSlideResult()
    private val simCursor = SimKinematicCursor()
    private val testCursor = SimKinematicCursor()

    // 双泡踢钉连锁 / 单泡放踢连招跨拍状态锁存（驱动 Stage A 落前泡 -> Stage B 半身退后落次泡 -> Stage C 踢前泡）
    private var comboFrontCell: Int = -1
    private var comboRearCell: Int = -1
    private var comboPinCell: Int = -1
    private var comboKickDir: Int = -1
    private var comboOrthDir: Int = -1
    private var comboPlaceRear: Boolean = false
    private var comboStartedAtMs: Long = -1L

    // 踢向近距钉子后的亚格半身免伤躲避框锁存（待目标泡实际锁存 pendingKick 或起飞后激活 TOUCH_RECT，火焰散尽立即释放）
    private var dodgeArmedBombId: Int = -1
    private var dodgeLatched: Boolean = false
    private var dodgeFrontCell: Int = -1
    private var dodgeApproachCell: Int = -1
    private var dodgeMinX: Int = 0
    private var dodgeMaxX: Int = 0
    private var dodgeMinY: Int = 0
    private var dodgeMaxY: Int = 0
    private var dodgeExpireAtMs: Long = 0L

    // 半身矩形临时计算槽（零分配）
    private var rectMinXScratch: Int = 0
    private var rectMaxXScratch: Int = 0
    private var rectMinYScratch: Int = 0
    private var rectMaxYScratch: Int = 0
    private var dodgeMinXScratch: Int = 0
    private var dodgeMaxXScratch: Int = 0
    private var dodgeMinYScratch: Int = 0
    private var dodgeMaxYScratch: Int = 0
    private var dodgeApproachScratch: Int = -1
    private var dodgeOrthDirScratch: Int = -1

    var outFirstDir: Int = -1
        private set
    var outFirstWaypointCell: Int = -1
        private set
    var outStandCell: Int = -1
        private set
    var outTargetBombId: Int = -1
        private set
    var outKickDirIdx: Int = -1
        private set
    var outScore: Int = Int.MIN_VALUE
        private set
    var outIsInProgressCombo: Boolean = false
        private set

    fun reset() {
        clearOutput()
        clearCombo()
        clearDodge()
    }

    fun abortPendingSetup() {
        clearCombo()
    }

    private fun clearOutput() {
        outFirstDir = -1
        outFirstWaypointCell = -1
        outStandCell = -1
        outTargetBombId = -1
        outKickDirIdx = -1
        outScore = Int.MIN_VALUE
        outIsInProgressCombo = false
    }

    private fun clearCombo() {
        comboFrontCell = -1
        comboRearCell = -1
        comboPinCell = -1
        comboKickDir = -1
        comboOrthDir = -1
        comboPlaceRear = false
        comboStartedAtMs = -1L
    }

    private fun clearDodge() {
        dodgeArmedBombId = -1
        dodgeLatched = false
        dodgeFrontCell = -1
        dodgeApproachCell = -1
        dodgeMinX = 0
        dodgeMaxX = 0
        dodgeMinY = 0
        dodgeMaxY = 0
        dodgeExpireAtMs = 0L
    }

    private fun ensureBuffers(cellCount: Int) {
        if (bufCells >= cellCount) return
        bufCells = cellCount
        approachDist = IntArray(cellCount)
        approachArriveMs = IntArray(cellCount)
        approachFirstDir = IntArray(cellCount)
        approachFirstWp = IntArray(cellCount)
        bfsQueue = IntArray(cellCount)
        safeDistScratch = IntArray(cellCount)
        walkCostScratch = IntArray(cellCount)
        walkVisitedScratch = BooleanArray(cellCount)
    }

    /**
     * 向 `cellStaticScore` 注入步行踢泡战术势场：
     * 1) 固定钉子射线上具备“双泡踢钉连锁覆盖侧向/隔网敌人”或“单泡踢钉直狙敌人”的前置站位梯度；
     * 2) 屏障隔断（如铁丝网对峙无坦克）时，可从网前踢泡穿网压制敌人的发射站位梯度。
     */
    fun applyKickTacticalFields(
        obs: BattleObservationView,
        enableActiveBombKick: Boolean,
        hazard: BotHazardModel,
        cols: Int,
        separatedByBarrier: Boolean,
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
        if (!enableActiveBombKick || !obs.selfCanKick || obs.selfIsRiding || enemyCount <= 0) return
        val rows = hazard.rows
        val cellCount = hazard.cellCount
        if (cellCount <= 0) return
        ensureBuffers(cellCount)

        val selfSlot = obs.selfSlotId
        val selfRow = obs.selfGridRow
        val selfCol = obs.selfGridCol
        val power = obs.selfBombPower.coerceIn(1, 15)
        val canTwoBombChain = obs.selfBombCapacity >= 2 && power >= 2

        safeDistScratch.fill(0, 0, cellCount)
        var qHead = 0
        var qTail = 0

        // 1) 固定钉子单泡直狙 & 双泡连锁前置炮位势场
        for (pCell in 0 until cellCount) {
            if (!hazard.isPinTile[pCell] || hazard.terrain[pCell] != BotHazardModel.TERRAIN_EMPTY) continue
            val pr = pCell / cols
            val pc = pCell % cols
            var pinDirectEnemy = false
            for (e in 0 until enemyCount) {
                if (enemyTrapped[e]) continue
                val ec = enemyCells[e]
                if (isCellInSimulatedBlastCross(hazard, pr, pc, power, ec / cols, ec % cols)) {
                    pinDirectEnemy = true
                    break
                }
            }

            for (backDir in 0 until 4) {
                val kickDir = BotHazardModel.oppositeDirIndex(backDir)
                val bDr = BotHazardModel.DIR_DR[backDir]
                val bDc = BotHazardModel.DIR_DC[backDir]
                val maxD = if (canTwoBombChain) min(power - 1, 5) else 4
                for (d in 1..maxD) {
                    val rf = pr + bDr * d
                    val cf = pc + bDc * d
                    val rr = pr + bDr * (d + 1)
                    val cr = pc + bDc * (d + 1)
                    if (rf !in 0 until rows || cf !in 0 until cols || rr !in 0 until rows || cr !in 0 until cols) break
                    val frontCell = rf * cols + cf
                    val rearCell = rr * cols + cr
                    if (hazard.terrain[frontCell] != BotHazardModel.TERRAIN_EMPTY ||
                        hazard.terrain[rearCell] != BotHazardModel.TERRAIN_EMPTY ||
                        hazard.isPinTile[frontCell] ||
                        hazard.isPinTile[rearCell] ||
                        hazard.isCellUnsafeEver(frontCell) ||
                        hazard.isCellUnsafeEver(rearCell)
                    ) {
                        continue
                    }
                    if (!canStepBetweenCells(hazard, rf, cf, rr, cr, backDir) ||
                        !canStepBetweenCells(hazard, rr, cr, rf, cf, kickDir)
                    ) {
                        continue
                    }
                    hazard.resolveSlideAt(slideScratch, rf, cf, BotHazardModel.DIR_ENUMS[kickDir], 0, excludeSlotId = selfSlot)
                    if (!slideScratch.hitPin || slideScratch.simRow != pr || slideScratch.simCol != pc) continue

                    var bonus = if (pinDirectEnemy) 1_120 - d * 45 else 0
                    if (canTwoBombChain && d + 1 <= power &&
                        isCellInSimulatedBlastCross(hazard, pr, pc, power, rr, cr) &&
                        hasSafeOrthogonalNeighbor(hazard, rf, cf, kickDir)
                    ) {
                        for (e in 0 until enemyCount) {
                            if (enemyTrapped[e]) continue
                            val ec = enemyCells[e]
                            val er = ec / cols
                            val ecol = ec % cols
                            if (isCellInSimulatedBlastCross(hazard, rr, cr, power, er, ecol)) {
                                val b = 1_360 - d * 50
                                if (b > bonus) bonus = b
                            } else if (separatedByBarrier) {
                                val manh = abs(rr - er) + abs(cr - ecol)
                                if (manh <= power + 2) {
                                    val b = (680 - manh * 55).coerceAtLeast(140)
                                    if (b > bonus) bonus = b
                                }
                            }
                        }
                    }
                    if (bonus > 0) {
                        bonus = scaleBonusForAllies(bonus, rf, cf, selfRow, selfCol, selfSlot, cols, allyCells, allySlotIds, allyTrapped, allyCount, untrappedAllyCount)
                        if (bonus > safeDistScratch[frontCell]) {
                            safeDistScratch[frontCell] = bonus
                            if (qTail < cellCount) bfsQueue[qTail++] = frontCell
                        }
                    }
                }
            }
        }

        // 2) 铁丝网隔断环境下无坦克时的跨网踢泡压制炮位势场
        if (separatedByBarrier) {
            for (frontCell in 0 until cellCount) {
                if (hazard.terrain[frontCell] != BotHazardModel.TERRAIN_EMPTY ||
                    hazard.isPinTile[frontCell] ||
                    hazard.isCellUnsafeEver(frontCell)
                ) {
                    continue
                }
                val rf = frontCell / cols
                val cf = frontCell % cols
                var bestBonus = 0
                for (kickDir in 0 until 4) {
                    val backDir = BotHazardModel.oppositeDirIndex(kickDir)
                    val rr = rf + BotHazardModel.DIR_DR[backDir]
                    val cr = cf + BotHazardModel.DIR_DC[backDir]
                    if (rr !in 0 until rows || cr !in 0 until cols) continue
                    val rearCell = rr * cols + cr
                    if (hazard.terrain[rearCell] != BotHazardModel.TERRAIN_EMPTY || hazard.isCellUnsafeEver(rearCell)) continue
                    if (!canStepBetweenCells(hazard, rf, cf, rr, cr, backDir) ||
                        !canStepBetweenCells(hazard, rr, cr, rf, cf, kickDir)
                    ) {
                        continue
                    }
                    hazard.resolveSlideAt(slideScratch, rf, cf, BotHazardModel.DIR_ENUMS[kickDir], 0, excludeSlotId = selfSlot)
                    if (!slideScratch.crossedBarbedWire) continue
                    val lr = slideScratch.simRow
                    val lc = slideScratch.simCol
                    for (e in 0 until enemyCount) {
                        if (enemyTrapped[e]) continue
                        val ec = enemyCells[e]
                        val er = ec / cols
                        val ecol = ec % cols
                        if (isCellInSimulatedBlastCross(hazard, lr, lc, power, er, ecol)) {
                            val b = if (slideScratch.hitPin) 1_150 else 860
                            if (b > bestBonus) bestBonus = b
                        } else {
                            val manh = abs(lr - er) + abs(lc - ecol)
                            if (manh <= power + 2) {
                                val b = (560 - manh * 55).coerceAtLeast(100)
                                if (b > bestBonus) bestBonus = b
                            }
                        }
                    }
                }
                if (bestBonus > 0) {
                    val adj = scaleBonusForAllies(bestBonus, rf, cf, selfRow, selfCol, selfSlot, cols, allyCells, allySlotIds, allyTrapped, allyCount, untrappedAllyCount)
                    if (adj > safeDistScratch[frontCell]) {
                        safeDistScratch[frontCell] = adj
                        if (qTail < cellCount) bfsQueue[qTail++] = frontCell
                    }
                }
            }
        }

        // 3) 沿空地向外多跳衰减扩散势场（使远端出生点/发育位也能沿单调梯度自动导航至踢钉连锁/跨网发射位）
        walkVisitedScratch.fill(false, 0, cellCount)
        for (i in 0 until qTail) {
            walkVisitedScratch[bfsQueue[i]] = true
        }
        var qSize = qTail
        qHead = 0
        qTail %= cellCount
        while (qSize > 0) {
            val cur = bfsQueue[qHead]
            qHead = if (qHead + 1 == cellCount) 0 else qHead + 1
            qSize--
            walkVisitedScratch[cur] = false
            val nextVal = safeDistScratch[cur] - KICK_FIELD_STEP_DECAY
            if (nextVal <= 0) continue
            val r = cur / cols
            val c = cur % cols
            for (d in 0 until 4) {
                val nr = r + BotHazardModel.DIR_DR[d]
                val nc = c + BotHazardModel.DIR_DC[d]
                if (nr !in 0 until rows || nc !in 0 until cols) continue
                val nCell = nr * cols + nc
                val nt = hazard.terrain[nCell]
                if ((nt == BotHazardModel.TERRAIN_EMPTY || nt == BotHazardModel.TERRAIN_BREAKING_BOX) &&
                    !hazard.isCellUnsafeEver(nCell) &&
                    canStepBetweenCells(hazard, nr, nc, r, c, BotHazardModel.oppositeDirIndex(d)) &&
                    nextVal > safeDistScratch[nCell]
                ) {
                    safeDistScratch[nCell] = nextVal
                    if (!walkVisitedScratch[nCell]) {
                        walkVisitedScratch[nCell] = true
                        bfsQueue[qTail] = nCell
                        qTail = if (qTail + 1 == cellCount) 0 else qTail + 1
                        qSize++
                    }
                }
            }
        }
        for (c in 0 until cellCount) {
            if (safeDistScratch[c] > 0) {
                cellStaticScore[c] += safeDistScratch[c]
            }
        }
    }

    /**
     * 维护已触发踢向近距钉子后的亚格半身免伤躲避框（`TOUCH_RECT`）：
     * - 在 90ms `pendingKick` 待起飞期及水泡滑向钉子引爆并燃烧期间，以实时 [hazard] 复核运动学轨迹并持续锁定半身免伤位姿，
     *   防止中心轨道 SIPP 因看不见亚格 `< 320 px²` 安全带而误判无解并反向拉回火线或误开保命道具；
     * - 一旦钉子连锁爆炸及残余水柱彻底消散，立即释放控制权以便追击补刀。
     */
    fun pollActivePostKickDodge(
        obs: BattleObservationView,
        hazard: BotHazardModel,
        macroPlan: MacroPlan,
        selfCell: Int,
        selfPosX: Int,
        selfPosY: Int,
        selfRemSubPx: Long,
        speedLevel: Int,
        canPassBox: Boolean,
        invulnEndMs: Int,
    ): Boolean {
        if (!dodgeLatched && dodgeArmedBombId < 0) return false
        if (!obs.selfCanKick || obs.selfIsRiding || obs.selfIsTrapped || obs.selfIsSpringJumping ||
            obs.selfRideAnimLockRemainingMs > 0L || obs.nowMs >= dodgeExpireAtMs
        ) {
            clearDodge()
            return false
        }

        if (!dodgeLatched) {
            val pendingMatches = obs.selfPendingKickBombId == dodgeArmedBombId
            var bombLeftOrMoving = true
            for (i in 0 until obs.bombCount) {
                if (obs.bombIdAt(i) == dodgeArmedBombId) {
                    val cell = obs.bombRowAt(i) * hazard.cols + obs.bombColAt(i)
                    bombLeftOrMoving = obs.bombIsMovingAt(i) || cell != dodgeFrontCell
                    break
                }
            }
            if (pendingMatches || bombLeftOrMoving) {
                dodgeLatched = true
                clearCombo()
            } else {
                // 尚未实际触碰到前泡锁存 pendingKick：继续交由 KICK_BOMB 推进顶泡，绝不提前切走
                return false
            }
        }

        val hasPendingKick = obs.selfPendingKickBombId >= 0
        val frontStillThreatened = dodgeFrontCell in 0 until hazard.cellCount &&
            (hazard.isCellUnsafeEver(dodgeFrontCell) ||
                hazard.cellFlameRemMs[dodgeFrontCell] > 0 ||
                hazard.hasActiveBombAtCell(dodgeFrontCell, 0))
        val selfCellStillThreatened = selfCell in 0 until hazard.cellCount &&
            (hazard.isCellUnsafeEver(selfCell) || hazard.cellFlameRemMs[selfCell] > 0)

        if (!hasPendingKick && !frontStillThreatened && !selfCellStillThreatened) {
            clearDodge()
            clearCombo()
            return false
        }

        if (!verifyLiveDodgeTrajectory(
                sim = hazard,
                startX = selfPosX,
                startY = selfPosY,
                startRem = selfRemSubPx,
                startMs = 0,
                speedLevel = speedLevel,
                canPassBox = canPassBox,
                invulnEndMs = invulnEndMs,
                minX = dodgeMinX,
                maxX = dodgeMaxX,
                minY = dodgeMinY,
                maxY = dodgeMaxY,
                requireJitterMargin = false,
            )
        ) {
            clearDodge()
            return false
        }

        macroPlan.setTouchRect(
            firstDir = -1,
            firstWp = selfCell,
            approachCell = selfCell,
            minX = dodgeMinX,
            maxX = dodgeMaxX,
            minY = dodgeMinY,
            maxY = dodgeMaxY,
        )
        return true
    }

    /**
     * 绝境无解保命破例踢泡：
     * 覆盖紧邻封门（`dist = 0`）与 `1×2 / 1×3` 死胡同外泡封门（`dist in 1..3`）两类绝境。
     */
    fun planEmergencyEscapeKick(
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
        allyCells: IntArray,
        allyPosX: IntArray,
        allyPosY: IntArray,
        allyTrapped: BooleanArray,
        allyCount: Int,
    ): Boolean {
        clearOutput()
        if (!obs.selfCanKick || obs.selfIsRiding || obs.selfIsTrapped || obs.selfIsSpringJumping) return false
        if (obs.selfRideAnimLockRemainingMs > 0L) return false
        // 已锁存待踢水泡时不得再次规划紧急踢泡，否则会把已锁存泡误算成新踢并触发 RailMotionController 原地罚站
        if (obs.selfPendingKickBombId >= 0) return false
        val rows = hazard.rows
        val cols = hazard.cols
        val cellCount = hazard.cellCount
        if (selfCell !in 0 until cellCount) return false
        ensureBuffers(cellCount)

        val tail = runSafeApproachBfs(
            hazard = hazard,
            selfCell = selfCell,
            selfPosX = selfPosX,
            selfPosY = selfPosY,
            speedLevel = speedLevel,
            stepMs = stepMs,
            canPassBox = canPassBox,
            invulnEndMs = invulnEndMs,
            maxSteps = MAX_EMERGENCY_APPROACH_STEPS,
            blockMask = 0,
            avoidObstacles = false,
        )
        if (tail <= 0) return false

        val selfSlotId = obs.selfSlotId
        val kickDelayMs = obs.bombKickDelayMs.toInt().coerceAtLeast(30)
        var bestScore = Int.MIN_VALUE

        for (qIdx in 0 until tail) {
            val standCell = bfsQueue[qIdx]
            val dist = approachDist[standCell]
            val standR = standCell / cols
            val standC = standCell % cols
            val standArrMs = approachArriveMs[standCell]

            for (kickDir in 0 until 4) {
                val bombR = standR + BotHazardModel.DIR_DR[kickDir]
                val bombC = standC + BotHazardModel.DIR_DC[kickDir]
                if (bombR !in 0 until rows || bombC !in 0 until cols) continue
                val dirEnum = BotHazardModel.DIR_ENUMS[kickDir]

                val touchTravelMs = if (standCell == selfCell) {
                    val touchX = BotHazardModel.cellCenterX(standC)
                    val touchY = BotHazardModel.cellCenterY(standR)
                    BotHazardModel.pxToDurationMs(abs(selfPosX - touchX) + abs(selfPosY - touchY), speedLevel)
                } else {
                    standArrMs
                }
                val bIdx = hazard.findKickableBombAt(bombR, bombC, dirEnum, touchTravelMs, selfSlotId)
                if (bIdx < 0) continue
                val targetBombId = hazard.bombId[bIdx]
                if (targetBombId < 0) continue

                val totalKickExecuteMs = touchTravelMs + kickDelayMs
                val standFirstUnsafe = hazard.firstCellUnsafeMs(standCell, max(standArrMs, invulnEndMs), BotHazardModel.MAX_HORIZON_MS)
                if (totalKickExecuteMs >= standFirstUnsafe) continue

                if (!simHazard.build(
                        obs = obs,
                        kickBombId = targetBombId,
                        kickDirIdx = kickDir,
                        kickerSlotId = selfSlotId,
                        kickDelayOverrideMs = totalKickExecuteMs,
                    )
                ) {
                    continue
                }

                if (!areAlliesSafeFromChange(hazard, simHazard, navigator, allyCells, allyPosX, allyPosY, allyTrapped, allyCount)) {
                    continue
                }

                val selfEscapes = navigator.searchTacticalOrEscape(
                    hazard = simHazard,
                    startCell = standCell,
                    startMs = totalKickExecuteMs,
                    startPosX = BotHazardModel.cellCenterX(standC),
                    startPosY = BotHazardModel.cellCenterY(standR),
                    startRemSubPx = 0L,
                    speedLevel = speedLevel,
                    minEvalMs = totalKickExecuteMs,
                    maxSearchMs = BotHazardModel.MAX_HORIZON_MS,
                    requireEscapeAtEnd = false,
                    scoringMode = true,
                    inDangerMode = true,
                    invulnEndMs = invulnEndMs,
                    canPassBox = canPassBox,
                    avoidObstacles = false,
                    cellStaticScore = null,
                    safeDist = null,
                    distToEnemy = null,
                    localThreatDist = 0,
                    prevDirIdx = kickDir,
                    dirInertiaBonus = 0,
                    startBlockedMask = 0,
                    forbidKick = true,
                    selfSlotId = selfSlotId,
                )
                if (!selfEscapes) continue

                val score = 10_000 +
                    navigator.outBestEscapeDirs * 220 -
                    totalKickExecuteMs * 4 -
                    dist * 150
                if (score > bestScore) {
                    bestScore = score
                    outScore = score
                    outStandCell = standCell
                    outTargetBombId = targetBombId
                    outKickDirIdx = kickDir
                    if (standCell == selfCell) {
                        outFirstDir = kickDir
                        outFirstWaypointCell = selfCell
                    } else {
                        outFirstDir = approachFirstDir[standCell]
                        outFirstWaypointCell = approachFirstWp[standCell]
                    }
                }
            }
        }

        return outTargetBombId >= 0 && outKickDirIdx in 0..3 && outFirstDir in 0..3
    }

    /**
     * 阶段三统一主动战术踢泡规划器（直接向 [macroPlan] 写入 `KICK_BOMB` / `TOUCH_RECT` / `RAIL_WAYPOINTS` 及可选 `pendingPlaceBomb`）：
     * - 支持双泡踢钉半身连锁瞬爆（Stage A 前格放泡 -> Stage B 半身退后放次泡并踢前泡 -> Stage C 踢后向前半身避险）；
     * - 支持单泡主动放踢（射钉瞬狙 / 隔铁丝网远程投送）；
     * - 支持对场上现役水泡的主动战术踢击（踢钉、穿铁丝网、封杀/压缩敌方、加速连锁与受压反踢排险）。
     *
     * @param minRequiredScore 最低触发分数门槛（用于高优踢泡在常规放泡前截获，普通踢泡在常规放泡后补位）。
     */
    fun planActiveTacticalKick(
        obs: BattleObservationView,
        enableActiveBombKick: Boolean,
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
        baseEscapeDirs: Int,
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
        bombKillTrapScore: Int,
        bombCornerScore: Int,
        bombCompressPerCell: Int,
        bombDirectHitScore: Int,
        bombChainSurpriseScore: Int,
        bombBoxBaseScore: Int,
        minRequiredScore: Int = MIN_ACTIVE_KICK_SCORE,
    ): Boolean {
        clearOutput()
        if (!enableActiveBombKick || !obs.selfCanKick || obs.selfIsRiding || obs.selfIsTank) {
            clearCombo()
            return false
        }
        if (obs.selfIsTrapped || obs.selfIsSpringJumping || obs.selfRideAnimLockRemainingMs > 0L) {
            clearCombo()
            return false
        }
        if (invulnEndMs <= 0 && obs.selfIsPoseOnFlame) {
            clearCombo()
            return false
        }

        val rows = hazard.rows
        val cols = hazard.cols
        val cellCount = hazard.cellCount
        if (selfCell !in 0 until cellCount) return false
        ensureBuffers(cellCount)

        // 若已锁存待踢水泡，交由 pollActivePostKickDodge 或常规重规划处理，不重复规划踢另一颗泡
        if (obs.selfPendingKickBombId >= 0) return false

        val nowMs = obs.nowMs
        if (comboFrontCell >= 0 && comboStartedAtMs >= 0L && nowMs - comboStartedAtMs > COMBO_MAX_DURATION_MS) {
            clearCombo()
        }

        val tacticalHorizonMs = 1_800
        for (e in 0 until enemyCount) {
            enemyReachBefore[e] = if (!enemyTrapped[e]) {
                navigator.countReachableSafeArea(hazard, enemyCells[e], enemySpeedLevel[e], tacticalHorizonMs)
            } else {
                0
            }
        }

        // 0) 优先推进正在执行中的 Stage B（前泡已落、正在半身退入后格准备放次泡/直接踢出）
        if (comboFrontCell in 0 until cellCount &&
            comboRearCell in 0 until cellCount &&
            comboKickDir in 0..3 &&
            hazard.hasActiveBombAtCell(comboFrontCell, 0)
        ) {
            if (tryContinueInProgressCombo(
                    obs = obs,
                    hazard = hazard,
                    simHazard = simHazard,
                    navigator = navigator,
                    macroPlan = macroPlan,
                    selfCell = selfCell,
                    selfPosX = selfPosX,
                    selfPosY = selfPosY,
                    selfRemSubPx = selfRemSubPx,
                    speedLevel = speedLevel,
                    stepMs = stepMs,
                    canPassBox = canPassBox,
                    invulnEndMs = invulnEndMs,
                    separatedByBarrier = separatedByBarrier,
                    enemyCells = enemyCells,
                    enemyTrapped = enemyTrapped,
                    enemySpeedLevel = enemySpeedLevel,
                    enemyCount = enemyCount,
                    allyCells = allyCells,
                    allyPosX = allyPosX,
                    allyPosY = allyPosY,
                    allyTrapped = allyTrapped,
                    allyCount = allyCount,
                    bombKillTrapScore = bombKillTrapScore,
                    bombCornerScore = bombCornerScore,
                    bombCompressPerCell = bombCompressPerCell,
                    bombBoxBaseScore = bombBoxBaseScore,
                    farmNeed = farmNeed,
                )
            ) {
                outIsInProgressCombo = true
                return true
            }
            // 若前泡已不再满足原连招条件（如敌人已逃离或路线受阻），清除旧锁存继续常规评估
            clearCombo()
        }

        // 1) 扫描场上现役水泡的主动战术踢击候选（含双泡均已落地时的 Stage C 踢钉连锁 + 半身前移避险）
        var bestActionKind = ACTION_NONE
        var bestScore = Int.MIN_VALUE

        var bestKickStandCell = -1
        var bestKickBombId = -1
        var bestKickDir = -1
        var bestKickFirstDir = -1
        var bestKickFirstWp = -1
        var bestKickNeedsDodge = false
        var bestKickDodgeFrontCell = -1
        var bestKickDodgeAppCell = -1
        var bestKickDodgeMinX = 0
        var bestKickDodgeMaxX = 0
        var bestKickDodgeMinY = 0
        var bestKickDodgeMaxY = 0

        val approachCount = runSafeApproachBfs(
            hazard = hazard,
            selfCell = selfCell,
            selfPosX = selfPosX,
            selfPosY = selfPosY,
            speedLevel = speedLevel,
            stepMs = stepMs,
            canPassBox = canPassBox,
            invulnEndMs = invulnEndMs,
            maxSteps = MAX_ACTIVE_KICK_APPROACH_STEPS,
            blockMask = blockMask,
            avoidObstacles = true,
        )

        val selfSlotId = obs.selfSlotId
        val selfRow = selfCell / cols
        val selfCol = selfCell % cols
        val kickDelayMs = obs.bombKickDelayMs.toInt().coerceAtLeast(30)

        for (qIdx in 0 until approachCount) {
            val standCell = bfsQueue[qIdx]
            val dist = approachDist[standCell]
            val standR = standCell / cols
            val standC = standCell % cols
            val standArrMs = approachArriveMs[standCell]

            if (dist > 0 && untrappedAllyCount > 0 &&
                isClaimedByCloserOrSeniorAlly(standR, standC, selfRow, selfCol, selfSlotId, cols, allyCells, allySlotIds, allyTrapped, allyCount)
            ) {
                continue
            }

            for (kickDir in 0 until 4) {
                val bombR = standR + BotHazardModel.DIR_DR[kickDir]
                val bombC = standC + BotHazardModel.DIR_DC[kickDir]
                if (bombR !in 0 until rows || bombC !in 0 until cols) continue
                val bombCell = bombR * cols + bombC
                val dirEnum = BotHazardModel.DIR_ENUMS[kickDir]

                val touchTravelMs = if (standCell == selfCell) {
                    estimateTouchTravelInStandCellMs(selfPosX, selfPosY, standR, standC, kickDir, speedLevel)
                } else {
                    standArrMs
                }
                val bIdx = hazard.findKickableBombAt(bombR, bombC, dirEnum, touchTravelMs, selfSlotId)
                if (bIdx < 0) continue
                val targetBombId = hazard.bombId[bIdx]
                if (targetBombId < 0) continue

                val totalKickExecuteMs = touchTravelMs + kickDelayMs
                val standFirstUnsafe = hazard.firstCellUnsafeMs(standCell, max(standArrMs, invulnEndMs), BotHazardModel.MAX_HORIZON_MS)
                if (totalKickExecuteMs + 90 >= standFirstUnsafe) continue

                hazard.resolveSlideAt(slideScratch, bombR, bombC, dirEnum, totalKickExecuteMs, excludeSlotId = selfSlotId)
                if (slideScratch.farRow == bombR && slideScratch.farCol == bombC) continue
                val hitPin = slideScratch.hitPin
                val crossedWire = slideScratch.crossedBarbedWire

                if (!simHazard.build(
                        obs = obs,
                        kickBombId = targetBombId,
                        kickDirIdx = kickDir,
                        kickerSlotId = selfSlotId,
                        kickDelayOverrideMs = totalKickExecuteMs,
                    )
                ) {
                    continue
                }

                if (!areAlliesSafeFromChange(hazard, simHazard, navigator, allyCells, allyPosX, allyPosY, allyTrapped, allyCount)) {
                    continue
                }

                var kickedSimIdx = -1
                for (i in 0 until simHazard.bombCount) {
                    if (simHazard.bombId[i] == targetBombId) {
                        kickedSimIdx = i
                        break
                    }
                }
                if (kickedSimIdx < 0) continue

                // 自身踢后安全脱身校验：先走标准格心 SIPP，若为近钉瞬爆且格心退路来不及，再校验向前+正交侧半身免伤框
                computeLocalSafeDist(simHazard, cols, cellCount, canPassBox, stepMs)
                val startX = if (standCell == selfCell) selfPosX else BotHazardModel.cellCenterX(standC)
                val startY = if (standCell == selfCell) selfPosY else BotHazardModel.cellCenterY(standR)
                var selfSafe = navigator.searchTacticalOrEscape(
                    hazard = simHazard,
                    startCell = standCell,
                    startMs = totalKickExecuteMs,
                    startPosX = if (standCell == selfCell) -1 else startX,
                    startPosY = if (standCell == selfCell) -1 else startY,
                    startRemSubPx = 0L,
                    speedLevel = speedLevel,
                    minEvalMs = totalKickExecuteMs,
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
                    prevDirIdx = kickDir,
                    dirInertiaBonus = 0,
                    startBlockedMask = 0,
                    forbidKick = true,
                    selfSlotId = selfSlotId,
                )
                // 若 standCell == selfCell，同时用真实亚格位姿在 kickTouchMs 复核 SIPP 或半身躲避框，确保 100% 不自困
                var usesHalfBodyDodge = false
                var dAppCell = -1
                var dMinX = 0
                var dMaxX = 0
                var dMinY = 0
                var dMaxY = 0

                if (standCell == selfCell && selfSafe) {
                    selfSafe = navigator.searchTacticalOrEscape(
                        hazard = simHazard,
                        startCell = standCell,
                        startMs = totalKickExecuteMs,
                        startPosX = selfPosX,
                        startPosY = selfPosY,
                        startRemSubPx = 0L,
                        speedLevel = speedLevel,
                        minEvalMs = totalKickExecuteMs,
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
                        prevDirIdx = kickDir,
                        dirInertiaBonus = 0,
                        startBlockedMask = 0,
                        forbidKick = true,
                        selfSlotId = selfSlotId,
                    )
                }

                if (!selfSafe && hitPin) {
                    if (findVerifiedPostKickHalfBodyRect(
                            sim = simHazard,
                            frontRow = bombR,
                            frontCol = bombC,
                            kickDir = kickDir,
                            startX = startX,
                            startY = startY,
                            kickTouchMs = touchTravelMs,
                            speedLevel = speedLevel,
                            canPassBox = canPassBox,
                            invulnEndMs = invulnEndMs,
                            preferOrthDir = -1,
                        )
                    ) {
                        selfSafe = true
                        usesHalfBodyDodge = true
                        dAppCell = dodgeApproachScratch
                        dMinX = dodgeMinXScratch
                        dMaxX = dodgeMaxXScratch
                        dMinY = dodgeMinYScratch
                        dMaxY = dodgeMaxYScratch
                    }
                }
                if (!selfSafe) continue

                val score = evaluateKickedSimHazardScore(
                    obs = obs,
                    base = hazard,
                    sim = simHazard,
                    navigator = navigator,
                    kickedOrigIdx = bIdx,
                    kickedSimIdx = kickedSimIdx,
                    standCell = standCell,
                    dist = dist,
                    kickExecuteMs = totalKickExecuteMs,
                    hitPin = hitPin,
                    crossedWire = crossedWire,
                    separatedByBarrier = separatedByBarrier,
                    walkCostBefore = walkCostBefore,
                    selfCell = selfCell,
                    selfRow = selfRow,
                    selfCol = selfCol,
                    stepMs = stepMs,
                    farmNeed = farmNeed,
                    baseGoalCell = baseGoalCell,
                    baseGoalArriveMs = baseGoalArriveMs,
                    baseEscapeDirs = baseEscapeDirs,
                    distToEnemy = distToEnemy,
                    rawItemValue = rawItemValue,
                    directItemValue = directItemValue,
                    enemyCells = enemyCells,
                    enemyTrapped = enemyTrapped,
                    enemySpeedLevel = enemySpeedLevel,
                    enemyCount = enemyCount,
                    allyCells = allyCells,
                    allySlotIds = allySlotIds,
                    allyTrapped = allyTrapped,
                    allyCount = allyCount,
                    untrappedAllyCount = untrappedAllyCount,
                    allyCrowdPenalty = allyCrowdPenalty,
                    bombKillTrapScore = bombKillTrapScore,
                    bombCornerScore = bombCornerScore,
                    bombCompressPerCell = bombCompressPerCell,
                    bombDirectHitScore = bombDirectHitScore,
                    bombChainSurpriseScore = bombChainSurpriseScore,
                    bombBoxBaseScore = bombBoxBaseScore,
                )
                if (score < minRequiredScore) continue

                val firstDir: Int
                val firstWp: Int
                if (standCell == selfCell) {
                    firstDir = kickDir
                    firstWp = selfCell
                } else {
                    firstDir = approachFirstDir[standCell]
                    firstWp = approachFirstWp[standCell]
                    if (firstDir !in 0..3) continue
                }

                if (score > bestScore) {
                    bestScore = score
                    bestActionKind = ACTION_KICK_EXISTING
                    bestKickStandCell = standCell
                    bestKickBombId = targetBombId
                    bestKickDir = kickDir
                    bestKickFirstDir = firstDir
                    bestKickFirstWp = firstWp
                    bestKickNeedsDodge = usesHalfBodyDodge
                    bestKickDodgeFrontCell = bombCell
                    bestKickDodgeAppCell = dAppCell
                    bestKickDodgeMinX = dMinX
                    bestKickDodgeMaxX = dMaxX
                    bestKickDodgeMinY = dMinY
                    bestKickDodgeMaxY = dMaxY
                }
            }
        }

        // 2) 扫描主动放置 + 退步踢出连招（Stage A：双泡踢钉半身连锁瞬爆 & 单泡放踢射钉/跨铁丝网远程轰炸）
        val spareBombs = obs.selfBombCapacity - obs.selfActiveBombs
        if (obs.selfCanPlaceBombNow && spareBombs >= 1 && enemyCount > 0) {
            val standCnt = navigator.computeSafeStandReachability(
                hazard = hazard,
                startCell = selfCell,
                startPosX = selfPosX,
                startPosY = selfPosY,
                startRemSubPx = selfRemSubPx,
                speedLevel = speedLevel,
                maxDist = MAX_COMBO_APPROACH_STEPS,
                canPassBox = canPassBox,
                avoidObstacles = true,
                invulnEndMs = invulnEndMs,
                startBlockedMask = blockMask,
                forbidKick = true,
                selfSlotId = selfSlotId,
            )
            val power = obs.selfBombPower.coerceIn(1, 15)
            val fuseMs = (obs.bombFuseMs.toInt() - 120).coerceAtLeast(350)

            var bestComboFront = -1
            var bestComboRear = -1
            var bestComboPin = -1
            var bestComboKickDir = -1
            var bestComboOrthDir = -1
            var bestComboPlaceRear = false

            for (qIdx in 0 until standCnt) {
                val frontCell = navigator.standQueue[qIdx]
                val dist = navigator.standDist[frontCell]
                val arriveFrontMs = if (frontCell == selfCell) 0 else navigator.standArriveMs[frontCell]
                if (arriveFrontMs >= BotHazardModel.MAX_HORIZON_MS - 1_600) continue
                if (hazard.terrain[frontCell] != BotHazardModel.TERRAIN_EMPTY ||
                    hazard.isPinTile[frontCell] ||
                    hazard.hasObstacle[frontCell] ||
                    hazard.hasActiveBombAtCell(frontCell, 0) ||
                    hazard.isCellUnsafeEver(frontCell)
                ) {
                    continue
                }
                val rf = frontCell / cols
                val cf = frontCell % cols
                if (dist > 0 && untrappedAllyCount > 0 &&
                    isClaimedByCloserOrSeniorAlly(rf, cf, selfRow, selfCol, selfSlotId, cols, allyCells, allySlotIds, allyTrapped, allyCount)
                ) {
                    continue
                }
                for (kickDir in 0 until 4) {
                    val backDir = BotHazardModel.oppositeDirIndex(kickDir)
                    val rr = rf + BotHazardModel.DIR_DR[backDir]
                    val cr = cf + BotHazardModel.DIR_DC[backDir]
                    if (rr !in 0 until rows || cr !in 0 until cols) continue
                    val rearCell = rr * cols + cr
                    if (hazard.terrain[rearCell] != BotHazardModel.TERRAIN_EMPTY ||
                        hazard.isPinTile[rearCell] ||
                        hazard.hasObstacle[rearCell] ||
                        hazard.hasActiveBombAtCell(rearCell, 0) ||
                        hazard.isCellUnsafeEver(rearCell)
                    ) {
                        continue
                    }
                    if (!canStepBetweenCells(hazard, rf, cf, rr, cr, backDir) ||
                        !canStepBetweenCells(hazard, rr, cr, rf, cf, kickDir)
                    ) {
                        continue
                    }

                    val dirEnum = BotHazardModel.DIR_ENUMS[kickDir]
                    hazard.resolveSlideAt(slideScratch, rf, cf, dirEnum, arriveFrontMs, excludeSlotId = selfSlotId)
                    if (slideScratch.farRow == rf && slideScratch.farCol == cf) continue
                    val hitPin = slideScratch.hitPin
                    val crossedWire = slideScratch.crossedBarbedWire
                    // 主动新落泡再踢仅在命中固定钉子（零引信瞬爆）或屏障隔断下穿铁丝网远投时启用，严禁日常炸箱刷出无意义放踢
                    if (!hitPin && !(crossedWire && separatedByBarrier)) continue

                    val landR = slideScratch.simRow
                    val landC = slideScratch.simCol
                    val landCell = landR * cols + landC
                    val slideMs = slideScratch.travelMs.toInt()
                    val bestPreOrth = choosePreferredOrthEscapeDir(hazard, rf, cf, kickDir)
                    val measuredRetreatMs = measureStageARetreatDurationMs(
                        hazard = hazard,
                        rf = rf,
                        cf = cf,
                        rr = rr,
                        cr = cr,
                        kickDir = kickDir,
                        orthDir = if (hitPin) bestPreOrth else -1,
                        selfCell = selfCell,
                        selfPosX = selfPosX,
                        selfPosY = selfPosY,
                        selfRemSubPx = selfRemSubPx,
                        arriveFrontMs = arriveFrontMs,
                        speedLevel = speedLevel,
                        canPassBox = canPassBox,
                    )
                    if (measuredRetreatMs < 0) continue
                    val kickTouchMs = arriveFrontMs + measuredRetreatMs
                    val kickReleaseMs = kickTouchMs + kickDelayMs
                    val frontExplodeMs = if (hitPin) {
                        (kickReleaseMs + KICK_TOUCH_STEP_MS + slideMs).coerceAtMost(BotHazardModel.MAX_HORIZON_MS)
                    } else {
                        val kickMoveMs = maxOf(obs.bombKickMoveDurationMs.toInt(), slideMs)
                        (kickReleaseMs + KICK_TOUCH_STEP_MS + kickMoveMs + obs.defaultLandingFuseMs.toInt())
                            .coerceAtMost(BotHazardModel.MAX_HORIZON_MS - obs.flameWindowMs.toInt())
                    }

                    // 2A) 先评估单泡放踢（placeRear = false）
                    var pinOnlyCombatScore = 0
                    if (simHazard.build(
                            obs = obs,
                            extraCell1 = landCell,
                            extraPower1 = power,
                            extraFuseMs1 = frontExplodeMs,
                            extraOwner1 = selfSlotId,
                            extraChainableFromMs1 = kickReleaseMs,
                            extraDwellCell1 = frontCell,
                            extraDwellUntilMs1 = kickReleaseMs,
                            extraPlaceAtMs1 = arriveFrontMs,
                        )
                    ) {
                        val newIdx1 = simHazard.bombCount - 1
                        val evalHorizon1 = if (hitPin) min(frontExplodeMs + 250, tacticalHorizonMs) else tacticalHorizonMs
                        for (e in 0 until enemyCount) {
                            enemyReachPinOnly[e] = if (!enemyTrapped[e]) {
                                navigator.countReachableSafeArea(simHazard, enemyCells[e], enemySpeedLevel[e], evalHorizon1)
                            } else {
                                0
                            }
                        }
                        pinOnlyCombatScore = scoreComboSimHazard(
                            obs = obs,
                            base = hazard,
                            sim = simHazard,
                            primaryBombIdx = newIdx1,
                            secondaryBombIdx = -1,
                            frontCell = frontCell,
                            dist = dist,
                            relExplodeMs = (frontExplodeMs - arriveFrontMs).coerceAtLeast(30),
                            hitPin = hitPin,
                            crossedWire = crossedWire,
                            separatedByBarrier = separatedByBarrier,
                            selfRow = selfRow,
                            selfCol = selfCol,
                            stepMs = stepMs,
                            farmNeed = farmNeed,
                            baseGoalCell = baseGoalCell,
                            baseGoalArriveMs = baseGoalArriveMs,
                            distToEnemy = distToEnemy,
                            rawItemValue = rawItemValue,
                            directItemValue = directItemValue,
                            enemyCells = enemyCells,
                            enemyTrapped = enemyTrapped,
                            enemyReachAfterBuf = enemyReachPinOnly,
                            enemyCount = enemyCount,
                            allyCells = allyCells,
                            allySlotIds = allySlotIds,
                            allyTrapped = allyTrapped,
                            allyCount = allyCount,
                            untrappedAllyCount = untrappedAllyCount,
                            allyCrowdPenalty = allyCrowdPenalty,
                            bombKillTrapScore = bombKillTrapScore,
                            bombCornerScore = bombCornerScore,
                            bombCompressPerCell = bombCompressPerCell,
                            bombDirectHitScore = bombDirectHitScore,
                            bombChainSurpriseScore = bombChainSurpriseScore,
                            bombBoxBaseScore = bombBoxBaseScore,
                        )

                        if (pinOnlyCombatScore >= minRequiredScore &&
                            areAlliesSafeFromChange(hazard, simHazard, navigator, allyCells, allyPosX, allyPosY, allyTrapped, allyCount)
                        ) {
                            var safeOneBomb = false
                            var orthOne = -1
                            computeRearKickRect(rows, cols, rf, cf, rr, cr, kickDir, orthDir = -1, canPreLean = false, speedLevel = speedLevel)
                            val kickStartX = (rectMinXScratch + rectMaxXScratch) / 2
                            val kickStartY = (rectMinYScratch + rectMaxYScratch) / 2
                            computeLocalSafeDist(simHazard, cols, cellCount, canPassBox, stepMs)
                            if (navigator.searchTacticalOrEscape(
                                    hazard = simHazard,
                                    startCell = rearCell,
                                    startMs = kickReleaseMs,
                                    startPosX = kickStartX,
                                    startPosY = kickStartY,
                                    startRemSubPx = 0L,
                                    speedLevel = speedLevel,
                                    minEvalMs = kickReleaseMs,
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
                                    prevDirIdx = kickDir,
                                    dirInertiaBonus = 0,
                                    startBlockedMask = 0,
                                    forbidKick = true,
                                    selfSlotId = selfSlotId,
                                ) && !simHazard.isHitboxUnsafeMsRange(kickStartX, kickStartY, max(arriveFrontMs, invulnEndMs), kickReleaseMs + 45)
                            ) {
                                safeOneBomb = true
                            } else if (hitPin &&
                                findVerifiedComboStageARollout(
                                    hazard = hazard,
                                    sim = simHazard,
                                    rf = rf,
                                    cf = cf,
                                    rr = rr,
                                    cr = cr,
                                    kickDir = kickDir,
                                    selfCell = selfCell,
                                    selfPosX = selfPosX,
                                    selfPosY = selfPosY,
                                    selfRemSubPx = selfRemSubPx,
                                    arriveFrontMs = arriveFrontMs,
                                    kickTouchMs = kickTouchMs,
                                    speedLevel = speedLevel,
                                    canPassBox = canPassBox,
                                    invulnEndMs = invulnEndMs,
                                )
                            ) {
                                safeOneBomb = true
                                orthOne = dodgeOrthDirScratch
                            }

                            if (safeOneBomb) {
                                val persist = if (frontCell == comboFrontCell && rearCell == comboRearCell && !comboPlaceRear) 120 else 0
                                val s1 = pinOnlyCombatScore + persist
                                if (s1 >= minRequiredScore && s1 > bestScore) {
                                    bestScore = s1
                                    bestActionKind = ACTION_START_COMBO
                                    bestComboFront = frontCell
                                    bestComboRear = rearCell
                                    bestComboPin = if (hitPin) landCell else -1
                                    bestComboKickDir = kickDir
                                    bestComboOrthDir = orthOne
                                    bestComboPlaceRear = false
                                }
                            }
                        }
                    }

                    // 2B) 评估双泡踢钉半身连锁瞬爆（placeRear = true：前泡撞钉瞬间连锁引爆后泡，横扫正交/另一方向敌人！）
                    val pinToRearDist = abs(landR - rr) + abs(landC - cr)
                    if (hitPin && spareBombs >= 2 && power >= 2 && pinToRearDist in 2..power &&
                        isCellInSimulatedBlastCross(hazard, landR, landC, power, rr, cr)
                    ) {
                        val rearNaturalExplodeMs = (kickTouchMs + fuseMs)
                            .coerceAtMost(BotHazardModel.MAX_HORIZON_MS - obs.flameWindowMs.toInt())
                        if (!simHazard.build(
                                obs = obs,
                                extraCell1 = landCell,
                                extraPower1 = power,
                                extraFuseMs1 = frontExplodeMs,
                                extraOwner1 = selfSlotId,
                                extraChainableFromMs1 = kickReleaseMs,
                                extraDwellCell1 = frontCell,
                                extraDwellUntilMs1 = kickReleaseMs,
                                extraPlaceAtMs1 = arriveFrontMs,
                                extraCell2 = rearCell,
                                extraPower2 = power,
                                extraFuseMs2 = rearNaturalExplodeMs,
                                extraOwner2 = selfSlotId,
                                extraPlaceAtMs2 = kickTouchMs,
                            )
                        ) {
                            continue
                        }
                        val frontSimIdx = simHazard.bombCount - 2
                        val rearSimIdx = simHazard.bombCount - 1
                        // 确认后格次泡确实被前泡撞钉同波次瞬间连锁引爆！
                        if (simHazard.bombExplodeMs[rearSimIdx] != simHazard.bombExplodeMs[frontSimIdx]) continue

                        val evalHorizon2 = min(frontExplodeMs + 250, tacticalHorizonMs)
                        var rearAddsMarginalGain = false
                        for (e in 0 until enemyCount) {
                            if (enemyTrapped[e]) continue
                            val eCell = enemyCells[e]
                            val after2 = navigator.countReachableSafeArea(simHazard, eCell, enemySpeedLevel[e], evalHorizon2)
                            if (simHazard.isCellHitByBomb(eCell, rearSimIdx) && !simHazard.isCellHitByBomb(eCell, frontSimIdx)) {
                                rearAddsMarginalGain = true
                            } else if (after2 < enemyReachPinOnly[e]) {
                                rearAddsMarginalGain = true
                            }
                            enemyReachPinOnly[e] = after2
                        }
                        if (!rearAddsMarginalGain && separatedByBarrier) {
                            // 隔铁丝网无法近身且后泡连锁能额外炸毁前泡够不到的敌侧掩体箱子
                            for (c in 0 until cellCount) {
                                if (simHazard.terrain[c] == BotHazardModel.TERRAIN_BOX &&
                                    simHazard.boxDestroyMs[c] == frontExplodeMs &&
                                    simHazard.isCellHitByBomb(c, rearSimIdx) &&
                                    !simHazard.isCellHitByBomb(c, frontSimIdx)
                                ) {
                                    rearAddsMarginalGain = true
                                    break
                                }
                            }
                        }
                        if (!rearAddsMarginalGain) continue

                        val comboScore = scoreComboSimHazard(
                            obs = obs,
                            base = hazard,
                            sim = simHazard,
                            primaryBombIdx = frontSimIdx,
                            secondaryBombIdx = rearSimIdx,
                            frontCell = frontCell,
                            dist = dist,
                            relExplodeMs = (frontExplodeMs - arriveFrontMs).coerceAtLeast(30),
                            hitPin = true,
                            crossedWire = crossedWire,
                            separatedByBarrier = separatedByBarrier,
                            selfRow = selfRow,
                            selfCol = selfCol,
                            stepMs = stepMs,
                            farmNeed = farmNeed,
                            baseGoalCell = baseGoalCell,
                            baseGoalArriveMs = baseGoalArriveMs,
                            distToEnemy = distToEnemy,
                            rawItemValue = rawItemValue,
                            directItemValue = directItemValue,
                            enemyCells = enemyCells,
                            enemyTrapped = enemyTrapped,
                            enemyReachAfterBuf = enemyReachPinOnly,
                            enemyCount = enemyCount,
                            allyCells = allyCells,
                            allySlotIds = allySlotIds,
                            allyTrapped = allyTrapped,
                            allyCount = allyCount,
                            untrappedAllyCount = untrappedAllyCount,
                            allyCrowdPenalty = allyCrowdPenalty,
                            bombKillTrapScore = bombKillTrapScore,
                            bombCornerScore = bombCornerScore,
                            bombCompressPerCell = bombCompressPerCell,
                            bombDirectHitScore = bombDirectHitScore,
                            bombChainSurpriseScore = bombChainSurpriseScore,
                            bombBoxBaseScore = bombBoxBaseScore,
                        ) + PIN_CHAIN_COMBO_SYNERGY_BONUS

                        if (comboScore < minRequiredScore) continue
                        if (!areAlliesSafeFromChange(hazard, simHazard, navigator, allyCells, allyPosX, allyPosY, allyTrapped, allyCount)) {
                            continue
                        }

                        // 逐帧同源 SimKinematics 预演：前格落泡 -> 半身退入后格 -> 放次泡并踢前泡 -> 90ms 待踢 -> 向前+半身侧移进入免伤框
                        if (!findVerifiedComboStageARollout(
                                hazard = hazard,
                                sim = simHazard,
                                rf = rf,
                                cf = cf,
                                rr = rr,
                                cr = cr,
                                kickDir = kickDir,
                                selfCell = selfCell,
                                selfPosX = selfPosX,
                                selfPosY = selfPosY,
                                selfRemSubPx = selfRemSubPx,
                                arriveFrontMs = arriveFrontMs,
                                kickTouchMs = kickTouchMs,
                                speedLevel = speedLevel,
                                canPassBox = canPassBox,
                                invulnEndMs = invulnEndMs,
                            )
                        ) {
                            continue
                        }

                        val persist = if (frontCell == comboFrontCell && rearCell == comboRearCell && comboPlaceRear) 160 else 0
                        val totalComboScore = comboScore + persist
                        if (totalComboScore > bestScore) {
                            bestScore = totalComboScore
                            bestActionKind = ACTION_START_COMBO
                            bestComboFront = frontCell
                            bestComboRear = rearCell
                            bestComboPin = landCell
                            bestComboKickDir = kickDir
                            bestComboOrthDir = dodgeOrthDirScratch
                            bestComboPlaceRear = true
                        }
                    }
                }
            }

            if (bestActionKind == ACTION_START_COMBO && bestComboFront >= 0) {
                outScore = bestScore
                return dispatchStageACombo(
                    obs = obs,
                    hazard = hazard,
                    navigator = navigator,
                    macroPlan = macroPlan,
                    selfCell = selfCell,
                    selfPosX = selfPosX,
                    selfPosY = selfPosY,
                    frontCell = bestComboFront,
                    rearCell = bestComboRear,
                    pinCell = bestComboPin,
                    kickDir = bestComboKickDir,
                    orthDir = bestComboOrthDir,
                    placeRear = bestComboPlaceRear,
                )
            }
        }

        if (bestActionKind == ACTION_KICK_EXISTING && bestKickBombId >= 0) {
            clearCombo()
            outScore = bestScore
            outStandCell = bestKickStandCell
            outTargetBombId = bestKickBombId
            outKickDirIdx = bestKickDir
            outFirstDir = bestKickFirstDir
            outFirstWaypointCell = bestKickFirstWp
            if (bestKickNeedsDodge && bestKickStandCell == selfCell) {
                armPostKickDodge(
                    targetBombId = bestKickBombId,
                    frontCell = bestKickDodgeFrontCell,
                    approachCell = bestKickDodgeAppCell,
                    minX = bestKickDodgeMinX,
                    maxX = bestKickDodgeMaxX,
                    minY = bestKickDodgeMinY,
                    maxY = bestKickDodgeMaxY,
                    expireAtMs = obs.nowMs + POST_KICK_DODGE_TTL_MS,
                )
            }
            macroPlan.setKickBomb(
                firstDir = bestKickFirstDir,
                firstWp = bestKickFirstWp,
                standCell = bestKickStandCell,
                targetBombId = bestKickBombId,
                kickDirIdx = bestKickDir,
                urgent = bestKickStandCell == selfCell || bestKickNeedsDodge,
            )
            return true
        }

        return false
    }

    // ========================================================================
    // 双泡踢钉连锁 / 单泡放踢 Stage A -> Stage B -> Stage C 状态推进与运动学校验
    // ========================================================================

    private fun dispatchStageACombo(
        obs: BattleObservationView,
        hazard: BotHazardModel,
        navigator: BotSippNavigator,
        macroPlan: MacroPlan,
        selfCell: Int,
        selfPosX: Int,
        selfPosY: Int,
        frontCell: Int,
        rearCell: Int,
        pinCell: Int,
        kickDir: Int,
        orthDir: Int,
        placeRear: Boolean,
    ): Boolean {
        val rows = hazard.rows
        val cols = hazard.cols
        val rf = frontCell / cols
        val cf = frontCell % cols
        val rr = rearCell / cols
        val cr = rearCell % cols

        comboFrontCell = frontCell
        comboRearCell = rearCell
        comboPinCell = pinCell
        comboKickDir = kickDir
        comboOrthDir = orthDir
        comboPlaceRear = placeRear
        if (comboStartedAtMs < 0L) comboStartedAtMs = obs.nowMs

        if (selfCell == frontCell) {
            // 检查当前亚格位姿是否与走廊主轴对齐（避免卡在斜墙角无法顺滑后撤）
            val cx = BotHazardModel.cellCenterX(cf)
            val cy = BotHazardModel.cellCenterY(rf)
            val kickHoriz = BotHazardModel.DIR_DC[kickDir] != 0
            val canPreLean = canPreLeanInRearCell(hazard, rf, cf, rr, cr, orthDir)
            val alignedForRetreat = if (kickHoriz) {
                abs(selfPosY - cy) <= (if (canPreLean) 19 else 4)
            } else {
                abs(selfPosX - cx) <= (if (canPreLean) 19 else 4)
            }
            if (alignedForRetreat && obs.selfCanPlaceBombNow) {
                // Stage A -> Stage B：当拍在前格落首泡，同时立即切入 TOUCH_RECT 向后格 >=25px 半身待踢带后撤！
                computeRearKickRect(rows, cols, rf, cf, rr, cr, kickDir, orthDir, canPreLean, obs.selfSpeedLevel)
                val backDir = BotHazardModel.oppositeDirIndex(kickDir)
                macroPlan.pendingPlaceBomb = true
                macroPlan.setTouchRect(
                    firstDir = backDir,
                    firstWp = rearCell,
                    approachCell = rearCell,
                    minX = rectMinXScratch,
                    maxX = rectMaxXScratch,
                    minY = rectMinYScratch,
                    maxY = rectMaxYScratch,
                )
                outFirstDir = backDir
                outFirstWaypointCell = rearCell
                outStandCell = frontCell
                return true
            }
        }

        if (selfCell == rearCell) {
            // 已在后格 C_rear：只需半身跨过格界进入前格 C_front 近端条带即可落首泡，省去走满整格再折返的耗时！
            computeFrontNearRearEntryRect(rows, cols, rf, cf, kickDir)
            macroPlan.setTouchRect(
                firstDir = kickDir,
                firstWp = frontCell,
                approachCell = frontCell,
                minX = rectMinXScratch,
                maxX = rectMaxXScratch,
                minY = rectMinYScratch,
                maxY = rectMaxYScratch,
            )
            outFirstDir = kickDir
            outFirstWaypointCell = frontCell
            outStandCell = frontCell
            return true
        }

        val firstDir = navigator.standFirstDir[frontCell]
        val firstWp = navigator.standFirstWaypoint[frontCell]
        if (firstDir !in 0..3) return false
        macroPlan.setRailWaypoints(
            firstDir = firstDir,
            firstWp = firstWp,
            secondWp = -1,
            goal = frontCell,
            urgent = false,
        )
        outFirstDir = firstDir
        outFirstWaypointCell = firstWp
        outStandCell = frontCell
        return true
    }

    /**
     * 推进正在执行中的 Stage B（前格 `comboFrontCell` 已有水泡，角色正在半身退往 `comboRearCell` 或已就位准备放次泡并踢出前泡）。
     */
    private fun tryContinueInProgressCombo(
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
        separatedByBarrier: Boolean,
        enemyCells: IntArray,
        enemyTrapped: BooleanArray,
        enemySpeedLevel: IntArray,
        enemyCount: Int,
        allyCells: IntArray,
        allyPosX: IntArray,
        allyPosY: IntArray,
        allyTrapped: BooleanArray,
        allyCount: Int,
        bombKillTrapScore: Int,
        bombCornerScore: Int,
        bombCompressPerCell: Int,
        bombBoxBaseScore: Int,
        farmNeed: Float,
    ): Boolean {
        val rows = hazard.rows
        val cols = hazard.cols
        val frontCell = comboFrontCell
        val rearCell = comboRearCell
        val kickDir = comboKickDir
        val rf = frontCell / cols
        val cf = frontCell % cols
        val rr = rearCell / cols
        val cr = rearCell % cols
        if (selfCell != frontCell && selfCell != rearCell) return false

        val selfSlotId = obs.selfSlotId
        val dirEnum = BotHazardModel.DIR_ENUMS[kickDir]
        val kickDelayMs = obs.bombKickDelayMs.toInt().coerceAtLeast(30)

        val canPreLean = canPreLeanInRearCell(hazard, rf, cf, rr, cr, comboOrthDir)
        computeRearKickRect(rows, cols, rf, cf, rr, cr, kickDir, comboOrthDir, canPreLean, speedLevel)
        val rearMinX = rectMinXScratch
        val rearMaxX = rectMaxXScratch
        val rearMinY = rectMinYScratch
        val rearMaxY = rectMaxYScratch

        val inRearKickZone = selfCell == rearCell &&
            selfPosX in rearMinX..rearMaxX &&
            selfPosY in rearMinY..rearMaxY &&
            isOutsideFrontBombInsetBox(selfPosX, selfPosY, rf, cf, kickDir)

        val travelToKickMs: Int
        val kickStartX: Int
        val kickStartY: Int
        if (inRearKickZone) {
            travelToKickMs = 0
            kickStartX = selfPosX
            kickStartY = selfPosY
        } else {
            testCursor.set(selfPosX, selfPosY, selfRemSubPx)
            var elapsed = 0
            var reachedRear = false
            for (tick in 0 until 14) {
                val inRect = testCursor.posX in rearMinX..rearMaxX &&
                    testCursor.posY in rearMinY..rearMaxY &&
                    SimConfig.pixelToGridRow(testCursor.posY, rows) == rr &&
                    SimConfig.pixelToGridCol(testCursor.posX, cols) == cr &&
                    isOutsideFrontBombInsetBox(testCursor.posX, testCursor.posY, rf, cf, kickDir)
                if (inRect) {
                    reachedRear = true
                    break
                }
                if (!stepCursorTowardRect(hazard, testCursor, rearMinX, rearMaxX, rearMinY, rearMaxY, speedLevel, elapsed, canPassBox)) {
                    break
                }
                val nextT = elapsed + 33
                if (hazard.isHitboxUnsafeMsRange(testCursor.posX, testCursor.posY, max(elapsed, invulnEndMs), nextT + 15)) {
                    break
                }
                elapsed = nextT
            }
            if (!reachedRear) return false
            travelToKickMs = elapsed
            kickStartX = testCursor.posX
            kickStartY = testCursor.posY
        }
        val bIdx = hazard.findKickableBombAt(rf, cf, dirEnum, travelToKickMs, selfSlotId)
        if (bIdx < 0) return false
        val frontBombId = hazard.bombId[bIdx]
        if (frontBombId < 0) return false

        val totalKickExecuteMs = travelToKickMs + kickDelayMs
        val rearFirstUnsafe = hazard.firstCellUnsafeMs(rearCell, max(travelToKickMs, invulnEndMs), BotHazardModel.MAX_HORIZON_MS)
        if (totalKickExecuteMs + 90 >= rearFirstUnsafe) return false

        hazard.resolveSlideAt(slideScratch, rf, cf, dirEnum, totalKickExecuteMs, excludeSlotId = selfSlotId)
        if (slideScratch.farRow == rf && slideScratch.farCol == cf) return false
        val hitPin = slideScratch.hitPin
        if (comboPlaceRear && !hitPin) return false

        val rearHasBombAlready = hazard.hasActiveBombAtCell(rearCell, 0)
        val needPlaceRear = comboPlaceRear && !rearHasBombAlready
        if (needPlaceRear) {
            if (obs.selfActiveBombs >= obs.selfBombCapacity) return false
            if (inRearKickZone && !obs.selfCanPlaceBombNow) return false
        }

        val power = obs.selfBombPower.coerceIn(1, 15)
        val fuseMs = (obs.bombFuseMs.toInt() - 120).coerceAtLeast(350)
        val simOk = if (needPlaceRear) {
            simHazard.build(
                obs = obs,
                extraCell1 = rearCell,
                extraPower1 = power,
                extraFuseMs1 = (travelToKickMs + fuseMs).coerceAtMost(BotHazardModel.MAX_HORIZON_MS - obs.flameWindowMs.toInt()),
                extraOwner1 = selfSlotId,
                extraChainableFromMs1 = travelToKickMs,
                extraPlaceAtMs1 = travelToKickMs,
                kickBombId = frontBombId,
                kickDirIdx = kickDir,
                kickerSlotId = selfSlotId,
                kickDelayOverrideMs = totalKickExecuteMs,
            )
        } else {
            simHazard.build(
                obs = obs,
                kickBombId = frontBombId,
                kickDirIdx = kickDir,
                kickerSlotId = selfSlotId,
                kickDelayOverrideMs = totalKickExecuteMs,
            )
        }
        if (!simOk) return false

        if (!areAlliesSafeFromChange(hazard, simHazard, navigator, allyCells, allyPosX, allyPosY, allyTrapped, allyCount)) {
            return false
        }

        // 若为双泡连锁，确认此时后泡仍有战术价值（防止敌人已弹簧跳走仍白白浪费第 2 颗泡）
        if (needPlaceRear) {
            val rearSimIdx = simHazard.bombCount - 1
            val rearExplodeMs = simHazard.bombExplodeMs[rearSimIdx]
            var stillValuable = false
            val evalHorizon = min(rearExplodeMs + 250, 1_800)
            for (e in 0 until enemyCount) {
                if (enemyTrapped[e]) continue
                val eCell = enemyCells[e]
                if (simHazard.isCellHitByBomb(eCell, rearSimIdx)) {
                    stillValuable = true
                    break
                }
                val after = navigator.countReachableSafeArea(simHazard, eCell, enemySpeedLevel[e], evalHorizon)
                if (after < enemyReachBefore[e] && (after <= 4 || bombCompressPerCell * (enemyReachBefore[e] - after) >= 110)) {
                    stillValuable = true
                    break
                }
            }
            if (!stillValuable && separatedByBarrier) {
                for (c in 0 until simHazard.cellCount) {
                    if (simHazard.terrain[c] == BotHazardModel.TERRAIN_BOX &&
                        simHazard.boxDestroyMs[c] < hazard.boxDestroyMs[c] &&
                        simHazard.isCellHitByBomb(c, rearSimIdx) &&
                        bombBoxBaseScore * (0.65f + 0.75f * farmNeed) >= 120f
                    ) {
                        stillValuable = true
                        break
                    }
                }
            }
            if (!stillValuable && bombKillTrapScore + bombCornerScore > 0) return false
        }

        // 校验从踢泡发起位姿出发的逃生安全性（优先半身免伤框，或标准格心 SIPP）
        var postKickSafe = false
        var usesHalfBody = false
        var dAppCell = -1
        var dMinX = 0
        var dMaxX = 0
        var dMinY = 0
        var dMaxY = 0

        if (hitPin && findVerifiedPostKickHalfBodyRect(
                sim = simHazard,
                frontRow = rf,
                frontCol = cf,
                kickDir = kickDir,
                startX = kickStartX,
                startY = kickStartY,
                kickTouchMs = travelToKickMs,
                speedLevel = speedLevel,
                canPassBox = canPassBox,
                invulnEndMs = invulnEndMs,
                preferOrthDir = comboOrthDir,
            )
        ) {
            postKickSafe = true
            usesHalfBody = true
            dAppCell = dodgeApproachScratch
            dMinX = dodgeMinXScratch
            dMaxX = dodgeMaxXScratch
            dMinY = dodgeMinYScratch
            dMaxY = dodgeMaxYScratch
        }

        if (!postKickSafe) {
            computeLocalSafeDist(simHazard, cols, simHazard.cellCount, canPassBox, stepMs)
            if (navigator.searchTacticalOrEscape(
                    hazard = simHazard,
                    startCell = rearCell,
                    startMs = totalKickExecuteMs,
                    startPosX = kickStartX,
                    startPosY = kickStartY,
                    startRemSubPx = 0L,
                    speedLevel = speedLevel,
                    minEvalMs = totalKickExecuteMs,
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
                    prevDirIdx = kickDir,
                    dirInertiaBonus = 0,
                    startBlockedMask = 0,
                    forbidKick = true,
                    selfSlotId = selfSlotId,
                ) && !simHazard.isHitboxUnsafeMsRange(kickStartX, kickStartY, max(travelToKickMs, invulnEndMs), totalKickExecuteMs + 45)
            ) {
                postKickSafe = true
            }
        }
        if (!postKickSafe) return false

        outScore = IN_PROGRESS_COMBO_SCORE
        if (!inRearKickZone) {
            // 尚未退满 >=25px 出前泡 15px 内缩碰撞盒：继续精确收敛至 C_rear 半身待踢带
            val backDir = BotHazardModel.oppositeDirIndex(kickDir)
            macroPlan.setTouchRect(
                firstDir = backDir,
                firstWp = rearCell,
                approachCell = rearCell,
                minX = rearMinX,
                maxX = rearMaxX,
                minY = rearMinY,
                maxY = rearMaxY,
            )
            outFirstDir = backDir
            outFirstWaypointCell = rearCell
            outStandCell = rearCell
            return true
        }

        // 已进入 C_rear 半身待踢带：当帧原地落下后泡（若需）并同拍朝 kickDir 顶撞前泡锁存 90ms 待踢！
        if (needPlaceRear) {
            macroPlan.pendingPlaceBomb = true
        }
        if (usesHalfBody) {
            armPostKickDodge(
                targetBombId = frontBombId,
                frontCell = frontCell,
                approachCell = dAppCell,
                minX = dMinX,
                maxX = dMaxX,
                minY = dMinY,
                maxY = dMaxY,
                expireAtMs = obs.nowMs + POST_KICK_DODGE_TTL_MS,
            )
        } else {
            clearCombo()
        }
        macroPlan.setKickBomb(
            firstDir = kickDir,
            firstWp = rearCell,
            standCell = rearCell,
            targetBombId = frontBombId,
            kickDirIdx = kickDir,
            urgent = true,
        )
        outFirstDir = kickDir
        outFirstWaypointCell = rearCell
        outStandCell = rearCell
        outTargetBombId = frontBombId
        outKickDirIdx = kickDir
        return true
    }

    private fun armPostKickDodge(
        targetBombId: Int,
        frontCell: Int,
        approachCell: Int,
        minX: Int,
        maxX: Int,
        minY: Int,
        maxY: Int,
        expireAtMs: Long,
    ) {
        dodgeArmedBombId = targetBombId
        dodgeLatched = false
        dodgeFrontCell = frontCell
        dodgeApproachCell = approachCell
        dodgeMinX = minOf(minX, maxX)
        dodgeMaxX = maxOf(minX, maxX)
        dodgeMinY = minOf(minY, maxY)
        dodgeMaxY = maxOf(minY, maxY)
        dodgeExpireAtMs = expireAtMs
    }

    private fun choosePreferredOrthEscapeDir(
        hazard: BotHazardModel,
        rf: Int,
        cf: Int,
        kickDir: Int,
    ): Int {
        val rows = hazard.rows
        val cols = hazard.cols
        val p1 = (kickDir + 1) and 3
        val p2 = (kickDir + 3) and 3
        // 横向踢泡优先选下方邻格（pDir == 3 仅需 10px 纵移即进入免伤带）
        val firstP = if (p2 == 3) p2 else p1
        val secondP = if (firstP == p1) p2 else p1
        for (attempt in 0..1) {
            val p = if (attempt == 0) firstP else secondP
            val rs = rf + BotHazardModel.DIR_DR[p]
            val cs = cf + BotHazardModel.DIR_DC[p]
            if (rs !in 0 until rows || cs !in 0 until cols) continue
            val sideCell = rs * cols + cs
            if (hazard.terrain[sideCell] == BotHazardModel.TERRAIN_EMPTY &&
                !hazard.isCellUnsafeEver(sideCell) &&
                canStepBetweenCells(hazard, rf, cf, rs, cs, p)
            ) {
                return p
            }
        }
        return -1
    }

    /**
     * 用同源 [SimKinematics] 精确测量从 `C_front` 落首泡位退至 `C_rear` 半身待踢带所需的真实毫秒数（消除固定像素估算偏差）。
     */
    private fun measureStageARetreatDurationMs(
        hazard: BotHazardModel,
        rf: Int,
        cf: Int,
        rr: Int,
        cr: Int,
        kickDir: Int,
        orthDir: Int,
        selfCell: Int,
        selfPosX: Int,
        selfPosY: Int,
        selfRemSubPx: Long,
        arriveFrontMs: Int,
        speedLevel: Int,
        canPassBox: Boolean,
    ): Int {
        val rows = hazard.rows
        val cols = hazard.cols
        val frontCell = rf * cols + cf
        val rearCell = rr * cols + cr
        val canPreLean = canPreLeanInRearCell(hazard, rf, cf, rr, cr, orthDir)
        computeRearKickRect(rows, cols, rf, cf, rr, cr, kickDir, orthDir, canPreLean, speedLevel)
        val rMinX = rectMinXScratch
        val rMaxX = rectMaxXScratch
        val rMinY = rectMinYScratch
        val rMaxY = rectMaxYScratch

        val startX: Int
        val startY: Int
        val startRem: Long
        if (selfCell == frontCell) {
            startX = selfPosX
            startY = selfPosY
            startRem = selfRemSubPx
        } else if (selfCell == rearCell) {
            // 从后格半身跨入前格近端条带落泡时，起点位于前格近后缘
            computeFrontNearRearEntryRect(rows, cols, rf, cf, kickDir)
            startX = selfPosX.coerceIn(rectMinXScratch, rectMaxXScratch)
            startY = selfPosY.coerceIn(rectMinYScratch, rectMaxYScratch)
            startRem = 0L
        } else {
            startX = BotHazardModel.cellCenterX(cf)
            startY = BotHazardModel.cellCenterY(rf)
            startRem = 0L
        }

        testCursor.set(startX, startY, startRem)
        var elapsed = 0
        for (tick in 0 until 14) {
            val inRect = testCursor.posX in rMinX..rMaxX &&
                testCursor.posY in rMinY..rMaxY &&
                SimConfig.pixelToGridRow(testCursor.posY, rows) == rr &&
                SimConfig.pixelToGridCol(testCursor.posX, cols) == cr &&
                isOutsideFrontBombInsetBox(testCursor.posX, testCursor.posY, rf, cf, kickDir)
            if (inRect) return elapsed
            if (!stepCursorTowardRect(hazard, testCursor, rMinX, rMaxX, rMinY, rMaxY, speedLevel, arriveFrontMs + elapsed, canPassBox)) {
                return -1
            }
            elapsed += 33
        }
        return -1
    }

    /**
     * Stage A 端到端同源 [SimKinematics] 校验：
     * 从到达前格 `C_front` 落首泡时刻 `arriveFrontMs` 起，逐帧（33ms）模拟：
     * 1) 半身退入后格 `C_rear` 待踢带 `[rearRect]`（脱离前泡 15px 内缩盒且逻辑格进入 `C_rear`）；
     * 2) 顶撞前泡触发 90ms 待踢驻留（`sim` 在 `[arriveFrontMs, kickReleaseMs)` 阻塞 `C_front`）；
     * 3) 前泡滑出后向前微进并半身探入正交安全邻格 `C_side` 的免伤框 `[dodgeRect]`。
     */
    private fun findVerifiedComboStageARollout(
        hazard: BotHazardModel,
        sim: BotHazardModel,
        rf: Int,
        cf: Int,
        rr: Int,
        cr: Int,
        kickDir: Int,
        selfCell: Int,
        selfPosX: Int,
        selfPosY: Int,
        selfRemSubPx: Long,
        arriveFrontMs: Int,
        kickTouchMs: Int,
        speedLevel: Int,
        canPassBox: Boolean,
        invulnEndMs: Int,
    ): Boolean {
        val rows = sim.rows
        val cols = sim.cols
        val frontCell = rf * cols + cf
        val rearCell = rr * cols + cr
        val p1 = (kickDir + 1) and 3
        val p2 = (kickDir + 3) and 3
        val firstP = if (p2 == 3) p2 else p1
        val secondP = if (firstP == p1) p2 else p1

        for (attempt in 0..1) {
            val orthDir = if (attempt == 0) firstP else secondP
            val rs = rf + BotHazardModel.DIR_DR[orthDir]
            val cs = cf + BotHazardModel.DIR_DC[orthDir]
            if (rs !in 0 until rows || cs !in 0 until cols) continue
            val sideCell = rs * cols + cs
            if (!sim.isPassableAt(sideCell, arriveFrontMs, canPassBox, avoidObstacles = true)) continue
            if (sim.isCellUnsafeEver(sideCell)) continue

            val canPreLean = canPreLeanInRearCell(hazard, rf, cf, rr, cr, orthDir)
            computeRearKickRect(rows, cols, rf, cf, rr, cr, kickDir, orthDir, canPreLean, speedLevel)
            val rMinX = rectMinXScratch
            val rMaxX = rectMaxXScratch
            val rMinY = rectMinYScratch
            val rMaxY = rectMaxYScratch

            val startX: Int
            val startY: Int
            val startRem: Long
            if (selfCell == frontCell) {
                startX = selfPosX
                startY = selfPosY
                startRem = selfRemSubPx
            } else if (selfCell == rearCell) {
                computeFrontNearRearEntryRect(rows, cols, rf, cf, kickDir)
                startX = selfPosX.coerceIn(rectMinXScratch, rectMaxXScratch)
                startY = selfPosY.coerceIn(rectMinYScratch, rectMaxYScratch)
                startRem = 0L
            } else {
                startX = BotHazardModel.cellCenterX(cf)
                startY = BotHazardModel.cellCenterY(rf)
                startRem = 0L
            }

            // 阶段 1：从前格落首泡位后撤至 [rMinX..rMaxX] × [rMinY..rMaxY]
            testCursor.set(startX, startY, startRem)
            var curT = arriveFrontMs
            var reachedRear = false
            for (tick in 0 until 14) {
                val inRect = testCursor.posX in rMinX..rMaxX &&
                    testCursor.posY in rMinY..rMaxY &&
                    SimConfig.pixelToGridRow(testCursor.posY, rows) == rr &&
                    SimConfig.pixelToGridCol(testCursor.posX, cols) == cr &&
                    isOutsideFrontBombInsetBox(testCursor.posX, testCursor.posY, rf, cf, kickDir)
                if (inRect) {
                    reachedRear = true
                    break
                }
                if (!stepCursorTowardRect(sim, testCursor, rMinX, rMaxX, rMinY, rMaxY, speedLevel, curT, canPassBox)) {
                    break
                }
                val nextT = curT + 33
                if (sim.isHitboxUnsafeMsRange(testCursor.posX, testCursor.posY, max(curT, invulnEndMs), nextT + 15)) {
                    break
                }
                curT = nextT
            }
            if (!reachedRear) continue

            // 阶段 2：先测标准前格半身免伤带，若移速较慢（如 5 档贴脸 d=1 向上踢钉）再测浅前移深侧偏免伤带
            val dodgeStartMs = max(curT, kickTouchMs)
            for (bandVariant in 0..1) {
                if (!computePostKickHalfBodyRect(
                        sim = sim,
                        rf = rf,
                        cf = cf,
                        rs = rs,
                        cs = cs,
                        kickDir = kickDir,
                        orthDir = orthDir,
                        fromMs = arriveFrontMs,
                        canPassBox = canPassBox,
                        shallowForwardDeepLateral = (bandVariant == 1),
                    )
                ) {
                    continue
                }
                if (verifyLiveDodgeTrajectory(
                        sim = sim,
                        startX = testCursor.posX,
                        startY = testCursor.posY,
                        startRem = 0L,
                        startMs = dodgeStartMs,
                        speedLevel = speedLevel,
                        canPassBox = canPassBox,
                        invulnEndMs = invulnEndMs,
                        minX = dodgeMinXScratch,
                        maxX = dodgeMaxXScratch,
                        minY = dodgeMinYScratch,
                        maxY = dodgeMaxYScratch,
                        requireJitterMargin = true,
                        simulateKickTouchDir = kickDir,
                    )
                ) {
                    dodgeOrthDirScratch = orthDir
                    dodgeApproachScratch = sideCell
                    return true
                }
            }
        }
        return false
    }

    /**
     * 在前泡已落地的场景下，查找并逐帧运动学验证踢向近钉后的正交半身免伤躲避框。
     */
    private fun findVerifiedPostKickHalfBodyRect(
        sim: BotHazardModel,
        frontRow: Int,
        frontCol: Int,
        kickDir: Int,
        startX: Int,
        startY: Int,
        kickTouchMs: Int,
        speedLevel: Int,
        canPassBox: Boolean,
        invulnEndMs: Int,
        preferOrthDir: Int,
    ): Boolean {
        val rows = sim.rows
        val cols = sim.cols
        val p1 = (kickDir + 1) and 3
        val p2 = (kickDir + 3) and 3
        val firstOrth = if (preferOrthDir == p2) p2 else p1
        val secondOrth = if (firstOrth == p1) p2 else p1

        for (attempt in 0..1) {
            val orthDir = if (attempt == 0) firstOrth else secondOrth
            val rs = frontRow + BotHazardModel.DIR_DR[orthDir]
            val cs = frontCol + BotHazardModel.DIR_DC[orthDir]
            if (rs !in 0 until rows || cs !in 0 until cols) continue
            val sideCell = rs * cols + cs
            if (!sim.isPassableAt(sideCell, kickTouchMs, canPassBox, avoidObstacles = true)) continue
            if (sim.isCellUnsafeEver(sideCell)) continue

            for (bandVariant in 0..1) {
                if (!computePostKickHalfBodyRect(
                        sim = sim,
                        rf = frontRow,
                        cf = frontCol,
                        rs = rs,
                        cs = cs,
                        kickDir = kickDir,
                        orthDir = orthDir,
                        fromMs = kickTouchMs,
                        canPassBox = canPassBox,
                        shallowForwardDeepLateral = (bandVariant == 1),
                    )
                ) {
                    continue
                }
                if (verifyLiveDodgeTrajectory(
                        sim = sim,
                        startX = startX,
                        startY = startY,
                        startRem = 0L,
                        startMs = kickTouchMs,
                        speedLevel = speedLevel,
                        canPassBox = canPassBox,
                        invulnEndMs = invulnEndMs,
                        minX = dodgeMinXScratch,
                        maxX = dodgeMaxXScratch,
                        minY = dodgeMinYScratch,
                        maxY = dodgeMaxYScratch,
                        requireJitterMargin = true,
                        simulateKickTouchDir = kickDir,
                    )
                ) {
                    dodgeOrthDirScratch = orthDir
                    dodgeApproachScratch = sideCell
                    return true
                }
            }
        }
        return false
    }

    /**
     * 用同源 [SimKinematics] 逐帧（33ms）验证从 `(startX, startY)` 在 `startMs` 出发，
     * 按 `TOUCH_RECT` 追踪逻辑（含前泡 90ms 待踢驻留阻塞期等待或侧向预滑移）能否全程零受火抵达永久免伤半身框 `[minX..maxX] × [minY..maxY]`。
     */
    private fun verifyLiveDodgeTrajectory(
        sim: BotHazardModel,
        startX: Int,
        startY: Int,
        startRem: Long,
        startMs: Int,
        speedLevel: Int,
        canPassBox: Boolean,
        invulnEndMs: Int,
        minX: Int,
        maxX: Int,
        minY: Int,
        maxY: Int,
        requireJitterMargin: Boolean,
        simulateKickTouchDir: Int = -1,
    ): Boolean {
        val jitterPad = if (requireJitterMargin) 15 else 0
        simCursor.set(startX, startY, startRem)
        var curT = startMs
        if (sim.isHitboxUnsafeAtMs(startX, startY, max(curT, invulnEndMs))) return false

        if (simulateKickTouchDir in 0..3) {
            sim.stepKinematics(simCursor, BotHazardModel.DIR_ENUMS[simulateKickTouchDir], speedLevel, 33L, curT, canPassBox)
            val nextT = curT + 33
            val checkFrom = max(curT, invulnEndMs)
            val checkTo = nextT + jitterPad
            if (checkFrom <= checkTo && sim.isHitboxUnsafeMsRange(simCursor.posX, simCursor.posY, checkFrom, checkTo)) {
                return false
            }
            if (!simCursor.moved) {
                simCursor.moveRemainderSubPx = 0L
            }
            curT = nextT
        }

        for (tick in 0..MAX_DODGE_VERIFY_TICKS) {
            if (simCursor.posX in minX..maxX && simCursor.posY in minY..maxY) {
                return !sim.isHitboxUnsafeEver(simCursor.posX, simCursor.posY, max(curT, invulnEndMs))
            }
            if (tick == MAX_DODGE_VERIFY_TICKS) break

            val moved = stepCursorTowardRect(sim, simCursor, minX, maxX, minY, maxY, speedLevel, curT, canPassBox)
            val nextT = curT + 33
            val checkFrom = max(curT, invulnEndMs)
            val checkTo = nextT + jitterPad
            if (checkFrom <= checkTo && sim.isHitboxUnsafeMsRange(simCursor.posX, simCursor.posY, checkFrom, checkTo)) {
                return false
            }
            if (!moved) {
                simCursor.moveRemainderSubPx = 0L
            }
            curT = nextT
        }
        return false
    }

    private fun stepCursorTowardRect(
        sim: BotHazardModel,
        cursor: SimKinematicCursor,
        minX: Int,
        maxX: Int,
        minY: Int,
        maxY: Int,
        speedLevel: Int,
        timeMs: Int,
        canPassBox: Boolean,
    ): Boolean {
        val origX = cursor.posX
        val origY = cursor.posY
        val origRem = cursor.moveRemainderSubPx
        val dx = axisDeltaSigned(origX, minX, maxX)
        val dy = axisDeltaSigned(origY, minY, maxY)
        if (dx == 0 && dy == 0) return false

        val dirX = if (dx < 0) 0 else if (dx > 0) 2 else -1
        val dirY = if (dy < 0) 1 else if (dy > 0) 3 else -1
        val firstDir = if (abs(dx) >= abs(dy)) dirX else dirY
        val secondDir = if (abs(dx) >= abs(dy)) dirY else dirX
        val beforeDist = abs(dx) + abs(dy)

        var gain1 = 0
        var x1 = origX
        var y1 = origY
        var rem1 = origRem
        if (firstDir in 0..3) {
            sim.stepKinematics(cursor, BotHazardModel.DIR_ENUMS[firstDir], speedLevel, 33L, timeMs, canPassBox)
            val afterDist = axisDeltaAbs(cursor.posX, minX, maxX) + axisDeltaAbs(cursor.posY, minY, maxY)
            if (cursor.moved && afterDist < beforeDist) {
                gain1 = beforeDist - afterDist
                x1 = cursor.posX
                y1 = cursor.posY
                rem1 = cursor.moveRemainderSubPx
            }
            cursor.set(origX, origY, origRem)
        }
        var gain2 = 0
        if (secondDir in 0..3) {
            sim.stepKinematics(cursor, BotHazardModel.DIR_ENUMS[secondDir], speedLevel, 33L, timeMs, canPassBox)
            val afterDist = axisDeltaAbs(cursor.posX, minX, maxX) + axisDeltaAbs(cursor.posY, minY, maxY)
            if (cursor.moved && afterDist < beforeDist) {
                gain2 = beforeDist - afterDist
            }
        }
        if (gain1 > 0 && gain1 >= gain2) {
            cursor.set(x1, y1, rem1)
            cursor.moved = true
            return true
        }
        if (gain2 > 0) {
            return true
        }
        cursor.set(origX, origY, origRem)
        return false
    }

    // ========================================================================
    // 亚格几何计算（半身落泡条带 / 半身退步待踢带 / 踢后前移+侧偏免伤框）
    // ========================================================================

    private fun computeFrontNearRearEntryRect(
        rows: Int,
        cols: Int,
        rf: Int,
        cf: Int,
        kickDir: Int,
    ) {
        val maxBoardX = (cols - 1) * SimConfig.CELL_PX
        val maxBoardY = rows * SimConfig.CELL_PX - 1
        val xf = BotHazardModel.cellCenterX(cf)
        val yf = BotHazardModel.cellCenterY(rf)
        when (kickDir) {
            1 -> { // UP：从下方 C_rear 半身跨过格界进入 C_front
                rectMinXScratch = (xf - 2).coerceAtLeast(SimConfig.MIN_POS_X)
                rectMaxXScratch = (xf + 2).coerceAtMost(maxBoardX)
                rectMinYScratch = yf.coerceAtLeast(SimConfig.MIN_POS_Y)
                rectMaxYScratch = (yf + 16).coerceAtMost(maxBoardY)
            }
            3 -> { // DOWN：从上方 C_rear 半身跨过格界进入 C_front
                rectMinXScratch = (xf - 2).coerceAtLeast(SimConfig.MIN_POS_X)
                rectMaxXScratch = (xf + 2).coerceAtMost(maxBoardX)
                rectMinYScratch = (yf - 17).coerceAtLeast(SimConfig.MIN_POS_Y)
                rectMaxYScratch = yf.coerceAtMost(maxBoardY)
            }
            0 -> { // LEFT：从右方 C_rear 半身跨过格界进入 C_front
                rectMinXScratch = xf.coerceAtLeast(SimConfig.MIN_POS_X)
                rectMaxXScratch = (xf + 16).coerceAtMost(maxBoardX)
                rectMinYScratch = (yf - 2).coerceAtLeast(SimConfig.MIN_POS_Y)
                rectMaxYScratch = (yf + 2).coerceAtMost(maxBoardY)
            }
            else -> { // RIGHT：从左方 C_rear 半身跨过格界进入 C_front
                rectMinXScratch = (xf - 17).coerceAtLeast(SimConfig.MIN_POS_X)
                rectMaxXScratch = xf.coerceAtMost(maxBoardX)
                rectMinYScratch = (yf - 2).coerceAtLeast(SimConfig.MIN_POS_Y)
                rectMaxYScratch = (yf + 2).coerceAtMost(maxBoardY)
            }
        }
    }

    private fun canPreLeanInRearCell(
        hazard: BotHazardModel,
        rf: Int,
        cf: Int,
        rr: Int,
        cr: Int,
        orthDir: Int,
    ): Boolean {
        if (orthDir !in 0..3) return false
        val rows = hazard.rows
        val cols = hazard.cols
        val odr = BotHazardModel.DIR_DR[orthDir]
        val odc = BotHazardModel.DIR_DC[orthDir]
        val fsR = rf + odr
        val fsC = cf + odc
        val rsR = rr + odr
        val rsC = cr + odc
        if (fsR !in 0 until rows || fsC !in 0 until cols || rsR !in 0 until rows || rsC !in 0 until cols) return false
        val fsCell = fsR * cols + fsC
        val rsCell = rsR * cols + rsC
        return hazard.isPassableAt(fsCell, 0, canPassBox = false, avoidObstacles = true) &&
            hazard.isPassableAt(rsCell, 0, canPassBox = false, avoidObstacles = true) &&
            canStepBetweenCells(hazard, rf, cf, fsR, fsC, orthDir) &&
            canStepBetweenCells(hazard, rr, cr, rsR, rsC, orthDir)
    }

    private fun computeRearKickRect(
        rows: Int,
        cols: Int,
        rf: Int,
        cf: Int,
        rr: Int,
        cr: Int,
        kickDir: Int,
        orthDir: Int,
        canPreLean: Boolean,
        speedLevel: Int = 6,
    ) {
        val maxBoardX = (cols - 1) * SimConfig.CELL_PX
        val maxBoardY = rows * SimConfig.CELL_PX - 1
        val xf = BotHazardModel.cellCenterX(cf)
        val yf = BotHazardModel.cellCenterY(rf)
        val xr = BotHazardModel.cellCenterX(cr)
        val yr = BotHazardModel.cellCenterY(rr)
        // 带宽 leanSpan + 1 严格大于当前移速单帧最大步长 maxStepPx，从数学上杜绝 33ms 离散步进跨过侧偏区间导致振荡或 gain=0
        val leanSpan = max(6, BotSippNavigator.maxStepPxForSpeed(speedLevel)).coerceAtMost(15)

        when (kickDir) {
            1 -> { // UP：退至下方 C_rear [yf + 25 .. yr]，若允许侧偏则预先在后格内偏置至靠近 C_side 侧缘为踢后免伤抢出先手
                rectMinYScratch = (yf + 25).coerceAtLeast(SimConfig.MIN_POS_Y)
                rectMaxYScratch = yr.coerceAtMost(maxBoardY)
                if (canPreLean && orthDir == 0) {
                    rectMinXScratch = (xr - 19).coerceAtLeast(SimConfig.MIN_POS_X)
                    rectMaxXScratch = (xr - 19 + leanSpan).coerceAtMost(maxBoardX)
                } else if (canPreLean && orthDir == 2) {
                    rectMinXScratch = (xr + 19 - leanSpan).coerceAtLeast(SimConfig.MIN_POS_X)
                    rectMaxXScratch = (xr + 19).coerceAtMost(maxBoardX)
                } else {
                    rectMinXScratch = xr
                    rectMaxXScratch = xr
                }
            }
            3 -> { // DOWN：退至上方 C_rear [yr .. yf - 25]
                rectMinYScratch = yr.coerceAtLeast(SimConfig.MIN_POS_Y)
                rectMaxYScratch = (yf - 25).coerceAtMost(maxBoardY)
                if (canPreLean && orthDir == 0) {
                    rectMinXScratch = (xr - 19).coerceAtLeast(SimConfig.MIN_POS_X)
                    rectMaxXScratch = (xr - 19 + leanSpan).coerceAtMost(maxBoardX)
                } else if (canPreLean && orthDir == 2) {
                    rectMinXScratch = (xr + 19 - leanSpan).coerceAtLeast(SimConfig.MIN_POS_X)
                    rectMaxXScratch = (xr + 19).coerceAtMost(maxBoardX)
                } else {
                    rectMinXScratch = xr
                    rectMaxXScratch = xr
                }
            }
            0 -> { // LEFT：退至右方 C_rear [xf + 25 .. xr]
                rectMinXScratch = (xf + 25).coerceAtLeast(SimConfig.MIN_POS_X)
                rectMaxXScratch = xr.coerceAtMost(maxBoardX)
                if (canPreLean && orthDir == 1) {
                    rectMinYScratch = (yr - 19).coerceAtLeast(SimConfig.MIN_POS_Y)
                    rectMaxYScratch = (yr - 19 + leanSpan).coerceAtMost(maxBoardY)
                } else if (canPreLean && orthDir == 3) {
                    rectMinYScratch = (yr + 19 - leanSpan).coerceAtLeast(SimConfig.MIN_POS_Y)
                    rectMaxYScratch = (yr + 19).coerceAtMost(maxBoardY)
                } else {
                    rectMinYScratch = yr
                    rectMaxYScratch = yr
                }
            }
            else -> { // RIGHT：退至左方 C_rear [xr .. xf - 25]
                rectMinXScratch = xr.coerceAtLeast(SimConfig.MIN_POS_X)
                rectMaxXScratch = (xf - 25).coerceAtMost(maxBoardX)
                if (canPreLean && orthDir == 1) {
                    rectMinYScratch = (yr - 19).coerceAtLeast(SimConfig.MIN_POS_Y)
                    rectMaxYScratch = (yr - 19 + leanSpan).coerceAtMost(maxBoardY)
                } else if (canPreLean && orthDir == 3) {
                    rectMinYScratch = (yr + 19 - leanSpan).coerceAtLeast(SimConfig.MIN_POS_Y)
                    rectMaxYScratch = (yr + 19).coerceAtMost(maxBoardY)
                } else {
                    rectMinYScratch = yr
                    rectMaxYScratch = yr
                }
            }
        }
    }

    private fun isOutsideFrontBombInsetBox(
        posX: Int,
        posY: Int,
        rf: Int,
        cf: Int,
        kickDir: Int,
    ): Boolean {
        val cell = SimConfig.CELL_PX
        val inset = SimConfig.BOMB_COLLISION_INSET_PX
        return when (kickDir) {
            1 -> (posY - (cell - 1) + inset) / cell > rf
            3 -> (posY - inset) / cell < rf
            0 -> (posX + inset) / cell > cf
            2 -> (posX + cell - 1 - inset) / cell < cf
            else -> false
        }
    }

    /**
     * 构建踢出 `C_front = (rf, cf)` 水泡后，向前微进并向正交安全邻格 `C_side = (rs, cs)` 半身探入的免伤框：
     * - 框从 `C_front` 内部的 `< 320 px²` 精确半身免伤边界一直延伸到 `C_side` 格心，使角色只需迈出最小半身步幅即可安全脱险；
     * - 对矩形四角及中心逐点校验 `!sim.isHitboxUnsafeEver(x, y, fromMs)`，零盲区防御 `d = 1` 贴脸钉十字火臂。
     */
    private fun computePostKickHalfBodyRect(
        sim: BotHazardModel,
        rf: Int,
        cf: Int,
        rs: Int,
        cs: Int,
        kickDir: Int,
        orthDir: Int,
        fromMs: Int,
        canPassBox: Boolean,
        shallowForwardDeepLateral: Boolean = false,
    ): Boolean {
        val rows = sim.rows
        val cols = sim.cols
        val maxBoardX = (cols - 1) * SimConfig.CELL_PX
        val maxBoardY = rows * SimConfig.CELL_PX - 1
        if (!canStepBetweenCells(sim, rf, cf, rs, cs, orthDir)) return false

        var minX: Int
        var maxX: Int
        var minY: Int
        var maxY: Int

        if (BotHazardModel.DIR_DR[kickDir] != 0) {
            // 纵向踢泡（UP/DOWN），向左右正交安全邻格 C_side 半身探入
            if (shallowForwardDeepLateral) {
                if (kickDir != 1) return false
                // 变体 B（适配低移速 5 档贴脸 d=1 向上踢钉）：在后撤与 90ms 待踢期充分利用侧向预滑移深入 C_side (>=24px -> W_safe>=20px)，
                // 前泡起飞后仅需向前走 18px（至 y = rf*40 + 46 -> H_safe>=9px）即满足 20*9 = 180 > 160 px² 安全区 -> <= 300 < 320 px² 免伤！
                val lowerSideOpen = rs + 1 in 0 until rows && sim.isPassableAt((rs + 1) * cols + cs, fromMs, canPassBox, avoidObstacles = false)
                if (!lowerSideOpen) return false
                minY = (rf * 40 + 39).coerceAtLeast(SimConfig.MIN_POS_Y)
                maxY = (rf * 40 + 46).coerceAtMost(maxBoardY)
                if (orthDir == 2) {
                    minX = (cf * 40 + 24).coerceAtLeast(SimConfig.MIN_POS_X)
                    maxX = (cs * 40).coerceAtMost(maxBoardX)
                } else {
                    minX = (cs * 40).coerceAtLeast(SimConfig.MIN_POS_X)
                    maxX = (cf * 40 - 24).coerceAtMost(maxBoardX)
                }
            } else {
                minY = (rf * 40 + (if (kickDir == 3) 16 else 22)).coerceAtLeast(SimConfig.MIN_POS_Y)
                maxY = (rf * 40 + 39).coerceAtMost(maxBoardY)
                val upperSideBlocked = rs - 1 !in 0 until rows || !sim.isPassableAt((rs - 1) * cols + cs, fromMs, canPassBox, avoidObstacles = false)
                if (upperSideBlocked) {
                    // C_side 上方有墙时，40×40 盒要求 posY >= rs*40 + 39 == rf*40 + 39
                    minY = (rf * 40 + 39).coerceAtLeast(SimConfig.MIN_POS_Y)
                }
                if (orthDir == 2) {
                    minX = (cf * 40 + 17).coerceAtLeast(SimConfig.MIN_POS_X)
                    maxX = (cs * 40).coerceAtMost(maxBoardX)
                } else {
                    minX = (cs * 40).coerceAtLeast(SimConfig.MIN_POS_X)
                    maxX = (cf * 40 - 17).coerceAtMost(maxBoardX)
                }
            }
        } else {
            if (shallowForwardDeepLateral) return false
            // 横向踢泡（LEFT/RIGHT），向上下正交安全邻格 C_side 半身探入（重叠 <= 7px -> 224 px² < 320）
            val leftSideOpen = cs - 1 in 0 until cols && sim.isPassableAt(rs * cols + (cs - 1), fromMs, canPassBox, avoidObstacles = false)
            val rightSideOpen = cs + 1 in 0 until cols && sim.isPassableAt(rs * cols + (cs + 1), fromMs, canPassBox, avoidObstacles = false)
            minX = (cf * 40 - (if (leftSideOpen) 9 else 0)).coerceAtLeast(SimConfig.MIN_POS_X)
            maxX = (cf * 40 + (if (rightSideOpen) 9 else 0)).coerceAtMost(maxBoardX)
            if (orthDir == 3) {
                minY = (rf * 40 + 49).coerceAtLeast(SimConfig.MIN_POS_Y)
                maxY = (rs * 40 + 39).coerceAtMost(maxBoardY)
            } else {
                minY = (rs * 40 + 39).coerceAtLeast(SimConfig.MIN_POS_Y)
                maxY = (rf * 40 + 6).coerceAtMost(maxBoardY)
            }
        }

        if (minX > maxX || minY > maxY) return false
        val midX = (minX + maxX) / 2
        val midY = (minY + maxY) / 2
        if (sim.isHitboxUnsafeEver(minX, minY, fromMs) ||
            sim.isHitboxUnsafeEver(maxX, minY, fromMs) ||
            sim.isHitboxUnsafeEver(minX, maxY, fromMs) ||
            sim.isHitboxUnsafeEver(maxX, maxY, fromMs) ||
            sim.isHitboxUnsafeEver(midX, midY, fromMs)
        ) {
            return false
        }

        dodgeMinXScratch = minX
        dodgeMaxXScratch = maxX
        dodgeMinYScratch = minY
        dodgeMaxYScratch = maxY
        return true
    }

    // ========================================================================
    // 收益评估、安全检查与辅助纯函数
    // ========================================================================

    private fun evaluateKickedSimHazardScore(
        obs: BattleObservationView,
        base: BotHazardModel,
        sim: BotHazardModel,
        navigator: BotSippNavigator,
        kickedOrigIdx: Int,
        kickedSimIdx: Int,
        standCell: Int,
        dist: Int,
        kickExecuteMs: Int,
        hitPin: Boolean,
        crossedWire: Boolean,
        separatedByBarrier: Boolean,
        walkCostBefore: Int,
        selfCell: Int,
        selfRow: Int,
        selfCol: Int,
        stepMs: Int,
        farmNeed: Float,
        baseGoalCell: Int,
        baseGoalArriveMs: Int,
        baseEscapeDirs: Int,
        distToEnemy: IntArray,
        rawItemValue: IntArray,
        directItemValue: IntArray,
        enemyCells: IntArray,
        enemyTrapped: BooleanArray,
        enemySpeedLevel: IntArray,
        enemyCount: Int,
        allyCells: IntArray,
        allySlotIds: IntArray,
        allyTrapped: BooleanArray,
        allyCount: Int,
        untrappedAllyCount: Int,
        allyCrowdPenalty: IntArray,
        bombKillTrapScore: Int,
        bombCornerScore: Int,
        bombCompressPerCell: Int,
        bombDirectHitScore: Int,
        bombChainSurpriseScore: Int,
        bombBoxBaseScore: Int,
    ): Int {
        val cols = sim.cols
        val cellCount = sim.cellCount
        val newExplodeMs = sim.bombExplodeMs[kickedSimIdx]
        val relExplodeMs = (newExplodeMs - kickExecuteMs).coerceAtLeast(30)
        val tacticalHorizonMs = 1_800
        val evalHorizon = if (hitPin) min(newExplodeMs + 250, tacticalHorizonMs) else tacticalHorizonMs

        var pinInstantKills = 0
        var pinDirectSnipes = 0
        var pinChainHits = 0
        var killTraps = 0
        var cornerTraps = 0
        var compressCells = 0
        var newDirectHits = 0
        var chainSurprises = 0

        for (e in 0 until enemyCount) {
            if (enemyTrapped[e]) continue
            val eCell = enemyCells[e]
            val after = navigator.countReachableSafeArea(sim, eCell, enemySpeedLevel[e], evalHorizon)
            val before = enemyReachBefore[e]
            val delta = (before - after).coerceAtLeast(0)
            val eManh = abs(eCell / cols - selfRow) + abs(eCell % cols - selfCol)
            if (crossedWire || hitPin || eManh <= obs.selfBombPower + 4 || after <= 3) {
                compressCells += delta
            }

            val wasHitByThis = base.isCellHitByBomb(eCell, kickedOrigIdx)
            val nowHitByThis = sim.isCellHitByBomb(eCell, kickedSimIdx)
            val accelChain = hasAcceleratedHit(base, sim, eCell, minAdvanceMs = if (hitPin) 280 else 180)

            if (hitPin && relExplodeMs <= 540) {
                if ((nowHitByThis || accelChain) && after == 0) {
                    pinInstantKills++
                } else if (nowHitByThis) {
                    pinDirectSnipes++
                }
                if (accelChain && !nowHitByThis) {
                    pinChainHits++
                }
            } else {
                if (before > 0 && after == 0) {
                    killTraps++
                } else if (delta > 0 && after <= 3) {
                    cornerTraps++
                }
                if (nowHitByThis && !wasHitByThis) {
                    newDirectHits++
                }
                if (accelChain) {
                    chainSurprises++
                }
            }
        }

        // 主动排险收益：当前脚下格处于该水泡水柱内且出路局促（<= 1），踢走后解除我方近身封锁
        var defensiveClearBonus = 0
        if (dist <= 1 && base.isCellHitByBomb(selfCell, kickedOrigIdx) &&
            !sim.isCellHitByBomb(selfCell, kickedSimIdx) &&
            baseEscapeDirs <= 1
        ) {
            defensiveClearBonus = 760
        }

        var newBoxesDestroyed = 0
        var chippedBoxes = 0
        for (c in 0 until cellCount) {
            if (sim.terrain[c] == BotHazardModel.TERRAIN_BOX) {
                if (sim.boxDestroyMs[c] < base.boxDestroyMs[c]) {
                    newBoxesDestroyed++
                } else if (sim.simBoxHp[c] < base.simBoxHp[c]) {
                    chippedBoxes++
                }
            }
        }

        val combatValue = pinInstantKills * 2_900 +
            pinDirectSnipes * 2_150 +
            pinChainHits * 2_350 +
            killTraps * bombKillTrapScore +
            cornerTraps * bombCornerScore +
            compressCells * bombCompressPerCell +
            newDirectHits * (if (crossedWire) bombDirectHitScore + 260 else bombDirectHitScore + 140) +
            chainSurprises * (bombChainSurpriseScore + 260) +
            defensiveClearBonus

        // 严禁在无战斗收益、无穿铁丝网破障、无撞钉瞬爆、无排险需求时乱踢自家发育泡（守护零误踢发育体验）
        val crossWireBreakout = crossedWire && separatedByBarrier && (newBoxesDestroyed > 0 || chippedBoxes > 0)
        if (combatValue <= 0 && !crossWireBreakout) return Int.MIN_VALUE

        var walkSaved = 0
        if (newBoxesDestroyed > 0 && walkCostBefore < INF_WALK_COST && enemyCount > 0) {
            val afterCost = computeWalkCost(sim, cols, cellCount, enemyCells, enemyCount, selfCell, allowWire = separatedByBarrier)
            walkSaved = (walkCostBefore - afterCost).coerceAtLeast(0)
        }
        val boxHalfUnits = newBoxesDestroyed * 2 + chippedBoxes
        val boxValue = if (crossWireBreakout || hitPin || combatValue > 0) {
            ((boxHalfUnits * bombBoxBaseScore * (0.65f + 0.75f * farmNeed)) / 2f).toInt() +
                walkSaved * 90 +
                (if (crossWireBreakout) 320 else 0)
        } else {
            0
        }

        if (combatValue < 850) {
            if (burnsProtectedGroundItem(obs, base, sim, cols, selfRow, selfCol, obs.selfBombPower, separatedByBarrier, rawItemValue, distToEnemy)) {
                return Int.MIN_VALUE
            }
            val deferNearItem = baseGoalCell >= 0 && baseGoalCell != selfCell &&
                directItemValue[baseGoalCell] >= 2_000 &&
                baseGoalArriveMs <= stepMs * 2 &&
                combatValue < 500
            if (deferNearItem) return Int.MIN_VALUE
        }

        // 严禁在队友刚落泡控线（<=3 格内）时为微弱压缩收益乱踢队友的水泡，除非能打出撞钉/必杀封死或自身排险
        val kickedOwner = base.bombOwner[kickedOrigIdx]
        if (untrappedAllyCount > 0 && kickedOwner >= 0 && kickedOwner != obs.selfSlotId) {
            val origCell = base.bombCell[kickedOrigIdx]
            val br = origCell / cols
            val bc = origCell % cols
            for (a in 0 until allyCount) {
                if (allyTrapped[a] || allySlotIds[a] != kickedOwner) continue
                val ac = allyCells[a]
                val dAllyToBomb = abs(br - ac / cols) + abs(bc - ac % cols)
                if (dAllyToBomb <= 3 &&
                    pinInstantKills == 0 &&
                    pinDirectSnipes == 0 &&
                    pinChainHits == 0 &&
                    killTraps == 0 &&
                    defensiveClearBonus == 0
                ) {
                    return Int.MIN_VALUE
                }
            }
        }

        var crowdAdjust = 0
        if (untrappedAllyCount > 0) {
            // 若站位处于前锋已占据的单行道瓶颈走廊（allyCrowdPenalty >= 750），禁止僚机为普通踢泡钻入同一窄巷叠格
            if (allyCrowdPenalty[standCell] >= 750 &&
                pinInstantKills == 0 &&
                pinChainHits == 0 &&
                killTraps == 0 &&
                defensiveClearBonus == 0
            ) {
                return Int.MIN_VALUE
            }
            crowdAdjust -= allyCrowdPenalty[standCell]
            val sr = standCell / cols
            val sc = standCell % cols
            val selfManh = abs(sr - selfRow) + abs(sc - selfCol)
            for (a in 0 until allyCount) {
                if (allyTrapped[a]) continue
                val ac = allyCells[a]
                val dAlly = abs(sr - ac / cols) + abs(sc - ac % cols)
                if (dAlly <= 3 && (dAlly < selfManh || (dAlly == selfManh && allySlotIds[a] < obs.selfSlotId))) {
                    crowdAdjust -= 380
                    break
                }
            }
        }

        return combatValue + boxValue + crowdAdjust - dist * 145
    }

    private fun scoreComboSimHazard(
        obs: BattleObservationView,
        base: BotHazardModel,
        sim: BotHazardModel,
        primaryBombIdx: Int,
        secondaryBombIdx: Int,
        frontCell: Int,
        dist: Int,
        relExplodeMs: Int,
        hitPin: Boolean,
        crossedWire: Boolean,
        separatedByBarrier: Boolean,
        selfRow: Int,
        selfCol: Int,
        stepMs: Int,
        farmNeed: Float,
        baseGoalCell: Int,
        baseGoalArriveMs: Int,
        distToEnemy: IntArray,
        rawItemValue: IntArray,
        directItemValue: IntArray,
        enemyCells: IntArray,
        enemyTrapped: BooleanArray,
        enemyReachAfterBuf: IntArray,
        enemyCount: Int,
        allyCells: IntArray,
        allySlotIds: IntArray,
        allyTrapped: BooleanArray,
        allyCount: Int,
        untrappedAllyCount: Int,
        allyCrowdPenalty: IntArray,
        bombKillTrapScore: Int,
        bombCornerScore: Int,
        bombCompressPerCell: Int,
        bombDirectHitScore: Int,
        bombChainSurpriseScore: Int,
        bombBoxBaseScore: Int,
    ): Int {
        val cols = sim.cols
        val cellCount = sim.cellCount
        val selfCell = selfRow * cols + selfCol

        var pinInstantKills = 0
        var pinDirectSnipes = 0
        var pinChainHits = 0
        var killTraps = 0
        var cornerTraps = 0
        var compressCells = 0
        var directHits = 0
        var chainSurprises = 0

        for (e in 0 until enemyCount) {
            if (enemyTrapped[e]) continue
            val eCell = enemyCells[e]
            val after = enemyReachAfterBuf[e]
            val before = enemyReachBefore[e]
            val delta = (before - after).coerceAtLeast(0)
            compressCells += delta

            val hitPrimary = sim.isCellHitByBomb(eCell, primaryBombIdx)
            val hitSecondary = secondaryBombIdx >= 0 && sim.isCellHitByBomb(eCell, secondaryBombIdx)
            val direct = hitPrimary || hitSecondary
            val accelExisting = hasAcceleratedHit(base, sim, eCell, minAdvanceMs = 250)

            if (hitPin && relExplodeMs <= 680) {
                if ((direct || accelExisting) && after == 0) {
                    pinInstantKills++
                } else if (hitSecondary) {
                    pinChainHits++
                } else if (hitPrimary) {
                    pinDirectSnipes++
                } else if (accelExisting) {
                    pinChainHits++
                }
            } else {
                if (before > 0 && after == 0) {
                    killTraps++
                } else if (delta > 0 && after <= 3) {
                    cornerTraps++
                }
                if (direct) directHits++
                if (accelExisting) chainSurprises++
            }
        }

        var newBoxesDestroyed = 0
        var chippedBoxes = 0
        for (c in 0 until cellCount) {
            if (sim.terrain[c] == BotHazardModel.TERRAIN_BOX) {
                if (sim.boxDestroyMs[c] < base.boxDestroyMs[c]) {
                    newBoxesDestroyed++
                } else if (sim.simBoxHp[c] < base.simBoxHp[c]) {
                    chippedBoxes++
                }
            }
        }

        val combatValue = pinInstantKills * 2_900 +
            pinDirectSnipes * 2_100 +
            pinChainHits * 2_450 +
            killTraps * bombKillTrapScore +
            cornerTraps * bombCornerScore +
            compressCells * bombCompressPerCell +
            directHits * (if (crossedWire) bombDirectHitScore + 220 else bombDirectHitScore) +
            chainSurprises * bombChainSurpriseScore

        val crossWireBreakout = crossedWire && separatedByBarrier && (newBoxesDestroyed > 0 || chippedBoxes > 0)
        if (combatValue <= 0 && !crossWireBreakout) return Int.MIN_VALUE

        val boxHalfUnits = newBoxesDestroyed * 2 + chippedBoxes
        val boxValue = ((boxHalfUnits * bombBoxBaseScore * (0.65f + 0.75f * farmNeed)) / 2f).toInt() +
            (if (crossWireBreakout) 300 else 0)

        if (combatValue < 850) {
            if (burnsProtectedGroundItem(obs, base, sim, cols, selfRow, selfCol, obs.selfBombPower, separatedByBarrier, rawItemValue, distToEnemy)) {
                return Int.MIN_VALUE
            }
            val deferNearItem = baseGoalCell >= 0 && baseGoalCell != selfCell &&
                directItemValue[baseGoalCell] >= 2_000 &&
                baseGoalArriveMs <= stepMs * 2 &&
                combatValue < 600
            if (deferNearItem) return Int.MIN_VALUE
        }

        var crowdAdjust = 0
        if (untrappedAllyCount > 0) {
            if (allyCrowdPenalty[frontCell] >= 750 && pinInstantKills == 0 && pinChainHits == 0 && killTraps == 0) {
                return Int.MIN_VALUE
            }
            crowdAdjust -= allyCrowdPenalty[frontCell]
            val rf = frontCell / cols
            val cf = frontCell % cols
            val selfManh = abs(rf - selfRow) + abs(cf - selfCol)
            for (a in 0 until allyCount) {
                if (allyTrapped[a]) continue
                val ac = allyCells[a]
                val dAlly = abs(rf - ac / cols) + abs(cf - ac % cols)
                if (dAlly <= 3 && (dAlly < selfManh || (dAlly == selfManh && allySlotIds[a] < obs.selfSlotId))) {
                    crowdAdjust -= 380
                    break
                }
            }
        }

        return combatValue + boxValue + crowdAdjust - dist * 140
    }

    private fun runSafeApproachBfs(
        hazard: BotHazardModel,
        selfCell: Int,
        selfPosX: Int,
        selfPosY: Int,
        speedLevel: Int,
        stepMs: Int,
        canPassBox: Boolean,
        invulnEndMs: Int,
        maxSteps: Int,
        blockMask: Int,
        avoidObstacles: Boolean,
    ): Int {
        val rows = hazard.rows
        val cols = hazard.cols
        val cellCount = hazard.cellCount
        approachDist.fill(-1, 0, cellCount)
        approachArriveMs.fill(BotHazardModel.INF_TIME, 0, cellCount)
        approachFirstDir.fill(-1, 0, cellCount)
        approachFirstWp.fill(-1, 0, cellCount)

        val selfR = selfCell / cols
        val selfC = selfCell % cols
        val centerX = BotHazardModel.cellCenterX(selfC)
        val centerY = BotHazardModel.cellCenterY(selfR)
        val selfAlignMs = BotHazardModel.pxToDurationMs(abs(selfPosX - centerX) + abs(selfPosY - centerY), speedLevel)
        val selfFirstUnsafe = hazard.firstCellUnsafeMs(selfCell, max(0, invulnEndMs), BotHazardModel.MAX_HORIZON_MS)
        if (selfFirstUnsafe <= selfAlignMs) return 0

        approachDist[selfCell] = 0
        approachArriveMs[selfCell] = 0
        var head = 0
        var tail = 0
        bfsQueue[tail++] = selfCell

        while (head < tail) {
            val cur = bfsQueue[head++]
            val d = approachDist[cur]
            if (d >= maxSteps) continue
            val curArr = if (cur == selfCell) selfAlignMs else approachArriveMs[cur]
            val curUnsafe = hazard.firstCellUnsafeMs(cur, max(curArr, invulnEndMs), BotHazardModel.MAX_HORIZON_MS)
            val r = cur / cols
            val c = cur % cols
            for (dir in 0 until 4) {
                if (cur == selfCell && (blockMask and (1 shl dir)) != 0) continue
                val exitMs = curArr + BotHazardModel.railExitHurtboxMs(dir, stepMs)
                if (exitMs >= curUnsafe) continue
                val nr = r + BotHazardModel.DIR_DR[dir]
                val nc = c + BotHazardModel.DIR_DC[dir]
                if (nr !in 0 until rows || nc !in 0 until cols) continue
                val nCell = nr * cols + nc
                if (approachDist[nCell] >= 0) continue
                if (!canStepBetweenCells(hazard, r, c, nr, nc, dir)) continue
                if (!hazard.isPassableAt(nCell, curArr, canPassBox, avoidObstacles = avoidObstacles)) continue
                val enterMs = curArr + BotHazardModel.railEnterHurtboxMs(dir, stepMs)
                val nextArr = curArr + stepMs
                if (!hazard.isCellSafeMsRange(nCell, max(enterMs, invulnEndMs), nextArr + 60)) continue

                approachDist[nCell] = d + 1
                approachArriveMs[nCell] = nextArr
                approachFirstDir[nCell] = if (cur == selfCell) dir else approachFirstDir[cur]
                approachFirstWp[nCell] = if (cur == selfCell) nCell else approachFirstWp[cur]
                bfsQueue[tail++] = nCell
            }
        }
        return tail
    }

    private fun estimateTouchTravelInStandCellMs(
        posX: Int,
        posY: Int,
        standR: Int,
        standC: Int,
        kickDir: Int,
        speedLevel: Int,
    ): Int {
        val cx = BotHazardModel.cellCenterX(standC)
        val cy = BotHazardModel.cellCenterY(standR)
        val distPx = when (kickDir) {
            0 -> (posX - cx).coerceAtLeast(0)
            2 -> (cx - posX).coerceAtLeast(0)
            1 -> (posY - cy).coerceAtLeast(0)
            3 -> (cy - posY).coerceAtLeast(0)
            else -> abs(posX - cx) + abs(posY - cy)
        }
        return BotHazardModel.pxToDurationMs(distPx, speedLevel)
    }

    private fun areAlliesSafeFromChange(
        base: BotHazardModel,
        sim: BotHazardModel,
        navigator: BotSippNavigator,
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
            val newlyExposed = (!base.isCellUnsafeEver(aCell) && sim.isCellUnsafeEver(aCell)) ||
                hasAcceleratedHit(base, sim, aCell, minAdvanceMs = 1) ||
                ((ax > 0 || ay > 0) && !base.isHitboxUnsafeEver(ax, ay) && sim.isHitboxUnsafeEver(ax, ay))
            if (!newlyExposed) continue
            if (allyTrapped[a]) return false
            val allyOk = navigator.searchTacticalOrEscape(
                hazard = sim,
                startCell = aCell,
                startMs = 0,
                startPosX = ax,
                startPosY = ay,
                startRemSubPx = 0L,
                speedLevel = 5,
                minEvalMs = sim.latestEventMs.coerceAtLeast(500),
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

    private fun hasAcceleratedHit(
        base: BotHazardModel,
        sim: BotHazardModel,
        cell: Int,
        minAdvanceMs: Int,
    ): Boolean {
        if (cell !in 0 until sim.cellCount) return false
        val simFirst = sim.firstCellUnsafeMs(cell, 0, BotHazardModel.MAX_HORIZON_MS)
        if (simFirst == BotHazardModel.INF_TIME) return false
        val baseFirst = base.firstCellUnsafeMs(cell, 0, BotHazardModel.MAX_HORIZON_MS)
        return simFirst + minAdvanceMs <= baseFirst
    }

    private fun burnsProtectedGroundItem(
        obs: BattleObservationView,
        base: BotHazardModel,
        sim: BotHazardModel,
        cols: Int,
        selfRow: Int,
        selfCol: Int,
        power: Int,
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
            val newlyBurned = (!base.isCellUnsafeEver(cell) && sim.isCellUnsafeEver(cell)) ||
                hasAcceleratedHit(base, sim, cell, minAdvanceMs = 200)
            if (!newlyBurned) continue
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

    private fun canStepBetweenCells(
        hazard: BotHazardModel,
        fromR: Int,
        fromC: Int,
        toR: Int,
        toC: Int,
        dirIdx: Int,
    ): Boolean {
        val cols = hazard.cols
        val fMask = hazard.moveMask[fromR * cols + fromC].toInt() and TileDirMask.ALL
        if (!TileDirMask.allowsExit(fMask, dirIdx)) return false
        val tMask = hazard.moveMask[toR * cols + toC].toInt() and TileDirMask.ALL
        return TileDirMask.allowsEnter(tMask, dirIdx)
    }

    private fun hasSafeOrthogonalNeighbor(
        hazard: BotHazardModel,
        rf: Int,
        cf: Int,
        kickDir: Int,
    ): Boolean {
        val rows = hazard.rows
        val cols = hazard.cols
        val p1 = (kickDir + 1) and 3
        val p2 = (kickDir + 3) and 3
        for (attempt in 0..1) {
            val p = if (attempt == 0) p1 else p2
            val nr = rf + BotHazardModel.DIR_DR[p]
            val nc = cf + BotHazardModel.DIR_DC[p]
            if (nr !in 0 until rows || nc !in 0 until cols) continue
            val nCell = nr * cols + nc
            if (hazard.terrain[nCell] == BotHazardModel.TERRAIN_EMPTY &&
                !hazard.isCellUnsafeEver(nCell) &&
                canStepBetweenCells(hazard, rf, cf, nr, nc, p)
            ) {
                return true
            }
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

    private fun scaleBonusForAllies(
        baseBonus: Int,
        r: Int,
        c: Int,
        selfRow: Int,
        selfCol: Int,
        selfSlot: Int,
        cols: Int,
        allyCells: IntArray,
        allySlotIds: IntArray,
        allyTrapped: BooleanArray,
        allyCount: Int,
        untrappedAllyCount: Int,
    ): Int {
        if (untrappedAllyCount <= 0) return baseBonus
        val selfManh = abs(r - selfRow) + abs(c - selfCol)
        for (a in 0 until allyCount) {
            if (allyTrapped[a]) continue
            val ac = allyCells[a]
            val dAlly = abs(r - ac / cols) + abs(c - ac % cols)
            if (dAlly == 0) return 0
            if (dAlly < selfManh || (dAlly == selfManh && allySlotIds[a] < selfSlot)) {
                return 0
            }
        }
        return baseBonus
    }

    private fun isClaimedByCloserOrSeniorAlly(
        targetR: Int,
        targetC: Int,
        selfRow: Int,
        selfCol: Int,
        selfSlot: Int,
        cols: Int,
        allyCells: IntArray,
        allySlotIds: IntArray,
        allyTrapped: BooleanArray,
        allyCount: Int,
    ): Boolean {
        val selfManh = abs(targetR - selfRow) + abs(targetC - selfCol)
        for (a in 0 until allyCount) {
            if (allyTrapped[a]) continue
            val ac = allyCells[a]
            val dAlly = abs(targetR - ac / cols) + abs(targetC - ac % cols)
            if (dAlly == 0) return true
            if (dAlly <= 5 && (dAlly < selfManh || (dAlly == selfManh && allySlotIds[a] < selfSlot))) {
                return true
            }
        }
        return false
    }

    private fun hasOccupiedAllyAt(
        cell: Int,
        allyCells: IntArray,
        allyTrapped: BooleanArray,
        allyCount: Int,
    ): Boolean {
        for (a in 0 until allyCount) {
            if (!allyTrapped[a] && allyCells[a] == cell) return true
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

    private fun computeWalkCost(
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
        private const val MAX_EMERGENCY_APPROACH_STEPS = 3
        private const val MAX_ACTIVE_KICK_APPROACH_STEPS = 4
        private const val MAX_COMBO_APPROACH_STEPS = 4
        private const val MAX_DODGE_VERIFY_TICKS = 26
        private const val KICK_TOUCH_STEP_MS = 30

        internal const val MIN_ACTIVE_KICK_SCORE = 320
        internal const val HIGH_PRIORITY_KICK_SCORE = 1_350
        private const val IN_PROGRESS_COMBO_SCORE = 12_000
        private const val PIN_CHAIN_COMBO_SYNERGY_BONUS = 240

        private const val COMBO_MAX_DURATION_MS = 4_500L
        private const val POST_KICK_DODGE_TTL_MS = 1_600L
        private const val KICK_FIELD_STEP_DECAY = 110
        private const val INF_WALK_COST = 1_000

        private const val ACTION_NONE = 0
        private const val ACTION_KICK_EXISTING = 1
        private const val ACTION_START_COMBO = 2

        private fun axisDeltaSigned(pos: Int, minBound: Int, maxBound: Int): Int = when {
            pos < minBound -> minBound - pos
            pos > maxBound -> maxBound - pos
            else -> 0
        }

        private fun axisDeltaAbs(pos: Int, minBound: Int, maxBound: Int): Int = when {
            pos < minBound -> minBound - pos
            pos > maxBound -> pos - maxBound
            else -> 0
        }
    }
}
