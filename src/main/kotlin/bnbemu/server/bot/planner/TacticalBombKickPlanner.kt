package bnbemu.server.bot.planner

import bnbemu.server.bot.BattleObservationView
import bnbemu.server.bot.model.BotHazardModel
import bnbemu.server.bot.nav.BotSippNavigator
import kotlin.math.abs
import kotlin.math.max

/**
 * 零堆分配踢泡战术规划器（按 `obs.selfCanKick && !obs.selfIsRiding` 全图能力驱动，无地图白名单）：
 * - **阶段一（已启用）**：绝境保命破例踢泡（[planEmergencyEscapeKick]）——当常规 SIPP 寻路、绝境弹簧鞋与紧急推箱均无解时，
 *   扫描 `0..3` 步安全可达站位紧邻的可踢静止水泡，经 [BotHazardModel] 反事实踢泡轨迹推演验证不误伤队友且能打通永久安全逃生路后，
 *   显式产出 `MacroPlan.Mode.KICK_BOMB` 破例踢走封门/威胁水泡求生；
 * - **阶段三（扩展入口预留）**：主动战术踢泡（[planActiveTacticalKick]）——受 `TacticalParams.enableActiveBombKick` 开关门控（默认 `false`）。
 */
internal class TacticalBombKickPlanner {

    private var bufCells = 0
    private var approachDist = IntArray(0)
    private var approachArriveMs = IntArray(0)
    private var approachFirstDir = IntArray(0)
    private var approachFirstWp = IntArray(0)
    private var bfsQueue = IntArray(0)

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

    fun reset() {
        clearOutput()
    }

    private fun clearOutput() {
        outFirstDir = -1
        outFirstWaypointCell = -1
        outStandCell = -1
        outTargetBombId = -1
        outKickDirIdx = -1
        outScore = Int.MIN_VALUE
    }

    private fun ensureBuffers(cellCount: Int) {
        if (bufCells >= cellCount) return
        bufCells = cellCount
        approachDist = IntArray(cellCount)
        approachArriveMs = IntArray(cellCount)
        approachFirstDir = IntArray(cellCount)
        approachFirstWp = IntArray(cellCount)
        bfsQueue = IntArray(cellCount)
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
        val rows = hazard.rows
        val cols = hazard.cols
        val cellCount = hazard.cellCount
        if (selfCell !in 0 until cellCount) return false
        ensureBuffers(cellCount)

        // 1) 在基础 hazard 上搜索 0..MAX_EMERGENCY_APPROACH_STEPS 步内可在起火前安全抵达的踢泡站位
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
        if (selfFirstUnsafe <= selfAlignMs) return false

        approachDist[selfCell] = 0
        approachArriveMs[selfCell] = 0
        var head = 0
        var tail = 0
        bfsQueue[tail++] = selfCell

        while (head < tail) {
            val cur = bfsQueue[head++]
            val d = approachDist[cur]
            if (d >= MAX_EMERGENCY_APPROACH_STEPS) continue
            val curArr = if (cur == selfCell) selfAlignMs else approachArriveMs[cur]
            val curUnsafe = hazard.firstCellUnsafeMs(cur, max(curArr, invulnEndMs), BotHazardModel.MAX_HORIZON_MS)
            val r = cur / cols
            val c = cur % cols
            for (dir in 0 until 4) {
                val exitMs = curArr + BotHazardModel.railExitHurtboxMs(dir, stepMs)
                if (exitMs >= curUnsafe) continue
                val nr = r + BotHazardModel.DIR_DR[dir]
                val nc = c + BotHazardModel.DIR_DC[dir]
                if (nr !in 0 until rows || nc !in 0 until cols) continue
                val nCell = nr * cols + nc
                if (approachDist[nCell] >= 0) continue
                if (!hazard.isPassableAt(nCell, curArr, canPassBox, avoidObstacles = false)) continue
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
                // 在踢飞生效前站位格不能先被炸到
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

                // 1) 不得因踢走水泡将原本安全的队友送入无解绝境
                var hurtsAlly = false
                for (a in 0 until allyCount) {
                    val aCell = allyCells[a]
                    val ax = allyPosX[a]
                    val ay = allyPosY[a]
                    val newlyExposed = (!hazard.isCellUnsafeEver(aCell) && simHazard.isCellUnsafeEver(aCell)) ||
                        ((ax > 0 || ay > 0) && !hazard.isHitboxUnsafeEver(ax, ay) && simHazard.isHitboxUnsafeEver(ax, ay))
                    if (!newlyExposed) continue
                    if (allyTrapped[a]) {
                        hurtsAlly = true
                        break
                    }
                    val allyOk = navigator.searchTacticalOrEscape(
                        hazard = simHazard,
                        startCell = aCell,
                        startMs = 0,
                        startPosX = ax,
                        startPosY = ay,
                        startRemSubPx = 0L,
                        speedLevel = 5,
                        minEvalMs = simHazard.latestEventMs,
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
                    if (!allyOk) {
                        hurtsAlly = true
                        break
                    }
                }
                if (hurtsAlly) continue

                // 2) 校验踢走水泡后，自身在踢泡完成时刻 (totalKickExecuteMs) 从 standCell 出发拥有通往永久安全区的路径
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
     * 阶段三主动战术踢泡预留入口（全图按 `obs.selfCanKick && !obs.selfIsRiding` 触发，当前阶段默认关闭）。
     */
    @Suppress("UNUSED_PARAMETER")
    fun planActiveTacticalKick(
        obs: BattleObservationView,
        enableActiveBombKick: Boolean,
        hazard: BotHazardModel,
        simHazard: BotHazardModel,
        navigator: BotSippNavigator,
        selfCell: Int,
    ): Boolean {
        clearOutput()
        if (!enableActiveBombKick || !obs.selfCanKick || obs.selfIsRiding) return false
        return false
    }

    companion object {
        private const val MAX_EMERGENCY_APPROACH_STEPS = 3
    }
}
