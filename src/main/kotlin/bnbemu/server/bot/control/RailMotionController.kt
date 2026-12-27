package bnbemu.server.bot.control

import bnbemu.server.bot.model.BotHazardModel
import bnbemu.server.bot.nav.BotSippNavigator
import bnbemu.server.sim.SimConfig
import bnbemu.server.sim.SimKinematicCursor
import kotlin.math.abs
import kotlin.math.max

/**
 * 30Hz 格心轨道运动控制器（每帧必跑，零堆分配）。
 *
 * 核心职责：
 * 1. **格心轨道不变量（Center-Rail Invariant）**：在常规移动切换轴向时，自动先沿原轴收敛到当前格心轨道
 *    （横移锁 `posY = 40r + 39`，纵移锁 `posX = 40c`）再转向目标轴，从源头杜绝角色在开阔走廊因越过逻辑格中线
 *    （`posY = 40r + 58`）过早横转而滑入 `posY ∈ [40r+50, 40r+58]` 垂直假安全带；
 * 2. **跨节流帧自动推进航点**：在两次重规划之间（60ms 节流窗内），一旦当前帧精确踩上 `firstWaypointCell` 格心，
 *    当帧无缝衔接到 `secondWaypointCell`，消除节流过冲；
 * 3. **精确推箱对正与亚格碰触框追踪**：推箱前强制归位 `(40c, 40r + 39)` 避免被 `tryAlignOrNudge` 拐角弹开；
 *    救人/补刀时精确收敛入 `[rectMinX..rectMaxX] × [rectMinY..rectMaxY]`（支持同格与隔格边缘 `32px` 探身碰触）。
 */
internal class RailMotionController {

    private val cursor = SimKinematicCursor()

    fun track(
        plan: MacroPlan,
        hazard: BotHazardModel,
        selfCell: Int,
        selfPosX: Int,
        selfPosY: Int,
        selfRemSubPx: Long,
        speedLevel: Int,
        canPassBox: Boolean,
        invulnEndMs: Int,
        forbidKick: Boolean = false,
        selfSlotId: Int = -1,
        allowedKickBombId: Int = -1,
        allowedKickDirIdx: Int = -1,
        selfPendingKickBombId: Int = -1,
    ): Int {
        return when (plan.mode) {
            MacroPlan.Mode.IDLE -> -1
            MacroPlan.Mode.PUSH_BOX -> trackPushBox(
                plan, hazard, selfCell, selfPosX, selfPosY, selfRemSubPx, speedLevel, canPassBox, invulnEndMs,
                forbidKick, selfSlotId, allowedKickBombId, allowedKickDirIdx,
            )
            MacroPlan.Mode.TOUCH_RECT -> trackTouchRect(
                plan, hazard, selfCell, selfPosX, selfPosY, selfRemSubPx, speedLevel, canPassBox, invulnEndMs,
                forbidKick, selfSlotId, allowedKickBombId, allowedKickDirIdx,
            )
            MacroPlan.Mode.RAIL_WAYPOINTS -> trackRailWaypoints(
                plan, hazard, selfCell, selfPosX, selfPosY, selfRemSubPx, speedLevel, canPassBox, invulnEndMs,
                forbidKick, selfSlotId, allowedKickBombId, allowedKickDirIdx,
            )
            MacroPlan.Mode.SELF_BLAST -> trackSelfBlast(
                plan, hazard, selfCell, selfPosX, selfPosY, selfRemSubPx, speedLevel, canPassBox, invulnEndMs,
                forbidKick, selfSlotId, allowedKickBombId, allowedKickDirIdx,
            )
            MacroPlan.Mode.KICK_BOMB -> trackKickBomb(
                plan, hazard, selfCell, selfPosX, selfPosY, selfRemSubPx, speedLevel, canPassBox, invulnEndMs,
                selfSlotId, selfPendingKickBombId,
            )
            MacroPlan.Mode.TANK_FIRE -> trackTankFire(
                plan, hazard, selfCell, selfPosX, selfPosY, selfRemSubPx, speedLevel, canPassBox, invulnEndMs,
            )
        }
    }

    private fun trackKickBomb(
        plan: MacroPlan,
        hazard: BotHazardModel,
        selfCell: Int,
        selfPosX: Int,
        selfPosY: Int,
        selfRemSubPx: Long,
        speedLevel: Int,
        canPassBox: Boolean,
        invulnEndMs: Int,
        selfSlotId: Int,
        selfPendingKickBombId: Int,
    ): Int {
        val targetBombId = plan.kickTargetBombId
        val kickDir = plan.kickDirIdx
        if (kickDir !in 0..3) return -1
        // 已成功锁存目标水泡的 90ms 待踢计时：立即停止继续推进，等待仿真刷出踢泡
        if (targetBombId >= 0 && selfPendingKickBombId == targetBombId) {
            return -1
        }
        val standCell = plan.kickStandCell
        if (standCell !in 0 until hazard.cellCount) return -1
        if (selfCell != standCell) {
            return trackRailWaypoints(
                plan = plan,
                hazard = hazard,
                selfCell = selfCell,
                selfPosX = selfPosX,
                selfPosY = selfPosY,
                selfRemSubPx = selfRemSubPx,
                speedLevel = speedLevel,
                canPassBox = canPassBox,
                invulnEndMs = invulnEndMs,
                forbidKick = true,
                selfSlotId = selfSlotId,
                allowedKickBombId = targetBombId,
                allowedKickDirIdx = kickDir,
            )
        }

        val cols = hazard.cols
        val sr = standCell / cols
        val sc = standCell % cols
        val cx = BotHazardModel.cellCenterX(sc)
        val cy = BotHazardModel.cellCenterY(sr)
        val stepTol = BotSippNavigator.maxStepPxForSpeed(speedLevel)
        val kickHoriz = BotHazardModel.DIR_DC[kickDir] != 0
        // 仅当沿 kickDir 直接推进会擦踢到相邻非目标水泡时，才先向格心轨道归齐（保留半身连招在 standCell 内的预偏置位姿）
        val needOrthAlign = wouldTriggerForbiddenKick(
            hazard, selfPosX, selfPosY, selfRemSubPx, kickDir, speedLevel, canPassBox,
            forbidKick = true, selfSlotId = selfSlotId, allowedKickBombId = targetBombId, allowedKickDirIdx = kickDir,
        )
        if (needOrthAlign && kickHoriz && !BotSippNavigator.isOnRowRail(selfPosY, cy, stepTol)) {
            val dirY = if (cy < selfPosY) 1 else 3
            if (canMakeSafeStep(
                    hazard, selfPosX, selfPosY, selfRemSubPx, dirY, speedLevel, canPassBox, invulnEndMs,
                    forbidKick = true, selfSlotId = selfSlotId, allowedKickBombId = targetBombId, allowedKickDirIdx = kickDir,
                )
            ) {
                return dirY
            }
        } else if (needOrthAlign && !kickHoriz && !BotSippNavigator.isOnColRail(selfPosX, cx, stepTol)) {
            val dirX = if (cx < selfPosX) 0 else 2
            if (canMakeSafeStep(
                    hazard, selfPosX, selfPosY, selfRemSubPx, dirX, speedLevel, canPassBox, invulnEndMs,
                    forbidKick = true, selfSlotId = selfSlotId, allowedKickBombId = targetBombId, allowedKickDirIdx = kickDir,
                )
            ) {
                return dirX
            }
        }
        return kickDir
    }

    private fun trackTankFire(
        plan: MacroPlan,
        hazard: BotHazardModel,
        selfCell: Int,
        selfPosX: Int,
        selfPosY: Int,
        selfRemSubPx: Long,
        speedLevel: Int,
        canPassBox: Boolean,
        invulnEndMs: Int,
    ): Int {
        val standCell = plan.tankFireStandCell
        if (standCell !in 0 until hazard.cellCount) return -1
        if (selfCell != standCell) {
            return trackRailWaypoints(
                plan = plan,
                hazard = hazard,
                selfCell = selfCell,
                selfPosX = selfPosX,
                selfPosY = selfPosY,
                selfRemSubPx = selfRemSubPx,
                speedLevel = speedLevel,
                canPassBox = canPassBox,
                invulnEndMs = invulnEndMs,
            )
        }
        if (plan.tankUseSubCellRect) {
            val inX = selfPosX in plan.tankRectMinX..plan.tankRectMaxX
            val inY = selfPosY in plan.tankRectMinY..plan.tankRectMaxY
            if (!inX || !inY) {
                val dx = axisDelta(selfPosX, plan.tankRectMinX, plan.tankRectMaxX)
                val dy = axisDelta(selfPosY, plan.tankRectMinY, plan.tankRectMaxY)
                val dirX = if (dx < 0) 0 else if (dx > 0) 2 else -1
                val dirY = if (dy < 0) 1 else if (dy > 0) 3 else -1
                val firstDir = if (abs(dx) >= abs(dy)) dirX else dirY
                val secondDir = if (abs(dx) >= abs(dy)) dirY else dirX
                if (firstDir in 0..3 && canStepSafelyTowardBounds(
                        hazard, selfPosX, selfPosY, selfRemSubPx, firstDir, speedLevel, canPassBox, invulnEndMs,
                        plan.tankRectMinX, plan.tankRectMaxX, plan.tankRectMinY, plan.tankRectMaxY,
                        forbidKick = false, selfSlotId = -1, allowedKickBombId = -1, allowedKickDirIdx = -1,
                    )
                ) {
                    return firstDir
                }
                if (secondDir in 0..3 && canStepSafelyTowardBounds(
                        hazard, selfPosX, selfPosY, selfRemSubPx, secondDir, speedLevel, canPassBox, invulnEndMs,
                        plan.tankRectMinX, plan.tankRectMaxX, plan.tankRectMinY, plan.tankRectMaxY,
                        forbidKick = false, selfSlotId = -1, allowedKickBombId = -1, allowedKickDirIdx = -1,
                    )
                ) {
                    return secondDir
                }
            }
        }
        return -1
    }

    private fun trackSelfBlast(
        plan: MacroPlan,
        hazard: BotHazardModel,
        selfCell: Int,
        selfPosX: Int,
        selfPosY: Int,
        selfRemSubPx: Long,
        speedLevel: Int,
        canPassBox: Boolean,
        invulnEndMs: Int,
        forbidKick: Boolean,
        selfSlotId: Int,
        allowedKickBombId: Int,
        allowedKickDirIdx: Int,
    ): Int {
        val standCell = plan.blastStandCell
        if (standCell !in 0 until hazard.cellCount) return -1
        if (selfCell == standCell) {
            // 站在目标吃火格内：尽量向格心收敛，确保 32×15 脚底框稳稳落在水柱覆盖区内（>= 320 px²）
            val cols = hazard.cols
            val sr = standCell / cols
            val sc = standCell % cols
            val cx = BotHazardModel.cellCenterX(sc)
            val cy = BotHazardModel.cellCenterY(sr)
            val dx = cx - selfPosX
            val dy = cy - selfPosY
            if (abs(dx) <= 2 && abs(dy) <= 2) return -1
            val primaryDir = if (abs(dx) >= abs(dy)) {
                if (dx < 0) 0 else 2
            } else {
                if (dy < 0) 1 else 3
            }
            if (wouldTriggerForbiddenKick(
                    hazard, selfPosX, selfPosY, selfRemSubPx, primaryDir, speedLevel, canPassBox,
                    forbidKick, selfSlotId, allowedKickBombId, allowedKickDirIdx,
                )
            ) {
                return -1
            }
            cursor.set(selfPosX, selfPosY, selfRemSubPx)
            hazard.stepKinematics(cursor, BotHazardModel.DIR_ENUMS[primaryDir], speedLevel, 30L, 0, canPassBox)
            if (cursor.moved &&
                SimConfig.pixelToGridRow(cursor.posY, hazard.rows) == sr &&
                SimConfig.pixelToGridCol(cursor.posX, cols) == sc &&
                abs(cursor.posX - cx) + abs(cursor.posY - cy) < abs(dx) + abs(dy)
            ) {
                return primaryDir
            }
            return -1
        }
        return trackRailWaypoints(
            plan, hazard, selfCell, selfPosX, selfPosY, selfRemSubPx, speedLevel, canPassBox, invulnEndMs,
            forbidKick, selfSlotId, allowedKickBombId, allowedKickDirIdx,
        )
    }

    private fun trackPushBox(
        plan: MacroPlan,
        hazard: BotHazardModel,
        selfCell: Int,
        selfPosX: Int,
        selfPosY: Int,
        selfRemSubPx: Long,
        speedLevel: Int,
        canPassBox: Boolean,
        invulnEndMs: Int,
        forbidKick: Boolean,
        selfSlotId: Int,
        allowedKickBombId: Int,
        allowedKickDirIdx: Int,
    ): Int {
        val standCell = plan.pushStandCell
        if (standCell !in 0 until hazard.cellCount) return -1
        val cols = hazard.cols
        if (selfCell == standCell) {
            val sr = standCell / cols
            val sc = standCell % cols
            val cx = BotHazardModel.cellCenterX(sc)
            val cy = BotHazardModel.cellCenterY(sr)
            val pushHoriz = BotHazardModel.DIR_DC.getOrElse(plan.pushDirIdx) { 0 } != 0
            if (pushHoriz && selfPosY != cy) {
                val dirY = if (cy < selfPosY) 1 else 3
                if (!wouldTriggerForbiddenKick(
                        hazard, selfPosX, selfPosY, selfRemSubPx, dirY, speedLevel, canPassBox,
                        forbidKick, selfSlotId, allowedKickBombId, allowedKickDirIdx,
                    )
                ) {
                    cursor.set(selfPosX, selfPosY, selfRemSubPx)
                    hazard.stepKinematics(cursor, BotHazardModel.DIR_ENUMS[dirY], speedLevel, 30L, 0, canPassBox)
                    // 只要该步能拉近与格心 cy 的距离且安全，就继续归心（直至 0px 或最小离散残差）
                    if (cursor.moved && abs(cursor.posY - cy) < abs(selfPosY - cy) &&
                        (invulnEndMs > 100 || !hazard.isHitboxUnsafeMsRange(cursor.posX, cursor.posY, max(0, invulnEndMs), 100))
                    ) {
                        return dirY
                    }
                }
            } else if (!pushHoriz && selfPosX != cx) {
                val dirX = if (cx < selfPosX) 0 else 2
                if (!wouldTriggerForbiddenKick(
                        hazard, selfPosX, selfPosY, selfRemSubPx, dirX, speedLevel, canPassBox,
                        forbidKick, selfSlotId, allowedKickBombId, allowedKickDirIdx,
                    )
                ) {
                    cursor.set(selfPosX, selfPosY, selfRemSubPx)
                    hazard.stepKinematics(cursor, BotHazardModel.DIR_ENUMS[dirX], speedLevel, 30L, 0, canPassBox)
                    if (cursor.moved && abs(cursor.posX - cx) < abs(selfPosX - cx) &&
                        (invulnEndMs > 100 || !hazard.isHitboxUnsafeMsRange(cursor.posX, cursor.posY, max(0, invulnEndMs), 100))
                    ) {
                        return dirX
                    }
                }
            }
            return plan.pushDirIdx
        }
        return trackRailWaypoints(
            plan, hazard, selfCell, selfPosX, selfPosY, selfRemSubPx, speedLevel, canPassBox, invulnEndMs,
            forbidKick, selfSlotId, allowedKickBombId, allowedKickDirIdx,
        )
    }

    private fun trackTouchRect(
        plan: MacroPlan,
        hazard: BotHazardModel,
        selfCell: Int,
        selfPosX: Int,
        selfPosY: Int,
        selfRemSubPx: Long,
        speedLevel: Int,
        canPassBox: Boolean,
        invulnEndMs: Int,
        forbidKick: Boolean,
        selfSlotId: Int,
        allowedKickBombId: Int,
        allowedKickDirIdx: Int,
    ): Int {
        val inRectX = selfPosX in plan.rectMinX..plan.rectMaxX
        val inRectY = selfPosY in plan.rectMinY..plan.rectMaxY
        val hasTouchTarget = plan.touchTargetX >= 0 && plan.touchTargetY >= 0
        val areaReached = !hasTouchTarget ||
            SimConfig.isBubbleTouchOverlap(selfPosX, selfPosY, plan.touchTargetX, plan.touchTargetY)
        if (inRectX && inRectY && areaReached) return -1

        val cols = hazard.cols
        val selfR = selfCell / cols
        val selfC = selfCell % cols
        val appCell = plan.approachCell
        if (appCell in 0 until hazard.cellCount && appCell != selfCell) {
            val ar = appCell / cols
            val ac = appCell % cols
            val wp = plan.firstWaypointCell
            if (abs(ar - selfR) + abs(ac - selfC) > 1 || (wp >= 0 && wp != selfCell && wp != appCell)) {
                return trackRailWaypoints(
                    plan, hazard, selfCell, selfPosX, selfPosY, selfRemSubPx, speedLevel, canPassBox, invulnEndMs,
                    forbidKick, selfSlotId, allowedKickBombId, allowedKickDirIdx,
                )
            }
        }

        val targetMinX: Int
        val targetMaxX: Int
        val targetMinY: Int
        val targetMaxY: Int
        if (inRectX && inRectY && !areaReached) {
            // 已进入外包矩形但处于四角（overlapW * overlapH < 400）：继续向受困目标真实像素收敛直至面积达标
            val aimX = plan.touchTargetX.coerceIn(plan.rectMinX, plan.rectMaxX)
            val aimY = plan.touchTargetY.coerceIn(plan.rectMinY, plan.rectMaxY)
            targetMinX = aimX
            targetMaxX = aimX
            targetMinY = aimY
            targetMaxY = aimY
        } else {
            targetMinX = plan.rectMinX
            targetMaxX = plan.rectMaxX
            targetMinY = plan.rectMinY
            targetMaxY = plan.rectMaxY
        }

        val dx = axisDelta(selfPosX, targetMinX, targetMaxX)
        val dy = axisDelta(selfPosY, targetMinY, targetMaxY)
        val dirX = if (dx < 0) 0 else if (dx > 0) 2 else -1
        val dirY = if (dy < 0) 1 else if (dy > 0) 3 else -1

        val firstDir: Int
        val secondDir: Int
        if (abs(dx) >= abs(dy)) {
            firstDir = dirX
            secondDir = dirY
        } else {
            firstDir = dirY
            secondDir = dirX
        }

        val gainFirst = if (firstDir in 0..3) {
            safeStepGainTowardBounds(
                hazard, selfPosX, selfPosY, selfRemSubPx, firstDir, speedLevel, canPassBox, invulnEndMs,
                targetMinX, targetMaxX, targetMinY, targetMaxY,
                forbidKick, selfSlotId, allowedKickBombId, allowedKickDirIdx,
            )
        } else {
            0
        }
        val gainSecond = if (secondDir in 0..3) {
            safeStepGainTowardBounds(
                hazard, selfPosX, selfPosY, selfRemSubPx, secondDir, speedLevel, canPassBox, invulnEndMs,
                targetMinX, targetMaxX, targetMinY, targetMaxY,
                forbidKick, selfSlotId, allowedKickBombId, allowedKickDirIdx,
            )
        } else {
            0
        }
        if (gainFirst > 0 && gainFirst >= gainSecond) {
            return firstDir
        }
        if (gainSecond > 0) {
            return secondDir
        }

        // 若主轴被转角阻挡，先向当前格格心微调脱离卡角
        val cx = BotHazardModel.cellCenterX(selfC)
        val cy = BotHazardModel.cellCenterY(selfR)
        if (dx != 0 && dy == 0 && selfPosY != cy) {
            val alignYDir = if (cy < selfPosY) 1 else 3
            if (canMakeSafeStep(
                    hazard, selfPosX, selfPosY, selfRemSubPx, alignYDir, speedLevel, canPassBox, invulnEndMs,
                    forbidKick, selfSlotId, allowedKickBombId, allowedKickDirIdx,
                )
            ) {
                return alignYDir
            }
        } else if (dy != 0 && dx == 0 && selfPosX != cx) {
            val alignXDir = if (cx < selfPosX) 0 else 2
            if (canMakeSafeStep(
                    hazard, selfPosX, selfPosY, selfRemSubPx, alignXDir, speedLevel, canPassBox, invulnEndMs,
                    forbidKick, selfSlotId, allowedKickBombId, allowedKickDirIdx,
                )
            ) {
                return alignXDir
            }
        }
        return -1
    }

    private fun trackRailWaypoints(
        plan: MacroPlan,
        hazard: BotHazardModel,
        selfCell: Int,
        selfPosX: Int,
        selfPosY: Int,
        selfRemSubPx: Long,
        speedLevel: Int,
        canPassBox: Boolean,
        invulnEndMs: Int,
        forbidKick: Boolean = false,
        selfSlotId: Int = -1,
        allowedKickBombId: Int = -1,
        allowedKickDirIdx: Int = -1,
    ): Int {
        val cols = hazard.cols
        val stepTol = BotSippNavigator.maxStepPxForSpeed(speedLevel)
        val jitterTol = (speedLevel.coerceIn(1, 16) * 45 + 29) / 30
        var wp = plan.firstWaypointCell
        if (wp in 0 until hazard.cellCount) {
            val wx = BotHazardModel.cellCenterX(wp % cols)
            val wy = BotHazardModel.cellCenterY(wp / cols)
            val onWpRail = BotSippNavigator.isOnColRail(selfPosX, wx, stepTol) &&
                BotSippNavigator.isOnRowRail(selfPosY, wy, stepTol)
            val earlyTurnBeforeBomb = !onWpRail && forbidKick && selfCell == wp &&
                abs(selfPosX - wx) <= jitterTol &&
                abs(selfPosY - wy) <= jitterTol &&
                wouldOvershootWaypointIntoKick(
                    hazard = hazard,
                    selfPosX = selfPosX,
                    selfPosY = selfPosY,
                    selfRemSubPx = selfRemSubPx,
                    wx = wx,
                    wy = wy,
                    stepTol = stepTol,
                    speedLevel = speedLevel,
                    canPassBox = canPassBox,
                    selfSlotId = selfSlotId,
                    allowedKickBombId = allowedKickBombId,
                    allowedKickDirIdx = allowedKickDirIdx,
                )
            if (onWpRail || earlyTurnBeforeBomb) {
                // 已进入第一航点轨道带（或贴近可踢水泡前 1 帧需提前刹停/换轴防过冲压线误踢）：立即衔接至第二航点
                plan.firstWaypointCell = plan.secondWaypointCell
                plan.secondWaypointCell = -1
                plan.preferredFirstDir = -1
                wp = plan.firstWaypointCell
            }
        }

        if (wp !in 0 until hazard.cellCount) {
            val pref = plan.preferredFirstDir
            if (pref in 0..3 && !wouldTriggerForbiddenKick(
                    hazard, selfPosX, selfPosY, selfRemSubPx, pref, speedLevel, canPassBox,
                    forbidKick, selfSlotId, allowedKickBombId, allowedKickDirIdx,
                )
            ) {
                return pref
            }
            return -1
        }

        val targetR = wp / cols
        val targetC = wp % cols
        val tx = BotHazardModel.cellCenterX(targetC)
        val ty = BotHazardModel.cellCenterY(targetR)
        val onCol = BotSippNavigator.isOnColRail(selfPosX, tx, stepTol)
        val onRow = BotSippNavigator.isOnRowRail(selfPosY, ty, stepTol)
        if (onCol && onRow) return -1

        val dx = if (onCol) 0 else tx - selfPosX
        val dy = if (onRow) 0 else ty - selfPosY

        // 若 SIPP 运动学桥接在紧急逃生下显式选定了“先冲出当前列/行再归心”的切角首步，且该步仍朝向目标推进，则尊重之
        val pref = plan.preferredFirstDir
        if (plan.isUrgentOrDanger && pref in 0..3) {
            val reducesDist = (pref == 0 && tx < selfPosX) || (pref == 2 && tx > selfPosX) ||
                (pref == 1 && ty < selfPosY) || (pref == 3 && ty > selfPosY)
            if (reducesDist &&
                canMakeSafeStep(
                    hazard, selfPosX, selfPosY, selfRemSubPx, pref, speedLevel, canPassBox, invulnEndMs,
                    forbidKick, selfSlotId, allowedKickBombId, allowedKickDirIdx,
                )
            ) {
                return pref
            }
        }

        val selfR = selfCell / cols
        val selfC = selfCell % cols
        val movingHorizontally = targetC != selfC && targetR == selfR
        val movingVertically = targetR != selfR && targetC == selfC
        val preferVerticalFirst = when {
            movingHorizontally -> true
            movingVertically -> false
            else -> abs(dy) <= abs(dx)
        }

        return steerAlongRailBands(
            hazard = hazard,
            selfPosX = selfPosX,
            selfPosY = selfPosY,
            selfRemSubPx = selfRemSubPx,
            tx = tx,
            ty = ty,
            dx = dx,
            dy = dy,
            speedLevel = speedLevel,
            canPassBox = canPassBox,
            invulnEndMs = invulnEndMs,
            preferVerticalFirst = preferVerticalFirst,
            forbidKick = forbidKick,
            selfSlotId = selfSlotId,
            allowedKickBombId = allowedKickBombId,
            allowedKickDirIdx = allowedKickDirIdx,
        )
    }

    private fun wouldOvershootWaypointIntoKick(
        hazard: BotHazardModel,
        selfPosX: Int,
        selfPosY: Int,
        selfRemSubPx: Long,
        wx: Int,
        wy: Int,
        stepTol: Int,
        speedLevel: Int,
        canPassBox: Boolean,
        selfSlotId: Int,
        allowedKickBombId: Int,
        allowedKickDirIdx: Int,
    ): Boolean {
        if (!BotSippNavigator.isOnColRail(selfPosX, wx, stepTol)) {
            val dirX = if (wx < selfPosX) 0 else 2
            if (wouldTriggerForbiddenKick(
                    hazard, selfPosX, selfPosY, selfRemSubPx, dirX, speedLevel, canPassBox,
                    forbidKick = true, selfSlotId = selfSlotId,
                    allowedKickBombId = allowedKickBombId, allowedKickDirIdx = allowedKickDirIdx,
                )
            ) {
                return true
            }
        }
        if (!BotSippNavigator.isOnRowRail(selfPosY, wy, stepTol)) {
            val dirY = if (wy < selfPosY) 1 else 3
            if (wouldTriggerForbiddenKick(
                    hazard, selfPosX, selfPosY, selfRemSubPx, dirY, speedLevel, canPassBox,
                    forbidKick = true, selfSlotId = selfSlotId,
                    allowedKickBombId = allowedKickBombId, allowedKickDirIdx = allowedKickDirIdx,
                )
            ) {
                return true
            }
        }
        return false
    }

    private fun steerAlongRailBands(
        hazard: BotHazardModel,
        selfPosX: Int,
        selfPosY: Int,
        selfRemSubPx: Long,
        tx: Int,
        ty: Int,
        dx: Int,
        dy: Int,
        speedLevel: Int,
        canPassBox: Boolean,
        invulnEndMs: Int,
        preferVerticalFirst: Boolean,
        forbidKick: Boolean,
        selfSlotId: Int,
        allowedKickBombId: Int,
        allowedKickDirIdx: Int,
    ): Int {
        if (dx == 0 && dy == 0) return -1

        val dirX = if (dx < 0) 0 else if (dx > 0) 2 else -1
        val dirY = if (dy < 0) 1 else if (dy > 0) 3 else -1

        val first = if (preferVerticalFirst) (if (dirY >= 0) dirY else dirX) else (if (dirX >= 0) dirX else dirY)
        val second = if (preferVerticalFirst) (if (dirY >= 0) dirX else -1) else (if (dirX >= 0) dirY else -1)

        if (first in 0..3 &&
            canMakeSafeStep(
                hazard, selfPosX, selfPosY, selfRemSubPx, first, speedLevel, canPassBox, invulnEndMs,
                forbidKick, selfSlotId, allowedKickBombId, allowedKickDirIdx,
            )
        ) {
            return first
        }
        if (second in 0..3 &&
            canMakeSafeStep(
                hazard, selfPosX, selfPosY, selfRemSubPx, second, speedLevel, canPassBox, invulnEndMs,
                forbidKick, selfSlotId, allowedKickBombId, allowedKickDirIdx,
            )
        ) {
            return second
        }

        // 若因轨道带 ±halfTol 轻微偏移导致跨格时会擦踢对角邻格水泡，先向精确格心 (tx / ty) 收敛消除对角重叠
        if (forbidKick) {
            val exactOrthDir = when {
                dx == 0 && selfPosX != tx -> if (tx < selfPosX) 0 else 2
                dy == 0 && selfPosY != ty -> if (ty < selfPosY) 1 else 3
                else -> -1
            }
            if (exactOrthDir in 0..3 &&
                canMakeSafeStep(
                    hazard, selfPosX, selfPosY, selfRemSubPx, exactOrthDir, speedLevel, canPassBox, invulnEndMs,
                    forbidKick, selfSlotId, allowedKickBombId, allowedKickDirIdx,
                )
            ) {
                return exactOrthDir
            }
            // 若主方向触发非意图误踢且当前位姿本身未踩活跃火焰，在泡前平滑刹停 (-1) 而非强推误踢方向
            if (first in 0..3 &&
                wouldTriggerForbiddenKick(
                    hazard, selfPosX, selfPosY, selfRemSubPx, first, speedLevel, canPassBox,
                    forbidKick, selfSlotId, allowedKickBombId, allowedKickDirIdx,
                ) &&
                !hazard.isHitboxUnsafeAtMs(selfPosX, selfPosY, max(0, invulnEndMs))
            ) {
                return -1
            }
        }
        return first
    }

    private fun canStepSafelyTowardBounds(
        hazard: BotHazardModel,
        posX: Int,
        posY: Int,
        remSubPx: Long,
        dirIdx: Int,
        speedLevel: Int,
        canPassBox: Boolean,
        invulnEndMs: Int,
        minX: Int,
        maxX: Int,
        minY: Int,
        maxY: Int,
        forbidKick: Boolean,
        selfSlotId: Int,
        allowedKickBombId: Int,
        allowedKickDirIdx: Int,
    ): Boolean = safeStepGainTowardBounds(
        hazard, posX, posY, remSubPx, dirIdx, speedLevel, canPassBox, invulnEndMs,
        minX, maxX, minY, maxY, forbidKick, selfSlotId, allowedKickBombId, allowedKickDirIdx,
    ) > 0

    private fun safeStepGainTowardBounds(
        hazard: BotHazardModel,
        posX: Int,
        posY: Int,
        remSubPx: Long,
        dirIdx: Int,
        speedLevel: Int,
        canPassBox: Boolean,
        invulnEndMs: Int,
        minX: Int,
        maxX: Int,
        minY: Int,
        maxY: Int,
        forbidKick: Boolean,
        selfSlotId: Int,
        allowedKickBombId: Int,
        allowedKickDirIdx: Int,
    ): Int {
        if (wouldTriggerForbiddenKick(
                hazard, posX, posY, remSubPx, dirIdx, speedLevel, canPassBox,
                forbidKick, selfSlotId, allowedKickBombId, allowedKickDirIdx,
            )
        ) {
            return 0
        }
        val beforeDist = abs(axisDelta(posX, minX, maxX)) + abs(axisDelta(posY, minY, maxY))
        cursor.set(posX, posY, remSubPx)
        hazard.stepKinematics(cursor, BotHazardModel.DIR_ENUMS[dirIdx], speedLevel, 33L, 0, canPassBox)
        if (!cursor.moved) return 0
        val afterDist = abs(axisDelta(cursor.posX, minX, maxX)) + abs(axisDelta(cursor.posY, minY, maxY))
        val gain = beforeDist - afterDist
        if (gain <= 0) return 0
        val checkStart = max(0, invulnEndMs)
        if (checkStart > 120) return gain
        val curFirstUnsafe = hazard.firstHitboxUnsafeMs(posX, posY, checkStart, 120)
        if (curFirstUnsafe == BotHazardModel.INF_TIME) {
            return if (!hazard.isHitboxUnsafeMsRange(cursor.posX, cursor.posY, checkStart, 120)) gain else 0
        }
        // 当前位姿已在 <=120ms 内即将起火（例如踢钉子后最后 1~3 帧滑入半身免伤安全带）：
        // 只要该步在当前帧 [checkStart..33ms] 不立即踩入活跃火且不缩短存活时间，允许继续向安全矩形收敛
        val nextFirstUnsafe = hazard.firstHitboxUnsafeMs(cursor.posX, cursor.posY, checkStart, 120)
        return if (nextFirstUnsafe > 33 && nextFirstUnsafe >= curFirstUnsafe) gain else 0
    }

    private fun canMakeSafeStep(
        hazard: BotHazardModel,
        posX: Int,
        posY: Int,
        remSubPx: Long,
        dirIdx: Int,
        speedLevel: Int,
        canPassBox: Boolean,
        invulnEndMs: Int,
        forbidKick: Boolean = false,
        selfSlotId: Int = -1,
        allowedKickBombId: Int = -1,
        allowedKickDirIdx: Int = -1,
    ): Boolean {
        if (wouldTriggerForbiddenKick(
                hazard, posX, posY, remSubPx, dirIdx, speedLevel, canPassBox,
                forbidKick, selfSlotId, allowedKickBombId, allowedKickDirIdx,
            )
        ) {
            return false
        }
        cursor.set(posX, posY, remSubPx)
        hazard.stepKinematics(cursor, BotHazardModel.DIR_ENUMS[dirIdx], speedLevel, 33L, 0, canPassBox)
        if (!cursor.moved) return false
        val checkStart = max(0, invulnEndMs)
        return checkStart > 100 || !hazard.isHitboxUnsafeMsRange(cursor.posX, cursor.posY, checkStart, 100)
    }

    private fun wouldTriggerForbiddenKick(
        hazard: BotHazardModel,
        posX: Int,
        posY: Int,
        remSubPx: Long,
        dirIdx: Int,
        speedLevel: Int,
        canPassBox: Boolean,
        forbidKick: Boolean,
        selfSlotId: Int,
        allowedKickBombId: Int,
        allowedKickDirIdx: Int,
    ): Boolean {
        if (!forbidKick || dirIdx !in 0..3) return false
        val dir = BotHazardModel.DIR_ENUMS[dirIdx]
        if (hazard.wouldStepTriggerUnintendedKick(
                posX, posY, remSubPx, dir, speedLevel, 33L, 0, canPassBox,
                selfSlotId, allowedKickBombId, allowedKickDirIdx,
            )
        ) {
            return true
        }
        return hazard.wouldStepTriggerUnintendedKick(
            posX, posY, remSubPx, dir, speedLevel, 45L, 0, canPassBox,
            selfSlotId, allowedKickBombId, allowedKickDirIdx,
        )
    }

    companion object {
        private fun axisDelta(pos: Int, minBound: Int, maxBound: Int): Int = when {
            pos < minBound -> minBound - pos
            pos > maxBound -> maxBound - pos
            else -> 0
        }
    }
}
