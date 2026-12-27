package bnbemu.server.sim

import bnbemu.server.bot.BotMoveDirection
import kotlin.math.abs
import kotlin.math.max

/**
 * 零堆分配水泡滑行 / 发射轨迹结算游标（每仿真实例或规划器独享复用，无装箱返回值）。
 */
class SimSlideResult {
    /** 客户端协议回显的最远落点行（穿过可穿透铁丝网，不含固定钉子截断）。 */
    var farRow: Int = 0

    /** 客户端协议回显的最远落点列（穿过可穿透铁丝网，不含固定钉子截断）。 */
    var farCol: Int = 0

    /** 服务端物理权威落点行（经途中首个固定钉子格截断后）。 */
    var simRow: Int = 0

    /** 服务端物理权威落点列（经途中首个固定钉子格截断后）。 */
    var simCol: Int = 0

    /** 途中（含首尾）是否命中固定钉子格或落点前方钉柱带钉面并触发瞬爆。 */
    var hitPin: Boolean = false

    /** 是否由落点前方静态钉柱（PinPillar）带钉面触发瞬爆（区别于地面固定钉子格截断）。 */
    var hitPinPillar: Boolean = false

    /** 有效落点轨迹途中是否穿过了至少一格铁丝网。 */
    var crossedBarbedWire: Boolean = false

    /** 从起点飞行/滑行至 [simRow], [simCol] 的精确耗时（ms，`0L` 表示 0 格原地未移动）。 */
    var travelMs: Long = 0L

    fun setNoMove(row: Int, col: Int) {
        farRow = row
        farCol = col
        simRow = row
        simCol = col
        hitPin = false
        hitPinPillar = false
        crossedBarbedWire = false
        travelMs = 0L
    }
}

/**
 * [BattleSimulation] 与新版战术 Bot 共用的水泡滑行 / 发射轨迹与耗时纯函数内核（零分配、`inline` 零闭包开销）。
 *
 * 严格对齐真端 `CA.exe`：
 * - 最远落点追踪：`sub_5635FB` -> `sub_5619AD` + `sub_55E32C`（铁丝网按 `passProjectileMask` 穿透但不可驻留，对侧受阻回退网前格；
 *   角色阻挡按 `40×40` 整格像素包围盒与目标格任意重叠且不与上一格重叠判定）；
 * - 固定钉子射线截断：`sub_55C6B0` / `sub_4741C5`；
 * - 飞行与撞钉帧级步长积分：`sub_459C69` / `sub_45A633`。
 */
object SimBombTrajectory {

    /**
     * 严格对齐真端 `CA.exe sub_55E32C` + `sub_45C0BB`：
     * 判定像素坐标 `(posX, posY)` 处的角色 `40×40` 完整包围盒 `[posX, posX + 40) × [posY - 39, posY + 1)`
     * 是否与目标格 `(toRow, toCol)` 有任意像素重叠（≥1px），且与上一格 `(fromRow, fromCol)` 完全不重叠。
     */
    fun isActorBoxBlockingStep(
        posX: Int,
        posY: Int,
        fromRow: Int,
        fromCol: Int,
        toRow: Int,
        toCol: Int,
    ): Boolean {
        val cell = SimConfig.CELL_PX
        val ox = posX
        val oyTop = posY - (cell - 1)

        val srcLeft = fromCol * cell
        val srcTop = fromRow * cell
        if (ox < srcLeft + cell && ox + cell > srcLeft && oyTop < srcTop + cell && oyTop + cell > srcTop) {
            return false
        }
        val dstLeft = toCol * cell
        val dstTop = toRow * cell
        return ox < dstLeft + cell && ox + cell > dstLeft && oyTop < dstTop + cell && oyTop + cell > dstTop
    }

    /**
     * 沿正交方向 [dir] 从 `(fromRow, fromCol)` 追踪水泡滑行/发射的最远无阻挡落点（不含固定钉子截断）。
     * 返回打包坐标 `(landRow shl 16) or (landCol and 0xFFFF)`。
     */
    inline fun traceSlideEnd(
        fromRow: Int,
        fromCol: Int,
        dir: BotMoveDirection,
        width: Int,
        height: Int,
        canProjectileStep: (fromR: Int, fromC: Int, toR: Int, toC: Int, dirIndex: Int) -> Boolean,
        isWalkable: (row: Int, col: Int) -> Boolean,
        isBarbedWire: (row: Int, col: Int) -> Boolean,
        hasActiveBomb: (row: Int, col: Int) -> Boolean,
        hasObstacle: (row: Int, col: Int) -> Boolean,
        hasBlockingActor: (fromRow: Int, fromCol: Int, toRow: Int, toCol: Int) -> Boolean,
    ): Int {
        var r = fromRow
        var c = fromCol
        var landRow = fromRow
        var landCol = fromCol
        if (dir == BotMoveDirection.NONE) return (landRow shl 16) or (landCol and 0xFFFF)
        while (true) {
            val nr = r + dir.dy
            val nc = c + dir.dx
            if (nr !in 0 until height || nc !in 0 until width) break
            if (!canProjectileStep(r, c, nr, nc, dir.dirIndex)) break
            val barbed = isBarbedWire(nr, nc)
            if (!isWalkable(nr, nc) && !barbed) break
            if (hasActiveBomb(nr, nc)) break
            if (hasObstacle(nr, nc)) break
            if (hasBlockingActor(r, c, nr, nc)) break
            r = nr
            c = nc
            if (!barbed) {
                landRow = nr
                landCol = nc
            }
        }
        return (landRow shl 16) or (landCol and 0xFFFF)
    }

    /**
     * 沿 `(fromRow, fromCol) -> (toRow, toCol)` 的正交射线（含首尾）查找第一颗固定钉子格。
     * 命中返回打包坐标 `(row shl 16) or (col and 0xFFFF)`，未命中或非正交路径返回 `-1`。
     */
    inline fun findFirstPinTileOnRay(
        fromRow: Int,
        fromCol: Int,
        toRow: Int,
        toCol: Int,
        width: Int,
        height: Int,
        isPinTile: (row: Int, col: Int) -> Boolean,
    ): Int {
        val dr = toRow - fromRow
        val dc = toCol - fromCol
        if (dr != 0 && dc != 0) return -1
        val stepR = dr.compareTo(0)
        val stepC = dc.compareTo(0)
        val steps = max(abs(dr), abs(dc))
        for (s in 0..steps) {
            val r = fromRow + stepR * s
            val c = fromCol + stepC * s
            if (r !in 0 until height || c !in 0 until width) break
            if (isPinTile(r, c)) {
                return (r shl 16) or (c and 0xFFFF)
            }
        }
        return -1
    }

    /**
     * 一体化解析从 `(fromRow, fromCol)` 沿 [dir] 滑行/发射水泡的客户端远端落点、钉子截断物理落点、是否穿铁丝网及飞行耗时，
     * 结果零分配写入 [out]。
     */
    inline fun resolveSlide(
        out: SimSlideResult,
        fromRow: Int,
        fromCol: Int,
        dir: BotMoveDirection,
        width: Int,
        height: Int,
        canProjectileStep: (fromR: Int, fromC: Int, toR: Int, toC: Int, dirIndex: Int) -> Boolean,
        isWalkable: (row: Int, col: Int) -> Boolean,
        isBarbedWire: (row: Int, col: Int) -> Boolean,
        isPinTile: (row: Int, col: Int) -> Boolean,
        hasActiveBomb: (row: Int, col: Int) -> Boolean,
        hasObstacle: (row: Int, col: Int) -> Boolean,
        hasBlockingActor: (fromRow: Int, fromCol: Int, toRow: Int, toCol: Int) -> Boolean,
        pinFallbackMarginMs: Long = 0L,
        isPinPillarHit: (pillarRow: Int, pillarCol: Int, moveDirIndex: Int) -> Boolean = { _, _, _ -> false },
    ) {
        if (dir == BotMoveDirection.NONE) {
            out.setNoMove(fromRow, fromCol)
            return
        }
        var r = fromRow
        var c = fromCol
        var landRow = fromRow
        var landCol = fromCol
        var seenWire = false
        var crossedWire = false
        while (true) {
            val nr = r + dir.dy
            val nc = c + dir.dx
            if (nr !in 0 until height || nc !in 0 until width) break
            if (!canProjectileStep(r, c, nr, nc, dir.dirIndex)) break
            val barbed = isBarbedWire(nr, nc)
            if (!isWalkable(nr, nc) && !barbed) break
            if (hasActiveBomb(nr, nc)) break
            if (hasObstacle(nr, nc)) break
            if (hasBlockingActor(r, c, nr, nc)) break
            r = nr
            c = nc
            if (barbed) {
                seenWire = true
            } else {
                landRow = nr
                landCol = nc
                if (seenWire) crossedWire = true
            }
        }

        if (landRow == fromRow && landCol == fromCol) {
            val nextR = fromRow + dir.dy
            val nextC = fromCol + dir.dx
            if (nextR in 0 until height && nextC in 0 until width && isPinPillarHit(nextR, nextC, dir.dirIndex)) {
                out.farRow = fromRow
                out.farCol = fromCol
                out.simRow = fromRow
                out.simCol = fromCol
                out.hitPin = true
                out.hitPinPillar = true
                out.crossedBarbedWire = false
                out.travelMs = 0L
            } else {
                out.setNoMove(fromRow, fromCol)
            }
            return
        }

        out.farRow = landRow
        out.farCol = landCol
        out.crossedBarbedWire = crossedWire

        val hitPacked = findFirstPinTileOnRay(fromRow, fromCol, landRow, landCol, width, height, isPinTile)
        if (hitPacked >= 0) {
            val pinRow = hitPacked ushr 16
            val pinCol = hitPacked and 0xFFFF
            out.simRow = pinRow
            out.simCol = pinCol
            out.hitPin = true
            out.hitPinPillar = false
            out.travelMs = (estimateClientLaunchedBombPinHitMs(
                originRow = fromRow,
                originCol = fromCol,
                landingRow = landRow,
                landingCol = landCol,
                pinRow = pinRow,
                pinCol = pinCol,
            ) + pinFallbackMarginMs.coerceAtLeast(0L)).coerceAtLeast(SimConfig.CLIENT_TICK_MS)
        } else {
            val nextR = landRow + dir.dy
            val nextC = landCol + dir.dx
            val hitPillar = nextR in 0 until height && nextC in 0 until width &&
                isPinPillarHit(nextR, nextC, dir.dirIndex)
            out.simRow = landRow
            out.simCol = landCol
            out.hitPin = hitPillar
            out.hitPinPillar = hitPillar
            val baseSlideMs = estimateClientBombSlideMs(fromRow, fromCol, landRow, landCol)
            out.travelMs = (baseSlideMs + if (hitPillar) pinFallbackMarginMs.coerceAtLeast(0L) else 0L)
                .coerceAtLeast(SimConfig.CLIENT_TICK_MS)
        }
    }

    /**
     * 按真端 `CA.exe sub_459C69` 估算水泡从 `(fromRow, fromCol)` 滑行/发射至 `(toRow, toCol)` 所需耗时（ms）。
     */
    fun estimateClientBombSlideMs(
        fromRow: Int,
        fromCol: Int,
        toRow: Int,
        toCol: Int,
    ): Long {
        val cell = SimConfig.CELL_PX
        var curX = fromCol * cell
        var curY = fromRow * cell + (cell - 1)
        val dstX = toCol * cell
        val dstY = toRow * cell + (cell - 1)
        if (curX == dstX && curY == dstY) return 0L
        var ticks = 0
        while (ticks < 60 && (curX != dstX || curY != dstY)) {
            ticks++
            val stepX = clientLaunchStepPx(curX, dstX)
            val stepY = clientLaunchStepPx(curY, dstY)
            if (dstX < curX) curX -= stepX
            else if (dstX > curX) curX += stepX
            else if (dstY > curY) curY += stepY
            else if (dstY < curY) curY -= stepY
        }
        return ticks * SimConfig.CLIENT_TICK_MS
    }

    /**
     * 按真端 `CA.exe sub_45A633 + sub_459C69 + sub_4741C5` 估算发射泡从 `origin` 飞往 `landing`
     * 途中首次触发 `(pinRow, pinCol)` 钉子判定的时间（ms）。
     */
    fun estimateClientLaunchedBombPinHitMs(
        originRow: Int,
        originCol: Int,
        landingRow: Int,
        landingCol: Int,
        pinRow: Int,
        pinCol: Int,
    ): Long {
        val cell = SimConfig.CELL_PX
        var curX = originCol * cell
        var curY = originRow * cell + (cell - 1)
        val dstX = landingCol * cell
        val dstY = landingRow * cell + (cell - 1)
        var ticks = 0
        while (ticks < 60) {
            ticks++
            if (curY / cell == pinRow && curX / cell == pinCol) {
                return ticks * SimConfig.CLIENT_TICK_MS
            }
            if (curX == dstX && curY == dstY) {
                break
            }
            val stepX = clientLaunchStepPx(curX, dstX)
            val stepY = clientLaunchStepPx(curY, dstY)
            if (dstX < curX) {
                curX -= stepX
                if (stepX > cell && curX / cell + 1 == pinCol && curY / cell == pinRow) {
                    curX = pinCol * cell
                }
            } else if (dstX > curX) {
                curX += stepX
                if (stepX > cell && curX / cell - 1 == pinCol && curY / cell == pinRow) {
                    curX = pinCol * cell
                }
            } else if (dstY > curY) {
                curY += stepY
                if (stepY > cell && curY / cell - 1 == pinRow && curX / cell == pinCol) {
                    curY = pinRow * cell
                }
            } else if (dstY < curY) {
                curY -= stepY
                if (stepY > cell && curY / cell + 1 == pinRow && curX / cell == pinCol) {
                    curY = pinRow * cell
                }
            }
        }
        return ticks * SimConfig.CLIENT_TICK_MS
    }

    private fun clientLaunchStepPx(cur: Int, dst: Int): Int {
        val dist = abs(dst - cur)
        return when {
            dist > 520 -> 40
            dist > 152 -> (dist - 1) / 8 + 1
            dist > 20 -> 20
            else -> dist
        }
    }
}
