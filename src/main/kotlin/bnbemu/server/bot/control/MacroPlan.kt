package bnbemu.server.bot.control

/**
 * 15Hz 战术规划层与 30Hz 运动控制/安全护盾层之间的零堆分配宏动作契约（每大脑独享复用）。
 *
 * 将低频决策（目标格心轨道航点、亚格碰触矩形、推箱站位、落泡与主动道具触发）与每帧像素级闭环追踪彻底解耦。
 */
internal class MacroPlan {

    enum class Mode {
        IDLE,
        RAIL_WAYPOINTS,
        TOUCH_RECT,
        PUSH_BOX,
        /** 主动吃火模式：当前用于炸掉龟速载具下马，并预留给 2v2 队友掩护下自杀式换命袭击。 */
        SELF_BLAST,
        /** 踢泡模式：阶段一用于绝境无解破例踢泡求生，阶段三扩展为主动战术踢泡。 */
        KICK_BOMB,
        /** 坦克对准发射模式：前往站位（支持亚格半身免伤偏移）、对准炮口并发射，随后切回机动或撤离。 */
        TANK_FIRE,
    }

    enum class SelfBlastReason {
        NONE,
        /** 骑上龟速载具（慢乌龟/破飞艇等）后主动吃火下马恢复步行移速。 */
        DISMOUNT_VEHICLE,
        /** 预留语义：2v2 队友掩护下对落单敌人发动自杀式封杀，由队友营救或自救针脱困。 */
        SACRIFICE_ATTACK,
    }

    var mode: Mode = Mode.IDLE
    var firstWaypointCell: Int = -1
    var secondWaypointCell: Int = -1
    var goalCell: Int = -1
    var preferredFirstDir: Int = -1

    // TOUCH_RECT 模式参数（含接近站位格、目标像素框与受困目标真实像素坐标）
    var approachCell: Int = -1
    var rectMinX: Int = 0
    var rectMaxX: Int = 0
    var rectMinY: Int = 0
    var rectMaxY: Int = 0
    var touchTargetX: Int = -1
    var touchTargetY: Int = -1

    // PUSH_BOX 模式参数
    var pushStandCell: Int = -1
    var pushDirIdx: Int = -1

    // SELF_BLAST 模式参数（主动吃火站位、动机与护盾放行闸门）
    var selfBlastReason: SelfBlastReason = SelfBlastReason.NONE
    var blastStandCell: Int = -1
    var blastTargetSlotId: Int = -1
    var blastRescuerSlotId: Int = -1
    var allowHitOnStandCell: Boolean = false

    // KICK_BOMB 模式参数（阶段一绝境破例踢泡 + 阶段三主动战术踢泡）
    var kickStandCell: Int = -1
    var kickTargetBombId: Int = -1
    var kickDirIdx: Int = -1

    // TANK_FIRE 模式参数（阶段二坦克转向对准、可选亚格半身安全框与发射后撤离航点）
    var tankFireStandCell: Int = -1
    var tankAimDirIdx: Int = -1
    var tankEscapeDirIdx: Int = -1
    var tankEscapeWp1: Int = -1
    var tankEscapeWp2: Int = -1
    var tankEscapeGoal: Int = -1
    var tankUseSubCellRect: Boolean = false
    var tankRectMinX: Int = 0
    var tankRectMaxX: Int = 0
    var tankRectMinY: Int = 0
    var tankRectMaxY: Int = 0

    // 单次消费的瞬发动作（仅在重规划当帧置位，派发后立即清零，绝不在节流帧重复误发）
    var pendingPlaceBomb: Boolean = false
    var pendingUseActiveItem: Boolean = false
    var pendingActiveItemDirIdx: Int = -1

    /** 是否处于逃生、救人/补刀、破锁推箱、主动吃火或战略跨网等高优紧迫态（为 true 时跳过常规巡航防抖压制）。 */
    var isUrgentOrDanger: Boolean = false

    fun clearAll() {
        mode = Mode.IDLE
        firstWaypointCell = -1
        secondWaypointCell = -1
        goalCell = -1
        preferredFirstDir = -1
        approachCell = -1
        rectMinX = 0
        rectMaxX = 0
        rectMinY = 0
        rectMaxY = 0
        pushStandCell = -1
        pushDirIdx = -1
        selfBlastReason = SelfBlastReason.NONE
        blastStandCell = -1
        blastTargetSlotId = -1
        blastRescuerSlotId = -1
        allowHitOnStandCell = false
        kickStandCell = -1
        kickTargetBombId = -1
        kickDirIdx = -1
        tankFireStandCell = -1
        tankAimDirIdx = -1
        tankEscapeDirIdx = -1
        tankEscapeWp1 = -1
        tankEscapeWp2 = -1
        tankEscapeGoal = -1
        tankUseSubCellRect = false
        tankRectMinX = 0
        tankRectMaxX = 0
        tankRectMinY = 0
        tankRectMaxY = 0
        pendingPlaceBomb = false
        pendingUseActiveItem = false
        pendingActiveItemDirIdx = -1
        isUrgentOrDanger = false
    }

    fun setIdle(urgent: Boolean = false) {
        mode = Mode.IDLE
        firstWaypointCell = -1
        secondWaypointCell = -1
        goalCell = -1
        preferredFirstDir = -1
        isUrgentOrDanger = urgent
    }

    fun setRailWaypoints(
        firstDir: Int,
        firstWp: Int,
        secondWp: Int = -1,
        goal: Int = firstWp,
        urgent: Boolean = false,
    ) {
        if (firstDir !in 0..3 && firstWp < 0) {
            setIdle(urgent)
            return
        }
        mode = Mode.RAIL_WAYPOINTS
        preferredFirstDir = firstDir
        firstWaypointCell = firstWp
        secondWaypointCell = secondWp
        goalCell = goal
        isUrgentOrDanger = urgent
    }

    fun setTouchRect(
        firstDir: Int,
        firstWp: Int,
        approachCell: Int,
        minX: Int,
        maxX: Int,
        minY: Int,
        maxY: Int,
        targetX: Int = -1,
        targetY: Int = -1,
    ) {
        mode = Mode.TOUCH_RECT
        preferredFirstDir = firstDir
        firstWaypointCell = firstWp
        secondWaypointCell = -1
        goalCell = approachCell
        this.approachCell = approachCell
        this.rectMinX = minOf(minX, maxX)
        this.rectMaxX = maxOf(minX, maxX)
        this.rectMinY = minOf(minY, maxY)
        this.rectMaxY = maxOf(minY, maxY)
        this.touchTargetX = targetX
        this.touchTargetY = targetY
        isUrgentOrDanger = true
    }

    fun setPushBox(
        firstDir: Int,
        firstWp: Int,
        standCell: Int,
        pushDirIdx: Int,
        mustBreakout: Boolean,
    ) {
        mode = Mode.PUSH_BOX
        preferredFirstDir = firstDir
        firstWaypointCell = firstWp
        secondWaypointCell = -1
        goalCell = standCell
        this.pushStandCell = standCell
        this.pushDirIdx = pushDirIdx
        isUrgentOrDanger = mustBreakout || standCell >= 0
    }

    fun setSelfBlast(
        reason: SelfBlastReason,
        firstDir: Int,
        firstWp: Int,
        secondWp: Int = -1,
        standCell: Int,
        allowHitOnStandCell: Boolean,
        targetSlotId: Int = -1,
        rescuerSlotId: Int = -1,
    ) {
        mode = Mode.SELF_BLAST
        preferredFirstDir = firstDir
        firstWaypointCell = firstWp
        secondWaypointCell = secondWp
        goalCell = standCell
        this.selfBlastReason = reason
        this.blastStandCell = standCell
        this.blastTargetSlotId = targetSlotId
        this.blastRescuerSlotId = rescuerSlotId
        this.allowHitOnStandCell = allowHitOnStandCell
        isUrgentOrDanger = true
    }

    fun setKickBomb(
        firstDir: Int,
        firstWp: Int,
        standCell: Int,
        targetBombId: Int,
        kickDirIdx: Int,
        urgent: Boolean = true,
    ) {
        mode = Mode.KICK_BOMB
        preferredFirstDir = firstDir
        firstWaypointCell = firstWp
        secondWaypointCell = -1
        goalCell = standCell
        this.kickStandCell = standCell
        this.kickTargetBombId = targetBombId
        this.kickDirIdx = kickDirIdx
        this.isUrgentOrDanger = urgent
    }

    fun setTankFire(
        firstDir: Int,
        firstWp: Int,
        secondWp: Int = -1,
        standCell: Int,
        aimDirIdx: Int,
        escapeDirIdx: Int = -1,
        escapeWp1: Int = -1,
        escapeWp2: Int = -1,
        escapeGoal: Int = standCell,
        useSubCellRect: Boolean = false,
        minX: Int = 0,
        maxX: Int = 0,
        minY: Int = 0,
        maxY: Int = 0,
        urgent: Boolean = true,
    ) {
        mode = Mode.TANK_FIRE
        preferredFirstDir = firstDir
        firstWaypointCell = firstWp
        secondWaypointCell = secondWp
        goalCell = standCell
        this.tankFireStandCell = standCell
        this.tankAimDirIdx = aimDirIdx
        this.tankEscapeDirIdx = escapeDirIdx
        this.tankEscapeWp1 = escapeWp1
        this.tankEscapeWp2 = escapeWp2
        this.tankEscapeGoal = escapeGoal
        this.tankUseSubCellRect = useSubCellRect
        if (useSubCellRect) {
            this.tankRectMinX = minOf(minX, maxX)
            this.tankRectMaxX = maxOf(minX, maxX)
            this.tankRectMinY = minOf(minY, maxY)
            this.tankRectMaxY = maxOf(minY, maxY)
        } else {
            this.tankRectMinX = 0
            this.tankRectMaxX = 0
            this.tankRectMinY = 0
            this.tankRectMaxY = 0
        }
        this.isUrgentOrDanger = urgent
    }
}
